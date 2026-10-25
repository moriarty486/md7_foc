/*
 * motor_cascade.cpp — M0 follows M1 (1:1, one way)
 *
 * M0: 4 detents (90°)   M1: 16 detents (22.5°)
 * Every M1 detent moves M0 one detent in the same direction via SET_ANGLE.
 * M0 turning by hand never moves M1 — M1 is the authority (beat or hand).
 *
 * The knob we just commanded is flagged, so its own notch change is read as
 * "the move arrived" (release it back to the detent) instead of as a hand
 * turn that would be echoed back onto the other knob.
 */
#include "motor_cascade.h"
#include "motor_control_b.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "comm/uart_comm_b.h"

static const char *TAG = "CASCADE";

static bool s_active = false;
static int  s_prev_m0 = -1;
static int  s_prev_m1 = -1;
static bool s_cascade_moved_m0 = false;  /* break feedback loop */
static int  s_cmd_m0 = -1;               /* detent we last commanded */
static int64_t s_m0_move_us = 0;         /* when that move was issued */

/* Hand-on-knob: a commanded step that has not arrived after a while means the
 * user is holding the disc.  The timer runs from the last time the notch
 * actually MOVED — not from the command — because beats keep re-commanding
 * while the disc is blocked, and that would restart the clock every beat.
 * The target stays armed (we re-send it) so the motor keeps pushing, and the
 * hold ends when the step finally lands. */
#define HOLD_DETECT_US  800000LL    /* a normal 90° step lands in < 500 ms */
#define HOLD_REARM_US   400000LL
#define HOLD_GIVEUP_US 15000000LL   /* wedged at the end of travel */
static bool    s_m0_held = false;
static int64_t s_m0_rearm_us = 0;
static int64_t s_m0_still_since_us = 0;  /* last time M0's notch moved */

/* Set when the cascade is (re)enabled: force M0 onto the mapped notch so the
 * chain starts aligned no matter where the discs were left. */
static bool    s_align_pending = false;

static void report_hold(bool held)
{
    uint8_t edge[2] = { 0, (uint8_t)(held ? 1 : 0) };
    uart_comm_b_send_command(CMD_MANUAL_OVERRIDE, edge, 2);
    ESP_LOGI(TAG, "M0 held %s", held ? "start" : "end");
}

bool motor_cascade_m0_held(void) { return s_m0_held; }

/* Scrubbing: a hand turn on M0 moves M1 one detent (1/16 of the loop), so
 * the step can be traversed by hand.  M1's resulting notch change is our own
 * doing and must not be echoed back onto M0. */
#define SCRUB_TIMEOUT_US 1200000LL
#define M0_SETTLE_US 120000LL   /* ignore M0 chatter after a move lands */
static int64_t s_m0_settle_until_us = 0;
static bool    s_scrubbing = false;
static int     s_scrub_m1_target = -1;
static int     s_scrub_acc = 0;    /* detents the hand asked M1 to move */
static int     s_scrub_base = 0;   /* M1 notch when the gesture began */
static int64_t s_scrub_deadline_us = 0;
static int64_t s_scrub_quiet_at_us = 0;  /* M1 has to sit still this long */

static int notch_dir(int prev, int now, int detents)
{
    if (prev == detents - 1 && now == 0) return 1;
    if (prev == 0 && now == detents - 1) return -1;
    return (now > prev) ? 1 : -1;
}

void motor_cascade_init(void)
{
    s_active = false;
    s_prev_m0 = -1;
    s_prev_m1 = -1;
    s_cascade_moved_m0 = false;
    s_cmd_m0 = -1;
    s_m0_move_us = 0;
    s_m0_held = false;
    s_m0_rearm_us = 0;
    s_m0_still_since_us = 0;
    s_align_pending = true;
    s_scrubbing = false;
    s_scrub_m1_target = -1;
    s_scrub_deadline_us = 0;
}

void motor_cascade_set_active(bool active)
{
    s_active = active;
    if (active) {
        s_prev_m0 = -1;
        s_prev_m1 = -1;
        s_cascade_moved_m0 = false;
        s_cmd_m0 = -1;
        s_m0_move_us = 0;
        s_m0_still_since_us = 0;
        s_align_pending = true;
        s_m0_held = false;
        s_scrubbing = false;
        s_scrub_m1_target = -1;
        s_scrub_deadline_us = 0;
        s_scrub_quiet_at_us = 0;
    }
    ESP_LOGI(TAG, "Cascade %s", active ? "ON" : "OFF");
}

bool motor_cascade_is_active(void)
{
    return s_active;
}

void motor_cascade_update(uint8_t  m0_notch,
                          uint8_t  m1_notch,
                          int      m0_det,
                          int      m1_det,
                          uint8_t *out_m1_notch,
                          bool    *out_changed)
{
    *out_m1_notch = m1_notch;
    *out_changed  = false;

    if (!s_active) return;

    float m0_step = 360.0f / m0_det;  /* 90° */
    float m1_step = 360.0f / m1_det;  /* 22.5° */
    int64_t now_us = esp_timer_get_time();

    bool m0_moved = s_prev_m0 >= 0 && m0_notch != (uint8_t)s_prev_m0;
    bool m1_moved = s_prev_m1 >= 0 && m1_notch != (uint8_t)s_prev_m1;

    /* A grip ends as soon as the disc MOVES: either the hand is turning it
     * (scrub) or the motor won the push. */
    bool was_held = s_m0_held;
    if (was_held && m0_moved) {
        s_m0_held = false;
        report_hold(false);
    }

    bool arrived = false;
    if (m0_moved && s_cascade_moved_m0 && (int)m0_notch == s_cmd_m0) {
        /* The disc reached the notch we sent it to: drop the wait and give it
         * back to the detent law so the hand can take it again. */
        arrived = true;
        s_cascade_moved_m0 = false;
        s_cmd_m0 = -1;
        s_m0_still_since_us = 0;
        s_m0_settle_until_us = now_us + M0_SETTLE_US;
        motor_control_set_mode(0, MOTOR_MODE_DETENT);
    } else if (m0_moved &&
               (was_held || !s_cascade_moved_m0) &&
               now_us >= s_m0_settle_until_us) {
        /* Hand turn on M0 → scrub: move M1 exactly one detent the same way.
         * Board A derives its step from M1's notch, so the loop follows. */
        int dir = notch_dir(s_prev_m0, m0_notch, m0_det);
        /* Accumulate from the notch M1 had when the gesture started: a fast
         * hand turn must not lose steps, and re-basing on a disc that is
         * still travelling would count the same detent twice. */
        if (s_scrub_acc == 0) s_scrub_base = (int)m1_notch;
        s_scrub_acc += dir;
        if (s_scrub_acc > 8)  s_scrub_acc = 8;
        if (s_scrub_acc < -8) s_scrub_acc = -8;
        int target = ((s_scrub_base + s_scrub_acc) % m1_det + m1_det) % m1_det;
        motor_control_set_target_angle(
            1, (uint16_t)((float)target * m1_step * 100.0f));
        s_scrubbing = true;
        s_scrub_m1_target = target;
        s_scrub_quiet_at_us = 0;
        s_scrub_deadline_us = now_us + SCRUB_TIMEOUT_US;
        s_cmd_m0 = -1;      /* follow resumes from where the hand left M0 */
        s_cascade_moved_m0 = false;   /* nothing pending: never re-arm -1 */
        s_m0_settle_until_us = now_us + M0_SETTLE_US;
        ESP_LOGI(TAG, "M0 scrub %d→%d  M1→%d", s_prev_m0, m0_notch, target);
    }

    /* ── Is the hand on M0? ──
     * A commanded step whose notch has not moved for HOLD_DETECT_US says yes. */
    if (s_cascade_moved_m0 && s_cmd_m0 >= 0 && (int)m0_notch != s_cmd_m0) {
        if (m0_moved) s_m0_still_since_us = now_us;          /* it is travelling */
        if (s_m0_still_since_us == 0) s_m0_still_since_us = now_us;

        if (!s_m0_held && !s_scrubbing &&
            (now_us - s_m0_still_since_us) > HOLD_DETECT_US) {
            s_m0_held = true;
            s_m0_rearm_us = now_us;
            report_hold(true);
        }
        if (s_m0_held) {
            if ((now_us - s_m0_still_since_us) > HOLD_GIVEUP_US) {
                /* Wedged against the end of travel: release so it can move. */
                s_m0_held = false;
                s_cascade_moved_m0 = false;
                s_cmd_m0 = -1;
                motor_control_set_mode(0, MOTOR_MODE_DETENT);
                report_hold(false);
            } else if ((now_us - s_m0_rearm_us) > HOLD_REARM_US) {
                /* Keep pushing: the beat would have, and this is what makes
                 * the knob resist the hand. */
                s_m0_rearm_us = now_us;
                motor_control_m0_clear_grab_cooldown();
                motor_control_set_target_angle(
                    0, (uint16_t)((float)s_cmd_m0 * m0_step * 100.0f));
            }
        }
    } else if (s_m0_held) {
        s_m0_held = false;      /* the step landed: the hand let go */
        report_hold(false);
    }

    if (!s_m0_held && s_cascade_moved_m0 &&
        (now_us - s_m0_move_us) > 5000000) {
        /* Nothing arrived and nobody is holding: stop waiting forever. */
        s_cascade_moved_m0 = false;
        s_cmd_m0 = -1;
        motor_control_set_mode(0, MOTOR_MODE_DETENT);
        ESP_LOGW(TAG, "M0 step never landed — resyncing");
    }

    /* M1 settling after a scrub is our own doing, not a cascade step. */
    if (m1_moved && s_scrubbing) {
        if ((int)m1_notch == s_scrub_m1_target) {
            if (s_scrub_quiet_at_us == 0) {
                s_scrub_quiet_at_us = now_us + 200000;
            } else if (now_us >= s_scrub_quiet_at_us) {
                s_scrubbing = false;
                s_scrub_m1_target = -1;
                s_scrub_acc = 0;
            }
        } else {
            s_scrub_quiet_at_us = 0;
        }
        if (now_us > s_scrub_deadline_us) {
            s_scrubbing = false;
            s_scrub_m1_target = -1;
            s_scrub_acc = 0;
        }
    }

    /* ── Rigid link ──
     * M0 is the bar head: after k steps it must sit on notch k % m0_det while
     * M1 sits on k % m1_det.  The target is therefore derived from M1's
     * ABSOLUTE notch, not from counting edges — a fast spin can no longer
     * lose the chain, the disc simply chases the mapped notch and locks on
     * when it stops.  Only one move is in flight at a time so a re-target
     * never interrupts a move before it crosses a detent (which is what made
     * the old edge-counting version look like it had "given up"). */
    if (!s_scrubbing && !s_m0_held && !s_cascade_moved_m0 &&
        (m1_moved || arrived || s_align_pending)) {
        s_align_pending = false;
        int target;
        if (m0_det > 0 && m1_det % m0_det == 0) {
            target = (int)m1_notch % m0_det;
        } else {
            target = ((int)m0_notch + notch_dir(s_prev_m1, m1_notch, m1_det)
                      + m0_det) % m0_det;
        }
        if (target != (int)m0_notch) {
            motor_control_set_target_angle(
                0, (uint16_t)((float)target * m0_step * 100.0f));
            s_cascade_moved_m0 = true;
            s_cmd_m0 = target;
            s_m0_move_us = now_us;
            s_m0_still_since_us = now_us;
            ESP_LOGI(TAG, "link M1=%d → M0=%d (%d°)",
                     m1_notch, target, target * (int)m0_step);
        }
    }

    s_prev_m0 = m0_notch;
    s_prev_m1 = m1_notch;

    *out_m1_notch = m1_notch;
    *out_changed  = true;
}
