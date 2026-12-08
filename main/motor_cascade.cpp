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

/* ── Is the transport running? ──
 * While beats are firing, M1 is driven by them, so a hand nudge on M0 has to
 * be a RELATIVE one-detent deviation from wherever M1 is right now.  An
 * accumulated target is meaningless then: the beat moves M1 on before the
 * scrub could ever "arrive", the scrub state lingers, and every further nudge
 * re-based on a target the beat had already invalidated — which is heard and
 * seen as the step jumping at random.  The interval is measured from the
 * pulses themselves, so this works at any tempo. */
#define BEAT_DRIVEN_MARGIN   1.6f
#define BEAT_DRIVEN_MIN_US   250000LL
#define BEAT_DRIVEN_MAX_US  1500000LL
static int64_t s_last_beat_us = 0;
static int64_t s_beat_interval_us = 0;

void motor_cascade_note_beat(void)
{
    int64_t now = esp_timer_get_time();
    if (s_last_beat_us != 0) {
        int64_t dt = now - s_last_beat_us;
        if (dt > 60000 && dt < 4000000) s_beat_interval_us = dt;
    }
    s_last_beat_us = now;
}

static bool cascade_beat_driven(int64_t now_us)
{
    if (s_last_beat_us == 0) return false;
    int64_t window = s_beat_interval_us
                         ? (int64_t)((float)s_beat_interval_us * BEAT_DRIVEN_MARGIN)
                         : 800000;
    if (window < BEAT_DRIVEN_MIN_US) window = BEAT_DRIVEN_MIN_US;
    if (window > BEAT_DRIVEN_MAX_US) window = BEAT_DRIVEN_MAX_US;
    return (now_us - s_last_beat_us) < window;
}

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
/* Absolute notch M1 has been asked to reach, -1 = not scrubbing.  This is an
 * accumulating TARGET, not an offset from where the gesture began: a bounded
 * offset saturated after 8 detents, after which the target stopped changing,
 * M1 stopped moving — and because the "has M1 arrived?" test only ran on M1
 * notch changes, the scrub never ended either.  That was the "turn M0 far
 * enough and the step sticks" report. */
static int     s_scrub_m1_target = -1;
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
    } else if (m0_moved && now_us >= s_m0_settle_until_us &&
               (was_held || !s_cascade_moved_m0) &&
               /* While the transport runs the link commands M0 on every beat,
                * so the disc is permanently travelling between notches and
                * its crossings cannot be told apart from a hand turn.  Every
                * crossing used to scrub the step, which is the "nudge M0 while
                * playing and the steps jump at random" report.  M1 is the
                * hand authority during playback; M0 is the bar head the beat
                * drives. */
               !cascade_beat_driven(now_us)) {
        /* Hand turn on M0 → scrub: move M1 exactly one detent the same way.
         * Board A derives its step from M1's notch, so the loop follows. */
        int dir = notch_dir(s_prev_m0, m0_notch, m0_det);
        /* Each M0 detent adds one to M1's TARGET.  Accumulating into the
         * target (rather than into an offset from the start of the gesture)
         * means a long turn keeps stepping: the demand is never clamped, and
         * M1 simply chases it at its own speed.  While a scrub is already
         * running the pending target is extended, so a fast hand turn cannot
         * lose steps either. */
        int target = s_scrubbing ? s_scrub_m1_target : (int)m1_notch;
        target = ((target + dir) % m1_det + m1_det) % m1_det;
        s_scrubbing = true;
        s_scrub_m1_target = target;
        s_scrub_quiet_at_us = 0;
        s_scrub_deadline_us = now_us + SCRUB_TIMEOUT_US;
        motor_control_set_target_angle(
            1, (uint16_t)((float)target * m1_step * 100.0f));
        /* Give M1 back to the detent law once the move has landed.  SET_ANGLE
         * engages the position loop, which holds the disc against the hand —
         * left armed, the step knob feels jammed at the step just scrubbed to
         * and only a transport stop/start (which re-sends the cascade, and
         * therefore the modes) frees it again. */
        motor_control_schedule_detent_release(1, 300000);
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

    /* M1 settling after a scrub is our own doing, not a cascade step.  The
     * countdown runs on every update, not only when M1's notch changes: a
     * scrub usually lands in one move, and gating on `m1_moved` meant the
     * quiet window never elapsed and every scrub ended on the timeout a
     * second later instead. */
    if (s_scrubbing) {
        if ((int)m1_notch == s_scrub_m1_target) {
            if (s_scrub_quiet_at_us == 0) {
                s_scrub_quiet_at_us = now_us + 200000;
            } else if (now_us >= s_scrub_quiet_at_us) {
                s_scrubbing = false;
                s_scrub_m1_target = -1;
            }
        } else {
            s_scrub_quiet_at_us = 0;
        }
        /* The timeout runs whether or not M1 is moving.  While s_scrubbing is
         * set the rigid link is suspended, so a scrub that can never arrive
         * (blocked disc, target the motor cannot reach) used to disable the
         * whole cascade instead of just ending the gesture. */
        if (now_us > s_scrub_deadline_us) {
            s_scrubbing = false;
            s_scrub_m1_target = -1;
            ESP_LOGD(TAG, "M1 scrub ended on timeout (M1 at notch %d)",
                     (int)m1_notch);
        }
    }

    /* ── Rigid link ──
     * M0 follows M1 one detent per step: after k steps it sits on notch
     * k % m0_det while M1 sits on k % m1_det.  That keeps the bar knob in
     * constant motion while the transport runs, which is why a hand turn on
     * it cannot be scrubbed during playback (see the scrub guard above).
     *
     * The target is derived from M1's ABSOLUTE notch, not from counting
     * edges — a fast spin can no longer lose the chain, the disc simply
     * chases the mapped notch and locks on when it stops.  Only one move is
     * in flight at a time so a re-target never interrupts a move before it
     * crosses a detent (which is what made the old edge-counting version look
     * like it had "given up"). */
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
