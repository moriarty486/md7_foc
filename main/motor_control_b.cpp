/*
 * motor_control_b.cpp — Board B Motor Control API Implementation
 *
 * UART-facing APIs enqueue requests; each 1 kHz motor task exclusively
 * owns and mutates its BLDCMotor and associated control state.
 */
#include "motor_control_b.h"
#include "motor_cascade.h"
#include "hw/mt6701_ssi.h"
#include "esp_simplefoc.h"
#include "esp_timer.h"
#include "esp_log.h"
#include "nvs.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include <atomic>
#include <math.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

static const char *TAG = "MOTOR_CTRL";

/* ── Extern references to main.cpp globals (C++ linkage) ── */
extern BLDCMotor  motor0;
extern BLDCMotor  motor1;

/* MT6701 SSI encoders (owned by main.cpp) — read-only status in diagnostics. */
extern MT6701SSI  sensor0;
extern MT6701SSI  sensor1;

/* ── Extern reference to main.cpp zero-point calibration ── */
extern float s_angle_offset[2];

/* ── M0 note-tracking state owned by the M0 task ── */
extern bool  s_m0_auto_positioning;
extern float s_m0_auto_target_rad;
extern bool  s_m0_octave_frozen;
extern int64_t s_m0_override_ts;
extern bool  s_m0_new_target;

typedef enum {
    MOTOR_CMD_SET_MODE,
    MOTOR_CMD_SET_TORQUE,
    MOTOR_CMD_SET_VELOCITY,
    MOTOR_CMD_SET_VELOCITY_GAINS,
    MOTOR_CMD_HAPTIC,
    MOTOR_CMD_SET_DETENTS,
    MOTOR_CMD_SET_POSITION,
    MOTOR_CMD_SNAP_ZERO,
    MOTOR_CMD_BEAT_ADVANCE,
    MOTOR_CMD_OVERRIDE_POSITION,
    MOTOR_CMD_CLEAR_POSITION,
    MOTOR_CMD_MOVE_DELTA,
    MOTOR_CMD_CAPTURE_ZERO,
    MOTOR_CMD_SET_LIMITS,
    MOTOR_CMD_ESTOP,
} motor_command_type_t;

typedef struct {
    motor_command_type_t type;
    motor_mode_t mode;
    int8_t signed_value;
    uint16_t value_u16;
    uint16_t value_u16b;   /* second stage: e.g. the upper limit */
    uint32_t duration_ms;
    float value_float;
    /* Velocity-loop gains; NAN means "leave unchanged". */
    float gain_p;
    float gain_i;
    float gain_d;
    float gain_lpf_tf;
    float gain_ramp;
    TaskHandle_t notify_task;
} motor_command_t;

typedef enum {
    POSITION_SOURCE_TRACK,
    POSITION_SOURCE_SNAP,
    POSITION_SOURCE_SPRING_RETURN,
    POSITION_SOURCE_OVERRIDE,
    POSITION_SOURCE_DELTA,
} position_source_t;

#define MOTOR_COMMAND_QUEUE_DEPTH 32
#define SNAP_TIMEOUT_US          5000000LL
#define SNAP_SETTLE_US            200000LL
#define SNAP_ANGLE_TOL_RAD       (2.0f * (float)M_PI / 180.0f)
#define SNAP_ANGLE_EXIT_RAD      (3.0f * (float)M_PI / 180.0f)
#define SNAP_VELOCITY_ENTER_RAD_S 0.50f
#define SNAP_VELOCITY_EXIT_RAD_S  0.75f

/* GB2205 + aluminum-disc outer position loop. SimpleFOC still owns FOC
 * commutation; this bounded voltage-torque controller replaces the port's
 * runaway angle/velocity cascade. The sign matches the hardware-proven
 * detent spring: positive torque increases direction-corrected shaft_angle. */
#define POSITION_ANGLE_TO_VEL       8.00f
#define POSITION_VELOCITY_LIMIT     5.00f
#define POSITION_VELOCITY_KP        0.45f
#define POSITION_VELOCITY_KI        0.80f
#define POSITION_INTEGRAL_LIMIT_V   0.25f
#define POSITION_OUTPUT_LIMIT_V     1.40f
#define POSITION_OUTPUT_RAMP_UP_V_S 50.00f
#define POSITION_SPRING_KP_V_RAD 2.45f
#define POSITION_SPRING_DAMPING_V_RAD_S 0.05f

#define VELOCITY_TARGET_LIMIT_RAD_S 6.0f
/* Voltage ceiling for the velocity loop.  Raised from 1.40 V: after a hold the
 * only thing that spins the disc back up is P*error, so the ceiling has to sit
 * above that push or the catch-up clips.  Still far below the 4.5 V torque-mode
 * limit, and the release anti-windup keeps it from being held on. */
#define VELOCITY_OUTPUT_LIMIT_V     2.00f
/* Stock SimpleFOC velocity gains (P=0.2/I=20) assume a CURRENT-mode inner
 * loop; here the PID output is the phase voltage into an inertia-dominated
 * load, so I=20 put the integral crossover at ~360 rad/s -- well past the
 * LPF_velocity pole (1/0.01 s = 100 rad/s) -- and the loop limit-cycled
 * rail-to-rail at ~1 Hz (measured 2026-09-12).  I/P must stay near 1 rad/s.
 * P is set by the snap-back requirement: released from a stall at 0 rad/s the
 * push is P*3.49, so 0.45 gives ~1.57 V of catch-up instead of the old 0.7 V
 * (~2.5x faster spin-up) without ringing.
 * Retune live over the serial Commander: P/I/D/F/R/S/X. */
#define VELOCITY_PID_P              0.45f
#define VELOCITY_PID_I              0.20f
#define VELOCITY_PID_D              0.00f
#define VELOCITY_OUTPUT_RAMP_V_S    1000.0f
#define VELOCITY_LPF_TF_S           0.01f
/* Held-platter detection: shaft nearly stopped while the commanded target is
 * still far away.  Used to discard PID windup at the instant the platter is
 * released -- see motor_control_run_velocity(). */
/* Hand overspeed (fast-forward nudge): see motor_control_run_velocity(). */
#define VELOCITY_OVERRUN_ERROR_RAD_S 1.00f
#define VELOCITY_HELD_SPEED_RAD_S   0.50f
#define VELOCITY_HELD_ERROR_RAD_S   1.00f
/* How close the loop must get to the target before the held-platter detector
 * is armed.  A start from rest passes through the held band (speed below
 * VELOCITY_HELD_SPEED_RAD_S while the error is still large) by construction;
 * treating that as "released from a hold" reset the PID at 0.5 rad/s and
 * wiped the learned DJ hold-voltage precharge, so every resume crawled back
 * to 33 1/3 RPM over ~10 s.  Only a loop that has actually reached speed can
 * be "held". */
#define VELOCITY_AT_SPEED_ERROR_RAD_S 0.15f

/* Telemetry-only speed smoothing.  The shaft velocity in the status frame is
 * what Board A maps to the DJ deck's playback rate, and this vendored
 * SimpleFOC publishes the raw 1 kHz estimator (move() reads shaftVelocity()
 * straight into shaft_velocity; LPF_velocity is never applied).  At 200 deg/s
 * the MT6701's 0.022 deg/count quantisation makes each single-sample estimate
 * good to only ~5%, which lands in the audio as pitch flutter.  One-pole,
 * ~50 ms at the 1 kHz publish cadence: the control loop keeps using the raw
 * estimate, and a hand-scratch still feels immediate.  The DJ readout watched
 * through [DJDBG] should show x=1.0000 +-0.5% instead of swinging ~1.03/0.95. */
#define VELOCITY_TELEMETRY_TAU_S    0.05f
#define VELOCITY_TELEMETRY_ALPHA    (0.001f / (0.001f + VELOCITY_TELEMETRY_TAU_S))

/* FOC alignment makes voltage.q follow direction-corrected shaft coordinates.
 * Both motors use this convention; the prior stable detent implementation and
 * the latest signed runaway trace confirm negative Uq produced negative shaft
 * velocity. Keep these explicit for board-revision phase wiring changes. */
static constexpr int8_t MOTOR_TORQUE_SIGN[2] = { 1, 1 };

static QueueHandle_t s_command_queue[2] = { NULL, NULL };
static std::atomic<bool> s_system_fault{false};
static std::atomic<uint8_t> s_mode[2] = {
    (uint8_t)MOTOR_MODE_DETENT,
    (uint8_t)MOTOR_MODE_DETENT,
};
static std::atomic<uint16_t> s_detents[2] = { 5, 5 };
static std::atomic<float> s_angle_deg[2] = { 0.0f, 0.0f };
static std::atomic<float> s_velocity_rad_s[2] = { 0.0f, 0.0f };
static float s_velocity_publish_rad_s[2] = { 0.0f, 0.0f };
static std::atomic<uint32_t> s_motion_sequence[2] = { 0, 0 };
static std::atomic<float> s_calibration_candidate[2] = { 0.0f, 0.0f };
static std::atomic<float> s_calibration_commit_offset[2] = { 0.0f, 0.0f };
static std::atomic<uint32_t> s_calibration_commit_generation{0};
static std::atomic<uint32_t> s_calibration_applied_generation[2] = { 0, 0 };

/* Position state is read and written only by the corresponding motor task. */
static float s_position_target_cal_rad[2] = { 0.0f, 0.0f };
static float s_position_target_raw_rad[2] = { 0.0f, 0.0f };
static bool s_position_active[2] = { false, false };
static bool s_position_angle_engaged[2] = { false, false };
static bool s_position_manual_override[2] = { false, false };
static position_source_t s_position_source[2] = {
    POSITION_SOURCE_TRACK, POSITION_SOURCE_TRACK
};
static int64_t s_position_started_at[2] = { 0, 0 };
static int64_t s_position_timeout_at[2] = { 0, 0 };
static int64_t s_position_settle_since[2] = { 0, 0 };
static std::atomic<bool> s_snap_completed_ok[2] = { false, false };
static bool s_snap_settle_notified[2] = { false, false };
static std::atomic<bool> s_snap_group_validated[2] = { false, false };
static float s_position_integral_v[2] = { 0.0f, 0.0f };
static float s_position_output_v[2] = { 0.0f, 0.0f };
static int64_t s_position_update_at[2] = { 0, 0 };
static int64_t s_position_release_at[2] = { 0, 0 };
static TaskHandle_t s_position_notify_task[2] = { NULL, NULL };
static int64_t s_position_kick_until[2] = { 0, 0 };
static float s_position_kick_voltage[2] = { 0.0f, 0.0f };
static bool s_commanded_torque_active[2] = { false, false };

/* ── Soft ends for a knob ───────────────────────
 * Board A only says where the ends are; the spring that stops the knob is
 * computed here, at 1 kHz, on an *unwrapped* position.  That is the only
 * place the direction past the 0/360 seam is unambiguous: with a plain angle
 * there is no way to tell "just past full" from "just below zero". */
/* Stiff enough to beat the detent law: its spring peaks at 1.1 V, so a couple
 * of degrees past the limit has to be well above that or the knob simply
 * pushes through the wall. */
#define LIMIT_KP_V_RAD      45.0f   /* push-back per radian past the end   */
/* Heavily damped on purpose: a stiff, lightly damped wall flings the knob
 * back through the end detent and it gets captured a whole detent short
 * (which read as 99 % at full volume). */
#define LIMIT_KD_V_RAD_S     1.20f
#define LIMIT_MAX_V          3.00f
#define LIMIT_POS_RAD       (2.0f * (float)M_PI)

static uint16_t s_limit_lo_cd[2]  = { 0, 0 };
static uint16_t s_limit_hi_cd[2]  = { 0, 0 };
static bool     s_limit_on[2]     = { false, false };
static float    s_limit_pos_rad[2] = { 0.0f, 0.0f };  /* unwrapped position */
static float    s_limit_prev[2]    = { 0.0f, 0.0f };
static bool     s_limit_valid[2]   = { false, false };
static float s_commanded_torque_voltage[2] = { 0.0f, 0.0f };
static bool s_velocity_active[2] = { false, false };
static float s_velocity_target_rad_s[2] = { 0.0f, 0.0f };
/* True while the disc is being held against the commanded spin. */
static bool s_velocity_held[2] = { false, false };
static bool s_velocity_at_speed[2] = { false, false };
static bool s_velocity_overrun[2] = { false, false };
/* Velocity-loop gains, seeded from the VELOCITY_* constants above and
 * adjustable at runtime for bench tuning.  Only the owning motor task
 * reads or writes these. */
static float s_velocity_pid_p[2] = { VELOCITY_PID_P, VELOCITY_PID_P };
static float s_velocity_pid_i[2] = { VELOCITY_PID_I, VELOCITY_PID_I };
static float s_velocity_pid_d[2] = { VELOCITY_PID_D, VELOCITY_PID_D };
static float s_velocity_lpf_tf[2] = { VELOCITY_LPF_TF_S, VELOCITY_LPF_TF_S };
static float s_velocity_ramp[2] = { VELOCITY_OUTPUT_RAMP_V_S, VELOCITY_OUTPUT_RAMP_V_S };
static bool s_estopped[2] = { false, false };

static BLDCMotor *motor_for(uint8_t motor_idx)
{
    return motor_idx == 0 ? &motor0 : &motor1;
}

/* ── User frame (what the hands and Board A see) ───────────────────────
 * Both knobs were developed and tuned on the reference phase wiring, where
 * FOC alignment reported MOTOR_USER_DIR for every motor.  Swapping any two
 * motor phase wires flips sensor_direction, which mirrors the FOC frame:
 * the wheel would count backwards and the platter would spin the wrong way.
 * The application therefore lives in the *user* frame
 *
 *      u = sign·φ − off        sign = user_sign, φ = shaft_angle,
 *                              off = s_angle_offset (calibration)
 *
 * and only the sensor/actuator seams convert.  As an affine map it is its
 * own inverse, so in the calibrated angle c = φ − off:
 *
 *      u = sign·c + (sign−1)·off
 *
 * With the reference wiring (sign = +1, k = 0) every conversion below is the
 * identity, so an unswapped motor behaves exactly as it did before.      */
static constexpr int8_t MOTOR_USER_DIR[2] = { -1, -1 };

int8_t motor_control_user_sign(uint8_t motor_idx)
{
    if (motor_idx > 1) return 1;
    int8_t d = (int8_t)motor_for(motor_idx)->sensor_direction;
    if (d != 1 && d != -1) return 1;      /* alignment not done yet */
    return (d == MOTOR_USER_DIR[motor_idx]) ? 1 : -1;
}

/** Convert a calibrated FOC angle into the user frame (and back — the map
 *  is its own inverse).  See the frame comment above. */
float motor_control_user_from_cal(uint8_t motor_idx, float cal_rad)
{
    int8_t sign = motor_control_user_sign(motor_idx);
    if (sign == 1) return cal_rad;
    return -cal_rad - 2.0f * s_angle_offset[motor_idx];
}

static bool queue_command(uint8_t motor_idx, const motor_command_t *command)
{
    if (motor_idx > 1 || !s_command_queue[motor_idx]) return false;
    if (s_system_fault.load(std::memory_order_acquire) &&
        command->type != MOTOR_CMD_ESTOP) return false;
    if (xQueueSend(s_command_queue[motor_idx], command, 0) != pdTRUE) {
        ESP_LOGW(TAG, "Motor %u command queue full (cmd=%u)", motor_idx,
                 (unsigned)command->type);
        return false;
    }
    return true;
}

void motor_control_latch_fault(void)
{
    s_system_fault.store(true, std::memory_order_release);
}

bool motor_control_system_faulted(void)
{
    return s_system_fault.load(std::memory_order_acquire);
}

esp_err_t motor_control_init(void)
{
    for (int i = 0; i < 2; i++) {
        if (s_command_queue[i]) continue;
        s_command_queue[i] = xQueueCreate(MOTOR_COMMAND_QUEUE_DEPTH,
                                           sizeof(motor_command_t));
        if (!s_command_queue[i]) {
            for (int j = 0; j < i; j++) {
                vQueueDelete(s_command_queue[j]);
                s_command_queue[j] = NULL;
            }
            return ESP_ERR_NO_MEM;
        }
    }
    return ESP_OK;
}

/* ─────────────────────────────────────────────────
 *  Motor mode switching
 * ───────────────────────────────────────────────── */
void motor_control_set_mode(uint8_t motor_idx, motor_mode_t mode)
{
    if (motor_idx > 1) {
        ESP_LOGW(TAG, "Invalid motor index: %u", motor_idx);
        return;
    }
    if (mode > MOTOR_MODE_FINE_DETENT) {   /* last valid motor_mode_t */
        ESP_LOGW(TAG, "Invalid mode: %u", (unsigned)mode);
        return;
    }

    motor_command_t command = {};
    command.type = MOTOR_CMD_SET_MODE;
    command.mode = mode;
    queue_command(motor_idx, &command);
}

void motor_control_manual_override_to_detent(uint8_t motor_idx)
{
    if (motor_idx > 1) return;
    motor_command_t command = {};
    command.type = MOTOR_CMD_SET_MODE;
    command.mode = MOTOR_MODE_DETENT;
    command.signed_value = 1;  /* preserve M0 grab timestamp */
    queue_command(motor_idx, &command);
}

motor_mode_t motor_control_get_mode(uint8_t motor_idx)
{
    if (motor_idx > 1) return MOTOR_MODE_FREE_SPIN;
    return (motor_mode_t)s_mode[motor_idx].load(std::memory_order_acquire);
}

/* ─────────────────────────────────────────────────
 *  Torque control
 * ───────────────────────────────────────────────── */
void motor_control_set_torque(uint8_t motor_idx, int8_t torque_pct)
{
    if (motor_idx > 1) return;

    motor_command_t command = {};
    command.type = MOTOR_CMD_SET_TORQUE;
    /* Board A asks for torque in the user frame (which way the knob should
     * be pushed); the actuator needs it in the FOC frame. */
    command.signed_value = (int8_t)(motor_control_user_sign(motor_idx) *
                                    torque_pct);
    queue_command(motor_idx, &command);
}

void motor_control_set_velocity(uint8_t motor_idx, float velocity_rad_s)
{
    if (motor_idx > 1 || !isfinite(velocity_rad_s)) return;
    motor_command_t command = {};
    command.type = MOTOR_CMD_SET_VELOCITY;
    command.value_float = fmaxf(-VELOCITY_TARGET_LIMIT_RAD_S,
                                fminf(VELOCITY_TARGET_LIMIT_RAD_S,
                                      velocity_rad_s));
    queue_command(motor_idx, &command);
}

void motor_control_set_velocity_gains(uint8_t motor_idx, float p, float i,
                                      float d, float lpf_tf, float output_ramp)
{
    if (motor_idx > 1) return;
    motor_command_t command = {};
    command.type = MOTOR_CMD_SET_VELOCITY_GAINS;
    /* NAN = leave that field alone. */
    command.gain_p = isfinite(p) ? fmaxf(0.0f, p) : NAN;
    command.gain_i = isfinite(i) ? fmaxf(0.0f, i) : NAN;
    command.gain_d = isfinite(d) ? fmaxf(0.0f, d) : NAN;
    command.gain_lpf_tf = isfinite(lpf_tf) ? fmaxf(0.0f, lpf_tf) : NAN;
    command.gain_ramp = isfinite(output_ramp) ? fmaxf(1.0f, output_ramp) : NAN;
    queue_command(motor_idx, &command);
}

/* DJ deck platter: 33 1/3 RPM = 200 deg/s.  Board B owns this constant;
 * Board A only signals "deck playing / stopped".  Board A's scrub maths
 * still assumes this nominal speed, so keep the two in step. */
#define DJ_PLATTER_SPEED_RAD_S 3.4906585f

/* Learned steady-state drive voltage for the DJ platter speed.  Starting the
 * velocity loop from a reset integral crawls up at I*error ~ 0.7 V/s to the
 * 1.4 V limit and then takes ~10 s to settle the last 5% — the DJ deck,
 * being platter-master, faithfully follows that crawl and sounds ~5% slow
 * right after its start grace.  While settled we record the applied q
 * voltage and re-use it as the PID integral precharge on the next start, so
 * the platter reaches 33 1/3 RPM in about a second. */
static float    s_dj_hold_voltage[2] = { 0.0f, 0.0f };
static uint16_t s_dj_settle_cnt[2]   = { 0, 0 };
#define DJ_HOLD_SETTLE_TICKS 500   /* 0.5 s at the 1 kHz velocity loop */

void motor_control_set_dj_spin(uint8_t motor_idx, bool on)
{
    if (motor_idx > 1) return;
    /* "Spin" means forward as the user knows it — reflect into FOC so the
     * platter always turns the same way physically. */
    motor_control_set_velocity(
        motor_idx,
        (float)motor_control_user_sign(motor_idx) *
            (on ? DJ_PLATTER_SPEED_RAD_S : 0.0f));
    ESP_LOGI(TAG, "Motor %u DJ spin %s (%.2f rad/s)", motor_idx,
             on ? "START" : "STOP",
             (double)(on ? DJ_PLATTER_SPEED_RAD_S : 0.0f));
}

/* ─────────────────────────────────────────────────
 *  Haptic pulse (one-shot, self-clearing)
 * ───────────────────────────────────────────────── */
static int64_t s_haptic_pulse_until[2] = {0, 0};
static float   s_haptic_pulse_voltage[2] = {0.0f, 0.0f};

void motor_control_haptic_pulse(uint8_t motor_idx, int8_t strength)
{
    if (motor_idx > 1) return;
    motor_command_t command = {};
    command.type = MOTOR_CMD_HAPTIC;
    command.signed_value = strength;
    command.duration_ms = 15;
    queue_command(motor_idx, &command);
}

float motor_control_get_haptic_voltage(uint8_t motor_idx)
{
    if (motor_idx > 1) return 0.0f;
    if (esp_timer_get_time() > s_haptic_pulse_until[motor_idx]) {
        s_haptic_pulse_voltage[motor_idx] = 0.0f;
        return 0.0f;
    }
    return s_haptic_pulse_voltage[motor_idx];
}

/* ─────────────────────────────────────────────────
 *  Cascade nudge (torque flick → detent catches)
 * ───────────────────────────────────────────────── */
void motor_control_cascade_nudge(uint8_t motor_idx, int8_t direction, uint8_t strength)
{
    if (motor_idx > 1 || strength > 100) return;
    motor_command_t command = {};
    command.type = MOTOR_CMD_HAPTIC;
    command.signed_value = direction < 0 ? -(int8_t)strength : (int8_t)strength;
    command.duration_ms = 50;
    queue_command(motor_idx, &command);
}

/* ─────────────────────────────────────────────────
 *  Detent configuration
 * ───────────────────────────────────────────────── */
void motor_control_set_detents(uint8_t motor_idx, uint16_t detents)
{
    if (motor_idx > 1 || detents < 1 || detents > 360) return;
    motor_command_t command = {};
    command.type = MOTOR_CMD_SET_DETENTS;
    command.value_u16 = detents;
    queue_command(motor_idx, &command);
}

void motor_control_set_limits(uint8_t motor_idx, uint16_t lo_cd, uint16_t hi_cd)
{
    if (motor_idx > 1) return;
    /* Board A re-asserts the ends periodically (so a reboot here recovers),
     * so only log when something actually changes. */
    bool changed = s_limit_on[motor_idx] || lo_cd != s_limit_lo_cd[motor_idx] ||
                   hi_cd != s_limit_hi_cd[motor_idx];

    if (lo_cd >= hi_cd || hi_cd > 36000) {
        s_limit_on[motor_idx] = false;
        if (changed) ESP_LOGI(TAG, "Motor %u limits off", motor_idx);
        return;
    }
    s_limit_lo_cd[motor_idx] = lo_cd;
    s_limit_hi_cd[motor_idx] = hi_cd;
    s_limit_on[motor_idx]    = true;
    if (changed) {
        s_limit_valid[motor_idx] = false;   /* re-base on the next sample */
        ESP_LOGI(TAG, "Motor %u limits %u.%02u° .. %u.%02u°", motor_idx,
                 (unsigned)(lo_cd / 100), (unsigned)(lo_cd % 100),
                 (unsigned)(hi_cd / 100), (unsigned)(hi_cd % 100));
    }
}

/* Report the limited position: a knob held against an end must not read as
 * the far end of the scale.  The unwrapped position says which side it is on,
 * which a plain angle cannot (359° is either "just below 0" or "just above
 * 356"). */
bool motor_control_limits_clamp(uint8_t motor_idx, float *angle_deg)
{
    if (motor_idx > 1 || !angle_deg) return false;
    if (!s_limit_on[motor_idx] || !s_limit_valid[motor_idx]) return false;

    float pos_deg = s_limit_pos_rad[motor_idx] * 180.0f / (float)M_PI;
    float lo = (float)s_limit_lo_cd[motor_idx] / 100.0f;
    float hi = (float)s_limit_hi_cd[motor_idx] / 100.0f;

    if (pos_deg > hi)      { *angle_deg = hi; return true; }
    if (pos_deg < lo)      { *angle_deg = lo; return true; }
    return false;
}

void motor_control_limits_reset(uint8_t motor_idx)
{
    if (motor_idx > 1) return;
    s_limit_valid[motor_idx] = false;
}

/* Called from the detent law, once per control cycle.  Returns true and the
 * spring torque when the knob is outside its limits; false when it is free. */
bool motor_control_limits_torque(uint8_t motor_idx, float user_angle_rad,
                                 float user_velocity_rad_s, float *torque)
{
    if (motor_idx > 1 || !s_limit_on[motor_idx]) return false;

    /* The detent law hands us an angle wrapped to ±π, so 356° arrives as
     * -3.5°.  Everything below works in one turn [0, 2π) or a plain angle
     * would land on the wrong side of the limits. */
    float turn = user_angle_rad;
    while (turn < 0.0f)             turn += LIMIT_POS_RAD;
    while (turn >= LIMIT_POS_RAD)   turn -= LIMIT_POS_RAD;

    float lo_rad = (float)s_limit_lo_cd[motor_idx] * ((float)M_PI / 18000.0f);
    float hi_rad = (float)s_limit_hi_cd[motor_idx] * ((float)M_PI / 18000.0f);

    if (!s_limit_valid[motor_idx]) {
        /* First sample after a commanded move: the same physical position has
         * infinitely many unwrapped values, so take the one nearest the
         * allowed range.  359.8° is 0.2° below a 0° end, not 3.8° above a
         * 356° one, and picking wrong would drive the knob to the far end. */
        float best = turn, best_dist = 1e9f;
        for (int k = -1; k <= 1; k++) {
            float cand = turn + (float)k * LIMIT_POS_RAD;
            float d = (cand < lo_rad) ? (lo_rad - cand)
                    : (cand > hi_rad) ? (cand - hi_rad) : 0.0f;
            if (d < best_dist) { best_dist = d; best = cand; }
        }
        s_limit_prev[motor_idx]    = user_angle_rad;
        s_limit_pos_rad[motor_idx] = best;
        s_limit_valid[motor_idx]   = true;
    } else {
        float d = user_angle_rad - s_limit_prev[motor_idx];
        while (d >  (float)M_PI) d -= LIMIT_POS_RAD;
        while (d < -(float)M_PI) d += LIMIT_POS_RAD;
        s_limit_pos_rad[motor_idx] += d;
        s_limit_prev[motor_idx]     = user_angle_rad;
    }

    float pos = s_limit_pos_rad[motor_idx];

    if (pos >= lo_rad && pos <= hi_rad) {
        /* Inside: re-base to the canonical angle, so turning the knob round
         * several times cannot accumulate into a false excursion.  `turn` is
         * already normalised into [0, 2π). */
        s_limit_pos_rad[motor_idx] = turn;
        return false;
    }

    float err = (pos > hi_rad) ? (hi_rad - pos)
                               : (lo_rad - pos);        /* toward the limit */
    float t = LIMIT_KP_V_RAD * err - LIMIT_KD_V_RAD_S * user_velocity_rad_s;
    if (t >  LIMIT_MAX_V) t =  LIMIT_MAX_V;
    if (t < -LIMIT_MAX_V) t = -LIMIT_MAX_V;
    if (torque) *torque = t;
    return true;
}

uint16_t motor_control_get_detents(uint8_t motor_idx)
{
    if (motor_idx > 1) return 1;
    return s_detents[motor_idx].load(std::memory_order_acquire);
}

/* ─────────────────────────────────────────────────
 *  Target override (for cascade, bypasses detent)
 * ───────────────────────────────────────────────── */
bool motor_control_override_angle(uint8_t motor_idx, uint16_t centideg,
                                  uint32_t duration_ms)
{
    if (motor_idx > 1) return false;
    motor_command_t command = {};
    command.type = MOTOR_CMD_OVERRIDE_POSITION;
    command.value_u16 = centideg;
    command.duration_ms = duration_ms;
    return queue_command(motor_idx, &command);
}

void motor_control_override_clear(uint8_t motor_idx)
{
    if (motor_idx > 1) return;
    motor_command_t command = {};
    command.type = MOTOR_CMD_CLEAR_POSITION;
    queue_command(motor_idx, &command);
}

/* ─────────────────────────────────────────────────
 *  Angle readback
 * ───────────────────────────────────────────────── */
float motor_control_get_angle_deg(uint8_t motor_idx)
{
    if (motor_idx > 1) return 0.0f;
    return s_angle_deg[motor_idx].load(std::memory_order_acquire);
}

void motor_control_get_both_angles_deg(float *m0_deg, float *m1_deg)
{
    if (m0_deg) *m0_deg = motor_control_get_angle_deg(0);
    if (m1_deg) *m1_deg = motor_control_get_angle_deg(1);
}

void motor_control_publish_angle(uint8_t motor_idx, float raw_angle_rad)
{
    if (motor_idx > 1) return;
    /* Published for Board A: express angle and velocity in the user frame
     * so the UI sees the same numbers whichever way the phases are wired. */
    float deg = motor_control_user_from_cal(
                    motor_idx,
                    raw_angle_rad - s_angle_offset[motor_idx]) *
                180.0f / (float)M_PI;
    deg = fmodf(deg, 360.0f);
    if (deg < 0.0f) deg += 360.0f;
    /* Smooth the published velocity (telemetry only -- the control loop uses
     * motor->shaft_velocity directly).  Called from the 1 kHz motor task, so
     * the fixed alpha is ~50 ms; see VELOCITY_TELEMETRY_* above. */
    float v_raw = motor_for(motor_idx)->shaft_velocity;
    float v_ema = s_velocity_publish_rad_s[motor_idx] +
                  VELOCITY_TELEMETRY_ALPHA *
                  (v_raw - s_velocity_publish_rad_s[motor_idx]);
    s_velocity_publish_rad_s[motor_idx] = v_ema;
    s_motion_sequence[motor_idx].fetch_add(1, std::memory_order_acq_rel);
    s_angle_deg[motor_idx].store(deg, std::memory_order_relaxed);
    s_velocity_rad_s[motor_idx].store(
        (float)motor_control_user_sign(motor_idx) * v_ema,
        std::memory_order_relaxed);
    s_motion_sequence[motor_idx].fetch_add(1, std::memory_order_release);
}

bool motor_control_get_motion_snapshot(uint8_t motor_idx,
                                       float *angle_deg,
                                       float *velocity_rad_s)
{
    if (motor_idx > 1) return false;

    for (;;) {
        uint32_t before = s_motion_sequence[motor_idx].load(
            std::memory_order_acquire);
        if (before & 1U) continue;
        float angle = s_angle_deg[motor_idx].load(std::memory_order_relaxed);
        float velocity = s_velocity_rad_s[motor_idx].load(
            std::memory_order_relaxed);
        uint32_t after = s_motion_sequence[motor_idx].load(
            std::memory_order_acquire);
        if (before != after) continue;
        if (!isfinite(angle) || !isfinite(velocity)) return false;
        if (angle_deg) *angle_deg = angle;
        if (velocity_rad_s) *velocity_rad_s = velocity;
        return true;
    }
}

bool motor_control_get_diag(uint8_t motor_idx, uint8_t *field_status,
                            bool *sensor_healthy, float *angle_deg,
                            float *velocity_rad_s)
{
    if (motor_idx > 1) return false;
    MT6701SSI &sensor = (motor_idx == 0) ? sensor0 : sensor1;
    if (field_status) *field_status = sensor.getFieldStatus();
    if (sensor_healthy) *sensor_healthy = sensor.isHealthy();
    return motor_control_get_motion_snapshot(motor_idx, angle_deg, velocity_rad_s);
}

/* ─────────────────────────────────────────────────────────────────────
 *  Factory drive test — per-phase winding/drive response
 *
 *  The INA181 phase-current amplifiers are not fitted on this board, so
 *  resistance/inductance cannot be measured.
 *  Instead the test verifies that every phase can produce torque: the rotor
 *  is aligned to three stator orientations 120° (electrical) apart and each
 *  time is given the same rotor-referenced q-axis voltage step.  A healthy
 *  three-phase drive produces nearly identical peak speeds; a dead phase,
 *  open winding or stuck half-bridge makes one of the three measurements
 *  stand out (the remaining two phases carry the torque at a different
 *  angle each time).
 *
 *  Requires the FOC tasks to be parked (the driver is driven directly).
 * ───────────────────────────────────────────────────────────────────── */

#define DIAG_DRIVE_MIN_MRAD   80    /* displacement floor for a live phase */
#define DIAG_ALIGN_V        1.6f    /* d-axis voltage while aligning       */
#define DIAG_ALIGN_MS       200
#define DIAG_STEP_V         1.8f    /* q-axis voltage step                 */
#define DIAG_STEP_MS        150
#define DIAG_BRAKE_MS       40
#define DIAG_SETTLE_MS      600     /* max wait for the rotor to stop      */
#define DIAG_SETTLE_RAD     0.01f   /* "rotor holds still" drift / 50 ms  */

static volatile bool s_diag_hold[2] = { false, false };
static volatile bool s_diag_ack[2] = { false, false };

bool motor_control_diag_hold_active(uint8_t motor_idx)
{
    return motor_idx < 2 && s_diag_hold[motor_idx];
}

void motor_control_diag_hold_ack(uint8_t motor_idx)
{
    if (motor_idx < 2) s_diag_ack[motor_idx] = true;
}

/* Park both FOC tasks so the driver can be driven from this task. */
static bool diag_hold_begin(void)
{
    s_diag_ack[0] = false;
    s_diag_ack[1] = false;
    s_diag_hold[0] = true;
    s_diag_hold[1] = true;
    for (int waited = 0; waited < 200; waited += 5) {
        if (s_diag_ack[0] && s_diag_ack[1]) return true;
        vTaskDelay(pdMS_TO_TICKS(5));
    }
    s_diag_hold[0] = false;
    s_diag_hold[1] = false;
    ESP_LOGE(TAG, "DIAG drive: FOC tasks did not park (m0=%d m1=%d)",
             (int)s_diag_ack[0], (int)s_diag_ack[1]);
    return false;
}

static void diag_hold_end(void)
{
    s_diag_hold[0] = false;
    s_diag_hold[1] = false;
    vTaskDelay(pdMS_TO_TICKS(5));
}

static float diag_wrap_pi(float angle)
{
    while (angle > (float)M_PI) angle -= 2.0f * (float)M_PI;
    while (angle < -(float)M_PI) angle += 2.0f * (float)M_PI;
    return angle;
}

/* Angular displacement (rad) produced by one align + voltage-step cycle.
 * Displacement integrates the torque over the step and, unlike the sensor's
 * velocity estimate, is immune to differentiation spikes. */
static float diag_drive_step(BLDCMotor *motor, MT6701SSI &sensor,
                             float align_angle_rad)
{
    uint32_t t = (uint32_t)(esp_timer_get_time() / 1000);
    while ((uint32_t)(esp_timer_get_time() / 1000) - t < DIAG_ALIGN_MS) {
        motor->loopFOC();
        motor->setPhaseVoltage(0.0f, DIAG_ALIGN_V, align_angle_rad);
        vTaskDelay(pdMS_TO_TICKS(1));
    }
    /* Keep aligning until the rotor holds still (50 ms angle drift). */
    t = (uint32_t)(esp_timer_get_time() / 1000);
    for (;;) {
        const float a0 = sensor.getAngle();
        motor->loopFOC();
        motor->setPhaseVoltage(0.0f, DIAG_ALIGN_V, align_angle_rad);
        vTaskDelay(pdMS_TO_TICKS(50));
        motor->loopFOC();
        motor->setPhaseVoltage(0.0f, DIAG_ALIGN_V, align_angle_rad);
        const float drift = fabsf(diag_wrap_pi(sensor.getAngle() - a0));
        if (drift < DIAG_SETTLE_RAD || (uint32_t)(esp_timer_get_time() / 1000) - t
                                      >= DIAG_SETTLE_MS) {
            break;
        }
    }

    float disp = 0.0f;
    float prev = sensor.getAngle();
    const uint32_t t_step = (uint32_t)(esp_timer_get_time() / 1000);
    while ((uint32_t)(esp_timer_get_time() / 1000) - t_step < DIAG_STEP_MS) {
        motor->target = DIAG_STEP_V;
        motor->loopFOC();                   /* sensor + electrical angle     */
        motor->move();                      /* app path: applies the voltage  */
        const float a = sensor.getAngle();
        disp += diag_wrap_pi(a - prev);
        prev = a;
        vTaskDelay(pdMS_TO_TICKS(1));
    }

    motor->loopFOC();
    motor->setPhaseVoltage(0.0f, 0.0f, motor->electrical_angle);
    vTaskDelay(pdMS_TO_TICKS(DIAG_BRAKE_MS));

    return fabsf(disp);
}

bool motor_control_measure_drive(uint8_t motor_idx, uint8_t *ok_bits,
                                 uint16_t *resp_mrad_s)
{
    if (motor_idx > 1) return false;
    if (ok_bits) *ok_bits = 0;
    if (resp_mrad_s) {
        resp_mrad_s[0] = resp_mrad_s[1] = resp_mrad_s[2] = 0;
    }

    BLDCMotor *motor = motor_for(motor_idx);
    if (!motor || !motor->driver) return false;

    if (!diag_hold_begin()) return false;
    motor->enable();
    const MotionControlType ctrl_save = motor->controller;
    motor->controller = MotionControlType::torque;

    MT6701SSI &sensor = (motor_idx == 0) ? sensor0 : sensor1;
    motor->loopFOC();
    const float base_angle = motor->electrical_angle;
    uint8_t bits = 0;
    uint16_t out[3] = { 0, 0, 0 };
    for (int k = 0; k < 3; k++) {
        const float align = base_angle + (2.0f * (float)M_PI / 3.0f) * (float)k;
        const float disp = diag_drive_step(motor, sensor, align);
        if (disp > 0.0f) {
            const float mrad = disp * 1000.0f;
            out[k] = (mrad > 65535.0f) ? 65535 : (uint16_t)mrad;
            if (out[k] >= DIAG_DRIVE_MIN_MRAD) bits |= (uint8_t)(1u << k);
        }
    }

    motor->controller = ctrl_save;
    motor->enable();
    diag_hold_end();

    ESP_LOGI(TAG, "DIAG drive M%u: disp1=%u disp2=%u disp3=%u mrad ok=0x%X",
             (unsigned)motor_idx, (unsigned)out[0], (unsigned)out[1],
             (unsigned)out[2], (unsigned)bits);
    if (ok_bits) *ok_bits = bits;
    if (resp_mrad_s) {
        resp_mrad_s[0] = out[0];
        resp_mrad_s[1] = out[1];
        resp_mrad_s[2] = out[2];
    }
    return true;
}

static float wrap_2pi(float angle)
{
    angle = fmodf(angle, 2.0f * (float)M_PI);
    if (angle < 0.0f) angle += 2.0f * (float)M_PI;
    return angle;
}

static float wrap_pi(float angle)
{
    while (angle > (float)M_PI) angle -= 2.0f * (float)M_PI;
    while (angle < -(float)M_PI) angle += 2.0f * (float)M_PI;
    return angle;
}

static void configure_torque_owned(uint8_t motor_idx, float target)
{
    BLDCMotor *motor = motor_for(motor_idx);
    motor->controller = MotionControlType::torque;
    motor->torque_controller = TorqueControlType::voltage;
    motor->voltage_limit = 4.5f;
    motor->target = (float)MOTOR_TORQUE_SIGN[motor_idx] * target;
}

float motor_control_apply_polarity(uint8_t motor_idx, float coordinate_voltage)
{
    if (motor_idx > 1) return 0.0f;
    return (float)MOTOR_TORQUE_SIGN[motor_idx] * coordinate_voltage;
}

static void clear_position_owned(uint8_t motor_idx)
{
    s_position_active[motor_idx] = false;
    s_position_angle_engaged[motor_idx] = false;
    s_position_manual_override[motor_idx] = false;
    s_position_started_at[motor_idx] = 0;
    s_position_timeout_at[motor_idx] = 0;
    s_position_settle_since[motor_idx] = 0;
    s_snap_settle_notified[motor_idx] = false;
    s_position_integral_v[motor_idx] = 0.0f;
    s_position_output_v[motor_idx] = 0.0f;
    s_position_update_at[motor_idx] = 0;
    s_position_release_at[motor_idx] = 0;
    s_position_notify_task[motor_idx] = NULL;
    s_position_kick_until[motor_idx] = 0;
    s_position_kick_voltage[motor_idx] = 0.0f;
    if (motor_idx == 0) s_m0_auto_positioning = false;
}

static void engage_position_owned(uint8_t motor_idx)
{
    BLDCMotor *motor = motor_for(motor_idx);
    motor->controller = MotionControlType::torque;
    motor->torque_controller = TorqueControlType::voltage;
    motor->target = 0.0f;
    s_position_angle_engaged[motor_idx] = true;
}

static void arm_position_raw_owned(uint8_t motor_idx, float target_raw,
                                   float target_cal, uint32_t duration_ms,
                                   position_source_t source,
                                   float kick_voltage, uint32_t kick_ms,
                                   TaskHandle_t notify_task = NULL)
{
    BLDCMotor *motor = motor_for(motor_idx);
    s_velocity_active[motor_idx] = false;
    float previous_output = motor->controller == MotionControlType::torque
        ? motor->target * (float)MOTOR_TORQUE_SIGN[motor_idx] : 0.0f;
    s_position_target_raw_rad[motor_idx] = target_raw;
    s_position_target_cal_rad[motor_idx] = wrap_2pi(target_cal);
    int64_t now = esp_timer_get_time();
    s_position_active[motor_idx] = true;
    s_position_manual_override[motor_idx] = (source == POSITION_SOURCE_TRACK);
    s_position_source[motor_idx] = source;
    s_position_started_at[motor_idx] = now;
    s_position_timeout_at[motor_idx] = source == POSITION_SOURCE_SNAP
        ? now + SNAP_TIMEOUT_US : 0;
    s_position_settle_since[motor_idx] = 0;
    s_position_integral_v[motor_idx] = 0.0f;
    s_position_output_v[motor_idx] = previous_output;
    s_position_update_at[motor_idx] = now;
    if (source == POSITION_SOURCE_SNAP) {
        s_snap_completed_ok[motor_idx].store(false, std::memory_order_release);
        s_snap_settle_notified[motor_idx] = false;
        s_snap_group_validated[motor_idx].store(false,
                                                 std::memory_order_release);
    }
    s_position_release_at[motor_idx] = duration_ms == 0
        ? 0 : now + (int64_t)duration_ms * 1000;
    s_position_notify_task[motor_idx] = notify_task;
    s_position_kick_until[motor_idx] = kick_ms == 0
        ? 0 : esp_timer_get_time() + (int64_t)kick_ms * 1000;
    s_position_kick_voltage[motor_idx] = kick_voltage;
    s_position_angle_engaged[motor_idx] = false;
    s_commanded_torque_active[motor_idx] = false;
    s_estopped[motor_idx] = false;
    if (kick_ms > 0) {
        configure_torque_owned(motor_idx, kick_voltage);
        s_position_output_v[motor_idx] = kick_voltage;
    } else {
        engage_position_owned(motor_idx);
    }

    if (motor_idx == 0 && source == POSITION_SOURCE_TRACK) {
        s_m0_auto_positioning = true;
        s_m0_octave_frozen = true;
        /* The grab detector compares against the live user angle. */
        s_m0_auto_target_rad = motor_control_user_from_cal(
            motor_idx, s_position_target_cal_rad[motor_idx]);
        s_m0_new_target = true;
    }
}

static void arm_position_calibrated_owned(uint8_t motor_idx, float target_cal,
                                          uint32_t duration_ms,
                                          position_source_t source,
                                          float kick_voltage, uint32_t kick_ms,
                                          TaskHandle_t notify_task = NULL)
{
    BLDCMotor *motor = motor_for(motor_idx);
    float target = wrap_2pi(target_cal);
    float current_cal = wrap_2pi(motor->shaft_angle - s_angle_offset[motor_idx]);
    float diff = wrap_pi(target - current_cal);
    arm_position_raw_owned(motor_idx, motor->shaft_angle + diff, target,
                           duration_ms, source, kick_voltage, kick_ms,
                           notify_task);
}

/** Position command in the user frame (Board A angles, cascade targets, the
 *  calibrated-zero snap).  Converts through motor_control_user_from_cal,
 *  which is the identity on the reference wiring. */
static void arm_position_user_owned(uint8_t motor_idx, float target_user,
                                    uint32_t duration_ms,
                                    position_source_t source,
                                    float kick_voltage, uint32_t kick_ms,
                                    TaskHandle_t notify_task = NULL)
{
    /* A commanded move is not a turn: the limit tracker must re-base, or the
     * travel across the scale would read as one huge excursion past an end. */
    motor_control_limits_reset(motor_idx);

    arm_position_calibrated_owned(
        motor_idx, wrap_2pi(motor_control_user_from_cal(motor_idx, target_user)),
        duration_ms, source, kick_voltage, kick_ms, notify_task);
}

static void apply_mode_owned(uint8_t motor_idx, motor_mode_t mode)
{
    clear_position_owned(motor_idx);
    s_velocity_active[motor_idx] = false;
    s_velocity_target_rad_s[motor_idx] = 0.0f;
    s_velocity_held[motor_idx] = false;
    s_velocity_at_speed[motor_idx] = false;
    s_commanded_torque_active[motor_idx] = false;
    s_estopped[motor_idx] = false;
    s_mode[motor_idx].store((uint8_t)mode, std::memory_order_release);
    configure_torque_owned(motor_idx, 0.0f);

    if (motor_idx == 0) {
        s_m0_octave_frozen = false;
        s_m0_override_ts = 0;
    }

    if (mode == MOTOR_MODE_SPRING_RETURN) {
        /* Spring back to the calibrated zero — in the user frame. */
        arm_position_user_owned(motor_idx, 0.0f, 0,
                                POSITION_SOURCE_SPRING_RETURN, 0.0f, 0);
    }

    ESP_LOGI(TAG, "Motor %u mode=%u", motor_idx, (unsigned)mode);
}

void motor_control_process_commands(uint8_t motor_idx)
{
    if (motor_idx > 1 || !s_command_queue[motor_idx]) return;
    if (motor_control_system_faulted()) {
        xQueueReset(s_command_queue[motor_idx]);
        return;
    }

    uint32_t commit_generation =
        s_calibration_commit_generation.load(std::memory_order_acquire);
    if (s_calibration_applied_generation[motor_idx].load(
            std::memory_order_relaxed) != commit_generation) {
        clear_position_owned(motor_idx);
        s_commanded_torque_active[motor_idx] = false;
        configure_torque_owned(motor_idx, 0.0f);
        s_angle_offset[motor_idx] = s_calibration_commit_offset[motor_idx].load(
            std::memory_order_acquire);
        motor_control_publish_angle(motor_idx, motor_for(motor_idx)->shaft_angle);
        s_calibration_applied_generation[motor_idx].store(
            commit_generation, std::memory_order_release);
    }

    motor_command_t command;
    while (xQueueReceive(s_command_queue[motor_idx], &command, 0) == pdTRUE) {
        BLDCMotor *motor = motor_for(motor_idx);
        switch (command.type) {
        case MOTOR_CMD_SET_MODE: {
            int64_t grab_timestamp = s_m0_override_ts;
            if (s_position_active[motor_idx] &&
                s_position_source[motor_idx] == POSITION_SOURCE_SNAP) {
                if (s_snap_group_validated[motor_idx].load(
                        std::memory_order_acquire)) {
                    /* Startup barrier validated this motor while it was held
                     * at zero. Board A's first real mode now owns it. */
                    apply_mode_owned(motor_idx, command.mode);
                } else {
                    /* A mode arrived during motion: defer it until the snap
                     * settles instead of cancelling the position command. */
                    s_mode[motor_idx].store((uint8_t)command.mode,
                                            std::memory_order_release);
                }
                break;
            }
            apply_mode_owned(motor_idx, command.mode);
            if (motor_idx == 0 && command.signed_value != 0) {
                s_m0_override_ts = grab_timestamp;
            }
            break;
        }
        case MOTOR_CMD_SET_TORQUE:
            if (s_position_active[motor_idx] &&
                s_position_source[motor_idx] == POSITION_SOURCE_SNAP &&
                !s_snap_group_validated[motor_idx].load(
                    std::memory_order_acquire)) break;
            clear_position_owned(motor_idx);
            s_velocity_active[motor_idx] = false;
            if (motor_idx == 0) s_m0_octave_frozen = false;
            s_estopped[motor_idx] = false;
            s_commanded_torque_active[motor_idx] = true;
            s_commanded_torque_voltage[motor_idx] =
                (float)command.signed_value * 0.045f;
            configure_torque_owned(motor_idx,
                                   s_commanded_torque_voltage[motor_idx]);
            break;
        case MOTOR_CMD_SET_VELOCITY: {
            const bool was_active = s_velocity_active[motor_idx];
            const float prev_target = s_velocity_target_rad_s[motor_idx];
            const float speed_now = motor->shaft_velocity;
            clear_position_owned(motor_idx);
            s_commanded_torque_active[motor_idx] = false;
            s_estopped[motor_idx] = false;
            s_velocity_target_rad_s[motor_idx] = command.value_float;
            s_velocity_active[motor_idx] = fabsf(command.value_float) > 0.01f;
            s_velocity_held[motor_idx] = false;
            s_velocity_overrun[motor_idx] = false;
            s_velocity_at_speed[motor_idx] = false;
            if (s_velocity_active[motor_idx]) {
                motor->controller = MotionControlType::velocity;
                motor->torque_controller = TorqueControlType::voltage;
                motor->PID_velocity.P = s_velocity_pid_p[motor_idx];
                motor->PID_velocity.I = s_velocity_pid_i[motor_idx];
                motor->PID_velocity.D = s_velocity_pid_d[motor_idx];
                motor->PID_velocity.output_ramp = s_velocity_ramp[motor_idx];
                motor->PID_velocity.limit = VELOCITY_OUTPUT_LIMIT_V;
                motor->PID_velocity.reset();
                /* Precharge with the learned DJ hold voltage: without it the
                 * platter crawls up for ~10 s and the platter-master deck
                 * sounds slow while it does.  Harmless for other targets. */
                if (fabsf(fabsf(command.value_float) -
                          DJ_PLATTER_SPEED_RAD_S) < 0.1f &&
                    fabsf(s_dj_hold_voltage[motor_idx]) > 0.05f) {
                    motor->PID_velocity.set_integral(
                        command.value_float > 0.0f
                            ? fabsf(s_dj_hold_voltage[motor_idx])
                            : -fabsf(s_dj_hold_voltage[motor_idx]));
                }
                motor->LPF_velocity.Tf = s_velocity_lpf_tf[motor_idx];
                motor->voltage_limit = VELOCITY_OUTPUT_LIMIT_V;
                motor->velocity_limit = VELOCITY_TARGET_LIMIT_RAD_S;
                motor->target = command.value_float;
            } else {
                /* Stopping the DJ platter: remember the drive voltage it
                 * was holding, so the next start precharges from that even
                 * when the steady-state learner has not run long enough yet
                 * (short first play, then pause and resume). */
                if (was_active && fabsf(prev_target - speed_now) < 0.5f &&
                    fabsf(fabsf(prev_target) -
                          DJ_PLATTER_SPEED_RAD_S) < 0.1f &&
                    fabsf(motor->PID_velocity.get_integral()) > 0.05f) {
                    /* The PID integral is the drive voltage being held; the
                     * output voltage also carries the noisy proportional
                     * term, so precharge from the integral alone. */
                    s_dj_hold_voltage[motor_idx] =
                        fabsf(motor->PID_velocity.get_integral());
                }
                configure_torque_owned(motor_idx, 0.0f);
            }
            ESP_LOGI(TAG, "Motor %u velocity target=%.2f rad/s", motor_idx,
                     (double)command.value_float);
            break;
        }
        case MOTOR_CMD_SET_VELOCITY_GAINS:
            /* Any NAN field is left unchanged, so one knob can be tuned
             * at a time.  A live loop re-applies and resets the PID. */
            if (isfinite(command.gain_p)) s_velocity_pid_p[motor_idx] = command.gain_p;
            if (isfinite(command.gain_i)) s_velocity_pid_i[motor_idx] = command.gain_i;
            if (isfinite(command.gain_d)) s_velocity_pid_d[motor_idx] = command.gain_d;
            if (isfinite(command.gain_lpf_tf)) s_velocity_lpf_tf[motor_idx] = command.gain_lpf_tf;
            if (isfinite(command.gain_ramp)) s_velocity_ramp[motor_idx] = command.gain_ramp;
            if (s_velocity_active[motor_idx]) {
                motor->PID_velocity.P = s_velocity_pid_p[motor_idx];
                motor->PID_velocity.I = s_velocity_pid_i[motor_idx];
                motor->PID_velocity.D = s_velocity_pid_d[motor_idx];
                motor->PID_velocity.output_ramp = s_velocity_ramp[motor_idx];
                motor->PID_velocity.reset();
                s_velocity_at_speed[motor_idx] = false;
                motor->LPF_velocity.Tf = s_velocity_lpf_tf[motor_idx];
            }
            ESP_LOGI(TAG, "Motor %u velocity gains P=%.3f I=%.3f D=%.4f lpf=%.4f ramp=%.0f",
                     motor_idx, (double)s_velocity_pid_p[motor_idx],
                     (double)s_velocity_pid_i[motor_idx],
                     (double)s_velocity_pid_d[motor_idx],
                     (double)s_velocity_lpf_tf[motor_idx],
                     (double)s_velocity_ramp[motor_idx]);
            break;
        case MOTOR_CMD_HAPTIC:
            s_haptic_pulse_voltage[motor_idx] =
                (float)command.signed_value * 0.045f;
            s_haptic_pulse_until[motor_idx] = esp_timer_get_time() +
                (int64_t)command.duration_ms * 1000;
            break;
        case MOTOR_CMD_SET_LIMITS:
            motor_control_set_limits(motor_idx, command.value_u16,
                                     command.value_u16b);
            break;
        case MOTOR_CMD_SET_DETENTS:
            s_detents[motor_idx].store(command.value_u16,
                                       std::memory_order_release);
            ESP_LOGI(TAG, "Motor %u detents=%u", motor_idx,
                     (unsigned)command.value_u16);
            break;
        case MOTOR_CMD_SET_POSITION:
            if (s_position_active[motor_idx] &&
                s_position_source[motor_idx] == POSITION_SOURCE_SNAP &&
                !s_snap_group_validated[motor_idx].load(
                    std::memory_order_acquire)) break;
            if (motor_idx == 0 && s_m0_override_ts != 0) {
                int64_t elapsed = esp_timer_get_time() - s_m0_override_ts;
                if (elapsed < 500000) {
                    ESP_LOGI(TAG, "M0 SET_ANGLE ignored during grab cooldown");
                    break;
                }
                s_m0_override_ts = 0;
            }
            arm_position_user_owned(
                motor_idx,
                (float)command.value_u16 * (float)M_PI / 18000.0f,
                0, POSITION_SOURCE_TRACK, 0.0f, 0);
            break;
        case MOTOR_CMD_SNAP_ZERO:
            if (s_position_active[motor_idx] &&
                s_position_source[motor_idx] == POSITION_SOURCE_SNAP &&
                !s_snap_group_validated[motor_idx].load(
                    std::memory_order_acquire)) break;
            /* Zero in the user frame: the spot the user calibrated. */
            arm_position_user_owned(motor_idx, 0.0f, 0,
                                    POSITION_SOURCE_SNAP, 0.0f, 0,
                                    command.notify_task);
            ESP_LOGI(TAG, "Motor %u zero snap start: angle=%.2f deg vel=%.2f rad/s",
                     motor_idx,
                     (double)(wrap_2pi(motor->shaft_angle -
                                       s_angle_offset[motor_idx]) *
                              180.0f / (float)M_PI),
                     (double)motor->shaft_velocity);
            break;
        case MOTOR_CMD_BEAT_ADVANCE: {
            if (s_position_active[motor_idx] &&
                s_position_source[motor_idx] == POSITION_SOURCE_SNAP &&
                !s_snap_group_validated[motor_idx].load(
                    std::memory_order_acquire)) break;
            motor_control_beat_advance(motor_idx);
            break;
        }
        case MOTOR_CMD_OVERRIDE_POSITION:
            if (s_position_active[motor_idx] &&
                s_position_source[motor_idx] == POSITION_SOURCE_SNAP &&
                !s_snap_group_validated[motor_idx].load(
                    std::memory_order_acquire)) break;
            arm_position_user_owned(
                motor_idx,
                (float)command.value_u16 * (float)M_PI / 18000.0f,
                command.duration_ms, POSITION_SOURCE_OVERRIDE, 0.0f, 0);
            break;
        case MOTOR_CMD_CLEAR_POSITION:
            if (s_position_active[motor_idx] &&
                s_position_source[motor_idx] == POSITION_SOURCE_SNAP &&
                !s_snap_group_validated[motor_idx].load(
                    std::memory_order_acquire)) break;
            apply_mode_owned(motor_idx, motor_control_get_mode(motor_idx));
            break;
        case MOTOR_CMD_MOVE_DELTA: {
            if (s_position_active[motor_idx] &&
                s_position_source[motor_idx] == POSITION_SOURCE_SNAP &&
                !s_snap_group_validated[motor_idx].load(
                    std::memory_order_acquire)) break;
            /* Delta in the user frame → sign·delta in the FOC frame. */
            float delta = (float)motor_control_user_sign(motor_idx) *
                          command.value_float * (float)M_PI / 180.0f;
            float base_raw = s_position_active[motor_idx]
                ? s_position_target_raw_rad[motor_idx] : motor->shaft_angle;
            float base_cal = s_position_active[motor_idx]
                ? s_position_target_cal_rad[motor_idx]
                : wrap_2pi(motor->shaft_angle - s_angle_offset[motor_idx]);
            arm_position_raw_owned(motor_idx, base_raw + delta,
                                   base_cal + delta, 0,
                                   POSITION_SOURCE_DELTA, 0.0f, 0);
            break;
        }
        case MOTOR_CMD_CAPTURE_ZERO:
            /* Store the offset that puts the user-frame zero here: with a
             * phase-wire flip the user angle is mirrored (u = sign·φ − off),
             * so the captured FOC angle needs the same reflection. */
            s_calibration_candidate[motor_idx].store(
                wrap_2pi((float)motor_control_user_sign(motor_idx) *
                         motor->shaft_angle),
                std::memory_order_release);
            if (command.notify_task) xTaskNotifyGive(command.notify_task);
            break;
        case MOTOR_CMD_ESTOP:
            clear_position_owned(motor_idx);
            s_velocity_active[motor_idx] = false;
            if (motor_idx == 0) s_m0_octave_frozen = false;
            s_commanded_torque_active[motor_idx] = false;
            s_estopped[motor_idx] = true;
            configure_torque_owned(motor_idx, 0.0f);
            break;
        }
    }
}

bool motor_control_run_velocity(uint8_t motor_idx)
{
    if (motor_idx > 1 || !s_velocity_active[motor_idx]) return false;
    BLDCMotor *motor = motor_for(motor_idx);
    const float target = s_velocity_target_rad_s[motor_idx];

    /* A hand holding the platter lets the integrator charge up to the voltage
     * rail (SimpleFOC clamps it at +/-limit).  If that charge survives the
     * release, the loop keeps commanding rail voltage while the integral
     * unwinds -- the disc spins well above 33 1/3 RPM "catching up" for
     * seconds.  So detect the held state and, the moment it ends, drop the
     * windup: the disc then accelerates back to the commanded speed on the
     * proportional term alone and stops there.  Holding torque while the
     * disc is actually held is unchanged (still the full voltage limit). */
    float error = target - motor->shaft_velocity;
    /* The guard state machines below watch the smoothed velocity (the same
     * 50 ms EMA Board A receives), not the raw 1 ms estimate: the MT6701's
     * 0.022 deg/count quantisation makes one raw sample good to only
     * ~0.38 rad/s, so a single noisy sample past target+1 rad/s armed the
     * overrun guard and the next sample wiped the PID integral — including
     * the precharge — right after every spin-up.  The control loop itself
     * still uses motor->shaft_velocity for instant hand-scratch response. */
    const float v_guard = s_velocity_publish_rad_s[motor_idx];
    const float guard_error = target - v_guard;
    bool held = s_velocity_at_speed[motor_idx] &&
                fabsf(v_guard) < VELOCITY_HELD_SPEED_RAD_S &&
                fabsf(guard_error) > VELOCITY_HELD_ERROR_RAD_S;
    if (s_velocity_held[motor_idx] && !held) {
        motor->PID_velocity.reset();
    }
    s_velocity_held[motor_idx] = held;
    /* Arm the held detector only once the loop has actually reached the
     * commanded speed; a spin-up from rest passes through the held band by
     * construction and must keep its precharged integral. */
    if (fabsf(guard_error) < VELOCITY_AT_SPEED_ERROR_RAD_S) {
        s_velocity_at_speed[motor_idx] = true;
    }

    /* A hand fast-forwarding the disc keeps the loop's error large and
     * negative for as long as the push lasts, which charges PID_velocity's
     * integral NEGATIVE (down to -limit).  On release that charge keeps
     * braking the disc straight through the target: the deck dipped to
     * ~0.7x and took ~8 s to crawl back while the charge unwound
     * (measured 2026-09-13).  Drop the charge the moment the disc falls back
     * inside the band; the return from overspeed is then pure P-braking and
     * settles without dipping under nominal.  A hand *dragging* the disc
     * (positive error) is deliberately left alone -- the positive charge is
     * what makes the catch-up snappy. */
    bool overrun = guard_error < -VELOCITY_OVERRUN_ERROR_RAD_S;
    if (s_velocity_overrun[motor_idx] && !overrun) {
        motor->PID_velocity.reset();
    }
    s_velocity_overrun[motor_idx] = overrun;

    /* Learn the steady-state drive voltage for the DJ platter speed (see
     * s_dj_hold_voltage): only after the loop has actually been settled at
     * speed for a while, so a transient catch-up voltage is never recorded. */
    if (fabsf(fabsf(target) - DJ_PLATTER_SPEED_RAD_S) < 0.1f &&
        fabsf(guard_error) < 0.1f) {
        if (++s_dj_settle_cnt[motor_idx] > DJ_HOLD_SETTLE_TICKS) {
            s_dj_hold_voltage[motor_idx] =
                fabsf(motor->PID_velocity.get_integral());
        }
    } else {
        s_dj_settle_cnt[motor_idx] = 0;
    }

    motor->move(target);
    return true;
}

bool motor_control_run_position(uint8_t motor_idx)
{
    if (motor_idx > 1 || !s_position_active[motor_idx]) return false;

    int64_t now = esp_timer_get_time();
    BLDCMotor *motor = motor_for(motor_idx);
    float position_error = s_position_target_raw_rad[motor_idx] -
                           motor->shaft_angle;
    if (s_position_source[motor_idx] != POSITION_SOURCE_DELTA) {
        position_error = wrap_pi(position_error);
    }
    float velocity = motor->shaft_velocity;

    if (s_position_source[motor_idx] == POSITION_SOURCE_SNAP) {
        float abs_error = fabsf(position_error);
        float abs_velocity = fabsf(velocity);
        bool can_enter_settle = abs_error <= SNAP_ANGLE_TOL_RAD &&
                                abs_velocity <= SNAP_VELOCITY_ENTER_RAD_S;
        bool remains_settled = abs_error <= SNAP_ANGLE_EXIT_RAD &&
                               abs_velocity <= SNAP_VELOCITY_EXIT_RAD_S;
        if (s_position_settle_since[motor_idx] == 0) {
            if (can_enter_settle) {
                s_position_settle_since[motor_idx] = now;
            }
        } else if (remains_settled) {
            if (!s_snap_settle_notified[motor_idx] &&
                (now - s_position_settle_since[motor_idx]) >= SNAP_SETTLE_US) {
                TaskHandle_t notify_task = s_position_notify_task[motor_idx];
                int64_t elapsed_ms = (now - s_position_started_at[motor_idx]) / 1000;
                s_snap_completed_ok[motor_idx].store(true,
                                                      std::memory_order_release);
                s_snap_settle_notified[motor_idx] = true;
                s_position_timeout_at[motor_idx] = 0;
                motor_control_publish_angle(motor_idx, motor->shaft_angle);
                ESP_LOGI(TAG,
                         "Motor %u zero settled: err=%.2f deg vel=%.2f rad/s time=%lld ms",
                         motor_idx,
                         (double)(fabsf(position_error) * 180.0f / (float)M_PI),
                         (double)fabsf(velocity), elapsed_ms);
                if (notify_task) {
                    /* Synchronous group snap: keep actively holding zero
                     * until the coordinator validates every requested motor. */
                    s_position_notify_task[motor_idx] = NULL;
                    xTaskNotifyGive(notify_task);
                } else {
                    apply_mode_owned(motor_idx,
                                     motor_control_get_mode(motor_idx));
                    if (!s_position_active[motor_idx]) return false;
                }
            }
        } else if (!s_snap_settle_notified[motor_idx]) {
            s_position_settle_since[motor_idx] = 0;
        }

        if (s_position_timeout_at[motor_idx] != 0 &&
            now >= s_position_timeout_at[motor_idx]) {
            TaskHandle_t notify_task = s_position_notify_task[motor_idx];
            if (remains_settled) {
                s_snap_completed_ok[motor_idx].store(
                    true, std::memory_order_release);
                s_snap_settle_notified[motor_idx] = true;
                s_position_timeout_at[motor_idx] = 0;
                motor_control_publish_angle(motor_idx, motor->shaft_angle);
                ESP_LOGW(TAG,
                         "Motor %u zero accepted at timeout: err=%.2f deg vel=%.2f rad/s",
                         motor_idx,
                         (double)(abs_error * 180.0f / (float)M_PI),
                         (double)abs_velocity);
                if (notify_task) {
                    s_position_notify_task[motor_idx] = NULL;
                    xTaskNotifyGive(notify_task);
                } else {
                    apply_mode_owned(motor_idx,
                                     motor_control_get_mode(motor_idx));
                    if (!s_position_active[motor_idx]) return false;
                }
                return true;
            }
            s_snap_completed_ok[motor_idx].store(false,
                                                  std::memory_order_release);
            motor_control_publish_angle(motor_idx, motor->shaft_angle);
            ESP_LOGE(TAG,
                     "Motor %u zero settle timeout: err=%+.2f deg vel=%+.2f rad/s cmd=%+.2f V int=%+.2f V sign=%+d",
                     motor_idx,
                     (double)(position_error * 180.0f / (float)M_PI),
                     (double)velocity,
                     (double)s_position_output_v[motor_idx],
                     (double)s_position_integral_v[motor_idx],
                     MOTOR_TORQUE_SIGN[motor_idx]);
            apply_mode_owned(motor_idx, motor_control_get_mode(motor_idx));
            if (notify_task) xTaskNotifyGive(notify_task);
            if (!s_position_active[motor_idx]) return false;
        }
    }

    if (s_position_release_at[motor_idx] != 0 &&
        now >= s_position_release_at[motor_idx]) {
        TaskHandle_t notify_task = s_position_notify_task[motor_idx];
        apply_mode_owned(motor_idx, motor_control_get_mode(motor_idx));
        if (notify_task) xTaskNotifyGive(notify_task);
        if (!s_position_active[motor_idx]) return false;
    }

    if (s_position_kick_until[motor_idx] != 0 &&
        now < s_position_kick_until[motor_idx]) {
        configure_torque_owned(motor_idx, s_position_kick_voltage[motor_idx]);
        s_position_output_v[motor_idx] = s_position_kick_voltage[motor_idx];
        s_position_update_at[motor_idx] = now;
        motor->move();
        return true;
    }

    s_position_kick_until[motor_idx] = 0;
    if (!s_position_angle_engaged[motor_idx]) engage_position_owned(motor_idx);

    float dt = (now - s_position_update_at[motor_idx]) * 1e-6f;
    if (dt <= 0.0f || dt > 0.02f) dt = 0.001f;
    s_position_update_at[motor_idx] = now;

    bool tracking = s_position_source[motor_idx] == POSITION_SOURCE_TRACK;
    bool spring_position = tracking ||
        s_position_source[motor_idx] == POSITION_SOURCE_SNAP ||
        s_position_source[motor_idx] == POSITION_SOURCE_SPRING_RETURN;
    float integral_before = s_position_integral_v[motor_idx];
    float requested;
    if (spring_position) {
        /* Known-good position law from 253ba1c: direct position spring
         * plus light velocity damping, with no velocity PI or integrator.
         * The reference used this for SET_ANGLE, zero snap, and the same
         * calibrated-zero spring behavior needed by M1 bend mode. */
        s_position_integral_v[motor_idx] = 0.0f;
        requested = POSITION_SPRING_KP_V_RAD * position_error -
                    POSITION_SPRING_DAMPING_V_RAD_S * velocity;
    } else {
        float target_velocity = POSITION_ANGLE_TO_VEL * position_error;
        if (target_velocity > POSITION_VELOCITY_LIMIT) {
            target_velocity = POSITION_VELOCITY_LIMIT;
        } else if (target_velocity < -POSITION_VELOCITY_LIMIT) {
            target_velocity = -POSITION_VELOCITY_LIMIT;
        }
        float velocity_error = target_velocity - velocity;
        float proportional = POSITION_VELOCITY_KP * velocity_error;
        float integral_candidate = integral_before +
                                   POSITION_VELOCITY_KI * velocity_error * dt;
        if (integral_candidate > POSITION_INTEGRAL_LIMIT_V) {
            integral_candidate = POSITION_INTEGRAL_LIMIT_V;
        } else if (integral_candidate < -POSITION_INTEGRAL_LIMIT_V) {
            integral_candidate = -POSITION_INTEGRAL_LIMIT_V;
        }

        float candidate = proportional + integral_candidate;
        if (fabsf(candidate) <= POSITION_OUTPUT_LIMIT_V ||
            (candidate > POSITION_OUTPUT_LIMIT_V && velocity_error < 0.0f) ||
            (candidate < -POSITION_OUTPUT_LIMIT_V && velocity_error > 0.0f)) {
            s_position_integral_v[motor_idx] = integral_candidate;
        }
        requested = proportional + s_position_integral_v[motor_idx];
    }
    if (requested > POSITION_OUTPUT_LIMIT_V) requested = POSITION_OUTPUT_LIMIT_V;
    if (requested < -POSITION_OUTPUT_LIMIT_V) requested = -POSITION_OUTPUT_LIMIT_V;

    float previous = s_position_output_v[motor_idx];
    bool braking = fabsf(velocity) > 0.05f && requested * velocity < 0.0f;
    bool reducing = previous * requested > 0.0f &&
                    fabsf(requested) <= fabsf(previous);
    if (tracking ||
        (!braking && !reducing && fabsf(requested) > 0.001f)) {
        float max_step = POSITION_OUTPUT_RAMP_UP_V_S * dt;
        float output_delta = requested - previous;
        if (output_delta > max_step) output_delta = max_step;
        if (output_delta < -max_step) output_delta = -max_step;
        s_position_output_v[motor_idx] = previous + output_delta;
    } else {
        /* Reducing torque or opposing actual rotor motion is braking. */
        s_position_output_v[motor_idx] = requested;
    }

    bool slew_limited = fabsf(s_position_output_v[motor_idx] - requested) >
                        0.001f;
    if (slew_limited && (tracking || !braking)) {
        /* Do not accumulate integral while acceleration is ramp-limited. */
        s_position_integral_v[motor_idx] = integral_before;
    }

    motor->target = motor_control_apply_polarity(
        motor_idx, s_position_output_v[motor_idx]);
    motor->move();
    return true;
}

bool motor_control_position_is_active(uint8_t motor_idx)
{
    return motor_idx <= 1 && s_position_active[motor_idx];
}

bool motor_control_position_allows_manual_override(uint8_t motor_idx)
{
    return motor_idx <= 1 && s_position_active[motor_idx] &&
           s_position_manual_override[motor_idx];
}

bool motor_control_get_commanded_torque(uint8_t motor_idx, float *voltage)
{
    if (motor_idx > 1 || !s_commanded_torque_active[motor_idx]) return false;
    if (voltage) *voltage = s_commanded_torque_voltage[motor_idx];
    return true;
}

/* True while the user is holding M0 (the grab detector fired recently).
 * The cascade uses it to stop driving M0 and to read its motion as scrubbing. */
void motor_control_m0_clear_grab_cooldown(void)
{
    s_m0_override_ts = 0;
}

bool motor_control_is_estopped(uint8_t motor_idx)
{
    return motor_idx <= 1 && s_estopped[motor_idx];
}

/* ─────────────────────────────────────────────────
 *  Snap specified motor(s) to zero (shortest path)
 *  mask: 0x01=M0, 0x02=M1, 0x03=both
 * ───────────────────────────────────────────────── */
void motor_control_snap_to_zero(uint8_t mask)
{
    for (int i = 0; i < 2; i++) {
        if (!(mask & (1 << i))) continue;
        motor_command_t command = {};
        command.type = MOTOR_CMD_SNAP_ZERO;
        queue_command((uint8_t)i, &command);
    }
    ESP_LOGI(TAG, "Snap to calibrated zero queued (mask=0x%02X)", mask);
}

/* ─────────────────────────────────────────────────
 *  Snap both motors to zero (legacy wrapper)
 * ───────────────────────────────────────────────── */
void motor_control_snap_both_to_zero(void)
{
    motor_control_snap_to_zero(0x03);
}

bool motor_control_snap_to_zero_wait(uint8_t mask)
{
    TaskHandle_t caller = xTaskGetCurrentTaskHandle();
    int command_count = 0;
    (void)ulTaskNotifyTake(pdTRUE, 0);

    for (int i = 0; i < 2; i++) {
        if (!(mask & (1 << i))) continue;
        motor_command_t command = {};
        command.type = MOTOR_CMD_SNAP_ZERO;
        command.notify_task = caller;
        s_snap_completed_ok[i].store(false, std::memory_order_release);
        if (motor_control_system_faulted() ||
            xQueueSend(s_command_queue[i], &command,
                       pdMS_TO_TICKS(100)) != pdTRUE) {
            ESP_LOGE(TAG, "Unable to queue zero snap for motor %d", i);
            return false;
        }
        command_count++;
    }

    int completion_count = 0;
    TickType_t deadline = xTaskGetTickCount() + pdMS_TO_TICKS(6000);
    while (completion_count < command_count) {
        if (motor_control_system_faulted()) {
            ESP_LOGE(TAG, "Zero snap aborted by motor fault");
            return false;
        }
        completion_count += (int)ulTaskNotifyTake(
            pdTRUE, pdMS_TO_TICKS(50));
        if ((int32_t)(xTaskGetTickCount() - deadline) >= 0) {
            ESP_LOGE(TAG, "Zero snap completion timeout");
            return false;
        }
    }

    for (int i = 0; i < 2; i++) {
        if (!(mask & (1 << i))) continue;
        if (!s_snap_completed_ok[i].load(std::memory_order_acquire)) {
            ESP_LOGE(TAG, "Motor %d zero snap did not settle", i);
            return false;
        }
        float angle = 0.0f;
        float velocity = 0.0f;
        if (!motor_control_get_motion_snapshot((uint8_t)i, &angle, &velocity)) {
            ESP_LOGE(TAG, "Motor %d invalid zero-handoff snapshot", i);
            return false;
        }
        float zero_error = angle > 180.0f ? 360.0f - angle : angle;
        if (zero_error > 3.0f || fabsf(velocity) > SNAP_VELOCITY_EXIT_RAD_S) {
            ESP_LOGE(TAG,
                     "Motor %d zero handoff invalid: err=%.2f deg vel=%.2f rad/s",
                     i, (double)zero_error, (double)velocity);
            return false;
        }
    }

    for (int i = 0; i < 2; i++) {
        if (mask & (1 << i)) {
            s_snap_group_validated[i].store(true,
                                             std::memory_order_release);
        }
    }

    ESP_LOGI(TAG, "Zero group validated; holding until mode handoff");
    return true;
}

/* ─────────────────────────────────────────────────
 *  Calibration — save both motors' current positions as zero
 * ───────────────────────────────────────────────── */
void motor_control_calibrate_zero(void)
{
    if (motor_control_system_faulted()) {
        ESP_LOGE(TAG, "Calibration rejected: motor fault is latched");
        return;
    }
    TaskHandle_t caller = xTaskGetCurrentTaskHandle();
    motor_command_t command = {};
    command.type = MOTOR_CMD_CAPTURE_ZERO;
    command.notify_task = caller;
    (void)ulTaskNotifyTake(pdTRUE, 0);
    if (xQueueSend(s_command_queue[0], &command, pdMS_TO_TICKS(100)) != pdTRUE ||
        xQueueSend(s_command_queue[1], &command, pdMS_TO_TICKS(100)) != pdTRUE) {
        ESP_LOGE(TAG, "Calibration queue timeout");
        return;
    }
    if (ulTaskNotifyTake(pdFALSE, pdMS_TO_TICKS(2000)) == 0 ||
        ulTaskNotifyTake(pdFALSE, pdMS_TO_TICKS(2000)) == 0) {
        ESP_LOGE(TAG, "Calibration motor response timeout");
        return;
    }

    float candidate[2] = {
        s_calibration_candidate[0].load(std::memory_order_acquire),
        s_calibration_candidate[1].load(std::memory_order_acquire),
    };

    /* Persist to NVS */
    nvs_handle_t nvs_h;
    esp_err_t err = nvs_open(MOTOR_CAL_NVS_NAMESPACE, NVS_READWRITE, &nvs_h);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Calibration NVS open failed: %s", esp_err_to_name(err));
        return;
    }

    motor_calibration_blob_t calibration = {
        .version = MOTOR_CAL_NVS_VERSION,
        .offset = { candidate[0], candidate[1] },
    };
    err = nvs_set_blob(nvs_h, MOTOR_CAL_NVS_BLOB_KEY,
                       &calibration, sizeof(calibration));
    if (err == ESP_OK) err = nvs_commit(nvs_h);
    nvs_close(nvs_h);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Calibration NVS save failed: %s", esp_err_to_name(err));
        return;
    }

    s_calibration_commit_offset[0].store(candidate[0], std::memory_order_relaxed);
    s_calibration_commit_offset[1].store(candidate[1], std::memory_order_relaxed);
    uint32_t generation = s_calibration_commit_generation.fetch_add(
        1, std::memory_order_release) + 1;

    TickType_t deadline = xTaskGetTickCount() + pdMS_TO_TICKS(2000);
    while (s_calibration_applied_generation[0].load(
               std::memory_order_acquire) != generation ||
           s_calibration_applied_generation[1].load(
               std::memory_order_acquire) != generation) {
        if (motor_control_system_faulted() ||
            (int32_t)(xTaskGetTickCount() - deadline) >= 0) {
            ESP_LOGE(TAG, "Calibration runtime commit timeout");
            motor_control_latch_fault();
            return;
        }
        vTaskDelay(1);
    }

    ESP_LOGI(TAG, "NVS/live offsets committed [M0=%.4f, M1=%.4f] rad",
             (double)candidate[0], (double)candidate[1]);

    motor_command_t mode_command = {};
    mode_command.type = MOTOR_CMD_SET_MODE;
    mode_command.mode = MOTOR_MODE_DETENT;
    bool restore_ok =
        xQueueSend(s_command_queue[0], &mode_command,
                   pdMS_TO_TICKS(100)) == pdTRUE &&
        xQueueSend(s_command_queue[1], &mode_command,
                   pdMS_TO_TICKS(100)) == pdTRUE &&
        motor_control_snap_to_zero_wait(0x03);
    if (!restore_ok) {
        ESP_LOGE(TAG, "Calibration committed but zero restore failed");
        motor_control_latch_fault();
        return;
    }
    motor_command_t release = {};
    release.type = MOTOR_CMD_CLEAR_POSITION;
    if (xQueueSend(s_command_queue[0], &release,
                   pdMS_TO_TICKS(100)) != pdTRUE ||
        xQueueSend(s_command_queue[1], &release,
                   pdMS_TO_TICKS(100)) != pdTRUE) {
        ESP_LOGE(TAG, "Calibration zero-hold release failed");
        motor_control_latch_fault();
        return;
    }
    ESP_LOGI(TAG, "Calibration saved; both motors restored at zero");
}
void motor_control_estop(void)
{
    motor_command_t command = {};
    command.type = MOTOR_CMD_ESTOP;
    queue_command(0, &command);
    queue_command(1, &command);
    ESP_LOGW(TAG, "ESTOP queued for both motors");
}

/* ─────────────────────────────────────────────────
 *  Target angle positioning (for M0 auto-tracking)
 * ───────────────────────────────────────────────── */
void motor_control_set_target_angle(uint8_t motor_idx, uint16_t centidegrees)
{
    if (motor_idx > 1) return;
    motor_command_t command = {};
    command.type = MOTOR_CMD_SET_POSITION;
    command.value_u16 = centidegrees;
    queue_command(motor_idx, &command);
}

/* ─────────────────────────────────────────────────
 *  Relative-angle move (direction-aware)
 * ───────────────────────────────────────────────── */
void motor_control_move_delta(uint8_t motor_idx, float delta_deg)
{
    if (motor_idx > 1) return;
    motor_command_t command = {};
    command.type = MOTOR_CMD_MOVE_DELTA;
    command.value_float = delta_deg;
    queue_command(motor_idx, &command);
}

/* ─────────────────────────────────────────────────
 *  Release motor from angle-control → detent mode
 * ───────────────────────────────────────────────── */
void motor_control_release_to_detent(uint8_t motor_idx)
{
    if (motor_idx > 1) return;
    motor_control_set_mode(motor_idx, MOTOR_MODE_DETENT);
}

/* ─────────────────────────────────────────────────
 *  Beat advance (deterministic one-detent step for looper beat sync)
 *
 * v0.61: SET_ANGLE one notch ahead of the nearest centre, a short stiction
 * kick, and a timed release back to the detent.  The cascade moves M0 with
 * the same SET_ANGLE call, so both knobs move (and feel) alike.
 * ───────────────────────────────────────────────── */
/* Pending "give this knob back to the detent law" deadlines.  Any command
 * that drives a motor with SET_ANGLE holds it there — the position loop wins
 * against the hand — so every such move has to arm its own release or the
 * knob stays frozen until some other code happens to change its mode. */
static int64_t s_detent_release_at[2] = { 0, 0 };

void motor_control_beat_advance(uint8_t motor_idx)
{
    if (motor_idx > 1) return;
    /* While the hand holds M0 the loop is paused, so the step must not run
     * either (Board C is stopped too; this is the local guarantee). */
    if (motor_idx == 1 && motor_cascade_m0_held()) return;
    uint16_t detents = motor_control_get_detents(motor_idx);
    if (detents < 1) return;

    BLDCMotor *m = motor_for(motor_idx);
    float step   = (2.0f * (float)M_PI) / (float)detents;
    float cal = fmodf(m->shaft_angle - s_angle_offset[motor_idx],
                      2.0f * (float)M_PI);
    if (cal < 0.0f) cal += 2.0f * (float)M_PI;

    /* The detent grid and motor_control_set_target_angle() both live in the
     * USER frame, so the nearest centre must be derived from the user angle —
     * not from the calibrated one.  The two coincide only on the reference
     * wiring (user_sign = +1); with swapped motor phases (user_sign = -1) a
     * target built from the calibrated angle arrives mirrored, and every beat
     * lands ~135° away instead of one detent on.  Symptom: the Drum Looper
     * step never advances, it cycles the same handful of steps forever. */
    float u = fmodf(motor_control_user_from_cal(motor_idx, cal),
                    2.0f * (float)M_PI);
    if (u < 0.0f) u += 2.0f * (float)M_PI;

    /* One notch ahead of the NEAREST centre (roundf, not floorf: friction
     * stops the disc a hair behind the centre, and floorf would then pick the
     * centre it is already at — zero spring error, zero movement). */
    float k    = roundf(u / step);
    float next = (k + 1.0f) * step;
    if (next >= 2.0f * (float)M_PI - 0.25f * step) next -= 2.0f * (float)M_PI;
    if (next < 0.0f) next += 2.0f * (float)M_PI;

    motor_control_set_target_angle(
        motor_idx, (uint16_t)(next * 18000.0f / (float)M_PI));

    /* Kick to break stiction: the spring alone can stall on the heavier disc.
     * 25% for 15 ms is just enough to cross the midpoint. */
    s_haptic_pulse_voltage[motor_idx] = 0.25f * 4.5f;
    s_haptic_pulse_until[motor_idx]   = esp_timer_get_time() + 15000;

    /* Timed release: during PLAY the next beat re-arms the hold, so this only
     * fires in PAUSE/EDIT, where the detent feel has to come back. */
    s_detent_release_at[motor_idx] = esp_timer_get_time() + 300000;
}

void motor_control_schedule_detent_release(uint8_t motor_idx, uint32_t delay_us)
{
    if (motor_idx > 1) return;
    s_detent_release_at[motor_idx] = esp_timer_get_time() + (int64_t)delay_us;
}

void motor_control_beat_hold_poll(void)
{
    int64_t now = esp_timer_get_time();
    for (int i = 0; i < 2; i++) {
        if (s_detent_release_at[i] != 0 && now >= s_detent_release_at[i]) {
            s_detent_release_at[i] = 0;
            if (!motor_control_position_is_active((uint8_t)i)) continue;
            motor_control_release_to_detent((uint8_t)i);
        }
    }
}
