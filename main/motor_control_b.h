/*
 * motor_control_b.h — Board B Motor Control API
 *
 * Clean C-linkage API for uart_comm_b.cpp to access motor state
 * without direct coupling to BLDCMotor / MT6701SSI instances.
 */
#pragma once

#include "md7_protocol.h"
#include "esp_err.h"
#include <stdbool.h>
#include <stdint.h>

#define MOTOR_CAL_NVS_NAMESPACE "motor_cal"
#define MOTOR_CAL_NVS_BLOB_KEY  "offsets_v2"
#define MOTOR_CAL_NVS_VERSION   1U

typedef struct {
    uint32_t version;
    float offset[2];
} motor_calibration_blob_t;

#ifdef __cplusplus
extern "C" {
#endif

/** Create per-motor command queues before UART reception starts. */
esp_err_t motor_control_init(void);

/** Latch a system-wide motor fault until reboot. */
void motor_control_latch_fault(void);

/** True after either motor reports a fatal sensor/control fault. */
bool motor_control_system_faulted(void);

/** Apply queued commands. Must be called only by the owning motor task. */
void motor_control_process_commands(uint8_t motor_idx);

/** Run an active bounded voltage-torque position command, if any. */
bool motor_control_run_position(uint8_t motor_idx);

/** True when this motor is currently under a position command. */
bool motor_control_position_is_active(uint8_t motor_idx);

/** True only for M0 note-tracking positions that allow grab override. */
bool motor_control_position_allows_manual_override(uint8_t motor_idx);

/** Publish calibrated angle readback from the owning task. */
void motor_control_publish_angle(uint8_t motor_idx, float raw_angle_rad);

/** Apply a motor mode to the specified motor. */
void motor_control_set_mode(uint8_t motor_idx, motor_mode_t mode);

/** Release M0 after a detected grab while preserving its cooldown. */
void motor_control_manual_override_to_detent(uint8_t motor_idx);

/** Set torque percentage (-100 to +100) on a motor. */
void motor_control_set_torque(uint8_t motor_idx, int8_t torque_pct);

/** Set a smooth signed velocity target in radians/second; zero releases it. */
void motor_control_set_velocity(uint8_t motor_idx, float velocity_rad_s);

/** Runtime tuning of the native SimpleFOC velocity loop (bench use).
 *  P/I/D are SimpleFOC PID_velocity gains, lpf_tf is LPF_velocity.Tf in
 *  seconds, output_ramp is PID_velocity.output_ramp in V/s.  Pass NAN for
 *  any field to leave it unchanged.  Applied by the owning motor task; a
 *  live velocity loop re-applies the new gains and resets its integrator. */
void motor_control_set_velocity_gains(uint8_t motor_idx, float p, float i,
                                      float d, float lpf_tf, float output_ramp);

/** DJ deck platter spin, owned by this board.
 *  on=true spins the platter at 33 1/3 RPM (200 deg/s) through
 *  motor_control_set_velocity(); on=false commands zero and releases it.
 *  The nominal speed lives here so Board A only signals deck transport
 *  state.  Any mode/position/torque/E-stop command still takes ownership
 *  back, exactly as for an explicit velocity target. */
void motor_control_set_dj_spin(uint8_t motor_idx, bool on);

/** Run active velocity control from the owning 1 kHz motor task. */
bool motor_control_run_velocity(uint8_t motor_idx);

/** Trigger a one-shot haptic pulse (brief torque blip, auto-clears). */
void motor_control_haptic_pulse(uint8_t motor_idx, int8_t strength);

/** Cascade nudge: moves motor one detent forward (+direction) or back (-direction).
 *  @param strength 0-100, use higher for wider detent spacing */
void motor_control_cascade_nudge(uint8_t motor_idx, int8_t direction, uint8_t strength);

/** Get active haptic voltage (call before move(), returns 0 if none). */
float motor_control_get_haptic_voltage(uint8_t motor_idx);

/** Convert direction-corrected torque voltage to this board's phase convention. */
float motor_control_apply_polarity(uint8_t motor_idx, float coordinate_voltage);

/** Set detent count for haptic notch spacing. */
void motor_control_set_detents(uint8_t motor_idx, uint16_t detents);

/* Soft ends for a knob, in centidegrees.  Outside [lo, hi] the knob is
 * sprung back onto the limit, so it cannot be pushed past either end.
 * lo >= hi disables. */
void motor_control_set_limits(uint8_t motor_idx, uint16_t lo_cd, uint16_t hi_cd);

/* True when the knob is outside its limits; writes the clamped angle so the
 * caller never reports the far end of the scale. */
bool motor_control_limits_clamp(uint8_t motor_idx, float *angle_deg);

/* Forget the unwrapped position — call when something else moves the disc
 * (a commanded move), so it re-bases instead of reading as a huge excursion. */
void motor_control_limits_reset(uint8_t motor_idx);

/* Detent law helper: true when the knob is outside its limits, with the
 * spring torque to use instead of the detent torque. */
bool motor_control_limits_torque(uint8_t motor_idx, float user_angle_rad,
                                 float user_velocity_rad_s, float *torque);

/** Temporarily override motor target angle (bypasses detent).
 *  Motor switches to angle control for duration_ms, then reverts.
 *  duration_ms=0 means hold until motor_control_override_clear(). */
bool motor_control_override_angle(uint8_t motor_idx, uint16_t centideg,
                                  uint32_t duration_ms);

/** Clear an indefinite override (duration_ms=0). */
void motor_control_override_clear(uint8_t motor_idx);

/** Read a single motor's current angle in degrees (0.0–360.0), in the user
 *  frame — the frame the knobs and Board A were tuned in. */
float motor_control_get_angle_deg(uint8_t motor_idx);

/** +1 when the motor's FOC alignment matches the reference wiring, −1 when a
 *  phase-wire swap mirrored it.  Everything crossing the board boundary is
 *  expressed in the user frame; see the frame comment in motor_control_b. */
int8_t motor_control_user_sign(uint8_t motor_idx);

/** Convert a calibrated FOC angle into the user frame, and back — the map is
 *  its own inverse and is the identity for an unswapped motor. */
float motor_control_user_from_cal(uint8_t motor_idx, float cal_rad);

/** Read both motor angles in degrees. */
void motor_control_get_both_angles_deg(float *m0_deg, float *m1_deg);

/** Read a coherent owner-published angle/velocity snapshot. */
bool motor_control_get_motion_snapshot(uint8_t motor_idx,
                                       float *angle_deg,
                                       float *velocity_rad_s);

/** Factory self-test: encoder health + magnet field flags + motion snapshot.
 *  field_status is the raw MT6701 4-bit status (bit 3 = field too strong,
 *  bit 2 = field too weak); sensor_healthy is false after a sustained run
 *  of invalid SSI frames.  Returns false only for an invalid motor index. */
bool motor_control_get_diag(uint8_t motor_idx, uint8_t *field_status,
                            bool *sensor_healthy, float *angle_deg,
                            float *velocity_rad_s);

/** Factory drive test: per-phase winding/drive response (no current sense
 *  amplifiers are not fitted on this board, so R/L cannot be measured).
 *
 *  The two FOC tasks are parked for the duration (~1.2 s per motor) and the
 *  driver is driven directly through the FOC path; the mode is untouched.
 *  resp_mrad_s[0..2] are the peak |velocity| (mrad/s) produced by the same
 *  q-axis voltage step after aligning the rotor to three stator
 *  orientations 120° (electrical) apart; a live phase gives a comparable
 *  response each time, a dead phase/winding makes one stand out.
 *  ok_bits bit k = response k above the liveness floor.
 *  Returns false for an invalid motor index or if the FOC tasks cannot park. */
bool motor_control_measure_drive(uint8_t motor_idx, uint8_t *ok_bits,
                                 uint16_t *resp_mrad_s);

/** FOC-task gate used by the electrical test (called from main.cpp loops).
 *  hold_active() is polled by the owning task; it must call hold_ack() and
 *  keep the driver un-touched while held. */
bool motor_control_diag_hold_active(uint8_t motor_idx);
void motor_control_diag_hold_ack(uint8_t motor_idx);

/** Emergency stop: zero torque on both motors. */
void motor_control_estop(void);

/** Recalibrate zero-point and move motor 0 to zero position. */
void motor_control_calibrate_zero(void);

/** Snap both motors to angle 0 without changing calibration offset. */
void motor_control_snap_to_zero(uint8_t motor_mask);  /* 0x01=M0, 0x02=M1, 0x03=both */
void motor_control_snap_both_to_zero(void);

/** Queue an exact calibrated-zero snap and wait until both angle and speed settle. */
bool motor_control_snap_to_zero_wait(uint8_t motor_mask);

/** Move a motor to a target angle (centi-degrees, 0.01° resolution).
 *  Uses bounded voltage-torque control with shortest-path rotation. */
void motor_control_set_target_angle(uint8_t motor_idx, uint16_t centidegrees);

/** Move a motor by a relative delta angle (degrees, positive=CW, negative=CCW).
 *  Always rotates in the specified direction — no shortest-path shortcut.
 *  Uses the bounded voltage-torque position controller. */
void motor_control_move_delta(uint8_t motor_idx, float delta_deg);

/** Release a motor from angle-control back to detent mode.
 *  Restores the physical detent spring haptics so the user can turn the knob. */
void motor_control_release_to_detent(uint8_t motor_idx);

/** Advance the motor exactly one detent forward (beat-pulse drive).
 *  Uses the detent spring-hold toward the next detent centre — deterministic
 *  one-step movement (the old open-loop nudge overshot 2-3 notches) that a
 *  finger can still overcome. */
void motor_control_beat_advance(uint8_t motor_idx);

/** Call from the main loop: releases a beat spring-hold after the disc has
 *  had time to settle (~300 ms), restoring normal detent feel. */
void motor_control_beat_hold_poll(void);

/** Arm the same timed release for a position move made outside
 *  motor_control_beat_advance() (the looper's M0→M1 scrub).  Without it the
 *  motor stays held by the position loop and the hand cannot turn it until
 *  something else changes its mode. */
void motor_control_schedule_detent_release(uint8_t motor_idx, uint32_t delay_us);

/** Get the current motor mode for a motor. */
motor_mode_t motor_control_get_mode(uint8_t motor_idx);

/** Get the current detent count from the task-published state. */
uint16_t motor_control_get_detents(uint8_t motor_idx);

/** Get a persistent externally commanded voltage-torque target. */
bool motor_control_get_commanded_torque(uint8_t motor_idx, float *voltage);

/** True after an emergency stop until an explicit mode command. */
bool motor_control_is_estopped(uint8_t motor_idx);

/** Clear the post-grab command cooldown (the looper keeps M0 driven on
 *  purpose, so a hand on the knob must still be fought). */
void motor_control_m0_clear_grab_cooldown(void);


/** Zero-point calibration offset per motor (rad, from main.cpp). */
extern float s_angle_offset[2];

#ifdef __cplusplus
}
#endif
