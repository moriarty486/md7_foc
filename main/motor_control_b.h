/*
 * motor_control_b.h — Board B Motor Control API
 *
 * Clean C-linkage API for uart_comm_b.cpp to access motor state
 * without direct coupling to BLDCMotor / MT6701SSI instances.
 */
#pragma once

#include "core/cmd_protocol.h"
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** Apply a motor mode to the specified motor. */
void motor_control_set_mode(uint8_t motor_idx, motor_mode_t mode);

/** Set torque percentage (-100 to +100) on a motor. */
void motor_control_set_torque(uint8_t motor_idx, int8_t torque_pct);

/** Trigger a one-shot haptic pulse (brief torque blip, auto-clears). */
void motor_control_haptic_pulse(uint8_t motor_idx, int8_t strength);

/** Cascade nudge: moves motor one detent forward (+direction) or back (-direction).
 *  @param strength 0-100, use higher for wider detent spacing */
void motor_control_cascade_nudge(uint8_t motor_idx, int8_t direction, uint8_t strength);

/** Get active haptic voltage (call before move(), returns 0 if none). */
float motor_control_get_haptic_voltage(uint8_t motor_idx);

/** Set detent count for haptic notch spacing. */
void motor_control_set_detents(uint8_t motor_idx, uint8_t detents);

/** Temporarily override motor target angle (bypasses detent).
 *  Motor switches to angle control for duration_ms, then reverts.
 *  duration_ms=0 means hold until motor_control_override_clear(). */
void motor_control_override_angle(uint8_t motor_idx, uint16_t centideg,
                                  uint32_t duration_ms);

/** Clear an indefinite override (duration_ms=0). */
void motor_control_override_clear(uint8_t motor_idx);

/** Called from main loop: returns true if override is active. */
bool motor_control_override_is_active(uint8_t motor_idx);

/** Get the override target angle in degrees (call only if active). */
float motor_control_get_override_angle(uint8_t motor_idx);

/** Read a single motor's current angle in degrees (0.0–360.0). */
float motor_control_get_angle_deg(uint8_t motor_idx);

/** Read both motor angles in degrees. */
void motor_control_get_both_angles_deg(float *m0_deg, float *m1_deg);

/** Emergency stop: zero torque on both motors. */
void motor_control_estop(void);

/** Recalibrate zero-point and move motor 0 to zero position. */
void motor_control_calibrate_zero(void);

/** Snap both motors to angle 0 without changing calibration offset. */
void motor_control_snap_to_zero(uint8_t motor_mask);  /* 0x01=M0, 0x02=M1, 0x03=both */
void motor_control_snap_both_to_zero(void);

/** Move a motor to a target angle (centi-degrees, 0.01° resolution).
 *  Uses angle-control mode for smooth positioning, then restores
 *  the previous motor mode.  Blocking call (~500ms settle time). */
void motor_control_set_target_angle(uint8_t motor_idx, uint16_t centidegrees);

/** Get the current motor mode for a motor. */
motor_mode_t motor_control_get_mode(uint8_t motor_idx);

/** Access current detent count for haptic loop. */
extern uint8_t s_detents[2];

/** Zero-point calibration offset per motor (rad, from main.cpp). */
extern float s_angle_offset[2];

#ifdef __cplusplus
}
#endif
