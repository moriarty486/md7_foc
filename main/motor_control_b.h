/*
 * motor_control_b.h — Board B Motor Control API
 *
 * Clean C-linkage API for uart_comm_b.cpp to access motor state
 * without direct coupling to BLDCMotor / MT6701SSI instances.
 */
#pragma once

#include "i2c_protocol.h"
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** Apply a motor mode to the specified motor. */
void motor_control_set_mode(uint8_t motor_idx, motor_mode_t mode);

/** Set torque percentage (-100 to +100) on a motor. */
void motor_control_set_torque(uint8_t motor_idx, int8_t torque_pct);

/** Set detent count for haptic notch spacing. */
void motor_control_set_detents(uint8_t motor_idx, uint8_t detents);

/** Read a single motor's current angle in degrees (0.0–360.0). */
float motor_control_get_angle_deg(uint8_t motor_idx);

/** Read both motor angles in degrees. */
void motor_control_get_both_angles_deg(float *m0_deg, float *m1_deg);

/** Emergency stop: zero torque on both motors. */
void motor_control_estop(void);

/** Get the current motor mode for a motor. */
motor_mode_t motor_control_get_mode(uint8_t motor_idx);

/** Access current detent count for haptic loop. */
extern uint8_t s_detents[2];

#ifdef __cplusplus
}
#endif
