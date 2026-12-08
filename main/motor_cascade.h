/*
 * motor_cascade.h — M0→M1 bidirectional cascade for Drum Looper mode
 *
 * M0 (4-detent bar knob) follows M1 (16-detent step knob) one way: every M1
 * detent moves M0 one detent via SET_ANGLE, so M0 makes one turn per bar
 * while M1 makes one turn per 4 bars.  Turning M0 by hand never moves M1 —
 * M1 is the authority (beat or hand).
 *
 * Only active in looper mode — disable for free play / other modes.
 */
#pragma once

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/** Initialise cascade state. Call once at boot. */
void motor_cascade_init(void);

/** Enable / disable the cascade (on in looper, off elsewhere). */
void motor_cascade_set_active(bool active);

/** True while the hand is holding M0 (a commanded step has not arrived). */
bool motor_cascade_m0_held(void);

/** Returns true if cascade is currently active. */
bool motor_cascade_is_active(void);

/** Call on every beat pulse: the cascade treats a hand nudge on M0 as a
 *  relative one-detent deviation while the transport is running, instead of
 *  an accumulated target the beat keeps invalidating. */
void motor_cascade_note_beat(void);

/**
 * Process one update tick.  Call from the main motor loop.
 *
 * @param m0_notch    Current M0 notch (0..m0_det-1)
 * @param m1_notch    Current M1 notch (0..m1_det-1)
 * @param m0_det      M0 detent count (usually 4)
 * @param m1_det      M1 detent count (usually 16)
 * @param out_m1_notch [out] Adjusted M1 notch after cascade
 * @param out_changed  [out] true if M1 notch changed this tick
 */
void motor_cascade_update(uint8_t  m0_notch,
                          uint8_t  m1_notch,
                          int      m0_det,
                          int      m1_det,
                          uint8_t *out_m1_notch,
                          bool    *out_changed);

#ifdef __cplusplus
}
#endif
