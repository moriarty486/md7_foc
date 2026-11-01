/*
 * i2c_protocol.h — shared across all three ESP32 projects
 * Multi-ESP32 Synthesizer Communication Protocol
 *
 * This file defines the I²C address map, command codes, parameter IDs,
 * and enumerations used by Board A (Master), Board B (Motor Controller),
 * and Board C (Sound Engine).
 */
#pragma once

#include <stdint.h>

/* ── I²C Addresses ─────────────────────────────── */
#define I2C_ADDR_DISPLAY      0x08   /* Board A (master) */
#define I2C_ADDR_MOTOR        0x09   /* Board B */
#define I2C_ADDR_AUDIO        0x0A   /* Board C */
#define I2C_ADDR_AS5600       0x36   /* Magnetic encoder */

/* ── Heartbeat/Ping Command ────────────────────── */
#define CMD_PING              0xFF   /* Heartbeat ping → Board B replies with CMD_PONG */
#define CMD_PONG              0xFE   /* Heartbeat pong → Board B → Board A reply */

/* ── Board A → Board B Commands ────────────────── */
#define CMD_SET_MOTOR_ANGLE    0x10  /* + motor(1) + angle_hi(1) + angle_lo(1) */
#define CMD_READ_MOTOR_ANGLE   0x11  /* + motor(1) → angle_hi + angle_lo */
#define CMD_SET_MOTOR_MODE     0x12  /* + motor(1) + mode(1) */
#define CMD_SET_MOTOR_TORQUE   0x13  /* + motor(1) + torque(1) */
#define CMD_SET_MOTOR_DETENTS  0x14  /* + motor(1) + detents(2, big-endian) */
#define CMD_READ_BOTH_ANGLES   0x15  /* → m0_hi + m0_lo + m1_hi + m1_lo */
#define CMD_OCTAVE_SHIFT       0x16  /* Board B→A: + octave(1) [signed int8] */
#define CMD_MOTOR_STATUS       0x17  /* B→A: angles(4), octave, notches(2), signed velocity cdeg/s(4) */
#define CMD_CALIBRATE_ZERO      0x18  /* Board A→B: reset zero-point calibration */
#define CMD_SNAP_TO_ZERO        0x19  /* + motor_mask(1): 0x01=M0, 0x02=M1, 0x03=both */
#define CMD_MANUAL_OVERRIDE     0x1A  /* B→A: + motor(1) — user grabbed knob, auto-positioning stopped */
#define CMD_LOOPER_CASCADE      0x1B  /* A→B: + enable(1) — enable/disable M0→M1 cascade */
#define CMD_LOOPER_CASCADE_ACK  0x1C  /* B→A: + enable(1) + ok(1) — cascade state confirmed */
#define CMD_MOTOR_ESTOP         0x1D  /* A→B: immediate latched stop, no payload */
#define CMD_SET_MOTOR_VELOCITY  0x1E  /* + motor(1) + signed centideg/s hi,lo */
#define CMD_DJ_SPIN            0x1F  /* A→B: + motor(1) + on(1) — Board B owns the
                                      * 33 1/3 RPM deck platter spin */
#define CMD_DIAG_MOTOR         0x20  /* A→B: + motor(1) — factory self-test → B→A:
                                      * motor(1) + field_status(1) + healthy(1)
                                      * + angle_cdeg(2) + velocity_cdeg_s(2) */
#define CMD_SET_MOTOR_LIMITS   0x22  /* A→B: + motor(1) + lo_cdeg(2 BE) + hi_cdeg(2 BE)
                                      *  Soft ends for a knob: outside [lo,hi] Board B
                                      *  springs the disc back, so the knob cannot be
                                      *  pushed past them.  lo == hi disables. */
#define CMD_DIAG_MOTOR_DRIVE   0x21  /* A→B: + motor(1) — per-phase winding/drive
                                      * response → B→A: motor(1) + ok_bits(1) +
                                      * resp1(2) + resp2(2) + resp3(2) mrad/s */
#define CMD_UART_TEST          0x50  /* Board A→B: + seq(2) + payload(N) — echo back as CMD_UART_TEST_ACK */
#define CMD_UART_TEST_ACK      0x51  /* Board B→A: + seq(2) + payload(N) — test echo reply */
#define CMD_NOTE_ON            0x30  /* + note(1) + velocity(1) */
#define CMD_NOTE_OFF           0x31  /* + note(1) */
#define CMD_SELECT_PRESET      0x32  /* + preset(1) */
#define CMD_SET_PARAM          0x33  /* + param_id(1) + value(1) */
#define CMD_SET_BPM            0x34  /* + bpm_hi(1) + bpm_lo(1) */
#define CMD_PLAY_CHORD         0x35  /* + root(1) + quality(1) */
#define CMD_SET_OCTAVE         0x36  /* + octave(1) [signed] */
#define CMD_REQ_STATUS         0x37  /* → 7 bytes status */
#define CMD_LOOPER_CTL         0x38  /* + track(1) + action(1) */
#define CMD_SET_DRUM_PATTERN   0x39  /* + pattern(1) */
#define CMD_ALL_NOTES_OFF      0x3A  /* panic */
#define CMD_BEAT_PULSE         0x4B  /* Board A→B: + step(1) + velocity(1) — trigger haptic on beat */

/* ── Enums ──────────────────────────────────────── */
typedef enum {
    PRESET_ANALOG = 0,
    PRESET_FM,
    PRESET_SAMPLER
} sound_preset_t;

typedef enum {
    MOTOR_MODE_DETENT = 0,
    MOTOR_MODE_FREE_SPIN,
    MOTOR_MODE_SPRING_RETURN,
    MOTOR_MODE_END_STOP,
    /* Click landmarks without a positioning spring: the knob turns freely
     * and rests wherever it is left, but ticks once per detent. */
    MOTOR_MODE_HAPTIC_CLICKS,
    /* Detents with the soft "fine spacing" spring + click model at any
     * count.  The stiff spring law hunts once the cells get small, so a
     * mid-count knob (e.g. 36) needs the fine model to sit still. */
    MOTOR_MODE_FINE_DETENT
} motor_mode_t;

typedef enum {
    LOOPER_RECORD = 0,
    LOOPER_PLAY,
    LOOPER_STOP,
    LOOPER_OVERDUB,
    LOOPER_CLEAR
} looper_action_t;

typedef enum {
    PARAM_VOLUME          = 0x00,
    PARAM_FX_TYPE         = 0x01,
    PARAM_FX_MIX          = 0x02,
    PARAM_FX_TIME         = 0x03,
    PARAM_FX_FEEDBACK     = 0x04,
    PARAM_FX_RATE         = 0x05,
    PARAM_FILTER_CUTOFF   = 0x06,
    PARAM_FILTER_RES      = 0x07,
    PARAM_MOTOR0_ASSIGN   = 0x08,
    PARAM_MOTOR1_ASSIGN   = 0x09,
    PARAM_ARP_MODE        = 0x0A,
    PARAM_ARP_OCTAVES     = 0x0B
} param_id_t;

/* ── Semantic aliases for common effect parameters   */
#define I2C_PARAM_MASTER_VOLUME     PARAM_VOLUME
#define I2C_PARAM_REVERB            PARAM_FX_MIX        /* wet/dry for reverb */
#define I2C_PARAM_CHORUS            PARAM_FX_RATE       /* chorus rate */
#define I2C_PARAM_DELAY             PARAM_FX_TIME       /* delay time */
#define I2C_PARAM_FILTER_CUTOFF     PARAM_FILTER_CUTOFF
#define I2C_PARAM_FILTER_RESONANCE  PARAM_FILTER_RES

typedef enum {
    ASSIGN_FILTER_CUTOFF  = 0,
    ASSIGN_FILTER_RES,
    ASSIGN_FX_MIX,
    ASSIGN_FX_TIME,
    ASSIGN_VOLUME,
    ASSIGN_BPM,
    ASSIGN_ARP_RATE,
    ASSIGN_NONE
} motor_assign_t;

typedef enum {
    CHORD_MAJOR = 0,
    CHORD_MINOR,
    CHORD_DIM,
    CHORD_AUG
} chord_quality_t;

typedef enum {
    EFFECT_REVERB = 0,
    EFFECT_DELAY,
    EFFECT_CHORUS,
    EFFECT_FILTER,
    EFFECT_TREMOLO,
    EFFECT_FLANGER
} effect_type_t;
