/*
 * motor_control_b.cpp — Board B Motor Control API Implementation
 *
 * UART-facing APIs enqueue requests; each 1 kHz motor task exclusively
 * owns and mutates its BLDCMotor and associated control state.
 */
#include "motor_control_b.h"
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
#include <string.h>

static const char *TAG = "MOTOR_CTRL";

/* ── Extern references to main.cpp globals (C++ linkage) ── */
extern BLDCMotor  motor0;
extern BLDCMotor  motor1;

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
    MOTOR_CMD_HAPTIC,
    MOTOR_CMD_SET_DETENTS,
    MOTOR_CMD_SET_POSITION,
    MOTOR_CMD_SNAP_ZERO,
    MOTOR_CMD_BEAT_ADVANCE,
    MOTOR_CMD_OVERRIDE_POSITION,
    MOTOR_CMD_CLEAR_POSITION,
    MOTOR_CMD_MOVE_DELTA,
    MOTOR_CMD_CAPTURE_ZERO,
    MOTOR_CMD_ESTOP,
} motor_command_type_t;

typedef struct {
    motor_command_type_t type;
    motor_mode_t mode;
    int8_t signed_value;
    uint16_t value_u16;
    uint32_t duration_ms;
    float value_float;
    TaskHandle_t notify_task;
} motor_command_t;

typedef enum {
    POSITION_SOURCE_TRACK,
    POSITION_SOURCE_SNAP,
    POSITION_SOURCE_BEAT,
    POSITION_SOURCE_SPRING_RETURN,
    POSITION_SOURCE_OVERRIDE,
    POSITION_SOURCE_DELTA,
} position_source_t;

#define MOTOR_COMMAND_QUEUE_DEPTH 32

static QueueHandle_t s_command_queue[2] = { NULL, NULL };
static std::atomic<bool> s_system_fault{false};
static std::atomic<uint8_t> s_mode[2] = {
    (uint8_t)MOTOR_MODE_DETENT,
    (uint8_t)MOTOR_MODE_FREE_SPIN,
};
static std::atomic<uint16_t> s_detents[2] = { 5, 5 };
static std::atomic<float> s_angle_deg[2] = { 0.0f, 0.0f };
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
static int64_t s_position_release_at[2] = { 0, 0 };
static TaskHandle_t s_position_notify_task[2] = { NULL, NULL };
static int64_t s_position_kick_until[2] = { 0, 0 };
static float s_position_kick_voltage[2] = { 0.0f, 0.0f };
static bool s_commanded_torque_active[2] = { false, false };
static float s_commanded_torque_voltage[2] = { 0.0f, 0.0f };
static bool s_estopped[2] = { false, false };

static BLDCMotor *motor_for(uint8_t motor_idx)
{
    return motor_idx == 0 ? &motor0 : &motor1;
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
    if (mode > MOTOR_MODE_END_STOP) {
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
    command.signed_value = torque_pct;
    queue_command(motor_idx, &command);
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
    float deg = (raw_angle_rad - s_angle_offset[motor_idx]) *
                180.0f / (float)M_PI;
    deg = fmodf(deg, 360.0f);
    if (deg < 0.0f) deg += 360.0f;
    s_angle_deg[motor_idx].store(deg, std::memory_order_release);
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
    motor->target = target;
}

static void clear_position_owned(uint8_t motor_idx)
{
    s_position_active[motor_idx] = false;
    s_position_angle_engaged[motor_idx] = false;
    s_position_manual_override[motor_idx] = false;
    s_position_release_at[motor_idx] = 0;
    s_position_notify_task[motor_idx] = NULL;
    s_position_kick_until[motor_idx] = 0;
    s_position_kick_voltage[motor_idx] = 0.0f;
    if (motor_idx == 0) s_m0_auto_positioning = false;
}

static void engage_angle_owned(uint8_t motor_idx)
{
    BLDCMotor *motor = motor_for(motor_idx);
    motor->controller = MotionControlType::angle;
    motor->torque_controller = TorqueControlType::voltage;
    motor->PID_velocity.reset();
    motor->target = s_position_target_raw_rad[motor_idx];
    s_position_angle_engaged[motor_idx] = true;
}

static void arm_position_raw_owned(uint8_t motor_idx, float target_raw,
                                   float target_cal, uint32_t duration_ms,
                                   position_source_t source,
                                   float kick_voltage, uint32_t kick_ms,
                                   TaskHandle_t notify_task = NULL)
{
    s_position_target_raw_rad[motor_idx] = target_raw;
    s_position_target_cal_rad[motor_idx] = wrap_2pi(target_cal);
    s_position_active[motor_idx] = true;
    s_position_manual_override[motor_idx] = (source == POSITION_SOURCE_TRACK);
    s_position_release_at[motor_idx] = duration_ms == 0
        ? 0 : esp_timer_get_time() + (int64_t)duration_ms * 1000;
    s_position_notify_task[motor_idx] = notify_task;
    s_position_kick_until[motor_idx] = kick_ms == 0
        ? 0 : esp_timer_get_time() + (int64_t)kick_ms * 1000;
    s_position_kick_voltage[motor_idx] = kick_voltage;
    s_position_angle_engaged[motor_idx] = false;
    s_commanded_torque_active[motor_idx] = false;
    s_estopped[motor_idx] = false;
    if (kick_ms > 0) configure_torque_owned(motor_idx, kick_voltage);
    else engage_angle_owned(motor_idx);

    if (motor_idx == 0 && source == POSITION_SOURCE_TRACK) {
        s_m0_auto_positioning = true;
        s_m0_octave_frozen = true;
        s_m0_auto_target_rad = s_position_target_cal_rad[motor_idx];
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

static void apply_mode_owned(uint8_t motor_idx, motor_mode_t mode)
{
    clear_position_owned(motor_idx);
    s_commanded_torque_active[motor_idx] = false;
    s_estopped[motor_idx] = false;
    s_mode[motor_idx].store((uint8_t)mode, std::memory_order_release);
    configure_torque_owned(motor_idx, 0.0f);

    if (motor_idx == 0) {
        s_m0_octave_frozen = false;
        s_m0_override_ts = 0;
    }

    if (mode == MOTOR_MODE_SPRING_RETURN) {
        arm_position_calibrated_owned(motor_idx, 0.0f, 0,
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
            apply_mode_owned(motor_idx, command.mode);
            if (motor_idx == 0 && command.signed_value != 0) {
                s_m0_override_ts = grab_timestamp;
            }
            break;
        }
        case MOTOR_CMD_SET_TORQUE:
            clear_position_owned(motor_idx);
            if (motor_idx == 0) s_m0_octave_frozen = false;
            s_estopped[motor_idx] = false;
            s_commanded_torque_active[motor_idx] = true;
            s_commanded_torque_voltage[motor_idx] =
                (float)command.signed_value * 0.045f;
            configure_torque_owned(motor_idx,
                                   s_commanded_torque_voltage[motor_idx]);
            break;
        case MOTOR_CMD_HAPTIC:
            s_haptic_pulse_voltage[motor_idx] =
                (float)command.signed_value * 0.045f;
            s_haptic_pulse_until[motor_idx] = esp_timer_get_time() +
                (int64_t)command.duration_ms * 1000;
            break;
        case MOTOR_CMD_SET_DETENTS:
            s_detents[motor_idx].store(command.value_u16,
                                       std::memory_order_release);
            ESP_LOGI(TAG, "Motor %u detents=%u", motor_idx,
                     (unsigned)command.value_u16);
            break;
        case MOTOR_CMD_SET_POSITION:
            if (motor_idx == 0 && s_m0_override_ts != 0) {
                int64_t elapsed = esp_timer_get_time() - s_m0_override_ts;
                if (elapsed < 500000) {
                    ESP_LOGI(TAG, "M0 SET_ANGLE ignored during grab cooldown");
                    break;
                }
                s_m0_override_ts = 0;
            }
            arm_position_calibrated_owned(
                motor_idx,
                (float)command.value_u16 * (float)M_PI / 18000.0f,
                0, POSITION_SOURCE_TRACK, 0.0f, 0);
            break;
        case MOTOR_CMD_SNAP_ZERO:
            arm_position_calibrated_owned(motor_idx, 0.0f, 800,
                                          POSITION_SOURCE_SNAP, 0.0f, 0,
                                          command.notify_task);
            break;
        case MOTOR_CMD_BEAT_ADVANCE: {
            uint16_t detents = motor_control_get_detents(motor_idx);
            float step = 2.0f * (float)M_PI / (float)detents;
            float current_cal = wrap_2pi(motor->shaft_angle -
                                         s_angle_offset[motor_idx]);
            float nearest = roundf(current_cal / step);
            float next = wrap_2pi((nearest + 1.0f) * step);
            arm_position_calibrated_owned(motor_idx, next, 300,
                                          POSITION_SOURCE_BEAT,
                                          0.25f * 4.5f, 15);
            break;
        }
        case MOTOR_CMD_OVERRIDE_POSITION:
            arm_position_calibrated_owned(
                motor_idx,
                (float)command.value_u16 * (float)M_PI / 18000.0f,
                command.duration_ms, POSITION_SOURCE_OVERRIDE, 0.0f, 0);
            break;
        case MOTOR_CMD_CLEAR_POSITION:
            apply_mode_owned(motor_idx, motor_control_get_mode(motor_idx));
            break;
        case MOTOR_CMD_MOVE_DELTA: {
            float delta = command.value_float * (float)M_PI / 180.0f;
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
            s_calibration_candidate[motor_idx].store(
                wrap_2pi(motor->shaft_angle), std::memory_order_release);
            if (command.notify_task) xTaskNotifyGive(command.notify_task);
            break;
        case MOTOR_CMD_ESTOP:
            clear_position_owned(motor_idx);
            if (motor_idx == 0) s_m0_octave_frozen = false;
            s_commanded_torque_active[motor_idx] = false;
            s_estopped[motor_idx] = true;
            configure_torque_owned(motor_idx, 0.0f);
            break;
        }
    }
}

bool motor_control_run_position(uint8_t motor_idx)
{
    if (motor_idx > 1 || !s_position_active[motor_idx]) return false;

    int64_t now = esp_timer_get_time();
    if (s_position_release_at[motor_idx] != 0 &&
        now >= s_position_release_at[motor_idx]) {
        TaskHandle_t notify_task = s_position_notify_task[motor_idx];
        apply_mode_owned(motor_idx, motor_control_get_mode(motor_idx));
        if (notify_task) xTaskNotifyGive(notify_task);
        if (!s_position_active[motor_idx]) return false;
    }

    BLDCMotor *motor = motor_for(motor_idx);
    if (s_position_kick_until[motor_idx] != 0 &&
        now < s_position_kick_until[motor_idx]) {
        configure_torque_owned(motor_idx, s_position_kick_voltage[motor_idx]);
        motor->move();
        return true;
    }

    s_position_kick_until[motor_idx] = 0;
    if (!s_position_angle_engaged[motor_idx]) engage_angle_owned(motor_idx);
    motor->target = s_position_target_raw_rad[motor_idx];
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
        if (motor_control_system_faulted() ||
            xQueueSend(s_command_queue[i], &command,
                       pdMS_TO_TICKS(100)) != pdTRUE) {
            ESP_LOGE(TAG, "Unable to queue zero snap for motor %d", i);
            return false;
        }
        command_count++;
    }

    for (int i = 0; i < command_count; i++) {
        if (ulTaskNotifyTake(pdFALSE, pdMS_TO_TICKS(2000)) == 0) {
            ESP_LOGE(TAG, "Zero snap completion timeout");
            return false;
        }
    }

    for (int i = 0; i < 2; i++) {
        if (!(mask & (1 << i))) continue;
        float angle = motor_control_get_angle_deg((uint8_t)i);
        float zero_error = angle > 180.0f ? 360.0f - angle : angle;
        if (zero_error > 5.0f) {
            ESP_LOGE(TAG, "Motor %d zero snap missed target by %.2f deg",
                     i, (double)zero_error);
            return false;
        }
    }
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
 * ───────────────────────────────────────────────── */
void motor_control_beat_advance(uint8_t motor_idx)
{
    if (motor_idx > 1) return;
    motor_command_t command = {};
    command.type = MOTOR_CMD_BEAT_ADVANCE;
    queue_command(motor_idx, &command);
}
