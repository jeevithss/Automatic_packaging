/** @file conveyor_runtime.c
 * @brief Single-owner FSM task, atomic reservations and independent Wi-Fi safety gate.
 */
#include "conveyor_runtime.h"
#include <stddef.h>
#include "app_config.h"
#include "motor_ctrl.h"
#include "servo_ctrl.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
typedef struct { bool reverse; uint32_t duration_ms; uint32_t epoch; } conveyor_command_t;
static portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED;
static conveyor_fsm_t s_fsm;
static conveyor_status_t s_status;
static bool s_started;
static bool s_reserved;
static bool s_manual_clearance;
static bool s_ip;
static uint32_t s_ipv4;
static uint32_t s_epoch;
static QueueHandle_t s_queue;
static StaticQueue_t s_queue_control;
static uint8_t s_queue_storage[sizeof(conveyor_command_t)];
static StaticTask_t s_task_control;
static StackType_t s_stack[APP_FSM_STACK_BYTES / sizeof(StackType_t)];
static bool (*s_server_start)(void);
static conveyor_decision_t (*s_classify)(void);
static const char * const TAG = "conveyor_fsm";

bool conveyor_runtime_bind(bool (*server_start)(void), conveyor_decision_t (*classify)(void))
{
    if (s_started || (server_start == NULL) || (classify == NULL)) { return false; }
    s_server_start = server_start;
    s_classify = classify;
    return true;
}
void conveyor_runtime_network(bool has_ip, uint32_t ipv4)
{
    /* Serialize readiness with disable; the FSM validates epoch before arming. */
    if (!motor_ctrl_network(has_ip)) { ESP_LOGE(TAG, "network safety gate failed"); }
    portENTER_CRITICAL(&s_lock);
    s_ip = has_ip;
    s_ipv4 = ipv4;
    ++s_epoch;
    s_status.stby = false;
    /* The FSM may be blocked in HTTP; publish inhibition without waiting for it. */
    s_status.state = CON_BOOT_WAIT_WIFI;
    s_reserved = false;
    portEXIT_CRITICAL(&s_lock);
    if (!has_ip) { ESP_LOGW(TAG, "[WARN] WIFI_LOST"); }
}
bool conveyor_runtime_submit(bool reverse, uint32_t duration_ms)
{
    if (!s_started || (duration_ms == 0U) || (duration_ms > APP_CON_MAX_DURATION_MS))
    { return false; }
    portENTER_CRITICAL(&s_lock);
    const bool eligible = (s_status.state == CON_IDLE) && s_status.stby && !s_reserved &&
        !(reverse && s_status.unresolved) && !s_manual_clearance;
    bool accepted = false;
    if (eligible)
    {
        const conveyor_command_t command = { reverse, duration_ms, s_epoch };
        s_reserved = true;
        accepted = xQueueSend(s_queue, &command, 0) == pdTRUE;
        if (!accepted) { s_reserved = false; }
    }
    portEXIT_CRITICAL(&s_lock);
    return accepted;
}
void conveyor_runtime_status(conveyor_status_t *status)
{
    if (status != NULL)
    {
        portENTER_CRITICAL(&s_lock);
        *status = s_status;
        portEXIT_CRITICAL(&s_lock);
        (void)sensors_snapshot(&status->sensors, false);
    }
}

/* Never resume an interrupted phase or consume a stale classification result. */
static bool conveyor_action(conveyor_action_t action, uint32_t now_ms, uint32_t epoch)
{
    switch (action)
    {
        case CON_ACTION_NONE: return true;
        case CON_ACTION_FORWARD: return motor_ctrl_start(false, now_ms);
        case CON_ACTION_REVERSE: return motor_ctrl_start(true, now_ms);
        case CON_ACTION_BRAKE:
            ESP_LOGI(TAG, "[EVENT] OBJECT_DETECTED");
            return motor_ctrl_stop(true, now_ms);
        case CON_ACTION_STOP: return motor_ctrl_stop(false, now_ms);
        case CON_ACTION_ACCEPT: return servo_ctrl_set(SERVO_ACCEPT);
        case CON_ACTION_REJECT: return servo_ctrl_set(SERVO_REJECT);
        case CON_ACTION_NEUTRAL: return servo_ctrl_set(SERVO_NEUTRAL);
        case CON_ACTION_CLASSIFY:
        {
            if (!servo_ctrl_set(SERVO_NEUTRAL)) { return false; }
            ESP_LOGI(TAG, "classification requested while stationary");
            const conveyor_decision_t decision = s_classify != NULL ? s_classify() : CON_DECISION_ERROR;
            portENTER_CRITICAL(&s_lock);
            const bool fresh = (epoch == s_epoch) && s_ip;
            portEXIT_CRITICAL(&s_lock);
            if (!fresh || !motor_ctrl_is_armed()) { return false; }
            if (decision == CON_DECISION_ERROR)
            { ESP_LOGE(TAG, "[ERR] CLASSIFY_FAILED reason=client_unavailable_or_invalid_response"); }
            else { ESP_LOGI(TAG, "classify decision=%s", decision == CON_DECISION_ACCEPT ? "ACCEPT" : "REJECT"); }
            const uint32_t finished_ms = (uint32_t)(esp_timer_get_time() / 1000);
            const conveyor_action_t next = conveyor_fsm_decide(&s_fsm, decision, finished_ms);
            ESP_LOGI(TAG, "[STATE] CLASSIFYING -> %s", conveyor_fsm_state_name(s_fsm.state));
            if (next == CON_ACTION_ACCEPT) { return servo_ctrl_set(SERVO_ACCEPT); }
            if (next == CON_ACTION_REJECT) { return servo_ctrl_set(SERVO_REJECT); }
            return servo_ctrl_set(SERVO_NEUTRAL);
        }
        default: return false;
    }
}

/* All FSM fields are owned here; readers only access published status copies. */
static void conveyor_fsm_task(void *argument)
{
    (void)argument;
    uint32_t active_epoch = 0U;
    const conveyor_timing_t timing = { APP_MOTOR_BRAKE_MS, APP_SERVO_SETTLE_MS, APP_SORT_CLEAR_MS };
    for (;;)
    {
        const uint32_t now_ms = (uint32_t)(esp_timer_get_time() / 1000);
        sensors_snapshot_t sensors;
        const bool falling = sensors_snapshot(&sensors, true);
        portENTER_CRITICAL(&s_lock);
        const uint32_t epoch = s_epoch;
        const bool has_ip = s_ip;
        const esp_ip4_addr_t ipv4 = { .addr = s_ipv4 };
        portEXIT_CRITICAL(&s_lock);
        const conveyor_state_t old_state = s_fsm.state;
        if (epoch != active_epoch)
        {
            conveyor_fsm_interrupt(&s_fsm);
            active_epoch = epoch;
            if (!servo_ctrl_set(SERVO_NEUTRAL)) { ESP_LOGE(TAG, "neutral recovery failed"); }
        }
        conveyor_fsm_presence(&s_fsm, sensors.ir_triggered);
        if (has_ip && (s_fsm.state == CON_BOOT_WAIT_WIFI) && (s_server_start != NULL))
        {
            if (s_server_start())
            {
                portENTER_CRITICAL(&s_lock);
                const bool fresh = (epoch == s_epoch) && s_ip;
                portEXIT_CRITICAL(&s_lock);
                if (fresh && motor_ctrl_arm())
                {
                    if (conveyor_fsm_arm(&s_fsm))
                    {
                        ESP_LOGI(TAG, "[STATE] ARMED ip=" IPSTR, IP2STR(&ipv4));
                    }
                }
            }
        }
        if (motor_ctrl_is_armed())
        {
            conveyor_command_t command;
            conveyor_action_t action = CON_ACTION_NONE;
            if (xQueueReceive(s_queue, &command, 0) == pdTRUE)
            {
                if (command.epoch == epoch)
                {
                    action = conveyor_fsm_command(&s_fsm, command.reverse,
                        command.duration_ms, sensors.ir_triggered, now_ms);
                }
            }
            if (action == CON_ACTION_NONE)
            { action = conveyor_fsm_step(&s_fsm, falling, now_ms, &timing); }
            if ((action == CON_ACTION_STOP) &&
                ((old_state == CON_FORWARD) || (old_state == CON_REVERSE)))
            {
                ESP_LOGI(TAG, "[TIMEOUT] move duration elapsed");
            }
            /* Publish entry before the blocking classifier can change state again. */
            if ((action == CON_ACTION_CLASSIFY) && (old_state != CON_CLASSIFYING))
            {
                ESP_LOGI(TAG, "[STATE] %s -> CLASSIFYING", conveyor_fsm_state_name(old_state));
            }
            if (!motor_ctrl_tick(now_ms) || !conveyor_action(action, now_ms, epoch))
            {
                if (!motor_ctrl_disable()) { ESP_LOGE(TAG, "actuator safety disable failed"); }
                conveyor_fsm_interrupt(&s_fsm);
            }
        }
        if (old_state != s_fsm.state)
        { ESP_LOGI(TAG, "[STATE] %s -> %s", conveyor_fsm_state_name(old_state), conveyor_fsm_state_name(s_fsm.state)); }
        const bool armed = motor_ctrl_is_armed();
        portENTER_CRITICAL(&s_lock);
        s_manual_clearance = s_fsm.manual_clearance;
        s_status = (conveyor_status_t){ .state = s_ip ? s_fsm.state : CON_BOOT_WAIT_WIFI, .stby = armed && s_ip,
            .unresolved = s_fsm.unresolved || s_fsm.manual_clearance,
            .accept_count = s_fsm.accept_count, .reject_count = s_fsm.reject_count, .sensors = sensors };
        if ((s_fsm.state == CON_IDLE) && (uxQueueMessagesWaiting(s_queue) == 0U)) { s_reserved = false; }
        portEXIT_CRITICAL(&s_lock);
        vTaskDelay(pdMS_TO_TICKS(APP_FSM_STEP_MS) > 0U ? pdMS_TO_TICKS(APP_FSM_STEP_MS) : 1U);
    }
}
bool conveyor_runtime_start(void)
{
    if (s_started) { return false; }
    s_started = true;
    conveyor_fsm_init(&s_fsm);
    s_status.state = CON_BOOT_WAIT_WIFI;
    s_queue = xQueueCreateStatic(1U, sizeof(conveyor_command_t), s_queue_storage, &s_queue_control);
    if (s_queue == NULL) { ESP_LOGE(TAG, "command queue creation failed"); return false; }
    if (xTaskCreateStatic(conveyor_fsm_task, "conveyor_fsm", APP_FSM_STACK_BYTES, NULL,
        APP_FSM_PRIORITY, s_stack, &s_task_control) == NULL)
    { ESP_LOGE(TAG, "FSM task creation failed free_heap=%lu", (unsigned long)xPortGetFreeHeapSize()); return false; }
    ESP_LOGI(TAG, "[STATE] BOOT_WAIT_WIFI; FSM started");
    return true;
}
