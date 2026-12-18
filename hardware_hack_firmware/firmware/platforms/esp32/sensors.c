/** @file sensors.c
 * @brief Background IR qualification and interrupt-timestamped ultrasonic capture.
 * Owns echo ISR state; a short critical section protects snapshots and timestamps.
 */
#include "sensors.h"
#include "sensor_logic.h"
#include <stddef.h>
#include <stdint.h>
#include "app_config.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_rom_sys.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char * const TAG = "sensors";
static portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED;
static sensor_logic_t s_logic;
static bool s_attempted;
static bool s_waiting;
static bool s_risen;
static bool s_complete;
static int64_t s_started_us;
static int64_t s_rise_us;
static uint32_t s_echo_us;
static esp_timer_handle_t s_deadline_timer;
static StaticTask_t s_task_control;
static StackType_t s_stack[APP_SENSOR_STACK_BYTES / sizeof(StackType_t)];

/* ISR only timestamps edges inside the current bounded acquisition window. */
static void sensors_echo_edge(void *argument)
{
    (void)argument;
    const int level = gpio_get_level((gpio_num_t)APP_US_ECHO_GPIO);
    const int64_t now_us = esp_timer_get_time();
    portENTER_CRITICAL_ISR(&s_lock);
    if (s_waiting && !s_complete && ((now_us - s_started_us) < APP_US_TIMEOUT_US))
    {
        if ((level != 0) && !s_risen)
        {
            s_rise_us = now_us;
            s_risen = true;
        }
        else if ((level == 0) && s_risen)
        {
            const int64_t duration_us = now_us - s_rise_us;
            if ((duration_us > 0) && (duration_us < APP_US_TIMEOUT_US))
            {
                s_echo_us = (uint32_t)duration_us;
                s_complete = true;
            }
        }
    }
    portEXIT_CRITICAL_ISR(&s_lock);
}

/* Keep each completed sample atomic with respect to GET/status readers. */
static void sensors_publish(uint32_t echo_us)
{
    portENTER_CRITICAL(&s_lock);
    const bool became_full = sensor_logic_sample(&s_logic, echo_us, APP_BIN_THRESHOLD_CM,
        APP_BIN_REQUIRED_READINGS, APP_US_PER_CM);
    const float distance_cm = s_logic.ultrasonic_cm;
    portEXIT_CRITICAL(&s_lock);
    if (became_full)
    {
        ESP_LOGW(TAG, "[WARN] BIN_FULL distance=%.2fcm", (double)distance_cm);
    }
    if (echo_us == 0U)
    {
        ESP_LOGW(TAG, "US timeout/invalid; distance=-1.0cm");
    }
    else
    {
        ESP_LOGI(TAG, "US echo_us=%lu distance=%.2fcm", (unsigned long)echo_us, (double)distance_cm);
    }
}

/* Expire acquisition independently of the lower-priority sensor task wakeup.
 * ESP timer task dispatch has scheduling jitter; this is not a hard real-time bound.
 */
static void sensors_deadline(void *argument)
{
    (void)argument;
    bool expired = false;
    int64_t elapsed_us = 0;
    portENTER_CRITICAL(&s_lock);
    if (s_waiting && !s_complete &&
        ((esp_timer_get_time() - s_started_us) >= APP_US_TIMEOUT_US))
    {
        elapsed_us = esp_timer_get_time() - s_started_us;
        s_waiting = false;
        s_logic.ultrasonic_cm = -1.0f;
        s_logic.low_count = 0U;
        expired = true;
    }
    portEXIT_CRITICAL(&s_lock);
    if (expired)
    {
        ESP_LOGW(TAG, "US deadline expired age_us=%lld limit_us=%lu distance=-1.0cm consecutive=0",
            (long long)elapsed_us, (unsigned long)APP_US_TIMEOUT_US);
    }
}

/* A 10-us trigger is the only bounded spin; echo acquisition never busy-waits. */
static void us_sensor_task(void *argument)
{
    (void)argument;
    uint32_t last_poll_ms = (uint32_t)(esp_timer_get_time() / 1000) - APP_US_POLL_MS;
    TickType_t wake = xTaskGetTickCount();
    for (;;)
    {
        const int64_t now_us = esp_timer_get_time();
        const uint32_t now_ms = (uint32_t)(now_us / 1000);
        const bool present = gpio_get_level((gpio_num_t)APP_IR_GPIO) == 0;
        bool sample_ready = false;
        uint32_t echo_us = 0U;
        bool timed_out = false;
        bool saw_rise = false;
        int64_t rise_age_us = 0;
        portENTER_CRITICAL(&s_lock);
        const bool was_present = s_logic.is_present;
        sensor_logic_ir(&s_logic, present, now_ms, APP_IR_DEBOUNCE_MS);
        const bool ir_changed = was_present != s_logic.is_present;
        if (s_waiting && (s_complete || ((now_us - s_started_us) >= APP_US_TIMEOUT_US)))
        {
            timed_out = !s_complete;
            saw_rise = s_risen;
            rise_age_us = s_risen ? now_us - s_rise_us : 0;
            echo_us = s_complete ? s_echo_us : 0U;
            s_waiting = false;
            sample_ready = true;
        }
        portEXIT_CRITICAL(&s_lock);
        if (ir_changed)
        {
            ESP_LOGI(TAG, "[EVENT] IR %s", present ? "PRESENT" : "CLEAR");
        }
        if (sample_ready)
        {
            if (timed_out)
            {
                ESP_LOGW(TAG, "US capture deadline: rise=%d echo_level=%d rise_age_us=%lld",
                    saw_rise ? 1 : 0, gpio_get_level((gpio_num_t)APP_US_ECHO_GPIO),
                    (long long)rise_age_us);
            }
            sensors_publish(echo_us);
        }
        /* Skip missed periods instead of issuing catch-up bursts. */
        if ((uint32_t)(now_ms - last_poll_ms) >= APP_US_POLL_MS)
        {
            last_poll_ms = now_ms;
            const bool echo_idle = gpio_get_level((gpio_num_t)APP_US_ECHO_GPIO) == 0;
            if (!echo_idle)
            {
                ESP_LOGW(TAG, "US echo stuck HIGH before trigger");
                sensors_publish(0U);
            }
            else
            {
                portENTER_CRITICAL(&s_lock);
                s_started_us = esp_timer_get_time();
                s_risen = false;
                s_complete = false;
                s_waiting = true;
                portEXIT_CRITICAL(&s_lock);
                if (esp_timer_is_active(s_deadline_timer))
                {
                    const esp_err_t stop_status = esp_timer_stop(s_deadline_timer);
                    if (stop_status != ESP_OK)
                    {
                        ESP_LOGE(TAG, "deadline timer stop failed: %d", stop_status);
                    }
                }
                const esp_err_t deadline_status = esp_timer_start_once(s_deadline_timer, APP_US_TIMEOUT_US);
                if (deadline_status != ESP_OK)
                {
                    ESP_LOGE(TAG, "deadline timer start failed: %d", deadline_status);
                }
                const esp_err_t high_status = gpio_set_level((gpio_num_t)APP_US_TRIG_GPIO, 1U);
                esp_rom_delay_us(APP_US_TRIGGER_US);
                const esp_err_t low_status = gpio_set_level((gpio_num_t)APP_US_TRIG_GPIO, 0U);
                if ((high_status != ESP_OK) || (low_status != ESP_OK))
                {
                    ESP_LOGE(TAG, "US trigger failed high=%d low=%d", high_status, low_status);
                    portENTER_CRITICAL(&s_lock);
                    s_waiting = false;
                    portEXIT_CRITICAL(&s_lock);
                    sensors_publish(0U);
                }
            }
        }
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(APP_SENSOR_STEP_MS) > 0U ?
            pdMS_TO_TICKS(APP_SENSOR_STEP_MS) : 1U);
    }
}

bool sensors_start(void)
{
    if (s_attempted)
    {
        return false;
    }
    s_attempted = true;
    sensor_logic_init(&s_logic);
    const esp_timer_create_args_t deadline_args = {
        .callback = sensors_deadline, .name = "echo_deadline"
    };
    const esp_err_t timer_status = esp_timer_create(&deadline_args, &s_deadline_timer);
    if (timer_status != ESP_OK)
    {
        ESP_LOGE(TAG, "deadline timer creation failed: %d", timer_status);
        return false;
    }
    const esp_err_t install = gpio_install_isr_service(0);
    if ((install != ESP_OK) && (install != ESP_ERR_INVALID_STATE))
    {
        ESP_LOGE(TAG, "echo ISR service failed: %d", install);
        return false;
    }
    esp_err_t status = gpio_set_intr_type((gpio_num_t)APP_US_ECHO_GPIO, GPIO_INTR_ANYEDGE);
    if (status == ESP_OK)
    {
        status = gpio_isr_handler_add((gpio_num_t)APP_US_ECHO_GPIO, sensors_echo_edge, NULL);
    }
    if (status != ESP_OK)
    {
        ESP_LOGE(TAG, "echo ISR setup failed: %d", status);
        return false;
    }
    /* ESP-IDF task stack depth is bytes, including for static task creation. */
    TaskHandle_t task = xTaskCreateStatic(us_sensor_task, "us_sensor_task",
        APP_SENSOR_STACK_BYTES, NULL, APP_SENSOR_PRIORITY, s_stack, &s_task_control);
    if (task == NULL)
    {
        ESP_LOGE(TAG, "sensor task failed free_heap=%lu", (unsigned long)xPortGetFreeHeapSize());
        return false;
    }
    ESP_LOGI(TAG, "sensor acquisition started; trig=%d echo=%d IR=%d", APP_US_TRIG_GPIO,
        APP_US_ECHO_GPIO, APP_IR_GPIO);
    return true;
}

bool sensors_snapshot(sensors_snapshot_t *snapshot, bool consume_event)
{
    if (snapshot == NULL)
    {
        return false;
    }
    portENTER_CRITICAL(&s_lock);
    /* Never expose an expired acquisition as a valid last reading, even if
     * timer dispatch is delayed by higher-priority work.
     */
    if (s_waiting && !s_complete &&
        ((esp_timer_get_time() - s_started_us) >= APP_US_TIMEOUT_US))
    {
        s_logic.ultrasonic_cm = -1.0f;
        s_logic.low_count = 0U;
    }
    *snapshot = (sensors_snapshot_t){ .ir_triggered = s_logic.is_present,
        .bin_full = s_logic.bin_full, .ultrasonic_cm = s_logic.ultrasonic_cm };
    const bool falling = s_logic.falling_pending;
    if (consume_event)
    {
        s_logic.falling_pending = false;
    }
    portEXIT_CRITICAL(&s_lock);
    return falling;
}
