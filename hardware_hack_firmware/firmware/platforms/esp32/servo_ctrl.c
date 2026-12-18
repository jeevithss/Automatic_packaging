/** @file servo_ctrl.c
 * @brief Owns LEDC timer 1 and channel 2 for the MG90S diverter.
 */
#include "servo_ctrl.h"
#include "app_config.h"
#include "driver/ledc.h"
#include "esp_log.h"
#include "motor_ctrl.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <stddef.h>
static bool s_ready;
static const char * const TAG = "servo_ctrl";
bool servo_ctrl_set(servo_position_t position)
{
    uint32_t pulse_us = 0U;
    switch (position)
    {
        case SERVO_NEUTRAL: pulse_us = APP_SERVO_NEUTRAL_US; break;
        case SERVO_ACCEPT: pulse_us = APP_SERVO_ACCEPT_US; break;
        case SERVO_REJECT: pulse_us = APP_SERVO_REJECT_US; break;
        default: return false;
    }
    if (!s_ready)
    {
        return false;
    }
    const uint32_t duty = ((UINT32_C(1) << APP_SERVO_RESOLUTION_BITS) * pulse_us
        + APP_SERVO_PERIOD_US / 2U) / APP_SERVO_PERIOD_US;
    esp_err_t status = ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_2, duty);
    if (status == ESP_OK)
    {
        status = ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_2);
    }
    if (status != ESP_OK)
    {
        ESP_LOGE(TAG, "servo output failed: %d", status);
        return false;
    }
    ESP_LOGI(TAG, "servo position=%d pulse_us=%lu", (int)position, (unsigned long)pulse_us);
    return true;
}
bool servo_ctrl_bench_test(void)
{
    if (APP_SERVO_BENCH_TEST_ENABLED == 0)
    {
        return true;
    }
    if (!motor_ctrl_disable())
    {
        return false;
    }
    const servo_position_t positions[] = {
        SERVO_NEUTRAL, SERVO_ACCEPT, SERVO_REJECT, SERVO_NEUTRAL
    };
    ESP_LOGW(TAG, "BENCH servo sweep: 90 -> 45 -> 135 -> 90 degrees; motors inhibited");
    for (size_t index = 0U; index < sizeof(positions) / sizeof(positions[0]); ++index)
    {
        if (!servo_ctrl_set(positions[index]))
        {
            const bool neutral = servo_ctrl_set(SERVO_NEUTRAL);
            ESP_LOGE(TAG, "BENCH aborted; neutral command success=%d", neutral ? 1 : 0);
            return false;
        }
        vTaskDelay(pdMS_TO_TICKS(APP_SERVO_BENCH_HOLD_MS));
    }
    ESP_LOGI(TAG, "BENCH commands complete; physical movement NOT verified");
    return true;
}

bool servo_ctrl_init(void)
{
    if (s_ready)
    {
        return false;
    }
    const ledc_timer_config_t timer = {
        .speed_mode = LEDC_LOW_SPEED_MODE, .duty_resolution = LEDC_TIMER_12_BIT,
        .timer_num = LEDC_TIMER_1, .freq_hz = APP_SERVO_FREQUENCY_HZ, .clk_cfg = LEDC_AUTO_CLK
    };
    const ledc_channel_config_t channel = {
        .gpio_num = APP_SERVO_PWM_GPIO, .speed_mode = LEDC_LOW_SPEED_MODE,
        .channel = LEDC_CHANNEL_2, .intr_type = LEDC_INTR_DISABLE, .timer_sel = LEDC_TIMER_1,
        .duty = ((UINT32_C(1) << APP_SERVO_RESOLUTION_BITS) * APP_SERVO_NEUTRAL_US
            + APP_SERVO_PERIOD_US / 2U) / APP_SERVO_PERIOD_US
    };
    esp_err_t status = ledc_timer_config(&timer);
    if (status == ESP_OK)
    {
        status = ledc_channel_config(&channel);
    }
    if (status != ESP_OK)
    {
        ESP_LOGE(TAG, "servo initialization failed: %d", status);
        return false;
    }
    s_ready = true;
    return servo_ctrl_set(SERVO_NEUTRAL);
}
