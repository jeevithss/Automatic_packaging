/** @file motor_ctrl.c
 * @brief Paired motor outputs; normal calls single-owned by FSM, safety disables independently.
 */
#include "motor_ctrl.h"
#include "app_config.h"
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
static portMUX_TYPE s_gate = portMUX_INITIALIZER_UNLOCKED;
static bool s_ready;
static bool s_attempted;
static bool s_armed;
static bool s_network_allowed;
static uint32_t s_epoch;
typedef enum { MOTOR_INACTIVE, MOTOR_RAMP, MOTOR_RUNNING, MOTOR_BRAKE } motor_phase_t;
static motor_phase_t s_phase;
static uint32_t s_phase_ms;
static const char * const TAG = "motor_ctrl";

bool motor_ctrl_network(bool has_ip)
{
    portENTER_CRITICAL(&s_gate);
    s_network_allowed = has_ip;
    ++s_epoch;
    s_armed = false;
    const esp_err_t status = gpio_set_level((gpio_num_t)APP_MOTOR_EN_GPIO, 0U);
    portEXIT_CRITICAL(&s_gate);
    if (status != ESP_OK) { ESP_LOGE(TAG, "network gate failed: %d", status); }
    return status == ESP_OK;
}

bool motor_ctrl_disable(void)
{
    portENTER_CRITICAL(&s_gate);
    const esp_err_t status = gpio_set_level((gpio_num_t)APP_MOTOR_EN_GPIO, 0U);
    s_armed = false;
    s_network_allowed = false;
    ++s_epoch;
    portEXIT_CRITICAL(&s_gate);
    if (status != ESP_OK)
    {
        ESP_LOGE(TAG, "STBY disable failed: %d", status);
    }
    return status == ESP_OK;
}

/* Any partial paired write disables their shared bridge immediately. */
static bool motor_check(esp_err_t status)
{
    if (status != ESP_OK)
    {
        ESP_LOGE(TAG, "paired output failed: %d", status);
        const bool disabled = motor_ctrl_disable();
        if (!disabled)
        {
            ESP_LOGE(TAG, "bridge disable also failed");
        }
        return false;
    }
    return true;
}

/* Both channels receive the same requested duty; hardware updates are sequential. */
static bool motor_duty(uint32_t duty)
{
    if (!motor_check(ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, duty)) ||
        !motor_check(ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_1, duty)) ||
        !motor_check(ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0)) ||
        !motor_check(ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_1)))
    {
        return false;
    }
    return true;
}

/* Configure both direction pairs while the caller keeps PWM at zero. */
static bool motor_direction(uint32_t first, uint32_t second, bool invert_b)
{
    return motor_check(gpio_set_level((gpio_num_t)APP_MOTOR_A_IN1_GPIO, first)) &&
        motor_check(gpio_set_level((gpio_num_t)APP_MOTOR_A_IN2_GPIO, second)) &&
        motor_check(gpio_set_level((gpio_num_t)APP_MOTOR_B_IN1_GPIO, invert_b ? second : first)) &&
        motor_check(gpio_set_level((gpio_num_t)APP_MOTOR_B_IN2_GPIO, invert_b ? first : second));
}

bool motor_ctrl_is_armed(void)
{
    portENTER_CRITICAL(&s_gate);
    const bool armed = s_ready && s_armed;
    portEXIT_CRITICAL(&s_gate);
    return armed;
}

bool motor_ctrl_init(void)
{
    if (s_attempted)
    {
        return false;
    }
    s_attempted = true;
    if (!motor_ctrl_disable())
    {
        return false;
    }
    if (APP_MOTOR_B_PWM_COMMISSIONED == 0)
    {
        ESP_LOGW(TAG, "GPIO15 pending commissioning: both motor PWM channels inhibited");
        return true;
    }
    const ledc_timer_config_t timer = {
        .speed_mode = LEDC_LOW_SPEED_MODE, .duty_resolution = LEDC_TIMER_10_BIT,
        .timer_num = LEDC_TIMER_0, .freq_hz = APP_MOTOR_FREQUENCY_HZ, .clk_cfg = LEDC_AUTO_CLK
    };
    if (!motor_check(ledc_timer_config(&timer)))
    {
        return false;
    }
    const int pins[] = { APP_MOTOR_A_PWM_GPIO, APP_MOTOR_B_PWM_GPIO };
    for (uint32_t index = 0U; index < 2U; ++index)
    {
        const ledc_channel_config_t channel = {
            .gpio_num = pins[index], .speed_mode = LEDC_LOW_SPEED_MODE,
            .channel = (ledc_channel_t)index, .intr_type = LEDC_INTR_DISABLE,
            .timer_sel = LEDC_TIMER_0, .duty = 0U
        };
        if (!motor_check(ledc_channel_config(&channel)))
        {
            return false;
        }
    }
    portENTER_CRITICAL(&s_gate);
    s_ready = true;
    portEXIT_CRITICAL(&s_gate);
    return true;
}

bool motor_ctrl_arm(void)
{
    portENTER_CRITICAL(&s_gate);
    const uint32_t epoch = s_epoch;
    const bool ready = s_ready;
    portEXIT_CRITICAL(&s_gate);
    if (!ready || !motor_duty(0U) || !motor_direction(0U, 0U, false))
    {
        return false;
    }
    portENTER_CRITICAL(&s_gate);
    esp_err_t status = ESP_ERR_INVALID_STATE;
    if ((epoch == s_epoch) && s_network_allowed)
    {
        status = gpio_set_level((gpio_num_t)APP_MOTOR_EN_GPIO, 1U);
        s_armed = status == ESP_OK;
    }
    portEXIT_CRITICAL(&s_gate);
    s_phase = MOTOR_INACTIVE;
    return motor_check(status);
}

bool motor_ctrl_start(bool reverse, uint32_t now_ms)
{
    if (!motor_ctrl_is_armed() || (s_phase != MOTOR_INACTIVE))
    {
        return false;
    }
    if (!motor_duty(0U) || !motor_direction(reverse ? 0U : 1U, reverse ? 1U : 0U,
        APP_MOTOR_B_INVERT_DIR != 0))
    {
        return false;
    }
    s_phase_ms = now_ms;
    s_phase = MOTOR_RAMP;
    return true;
}

bool motor_ctrl_stop(bool brake, uint32_t now_ms)
{
    if (!motor_ctrl_is_armed())
    {
        s_phase = MOTOR_INACTIVE;
        return false;
    }
    if (!motor_duty(0U) || !motor_direction(brake ? 1U : 0U, brake ? 1U : 0U, false))
    {
        return false;
    }
    s_phase = brake ? MOTOR_BRAKE : MOTOR_INACTIVE;
    s_phase_ms = now_ms;
    return brake || motor_duty(UINT32_C(1) << APP_MOTOR_RESOLUTION_BITS);
}

bool motor_ctrl_tick(uint32_t now_ms)
{
    if (!motor_ctrl_is_armed())
    {
        s_phase = MOTOR_INACTIVE;
        return true;
    }
    const uint32_t elapsed_ms = now_ms - s_phase_ms;
    if (s_phase == MOTOR_RAMP)
    {
        const uint32_t ramp_ms = elapsed_ms < APP_MOTOR_SOFT_START_MS ? elapsed_ms : APP_MOTOR_SOFT_START_MS;
        const uint32_t maximum = (UINT32_C(1) << APP_MOTOR_RESOLUTION_BITS) - 1U;
        const uint32_t duty = (maximum * APP_MOTOR_RUN_DUTY_PCT * ramp_ms) /
            (100U * APP_MOTOR_SOFT_START_MS);
        if (!motor_duty(duty))
        {
            return false;
        }
        if (elapsed_ms >= APP_MOTOR_SOFT_START_MS)
        {
            s_phase = MOTOR_RUNNING;
        }
    }
    else if ((s_phase == MOTOR_BRAKE) && (elapsed_ms >= APP_MOTOR_BRAKE_MS))
    {
        return motor_ctrl_stop(false, now_ms);
    }
    return true;
}
