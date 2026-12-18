/** @file boot_platform.c
 * @brief Fail-closed Glyph GPIO startup and neutral servo PWM ownership.
 */
#include "boot_platform.h"
#include <stddef.h>
#include <stdint.h>
#include "app_config.h"
#include "driver/gpio.h"
#include "motor_ctrl.h"
#include "servo_ctrl.h"
#include "esp_err.h"
#include "esp_log.h"

/* UART0 shares GPIO11 with motor direction: reject unsafe console builds. */
#if !defined(CONFIG_IDF_TARGET_ESP32C5)
#error "Glyph conveyor requires the preserved ESP32-C5 target configuration"
#endif
#if !defined(CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG)
#error "Select Native USB Serial/JTAG as the primary console before building"
#endif
#if defined(CONFIG_ESP_CONSOLE_UART)
#error "UART application console conflicts with MOTOR_B_IN1 on GPIO11"
#endif

static const char * const TAG = "boot";

/* Preserve the failing stage without aborting into a reset loop. */
static bool boot_check(esp_err_t status, const char *operation)
{
    if (status != ESP_OK)
    {
        ESP_LOGE(TAG, "[BOOT] %s failed: %s", operation, esp_err_to_name(status));
        return false;
    }
    return true;
}

/* Preload the output latch before enabling the pad to avoid a startup high pulse. */
static bool boot_output_low(int pin)
{
    if (!boot_check(gpio_set_level((gpio_num_t)pin, 0U), "output latch"))
    {
        return false;
    }
    const gpio_config_t config = {
        .pin_bit_mask = UINT64_C(1) << (uint32_t)pin,
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE
    };
    return boot_check(gpio_config(&config), "output configuration");
}

void boot_platform_network_changed(bool has_ip, uint32_t ipv4)
{
    (void)ipv4;
    const bool is_disabled = motor_ctrl_disable();
    if (!is_disabled)
    {
        ESP_LOGE(TAG, "STBY disable failed; external pull-down alone is not proof of safety");
    }
    if (has_ip)
    {
        ESP_LOGW(TAG, "IP ready; NOT ARMED: GPIO15 commissioning and FSM/HTTP integration pending");
    }
    else
    {
        ESP_LOGW(TAG, "[STATE] BOOT_WAIT_WIFI; STBY disabled=%d", is_disabled ? 1 : 0);
    }
}

void boot_platform_complete(void)
{
    ESP_LOGI(TAG, "[BOOT] INIT_DONE");
}

bool boot_platform_initialize(void)
{
    /* External 10 kohm STBY pull-down covers reset and pre-application startup. */
    if (!boot_output_low(APP_MOTOR_EN_GPIO))
    {
        return false;
    }
    const int outputs[] = {
        APP_MOTOR_A_IN1_GPIO, APP_MOTOR_A_IN2_GPIO,
        APP_MOTOR_B_IN1_GPIO, APP_MOTOR_B_IN2_GPIO,
        APP_MOTOR_A_PWM_GPIO, APP_US_TRIG_GPIO
    };
    for (size_t index = 0U; index < (sizeof(outputs) / sizeof(outputs[0])); ++index)
    {
        if (!boot_output_low(outputs[index]))
        {
            return false;
        }
    }
    const gpio_config_t inputs = {
        .pin_bit_mask = (UINT64_C(1) << APP_IR_GPIO) | (UINT64_C(1) << APP_US_ECHO_GPIO),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE
    };
    if (!boot_check(gpio_config(&inputs), "sensor inputs without pulls"))
    {
        return false;
    }
    if (!motor_ctrl_init() || !servo_ctrl_init())
    {
        return false;
    }
    if (APP_MOTOR_B_PWM_COMMISSIONED == 0)
    {
        ESP_LOGW(TAG, "[BOOT] GPIO15 uncommissioned; motor PWM and STBY remain disabled");
    }
    ESP_LOGI(TAG, "[BOOT] GPIO_READY; servo Neutral; STBY LOW");
    return true;
}
