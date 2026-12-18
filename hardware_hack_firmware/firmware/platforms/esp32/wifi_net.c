/** @file wifi_net.c
 * @brief Single-start STA lifecycle with timer-driven bounded reconnect.
 * Owns Wi-Fi SDK initialization; stores no application counters in NVS.
 */
#include "wifi_net.h"
#include <stddef.h>
#include <string.h>
#include "app_config.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "nvs_flash.h"

static const char * const TAG = "wifi_net";
static wifi_net_notify_t s_notify;
static esp_timer_handle_t s_retry_timer;
static uint64_t s_retry_us = APP_WIFI_RETRY_INITIAL_US;
static bool s_start_attempted;
static esp_event_handler_instance_t s_wifi_handler;
static esp_event_handler_instance_t s_ip_handler;
static esp_event_handler_instance_t s_retry_handler;
ESP_EVENT_DEFINE_BASE(GLYPH_WIFI_RETRY);

/* All scheduling and connection state changes execute on the default event loop. */
static void wifi_schedule_retry(void)
{
    const esp_err_t status = esp_timer_start_once(s_retry_timer, s_retry_us);
    if (status != ESP_OK)
    {
        ESP_LOGE(TAG, "retry schedule failed: %s; motors inhibited", esp_err_to_name(status));
        return;
    }
    ESP_LOGI(TAG, "reconnect delay_ms=%lu", (unsigned long)(s_retry_us / 1000U));
    if (s_retry_us < APP_WIFI_RETRY_MAX_US)
    {
        s_retry_us *= 2U;
        if (s_retry_us > APP_WIFI_RETRY_MAX_US)
        {
            s_retry_us = APP_WIFI_RETRY_MAX_US;
        }
    }
}

/* Do not mutate event-loop-owned state from the esp_timer task. */
static void wifi_retry_timer(void *argument)
{
    (void)argument;
    const esp_err_t status = esp_event_post(GLYPH_WIFI_RETRY, 0, NULL, 0U, 0);
    if (status != ESP_OK)
    {
        ESP_LOGE(TAG, "retry event queue failed: %s; motors inhibited", esp_err_to_name(status));
    }
}

/* Safety notification precedes all disconnect logging and retry scheduling. */
static void wifi_handle_event(void *argument, esp_event_base_t base, int32_t id, void *payload)
{
    (void)argument;
    if ((base == WIFI_EVENT) && (id == WIFI_EVENT_STA_DISCONNECTED))
    {
        s_notify(false, 0U);
        ESP_LOGW(TAG, "[WARN] WIFI_LOST");
        wifi_schedule_retry();
    }
    else if ((base == IP_EVENT) && (id == IP_EVENT_STA_GOT_IP) && (payload != NULL))
    {
        const ip_event_got_ip_t * const event = payload;
        s_retry_us = APP_WIFI_RETRY_INITIAL_US;
        if (esp_timer_is_active(s_retry_timer))
        {
            const esp_err_t status = esp_timer_stop(s_retry_timer);
            if (status != ESP_OK)
            {
                ESP_LOGE(TAG, "retry stop failed: %s", esp_err_to_name(status));
                s_notify(false, 0U);
                return;
            }
        }
        ESP_LOGI(TAG, "IP ready " IPSTR, IP2STR(&event->ip_info.ip));
        s_notify(true, event->ip_info.ip.addr);
    }
    else if (((base == WIFI_EVENT) && (id == WIFI_EVENT_STA_START)) || (base == GLYPH_WIFI_RETRY))
    {
        const esp_err_t status = esp_wifi_connect();
        if (status != ESP_OK)
        {
            ESP_LOGE(TAG, "connect failed: %s", esp_err_to_name(status));
            wifi_schedule_retry();
        }
    }
    else
    {
        /* Other Wi-Fi events do not establish IP readiness. */
    }
}

/* Startup is intentionally not retried after partial failure to avoid double init. */
static bool wifi_check(esp_err_t status, const char *stage)
{
    if (status != ESP_OK)
    {
        ESP_LOGE(TAG, "%s failed: %s", stage, esp_err_to_name(status));
        return false;
    }
    return true;
}

bool wifi_net_start(wifi_net_notify_t notify)
{
    if ((notify == NULL) || s_start_attempted)
    {
        ESP_LOGE(TAG, "invalid callback or repeated startup");
        return false;
    }
    s_start_attempted = true;
    s_notify = notify;
    if ((strcmp(APP_WIFI_SSID, "<WIFI_SSID>") == 0) ||
        (strcmp(APP_WIFI_PASSWORD, "<WIFI_PASSWORD>") == 0) ||
        (strlen(APP_WIFI_SSID) == 0U))
    {
        ESP_LOGW(TAG, "APP_WIFI_SSID / APP_WIFI_PASSWORD unset; STA disabled");
        return false;
    }
    wifi_config_t station = {0};
    const size_t ssid_length = strlen(APP_WIFI_SSID);
    const size_t password_length = strlen(APP_WIFI_PASSWORD);
    if ((ssid_length > sizeof(station.sta.ssid)) ||
        (password_length >= sizeof(station.sta.password)))
    {
        ESP_LOGE(TAG, "credential length invalid");
        return false;
    }
    memcpy(station.sta.ssid, APP_WIFI_SSID, ssid_length);
    memcpy(station.sta.password, APP_WIFI_PASSWORD, password_length);
    if (!wifi_check(nvs_flash_init(), "Wi-Fi NVS init") ||
        !wifi_check(esp_netif_init(), "netif init"))
    {
        return false;
    }
    const esp_err_t loop_status = esp_event_loop_create_default();
    if ((loop_status != ESP_OK) && (loop_status != ESP_ERR_INVALID_STATE))
    {
        return wifi_check(loop_status, "event loop init");
    }
    if (esp_netif_create_default_wifi_sta() == NULL)
    {
        ESP_LOGE(TAG, "STA netif allocation failed");
        return false;
    }
    wifi_init_config_t config = WIFI_INIT_CONFIG_DEFAULT();
    const esp_timer_create_args_t retry = {
        .callback = wifi_retry_timer,
        .name = "wifi_retry"
    };
    if (!wifi_check(esp_wifi_init(&config), "driver init") ||
        !wifi_check(esp_timer_create(&retry, &s_retry_timer), "retry timer init") ||
        !wifi_check(esp_event_handler_instance_register(WIFI_EVENT, ESP_EVENT_ANY_ID,
            wifi_handle_event, NULL, &s_wifi_handler), "Wi-Fi handler") ||
        !wifi_check(esp_event_handler_instance_register(IP_EVENT, IP_EVENT_STA_GOT_IP,
            wifi_handle_event, NULL, &s_ip_handler), "IP handler") ||
        !wifi_check(esp_event_handler_instance_register(GLYPH_WIFI_RETRY, 0,
            wifi_handle_event, NULL, &s_retry_handler), "retry handler") ||
        !wifi_check(esp_wifi_set_mode(WIFI_MODE_STA), "STA mode") ||
        !wifi_check(esp_wifi_set_config(WIFI_IF_STA, &station), "STA config") ||
        !wifi_check(esp_wifi_start(), "STA start"))
    {
        return false;
    }
    ESP_LOGI(TAG, "STA started; waiting for IP");
    return true;
}
