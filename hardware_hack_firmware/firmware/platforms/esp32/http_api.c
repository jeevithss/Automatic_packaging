/** @file http_api.c
 * @brief Bounded JSON HTTP server and single-owner classification client.
 * SDK and cJSON allocations are request-scoped and released on all paths.
 */
#include "http_api.h"
#include "conveyor_runtime.h"
#include "app_config.h"
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "cJSON.h"
#include "esp_http_server.h"
#include "esp_http_client.h"
#include "esp_log.h"
#include "esp_timer.h"
static httpd_handle_t s_server;
static const char * const TAG = "http_api";

/* All endpoint responses, including validation errors, have a JSON content type. */
static esp_err_t http_reply(httpd_req_t *request, const char *status, const char *body)
{
    esp_err_t result = httpd_resp_set_status(request, status);
    if (result == ESP_OK) { result = httpd_resp_set_type(request, "application/json"); }
    if (result == ESP_OK) { result = httpd_resp_send(request, body, HTTPD_RESP_USE_STRLEN); }
    if (result != ESP_OK) { ESP_LOGE(TAG, "response failed: %d", result); }
    return result;
}

/* Overflow-safe decimal parsing rejects fractions, signs and non-digit suffixes. */
static bool http_duration_digits(const char *text, uint32_t *duration)
{
    if ((text == NULL) || (duration == NULL) || (*text == '\0')) { return false; }
    uint32_t value = 0U;
    for (size_t index = 0U; text[index] != '\0'; ++index)
    {
        if ((text[index] < '0') || (text[index] > '9')) { return false; }
        const uint32_t digit = (uint32_t)(text[index] - '0');
        if (value > (APP_CON_MAX_DURATION_MS - digit) / 10U) { return false; }
        value = value * 10U + digit;
    }
    if ((value == 0U) || (value > APP_CON_MAX_DURATION_MS)) { return false; }
    *duration = value;
    return true;
}

/* Query t takes precedence; body is still drained within a fixed size limit. */
static bool http_read_duration(httpd_req_t *request, uint32_t *duration)
{
    char body[APP_HTTP_BODY_BYTES];
    if (request->content_len >= sizeof(body)) { return false; }
    size_t received = 0U;
    while (received < request->content_len)
    {
        const int count = httpd_req_recv(request, body + received, request->content_len - received);
        if (count <= 0) { ESP_LOGW(TAG, "request receive failed: %d", count); return false; }
        received += (size_t)count;
    }
    body[received] = '\0';
    char query[APP_HTTP_QUERY_BYTES];
    const size_t query_length = httpd_req_get_url_query_len(request);
    if (query_length >= sizeof(query)) { return false; }
    if (query_length != 0U)
    {
        if (httpd_req_get_url_query_str(request, query, sizeof(query)) != ESP_OK) { return false; }
        char value[APP_HTTP_DURATION_BYTES];
        const esp_err_t result = httpd_query_key_value(query, "t", value, sizeof(value));
        if (result == ESP_OK) { return http_duration_digits(value, duration); }
        if (result != ESP_ERR_NOT_FOUND) { return false; }
    }
    cJSON *root = cJSON_ParseWithLengthOpts(body, received + 1U, NULL, true);
    if (root == NULL) { return false; }
    const cJSON *item = cJSON_GetObjectItemCaseSensitive(root, "t");
    bool valid = false;
    if (cJSON_IsObject(root) && cJSON_IsNumber(item))
    {
        const double value = item->valuedouble;
        if ((value >= 1.0) && (value <= (double)APP_CON_MAX_DURATION_MS))
        {
            const uint32_t integer = (uint32_t)value;
            if ((double)integer == value) { *duration = integer; valid = true; }
        }
    }
    cJSON_Delete(root);
    return valid;
}

/* Reservation and queue insertion are atomic inside the runtime boundary. */
static esp_err_t http_move(httpd_req_t *request)
{
    uint32_t duration = 0U;
    if (!http_read_duration(request, &duration))
    {
        return http_reply(request, "400 Bad Request", "{\"status\":\"error\",\"reason\":\"invalid_duration\"}");
    }
    const bool reverse = strcmp(request->uri, "/con_rev") == 0 ||
        strncmp(request->uri, "/con_rev?", sizeof("/con_rev?") - 1U) == 0;
    char response[APP_HTTP_RESPONSE_BYTES];
    if (!conveyor_runtime_submit(reverse, duration))
    {
        conveyor_status_t status;
        conveyor_runtime_status(&status);
        const int length = snprintf(response, sizeof(response),
            "{\"status\":\"error\",\"reason\":\"busy\",\"state\":\"%s\"}",
            conveyor_fsm_state_name(status.state));
        if ((length < 0) || ((size_t)length >= sizeof(response))) { return ESP_FAIL; }
        return http_reply(request, "409 Conflict", response);
    }
    const int length = snprintf(response, sizeof(response),
        "{\"status\":\"ok\",\"action\":\"%s\",\"duration_ms\":%lu}",
        reverse ? "CON_REV" : "CON_FOR", (unsigned long)duration);
    if ((length < 0) || ((size_t)length >= sizeof(response))) { return ESP_FAIL; }
    return http_reply(request, "200 OK", response);
}

/* Snapshot reads never wait for a classification request to finish. */
static esp_err_t http_status(httpd_req_t *request)
{
    conveyor_status_t status;
    conveyor_runtime_status(&status);
    char response[APP_HTTP_RESPONSE_BYTES];
    const int length = snprintf(response, sizeof(response),
        "{\"state\":\"%s\",\"stby\":%s,\"accept_count\":%lu,\"reject_count\":%lu,"
        "\"bin_full\":%s,\"ir_triggered\":%s,\"ultrasonic_cm\":%.2f}",
        conveyor_fsm_state_name(status.state), status.stby ? "true" : "false",
        (unsigned long)status.accept_count, (unsigned long)status.reject_count,
        status.sensors.bin_full ? "true" : "false", status.sensors.ir_triggered ? "true" : "false",
        (double)status.sensors.ultrasonic_cm);
    if ((length < 0) || ((size_t)length >= sizeof(response))) { return ESP_FAIL; }
    return http_reply(request, "200 OK", response);
}

bool http_api_start(void)
{
    if (s_server != NULL) { return true; }
    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    config.server_port = APP_HTTP_SERVER_PORT;
    config.stack_size = APP_HTTP_STACK_BYTES;
    config.recv_wait_timeout = APP_HTTP_RECV_TIMEOUT_S;
    esp_err_t result = httpd_start(&s_server, &config);
    if (result == ESP_OK)
    {
        const httpd_uri_t endpoints[] = {
            { .uri = "/status", .method = HTTP_GET, .handler = http_status },
            { .uri = "/con_for", .method = HTTP_POST, .handler = http_move },
            { .uri = "/con_rev", .method = HTTP_POST, .handler = http_move }
        };
        for (size_t index = 0U; index < sizeof(endpoints) / sizeof(endpoints[0]); ++index)
        {
            result = httpd_register_uri_handler(s_server, &endpoints[index]);
            if (result != ESP_OK) { break; }
        }
    }
    if (result != ESP_OK)
    {
        ESP_LOGE(TAG, "server startup/registration failed: %d", result);
        if (s_server != NULL)
        {
            const esp_err_t stop = httpd_stop(s_server);
            if (stop != ESP_OK) { ESP_LOGE(TAG, "server cleanup failed: %d", stop); }
            else { s_server = NULL; }
        }
        return false;
    }
    ESP_LOGI(TAG, "HTTP server ready port=%d", APP_HTTP_SERVER_PORT);
    return true;
}

typedef struct { char body[APP_CLASSIFY_RESPONSE_BYTES]; size_t used; bool overflow; int64_t started_us; } classify_response_t;
/* SDK parses headers and chunking; collect bounded body bytes only. */
static esp_err_t http_client_event(esp_http_client_event_t *event)
{
    classify_response_t *response = event->user_data;
    if (response == NULL) { return ESP_FAIL; }
    if ((esp_timer_get_time() - response->started_us) >= (int64_t)APP_CLASSIFY_TIMEOUT_MS * 1000)
    { return ESP_ERR_TIMEOUT; }
    if (event->event_id == HTTP_EVENT_ON_CONNECTED) { ESP_LOGI(TAG, "classify connected"); }
    if ((event->event_id == HTTP_EVENT_ON_DATA) && (event->data_len > 0))
    {
        const size_t count = (size_t)event->data_len;
        if (count >= sizeof(response->body) - response->used)
        { response->overflow = true; return ESP_FAIL; }
        memcpy(response->body + response->used, event->data, count);
        response->used += count;
        response->body[response->used] = '\0';
    }
    return ESP_OK;
}
conveyor_decision_t http_api_classify(void)
{
    if ((APP_LAPTOP_API_HOST[0] == '\0') || (strcmp(APP_LAPTOP_API_HOST, "<LAPTOP_IP>") == 0))
    { ESP_LOGE(TAG, "[ERR] CLASSIFY_FAILED reason=APP_LAPTOP_API_HOST_unset"); return CON_DECISION_ERROR; }
    classify_response_t response = { .started_us = esp_timer_get_time() };
    const esp_http_client_config_t config = {
        .host = APP_LAPTOP_API_HOST, .port = APP_LAPTOP_API_PORT, .path = "/classify",
        .method = HTTP_METHOD_POST, .timeout_ms = APP_CLASSIFY_TIMEOUT_MS,
        .buffer_size = APP_HTTP_CLIENT_BUFFER_BYTES, .disable_auto_redirect = true,
        .event_handler = http_client_event, .user_data = &response,
        .transport_type = HTTP_TRANSPORT_OVER_TCP
    };
    esp_http_client_handle_t client = esp_http_client_init(&config);
    if (client == NULL) { ESP_LOGE(TAG, "classify client allocation failed"); return CON_DECISION_ERROR; }
    static const char payload[] = "{\"event\":\"object_detected\",\"sensor\":\"ir_j2\"}";
    esp_err_t result = esp_http_client_set_header(client, "Content-Type", "application/json");
    if (result == ESP_OK) { result = esp_http_client_set_post_field(client, payload, sizeof(payload) - 1); }
    if (result == ESP_OK)
    {
        ESP_LOGI(TAG, "classify POST started");
        result = esp_http_client_perform(client);
    }
    const int code = esp_http_client_get_status_code(client);
    conveyor_decision_t decision = CON_DECISION_ERROR;
    if ((result == ESP_OK) && (code == 200) && !response.overflow &&
        ((esp_timer_get_time() - response.started_us) <= (int64_t)APP_CLASSIFY_TIMEOUT_MS * 1000))
    {
        cJSON *root = cJSON_ParseWithLengthOpts(response.body, response.used + 1U, NULL, true);
        const cJSON *item = cJSON_GetObjectItemCaseSensitive(root, "decision");
        if (cJSON_IsObject(root) && cJSON_IsString(item))
        {
            if (strcmp(item->valuestring, "ACCEPT") == 0) { decision = CON_DECISION_ACCEPT; }
            if (strcmp(item->valuestring, "REJECT") == 0) { decision = CON_DECISION_REJECT; }
        }
        cJSON_Delete(root);
    }
    if (decision == CON_DECISION_ERROR)
    { ESP_LOGE(TAG, "[ERR] CLASSIFY_FAILED sdk=%d http=%d bytes=%lu overflow=%d", result, code,
        (unsigned long)response.used, response.overflow ? 1 : 0); }
    else { ESP_LOGI(TAG, "classify validated decision=%d", (int)decision); }
    const esp_err_t cleanup = esp_http_client_cleanup(client);
    if (cleanup != ESP_OK) { ESP_LOGE(TAG, "client cleanup failed: %d", cleanup); return CON_DECISION_ERROR; }
    return decision;
}
bool http_api_bind(void)
{
    return conveyor_runtime_bind(http_api_start, http_api_classify);
}
