/*
 * Wi-Fi、SNTP、天气和时钟节拍。逻辑从原 main.c 的网络任务迁出。
 */
#include "network_service.h"

#include <inttypes.h>
#include <stdlib.h>
#include <string.h>
#include <sys/time.h>
#include <time.h>

#include "app_runtime.h"
#include "esp_crt_bundle.h"
#include "esp_event.h"
#include "esp_http_client.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "nvs_store.h"
#include "ntp_manager.h"
#include "refresh_policy.h"
#include "ui_app.h"
#include "wifi_manager.h"
#include "wifi_scan.h"

static const char *TAG = "netsvc";
static QueueHandle_t s_weather_request_queue;
static TaskHandle_t s_weather_task_handle;

typedef struct {
    uint8_t body[2048];
    size_t length;
    bool too_large;
} weather_http_body_t;

static bool start_weather_task(void);
static int local_day(time_t unix_time)
{
    struct tm wall_time;
    return unix_time >= NTP_MIN_VALID_UNIX && localtime_r(&unix_time, &wall_time)
        ? wall_time.tm_year * 366 + wall_time.tm_yday : 0;
}

static void network_event_handler(void *arg, esp_event_base_t event_base,
                                  int32_t event_id, void *event_data)
{
    (void)arg;
    if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_SCAN_DONE) {
        const wifi_event_sta_scan_done_t *done = event_data;
        wifi_scan_complete(done ? done->status : 1);
        if (app_network_task()) xTaskNotifyGive(app_network_task());
        return;
    }
    const bool disconnected = event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_DISCONNECTED;
    const bool got_ip = event_base == IP_EVENT && event_id == IP_EVENT_STA_GOT_IP;
    const bool lost_ip = event_base == IP_EVENT && event_id == IP_EVENT_STA_LOST_IP;
    if ((!disconnected && !got_ip && !lost_ip) || !app_config_lock()) return;

    app_state_t *state = app_runtime_state();
    wifi_manager_t *wifi = app_runtime_wifi();
    const uint64_t now_ms = (uint64_t)(esp_timer_get_time() / 1000);
    if (disconnected) {
        wifi_manager_disconnected(wifi, now_ms);
        const wifi_event_sta_disconnected_t *data = event_data;
        ESP_LOGI(TAG, "Wi-Fi disconnected (reason=%u), retry delay=%" PRIu64 " ms",
                 data ? (unsigned)data->reason : 0,
                 wifi->action_at_ms > now_ms ? wifi->action_at_ms - now_ms : 0);
    } else if (lost_ip) {
        wifi_manager_lost_ip(wifi, now_ms);
    }
    state->wifi_connected = got_ip && wifi_manager_got_ip(wifi);
    app_set_sntp_restart_pending(state->wifi_connected);
    app_config_unlock();
    if (app_network_task()) xTaskNotifyGive(app_network_task());
}

static void service_wifi(uint64_t now_ms)
{
    static uint64_t sntp_retry_at_ms;
    if (!app_wifi_started() || !app_config_lock()) return;
    app_state_t *state = app_runtime_state();
    wifi_manager_poll(app_runtime_wifi(), &state->config, now_ms, wifi_scan_active());
    const bool start_sntp = state->wifi_connected && (app_sntp_restart_pending() ||
                           (sntp_retry_at_ms && now_ms >= sntp_retry_at_ms));
    if (start_sntp) app_set_sntp_restart_pending(false);
    app_config_unlock();
    if (!start_sntp) return;

    ESP_LOGI(TAG, "Wi-Fi has IP; requesting SNTP sync");
    if (ntp_manager_start(app_runtime_ntp()) == 0) {
        sntp_retry_at_ms = 0;
    } else {
        ESP_LOGW(TAG, "SNTP start failed; retrying in 30 seconds");
        sntp_retry_at_ms = now_ms + 30000u;
    }
    if (!start_weather_task()) ESP_LOGW(TAG, "weather task deferred: insufficient heap");
}

static void ntp_monitor_task(void *arg)
{
    (void)arg;
    const uint64_t checkpoint_interval_ms = 30u * 60u * 1000u;
    uint64_t checkpoint_at_ms = (uint64_t)(esp_timer_get_time() / 1000) + checkpoint_interval_ms;
    int64_t previous_wall_us = 0, previous_mono_us = 0;
    time_t last_tick = -1;
    int previous_day = 0;
    while (true) {
        service_wifi((uint64_t)(esp_timer_get_time() / 1000));
        const bool synced = ntp_manager_take_sync(app_runtime_ntp());
        bool first_sync = false, show_clock = false, seconds = false, show_date = false;
        app_state_t *state = app_runtime_state();
        if (app_config_lock()) {
            const nvs_store_config_t *config = &state->config;
            first_sync = synced && !state->ntp_synced;
            state->ntp_synced |= synced;
            show_clock = nvs_store_shows_clock(config) ||
                         nvs_store_shows_photo_clock(config);
            seconds = config->home_mode == UI_MODE_CALENDAR_CLOCK && config->clock_seconds;
            show_date = config->home_mode != UI_MODE_PHOTO;
            app_config_unlock();
        }
        struct timeval now = {0};
        gettimeofday(&now, NULL);
        const int64_t monotonic_us = esp_timer_get_time();
        const int64_t wall_us = (int64_t)now.tv_sec * 1000000 + now.tv_usec;
        const bool valid = now.tv_sec >= NTP_MIN_VALID_UNIX;
        const bool jumped = valid && previous_wall_us &&
            llabs((wall_us - previous_wall_us) - (monotonic_us - previous_mono_us)) >= 2000000;
        previous_wall_us = valid ? wall_us : 0;
        previous_mono_us = monotonic_us;
        if (synced) ESP_LOGI(TAG, "SNTP sync complete (UTC %lld)", (long long)now.tv_sec);
        if (first_sync || jumped) app_submit_refresh(REFRESH_REASON_NTP_SYNC, true);

        const uint64_t now_ms = (uint64_t)(monotonic_us / 1000);
        if (valid && (first_sync || jumped || now_ms >= checkpoint_at_ms)) {
            const esp_err_t err = nvs_store_save_time((uint64_t)now.tv_sec);
            checkpoint_at_ms = now_ms + (err == ESP_OK ? checkpoint_interval_ms : 60000u);
            if (err != ESP_OK) ESP_LOGW(TAG, "clock checkpoint failed: %s", esp_err_to_name(err));
        }

        const int day = show_date ? local_day(now.tv_sec) : 0;
        if (day && previous_day && day != previous_day && !jumped && !first_sync) {
            app_submit_refresh(REFRESH_REASON_AUTO_TIMER, false);
        }
        previous_day = day;

        const time_t tick = show_clock && valid ? now.tv_sec / (seconds ? 1 : 60) : -1;
        if (tick != -1 && tick != last_tick) app_submit_refresh(REFRESH_REASON_CLOCK_TICK, false);
        last_tick = tick;
        const unsigned delay_ms = show_clock ? 1000u - (unsigned)now.tv_usec / 1000u : 1000u;
        ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(delay_ms) + 1u);
    }
}

static esp_err_t weather_http_event(esp_http_client_event_t *event)
{
    if (!event || event->event_id != HTTP_EVENT_ON_DATA || !event->data ||
        event->data_len <= 0 || !event->user_data) {
        return ESP_OK;
    }
    weather_http_body_t *body = event->user_data;
    const size_t length = (size_t)event->data_len;
    if (body->too_large || length > sizeof(body->body) - body->length) {
        body->too_large = true;
        return ESP_FAIL;
    }
    memcpy(body->body + body->length, event->data, length);
    body->length += length;
    return ESP_OK;
}

static void weather_fetch_once(bool explicit_request)
{
    weather_credentials_t credentials;
    weather_data_t data = {0};
    weather_client_t *client_state = app_runtime_weather();
    weather_credentials_t *stored = app_runtime_weather_credentials();
    app_state_t *state = app_runtime_state();
    if (!app_config_lock()) return;
    if (!state->wifi_connected || time(NULL) < NTP_MIN_VALID_UNIX) {
        app_config_unlock();
        return;
    }
    data.latitude_e7 = client_state->latitude_e7;
    data.longitude_e7 = client_state->longitude_e7;
    credentials = *stored;
    app_config_unlock();
    if (!credentials.host[0] || (data.latitude_e7 == 0 && data.longitude_e7 == 0)) return;

    char url[224];
    if (!weather_qweather_url(url, sizeof(url), data.latitude_e7, data.longitude_e7, credentials.host)) return;
    weather_http_body_t body = {0};
    const esp_http_client_config_t http_config = {
        .url = url,
        .timeout_ms = 12000,
        .disable_auto_redirect = true,
        .event_handler = weather_http_event,
        .user_data = &body,
        .crt_bundle_attach = esp_crt_bundle_attach,
    };
    esp_http_client_handle_t client = esp_http_client_init(&http_config);
    esp_err_t request_err = client ? esp_http_client_set_header(client, "X-QW-Api-Key", credentials.key)
                                  : ESP_ERR_NO_MEM;
    if (request_err == ESP_OK) request_err = esp_http_client_set_header(client, "Accept-Encoding", "gzip");
    if (request_err == ESP_OK) request_err = esp_http_client_perform(client);
    const int http_status = client ? esp_http_client_get_status_code(client) : 0;
    if (client) esp_http_client_cleanup(client);

    const bool success = request_err == ESP_OK && http_status == 200 && !body.too_large &&
        weather_qweather_parse(body.body, body.length, &data);
    const time_t now = time(NULL);
    data.updated_unix = now > 0 ? (uint64_t)now : 0;

    if (!app_config_lock()) return;
    const bool current = data.latitude_e7 == client_state->latitude_e7 &&
        data.longitude_e7 == client_state->longitude_e7 &&
        memcmp(&credentials, stored, sizeof(credentials)) == 0;
    bool redraw = false;
    if (current) {
        if (success) {
            weather_client_mark_success(client_state, &data);
            redraw = true;
        } else {
            redraw = client_state->last.valid && !client_state->last.stale;
            weather_client_mark_failure(client_state, data.updated_unix);
        }
    }
    app_config_unlock();
    if (!current) return;
    if (success) {
        ESP_LOGI(TAG, "QWeather updated: %s %.1f C",
                 data.summary, (double)data.temperature_c10 / 10.0);
    } else {
        ESP_LOGW(TAG, "QWeather failed: transport=%s http=%d body_bytes=%u",
                 esp_err_to_name(request_err), http_status, (unsigned)body.length);
    }
    if (redraw) app_submit_refresh(REFRESH_REASON_WEATHER, success && explicit_request);
}

static void weather_task(void *arg)
{
    (void)arg;
    uint8_t request;
    for (;;) {
        const bool explicit_request = xQueueReceive(
            s_weather_request_queue, &request, pdMS_TO_TICKS(10000)) == pdTRUE;
        const time_t now = time(NULL);
        bool scheduled = false;
        if (now >= NTP_MIN_VALID_UNIX && app_config_lock()) {
            scheduled = app_runtime_weather_credentials()->host[0] &&
                        weather_client_due(app_runtime_weather(), (uint64_t)now);
            app_config_unlock();
        }
        if (explicit_request || scheduled) weather_fetch_once(explicit_request);
    }
}

static bool start_weather_task(void)
{
    if (s_weather_task_handle) return true;
    const BaseType_t result = xTaskCreate(weather_task, "weather", 12288,
                                          NULL, 3, &s_weather_task_handle);
    if (result != pdPASS) {
        s_weather_task_handle = NULL;
        return false;
    }
    ESP_LOGI(TAG, "weather task started; heap=%u bytes",
             (unsigned)esp_get_free_heap_size());
    return true;
}

bool network_service_prepare(void)
{
    s_weather_request_queue = xQueueCreate(1, sizeof(uint8_t));
    return s_weather_request_queue != NULL;
}

esp_err_t network_service_init(void)
{
    if (!s_weather_request_queue && !network_service_prepare()) {
        return ESP_ERR_NO_MEM;
    }
    esp_err_t err = esp_netif_init();
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) return err;
    err = esp_event_loop_create_default();
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) return err;
    if (!esp_netif_create_default_wifi_sta()) return ESP_FAIL;
    wifi_init_config_t config = WIFI_INIT_CONFIG_DEFAULT();
    err = esp_wifi_init(&config);
    if (err != ESP_OK) return err;
    if (wifi_scan_init() != ESP_OK) ESP_LOGW(TAG, "Wi-Fi scan unavailable: no memory");
    err = esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID,
                                     network_event_handler, NULL);
    if (err != ESP_OK) return err;
    err = esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP,
                                     network_event_handler, NULL);
    if (err == ESP_OK) err = esp_event_handler_register(IP_EVENT, IP_EVENT_STA_LOST_IP,
                                                        network_event_handler, NULL);
    if (err != ESP_OK) return err;
    err = esp_wifi_set_mode(WIFI_MODE_STA);
    if (err == ESP_OK) err = esp_wifi_set_storage(WIFI_STORAGE_RAM);
    if (err != ESP_OK) return err;
    wifi_manager_credentials_changed(app_runtime_wifi());
    /* Some controller revisions only accept the power limit after startup. */
    (void)wifi_manager_apply_tx_limit();
    err = esp_wifi_start();
    app_set_wifi_started(err == ESP_OK);
    if (err == ESP_OK) {
        (void)wifi_manager_apply_tx_limit();
    }
    return err;
}

bool network_service_start_monitor(void)
{
    TaskHandle_t task = NULL;
    const BaseType_t created = xTaskCreate(ntp_monitor_task, "ntp_monitor", 3072, NULL, 4, &task);
    app_set_network_task(task);
    return created == pdPASS;
}

int network_service_apply_wifi_credentials(void)
{
    if (!app_wifi_started()) return -1;
    if (!app_config_lock()) return -1;
    wifi_manager_credentials_changed(app_runtime_wifi());
    app_runtime_state()->wifi_connected = false;
    app_set_sntp_restart_pending(false);
    app_config_unlock();
    if (app_network_task()) xTaskNotifyGive(app_network_task());
    return 0;
}

int network_service_request_weather(void)
{
    if (!s_weather_request_queue) return -1;
    const uint8_t request = 1;
    return xQueueOverwrite(s_weather_request_queue, &request) == pdTRUE ? 0 : -1;
}

ble_command_result_t network_service_set_weather_credentials(
    void *ctx, const weather_credentials_t *credentials)
{
    (void)ctx;
    if (!app_config_lock()) return BLE_COMMAND_STATE_ERROR;
    const esp_err_t err = nvs_store_save_weather(credentials);
    weather_client_t *client = app_runtime_weather();
    if (err == ESP_OK) {
        *app_runtime_weather_credentials() = *credentials;
        client->last_failure_unix = 0;
        if (!credentials->host[0]) client->last = (weather_data_t){0};
    }
    app_config_unlock();
    if (err != ESP_OK) return BLE_COMMAND_STORAGE_ERROR;
    if (credentials->host[0]) (void)network_service_request_weather();
    else app_submit_refresh(REFRESH_REASON_WEATHER, true);
    return BLE_COMMAND_OK;
}

ble_command_result_t network_service_start_wifi_scan(uint16_t *id)
{
    if (!app_wifi_started()) return BLE_COMMAND_STATE_ERROR;
    if (!app_config_lock()) return BLE_COMMAND_STATE_ERROR;
    const esp_err_t err = wifi_scan_start(id);
    app_config_unlock();
    if (err == ESP_ERR_WIFI_STATE) return BLE_COMMAND_BUSY;
    if (err == ESP_OK) return BLE_COMMAND_OK;
    ESP_LOGW(TAG, "could not start Wi-Fi scan: %s", esp_err_to_name(err));
    return BLE_COMMAND_STATE_ERROR;
}

ble_command_result_t network_service_read_wifi_scan(uint16_t id, uint8_t offset, wifi_scan_page_t *page)
{
    const esp_err_t err = wifi_scan_read(id, offset, page);
    if (err == ESP_OK) return BLE_COMMAND_OK;
    return err == ESP_ERR_INVALID_ARG ? BLE_COMMAND_INVALID : BLE_COMMAND_STATE_ERROR;
}

void network_service_on_location_changed(void)
{
    weather_client_set_location(app_runtime_weather(),
                                app_runtime_state()->config.latitude_e7,
                                app_runtime_state()->config.longitude_e7);
}

void network_service_on_timezone_changed(const char *timezone)
{
    (void)ntp_manager_set_timezone(app_runtime_ntp(), timezone);
}
