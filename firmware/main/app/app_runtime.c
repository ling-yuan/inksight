/*
 * 上电初始化：NVS、存储、面板、BLE 与后台任务。
 * 顺序保持原 main.c：先 BLE，再面板缓冲，再 Wi-Fi。
 */
#include "app_runtime.h"

#include <inttypes.h>
#include <string.h>
#include <sys/time.h>

#include "ble_command_task.h"
#include "ble_service.h"
#include "console/serial_console.h"
#include "epd_panel.h"
#include "esp_chip_info.h"
#include "esp_flash.h"
#include "esp_log.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "font_store.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "network_service.h"
#include "nvs_flash.h"
#include "nvs_store.h"
#include "photo_store.h"
#include "refresh_policy.h"
#include "refresh_scheduler.h"
#include "test_patterns.h"
#include "ui_app.h"
#include "wifi_manager.h"

static const char *TAG = "runtime";

static app_state_t s_app_state;
static wifi_manager_t s_wifi_manager;
static ntp_manager_t s_ntp_manager;
static ble_commands_t s_ble_commands;
static weather_client_t s_weather_client;
static weather_credentials_t s_weather_credentials;
static refresh_queue_t *s_refresh_queue;
static bool s_wifi_started;
static SemaphoreHandle_t s_display_mutex;
static SemaphoreHandle_t s_config_mutex;
static TaskHandle_t s_network_task;
static bool s_sntp_restart_pending;

static void banner(void)
{
    esp_chip_info_t chip;
    esp_chip_info(&chip);
    uint32_t flash_size = 0;
    esp_flash_get_size(NULL, &flash_size);

    ESP_LOGI(TAG, "==================================================");
    ESP_LOGI(TAG, " 3.98in 4-colour e-paper bring-up (JD79665)");
    ESP_LOGI(TAG, " chip    : ESP32-C3 rev %d, %d core(s)", chip.revision, chip.cores);
    ESP_LOGI(TAG, " flash   : %" PRIu32 " MB", flash_size / (1024 * 1024));
    ESP_LOGI(TAG, " panel   : controller %dx%d, image %dx%d, 4 colours, 2bpp",
             EPD_PHYS_WIDTH, EPD_PHYS_HEIGHT, EPD_WIDTH, EPD_HEIGHT);
    ESP_LOGI(TAG, " pins    : DIN=IO%d SCK=IO%d CS=IO%d DC=IO%d RST=IO%d BUSY=IO%d",
             PIN_EPD_DIN, PIN_EPD_SCK, PIN_EPD_CS, PIN_EPD_DC, PIN_EPD_RST,
             PIN_EPD_BUSY);
    ESP_LOGI(TAG, " ref     : github.com/krstc/openepaperlinkforCN "
                  "(EPD_3in98g / JD79665)");
    ESP_LOGI(TAG, "==================================================");
}

bool app_config_lock(void)
{
    return s_config_mutex && xSemaphoreTake(s_config_mutex, portMAX_DELAY) == pdTRUE;
}

void app_config_unlock(void)
{
    if (s_config_mutex) xSemaphoreGive(s_config_mutex);
}

void *app_config_mutex_ctx(void) { return s_config_mutex; }

app_state_t *app_runtime_state(void) { return &s_app_state; }
wifi_manager_t *app_runtime_wifi(void) { return &s_wifi_manager; }
ntp_manager_t *app_runtime_ntp(void) { return &s_ntp_manager; }
weather_client_t *app_runtime_weather(void) { return &s_weather_client; }
weather_credentials_t *app_runtime_weather_credentials(void) { return &s_weather_credentials; }
ble_commands_t *app_runtime_ble_commands(void) { return &s_ble_commands; }
refresh_queue_t *app_runtime_refresh_queue(void) { return s_refresh_queue; }
SemaphoreHandle_t app_display_mutex(void) { return s_display_mutex; }

bool app_wifi_started(void) { return s_wifi_started; }
void app_set_wifi_started(bool started) { s_wifi_started = started; }
TaskHandle_t app_network_task(void) { return s_network_task; }
void app_set_network_task(TaskHandle_t task) { s_network_task = task; }
bool app_sntp_restart_pending(void) { return s_sntp_restart_pending; }
void app_set_sntp_restart_pending(bool pending) { s_sntp_restart_pending = pending; }

bool app_submit_refresh(uint32_t reason, bool force)
{
    if (!s_refresh_queue) return false;
    const refresh_queue_item_t item = {
        .reason_mask = reason,
        .force = force,
        .requested_ms = (uint64_t)(esp_timer_get_time() / 1000),
    };
    if (!refresh_queue_submit(s_refresh_queue, &item)) {
        ESP_LOGW(TAG, "invalid refresh request (reason=0x%" PRIx32 ")", reason);
        return false;
    }
    return true;
}

void app_runtime_start(void)
{
    serial_console_install();

    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(err);

    err = photo_store_init();
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "photo store unavailable: %s", esp_err_to_name(err));
    }

    /* Flash font is optional: a missing/corrupt library only degrades missing
     * glyphs to blanks and never blocks boot. */
    font_store_init();

    /* Load persistent configuration before starting the diagnostic console. */
    app_state_init(&s_app_state, 0);
    (void)nvs_store_load(&s_app_state.config);
    weather_client_init(&s_weather_client,
                        s_app_state.config.latitude_e7,
                        s_app_state.config.longitude_e7);
    if (nvs_store_load_weather(&s_weather_credentials) != ESP_OK) {
        s_weather_credentials = (weather_credentials_t){0};
    }
    s_config_mutex = xSemaphoreCreateMutex();
    ble_command_bind_ops();
    (void)app_state_set_refresh_interval(&s_app_state,
                                         s_app_state.config.auto_refresh_interval_sec);
    ESP_LOGI(TAG, "app defaults: mode=%u rotation=%u auto_refresh=%" PRIu32
             " sec, Wi-Fi max TX requested=%d qdBm effective=%d qdBm",
             s_app_state.config.home_mode, s_app_state.config.rotation,
             s_app_state.config.auto_refresh_interval_sec,
             WIFI_MANAGER_MAX_TX_POWER_QDBM,
             wifi_manager_effective_tx_power_qdbm());
    ntp_manager_init(&s_ntp_manager, s_app_state.config.timezone);
    strlcpy(s_app_state.config.timezone, s_ntp_manager.timezone,
            sizeof(s_app_state.config.timezone));
    uint64_t saved_time;
    const esp_err_t time_err = nvs_store_load_time(&saved_time);
    if (time_err == ESP_OK && ntp_manager_restore_time(saved_time)) {
        ESP_LOGI(TAG, "restored local clock from Flash (UTC %" PRIu64 ")", saved_time);
    } else if (time_err != ESP_OK && time_err != ESP_ERR_NVS_NOT_FOUND) {
        ESP_LOGW(TAG, "clock checkpoint unavailable: %s", esp_err_to_name(time_err));
    }

    s_refresh_queue = refresh_queue_create();
    if (!s_refresh_queue) {
        ESP_LOGE(TAG, "refresh queue allocation failed");
        serial_console_start();
        return;
    }
    if (!ble_command_task_prepare() || !network_service_prepare()) {
        ESP_LOGE(TAG, "BLE/weather work queue allocation failed");
        serial_console_start();
        return;
    }
    s_display_mutex = xSemaphoreCreateMutex();
    if (!s_display_mutex) {
        ESP_LOGE(TAG, "display mutex allocation failed");
        serial_console_start();
        return;
    }
    /* Bring up BLE before allocating the large EPD framebuffer.  NimBLE and
     * the controller require internal DRAM; allocating the 106 KB panel
     * buffer first can make VHCI buffer creation fail on the C3.  The BLE
     * service is self-contained and has already got its RX queue above, so
     * starting it synchronously here also gives us a deterministic failure
     * point before any panel task is launched. */
    const int ble_result = ble_service_start(ble_rx_enqueue_frame, NULL);
    if (ble_result != 0) {
        ESP_LOGE(TAG, "BLE service start failed: %d (BLE disabled)", ble_result);
    }

    banner();

    err = epd_bus_init();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "SPI/GPIO bring-up failed: %s", esp_err_to_name(err));
        test_report();
        return;
    }

    err = epd_fb_alloc();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "framebuffer allocation failed: %s", esp_err_to_name(err));
        test_report();
        return;
    }

    /* Wi-Fi owns substantially more internal RAM than the idle network
     * manager. Start it after the EPD chunks have been reserved to keep the
     * display framebuffer available while BLE provisioning remains active. */
    err = network_service_init();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "network initialization failed: %s", esp_err_to_name(err));
    }

    err = epd_init();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "panel init failed: %s", esp_err_to_name(err));
        test_report();
        ESP_LOGE(TAG, "the SPI bus is up and the framebuffer exists, so this is "
                      "a panel/PCB side problem, not a software one");
        serial_console_start();
        return;
    }

    /* Keep the low-level diagnostic controls available, but do not run any
     * panel self-test automatically at boot. */
    epd_set_frame_mode(EPD_FRAME_SWEEP);
    epd_set_rowmap(EPD_MAP_LINEAR);
    epd_set_column_major(false);
    epd_set_init_variant(false);
    epd_set_x_offset(0);
    epd_set_partial_window_mode(true);
    epd_set_data_stop(true);
    epd_set_xfer_mode(EPD_XFER_CHUNK);
    epd_set_physical_frame(true);

    ui_app_init();

    ESP_LOGI(TAG, "heap before background tasks: %u bytes",
             (unsigned)esp_get_free_heap_size());
    const bool refresh_created = refresh_scheduler_start();
    const bool ntp_created = network_service_start_monitor();
    const bool ble_created = ble_command_task_start();
    if (!refresh_created || !ntp_created || !ble_created) {
        ESP_LOGE(TAG, "background task creation failed (refresh=%d ntp=%d ble=%d, heap=%u)",
                 (int)refresh_created, (int)ntp_created, (int)ble_created,
                 (unsigned)esp_get_free_heap_size());
        ESP_LOGE(TAG, "background task creation failed");
        serial_console_start();
        return;
    }
    app_submit_refresh(REFRESH_REASON_BOOT, true);
    serial_console_start();
}
