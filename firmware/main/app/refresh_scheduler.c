/*
 * 全刷、局刷、冷却和抢占决策。逻辑从原 main.c 的 refresh_task 迁出。
 * 产品刷新只走本任务。串口自检使用同一把显示互斥锁。
 */
#include "refresh_scheduler.h"

#include <inttypes.h>
#include <string.h>
#include <time.h>

#include "app_runtime.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "nvs_store.h"
#include "ntp_manager.h"
#include "panel/panel_status.h"
#include "refresh_policy.h"
#include "ui_app.h"

static const char *TAG = "refresh";

static bool display_refresh_superseded(void)
{
    return refresh_queue_superseded(app_runtime_refresh_queue());
}

static bool partial_refresh_preempted(void)
{
    /* 局刷只服务分钟跳变。全刷请求到达后，局刷在下一遍开始前停下。 */
    return refresh_queue_has_full_request(app_runtime_refresh_queue());
}

static int local_day(time_t unix_time)
{
    struct tm wall_time;
    return unix_time >= NTP_MIN_VALID_UNIX && localtime_r(&unix_time, &wall_time)
        ? wall_time.tm_year * 366 + wall_time.tm_yday : 0;
}

static void refresh_task(void *arg)
{
    (void)arg;
    uint64_t last_success_ms = 0;
    uint64_t deferred_weather_ms = 0;
    bool partial_paused = false;
    int last_full_day = 0;
    refresh_queue_item_t item;
    refresh_queue_t *queue = app_runtime_refresh_queue();
    SemaphoreHandle_t display_mutex = app_display_mutex();
    while (true) {
        if (!refresh_queue_receive(queue, &item, 1000)) {
            if (deferred_weather_ms && (uint64_t)(esp_timer_get_time() / 1000) >= deferred_weather_ms) {
                deferred_weather_ms = 0;
                app_submit_refresh(REFRESH_REASON_WEATHER, false);
            }
            continue;
        }
        xSemaphoreTake(display_mutex, portMAX_DELAY);
        refresh_queue_item_t pending;
        if (refresh_queue_receive(queue, &pending, 0)) {
            item.reason_mask |= pending.reason_mask;
            item.force |= pending.force;
            if (pending.requested_ms < item.requested_ms) item.requested_ms = pending.requested_ms;
        }
        nvs_store_config_t ui_config;
        weather_data_t weather = {0};
        bool weather_configured = false;
        bool wifi_connected = false, ntp_synced = false;
        app_state_t *state = app_runtime_state();
        weather_client_t *weather_client = app_runtime_weather();
        weather_credentials_t *credentials = app_runtime_weather_credentials();
        if (app_config_lock()) {
            ui_config = state->config;
            weather = weather_client->last;
            weather_configured = credentials->host[0] &&
                (ui_config.latitude_e7 || ui_config.longitude_e7);
            wifi_connected = state->wifi_connected;
            ntp_synced = state->ntp_synced;
            app_config_unlock();
        } else {
            nvs_store_config_defaults(&ui_config);
        }
        const uint64_t now_ms = (uint64_t)(esp_timer_get_time() / 1000);
        const bool clock_page = ui_config.home_mode == UI_MODE_CLOCK;
        if (clock_page && (item.reason_mask & REFRESH_REASON_WEATHER)) {
            item.reason_mask &= ~REFRESH_REASON_WEATHER;
            if (item.reason_mask == REFRESH_REASON_CLOCK_TICK) item.force = false;
        }
        const bool clock_tick_only = item.reason_mask == REFRESH_REASON_CLOCK_TICK;
        const bool photo_home = ui_config.home_mode == UI_MODE_PHOTO;
        const uint8_t photo_clock_slot = ui_config.current_photo_slot < NVS_STORE_PHOTO_SLOT_COUNT
                                            ? ui_config.current_photo_slot : 0u;
        /* Date-only photo badges still count as a clock mode so midnight ticks redraw. */
        const bool clock_mode = nvs_store_shows_clock(&ui_config) ||
                                nvs_store_shows_photo_clock(&ui_config);
        const bool fast_clock = photo_home ? true :
            clock_page ? ui_config.fast_clock_page : ui_config.fast_calendar_clock;
        const int wall_day = local_day(time(NULL));
        const bool day_changed = ui_config.home_mode != UI_MODE_PHOTO &&
                                 wall_day && last_full_day != wall_day;
        /* 手动全刷不能走局刷，也不能被冷却丢掉。自动刷新仍遵守间隔。 */
        const bool force_full = item.force ||
            (item.reason_mask & (REFRESH_REASON_BLE | REFRESH_REASON_USER)) != 0;
        const bool partial_clock = !force_full && clock_tick_only && clock_mode && fast_clock &&
                                   !day_changed && !partial_paused;
        /* Photo mode ignores weather-only redraws, but NTP corrections must
         * repaint the clock badge (including replacing a placeholder). */
        const uint32_t photo_ignored_reasons = REFRESH_REASON_WEATHER;
        const bool photo_network_update = photo_home &&
            (item.reason_mask & ~photo_ignored_reasons) == 0;
        const uint64_t next_automatic_ms = last_success_ms + 1000ull * ui_config.auto_refresh_interval_sec;
        const bool automatic_cooldown = !item.force && last_success_ms != 0 && now_ms < next_automatic_ms;
        const bool skip_clock = clock_tick_only &&
            (!clock_mode || (!clock_page && fast_clock && partial_paused && !day_changed));
        if (!force_full && (!item.reason_mask || skip_clock ||
            (!partial_clock && !day_changed && (photo_network_update || automatic_cooldown)))) {
            if (!photo_network_update && (item.reason_mask & REFRESH_REASON_WEATHER)) {
                deferred_weather_ms = next_automatic_ms;
            }
            xSemaphoreGive(display_mutex);
            refresh_queue_finish(queue, false, false);
            continue;
        }
        ui_app_state_t ui_state = {
            .mode = (ui_mode_t)ui_config.home_mode,
            .photo_slot = ui_config.current_photo_slot,
            .rotation = ui_config.rotation,
            .wifi_connected = wifi_connected,
            .ntp_synced = ntp_synced,
            .weather_stale = weather.stale,
            .weather_configured = weather_configured,
            .temperature_c10 = weather.temperature_c10,
            .weather_condition = weather.condition,
            .clock_enabled = ui_config.clock_enabled,
            .clock_seconds = ui_config.clock_seconds,
            .photo_clock_show = ui_config.photo_clock_show[photo_clock_slot] != 0,
            .photo_clock_position = ui_config.photo_clock_position[photo_clock_slot],
            .photo_clock_rotation = ui_config.photo_clock_rotation[photo_clock_slot],
            .photo_date_show = ui_config.photo_date_show[photo_clock_slot] != 0,
            .experimental_color_gray = ui_config.experimental_color_gray,
            .fast_calendar_clock = ui_config.fast_calendar_clock,
        };
        if (weather.valid) {
            strlcpy(ui_state.weather_summary, weather.summary,
                    sizeof(ui_state.weather_summary));
        }
        strlcpy(ui_state.today_plan, ui_config.today_plan,
                sizeof(ui_state.today_plan));
        const uint64_t started_ms = (uint64_t)(esp_timer_get_time() / 1000);
        if (!partial_clock) {
            refresh_queue_begin_full(queue);
            ESP_LOGI(TAG, "EPD start: reasons=0x%" PRIx32 " mode=%u slot=%u queue=%" PRIu64 " ms",
                     item.reason_mask, (unsigned)ui_state.mode, (unsigned)ui_state.photo_slot + 1u,
                     started_ms - item.requested_ms);
        }
        ui_app_set_state(&ui_state);
        const esp_err_t result = partial_clock ? ui_app_refresh_clock(partial_refresh_preempted) :
            ui_app_render(display_refresh_superseded);
        xSemaphoreGive(display_mutex);
        const uint64_t ended_ms = (uint64_t)(esp_timer_get_time() / 1000);
        const bool superseded = result == ESP_ERR_NOT_FINISHED;
        /* 成功与否跟随面板驱动返回值。驱动只在面板信号报告空闲后才返回成功。 */
        refresh_queue_finish(queue, !superseded, result == ESP_OK);
        if (superseded) {
            ESP_LOGI(TAG, "EPD superseded after %" PRIu64 " ms", ended_ms - started_ms);
        } else if (result == ESP_OK) {
            if (!partial_clock) {
                last_success_ms = ended_ms;
                last_full_day = wall_day;
                deferred_weather_ms = 0;
                partial_paused = false;
                ESP_LOGI(TAG, "EPD done: total=%" PRIu64 " ms signal=%s",
                         ended_ms - started_ms, panel_status_signal_name());
            }
        } else {
            if (clock_tick_only && fast_clock) partial_paused = true;
            ESP_LOGE(TAG, "queued EPD refresh failed: %s (%s)",
                     esp_err_to_name(result), panel_status_fail_log());
        }
    }
}

bool refresh_scheduler_start(void)
{
    /* Panel transfers contain long CPU-bound stages. Run at idle priority so
     * the CPU0 idle task still gets watchdog-reset time slices throughout a
     * refresh. All initial and subsequent frames use this one serialized path. */
    return xTaskCreate(refresh_task, "epd_refresh", 3072, NULL, 0, NULL) == pdPASS;
}
