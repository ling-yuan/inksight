/*
 * BLE 帧队列与命令分发。逻辑从原 main.c 迁出。
 * 手机刷新必须入队。全刷期间不得丢弃 BLE 刷新。
 */
#include "ble_command_task.h"

#include <inttypes.h>
#include <string.h>

#include "app_runtime.h"
#include "ble_commands.h"
#include "ble_service.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "network_service.h"
#include "nvs_store.h"
#include "panel/panel_status.h"
#include "refresh_policy.h"
#include "ui_app.h"
#include "wifi_manager.h"

static const char *TAG = "blecmd";
static QueueHandle_t s_ble_frame_queue;

typedef struct {
    uint8_t type;
    uint16_t sequence;
    uint16_t payload_len;
    uint8_t payload[BLE_PROTO_MAX_PAYLOAD];
} ble_queued_frame_t;

/* BLE writes can carry a full photo chunk.  Keep the command task's working
 * buffers out of its call stack: the command path also uses NVS and upload
 * helpers with non-trivial call frames, so putting these objects on a 3 KB
 * task stack leaves too little guard margin.  This workspace is owned by the
 * single ble_commands task and is never accessed from the GATT callback. */
typedef struct {
    ble_queued_frame_t queued;
    ble_command_reply_t reply;
    uint8_t response_payload[BLE_COMMAND_RESPONSE_DATA_MAX + 1u];
    uint8_t encoded[BLE_COMMAND_ENCODED_RESPONSE_MAX];
} ble_command_workspace_t;

static ble_command_workspace_t s_ble_command_workspace;
static ble_queued_frame_t s_ble_rx_workspace;

static void ble_config_changed(void *ctx, uint8_t command)
{
    nvs_store_config_t config;
    if (!app_config_lock()) return;
    config = app_runtime_state()->config;
    app_config_unlock();
    if (command == BLE_CMD_SET_LOCATION) {
        network_service_on_location_changed();
    }
    if (command == BLE_CMD_SET_TIMEZONE) {
        network_service_on_timezone_changed(config.timezone);
    }
    if (command == BLE_CMD_SET_CLOCK_PAGE_REFRESH && config.home_mode != UI_MODE_CLOCK) return;
    if ((command == BLE_CMD_SET_PHOTO_CLOCK || command == BLE_CMD_SET_PHOTO_DATE) &&
        config.home_mode != UI_MODE_PHOTO) return;
    if (config.home_mode == UI_MODE_CLOCK && command != BLE_CMD_SET_MODE &&
        command != BLE_CMD_SET_ROTATION && command != BLE_CMD_SET_TIMEZONE &&
        command != BLE_CMD_SET_CLOCK_PAGE_REFRESH) return;
    uint32_t reason = REFRESH_REASON_CONFIG_CHANGE;
    if (command == BLE_CMD_SET_MODE) {
        reason = REFRESH_REASON_MODE_CHANGE;
    } else if (command == BLE_CMD_PHOTO_END) {
        reason = REFRESH_REASON_PHOTO_UPLOAD;
    } else if (config.home_mode == UI_MODE_PHOTO && command != BLE_CMD_SET_ROTATION &&
               command != BLE_CMD_NEXT_PHOTO && command != BLE_CMD_SET_DISPLAY_EXPERIMENTS &&
               command != BLE_CMD_SET_PHOTO_CLOCK && command != BLE_CMD_SET_PHOTO_DATE) {
        /* 与参考固件一致：相框模式下改时区不触发刷新。 */
        return;
    }
    app_submit_refresh(reason, true);
    (void)ctx;
}

static bool ble_lock_adapter(void *ctx)
{
    (void)ctx;
    return app_config_lock();
}

static void ble_unlock_adapter(void *ctx)
{
    (void)ctx;
    app_config_unlock();
}

static int ble_runtime_info(void *ctx, ble_runtime_info_t *info)
{
    (void)ctx;
    if (!info) return -1;
    if (!app_config_lock()) return -1;
    app_state_t *state = app_runtime_state();
    const bool wifi_credentials_present =
        wifi_manager_has_credentials(&state->config);
    const weather_data_t weather = app_runtime_weather()->last;
    const bool wifi_connected = state->wifi_connected;
    const bool ntp_synced = state->ntp_synced;
    app_config_unlock();
    bool refresh_busy, refresh_failed;
    refresh_queue_status(app_runtime_refresh_queue(), &refresh_busy, &refresh_failed);
    /* App 的 refreshBusy 跟随面板信号和队列，不跟随定时器。
     * GET_INFO 不在显示任务里发 SPI 读，避免和刷新任务抢总线。
     * BUSY_N 为 0 时直接标忙。SPI 路径下队列忙即表示面板仍在动作。 */
    if (panel_status_is_busy_flag()) {
        refresh_busy = true;
    }
    *info = (ble_runtime_info_t){
        .wifi_connected = wifi_connected,
        .wifi_credentials_present = wifi_credentials_present,
        .refresh_status_supported = true,
        .refresh_busy = refresh_busy,
        .refresh_failed = refresh_failed,
        .ntp_synced = ntp_synced,
        .weather_valid = weather.valid,
        .weather_stale = weather.stale,
        .wifi_tx_power_qdbm = wifi_manager_effective_tx_power_qdbm(),
        .ble_tx_power_dbm = 6,
        .weather_temperature_c10 = weather.temperature_c10,
        .weather_updated_unix = weather.updated_unix,
    };
    return 0;
}

static int ble_request_refresh(void *ctx, uint32_t reason, bool force)
{
    (void)ctx;
    (void)force;
    /* 手机刷新必须入队。当前是局刷还是全刷，都不能把这次请求丢掉。 */
    ESP_LOGI(TAG, "BLE refresh queued reason=0x%" PRIx32, reason);
    return app_submit_refresh(reason, true) ? 0 : -1;
}

static int ble_apply_wifi_credentials(void *ctx)
{
    (void)ctx;
    return network_service_apply_wifi_credentials();
}

static int ble_weather_request(void *ctx)
{
    (void)ctx;
    return network_service_request_weather();
}

bool ble_command_task_prepare(void)
{
    s_ble_frame_queue = xQueueCreate(4, sizeof(ble_queued_frame_t));
    return s_ble_frame_queue != NULL;
}

void ble_command_bind_ops(void)
{
    ble_commands_init(app_runtime_ble_commands(), &app_runtime_state()->config, nvs_store_save,
                      ble_lock_adapter, ble_unlock_adapter,
                      ble_config_changed, app_config_mutex_ctx());
    const ble_commands_ops_t ble_ops = {
        .get_runtime_info = ble_runtime_info,
        .request_refresh = ble_request_refresh,
        .apply_wifi_credentials = ble_apply_wifi_credentials,
        .request_weather_refresh = ble_weather_request,
        .set_weather_credentials = network_service_set_weather_credentials,
        .start_wifi_scan = network_service_start_wifi_scan,
        .read_wifi_scan = network_service_read_wifi_scan,
    };
    ble_commands_set_ops(app_runtime_ble_commands(), &ble_ops);
}

void ble_rx_enqueue_frame(const ble_frame_view_t *frame, void *ctx)
{
    (void)ctx;
    if (!frame || !s_ble_frame_queue ||
        frame->payload_len > BLE_PROTO_MAX_PAYLOAD) {
        return;
    }
    /* NimBLE invokes this callback from its host task.  Keep the 1 KiB
     * payload staging object out of that task's stack as well; xQueueSend
     * copies it before this callback returns. */
    ble_queued_frame_t *queued = &s_ble_rx_workspace;
    *queued = (ble_queued_frame_t){
        .type = frame->type,
        .sequence = frame->sequence,
        .payload_len = frame->payload_len,
    };
    if (frame->payload_len) {
        memcpy(queued->payload, frame->payload, frame->payload_len);
    }
    if (xQueueSend(s_ble_frame_queue, queued, 0) != pdTRUE) {
        ESP_LOGW(TAG, "BLE command queue full; dropped type=0x%02x seq=%u",
                 frame->type, frame->sequence);
    }
}

static void ble_command_task(void *arg)
{
    (void)arg;
    ble_command_workspace_t *workspace = &s_ble_command_workspace;
    for (;;) {
        if (xQueueReceive(s_ble_frame_queue, &workspace->queued, portMAX_DELAY) != pdTRUE) {
            continue;
        }
        const ble_frame_view_t request = {
            .version = BLE_PROTO_VERSION,
            .type = workspace->queued.type,
            .sequence = workspace->queued.sequence,
            .payload_len = workspace->queued.payload_len,
            .payload = workspace->queued.payload,
        };
        memset(&workspace->reply, 0, sizeof(workspace->reply));
        const ble_command_result_t command_status = ble_commands_process_ex(
            app_runtime_ble_commands(), &request, &workspace->reply);

        workspace->response_payload[0] = (uint8_t)command_status;
        if (workspace->reply.length) {
            memcpy(workspace->response_payload + 1, workspace->reply.data,
                   workspace->reply.length);
        }
        const ble_frame_view_t response = {
            .version = BLE_PROTO_VERSION,
            .type = (uint8_t)(0x80u | workspace->queued.type),
            .sequence = workspace->queued.sequence,
            .payload_len = (uint16_t)(workspace->reply.length + 1u),
            .payload = workspace->response_payload,
        };
        size_t encoded_len = 0;
        if (ble_proto_encode(&response, workspace->encoded,
                             sizeof(workspace->encoded), &encoded_len) ==
            BLE_PROTO_OK) {
            const int notify_err = ble_service_notify(workspace->encoded, encoded_len);
            if (notify_err != 0) {
                ESP_LOGD(TAG, "BLE response not delivered (type=0x%02x seq=%u err=%d)",
                         workspace->queued.type, workspace->queued.sequence, notify_err);
            }
        }
        const UBaseType_t stack_free = uxTaskGetStackHighWaterMark(NULL);
        if (stack_free < 256u) {
            ESP_LOGW(TAG, "BLE command task stack low: %u words free",
                     (unsigned)stack_free);
        }
    }
}

bool ble_command_task_start(void)
{
    /* Large protocol buffers live in s_ble_command_workspace.  The remaining
     * command path is small enough for 2 KiB words (8 KiB on ESP32-C3), which
     * keeps this task within the tight heap budget alongside the EPD worker. */
    return xTaskCreate(ble_command_task, "ble_commands", 2048, NULL, 4, NULL) == pdPASS;
}
