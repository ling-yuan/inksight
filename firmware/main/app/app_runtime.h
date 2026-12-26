/*
 * 启动编排与模块间共享状态。main.c 只调用 app_runtime_start()。
 */
#ifndef APP_RUNTIME_H
#define APP_RUNTIME_H

#include <stdbool.h>
#include <stdint.h>

#include "app_state.h"
#include "ble_commands.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "ntp_manager.h"
#include "refresh_queue.h"
#include "weather_client.h"
#include "wifi_manager.h"

void app_runtime_start(void);

bool app_submit_refresh(uint32_t reason, bool force);
bool app_config_lock(void);
void app_config_unlock(void);
void *app_config_mutex_ctx(void);

app_state_t *app_runtime_state(void);
wifi_manager_t *app_runtime_wifi(void);
ntp_manager_t *app_runtime_ntp(void);
weather_client_t *app_runtime_weather(void);
weather_credentials_t *app_runtime_weather_credentials(void);
ble_commands_t *app_runtime_ble_commands(void);
refresh_queue_t *app_runtime_refresh_queue(void);
SemaphoreHandle_t app_display_mutex(void);

bool app_wifi_started(void);
void app_set_wifi_started(bool started);
TaskHandle_t app_network_task(void);
void app_set_network_task(TaskHandle_t task);
bool app_sntp_restart_pending(void);
void app_set_sntp_restart_pending(bool pending);

#endif /* APP_RUNTIME_H */
