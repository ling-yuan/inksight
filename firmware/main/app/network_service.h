#ifndef NETWORK_SERVICE_H
#define NETWORK_SERVICE_H

#include <stdbool.h>
#include <stdint.h>

#include "ble_commands.h"
#include "esp_err.h"
#include "weather_client.h"
#include "wifi_scan.h"

/* 在 BLE 启动前创建天气请求队列，保持原启动顺序。 */
bool network_service_prepare(void);
esp_err_t network_service_init(void);
bool network_service_start_monitor(void);

int network_service_apply_wifi_credentials(void);
int network_service_request_weather(void);
ble_command_result_t network_service_set_weather_credentials(
    void *ctx, const weather_credentials_t *credentials);
ble_command_result_t network_service_start_wifi_scan(uint16_t *id);
ble_command_result_t network_service_read_wifi_scan(uint16_t id, uint8_t offset,
                                                    wifi_scan_page_t *page);
void network_service_on_location_changed(void);
void network_service_on_timezone_changed(const char *timezone);

#endif /* NETWORK_SERVICE_H */
