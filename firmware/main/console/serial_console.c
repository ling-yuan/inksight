/*
 * 串口诊断输入。保留原 main.c 的 UART0 / USB Serial/JTAG 读取和 rotation 命令。
 * 测试图案仍由 test_patterns 处理，并与刷新产品路径共用显示互斥锁。
 */
#include "serial_console.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "app_runtime.h"
#include "driver/uart.h"
#include "driver/usb_serial_jtag.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "nvs_store.h"
#include "refresh_policy.h"
#include "test_patterns.h"

static const char *TAG = "console";
static bool s_usb_console_input;

#define CONSOLE_UART    UART_NUM_0
#define CONSOLE_BAUD    115200

static bool handle_console_command(const char *command, size_t length)
{
    (void)length;
    if (strncmp(command, "rotation ", 9) != 0) {
        return false;
    }
    const long degrees = strtol(command + 9, NULL, 10);
    if (degrees != 0 && degrees != 90 && degrees != 180 && degrees != 270) {
        ESP_LOGW(TAG, "rotation must be 0, 90, 180 or 270 degrees");
        return true;
    }
    if (!app_config_lock()) {
        ESP_LOGW(TAG, "configuration lock unavailable");
        return true;
    }
    app_runtime_state()->config.rotation = (uint8_t)(degrees / 90);
    const esp_err_t save_err = nvs_store_save(&app_runtime_state()->config);
    app_config_unlock();
    if (save_err != ESP_OK) {
        ESP_LOGW(TAG, "could not persist rotation=%ld", degrees);
    }
    ESP_LOGI(TAG, "manual UI rotation set to %ld degrees; redraw queued", degrees);
    app_submit_refresh(REFRESH_REASON_CONFIG_CHANGE, true);
    return true;
}

static void console_task(void *arg)
{
    (void)arg;
    static char line[64];
    size_t len = 0;
    uint8_t buf[32];

    while (1) {
        int n = s_usb_console_input
                    ? usb_serial_jtag_read_bytes(buf, sizeof(buf),
                                                 pdMS_TO_TICKS(100))
                    : uart_read_bytes(CONSOLE_UART, buf, sizeof(buf),
                                      pdMS_TO_TICKS(100));
        for (int i = 0; i < n; i++) {
            char c = (char)buf[i];
            if (c == '\r' || c == '\n') {
                if (len == 0) {
                    continue;
                }
                line[len] = '\0';
                if (!handle_console_command(line, len)) {
                    SemaphoreHandle_t display_mutex = app_display_mutex();
                    if (display_mutex) xSemaphoreTake(display_mutex, portMAX_DELAY);
                    const bool handled = test_console_command(line, len);
                    if (display_mutex) xSemaphoreGive(display_mutex);
                    if (!handled) ESP_LOGW(TAG, "unknown command '%s'", line);
                }
                len = 0;
                continue;
            }
            /* Keep spaces inside a command so arguments such as
             * "rotation 90" and "clock 1000000" reach their parser. */
            if (c == ' ' && len == 0) {
                continue;
            }
            if (len + 1 < sizeof(line)) {
                line[len++] = c;
            } else {
                len = 0; /* overlong token: drop it */
            }
        }
    }
}

bool serial_console_install(void)
{
    /* ESP-IDF v6 no longer installs a UART driver for the console, but
     * uart_read_bytes() needs one. Without this the console task spins on
     * "uart driver error" and floods the log. */
    const uart_config_t console_cfg = {
        .baud_rate = CONSOLE_BAUD,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    ESP_ERROR_CHECK(uart_driver_install(CONSOLE_UART, 1024, 0, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(CONSOLE_UART, &console_cfg));
    ESP_ERROR_CHECK(uart_set_pin(CONSOLE_UART, UART_PIN_NO_CHANGE,
                                 UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE,
                                 UART_PIN_NO_CHANGE));

    /* The board is normally connected through the ESP32-C3 USB
     * Serial/JTAG bridge.  UART0 remains a fallback for an external USB-UART,
     * but UART0 does not receive bytes sent to COM19 on this board. */
    usb_serial_jtag_driver_config_t usb_cfg =
        USB_SERIAL_JTAG_DRIVER_CONFIG_DEFAULT();
    if (usb_serial_jtag_is_driver_installed() ||
        usb_serial_jtag_driver_install(&usb_cfg) == ESP_OK) {
        s_usb_console_input = true;
        ESP_LOGI(TAG, "serial diagnostics input: USB Serial/JTAG");
    } else {
        ESP_LOGI(TAG, "serial diagnostics input: UART0");
    }
    return true;
}

void serial_console_start(void)
{
    xTaskCreate(console_task, "console", 4096, NULL, 5, NULL);
}
