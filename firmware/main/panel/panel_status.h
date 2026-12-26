/*
 * 面板忙闲判定。只根据 BUSY_N 或 SPI 寄存器读数，不用固定延时宣布空闲。
 */
#ifndef PANEL_STATUS_H
#define PANEL_STATUS_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    PANEL_STATE_UNKNOWN = 0,
    PANEL_STATE_IDLE,
    PANEL_STATE_BUSY,
} panel_state_t;

typedef enum {
    PANEL_SIGNAL_NONE = 0,
    PANEL_SIGNAL_BUSY_N,
    PANEL_SIGNAL_SPI_LPD,
} panel_signal_t;

/* 由面板驱动提供：发命令并读回参数。读通路未就绪时返回错误。 */
typedef esp_err_t (*panel_spi_read_fn)(uint8_t cmd, uint8_t *data, size_t len);

/* 配置 BUSY GPIO，并用上下拉判断该脚是否被推挽驱动。不假定 BUSY 不可用。 */
esp_err_t panel_status_init(void);

void panel_status_set_spi_reader(panel_spi_read_fn reader);

/* 读 R70H REV。无 BUSY 限制。成功则证明 SPI 读通路可用。 */
esp_err_t panel_status_probe_spi(void);

/* 采样当前状态。SPI 路径会发 R51H，调用方须已持有显示总线。 */
panel_state_t panel_status_query(void);

/* 等待空闲。超时只作为安全中止并报告失败，不把超时当成空闲。 */
esp_err_t panel_status_wait_idle(uint32_t safety_timeout_ms);

/*
 * PON / DRF / POF 之后等待本次动作结束。
 * BUSY_N 与 R51H 从命令发出后同时采样。
 * 必须先看到忙，再看到闲。两条路都失败则 UNKNOWN。
 * 超时只中止并报告失败，不把超时当成空闲。
 */
esp_err_t panel_status_wait_action(uint32_t safety_timeout_ms, const char *what);

int panel_status_busy_level(void);
bool panel_status_busy_pin_driven(void);
bool panel_status_spi_ok(void);
panel_signal_t panel_status_signal(void);
const char *panel_status_signal_name(void);
const char *panel_status_fail_log(void);
bool panel_status_is_busy_flag(void);

#ifdef __cplusplus
}
#endif

#endif /* PANEL_STATUS_H */
