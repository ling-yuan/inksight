#ifndef BLE_COMMAND_TASK_H
#define BLE_COMMAND_TASK_H

#include <stdbool.h>

#include "ble_protocol.h"

/* 在启动 BLE 服务前创建帧队列。 */
bool ble_command_task_prepare(void);
void ble_command_bind_ops(void);
void ble_rx_enqueue_frame(const ble_frame_view_t *frame, void *ctx);
bool ble_command_task_start(void);

#endif /* BLE_COMMAND_TASK_H */
