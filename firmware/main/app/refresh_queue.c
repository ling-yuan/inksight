#include "refresh_queue.h"
#include "refresh_policy.h"
#ifdef ESP_PLATFORM
#include "panel/panel_status.h"
#endif

#include <stdlib.h>

#ifdef ESP_PLATFORM
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
static portMUX_TYPE refresh_lock = portMUX_INITIALIZER_UNLOCKED;
#define REFRESH_LOCK() portENTER_CRITICAL(&refresh_lock)
#define REFRESH_UNLOCK() portEXIT_CRITICAL(&refresh_lock)
#else
#define REFRESH_LOCK() ((void)0)
#define REFRESH_UNLOCK() ((void)0)
#endif

struct refresh_queue {
#ifdef ESP_PLATFORM
    SemaphoreHandle_t ready;
#endif
    refresh_queue_item_t pending;
    bool active;
    bool full_refresh;
    bool failed;
};

refresh_queue_t *refresh_queue_create(void)
{
    refresh_queue_t *queue = calloc(1, sizeof(*queue));
    if (!queue) return NULL;
#ifdef ESP_PLATFORM
    queue->ready = xSemaphoreCreateBinary();
    if (!queue->ready) { free(queue); return NULL; }
#endif
    return queue;
}

void refresh_queue_destroy(refresh_queue_t *queue)
{
    if (!queue) return;
#ifdef ESP_PLATFORM
    vSemaphoreDelete(queue->ready);
#endif
    free(queue);
}

bool refresh_queue_submit(refresh_queue_t *queue,
                          const refresh_queue_item_t *item)
{
    if (!queue || !item || item->reason_mask == 0) return false;
    REFRESH_LOCK();
    /* 手动刷新不能在全刷期间丢掉。应用在空闲后不再轮询，
     * 丢掉后屏幕不会再启动这一次刷新。 */
    if (queue->pending.reason_mask == 0) {
        queue->pending = *item;
    } else {
        queue->pending.reason_mask |= item->reason_mask;
        queue->pending.force |= item->force;
        if (item->requested_ms < queue->pending.requested_ms) {
            queue->pending.requested_ms = item->requested_ms;
        }
    }
    REFRESH_UNLOCK();
#ifdef ESP_PLATFORM
    xSemaphoreGive(queue->ready);
#endif
    return true;
}

bool refresh_queue_receive(refresh_queue_t *queue, refresh_queue_item_t *item,
                           uint32_t timeout_ms)
{
    if (!queue || !item) return false;
#ifdef ESP_PLATFORM
    if (xSemaphoreTake(queue->ready, pdMS_TO_TICKS(timeout_ms)) != pdTRUE) return false;
#else
    (void)timeout_ms;
#endif
    REFRESH_LOCK();
    *item = queue->pending;
    const bool received = item->reason_mask != 0;
    if (received) {
        queue->pending = (refresh_queue_item_t){0};
        queue->active = true;
    }
    REFRESH_UNLOCK();
    return received;
}

void refresh_queue_begin_full(refresh_queue_t *queue)
{
    REFRESH_LOCK();
    queue->full_refresh = true;
    /* 全刷开始前到达的手动刷新保留到本次结束，避免点击被清掉。 */
    REFRESH_UNLOCK();
}

bool refresh_queue_superseded(refresh_queue_t *queue)
{
    const uint32_t display_changes = REFRESH_REASON_PHOTO_UPLOAD | REFRESH_REASON_MODE_CHANGE |
                                     REFRESH_REASON_CONFIG_CHANGE;
    REFRESH_LOCK();
    const bool superseded = (queue->pending.reason_mask & display_changes) != 0;
    REFRESH_UNLOCK();
    return superseded;
}

bool refresh_queue_has_full_request(refresh_queue_t *queue)
{
    /* 只有强制全刷才打断当前局刷。自动刷新继续等这一分钟局刷结束。 */
    REFRESH_LOCK();
    const bool full = queue && queue->pending.reason_mask != 0 &&
                      (queue->pending.force ||
                       (queue->pending.reason_mask & (REFRESH_REASON_BLE | REFRESH_REASON_USER)) != 0);
    REFRESH_UNLOCK();
    return full;
}

void refresh_queue_finish(refresh_queue_t *queue, bool attempted, bool success)
{
    REFRESH_LOCK();
    queue->active = false;
    queue->full_refresh = false;
    if (attempted) queue->failed = !success;
    REFRESH_UNLOCK();
}

void refresh_queue_status(refresh_queue_t *queue, bool *busy, bool *failed)
{
    REFRESH_LOCK();
    /* 忙标志跟随队列与面板信号。不得用定时器把刷新标成空闲。 */
    const bool queue_busy = queue && (queue->active || queue->pending.reason_mask != 0);
#ifdef ESP_PLATFORM
    *busy = queue_busy || panel_status_is_busy_flag();
#else
    *busy = queue_busy;
#endif
    *failed = queue && queue->failed;
    REFRESH_UNLOCK();
}
