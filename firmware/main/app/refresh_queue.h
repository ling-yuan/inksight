#ifndef REFRESH_QUEUE_H
#define REFRESH_QUEUE_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    uint32_t reason_mask;
    bool force;
    uint64_t requested_ms;
} refresh_queue_item_t;

typedef struct refresh_queue refresh_queue_t;

refresh_queue_t *refresh_queue_create(void);
void refresh_queue_destroy(refresh_queue_t *queue);
/* Merge all pending requests so that a burst cannot fill the queue. */
bool refresh_queue_submit(refresh_queue_t *queue,
                          const refresh_queue_item_t *item);
/* One consumer owns the display from receive until finish. */
bool refresh_queue_receive(refresh_queue_t *queue, refresh_queue_item_t *item,
                           uint32_t timeout_ms);
/* Mark the active job as a full refresh. Pending manual requests stay queued. */
void refresh_queue_begin_full(refresh_queue_t *queue);
/* New display changes can replace the active render at a safe panel boundary. */
bool refresh_queue_superseded(refresh_queue_t *queue);
/* 局刷进行中若已有全刷请求，当前局刷应在安全边界停下。 */
bool refresh_queue_has_full_request(refresh_queue_t *queue);
/* A cancelled render leaves the pending request busy and preserves the last result. */
void refresh_queue_finish(refresh_queue_t *queue, bool attempted, bool success);
void refresh_queue_status(refresh_queue_t *queue, bool *busy, bool *failed);

#endif
