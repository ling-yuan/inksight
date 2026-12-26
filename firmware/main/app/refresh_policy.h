/* 刷新原因位与自动全刷最小间隔。请求仲裁状态机已删除，队列由 refresh_queue 负责。 */
#ifndef REFRESH_POLICY_H
#define REFRESH_POLICY_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* 自动全屏更新不得快于该间隔。与 NVS_STORE_MIN_REFRESH_SEC 一致。 */
#define REFRESH_POLICY_MIN_INTERVAL_MS (15ULL * 60ULL * 1000ULL)
#define REFRESH_POLICY_DEFAULT_INTERVAL_MS REFRESH_POLICY_MIN_INTERVAL_MS
#define REFRESH_POLICY_MIN_INTERVAL_SEC (15u * 60u)
#define REFRESH_POLICY_DEFAULT_INTERVAL_SEC REFRESH_POLICY_MIN_INTERVAL_SEC

typedef enum {
    REFRESH_REASON_NONE = 0,
    REFRESH_REASON_BOOT = 1u << 0,
    REFRESH_REASON_AUTO_TIMER = 1u << 1,
    REFRESH_REASON_NTP_SYNC = 1u << 2,
    REFRESH_REASON_WEATHER = 1u << 3,
    REFRESH_REASON_PHOTO_UPLOAD = 1u << 4,
    REFRESH_REASON_MODE_CHANGE = 1u << 5,
    REFRESH_REASON_CONFIG_CHANGE = 1u << 6,
    REFRESH_REASON_BLE = 1u << 7,
    REFRESH_REASON_USER = 1u << 8,
    REFRESH_REASON_CLOCK_TICK = 1u << 9,
} refresh_reason_t;

#ifdef __cplusplus
}
#endif

#endif /* REFRESH_POLICY_H */
