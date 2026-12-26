#include "app_state.h"

#include <stddef.h>

void app_state_init(app_state_t *state, uint64_t now_ms)
{
    (void)now_ms;
    if (!state) return;
    nvs_store_config_defaults(&state->config);
    /* 刷新间隔只存在配置里。旧的 refresh_policy 请求状态机已删除。 */
    state->wifi_connected = false;
    state->ntp_synced = false;
    state->weather_valid = false;
    state->weather_stale = false;
}

bool app_state_set_refresh_interval(app_state_t *state, uint32_t seconds)
{
    if (!state) return false;
    const uint32_t minimum = NVS_STORE_MIN_REFRESH_SEC;
    if (seconds < minimum) seconds = minimum;
    state->config.auto_refresh_interval_sec = seconds;
    return true;
}
