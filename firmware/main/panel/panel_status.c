/*
 * 用面板自己的信号判断忙闲。
 * BUSY_N 是推挽输出：0 忙，1 闲。
 * R51H 只在 BUSY_N=1 时生效，因此一次有效读表示控制器已接受主机命令。
 */
#include "panel_status.h"

#include "board/board_config.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "panel_st";

/* JD79665 R70H 复位后固定读出这三字节。 */
static const uint8_t k_rev_expected[3] = {0x0Eu, 0x02u, 0x01u};

static panel_spi_read_fn s_spi_read;
static bool s_busy_driven;
static bool s_busy_cycle_seen;
static bool s_spi_ok;
static panel_signal_t s_signal;
static panel_state_t s_state;
static const char *s_fail_log = "panel status not probed";
static int s_busy_boot_level;

static void delay_poll(int loops)
{
    if (loops < 200) {
        esp_rom_delay_us(50);
    } else {
        vTaskDelay(1);
    }
}

/*
 * 上下拉各读一次。电平跟随上下拉，说明该脚没有被推挽驱动。
 * 两次电平相同，说明外部驱动压过了内部弱上下拉。
 */
static bool pin_follows_pull(int pin, int *driven_level)
{
    gpio_set_pull_mode(pin, GPIO_PULLUP_ONLY);
    esp_rom_delay_us(30);
    const int up = gpio_get_level(pin);
    gpio_set_pull_mode(pin, GPIO_PULLDOWN_ONLY);
    esp_rom_delay_us(30);
    const int down = gpio_get_level(pin);
    /* 读完后去掉强上下拉，避免和推挽输出持续对拉。 */
    gpio_set_pull_mode(pin, GPIO_FLOATING);
    if (up != down) {
        return true;
    }
    if (driven_level) {
        *driven_level = up;
    }
    return false;
}

static void qualify_busy_pin(void)
{
    int driven = 1;
    s_busy_driven = !pin_follows_pull(PIN_EPD_BUSY, &driven);
    s_busy_boot_level = gpio_get_level(PIN_EPD_BUSY);
    if (s_busy_driven) {
        ESP_LOGI(TAG, "BUSY GPIO%d is driven, level=%d", PIN_EPD_BUSY, driven);
        if (s_signal == PANEL_SIGNAL_NONE) {
            s_signal = PANEL_SIGNAL_BUSY_N;
        }
    } else {
        ESP_LOGW(TAG, "BUSY GPIO%d follows pull-up/pull-down; pin is not driven",
                 PIN_EPD_BUSY);
    }
}

esp_err_t panel_status_init(void)
{
    gpio_config_t busy_cfg = {
        .pin_bit_mask = 1ULL << PIN_EPD_BUSY,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    esp_err_t err = gpio_config(&busy_cfg);
    if (err != ESP_OK) {
        return err;
    }
    s_busy_cycle_seen = false;
    s_spi_ok = false;
    s_signal = PANEL_SIGNAL_NONE;
    s_state = PANEL_STATE_UNKNOWN;
    s_fail_log = "BUSY and SPI status not yet qualified";
    qualify_busy_pin();
    ESP_LOGI(TAG, "BUSY at boot sample=%d driven=%d", s_busy_boot_level,
             (int)s_busy_driven);
    return ESP_OK;
}

void panel_status_set_spi_reader(panel_spi_read_fn reader)
{
    s_spi_read = reader;
}

esp_err_t panel_status_probe_spi(void)
{
    uint8_t rev[3] = {0};
    if (!s_spi_read) {
        s_spi_ok = false;
        ESP_LOGE(TAG, "SPI read path missing: reader not attached");
        return ESP_ERR_INVALID_STATE;
    }
    const esp_err_t err = s_spi_read(0x70u, rev, sizeof(rev));
    if (err != ESP_OK) {
        s_spi_ok = false;
        ESP_LOGE(TAG, "R70H REV read failed: %s", esp_err_to_name(err));
        return err;
    }
    if (rev[0] != k_rev_expected[0] || rev[1] != k_rev_expected[1] ||
        rev[2] != k_rev_expected[2]) {
        s_spi_ok = false;
        ESP_LOGE(TAG, "R70H REV mismatch: got %02x %02x %02x, expect 0E 02 01",
                 rev[0], rev[1], rev[2]);
        return ESP_ERR_INVALID_RESPONSE;
    }
    s_spi_ok = true;
    ESP_LOGI(TAG, "R70H REV ok: 0E 02 01; SPI read path proven");
    if (!s_busy_driven && !s_busy_cycle_seen) {
        s_signal = PANEL_SIGNAL_SPI_LPD;
    }
    return ESP_OK;
}

/*
 * R51H 仅在 BUSY_N=1 时生效。命令发出后若 SDA 仍跟随上下拉，说明控制器未驱动总线，命令未激活。
 */
static panel_state_t probe_lpd(void)
{
    uint8_t up_val = 0;
    uint8_t down_val = 0;
    if (!s_spi_ok || !s_spi_read) {
        return PANEL_STATE_UNKNOWN;
    }

    gpio_set_pull_mode(PIN_EPD_DIN, GPIO_PULLUP_ONLY);
    if (s_spi_read(0x51u, &up_val, 1) != ESP_OK) {
        gpio_set_pull_mode(PIN_EPD_DIN, GPIO_FLOATING);
        return PANEL_STATE_UNKNOWN;
    }
    gpio_set_pull_mode(PIN_EPD_DIN, GPIO_PULLDOWN_ONLY);
    if (s_spi_read(0x51u, &down_val, 1) != ESP_OK) {
        gpio_set_pull_mode(PIN_EPD_DIN, GPIO_FLOATING);
        return PANEL_STATE_UNKNOWN;
    }
    gpio_set_pull_mode(PIN_EPD_DIN, GPIO_FLOATING);

    /* 两次读数不同：SDA 未被控制器驱动，LPD 命令未激活，面板仍忙。 */
    if (up_val != down_val) {
        return PANEL_STATE_BUSY;
    }
    /* 读数一致：控制器在数据相位驱动了 SDA，主机命令已被接受，面板空闲。 */
    (void)up_val;
    return PANEL_STATE_IDLE;
}

static panel_state_t query_busy_n(void)
{
    if (!s_busy_driven && !s_busy_cycle_seen) {
        return PANEL_STATE_UNKNOWN;
    }
    /* 已资格化后只读电平。每次上下拉会和 BUSY_N 推挽输出对拉。 */
    return gpio_get_level(PIN_EPD_BUSY) == 0 ? PANEL_STATE_BUSY : PANEL_STATE_IDLE;
}

panel_state_t panel_status_query(void)
{
    panel_state_t state = PANEL_STATE_UNKNOWN;
    if (s_signal == PANEL_SIGNAL_BUSY_N || s_busy_cycle_seen || s_busy_driven) {
        state = query_busy_n();
        if (state != PANEL_STATE_UNKNOWN) {
            s_signal = PANEL_SIGNAL_BUSY_N;
            s_state = state;
            return state;
        }
        ESP_LOGW(TAG, "BUSY_N query failed; try SPI LPD");
    }
    if (s_spi_ok) {
        state = probe_lpd();
        if (state != PANEL_STATE_UNKNOWN) {
            s_signal = PANEL_SIGNAL_SPI_LPD;
            s_state = state;
            return state;
        }
        s_fail_log = "SPI R51H LPD read failed";
        ESP_LOGE(TAG, "%s", s_fail_log);
    } else if (!s_busy_driven) {
        s_fail_log = "BUSY_N not driven and SPI REV path failed";
        ESP_LOGE(TAG, "%s", s_fail_log);
    }
    s_state = PANEL_STATE_UNKNOWN;
    s_signal = PANEL_SIGNAL_NONE;
    return PANEL_STATE_UNKNOWN;
}

esp_err_t panel_status_wait_idle(uint32_t safety_timeout_ms)
{
    const int64_t start = esp_timer_get_time();
    const int64_t deadline = start + (int64_t)safety_timeout_ms * 1000;
    int loops = 0;
    while (true) {
        const panel_state_t state = panel_status_query();
        if (state == PANEL_STATE_IDLE) {
            return ESP_OK;
        }
        if (state == PANEL_STATE_UNKNOWN) {
            ESP_LOGE(TAG, "wait idle aborted: %s", s_fail_log);
            return ESP_ERR_INVALID_STATE;
        }
        if (esp_timer_get_time() >= deadline) {
            /* 超时只报告失败。不得把面板标为空闲。 */
            ESP_LOGE(TAG, "panel still busy after %u ms safety abort (%s)",
                     (unsigned)safety_timeout_ms, panel_status_signal_name());
            s_state = PANEL_STATE_BUSY;
            return ESP_ERR_TIMEOUT;
        }
        delay_poll(loops++);
    }
}

esp_err_t panel_status_wait_action(uint32_t safety_timeout_ms, const char *what)
{
    const int64_t start = esp_timer_get_time();
    const int64_t deadline = start + (int64_t)safety_timeout_ms * 1000;
    int loops = 0;
    bool saw_busy_n = false;
    bool saw_lpd_busy = false;

    /* 命令刚发出后不要再做上下拉资格化。
     * PON 的忙脉冲只有十几毫秒。上下拉如果跨过下降沿，会把已驱动的脚误判成悬空，
     * 随后整段等待都不再读 GPIO10，于是报告“没有看到忙周期”。 */
    if (!s_busy_driven && !s_busy_cycle_seen) {
        qualify_busy_pin();
    }
    if (!s_spi_ok) {
        (void)panel_status_probe_spi();
    }
    if (!s_busy_driven && !s_spi_ok) {
        s_state = PANEL_STATE_UNKNOWN;
        s_fail_log = "BUSY_N not driven and SPI REV path failed";
        ESP_LOGE(TAG, "%s failed: %s", what ? what : "action", s_fail_log);
        return ESP_ERR_INVALID_STATE;
    }

    /* 命令返回后立刻连续采样 BUSY_N。采样前不打日志，避免串口等待跨过短忙脉冲。
     * PON 实测忙脉冲约 14 ms。这段时间不做 SPI 读。 */
    if (s_busy_driven || s_busy_cycle_seen) {
        const int64_t tight_deadline = esp_timer_get_time() + 80000;
        while (esp_timer_get_time() < tight_deadline &&
               esp_timer_get_time() < deadline) {
            const int level = gpio_get_level(PIN_EPD_BUSY);
            if (level == 0) {
                saw_busy_n = true;
                s_state = PANEL_STATE_BUSY;
            } else if (saw_busy_n && level == 1) {
                s_busy_cycle_seen = true;
                s_signal = PANEL_SIGNAL_BUSY_N;
                s_state = PANEL_STATE_IDLE;
                ESP_LOGI(TAG, "%s idle by BUSY_N 1->0->1 in %lld us",
                         what ? what : "action",
                         (long long)(esp_timer_get_time() - start));
                return ESP_OK;
            }
        }
    }

    while (esp_timer_get_time() < deadline) {
        if (s_busy_driven || s_busy_cycle_seen) {
            const int level = gpio_get_level(PIN_EPD_BUSY);
            if (level == 0) {
                saw_busy_n = true;
                s_state = PANEL_STATE_BUSY;
            } else if (saw_busy_n && level == 1) {
                s_busy_cycle_seen = true;
                s_signal = PANEL_SIGNAL_BUSY_N;
                s_state = PANEL_STATE_IDLE;
                ESP_LOGI(TAG, "%s idle by BUSY_N 1->0->1 in %lld us",
                         what ? what : "action",
                         (long long)(esp_timer_get_time() - start));
                return ESP_OK;
            }
        }

        /* R51H 只在 BUSY_N=1 时生效。先看到命令未激活，再看到有效读，才算本次动作结束。 */
        if (s_spi_ok) {
            const panel_state_t state = probe_lpd();
            if (state == PANEL_STATE_UNKNOWN) {
                s_state = PANEL_STATE_UNKNOWN;
                s_fail_log = "SPI R51H LPD probe failed";
                ESP_LOGE(TAG, "%s failed: %s", what ? what : "action", s_fail_log);
                return ESP_ERR_INVALID_STATE;
            }
            if (state == PANEL_STATE_BUSY) {
                saw_lpd_busy = true;
                s_state = PANEL_STATE_BUSY;
            } else if (state == PANEL_STATE_IDLE && saw_lpd_busy) {
                s_signal = PANEL_SIGNAL_SPI_LPD;
                s_state = PANEL_STATE_IDLE;
                ESP_LOGI(TAG, "%s idle by R51H LPD busy-then-valid in %lld us",
                         what ? what : "action",
                         (long long)(esp_timer_get_time() - start));
                return ESP_OK;
            }
        }
        delay_poll(loops++);
    }

    /* 超时只报告失败。不得把面板标为空闲。 */
    s_state = (saw_busy_n || saw_lpd_busy) ? PANEL_STATE_BUSY : PANEL_STATE_UNKNOWN;
    if (s_state == PANEL_STATE_UNKNOWN) {
        s_fail_log = "action busy cycle was not observed on BUSY_N or R51H";
    }
    ESP_LOGE(TAG, "%s panel status did not return idle before safety abort (%s)",
             what ? what : "action", panel_status_signal_name());
    return (s_state == PANEL_STATE_BUSY) ? ESP_ERR_TIMEOUT : ESP_ERR_INVALID_STATE;
}

int panel_status_busy_level(void)
{
    return gpio_get_level(PIN_EPD_BUSY);
}

bool panel_status_busy_pin_driven(void) { return s_busy_driven; }
bool panel_status_spi_ok(void) { return s_spi_ok; }
panel_signal_t panel_status_signal(void) { return s_signal; }

const char *panel_status_signal_name(void)
{
    switch (s_signal) {
    case PANEL_SIGNAL_BUSY_N:  return "BUSY_N";
    case PANEL_SIGNAL_SPI_LPD: return "SPI_LPD";
    default:                   return "NONE";
    }
}

const char *panel_status_fail_log(void) { return s_fail_log; }

bool panel_status_is_busy_flag(void)
{
    if (s_state == PANEL_STATE_BUSY) {
        return true;
    }
    if (s_busy_driven && gpio_get_level(PIN_EPD_BUSY) == 0) {
        return true;
    }
    return false;
}
