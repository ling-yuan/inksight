#include "epd_driver.h"
#include "config.h"

#if defined(EPD_REFRESH_TEST)
#include <SPI.h>
#endif

#if defined(EPD_PANEL_398_HUAWEI)

static_assert(EPD_WIDTH == 768 && EPD_HEIGHT == 552,
              "Huawei 3.98 panel is 768x552");
// A0 and A1 share the glass size. Their controller handshake differs.
// Pixel buffer is InkSight raw 2bpp: row 0 is the top, 4 pixels per byte,
// MSB first, 0=black 1=white 2=yellow 3=red.
// Columns stay left to right. BUSY is active-low.

static const int HW_W = 768;
static const int HW_H = 552;
static const int HW_ROW = HW_W / 4;          // 192
static const int HW_A1_GATES = 600;          // visible 552 + 48 border gates
static const int HW_A0_Y_BASE = -1;
static const unsigned long HW_BUSY_INIT_MS = 10000;
static const unsigned long HW_BUSY_REFRESH_MS = 45000;
#if defined(EPD_REFRESH_TEST)
static const unsigned long HW_BUSY_LONG_MS = 10000;
#else
static const unsigned long HW_BUSY_LONG_MS = 180000;
#endif

static uint8_t s_rev = 1;  // 0=A0, 1=A1
static bool s_ready = false;
static bool s_powered = false;

#if defined(EPD_REFRESH_TEST)
static bool s_testHardwareSpi = false;
static const uint32_t HW_TEST_SPI_HZ = 1000000;
static bool s_testAwaitingObservation = false;
static unsigned long s_testRefreshStartedMs = 0;
static bool s_testPulseExitedCleanly = false;
static bool s_testAnimationReady = false;
static bool s_testAnimationHasFrame = false;
static unsigned long s_testAnimationLastFrameMs = 0;
#endif

void epdSetHuaweiRev(uint8_t rev) {
    uint8_t next = rev ? 1 : 0;
    if (next != s_rev) {
        s_ready = false;
        s_powered = false;
    }
    s_rev = next;
    Serial.printf("[EPD] Huawei panel %s\n", s_rev ? "A1" : "A0");
}

uint8_t epdGetHuaweiRev() { return s_rev; }

const char *epdHuaweiRevName() { return s_rev ? "A1" : "A0"; }

static void spiWriteByte(uint8_t data) {
#if defined(EPD_REFRESH_TEST)
    if (s_testHardwareSpi) {
        SPI.write(data);
        return;
    }
#endif
    for (int i = 0; i < 8; i++) {
        digitalWrite(PIN_EPD_MOSI, (data & 0x80) ? HIGH : LOW);
        data <<= 1;
        digitalWrite(PIN_EPD_SCK, HIGH);
        digitalWrite(PIN_EPD_SCK, LOW);
    }
}

static void spiWriteData(const uint8_t *data, size_t len) {
#if defined(EPD_REFRESH_TEST)
    if (s_testHardwareSpi) {
        SPI.writeBytes(data, len);
        return;
    }
#endif
    for (size_t index = 0; index < len; index++) spiWriteByte(data[index]);
}

static void hwBeginTransfer() {
#if defined(EPD_REFRESH_TEST)
    if (s_testHardwareSpi) {
        SPI.beginTransaction(SPISettings(HW_TEST_SPI_HZ, MSBFIRST, SPI_MODE0));
    }
#endif
    digitalWrite(PIN_EPD_CS, LOW);
}

static void hwEndTransfer() {
    digitalWrite(PIN_EPD_CS, HIGH);
#if defined(EPD_REFRESH_TEST)
    if (s_testHardwareSpi) SPI.endTransaction();
#endif
}

static void hwCmd(uint8_t cmd, const uint8_t *data, size_t len) {
    digitalWrite(PIN_EPD_DC, LOW);
    hwBeginTransfer();
    spiWriteByte(cmd);
    if (len > 0 && data) {
        digitalWrite(PIN_EPD_DC, HIGH);
        spiWriteData(data, len);
    }
    hwEndTransfer();
}

static void hwCmd1(uint8_t cmd, uint8_t a) { hwCmd(cmd, &a, 1); }

static void hwCmd2(uint8_t cmd, uint8_t a, uint8_t b) {
    uint8_t d[2] = {a, b};
    hwCmd(cmd, d, 2);
}

static void hwCmd4(uint8_t cmd, uint8_t a, uint8_t b, uint8_t c, uint8_t d0) {
    uint8_t d[4] = {a, b, c, d0};
    hwCmd(cmd, d, 4);
}

static void hwCmd6(uint8_t cmd, uint8_t a, uint8_t b, uint8_t c,
                   uint8_t d0, uint8_t e, uint8_t f) {
    uint8_t d[6] = {a, b, c, d0, e, f};
    hwCmd(cmd, d, 6);
}

static void hwReset() {
    delay(20);
    digitalWrite(PIN_EPD_RST, LOW);
    delay(40);
    digitalWrite(PIN_EPD_RST, HIGH);
    delay(50);
}

static int hwWaitBusy(unsigned long timeoutMs) {
#if defined(EPD_REFRESH_TEST)
    unsigned long started = millis();
    unsigned long reported = started;
    while (digitalRead(PIN_EPD_BUSY) == LOW) {
        if (millis() - started >= timeoutMs) {
            Serial.printf("[EPD] BUSY timeout after %lu ms, level=%d\n",
                          millis() - started, digitalRead(PIN_EPD_BUSY));
            return -1;
        }
        if (millis() - reported >= 1000) {
            Serial.printf("[EPD] BUSY waiting %lu ms\n", millis() - started);
            reported = millis();
        }
        delay(1);
    }
    Serial.printf("[EPD] BUSY released after %lu ms\n", millis() - started);
    return 0;
#else
    (void)timeoutMs;
    Serial.printf("[EPD] skip BUSY wait, level=%d\n", digitalRead(PIN_EPD_BUSY));
    return 0;
#endif
}

static void hwSetWindow(int width, int ys, int ye, int xStart = 0) {
    uint8_t d[9] = {
        (uint8_t)((xStart >> 8) & 0x03), (uint8_t)(xStart & 0xFC),
        (uint8_t)(((width - 1) >> 8) & 0xFF), (uint8_t)((width - 1) & 0xFF),
        (uint8_t)((ys >> 8) & 0xFF), (uint8_t)(ys & 0xFF),
        (uint8_t)((ye >> 8) & 0xFF), (uint8_t)(ye & 0xFF),
        0x01,
    };
    hwCmd(0x83, d, sizeof(d));
}

static void hwRowFromMono(uint8_t *dst, const uint8_t *image, int y) {
    const int rowBytes = HW_W / 8;
    for (int x = 0; x < HW_W; x += 4) {
        uint8_t b = 0;
        for (int bit = 0; bit < 4; bit++) {
            int px = x + bit;
            bool isBlack = (image[y * rowBytes + px / 8] & (0x80 >> (px % 8))) == 0;
            b |= (uint8_t)((isBlack ? 0x00 : 0x01) << (6 - bit * 2));
        }
        dst[x / 4] = b;
    }
}

static void hwLoadRow(uint8_t *dst, const uint8_t *image, bool is2bpp, int y) {
    if (is2bpp) {
        memcpy(dst, image + (size_t)y * HW_ROW, HW_ROW);
    } else {
        hwRowFromMono(dst, image, y);
    }
}

static void hwSendRaw(const uint8_t *row) {
    digitalWrite(PIN_EPD_DC, HIGH);
    hwBeginTransfer();
    spiWriteData(row, HW_ROW);
    hwEndTransfer();
}

static int hwInitA0(bool waitPower = true) {
    uint8_t psr = 0x0B;
    uint8_t tres[4] = {
        (uint8_t)(HW_W >> 8), (uint8_t)(HW_W & 0xFF),
        (uint8_t)(HW_H >> 8), (uint8_t)(HW_H & 0xFF),
    };
    hwReset();
#if defined(EPD_REFRESH_TEST)
    Serial.printf("[EPD] post-reset BUSY=%d; applying init before waiting\n",
                  digitalRead(PIN_EPD_BUSY));
#else
    if (hwWaitBusy(HW_BUSY_INIT_MS) < 0) return -1;
#endif
    delay(30);
    hwCmd(0x00, &psr, 1);
    hwCmd(0x61, tres, 4);
    hwCmd(0x04, nullptr, 0);
    if (waitPower && hwWaitBusy(HW_BUSY_REFRESH_MS) < 0) return -1;
    return 0;
}

static int hwInitA1(bool waitPower = true) {
    hwReset();
#if defined(EPD_REFRESH_TEST)
    Serial.printf("[EPD] post-reset BUSY=%d; applying init before waiting\n",
                  digitalRead(PIN_EPD_BUSY));
#else
    if (hwWaitBusy(HW_BUSY_LONG_MS) < 0) return -1;
#endif
    delay(30);

    hwCmd6(0xAA, 0x49, 0x55, 0x20, 0x08, 0x09, 0x18);
    hwCmd1(0x01, 0x3F);
    hwCmd2(0x00, 0x4B, 0x69);
    hwCmd4(0x05, 0x40, 0x1F, 0x1F, 0x2C);
    hwCmd4(0x08, 0x6F, 0x1F, 0x1F, 0x22);
    hwCmd4(0x06, 0x6F, 0x1F, 0x14, 0x14);
    hwCmd4(0x03, 0x00, 0x54, 0x00, 0x44);
    hwCmd2(0x60, 0x02, 0x00);
    hwCmd1(0x30, 0x08);
    hwCmd1(0x50, 0x3F);

    uint8_t tres[4] = {
        (uint8_t)(HW_W >> 8), (uint8_t)(HW_W & 0xFF),
        (uint8_t)(HW_A1_GATES >> 8), (uint8_t)(HW_A1_GATES & 0xFF),
    };
    hwCmd(0x61, tres, 4);
    hwCmd4(0x65, 0x10, 0x00, 0x20, 0x00);
    hwCmd1(0xE3, 0x2F);
    hwCmd1(0x84, 0x01);
    hwSetWindow(HW_W, 0, HW_A1_GATES - 1);
    hwCmd(0x04, nullptr, 0);
    Serial.printf("[EPD] power-on command sent, BUSY=%d\n", digitalRead(PIN_EPD_BUSY));
    if (waitPower && hwWaitBusy(HW_BUSY_LONG_MS) < 0) return -1;
    return 0;
}

static int hwPowerOn() {
    hwCmd(0x04, nullptr, 0);
    unsigned long timeout = s_rev ? HW_BUSY_LONG_MS : HW_BUSY_REFRESH_MS;
    return hwWaitBusy(timeout) < 0 ? -1 : 0;
}

static int hwWriteA0(const uint8_t *image, bool is2bpp) {
    uint8_t row[HW_ROW];

    for (int j = 0; j < HW_H; j++) {
        int ys = (j < HW_H / 2) ? (j * 2) : (2 * (HW_H - j) + HW_A0_Y_BASE);
        if (ys < 0) ys = 0;
        if (ys > HW_H - 1) ys = HW_H - 1;
        hwLoadRow(row, image, is2bpp, j);
        hwSetWindow(HW_W, ys, ys);
        hwCmd(0x10, nullptr, 0);
        hwSendRaw(row);
    }
    return 0;
}

static int hwWriteA1(const uint8_t *image, bool is2bpp) {
    uint8_t row[HW_ROW];

    hwSetWindow(HW_W, 0, HW_H - 1);
    hwCmd(0x10, nullptr, 0);
    digitalWrite(PIN_EPD_DC, HIGH);
    hwBeginTransfer();
    for (int j = 0; j < HW_H; j++) {
        hwLoadRow(row, image, is2bpp, j);
        spiWriteData(row, HW_ROW);
    }
    hwEndTransfer();
    return 0;
}

static int hwRefresh() {
    uint8_t z = 0x00;
#if defined(EPD_REFRESH_TEST)
    unsigned long started = millis();
    int before = digitalRead(PIN_EPD_BUSY);
    s_testRefreshStartedMs = started;
#endif
    hwCmd(0x12, &z, 1);
    Serial.printf("[EPD] refresh command sent, BUSY=%d\n", digitalRead(PIN_EPD_BUSY));
#if defined(EPD_REFRESH_TEST)
    // A command acknowledgement is not evidence that a refresh completed.
    while (digitalRead(PIN_EPD_BUSY) != LOW && millis() - started < 1000) {
        delay(1);
    }
    if (digitalRead(PIN_EPD_BUSY) != LOW) {
        Serial.println("[EPD] BUSY did not assert; refresh is unverified");
        s_testAwaitingObservation = true;
        return 1;
    }
    Serial.printf("[EPD] BUSY asserted after %lu ms\n", millis() - started);
    int result = hwWaitBusy(HW_BUSY_REFRESH_MS);
    if (before == LOW) {
        Serial.println("[EPD] BUSY already low before command; no verified refresh start");
        if (result == 0) {
            s_testAwaitingObservation = true;
            result = 1;
        }
    }
    Serial.printf("[EPD] controller_refresh_ms=%lu ok=%d\n",
                  millis() - started, result == 0);
    return result;
#else
    return 0;
#endif
}

static int hwEnsurePowered(bool waitPower = true) {
    int ok = 0;
    if (!s_ready) {
        ok = s_rev ? hwInitA1(waitPower) : hwInitA0(waitPower);
        s_ready = ok == 0;
        s_powered = s_ready;
    } else if (!s_powered) {
        ok = hwPowerOn();
        s_powered = ok == 0;
        if (ok != 0) s_ready = false;
    }
    return ok;
}

static bool hwShow(const uint8_t *image, bool is2bpp, bool waitPower = true,
                   bool windowed = false) {
    if (!image) return false;
#if defined(EPD_REFRESH_TEST)
    if (s_testAwaitingObservation) {
        Serial.println("[TEST] blocked: confirm stable screen with settled before another frame");
        return false;
    }
    if (windowed && s_rev != 1) {
        Serial.println("[TEST] window experiment requires the verified A1 driver");
        return false;
    }
#endif
    int outH = s_rev ? HW_A1_GATES : HW_H;
#if defined(EPD_REFRESH_TEST)
    const int maxAttempts = 1;
#else
    const int maxAttempts = 3;
#endif
    for (int attempt = 0; attempt < maxAttempts; attempt++) {
        unsigned long t0 = millis();
        Serial.printf("[EPD] %s attempt %d BUSY=%d, refresh\n",
                      epdHuaweiRevName(), attempt + 1, digitalRead(PIN_EPD_BUSY));
    #if defined(EPD_REFRESH_TEST)
        int ok = hwEnsurePowered(waitPower);
    #else
        int ok = s_rev ? hwInitA1() : hwInitA0();
        s_ready = ok == 0;
        s_powered = s_ready;
    #endif
        if (ok != 0) continue;
        unsigned long writeStarted = millis();
        ok = s_rev ? hwWriteA1(image, is2bpp) : hwWriteA0(image, is2bpp);
        if (ok != 0) {
            s_ready = false;
            s_powered = false;
            continue;
        }
        Serial.printf("[EPD] init_ms=%lu transfer_ms=%lu\n",
                  writeStarted - t0, millis() - writeStarted);
#if defined(EPD_REFRESH_TEST)
        if (windowed) {
            // Keep the full SRAM image; restrict source output to both test rectangles.
            hwSetWindow(HW_W * 2 / 3 + 96, HW_H / 3, HW_H * 2 / 3 - 1, HW_W / 6);
            Serial.println("[TEST] refresh_window=128,184..607,367; existing LUT, gates still scan outside");
        } else {
            hwSetWindow(HW_W, 0, outH - 1);
        }
#else
        hwSetWindow(HW_W, 0, outH - 1);
#endif
        int refreshResult = hwRefresh();
        if (refreshResult < 0) {
            s_ready = false;
            s_powered = false;
            continue;
        }
    #if defined(EPD_REFRESH_TEST)
        if (refreshResult > 0) {
            Serial.printf("[EPD] refresh submitted %lu ms; awaiting screen observation\n",
                          millis() - t0);
            return false;
        }
        Serial.printf("[EPD] refresh complete %lu ms\n", millis() - t0);
    #else
        Serial.printf("[EPD] refresh started %lu ms\n", millis() - t0);
    #endif
        s_powered = true;
        return true;
    }
    Serial.printf("[EPD] display failed after %d attempt(s)\n", maxAttempts);
    return false;
}

#if defined(EPD_REFRESH_TEST)
bool epdTestAwaitingObservation() {
    return s_testAwaitingObservation;
}

bool epdTestPulseExitedCleanly() {
    return s_testPulseExitedCleanly;
}

bool epdTestContinueUnobserved(bool factoryBaseline) {
    if (s_rev != 1 || digitalRead(PIN_EPD_BUSY) == LOW ||
        (factoryBaseline && millis() - s_testRefreshStartedMs < HW_BUSY_REFRESH_MS) ||
        (!factoryBaseline && (!s_testAwaitingObservation || !s_testPulseExitedCleanly))) {
        Serial.println("[TEST] rangeauto blocked: elapsed baseline guard or clean pulse exit required");
        return false;
    }
    Serial.printf("[TEST] authorized unobserved continuation; command_age_ms=%lu; not a stability confirmation\n",
                  millis() - s_testRefreshStartedMs);
    s_testAwaitingObservation = false;
    s_testPulseExitedCleanly = false;
    return true;
}

void epdTestConfirmSettled() {
    if (!s_testAwaitingObservation) {
        Serial.println("[TEST] no pending screen observation");
        return;
    }
    if (digitalRead(PIN_EPD_BUSY) == LOW) {
        Serial.println("[TEST] blocked: BUSY is low; screen confirmation rejected");
        return;
    }
    // Human acknowledgement permits reuse; its timing is not optical settling time.
    Serial.printf("[TEST] screen acknowledged stable; command_age_ms=%lu; not a refresh measurement\n",
                  millis() - s_testRefreshStartedMs);
    s_testAwaitingObservation = false;
}

const char *epdTestSpiName() {
    return s_testHardwareSpi ? "hardware-1MHz" : "software";
}

bool epdTestSetHardwareSpi(bool enabled) {
    if (s_testAwaitingObservation) return false;
    if (enabled != s_testHardwareSpi) {
        if (enabled) {
            if (!SPI.begin(PIN_EPD_SCK, -1, PIN_EPD_MOSI, -1)) {
                Serial.println("[TEST] hardware SPI initialization failed");
                return false;
            }
        } else {
            SPI.end();
            pinMode(PIN_EPD_SCK, OUTPUT);
            pinMode(PIN_EPD_MOSI, OUTPUT);
            digitalWrite(PIN_EPD_SCK, LOW);
        }
        s_testHardwareSpi = enabled;
        s_ready = false;
        s_powered = false;
    }
    Serial.printf("[TEST] SPI=%s; waveform and voltage unchanged\n", epdTestSpiName());
    return true;
}

bool epdTestDisplay2bpp(const uint8_t *image, bool reinitialize) {
    if (s_testAwaitingObservation) return false;
    s_testPulseExitedCleanly = false;
    if (reinitialize) {
        s_ready = false;
        s_powered = false;
    }
    return hwShow(image, true);
}

bool epdTestProbe2bpp(const uint8_t *image) {
    if (s_testAwaitingObservation) return false;
    s_ready = false;
    s_powered = false;
    Serial.println("[TEST] legacy init probe: one full refresh; no power-on BUSY wait");
    return hwShow(image, true, false);
}

bool epdTestWindow2bpp(const uint8_t *image) {
    return hwShow(image, true, true, true);
}

static uint8_t hwEncodeTestLutByte(uint8_t logical) {
    static const uint8_t wireBits[8] = {4, 7, 6, 1, 0, 3, 2, 5};
    uint8_t wire = 0xFF;
    for (int bit = 0; bit < 8; bit++) {
        if (logical & (1u << bit)) wire ^= (uint8_t)(1u << wireBits[bit]);
    }
    return wire;
}

static void hwBuildTestColorLut(uint8_t *waveform, const uint8_t levels[3],
                              const uint8_t activeScans[3], uint8_t totalScans = 8) {
    // R20 short writes retain old states; fill the complete 2048-byte address cycle.
    memset(waveform, 0xFF, 2048);
    waveform[6] = hwEncodeTestLutByte(1);
    for (int lane = 0; lane < 6; lane++) {
        if (lane == 1) continue;
        bool pixelLane = lane >= 2 && lane <= 4;
        uint8_t scans = pixelLane ? activeScans[lane - 2] : totalScans;
        uint8_t state[11] = {};
        state[0] = 1;
        state[1] = lane == 0 ? 0x02 : (pixelLane ? (uint8_t)(levels[lane - 2] << 6) : 0);
        state[3] = scans;
        state[4] = totalScans - scans;
        state[6] = 1;
        size_t offset = 7 + lane * 88;
        for (size_t index = 0; index < sizeof(state); index++) {
            waveform[offset + index] = hwEncodeTestLutByte(state[index]);
        }
    }
}

static bool hwTestColorPulse2bpp(const uint8_t *actions, const uint8_t levels[3],
                               const uint8_t activeScans[3], uint8_t pll = 0x02,
                               uint8_t totalScans = 8) {
    s_testPulseExitedCleanly = false;
    if (!actions || !levels || !activeScans || s_rev != 1 || s_testAwaitingObservation) {
        Serial.println("[TEST] colorpulse blocked: A1, valid image and settled screen required");
        return false;
    }
    if (!((pll == 0x02 && totalScans == 8) ||
          (pll == 0x07 && (totalScans == 24 || totalScans == EPD_TEST_RANGE_MAX_SCANS)))) {
        Serial.println("[TEST] colorpulse blocked: unsupported timing profile");
        return false;
    }
    for (int index = 0; index < 3; index++) {
        if (levels[index] < 1 || levels[index] > 3 || activeScans[index] < 1 || activeScans[index] > totalScans) {
            Serial.println("[TEST] colorpulse blocked: levels must be 1..3 and scans within timing profile");
            return false;
        }
    }
    if (digitalRead(PIN_EPD_BUSY) == LOW) {
        Serial.println("[TEST] colorpulse blocked: BUSY is low");
        return false;
    }
    uint8_t waveform[2048];
    hwBuildTestColorLut(waveform, levels, activeScans, totalScans);
    s_ready = false;
    s_powered = false;
    if (hwEnsurePowered() != 0) {
        hwReset();
        s_ready = false;
        s_powered = false;
        return false;
    }
    hwWriteA1(actions, true);
    hwSetWindow(HW_W, 0, HW_H - 1);
    hwCmd1(0x30, pll);
    hwCmd2(0x00, 0x4B, 0xE9);
    hwCmd(0x20, waveform, sizeof(waveform));
    if (levels[0] == levels[1] && levels[1] == levels[2]) {
        Serial.printf("[TEST] color_lut bytes=%u level=%u active_scans=0/%u/%u/%u total_scans=%u PLL=%02X PSR=4BE9; factory voltage settings\n",
                      (unsigned)sizeof(waveform), levels[0], activeScans[0], activeScans[1], activeScans[2],
                      totalScans, pll);
    } else {
        Serial.printf("[TEST] color_lut bytes=%u levels=%u/%u/%u active_scans=%u/%u/%u total_scans=%u PLL=%02X PSR=4BE9; factory voltage settings\n",
                      (unsigned)sizeof(waveform), levels[0], levels[1], levels[2],
                      activeScans[0], activeScans[1], activeScans[2], totalScans, pll);
    }
    Serial.println("[TEST] code0=terminated H1; codes1/2/3=pulse then L00; hold behavior requires observation");
    s_testAwaitingObservation = true;
    s_testRefreshStartedMs = millis();
    hwCmd1(0x12, 0x00);
    bool sawBusy = false;
    bool sawRelease = false;
    // The BUSY wire is unverified; this guard bounds the experiment, not optical settling.
    unsigned long guardMs = totalScans == EPD_TEST_RANGE_MAX_SCANS ? 2000UL : 1000UL;
    while (millis() - s_testRefreshStartedMs < guardMs) {
        if (digitalRead(PIN_EPD_BUSY) == LOW) sawBusy = true;
        else if (sawBusy) sawRelease = true;
        delay(1);
    }
    bool idle = digitalRead(PIN_EPD_BUSY) == HIGH;
    if (idle) {
        hwCmd1(0x02, 0x00);
        delay(200);
    } else {
        Serial.println("[TEST] colorpulse guard expired with BUSY low; resetting controller");
    }
    bool verified = sawBusy && sawRelease && idle;
    hwReset();
    s_ready = false;
    s_powered = false;
    s_testPulseExitedCleanly = idle;
    Serial.printf("[TEST] colorpulse_guard_ms=%lu busy_verified=%d poweroff_sent=%d reset=1 awaiting_observation=1; next display reloads factory LUT\n",
                  millis() - s_testRefreshStartedMs, verified, idle);
    return verified;
}

bool epdTestColorPulse2bpp(const uint8_t *actions, uint8_t level) {
    const uint8_t levels[3] = {level, level, level};
    static const uint8_t activeScans[3] = {1, 4, 8};
    return hwTestColorPulse2bpp(actions, levels, activeScans);
}

bool epdTestColorRails2bpp(const uint8_t *actions) {
    static const uint8_t levels[3] = {2, 3, 1};
    static const uint8_t activeScans[3] = {8, 8, 8};
    return hwTestColorPulse2bpp(actions, levels, activeScans);
}

bool epdTestColorDoses2bpp(const uint8_t *actions) {
    static const uint8_t levels[3] = {3, 3, 3};
    static const uint8_t activeScans[3] = {1, 2, 3};
    return hwTestColorPulse2bpp(actions, levels, activeScans);
}

bool epdTestColorRange2bpp(const uint8_t *actions, uint8_t level,
                         const uint8_t activeScans[3]) {
    if (!activeScans) return false;
    const uint8_t levels[3] = {level, level, level};
    return hwTestColorPulse2bpp(actions, levels, activeScans, 0x07, EPD_TEST_RANGE_MAX_SCANS);
}

bool epdTestColorScale2bpp(const uint8_t *actions, const uint8_t activeScans[3]) {
    // Codes 1/2/3 select the black/yellow/red ramps, not factory pigment codes.
    static const uint8_t levels[3] = {2, 1, 2};
    return hwTestColorPulse2bpp(actions, levels, activeScans, 0x07, 24);
}

void epdTestAnimationStop() {
    if (s_testAnimationReady || s_ready || s_powered) {
        // The factory baseline can be powered before the short LUT is prepared.
        if (s_powered && digitalRead(PIN_EPD_BUSY) == HIGH) hwCmd1(0x02, 0x00);
        hwReset();
        s_ready = false;
        s_powered = false;
    }
    s_testAnimationReady = false;
    s_testAnimationHasFrame = false;
}

bool epdTestAnimationPrepare() {
    if (s_rev != 1 || !s_testHardwareSpi || digitalRead(PIN_EPD_BUSY) == LOW ||
        (s_testAwaitingObservation && millis() - s_testRefreshStartedMs < HW_BUSY_REFRESH_MS)) {
        Serial.println("[TEST] animation blocked: A1, hardware SPI and baseline guard required");
        return false;
    }
    if (hwEnsurePowered() != 0) return false;
    // Factory white uses code 1, which becomes the black action under the short LUT.
    uint8_t clearedRow[HW_ROW] = {};
    hwSetWindow(HW_W, 0, HW_H - 1);
    hwCmd(0x10, nullptr, 0);
    digitalWrite(PIN_EPD_DC, HIGH);
    hwBeginTransfer();
    for (int row = 0; row < HW_H; row++) spiWriteData(clearedRow, sizeof(clearedRow));
    hwEndTransfer();
    const uint8_t levels[3] = {1, 2, 1};
    const uint8_t activeScans[3] = {3, 6, 3};
    uint8_t waveform[2048];
    hwBuildTestColorLut(waveform, levels, activeScans, 6);
    // A short black path terminates after P3; erase changes history with P1 followed by N5.
    for (int lane = 2; lane <= 4; lane += 2) {
        size_t offset = 7 + lane * 88;
        waveform[offset + 4] = hwEncodeTestLutByte(0);
    }
    waveform[271 + 1] = hwEncodeTestLutByte(0x60);
    waveform[271 + 3] = hwEncodeTestLutByte(1);
    waveform[271 + 4] = hwEncodeTestLutByte(5);
    hwCmd1(0x30, 0x07);
    hwCmd2(0x00, 0x4B, 0xE9);
    hwCmd(0x20, waveform, sizeof(waveform));
    s_testAnimationReady = true;
    s_testAnimationHasFrame = false;
    s_testAwaitingObservation = false;
    Serial.println("[TEST] animation_lut bytes=2048 black=P3 erase=P1+N5 total_scans=6 PLL=07 PSR=4BE9 window_x=mirrored guard_ms=80 action_ram=cleared; optical BW NOT verified");
    return true;
}

bool epdTestAnimationStep2bpp(const uint8_t *actions, int xStart, int yStart,
                             int xEnd, int yEnd) {
    if (!s_testAnimationReady || !actions || s_rev != 1 || !s_testHardwareSpi ||
        xStart < 0 || xEnd >= HW_W || xStart > xEnd || (xStart % 4) != 0 ||
        ((xEnd + 1) % 4) != 0 || yStart < 0 || yEnd >= HW_H || yStart > yEnd ||
        xEnd - xStart + 1 > 64 || yEnd - yStart + 1 > 192) return false;
    if (s_testAnimationHasFrame && millis() - s_testAnimationLastFrameMs < 80UL) return false;
    if (digitalRead(PIN_EPD_BUSY) == LOW || hwEnsurePowered() != 0) {
        epdTestAnimationStop();
        Serial.println("[TEST] animation stopped: BUSY low or power-on failure");
        return false;
    }
    unsigned long started = millis();
    // R83 X runs opposite to RAM X; this panel's configured RAM width is 768.
    int encodedStart = HW_W - 1 - xEnd;
    int encodedEnd = HW_W - 1 - xStart;
    hwSetWindow(encodedEnd + 1, yStart, yEnd, encodedStart);
    hwCmd(0x10, nullptr, 0);
    digitalWrite(PIN_EPD_DC, HIGH);
    hwBeginTransfer();
    size_t rowBytes = (size_t)(xEnd - xStart + 1) / 4;
    for (int row = yStart; row <= yEnd; row++) {
        spiWriteData(actions + (size_t)row * HW_ROW + xStart / 4, rowBytes);
    }
    hwEndTransfer();
    unsigned long transferMs = millis() - started;
    hwSetWindow(encodedEnd + 1, yStart, yEnd, encodedStart);
    s_testAnimationLastFrameMs = millis();
    s_testAnimationHasFrame = true;
    s_testRefreshStartedMs = s_testAnimationLastFrameMs;
    s_testAwaitingObservation = true;
    hwCmd1(0x12, 0x00);
    bool sawBusy = false;
    bool sawRelease = false;
    // A fixed lower guard permits an authorized animation without pretending BUSY is verified.
    while (millis() - s_testRefreshStartedMs < 80UL || digitalRead(PIN_EPD_BUSY) == LOW) {
        if (millis() - s_testRefreshStartedMs >= 500UL) {
            epdTestAnimationStop();
            Serial.println("[TEST] animation stopped: short-waveform guard expired");
            return false;
        }
        if (digitalRead(PIN_EPD_BUSY) == LOW) sawBusy = true;
        else if (sawBusy) sawRelease = true;
        delay(1);
    }
    // Leave no active action in RAM for later windows to replay.
    uint8_t clearedRow[16] = {};
    hwSetWindow(encodedEnd + 1, yStart, yEnd, encodedStart);
    hwCmd(0x10, nullptr, 0);
    digitalWrite(PIN_EPD_DC, HIGH);
    hwBeginTransfer();
    for (int row = yStart; row <= yEnd; row++) spiWriteData(clearedRow, rowBytes);
    hwEndTransfer();
    Serial.printf("[TEST] animation_transfer_ms=%lu call_ms=%lu bytes=%u ram_clear_bytes=%u busy_verified=%d; optical result requires observation\n",
                  transferMs, millis() - started, (unsigned)(rowBytes * (yEnd - yStart + 1)),
                  (unsigned)(rowBytes * (yEnd - yStart + 1)),
                  sawBusy && sawRelease);
    return true;
}

void epdTestInspectRevision() {
    bool restoreHardwareSpi = s_testHardwareSpi;
    if (restoreHardwareSpi) SPI.end();
    s_testHardwareSpi = false;
    pinMode(PIN_EPD_SCK, OUTPUT);
    digitalWrite(PIN_EPD_SCK, LOW);
    uint8_t revision[2][3] = {};
    for (int attempt = 0; attempt < 2; attempt++) {
        pinMode(PIN_EPD_MOSI, OUTPUT);
        digitalWrite(PIN_EPD_DC, LOW);
        digitalWrite(PIN_EPD_CS, LOW);
        delayMicroseconds(2);
        for (int bit = 7; bit >= 0; bit--) {
            digitalWrite(PIN_EPD_MOSI, (0x70 >> bit) & 1);
            delayMicroseconds(2);
            digitalWrite(PIN_EPD_SCK, HIGH);
            delayMicroseconds(2);
            digitalWrite(PIN_EPD_SCK, LOW);
        }
        // Release SDA before the controller drives the read response.
        pinMode(PIN_EPD_MOSI, INPUT);
        digitalWrite(PIN_EPD_DC, HIGH);
        delayMicroseconds(5);
        for (int index = 0; index < 3; index++) {
            for (int bit = 0; bit < 8; bit++) {
                digitalWrite(PIN_EPD_SCK, HIGH);
                delayMicroseconds(2);
                revision[attempt][index] = (revision[attempt][index] << 1) |
                                           (digitalRead(PIN_EPD_MOSI) == HIGH);
                digitalWrite(PIN_EPD_SCK, LOW);
                delayMicroseconds(2);
            }
        }
        digitalWrite(PIN_EPD_CS, HIGH);
        delayMicroseconds(5);
    }
    pinMode(PIN_EPD_MOSI, OUTPUT);
    digitalWrite(PIN_EPD_MOSI, LOW);
    if (restoreHardwareSpi) {
        s_testHardwareSpi = SPI.begin(PIN_EPD_SCK, -1, PIN_EPD_MOSI, -1);
        if (!s_testHardwareSpi) Serial.println("[TEST] hardware SPI restore failed; software SPI selected");
    }
    bool consistent = memcmp(revision[0], revision[1], sizeof(revision[0])) == 0;
    bool datasheetMatch = consistent && revision[0][0] == 0x0E &&
                         revision[0][1] == 0x02 && revision[0][2] == 0x01;
    Serial.printf("[TEST] REV= %02X %02X %02X; repeat= %02X %02X %02X; consistent=%d JD79665AA_reference_match=%d\n",
                  revision[0][0], revision[0][1], revision[0][2],
                  revision[1][0], revision[1][1], revision[1][2], consistent, datasheetMatch);
    Serial.println("[TEST] revision read only; no reset, refresh, LUT or MTP write; all 00/FF is not a valid identity");
}

void epdTestInspectBusy() {
    int raw = digitalRead(PIN_EPD_BUSY);
    pinMode(PIN_EPD_BUSY, INPUT_PULLUP);
    delay(2);
    int pulledUp = digitalRead(PIN_EPD_BUSY);
    pinMode(PIN_EPD_BUSY, INPUT_PULLDOWN);
    delay(2);
    int pulledDown = digitalRead(PIN_EPD_BUSY);
    pinMode(PIN_EPD_BUSY, INPUT_PULLUP);
    Serial.printf("[TEST] BUSY GPIO=%d raw=%d pullup=%d pulldown=%d; pullup restored\n",
                  PIN_EPD_BUSY, raw, pulledUp, pulledDown);
}
#endif

void gpioInit() {
#if defined(EPD_REFRESH_TEST)
    // Define the idle level while testing a potentially open-drain BUSY output.
    pinMode(PIN_EPD_BUSY, INPUT_PULLUP);
#else
    pinMode(PIN_EPD_BUSY, INPUT);
#endif
    pinMode(PIN_EPD_RST, OUTPUT);
    pinMode(PIN_EPD_DC, OUTPUT);
    pinMode(PIN_EPD_CS, OUTPUT);
    pinMode(PIN_EPD_SCK, OUTPUT);
    pinMode(PIN_EPD_MOSI, OUTPUT);
    pinMode(PIN_CFG_BTN, INPUT_PULLUP);
    digitalWrite(PIN_EPD_RST, HIGH);
    digitalWrite(PIN_EPD_CS, HIGH);
    digitalWrite(PIN_EPD_DC, LOW);
    digitalWrite(PIN_EPD_SCK, LOW);
    Serial.printf("[EPD] Huawei 3.98 %dx%d pins MOSI=%d SCK=%d CS=%d DC=%d RST=%d BUSY=%d\n",
                  HW_W, HW_H, PIN_EPD_MOSI, PIN_EPD_SCK, PIN_EPD_CS,
                  PIN_EPD_DC, PIN_EPD_RST, PIN_EPD_BUSY);
}

void epdInit() {
    Serial.println("[EPD] Huawei 3.98 ready");
}

void epdPrepare() {
    Serial.println("[EPD] prepare while receiving");
    if (hwEnsurePowered() != 0) {
        s_ready = false;
        s_powered = false;
        Serial.println("[EPD] prepare failed");
    }
}

void epdInitFast() { epdInit(); }

void epdDisplay(const uint8_t *image) { hwShow(image, false); }

void epdDisplay2bpp(const uint8_t *image2bpp) { hwShow(image2bpp, true); }

void epdDisplayFast(const uint8_t *image) { epdDisplay(image); }

void epdDisplayDeepClear(const uint8_t *image) { epdDisplay(image); }

bool epdSupportsPartialRefresh() { return false; }

void epdPartialDisplay(uint8_t *data, int xStart, int yStart, int xEnd, int yEnd) {
    (void)xStart; (void)yStart; (void)xEnd; (void)yEnd;
    epdDisplay(data);
}

void epdPartialDisplayWithOld(uint8_t *data, const uint8_t *oldData,
                              int xStart, int yStart, int xEnd, int yEnd) {
    (void)oldData;
    epdPartialDisplay(data, xStart, yStart, xEnd, yEnd);
}

void epdSleep() {
    uint8_t z = 0xA5;
    hwCmd(0x07, &z, 1);
    s_ready = false;
    s_powered = false;
    delay(200);
}

#endif
