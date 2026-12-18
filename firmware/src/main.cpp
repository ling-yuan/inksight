#include "config.h"
#include "epd_driver.h"
#include "storage.h"
#include "ble_link.h"

#include <esp_sleep.h>
#include <driver/gpio.h>

uint8_t colorBuf[COLOR_BUF_LEN];

static unsigned long s_lastActivityMs = 0;

#if defined(EPD_REFRESH_TEST)
static char s_testCommand[48];
static size_t s_testCommandLength = 0;
static bool s_testCommandOverflow = false;
enum class TestDoseStage { None, BaselineSubmitted, BaselineConfirmed };
static TestDoseStage s_testDoseStage = TestDoseStage::None;
enum class TestRangeStage { None, BaselineSubmitted, Ready, BatchSubmitted, Complete, Failed };
static TestRangeStage s_testRangeStage = TestRangeStage::None;
static uint8_t s_testRangeBatch = 0;
static uint8_t s_testRangeLevel = 2;
static bool s_testRangeAuto = false;
static unsigned long s_testRangeWaitStartedMs = 0;
static bool s_testScaleMode = false;
enum class TestAnimationStage { None, Baseline, Running, Stopped, Failed, Cleaning };
static TestAnimationStage s_testAnimationStage = TestAnimationStage::None;
static unsigned long s_testAnimationWaitStartedMs = 0;
static unsigned long s_testAnimationFrameStartedMs = 0;
static unsigned long s_testAnimationLastSubmitMs = 0;
static unsigned long s_testAnimationFrames = 0;
static int s_testAnimationX = 184;
static int s_testAnimationY = 216;
static int s_testAnimationDirection = 1;
static int s_testAnimationDirectionY = 1;
static constexpr int TEST_ANIMATION_LEFT = 152;
static constexpr int TEST_ANIMATION_RIGHT = 616;
static constexpr int TEST_ANIMATION_TOP = 193;
static constexpr int TEST_ANIMATION_BOTTOM = 358;
static constexpr int TEST_ANIMATION_HALF_X = 16;
static constexpr int TEST_ANIMATION_HALF_Y = 10;
static constexpr int TEST_ANIMATION_RADIUS = 3;
static constexpr unsigned long TEST_ANIMATION_INTERVAL_MS = 100;
static constexpr uint8_t TEST_SCALE_BATCH_COUNT = 7;
static const uint8_t s_testScaleScans[3][16] = {
    {0, 2, 2, 4, 4, 6, 6, 8, 8, 10, 10, 12, 12, 16, 16, 0},
    {0, 1, 1, 2, 2, 2, 2, 3, 3, 4, 4, 5, 5, 6, 6, 0},
    {0, 2, 2, 4, 4, 6, 6, 10, 10, 14, 14, 18, 18, 24, 24, 0}
};
static const uint8_t s_testScaleShares[3][16] = {
    {0, 0, 4, 8, 12, 16, 20, 24, 28, 32, 36, 40, 44, 52, 60, 64},
    {0, 0, 2, 4, 8, 12, 16, 20, 24, 28, 32, 38, 44, 50, 56, 64},
    {0, 0, 0, 0, 0, 0, 4, 8, 12, 16, 20, 24, 28, 32, 36, 48}
};
static const uint8_t s_testScaleWhites[3][16] = {
    {0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0},
    {24, 20, 16, 12, 8, 4, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0},
    {0, 0, 0, 4, 8, 12, 16, 20, 24, 28, 32, 32, 28, 24, 20, 16}
};
static const uint8_t s_testThresholds[8][8] = {
    { 0, 48, 12, 60,  3, 51, 15, 63},
    {32, 16, 44, 28, 35, 19, 47, 31},
    { 8, 56,  4, 52, 11, 59,  7, 55},
    {40, 24, 36, 20, 43, 27, 39, 23},
    { 2, 50, 14, 62,  1, 49, 13, 61},
    {34, 18, 46, 30, 33, 17, 45, 29},
    {10, 58,  6, 54,  9, 57,  5, 53},
    {42, 26, 38, 22, 41, 25, 37, 21}
};

static void printTestStatus() {
    Serial.printf("[TEST] T24 panel=%s SPI=%s BUSY=%d awaiting_observation=%d pullup=1 active_low_assumed=1 dose_stage=%u range_stage=%u range_batch=%u range_level=%u range_auto=%d scale_mode=%d animation_stage=%u animation_frames=%lu animation_x=%d animation_y=%d direction_x=%d direction_y=%d; BLE disabled\n",
                  epdHuaweiRevName(), epdTestSpiName(), digitalRead(PIN_EPD_BUSY),
                  epdTestAwaitingObservation(), (unsigned)s_testDoseStage,
                  (unsigned)s_testRangeStage, s_testRangeBatch, s_testRangeLevel, s_testRangeAuto,
                  s_testScaleMode, (unsigned)s_testAnimationStage, s_testAnimationFrames,
                  s_testAnimationX, s_testAnimationY, s_testAnimationDirection, s_testAnimationDirectionY);
}

static void printTestHelp() {
    Serial.println("[TEST] commands: status, busy, probe, baseline, repeat, frame0, frame1, settled, panel a0, panel a1");
    Serial.println("[TEST] window experiment: window0 (LEFT), window1 (RIGHT); A1 only, existing LUT");
    Serial.println("[TEST] transport: spi soft, spi hw1 (1 MHz, mode 0, MSB first)");
    Serial.println("[TEST] palette: 4 columns x 16 blends; generated locally, spatial dithering, full refresh");
    Serial.println("[TEST] mixtures: dense 8x8 blends, columns=red/yellow ratio, rows=black/white ratio, white <=25 percent");
    Serial.println("[TEST] tones: 4 columns x 16 tones; left=Bayer, right=serpentine error diffusion; same pixel ratios");
    Serial.println("[TEST] lights: RED-WHITE,YELLOW-WHITE,RED/YELLOW-WHITE,BLACK-WHITE; white=0..100 percent");
    Serial.println("[TEST] blendchart: 6 pairs and 4 triples, 9 ratios each; labels K=black W=white Y=yellow R=red");
    Serial.println("[TEST] colorpulse n/p/w: one runtime-LUT pulse on existing top references; no dithering, 0/1/4/8 active scans");
    Serial.println("[TEST] colorpulse wref: L11 on three narrow patches in each left reference; keeps T14 patches unselected");
    Serial.println("[TEST] colorrails: L10/L11/L01, 8 scans each, equal patches inside existing pure R/Y/K/W chart cells");
    Serial.println("[TEST] dosebase: replace old chart with pure K/W/Y/R rows and 0/1/2/3 scan columns; factory refresh");
    Serial.println("[TEST] dosepulse: after dosebase and manual settled, apply L11 once; requires a fresh baseline for each test");
    Serial.println("[TEST] rangebase n/w/p: four pure-color 10x10 grids, doses 0..99; choose L10/L11/L01; default n");
    Serial.println("[TEST] rangenext: after settled, one of 33 disjoint batches at nominal 120 Hz; 0..825 ms in 8.33 ms steps");
    Serial.println("[TEST] rangeauto n/w/p: explicit unobserved run, factory baseline plus 33 batches; 45 s baseline guard and 5 s between batches");
    Serial.println("[TEST] scaleauto: 3 rows x 16 white-enriched swatches, L10/L01/L10; 7 paired batches, factory references");
    Serial.println("[TEST] rangestop: cancel remaining batches; processed between bounded pulse calls; final screen requires observation");
    Serial.println("[TEST] revision: read-only SDA response, no reset or refresh");
    Serial.println("[TEST] animation starts on boot: full white clear, then black box and oblique ray; 45 s guard after each factory frame; target interval=100 ms, not verified FPS");
    Serial.println("[TEST] animstop or GPIO9 button: stop and power off; animstart: rebuild baseline and restart");
}

static void setTestPixel(int pixelX, int pixelY, uint8_t color) {
    size_t offset = (size_t)pixelY * (W / 4) + pixelX / 4;
    int shift = 6 - 2 * (pixelX % 4);
    colorBuf[offset] = (colorBuf[offset] & ~(0x03u << shift)) | (color << shift);
}

static bool testAnimationRayPixel(int pixelX, int pixelY, int centerX, int centerY,
                                  int directionX, int directionY) {
    int vectorX = TEST_ANIMATION_HALF_X * directionX;
    int vectorY = TEST_ANIMATION_HALF_Y * directionY;
    int offsetX = pixelX - centerX;
    int offsetY = pixelY - centerY;
    int lengthSquared = vectorX * vectorX + vectorY * vectorY;
    int projection = offsetX * vectorX + offsetY * vectorY;
    if (projection > lengthSquared) {
        offsetX -= vectorX;
        offsetY -= vectorY;
    } else if (projection < -lengthSquared) {
        offsetX += vectorX;
        offsetY += vectorY;
    } else {
        int cross = offsetX * vectorY - offsetY * vectorX;
        return cross * cross <= TEST_ANIMATION_RADIUS * TEST_ANIMATION_RADIUS * lengthSquared;
    }
    return offsetX * offsetX + offsetY * offsetY <= TEST_ANIMATION_RADIUS * TEST_ANIMATION_RADIUS;
}

static void fillTestAnimationBaseline() {
    memset(colorBuf, 0x55, COLOR_BUF_LEN);
    for (int pixelY = 176; pixelY < 376; pixelY++) {
        for (int pixelX = 128; pixelX < 640; pixelX++) {
            if (pixelX < 132 || pixelX >= 636 || pixelY < 180 || pixelY >= 372) {
                setTestPixel(pixelX, pixelY, 0);
            }
        }
    }
    for (int pixelY = s_testAnimationY - TEST_ANIMATION_HALF_Y - TEST_ANIMATION_RADIUS;
         pixelY <= s_testAnimationY + TEST_ANIMATION_HALF_Y + TEST_ANIMATION_RADIUS; pixelY++) {
        for (int pixelX = s_testAnimationX - TEST_ANIMATION_HALF_X - TEST_ANIMATION_RADIUS;
             pixelX <= s_testAnimationX + TEST_ANIMATION_HALF_X + TEST_ANIMATION_RADIUS; pixelX++) {
            if (testAnimationRayPixel(pixelX, pixelY, s_testAnimationX, s_testAnimationY,
                                      s_testAnimationDirection, s_testAnimationDirectionY)) {
                setTestPixel(pixelX, pixelY, 0);
            }
        }
    }
}

static void stopTestAnimation(bool failed = false) {
    epdTestAnimationStop();
    s_testAnimationStage = failed ? TestAnimationStage::Failed : TestAnimationStage::Stopped;
    Serial.printf("[TEST] animation stopped frames=%lu failed=%d; optical result requires observation\n",
                  s_testAnimationFrames, failed);
}

static void startTestAnimation() {
    epdTestAnimationStop();
    s_testRangeAuto = false;
    s_testRangeStage = TestRangeStage::None;
    s_testRangeBatch = 0;
    s_testScaleMode = false;
    s_testDoseStage = TestDoseStage::None;
    s_testAnimationFrames = 0;
    s_testAnimationX = 184;
    s_testAnimationY = 216;
    s_testAnimationDirection = 1;
    s_testAnimationDirectionY = 1;
    s_testAnimationStage = TestAnimationStage::Failed;
    if (epdGetHuaweiRev() != 1 || epdTestAwaitingObservation() ||
        !epdTestSetHardwareSpi(true)) {
        Serial.println("[TEST] animation start blocked: A1 and no pending observation required");
        return;
    }
    memset(colorBuf, 0x55, COLOR_BUF_LEN);
    bool ok = epdTestDisplay2bpp(colorBuf, true);
    if (!(ok || epdTestAwaitingObservation())) {
        stopTestAnimation(true);
        return;
    }
    s_testAnimationStage = TestAnimationStage::Cleaning;
    s_testAnimationWaitStartedMs = millis();
    Serial.println("[TEST] animation full-white clear submitted; factory full screen; guard_ms=45000; unobserved continuation authorized");
}

static void pollTestAnimation() {
    bool active = s_testAnimationStage == TestAnimationStage::Cleaning ||
                  s_testAnimationStage == TestAnimationStage::Baseline ||
                  s_testAnimationStage == TestAnimationStage::Running;
    if (!active) return;
    if (digitalRead(PIN_CFG_BTN) == LOW) {
        stopTestAnimation();
        return;
    }
    if (s_testAnimationStage == TestAnimationStage::Cleaning) {
        if (millis() - s_testAnimationWaitStartedMs < 45000UL) return;
        if (!epdTestContinueUnobserved(true)) {
            stopTestAnimation(true);
            return;
        }
        epdTestAnimationStop();
        fillTestAnimationBaseline();
        bool ok = epdTestDisplay2bpp(colorBuf, true);
        if (!(ok || epdTestAwaitingObservation())) {
            stopTestAnimation(true);
            return;
        }
        s_testAnimationStage = TestAnimationStage::Baseline;
        s_testAnimationWaitStartedMs = millis();
        Serial.println("[TEST] animation baseline submitted; after full-white clear; guard_ms=45000; unobserved continuation authorized");
        return;
    }
    if (s_testAnimationStage == TestAnimationStage::Baseline) {
        if (millis() - s_testAnimationWaitStartedMs < 45000UL) return;
        if (!epdTestAnimationPrepare()) {
            stopTestAnimation(true);
            return;
        }
        s_testAnimationStage = TestAnimationStage::Running;
        s_testAnimationFrameStartedMs = millis() - TEST_ANIMATION_INTERVAL_MS;
        s_testAnimationLastSubmitMs = millis();
        Serial.println("[TEST] animation running; target_submit_hz=10 interval_ms=100; differential pixels, no per-frame optical confirmation");
    }
    if (millis() - s_testAnimationFrameStartedMs < TEST_ANIMATION_INTERVAL_MS) return;
    int directionX = s_testAnimationDirection;
    int directionY = s_testAnimationDirectionY;
    int nextX = s_testAnimationX + directionX * TEST_ANIMATION_HALF_X;
    int nextY = s_testAnimationY + directionY * TEST_ANIMATION_HALF_Y;
    if (nextX > TEST_ANIMATION_RIGHT) {
        nextX = 2 * TEST_ANIMATION_RIGHT - nextX;
        directionX = -1;
    } else if (nextX < TEST_ANIMATION_LEFT) {
        nextX = 2 * TEST_ANIMATION_LEFT - nextX;
        directionX = 1;
    }
    if (nextY > TEST_ANIMATION_BOTTOM) {
        nextY = 2 * TEST_ANIMATION_BOTTOM - nextY;
        directionY = -1;
    } else if (nextY < TEST_ANIMATION_TOP) {
        nextY = 2 * TEST_ANIMATION_TOP - nextY;
        directionY = 1;
    }
    int left = ((nextX < s_testAnimationX ? nextX : s_testAnimationX) - TEST_ANIMATION_HALF_X - TEST_ANIMATION_RADIUS) & ~3;
    int right = ((nextX > s_testAnimationX ? nextX : s_testAnimationX) + TEST_ANIMATION_HALF_X + TEST_ANIMATION_RADIUS) | 3;
    int top = (nextY < s_testAnimationY ? nextY : s_testAnimationY) - TEST_ANIMATION_HALF_Y - TEST_ANIMATION_RADIUS;
    int bottom = (nextY > s_testAnimationY ? nextY : s_testAnimationY) + TEST_ANIMATION_HALF_Y + TEST_ANIMATION_RADIUS;
    for (int pixelY = top; pixelY <= bottom; pixelY++) {
        for (int pixelX = left; pixelX <= right; pixelX++) {
            bool newRay = testAnimationRayPixel(pixelX, pixelY, nextX, nextY, directionX, directionY);
            bool oldRay = testAnimationRayPixel(pixelX, pixelY, s_testAnimationX, s_testAnimationY,
                                                s_testAnimationDirection, s_testAnimationDirectionY);
            uint8_t action = newRay == oldRay ? 0 : (newRay ? 1 : 2);
            setTestPixel(pixelX, pixelY, action);
        }
    }
    unsigned long started = millis();
    unsigned long interval = started - s_testAnimationFrameStartedMs;
    unsigned long submitInterval = s_testAnimationFrames ? started - s_testAnimationLastSubmitMs : 0;
    s_testAnimationLastSubmitMs = started;
    // Keep a fixed cadence; a long driver call starts a new schedule without a catch-up burst.
    if (interval < 2 * TEST_ANIMATION_INTERVAL_MS) s_testAnimationFrameStartedMs += TEST_ANIMATION_INTERVAL_MS;
    else s_testAnimationFrameStartedMs = started;
    if (!epdTestAnimationStep2bpp(colorBuf, left, top, right, bottom)) {
        stopTestAnimation(true);
        return;
    }
    s_testAnimationX = nextX;
    s_testAnimationY = nextY;
    s_testAnimationDirection = directionX;
    s_testAnimationDirectionY = directionY;
    s_testAnimationFrames++;
    Serial.printf("[TEST] animation_frame=%lu x=%d y=%d direction_x=%d direction_y=%d submit_interval_ms=%lu; not optical FPS\n",
                  s_testAnimationFrames, s_testAnimationX, s_testAnimationY,
                  s_testAnimationDirection, s_testAnimationDirectionY, submitInterval);
}

static void showTestPalette() {
    static const uint8_t colorPairs[4][2] = {{3, 1}, {2, 1}, {0, 1}, {3, 2}};
    const int cellWidth = (W - 32 - 3 * 8) / 4;
    const int cellHeight = (H - 32 - 15 * 4) / 16;
    memset(colorBuf, 0x55, COLOR_BUF_LEN);
    // Bayer coverage changes the pixel ratio; each physical pixel remains one of four colors.
    for (int column = 0; column < 4; column++) {
        int left = 16 + column * (cellWidth + 8);
        for (int level = 0; level < 16; level++) {
            int top = 16 + level * (cellHeight + 4);
            int coverage = (level * 64 + 7) / 15;
            for (int row = 0; row < cellHeight; row++) {
                for (int position = 0; position < cellWidth; position++) {
                    uint8_t color = colorPairs[column][s_testThresholds[row % 8][position % 8] < coverage];
                    setTestPixel(left + position, top + row, color);
                }
            }
        }
    }
    Serial.println("[TEST] palette columns=RED-WHITE,YELLOW-WHITE,BLACK-WHITE,RED-YELLOW; top=first color, bottom=second color");
    Serial.println("[TEST] 64 generated swatches; spatial blends, not 64 single-pixel states or fast refresh");
    unsigned long started = millis();
    bool ok = epdTestDisplay2bpp(colorBuf, false);
    Serial.printf("[TEST] palette_total_ms=%lu busy_verified=%d awaiting_observation=%d\n",
                  millis() - started, ok, epdTestAwaitingObservation());
}

static void showTestMixtures() {
    static const uint8_t redShares[8] = {64, 56, 48, 40, 32, 24, 8, 0};
    static const uint8_t blackWhite[8][2] = {
        {0, 0}, {0, 8}, {0, 16}, {8, 0},
        {8, 8}, {8, 16}, {16, 0}, {16, 16}
    };
    const int cellWidth = ((W - 32 - 7 * 8) / 8 / 8) * 8;
    const int cellHeight = ((H - 80 - 7 * 8) / 8 / 8) * 8;
    const int firstX = (W - (8 * cellWidth + 7 * 8)) / 2;
    memset(colorBuf, 0x55, COLOR_BUF_LEN);
    // Separate pigment balance from black/white coverage; whole tiles keep exact counts.
    for (int column = 0; column < 8; column++) {
        int left = firstX + column * (cellWidth + 8);
        for (int level = 0; level < 8; level++) {
            uint8_t weights[4] = {blackWhite[level][0], blackWhite[level][1], 0, 0};
            int pigments = 64 - weights[0] - weights[1];
            weights[3] = (pigments * redShares[column] + 32) / 64;
            weights[2] = pigments - weights[3];
            int top = 72 + level * (cellHeight + 8);
            for (int row = 0; row < cellHeight; row++) {
                for (int position = 0; position < cellWidth; position++) {
                    int rank = s_testThresholds[row % 8][position % 8];
                    uint8_t color = 0;
                    int cumulative = weights[0];
                    while (color < 3 && rank >= cumulative) cumulative += weights[++color];
                    setTestPixel(left + position, top + row, color);
                }
            }
            Serial.printf("[TEST] mix column=%d row=%d K/W/Y/R=%u/%u/%u/%u of 64\n",
                          column + 1, level + 1, weights[0], weights[1], weights[2], weights[3]);
        }
    }
    static const uint8_t references[4] = {0, 1, 2, 3};
    for (int index = 0; index < 4; index++) {
        int left = 16 + index * (W / 4);
        for (int row = 16; row < 48; row++) {
            for (int position = 0; position < W / 4 - 32; position++) {
                setTestPixel(left + position, row, references[index]);
            }
        }
    }
    Serial.println("[TEST] mixtures columns red:yellow=64:0,56:8,48:16,40:24,32:32,24:40,8:56,0:64; top references=K,W,Y,R");
    Serial.println("[TEST] rows K/W=0/0,0/8,0/16,8/0,8/8,8/16,16/0,16/16 of 64; remaining pixels are red/yellow");
    unsigned long started = millis();
    bool ok = epdTestDisplay2bpp(colorBuf, false);
    Serial.printf("[TEST] mixtures_total_ms=%lu busy_verified=%d awaiting_observation=%d\n",
                  millis() - started, ok, epdTestAwaitingObservation());
}

static void drawTestDiffusedSwatch(int left, int top, int width, int height,
                                  const uint8_t weights[4], const uint8_t *outputCodes = nullptr) {
    // Diffuse coverage error, not uncalibrated RGB; only two error rows are needed.
    float errors[2][W / 8 + 2][4] = {};
    for (int row = 0; row < height; row++) {
        int current = row % 2;
        int next = 1 - current;
        memset(errors[next], 0, sizeof(errors[next]));
        int direction = row % 2 == 0 ? 1 : -1;
        for (int step = 0; step < width; step++) {
            int position = direction == 1 ? step : width - 1 - step;
            float adjusted[4];
            uint8_t selected = 0;
            for (int color = 0; color < 4; color++) {
                adjusted[color] = weights[color] / 64.0f + errors[current][position + 1][color];
                if (adjusted[color] > adjusted[selected]) selected = color;
            }
            setTestPixel(left + position, top + row, outputCodes ? outputCodes[selected] : selected);
            for (int color = 0; color < 4; color++) {
                float residual = adjusted[color] - (color == selected ? 1.0f : 0.0f);
                errors[current][position + 1 + direction][color] += residual * (7.0f / 16.0f);
                errors[next][position + 1 - direction][color] += residual * (3.0f / 16.0f);
                errors[next][position + 1][color] += residual * (5.0f / 16.0f);
                errors[next][position + 1 + direction][color] += residual * (1.0f / 16.0f);
            }
        }
    }
}

static void showTestTones(bool light = false) {
    const int cellWidth = ((W - 32 - 3 * 8) / 4 / 8) * 8;
    const int sampleWidth = ((cellWidth - 8) / 2 / 8) * 8;
    const int cellHeight = ((H - 88 - 15 * 4) / 16 / 8) * 8;
    const int firstX = (W - (4 * cellWidth + 3 * 8)) / 2;
    memset(colorBuf, 0x55, COLOR_BUF_LEN);
    for (int column = 0; column < 4; column++) {
        int left = firstX + column * (cellWidth + 8);
        for (int level = 0; level < 16; level++) {
            uint8_t weights[4] = {};
            int coverage = (level * 64 + 7) / 15;
            if (light) {
                weights[1] = coverage;
                int pigment = 64 - coverage;
                if (column == 0) {
                    weights[3] = pigment;
                } else if (column == 1) {
                    weights[2] = pigment;
                } else if (column == 2) {
                    weights[3] = (pigment + 1) / 2;
                    weights[2] = pigment - weights[3];
                } else {
                    weights[0] = pigment;
                }
            } else if (column == 0) {
                weights[2] = coverage;
                weights[3] = 64 - coverage;
            } else if (column == 1) {
                weights[0] = coverage;
                weights[2] = 64 - coverage;
            } else if (column == 2) {
                if (level <= 7) {
                    weights[3] = (level * 64 + 3) / 7;
                    weights[0] = 64 - weights[3];
                } else {
                    weights[1] = ((level - 7) * 64 + 4) / 8;
                    weights[3] = 64 - weights[1];
                }
            } else {
                weights[1] = coverage;
                weights[0] = 64 - coverage;
            }
            int top = 72 + level * (cellHeight + 4);
            for (int row = 0; row < cellHeight; row++) {
                for (int position = 0; position < sampleWidth; position++) {
                    int rank = s_testThresholds[row % 8][position % 8];
                    uint8_t color = 0;
                    int cumulative = weights[0];
                    while (color < 3 && rank >= cumulative) cumulative += weights[++color];
                    setTestPixel(left + position, top + row, color);
                }
            }
            drawTestDiffusedSwatch(left + cellWidth - sampleWidth, top,
                                  sampleWidth, cellHeight, weights);
            Serial.printf("[TEST] tone column=%d row=%d K/W/Y/R=%u/%u/%u/%u of 64; left=Bayer right=diffusion\n",
                          column + 1, level + 1, weights[0], weights[1], weights[2], weights[3]);
        }
    }
    for (int color = 0; color < 4; color++) {
        int left = 16 + color * (W / 4);
        for (int row = 16; row < 48; row++) {
            for (int position = 0; position < W / 4 - 32; position++) {
                setTestPixel(left + position, row, color);
            }
        }
    }
    if (light) {
        Serial.println("[TEST] lights columns=RED-WHITE,YELLOW-WHITE,RED/YELLOW-WHITE,BLACK-WHITE; white=0..100 percent; top references=K,W,Y,R");
    } else {
        Serial.println("[TEST] tones columns=RED-YELLOW,YELLOW-BLACK,BLACK-RED-WHITE,BLACK-WHITE; top references=K,W,Y,R");
    }
    Serial.println("[TEST] spatial blends only; no new pigment, single-pixel state or waveform");
    unsigned long started = millis();
    bool ok = epdTestDisplay2bpp(colorBuf, false);
    Serial.printf("[TEST] %s_total_ms=%lu busy_verified=%d awaiting_observation=%d\n",
                  light ? "lights" : "tones", millis() - started, ok, epdTestAwaitingObservation());
}

static void drawTestChartLabel(int left, int top, const char *text, int scale = 1) {
    static const char characters[] = "0123456789:KWYR";
    static const uint8_t glyphs[][5] = {
        {7, 5, 5, 5, 7}, {2, 6, 2, 2, 7}, {7, 1, 7, 4, 7},
        {7, 1, 7, 1, 7}, {5, 5, 7, 1, 1}, {7, 4, 7, 1, 7},
        {7, 4, 7, 5, 7}, {7, 1, 2, 2, 2}, {7, 5, 7, 5, 7},
        {7, 5, 7, 1, 7}, {0, 2, 0, 2, 0}, {5, 5, 6, 5, 5},
        {5, 5, 7, 7, 5}, {5, 5, 2, 2, 2}, {6, 5, 6, 5, 5}
    };
    for (int index = 0; text[index] != '\0'; index++) {
        const char *found = strchr(characters, text[index]);
        if (!found) continue;
        const uint8_t *glyph = glyphs[found - characters];
        for (int row = 0; row < 5; row++) {
            for (int column = 0; column < 3; column++) {
                if ((glyph[row] & (4 >> column)) == 0) continue;
                for (int offsetY = 0; offsetY < scale; offsetY++) {
                    for (int offsetX = 0; offsetX < scale; offsetX++) {
                        setTestPixel(left + (index * 4 + column) * scale + offsetX,
                                     top + row * scale + offsetY, 0);
                    }
                }
            }
        }
    }
}

static void showTestBlendChart() {
    static const uint8_t combinations[10][3] = {
        {3, 1, 4}, {2, 1, 4}, {0, 1, 4},
        {3, 2, 4}, {3, 0, 4}, {2, 0, 4},
        {3, 2, 1}, {3, 0, 1}, {2, 0, 1}, {3, 2, 0}
    };
    static const uint8_t tripleRatios[9][3] = {
        {6, 1, 1}, {1, 6, 1}, {1, 1, 6},
        {4, 2, 2}, {2, 4, 2}, {2, 2, 4},
        {3, 3, 2}, {3, 2, 3}, {2, 3, 3}
    };
    static const char colorNames[] = "KWYR";
    memset(colorBuf, 0x55, COLOR_BUF_LEN);
    for (int row = 0; row < 10; row++) {
        bool triple = row >= 6;
        int top = 72 + row * 44;
        char label[12];
        if (triple) {
            snprintf(label, sizeof(label), "%c:%c:%c", colorNames[combinations[row][0]],
                     colorNames[combinations[row][1]], colorNames[combinations[row][2]]);
        } else {
            snprintf(label, sizeof(label), "%c:%c", colorNames[combinations[row][0]],
                     colorNames[combinations[row][1]]);
        }
        drawTestChartLabel(16, top + 10, label, 2);
        for (int column = 0; column < 9; column++) {
            uint8_t ratio[3] = {(uint8_t)(8 - column), (uint8_t)column, 0};
            if (triple) memcpy(ratio, tripleRatios[column], sizeof(ratio));
            uint8_t weights[4] = {};
            for (int component = 0; component < (triple ? 3 : 2); component++) {
                weights[combinations[row][component]] = ratio[component] * 8;
            }
            int left = 96 + column * 72;
            // Whole 8x8 tiles make the labelled proportions exact, including three-color blends.
            for (int pixelY = 0; pixelY < 32; pixelY++) {
                for (int pixelX = 0; pixelX < 64; pixelX++) {
                    int rank = s_testThresholds[pixelY % 8][pixelX % 8];
                    uint8_t color = 0;
                    int cumulative = weights[0];
                    while (color < 3 && rank >= cumulative) cumulative += weights[++color];
                    setTestPixel(left + pixelX, top + pixelY, color);
                }
            }
            if (triple) {
                snprintf(label, sizeof(label), "%u:%u:%u", ratio[0], ratio[1], ratio[2]);
            } else {
                snprintf(label, sizeof(label), "%u:%u", ratio[0], ratio[1]);
            }
            drawTestChartLabel(left + (64 - ((int)strlen(label) * 4 - 1)) / 2, top + 35, label);
            Serial.printf("[TEST] blend row=%d column=%d components=%d ratio=%s K/W/Y/R=%u/%u/%u/%u of 64\n",
                          row + 1, column + 1, triple ? 3 : 2, label,
                          weights[0], weights[1], weights[2], weights[3]);
        }
    }
    for (int color = 0; color < 4; color++) {
        int left = 16 + color * (W / 4);
        for (int pixelY = 16; pixelY < 48; pixelY++) {
            for (int pixelX = 0; pixelX < W / 4 - 32; pixelX++) {
                setTestPixel(left + pixelX, pixelY, color);
            }
        }
        char label[2] = {colorNames[color], '\0'};
        drawTestChartLabel(left + 76, 52, label, 2);
    }
    Serial.println("[TEST] blendchart rows=R:W,Y:W,K:W,R:Y,R:K,Y:K,R:Y:W,R:K:W,Y:K:W,R:Y:K; Bayer, one full refresh");
    unsigned long started = millis();
    bool ok = epdTestDisplay2bpp(colorBuf, false);
    Serial.printf("[TEST] blendchart_total_ms=%lu busy_verified=%d awaiting_observation=%d\n",
                  millis() - started, ok, epdTestAwaitingObservation());
}

static void showTestColorPulse(uint8_t level, bool reference = false) {
    memset(colorBuf, 0x00, COLOR_BUF_LEN);
    int patchWidth = reference ? 8 : 32;
    for (int color = 0; color < 4; color++) {
        for (int dose = 1; dose <= 3; dose++) {
            int left = 16 + color * (W / 4) + (reference ? dose * 12 - 4 : dose * 40 + 4);
            for (int pixelY = 20; pixelY < 44; pixelY++) {
                for (int pixelX = left; pixelX < left + patchWidth; pixelX++) {
                    setTestPixel(pixelX, pixelY, (uint8_t)dose);
                }
            }
        }
    }
    Serial.println("[TEST] colorpulse requires existing T13 top K/W/Y/R references; 12 uniform patches, no baseline refresh");
    if (reference) {
        Serial.println("[TEST] left reference offsets=8/20/32 width=8 height=24 scans=1/4/8; T14 patches unselected");
        Serial.println("[TEST] previous reference experienced common signals; new area differs; qualitative probe, not calibration");
    } else {
        Serial.println("[TEST] each reference left-to-right: untouched, 1 scan, 4 scans, 8 scans; values are NOT opacity percentages");
    }
    unsigned long started = millis();
    bool ok = epdTestColorPulse2bpp(colorBuf, level);
    Serial.printf("[TEST] colorpulse_total_ms=%lu busy_verified=%d awaiting_observation=%d\n",
                  millis() - started, ok, epdTestAwaitingObservation());
}

static void showTestColorRails() {
    static const uint8_t sampleRows[4] = {0, 1, 2, 0};
    static const uint8_t sampleColumns[4] = {0, 0, 0, 8};
    memset(colorBuf, 0x00, COLOR_BUF_LEN);
    for (int sample = 0; sample < 4; sample++) {
        int top = 72 + sampleRows[sample] * 44 + 4;
        for (int rail = 0; rail < 3; rail++) {
            int left = 96 + sampleColumns[sample] * 72 + 4 + rail * 20;
            for (int pixelY = top; pixelY < top + 24; pixelY++) {
                for (int pixelX = left; pixelX < left + 16; pixelX++) {
                    setTestPixel(pixelX, pixelY, (uint8_t)(rail + 1));
                }
            }
            Serial.printf("[TEST] railpatch sample=%d action=%d x=%d y=%d width=16 height=24\n",
                          sample + 1, rail + 1, left, top);
        }
    }
    Serial.println("[TEST] colorrails samples=R/Y/K/W; chart cells row:column=1:1,2:1,3:1,1:9");
    Serial.println("[TEST] each cell left-to-right=L10/L11/L01, 8 scans each; original borders and top T14/T15 patches unselected");
    Serial.println("[TEST] existing T13 chart required; uniform action codes, no baseline refresh or dithering");
    unsigned long started = millis();
    bool ok = epdTestColorRails2bpp(colorBuf);
    Serial.printf("[TEST] colorrails_total_ms=%lu busy_verified=%d awaiting_observation=%d\n",
                  millis() - started, ok, epdTestAwaitingObservation());
}

static void fillTestDoseChart(bool actions) {
    static const char colorNames[] = "KWYR";
    const int cellWidth = 144;
    const int cellHeight = 88;
    memset(colorBuf, actions ? 0x00 : 0x55, COLOR_BUF_LEN);
    for (int color = 0; color < 4; color++) {
        int top = 68 + color * 116;
        if (!actions) {
            char label[2] = {colorNames[color], '\0'};
            drawTestChartLabel(28, top + 34, label, 4);
        }
        for (int dose = 0; dose < 4; dose++) {
            int left = 88 + dose * 168;
            if (!actions) {
                for (int pixelY = top - 1; pixelY <= top + cellHeight; pixelY++) {
                    for (int pixelX = left - 1; pixelX <= left + cellWidth; pixelX++) {
                        setTestPixel(pixelX, pixelY, 0);
                    }
                }
                if (color == 0) {
                    char label[2] = {(char)('0' + dose), '\0'};
                    drawTestChartLabel(left + 66, 26, label, 4);
                }
            }
            uint8_t value = (uint8_t)(actions ? dose : color);
            for (int pixelY = top; pixelY < top + cellHeight; pixelY++) {
                for (int pixelX = left; pixelX < left + cellWidth; pixelX++) {
                    setTestPixel(pixelX, pixelY, value);
                }
            }
        }
    }
}

static void showTestDoses(bool pulse) {
    if (epdGetHuaweiRev() != 1) {
        Serial.println("[TEST] doses blocked: A1 required");
        return;
    }
    if (pulse && s_testDoseStage != TestDoseStage::BaselineConfirmed) {
        Serial.println("[TEST] doses blocked: dosebase and manual settled required; no cumulative retry");
        return;
    }
    s_testDoseStage = TestDoseStage::None;
    fillTestDoseChart(pulse);
    Serial.println("[TEST] doses rows=K/W/Y/R columns=0/1/2/3; cells=144x88 x=88/256/424/592 y=68/184/300/416");
    Serial.println(pulse
        ? "[TEST] doses L11 active_scans=0/1/2/3; code0 unselected, no dithering; scans are not opacity"
        : "[TEST] doses factory baseline only; confirm all four pure rows are stable before settled and dosepulse");
    unsigned long started = millis();
    bool ok = pulse ? epdTestColorDoses2bpp(colorBuf) : epdTestDisplay2bpp(colorBuf, true);
    if (!pulse && (ok || epdTestAwaitingObservation())) {
        s_testDoseStage = TestDoseStage::BaselineSubmitted;
    }
    Serial.printf("[TEST] dose%s_total_ms=%lu busy_verified=%d awaiting_observation=%d dose_stage=%u\n",
                  pulse ? "pulse" : "base", millis() - started, ok,
                  epdTestAwaitingObservation(), (unsigned)s_testDoseStage);
}

static void fillTestRangeChart(bool actions, uint8_t batch) {
    static const char colorNames[] = "KWYR";
    const int cellWidth = 30;
    const int cellHeight = 12;
    int firstDose = 1 + batch * 3;
    memset(colorBuf, actions ? 0x00 : 0x55, COLOR_BUF_LEN);
    for (int color = 0; color < 4; color++) {
        int originX = (color % 2) * (W / 2);
        int originY = (color / 2) * (H / 2);
        if (!actions) {
            char label[2] = {colorNames[color], '\0'};
            drawTestChartLabel(originX + 16, originY + 6, label, 3);
        }
        for (int dose = 0; dose <= EPD_TEST_RANGE_MAX_SCANS; dose++) {
            int left = originX + 16 + (dose % 10) * 35;
            int top = originY + 26 + (dose / 10) * 25;
            if (actions && (dose < firstDose || dose >= firstDose + 3)) continue;
            if (!actions) {
                for (int pixelY = top - 1; pixelY <= top + cellHeight; pixelY++) {
                    for (int pixelX = left - 1; pixelX <= left + cellWidth; pixelX++) {
                        setTestPixel(pixelX, pixelY, 0);
                    }
                }
                char label[3];
                snprintf(label, sizeof(label), "%d", dose);
                int labelWidth = dose < 10 ? 6 : 14;
                drawTestChartLabel(left + (cellWidth - labelWidth) / 2, top + 14, label, 2);
            }
            uint8_t value = (uint8_t)(actions ? dose - firstDose + 1 : color);
            for (int pixelY = top; pixelY < top + cellHeight; pixelY++) {
                for (int pixelX = left; pixelX < left + cellWidth; pixelX++) {
                    setTestPixel(pixelX, pixelY, value);
                }
            }
        }
    }
}

static void showTestRangeBase(uint8_t level) {
    s_testRangeStage = TestRangeStage::None;
    s_testRangeBatch = 0;
    s_testScaleMode = false;
    if (epdGetHuaweiRev() != 1 || level < 1 || level > 3) {
        Serial.println("[TEST] range blocked: A1 and level 1..3 required");
        return;
    }
    s_testRangeLevel = level;
    fillTestRangeChart(false, 0);
    Serial.println("[TEST] range quadrants=K/W/Y/R; each grid row-major doses=0..99 cells=30x12; factory baseline only");
    Serial.printf("[TEST] range level=%u nominal_hz=120 step_us=8333.333 max_ms=825 batches=33; not calibrated colors or full pigment range\n",
                  level);
    unsigned long started = millis();
    bool ok = epdTestDisplay2bpp(colorBuf, true);
    s_testRangeStage = (ok || epdTestAwaitingObservation())
        ? TestRangeStage::BaselineSubmitted : TestRangeStage::Failed;
    Serial.printf("[TEST] rangebase_total_ms=%lu busy_verified=%d awaiting_observation=%d range_stage=%u\n",
                  millis() - started, ok, epdTestAwaitingObservation(), (unsigned)s_testRangeStage);
}

static void showTestRangeNext() {
    if (epdGetHuaweiRev() != 1 || s_testRangeStage != TestRangeStage::Ready ||
        s_testRangeBatch >= EPD_TEST_RANGE_BATCH_COUNT || epdTestAwaitingObservation()) {
        Serial.println("[TEST] range blocked: fresh rangebase and manual settled required; no repeated batch");
        return;
    }
    uint8_t batch = s_testRangeBatch;
    uint8_t firstDose = 1 + batch * 3;
    const uint8_t activeScans[3] = {firstDose, (uint8_t)(firstDose + 1), (uint8_t)(firstDose + 2)};
    fillTestRangeChart(true, batch);
    s_testRangeStage = TestRangeStage::Failed;
    s_testRangeBatch++;
    Serial.printf("[TEST] range batch=%u/33 level=%u scans=%u/%u/%u nominal_hz=120; each selected cell driven once\n",
                  batch + 1, s_testRangeLevel, activeScans[0], activeScans[1], activeScans[2]);
    Serial.println("[TEST] range other cells use terminated H1; common signals and batch order still affect optical history");
    unsigned long started = millis();
    bool ok = epdTestColorRange2bpp(colorBuf, s_testRangeLevel, activeScans);
    if ((ok || epdTestAwaitingObservation()) && epdTestPulseExitedCleanly()) {
        s_testRangeStage = TestRangeStage::BatchSubmitted;
    }
    Serial.printf("[TEST] rangebatch_total_ms=%lu busy_verified=%d awaiting_observation=%d range_stage=%u range_batch=%u\n",
                  millis() - started, ok, epdTestAwaitingObservation(),
                  (unsigned)s_testRangeStage, s_testRangeBatch);
}

static void startTestRangeAuto(uint8_t level) {
    showTestRangeBase(level);
    if (s_testRangeStage != TestRangeStage::BaselineSubmitted) {
        Serial.println("[TEST] rangeauto stopped: baseline submission failed");
        return;
    }
    s_testRangeAuto = true;
    s_testRangeWaitStartedMs = millis();
    Serial.println("[TEST] rangeauto started: 33 batches, baseline_guard_ms=45000 interbatch_idle_ms=5000; optical stability NOT observed");
    printTestStatus();
}

static void fillTestScaleChart(bool actions, uint8_t column) {
    static const uint8_t primaryColors[3] = {0, 2, 3};
    static const uint8_t secondaryColors[3] = {1, 0, 2};
    static const char colorNames[] = "KYR";
    memset(colorBuf, actions ? 0x00 : 0x55, COLOR_BUF_LEN);
    if (!actions) {
        for (int color = 0; color < 4; color++) {
            for (int pixelY = 12; pixelY < 36; pixelY++) {
                for (int pixelX = 56 + color * 176; pixelX < 216 + color * 176; pixelX++) {
                    setTestPixel(pixelX, pixelY, color);
                }
            }
        }
    }
    for (int ramp = 0; ramp < 3; ramp++) {
        int top = 60 + ramp * 160;
        if (!actions) {
            char label[2] = {colorNames[ramp], '\0'};
            drawTestChartLabel(16, top + 34, label, 4);
        }
        for (int swatch = 0; swatch < 16; swatch++) {
            if (actions && ((swatch != column && swatch != column + 1) ||
                            s_testScaleScans[ramp][swatch] == 0)) continue;
            int left = 56 + swatch * 44;
            uint8_t weights[4] = {};
            uint8_t share = s_testScaleShares[ramp][swatch];
            uint8_t white = s_testScaleWhites[ramp][swatch];
            weights[primaryColors[ramp]] = 64 - share - white;
            weights[secondaryColors[ramp]] = share;
            weights[1] += white;
            uint8_t outputCodes[4] = {};
            outputCodes[primaryColors[ramp]] = ramp + 1;
            // Reuse the same diffusion decisions; leave secondary pixels unselected during pulses.
            drawTestDiffusedSwatch(left, top, 40, 88, weights, actions ? outputCodes : nullptr);
            if (!actions) {
                char label[3];
                snprintf(label, sizeof(label), "%d", swatch);
                int labelWidth = swatch < 10 ? 6 : 14;
                drawTestChartLabel(left + (40 - labelWidth) / 2, top + 94, label, 2);
            }
        }
    }
}

static void startTestScaleAuto() {
    s_testRangeStage = TestRangeStage::None;
    s_testRangeBatch = 0;
    s_testScaleMode = true;
    if (epdGetHuaweiRev() != 1) {
        s_testRangeStage = TestRangeStage::Failed;
        Serial.println("[TEST] scaleauto stopped: A1 required");
        return;
    }
    fillTestScaleChart(false, 0);
    unsigned long started = millis();
    bool ok = epdTestDisplay2bpp(colorBuf, true);
    s_testRangeStage = (ok || epdTestAwaitingObservation())
        ? TestRangeStage::BaselineSubmitted : TestRangeStage::Failed;
    Serial.printf("[TEST] scalebase_total_ms=%lu busy_verified=%d awaiting_observation=%d range_stage=%u\n",
                  millis() - started, ok, epdTestAwaitingObservation(), (unsigned)s_testRangeStage);
    if (s_testRangeStage != TestRangeStage::BaselineSubmitted) {
        Serial.println("[TEST] scaleauto stopped: baseline submission failed");
        return;
    }
    s_testRangeAuto = true;
    s_testRangeWaitStartedMs = millis();
    Serial.println("[TEST] scaleauto started: 48 swatches, 7 paired batches, white-enriched levels=2/1/2 total_scans=24 PLL=07; baseline_guard_ms=45000 interbatch_idle_ms=5000; optical result NOT observed");
    printTestStatus();
}

static void showTestScaleNext() {
    if (!s_testScaleMode || epdGetHuaweiRev() != 1 ||
        s_testRangeStage != TestRangeStage::Ready || s_testRangeBatch >= TEST_SCALE_BATCH_COUNT ||
        epdTestAwaitingObservation()) {
        s_testRangeStage = TestRangeStage::Failed;
        Serial.println("[TEST] scaleauto stopped: invalid batch state; no retry");
        return;
    }
    uint8_t column = s_testRangeBatch * 2 + 1;
    const uint8_t activeScans[3] = {s_testScaleScans[0][column], s_testScaleScans[1][column],
                                  s_testScaleScans[2][column]};
    fillTestScaleChart(true, column);
    s_testRangeStage = TestRangeStage::Failed;
    s_testRangeBatch++;
    Serial.printf("[TEST] scale batch=%u/%u columns=%u/%u scans=%u/%u/%u levels=2/1/2; white and secondary pixels and endpoints unselected\n",
                  s_testRangeBatch, TEST_SCALE_BATCH_COUNT, column, column + 1,
                  activeScans[0], activeScans[1], activeScans[2]);
    unsigned long started = millis();
    bool ok = epdTestColorScale2bpp(colorBuf, activeScans);
    if ((ok || epdTestAwaitingObservation()) && epdTestPulseExitedCleanly()) {
        s_testRangeStage = TestRangeStage::BatchSubmitted;
    }
    Serial.printf("[TEST] scalebatch_total_ms=%lu busy_verified=%d awaiting_observation=%d range_stage=%u range_batch=%u\n",
                  millis() - started, ok, epdTestAwaitingObservation(),
                  (unsigned)s_testRangeStage, s_testRangeBatch);
}

static void pollTestRangeAuto() {
    if (!s_testRangeAuto) return;
    bool factoryBaseline = s_testRangeStage == TestRangeStage::BaselineSubmitted;
    unsigned long waitMs = factoryBaseline ? 45000UL : 5000UL;
    // These guards schedule an explicitly authorized run; they do not measure optical settling.
    if (millis() - s_testRangeWaitStartedMs < waitMs) return;
    if ((!factoryBaseline && s_testRangeStage != TestRangeStage::BatchSubmitted) ||
        !epdTestContinueUnobserved(factoryBaseline)) {
        s_testRangeAuto = false;
        s_testRangeStage = TestRangeStage::Failed;
        Serial.println("[TEST] rangeauto stopped: continuation checks failed; no retry");
        printTestStatus();
        return;
    }
    s_testRangeStage = TestRangeStage::Ready;
    if (s_testScaleMode) showTestScaleNext();
    else showTestRangeNext();
    if (s_testRangeStage != TestRangeStage::BatchSubmitted) {
        s_testRangeAuto = false;
        Serial.println("[TEST] rangeauto stopped: batch exit failed; no retry");
    } else if (s_testScaleMode && s_testRangeBatch == TEST_SCALE_BATCH_COUNT) {
        s_testRangeAuto = false;
        Serial.printf("[TEST] scaleauto submitted=%u/%u; final observation required; no further pulses\n",
                      TEST_SCALE_BATCH_COUNT, TEST_SCALE_BATCH_COUNT);
    } else if (!s_testScaleMode && s_testRangeBatch == EPD_TEST_RANGE_BATCH_COUNT) {
        s_testRangeAuto = false;
        Serial.println("[TEST] rangeauto submitted=33/33; final observation required; no further pulses");
    } else {
        s_testRangeWaitStartedMs = millis();
    }
    printTestStatus();
}

static void fillTestFrame(bool right) {
    memset(colorBuf, 0x55, COLOR_BUF_LEN);
    int left = right ? W * 2 / 3 : W / 6;
    for (int row = H / 3; row < H * 2 / 3; row++) {
        memset(colorBuf + row * (W / 4) + left / 4, 0x00, 96 / 4);
    }
}

static bool showTestFrame(bool right, bool reinitialize, bool probe = false,
                          bool windowed = false) {
    fillTestFrame(right);
    Serial.printf("[TEST] expected=%s reset=%d windowed=%d\n",
                  right ? "RIGHT" : "LEFT", reinitialize, windowed);
    unsigned long started = millis();
    bool ok;
    if (windowed) {
        ok = epdTestWindow2bpp(colorBuf);
    } else {
        ok = probe ? epdTestProbe2bpp(colorBuf) : epdTestDisplay2bpp(colorBuf, reinitialize);
    }
    Serial.printf("[TEST] frame_total_ms=%lu busy_verified=%d awaiting_observation=%d\n",
                  millis() - started, ok, epdTestAwaitingObservation());
    return ok;
}

static void runRefreshTest(bool resetEachFrame) {
    Serial.printf("[TEST] begin %s; 2 frames, existing waveform\n",
                  resetEachFrame ? "baseline" : "repeat");
    if (showTestFrame(false, true)) {
        showTestFrame(true, resetEachFrame);
    }
    Serial.println("[TEST] done");
}

static void handleTestCommand(const char *command) {
    Serial.printf("[TEST] command=%s\n", command);
    if (strcmp(command, "animstop") == 0 ||
        (strcmp(command, "rangestop") == 0 &&
         (s_testAnimationStage == TestAnimationStage::Cleaning ||
          s_testAnimationStage == TestAnimationStage::Baseline ||
          s_testAnimationStage == TestAnimationStage::Running))) {
        stopTestAnimation();
        printTestStatus();
        return;
    }
        if ((s_testAnimationStage == TestAnimationStage::Cleaning ||
            s_testAnimationStage == TestAnimationStage::Baseline ||
         s_testAnimationStage == TestAnimationStage::Running) && strcmp(command, "status") != 0) {
        Serial.println("[TEST] blocked: animation active; only status or animstop accepted");
        return;
    }
    if (strcmp(command, "rangestop") == 0) {
        s_testRangeAuto = false;
        s_testRangeStage = TestRangeStage::Failed;
        Serial.println("[TEST] range sequence stopped; no retry; rebuild baseline before another run");
        printTestStatus();
        return;
    }
    if (s_testRangeAuto && strcmp(command, "status") != 0) {
        Serial.println("[TEST] blocked: automatic range active; only status or rangestop accepted");
        return;
    }
    if (epdTestAwaitingObservation() && strcmp(command, "status") != 0 &&
        strcmp(command, "settled") != 0 && strcmp(command, "revision") != 0) {
        Serial.println("[TEST] blocked: wait for a stable screen, then send settled");
        return;
    }
    if (strcmp(command, "status") != 0 && strcmp(command, "settled") != 0 &&
        strcmp(command, "revision") != 0 && strcmp(command, "dosepulse") != 0) {
        s_testDoseStage = TestDoseStage::None;
    }
    if (strcmp(command, "status") != 0 && strcmp(command, "settled") != 0 &&
        strcmp(command, "revision") != 0 && strcmp(command, "rangenext") != 0) {
        s_testRangeStage = TestRangeStage::None;
        s_testRangeBatch = 0;
        s_testScaleMode = false;
    }
    if (strcmp(command, "status") == 0) {
        printTestStatus();
    } else if (strcmp(command, "settled") == 0) {
        epdTestConfirmSettled();
        if (s_testDoseStage == TestDoseStage::BaselineSubmitted &&
            !epdTestAwaitingObservation() && digitalRead(PIN_EPD_BUSY) == HIGH) {
            s_testDoseStage = TestDoseStage::BaselineConfirmed;
        }
        if (!epdTestAwaitingObservation() && digitalRead(PIN_EPD_BUSY) == HIGH &&
            (s_testRangeStage == TestRangeStage::BaselineSubmitted ||
             s_testRangeStage == TestRangeStage::BatchSubmitted)) {
            s_testRangeStage = s_testRangeBatch < (s_testScaleMode ? TEST_SCALE_BATCH_COUNT : EPD_TEST_RANGE_BATCH_COUNT)
                ? TestRangeStage::Ready : TestRangeStage::Complete;
        }
        printTestStatus();
    } else if (strcmp(command, "busy") == 0) {
        epdTestInspectBusy();
    } else if (strcmp(command, "revision") == 0) {
        epdTestInspectRevision();
    } else if (strcmp(command, "palette") == 0) {
        showTestPalette();
    } else if (strcmp(command, "mixtures") == 0) {
        showTestMixtures();
    } else if (strcmp(command, "tones") == 0) {
        showTestTones();
    } else if (strcmp(command, "lights") == 0) {
        showTestTones(true);
    } else if (strcmp(command, "blendchart") == 0) {
        showTestBlendChart();
    } else if (strcmp(command, "colorpulse") == 0 || strcmp(command, "colorpulse n") == 0) {
        showTestColorPulse(2);
    } else if (strcmp(command, "colorpulse p") == 0) {
        showTestColorPulse(1);
    } else if (strcmp(command, "colorpulse w") == 0) {
        showTestColorPulse(3);
    } else if (strcmp(command, "colorpulse wref") == 0) {
        showTestColorPulse(3, true);
    } else if (strcmp(command, "colorrails") == 0) {
        showTestColorRails();
    } else if (strcmp(command, "dosebase") == 0) {
        showTestDoses(false);
    } else if (strcmp(command, "dosepulse") == 0) {
        showTestDoses(true);
    } else if (strcmp(command, "rangebase") == 0 || strcmp(command, "rangebase n") == 0) {
        showTestRangeBase(2);
    } else if (strcmp(command, "rangebase w") == 0) {
        showTestRangeBase(3);
    } else if (strcmp(command, "rangebase p") == 0) {
        showTestRangeBase(1);
    } else if (strcmp(command, "rangenext") == 0) {
        if (s_testScaleMode) showTestScaleNext();
        else showTestRangeNext();
    } else if (strcmp(command, "scaleauto") == 0) {
        startTestScaleAuto();
    } else if (strcmp(command, "animstart") == 0) {
        startTestAnimation();
    } else if (strcmp(command, "rangeauto") == 0 || strcmp(command, "rangeauto n") == 0) {
        startTestRangeAuto(2);
    } else if (strcmp(command, "rangeauto w") == 0) {
        startTestRangeAuto(3);
    } else if (strcmp(command, "rangeauto p") == 0) {
        startTestRangeAuto(1);
    } else if (strcmp(command, "probe") == 0) {
        showTestFrame(false, true, true);
        Serial.println("[TEST] done");
    } else if (strcmp(command, "baseline") == 0) {
        runRefreshTest(true);
    } else if (strcmp(command, "repeat") == 0) {
        runRefreshTest(false);
    } else if (strcmp(command, "frame0") == 0) {
        showTestFrame(false, false);
    } else if (strcmp(command, "frame1") == 0) {
        showTestFrame(true, false);
    } else if (strcmp(command, "window0") == 0 || strcmp(command, "window1") == 0) {
        showTestFrame(strcmp(command, "window1") == 0, false, false, true);
    } else if (strcmp(command, "spi soft") == 0 || strcmp(command, "spi hw1") == 0) {
        if (epdTestSetHardwareSpi(strcmp(command, "spi hw1") == 0)) {
            printTestStatus();
        }
    } else if (strcmp(command, "panel a0") == 0 || strcmp(command, "panel a1") == 0) {
        epdSetHuaweiRev(strcmp(command, "panel a1") == 0 ? 1 : 0);
        printTestStatus();
    } else {
        printTestHelp();
    }
}

static void pollTestCommands() {
    while (Serial.available() > 0) {
        char character = (char)Serial.read();
        if (character == '\r') continue;
        if (character == '\n') {
            if (s_testCommandOverflow) {
                Serial.println("[TEST] command too long");
            } else if (s_testCommandLength > 0) {
                s_testCommand[s_testCommandLength] = '\0';
                handleTestCommand(s_testCommand);
            }
            s_testCommandLength = 0;
            s_testCommandOverflow = false;
        } else if (s_testCommandLength + 1 < sizeof(s_testCommand)) {
            s_testCommand[s_testCommandLength++] = character;
        } else {
            s_testCommandOverflow = true;
        }
    }
}
#endif

void bleNoteActivity() {
    s_lastActivityMs = millis();
}

#if !defined(EPD_REFRESH_TEST)
static unsigned long idleLimitMs() {
    uint16_t minutes = storageIdleMinutes();
    if (minutes == 0) return 0;  // 0 = never sleep
    return (unsigned long)minutes * 60UL * 1000UL;
}

static void waitButtonRelease() {
    while (digitalRead(PIN_CFG_BTN) == LOW) {
        delay(10);
    }
}

static void enterIdleSleep() {
    Serial.println("[SLEEP] idle timeout, disconnect and sleep");
    bleStop();
    epdSleep();

    waitButtonRelease();
    gpio_wakeup_enable((gpio_num_t)PIN_CFG_BTN, GPIO_INTR_LOW_LEVEL);
    esp_sleep_enable_gpio_wakeup();
    Serial.println("[SLEEP] waiting for button");
    Serial.flush();
    esp_light_sleep_start();
    gpio_wakeup_disable((gpio_num_t)PIN_CFG_BTN);

    Serial.println("[WAKE] button");
    bleNoteActivity();
    bleStart();
}
#endif

void setup() {
    Serial.begin(115200);
    delay(300);
#if defined(EPD_REFRESH_TEST)
    Serial.println("\n=== InkSight 398 refresh test T24 ===");
#else
    Serial.println("\n=== InkSight 398 BLE ===");
#endif

    gpioInit();
    epdInit();
    storageBegin();
    pinMode(PIN_CFG_BTN, INPUT_PULLUP);
    bleNoteActivity();
#if defined(EPD_REFRESH_TEST)
    printTestStatus();
    printTestHelp();
    startTestAnimation();
#else
    bleStart();
#endif
}

void loop() {
#if defined(EPD_REFRESH_TEST)
    pollTestCommands();
    pollTestRangeAuto();
    pollTestAnimation();
    delay(2);
#else
    if (digitalRead(PIN_CFG_BTN) == LOW) {
        bleNoteActivity();
    }

    if (bleTakeShowRequest()) {
        Serial.println("[EPD] show image");
        epdDisplay2bpp(colorBuf);
        bleNotifyShowDone(true);
        bleNoteActivity();
    }

    unsigned long limit = idleLimitMs();
    if (limit != 0 && millis() - s_lastActivityMs >= limit) {
        enterIdleSleep();
    }
    delay(20);
#endif
}
