#ifndef INKSIGHT_EPD_DRIVER_H
#define INKSIGHT_EPD_DRIVER_H

#include <Arduino.h>

// Initialize GPIO pins and SPI for EPD
void gpioInit();

// Initialize EPD controller (full refresh mode)
void epdInit();

// Initialize EPD controller in fast refresh mode
void epdInitFast();

// Full-screen display with full refresh (clears ghosting, has black-white flash)
void epdDisplay(const uint8_t *image);

// Deep clear: multi-cycle black/white flush then display image (eliminates stubborn ghosting)
void epdDisplayDeepClear(const uint8_t *image);

// Power on the panel while an image is still arriving.
void epdPrepare();

// Full-screen display with pre-packed 2bpp data (4-color panels)
void epdDisplay2bpp(const uint8_t *image2bpp);

// Full-screen display with fast refresh (reduced flashing)
void epdDisplayFast(const uint8_t *image);

// Partial display refresh for a rectangular region
bool epdSupportsPartialRefresh();
void epdPartialDisplay(uint8_t *data, int xStart, int yStart, int xEnd, int yEnd);
void epdPartialDisplayWithOld(uint8_t *data, const uint8_t *oldData, int xStart, int yStart, int xEnd, int yEnd);

// Put EPD into deep sleep mode
void epdSleep();

#if defined(EPD_PANEL_398_HUAWEI)
// 0 = A0, 1 = A1. Takes effect on the next refresh.
void epdSetHuaweiRev(uint8_t rev);
uint8_t epdGetHuaweiRev();
const char *epdHuaweiRevName();
#endif

#if defined(EPD_REFRESH_TEST)
constexpr uint8_t EPD_TEST_RANGE_MAX_SCANS = 99;
constexpr uint8_t EPD_TEST_RANGE_BATCH_COUNT = EPD_TEST_RANGE_MAX_SCANS / 3;
bool epdTestAwaitingObservation();
void epdTestConfirmSettled();
bool epdTestContinueUnobserved(bool factoryBaseline);
bool epdTestPulseExitedCleanly();
const char *epdTestSpiName();
bool epdTestSetHardwareSpi(bool enabled);
bool epdTestDisplay2bpp(const uint8_t *image, bool reinitialize);
bool epdTestProbe2bpp(const uint8_t *image);
bool epdTestWindow2bpp(const uint8_t *image);
bool epdTestColorPulse2bpp(const uint8_t *actions, uint8_t level);
bool epdTestColorRails2bpp(const uint8_t *actions);
bool epdTestColorDoses2bpp(const uint8_t *actions);
bool epdTestColorRange2bpp(const uint8_t *actions, uint8_t level,
						 const uint8_t activeScans[3]);
bool epdTestColorScale2bpp(const uint8_t *actions, const uint8_t activeScans[3]);
bool epdTestAnimationPrepare();
bool epdTestAnimationStep2bpp(const uint8_t *actions, int xStart, int yStart,
							 int xEnd, int yEnd);
void epdTestAnimationStop();
void epdTestInspectBusy();
void epdTestInspectRevision();
#endif

#endif // INKSIGHT_EPD_DRIVER_H
