#ifndef S3_MASTER_DISPLAY_HW_H
#define S3_MASTER_DISPLAY_HW_H

#include <Arduino.h>
#include <LovyanGFX.hpp>
#include <stdint.h>

#include "../../user_config.h"
#include "shared_state.h"

class IcmLgfx : public lgfx::LGFX_Device {
#if LCD_PANEL_DRIVER == 2
    lgfx::Panel_ILI9488 _panel;
#elif LCD_PANEL_DRIVER == 3
    lgfx::Panel_ILI9341 _panel;
#elif LCD_PANEL_DRIVER == 4
    lgfx::Panel_ST7789 _panel;
#else
    lgfx::Panel_ST7796 _panel;
#endif
    lgfx::Bus_SPI      _bus;
#if (PIN_LCD_BL >= 0)
    lgfx::Light_PWM    _light;
#endif
#if TOUCH_DRIVER == 1
    lgfx::Touch_FT5x06 _touch;
#elif TOUCH_DRIVER == 2
    lgfx::Touch_GT911  _touch;
#elif TOUCH_DRIVER == 3
    lgfx::Touch_XPT2046 _touch;
#endif

public:
    IcmLgfx();
};

struct StripRegion {
    int16_t y = 0;
    int16_t h = 0;
};

struct FrameRenderTimings {
    uint32_t drawUs     = 0;
    uint32_t dmaWaitUs  = 0;
    uint32_t mutexUs    = 0;
    uint8_t  stripsSent = 0;
};

using StripDrawCallback = void (*)(LGFX_Sprite& sp, int16_t stripY, int16_t stripH, void* ctx);

class DisplayHw {
public:
    static constexpr int16_t kMaxStripRows      = ICM_DMA_STRIP_ROWS;
    static constexpr uint8_t kMaxViewportStrips = 16U;
    static constexpr int16_t kTopSidDockH       = 32; // Compact top 4-button SID dock (single GDMA strip)
    static constexpr int16_t kClampedNavBtnW    =
        (BOTTOM_NAV_BTN_W < 56) ? 56 : ((BOTTOM_NAV_BTN_W > 140) ? 140 : BOTTOM_NAV_BTN_W);
    static constexpr int16_t kClampedNavBtnH    =
        (BOTTOM_NAV_BTN_H < 48) ? 48 : ((BOTTOM_NAV_BTN_H > 96) ? 96 : BOTTOM_NAV_BTN_H);
    static constexpr int16_t kBottomNavDockH    = kClampedNavBtnH + 5; // Resizable bottom < / > buttons (default 73 px + 5 px margin = 78)

    static_assert(static_cast<size_t>(ICM_LCD_WIDTH) * static_cast<size_t>(kMaxStripRows) * 2U <= 32768U,
                  "DMA strip must fit inside a single 32 KB ESP32-S3 SPI GDMA burst");

    bool init();
    uint8_t getTouchPoints(int16_t& x, int16_t& y);
    bool getTouch(int16_t& x, int16_t& y);

    bool renderDirtyStrips(uint32_t dirtyMask, StripDrawCallback drawCb, void* ctx, FrameRenderTimings& outTimings);
    void pushSwappedRows(const lgfx::swap565_t* srcBuf, int16_t yStart, int16_t totalRows);
    IcmLgfx& rawTft() { return tft_; }
    void ensureTopCropBlack(uint32_t* outMutexUs = nullptr);
    void fillBlackScreen(uint32_t* outMutexUs = nullptr);

    uint8_t stripCount() const { return stripCount_; }
    const StripRegion& stripRegion(uint8_t idx) const { return strips_[idx]; }
    uint32_t allStripsMask() const { return (stripCount_ >= 32U) ? 0xFFFFFFFFUL : ((1UL << stripCount_) - 1UL); }
    uint32_t dirtyMaskForYRange(int16_t yTop, int16_t yBot) const;

    void setBacklight(uint8_t level);
    void setBacklightTarget(uint8_t level);
    void tickBacklight();
    bool isBacklightRamping() const { return curBl_ != targetBl_; }

    bool touchFound() const { return touchFound_; }
    bool spriteReady() const { return spriteReady_; }
    uint8_t currentBacklight() const { return curBl_; }

private:
    IcmLgfx         tft_{};
    LGFX_Sprite     stripSprite_[2]{{&tft_}, {&tft_}};
    lgfx::swap565_t* dmaBuf_[2]{nullptr, nullptr};
    StripRegion     strips_[kMaxViewportStrips]{};
    uint8_t         stripCount_  = 0U;
    bool            touchFound_  = false;
    bool            spriteReady_ = false;
    uint8_t         lastBl_      = 0xFFU;
    uint8_t         curBl_       = 200U;
    uint8_t         targetBl_    = 200U;
};

extern DisplayHw g_displayHw;

#endif // S3_MASTER_DISPLAY_HW_H
