#ifndef S3_MASTER_DISPLAY_HW_H
#define S3_MASTER_DISPLAY_HW_H

#include <Arduino.h>
#include <LovyanGFX.hpp>
#include <stdint.h>

#include "../user_config.h"
#include "shared_state.h"

class IcmLgfx : public lgfx::LGFX_Device {
    lgfx::Panel_ST7796 _panel;
    lgfx::Bus_SPI      _bus;
    lgfx::Light_PWM    _light;
    lgfx::Touch_FT5x06 _touch;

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

// =============================================================================
// Visual transitions (THEME -> Transitions & Comfort Off). Shared by normal ICM67
// menus, Comfort Shut-Off, PREVIEW, and every silent standalone launch / exit.
// =============================================================================
enum IcmTransitionStyle : uint8_t {
    ICM_TRANS_OFF         = 0, // DEFAULT: clean 150 ms perceptual gamma-2.2 PWM fade-to-black
    ICM_TRANS_CRT_BLINK   = 1, // bands collapse to 2 px scanline -> 4x4 phosphor dot -> blackout
    ICM_TRANS_H_IRIS      = 2, // left/right shutters close horizontally onto the centre
    ICM_TRANS_SCANLINE    = 3, // bright scanline wipes top -> bottom leaving black
    ICM_TRANS_SMOOTH_FADE = 4, // longer perceptual PWM fade
    ICM_TRANS_COUNT       = 5
};

const char* icmTransitionName(uint8_t style);
uint16_t    icmTransitionLaunchMs(uint8_t style);   // launch / exit duration per style
// Mirror of the UI setting readable from ANY boot mode (Tech 2, FLASHER, SAAB DIAG, SAAB WIS, games).
uint8_t     icmLoadTransitionStyleNvs();
void        icmSaveTransitionStyleNvs(uint8_t style);
uint32_t    icmLoadTransitionAccentNvs();
void        icmSaveTransitionAccentNvs(uint32_t accentRgb);

// Perceptual gamma-2.2 curve helpers (level 0..255)
uint8_t icmGammaRampUp(uint8_t target, float progress);     // target * progress^2.2
uint8_t icmGammaRampDown(uint8_t start, float progress);    // start * (1 - progress)^2.2

class DisplayHw {
public:
    static constexpr int16_t kMaxStripRows      = ICM_DMA_STRIP_ROWS;
    static constexpr uint8_t kMaxViewportStrips = 16U;
    static constexpr int16_t kTopSidDockH       = 0;  // Top 4-button SID dock removed
    static constexpr int16_t kTopSubHeaderH     = 28; // Top SubHeader / Error Toast strip (single GDMA strip)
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
    bool isBacklightRamping() const { return (curBl_ != targetBl_) || rampActive_; }
    void enterPanelSleep();
    void exitPanelSleep(uint8_t restoreBl);   // SLPOUT + 125 ms + DISPON + 250 ms gamma ramp
    bool isPanelSleeping() const { return panelSleeping_; }

    // ---- Split wake: SLPOUT + settle (display still OFF, PWM 0) -> caller renders a full frame
    //      into GRAM -> finishPanelWake(): DISPON + perceptual gamma ramp 0 -> target (or instant snap).
    void beginPanelWake(bool instant = false);
    void finishPanelWake(uint8_t target, uint16_t rampMs = 250U);
    bool isWakeFramePending() const { return wakeFramePending_; }

    // ---- Boot / Wake / Preview Reveal (Transition-ON):
    //      PWM is held at 0 from tft.init() (or beginPanelWake / armTurnOnAfterRender) until the
    //      first complete frame is rendered, then revealed smoothly via playTransitionOn() or gamma ramp.
    void configureRevealVisual(uint8_t style, uint8_t targetBl, uint32_t accentRgb);
    void setAutoRevealOnFirstFrame(bool enable);
    bool isRevealPending() const { return revealPending_; }
    void revealAfterFirstFrame(uint8_t target = 0U, uint16_t rampMs = 220U, bool blocking = true);
    void cancelReveal();   // stay dark (key-OFF -> enterPanelSleep())
    void armTurnOnAfterRender();   // used after PREVIEW blackout so next rendered frame plays Transition-ON

    // ---- In-App Directional Page / Swipe Transition (no backlight drop, zero flicker):
    //      dir < 0 = swipe-left / advance (sweeps right->left), dir > 0 = swipe-right / back (sweeps left->right).
    void armPageTransition(int8_t dir, int16_t yTop, int16_t yBot, uint8_t style, uint32_t accentRgb);
    bool isPageTransitionPending() const { return pageTransPending_; }

    // ---- Perceptual gamma-2.2 PWM ramps
    void startGammaRamp(uint8_t from, uint8_t to, uint16_t durMs);   // non-blocking (tickBacklight)
    void gammaRampBlocking(uint8_t from, uint8_t to, uint16_t durMs);
    uint8_t liveBacklightLevel() const;   // actual LEDC duty read back (0..255 scale)

    // ---- Transitions
    // Plays closing `style` over durMs starting from LIVE PWM duty, ends with GRAM = 0x0000 and PWM = 0.
    // Returns false if cancelled mid-transition by user touch (when allowTouchCancel == true).
    bool playTransition(uint8_t style, uint16_t durMs, uint32_t accentRgb, bool allowTouchCancel = false);
    // Plays opening `style` over durMs from GRAM = 0x0000 / PWM = 0 onto the captured transSnap_ frame.
    void playTransitionOn(uint8_t style, uint16_t durMs, uint8_t targetBl, uint32_t accentRgb);
    // Comfort Shut-Off (normal ICM67 only): transition/gamma fade -> GRAM black -> PWM 0 ->
    // ST7796 DISPOFF (0x28) + SLPIN (0x10) (or deferred 500 ms for instant wake when deferPanelSleep == true).
    // Returns false if aborted mid-transition by touch.
    bool comfortShutOff(uint8_t style, uint16_t fadeMs, uint32_t accentRgb, bool deferPanelSleep = false);
    // Silent reboot blackout (launch / exit): transition, GRAM 0x0000, PWM 0, BL pin latched LOW.
    void blackoutForReboot(uint8_t style, uint32_t accentRgb);

    bool touchFound() const { return touchFound_; }
    bool spriteReady() const { return spriteReady_; }
    bool isInitialized() const { return initialized_; }
    uint8_t currentBacklight() const { return curBl_; }

private:
    void applyLevel(uint8_t level);
    void fillBlackRaw();
    bool ensureTransSnap();
    void freeTransSnap();
    void pushSnapRowsLocked(int16_t y0, int16_t h);
    void pushSnapColsLocked(int16_t x0, int16_t w, int16_t y0, int16_t h);
    void runPageTransitionNow();
    bool wantSpatialTurnOn() const;
    static void revealTimerCb(void* arg);
    static void revealTaskFn(void* arg);
    bool claimReveal();
    IcmLgfx         tft_{};
    LGFX_Sprite     stripSprite_[2]{{&tft_}, {&tft_}};
    lgfx::swap565_t* dmaBuf_[2]{nullptr, nullptr};
    lgfx::swap565_t* transSnap_  = nullptr;
    StripRegion     strips_[kMaxViewportStrips]{};
    uint8_t         stripCount_  = 0U;
    bool            touchFound_    = false;
    bool            spriteReady_   = false;
    bool            panelSleeping_ = false;
    uint8_t         lastBl_        = 0xFFU;
    uint8_t         curBl_       = 200U;
    uint8_t         targetBl_    = 200U;
    bool            initialized_   = false;
    volatile bool   revealPending_ = false;
    volatile bool   autoReveal_    = true;
    uint8_t         revealTarget_  = 200U;
    uint8_t         revealStyle_   = ICM_TRANS_OFF;
    uint32_t        revealAccent_  = 0x30FF60UL;
    void*           revealTimer_   = nullptr;   // esp_timer_handle_t
    bool            wakeFramePending_ = false;
    bool            wakeInstant_      = false;
    bool            turnOnAfterRender_ = false;
    bool            snapCaptured_  = false;
    bool            pageTransPending_ = false;
    int8_t          pageTransDir_  = -1;
    int16_t         pageTransY0_   = 0;
    int16_t         pageTransY1_   = 0;
    uint8_t         pageTransStyle_= ICM_TRANS_OFF;
    uint32_t        pageTransAccent_ = 0x30FF60UL;
    volatile bool   rampActive_    = false;
    uint8_t         rampFrom_      = 0U;
    uint8_t         rampTo_        = 0U;
    uint16_t        rampDurMs_     = 0U;
    uint32_t        rampStartMs_   = 0U;
};

extern DisplayHw g_displayHw;

#endif // S3_MASTER_DISPLAY_HW_H
