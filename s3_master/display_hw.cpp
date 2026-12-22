#include "display_hw.h"
#include "touch_nav.h"
#include <Preferences.h>
#include <driver/gpio.h>
#include <esp_heap_caps.h>
#include <esp_timer.h>
#include <math.h>
#include <string.h>

DisplayHw g_displayHw;

namespace {
// Internal DMA ping-pong bounce height (16 scanlines: 480 * 16 * 2 = 15,360 B x 2 = 30,720 B total, freeing ~30 KB
// of internal SRAM while full-canvas snapshots/sprites remain in OPI PSRAM and logical dirty strips stay <= 16).
constexpr int16_t kDmaBounceRows = 16;
static_assert(kDmaBounceRows > 0 && kDmaBounceRows <= DisplayHw::kMaxStripRows,
              "kDmaBounceRows must fit within DisplayHw::kMaxStripRows");
} // namespace

// =============================================================================
// Transition metadata + NVS mirror (namespace "icm2_ux", key "trans")
// =============================================================================
const char* icmTransitionName(uint8_t style) {
    switch (style) {
        case ICM_TRANS_CRT_BLINK:   return "CRT Blink";
        case ICM_TRANS_H_IRIS:      return "Horizontal Iris";
        case ICM_TRANS_SCANLINE:    return "Scanline Wipe";
        case ICM_TRANS_SMOOTH_FADE: return "Smooth Fade";
        case ICM_TRANS_OFF:
        default:                    return "OFF";
    }
}

uint16_t icmTransitionLaunchMs(uint8_t style) {
    switch (style) {
        case ICM_TRANS_CRT_BLINK:   return 380U;
        case ICM_TRANS_H_IRIS:      return 320U;
        case ICM_TRANS_SCANLINE:    return 340U;
        case ICM_TRANS_SMOOTH_FADE: return 420U;
        case ICM_TRANS_OFF:
        default:                    return 150U;
    }
}

uint8_t icmLoadTransitionStyleNvs() {
    Preferences p;
    uint8_t v = ICM_TRANS_OFF;
    if (p.begin("icm2_ux", true)) {
        v = p.getUChar("trans", ICM_TRANS_OFF);
        p.end();
    }
    return (v < ICM_TRANS_COUNT) ? v : static_cast<uint8_t>(ICM_TRANS_OFF);
}

void icmSaveTransitionStyleNvs(uint8_t style) {
    if (style >= ICM_TRANS_COUNT) style = ICM_TRANS_OFF;
    if (icmLoadTransitionStyleNvs() == style) return;
    Preferences p;
    if (p.begin("icm2_ux", false)) {
        p.putUChar("trans", style);
        p.end();
    }
}

uint32_t icmLoadTransitionAccentNvs() {
    Preferences p;
    uint32_t rgb = 0x30FF60UL;
    if (p.begin("icm2_ux", true)) {
        rgb = p.getULong("accent", 0x30FF60UL);
        p.end();
    }
    return (rgb != 0U) ? (rgb & 0xFFFFFFUL) : 0x30FF60UL;
}

void icmSaveTransitionAccentNvs(uint32_t accentRgb) {
    accentRgb &= 0xFFFFFFUL;
    if (accentRgb == 0U) accentRgb = 0x30FF60UL;
    if (icmLoadTransitionAccentNvs() == accentRgb) return;
    Preferences p;
    if (p.begin("icm2_ux", false)) {
        p.putULong("accent", accentRgb);
        p.end();
    }
}

uint8_t icmGammaRampUp(uint8_t target, float progress) {
    const float p = (progress <= 0.0f) ? 0.0f : ((progress >= 1.0f) ? 1.0f : progress);
    return static_cast<uint8_t>(lroundf(static_cast<float>(target) * powf(p, 2.2f)));
}

uint8_t icmGammaRampDown(uint8_t start, float progress) {
    const float p = (progress <= 0.0f) ? 0.0f : ((progress >= 1.0f) ? 1.0f : progress);
    return static_cast<uint8_t>(lroundf(static_cast<float>(start) * powf(1.0f - p, 2.2f)));
}

IcmLgfx::IcmLgfx() {
    // Keep the LEDC backlight at duty 0 through tft.init() (LovyanGFX re-applies _brightness
    // at the end of init_impl): the panel stays dark until the first real frame is in GRAM.
    _brightness = 0;
    {
        auto cfg = _bus.config();
        cfg.spi_host    = SPI2_HOST;
        cfg.spi_mode    = 0;
        cfg.freq_write  = LCD_SPI_WRITE_FREQ;
        cfg.freq_read   = ICM_SPI_READ_HZ;
        cfg.spi_3wire   = false;
        cfg.use_lock    = true;
        cfg.dma_channel = SPI_DMA_CH_AUTO;
        cfg.pin_sclk    = PIN_SPI_SCK;
        cfg.pin_mosi    = PIN_SPI_MOSI;
        cfg.pin_miso    = PIN_SPI_MISO;
        cfg.pin_dc      = PIN_LCD_DC;
        _bus.config(cfg);
        _panel.setBus(&_bus);
    }
    {
        auto cfg = _panel.config();
        cfg.pin_cs          = PIN_LCD_CS;
        cfg.pin_rst         = PIN_LCD_RST;
        cfg.pin_busy        = -1;
        cfg.panel_width     = ICM_LCD_NATIVE_W;
        cfg.panel_height    = ICM_LCD_NATIVE_H;
        cfg.offset_x        = 0;
        cfg.offset_y        = 0;
        cfg.offset_rotation = 0;
        cfg.readable        = true;
        cfg.invert          = true;
        cfg.rgb_order       = false;
        cfg.dlen_16bit      = false;
        cfg.bus_shared      = true;
        _panel.config(cfg);
    }
    {
        auto cfg = _light.config();
        cfg.pin_bl      = PIN_LCD_BL;
        cfg.invert      = false;
        cfg.freq        = ICM_BL_PWM_HZ;
        cfg.pwm_channel = ICM_BL_PWM_CH;
        _light.config(cfg);
        _panel.setLight(&_light);
    }
    {
        auto cfg = _touch.config();
        cfg.x_min           = 0;
        cfg.x_max           = ICM_LCD_NATIVE_W - 1;
        cfg.y_min           = 0;
        cfg.y_max           = ICM_LCD_NATIVE_H - 1;
        cfg.pin_int         = -1;
        cfg.pin_rst         = -1; // Manually pulsed in init() with 300 ms settle delay
        cfg.bus_shared      = false;
        cfg.offset_rotation = 0;
        cfg.i2c_port        = 0;
        cfg.i2c_addr        = ICM_TOUCH_I2C_ADDR;
        cfg.pin_sda         = PIN_CTP_SDA;
        cfg.pin_scl         = PIN_CTP_SCL;
        cfg.freq            = ICM_TOUCH_I2C_HZ;
        _touch.config(cfg);
        _panel.setTouch(&_touch);
    }
    setPanel(&_panel);
}

bool DisplayHw::init() {
    // A silent reboot latches the BL pad LOW across esp_restart(): release it before LEDC attach.
    gpio_hold_dis(static_cast<gpio_num_t>(PIN_LCD_BL));
    pinMode(PIN_CTP_INT, INPUT_PULLUP);
    pinMode(PIN_CTP_RST, OUTPUT);
    digitalWrite(PIN_CTP_RST, LOW);
    delay(25);
    digitalWrite(PIN_CTP_RST, HIGH);
    delay(300);

    {
        Spi2Guard guard(false);
        tft_.setBrightness(0);   // PWM stays 0 while init runs (no stale GRAM / white flash)
        tft_.init();
        tft_.setBrightness(0);
        tft_.setRotation(ICM_LCD_ROTATION);
        tft_.fillScreen(0x000000);
    }

    // Build viewport strip table aligned to reclaimed top subheader / toast (28 px) and tall bottom nav (78 px) bands:
    //   Strip 0:      Top SubHeader / Top Error Toast Overlay (28 px: y=15..43)
    //   Strips 1..7:  Main Body / Gauge Carousel (199 px in <=32-row GDMA chunks: y=43..242)
    //   Strips 8..10: Bottom Nav Buttons + Conditional Pills (78 px: y=242..320) -> single-band blinker glow!
    const int16_t uiTop     = static_cast<int16_t>(constrain(TOP_CROP_PIXELS, 0, ICM_LCD_HEIGHT - 140));
    const int16_t subEnd    = static_cast<int16_t>(uiTop + kTopSubHeaderH);
    const int16_t footStart = static_cast<int16_t>(ICM_LCD_HEIGHT - kBottomNavDockH);

    stripCount_ = 0U;
    auto appendChunks = [&](int16_t yStart, int16_t yEnd) {
        int16_t y = yStart;
        while (y < yEnd && stripCount_ < kMaxViewportStrips) {
            const int16_t h = static_cast<int16_t>(min<int>(kMaxStripRows, yEnd - y));
            strips_[stripCount_].y = y;
            strips_[stripCount_].h = h;
            stripCount_++;
            y = static_cast<int16_t>(y + h);
        }
    };

    if (uiTop > 0) {
        appendChunks(0, uiTop);              // Strip 0: Zero-Top Hub Header upper band / SCR_HOME top crop (0..uiTop)
    }
    appendChunks(uiTop, subEnd);             // Strip 1: SubHeader / Top Error Toast Overlay (28 px)
    appendChunks(subEnd, footStart);         // Strips 2..8: Main Body (<= 32 px each)
    appendChunks(footStart, ICM_LCD_HEIGHT); // Strips 9..11: Footer Nav Dock (78 px)

    // Allocate two 16-row ping-pong strip bounce buffers strictly in internal DMA-capable SRAM (30,720 B total)
    constexpr size_t kBufBytes =
        static_cast<size_t>(ICM_LCD_WIDTH) * static_cast<size_t>(kDmaBounceRows) * sizeof(lgfx::swap565_t);
    for (int i = 0; i < 2; ++i) {
        if (!dmaBuf_[i]) {
            dmaBuf_[i] = static_cast<lgfx::swap565_t*>(
                heap_caps_malloc(kBufBytes, MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA));
        }
        if (dmaBuf_[i]) {
            stripSprite_[i].setPsram(false);
            stripSprite_[i].setColorDepth(lgfx::rgb565_2Byte);
            stripSprite_[i].setBuffer(dmaBuf_[i], ICM_LCD_WIDTH, kDmaBounceRows);
            stripSprite_[i].setTextSize(1.0f, 1.0f);
        }
    }
    spriteReady_ = (dmaBuf_[0] != nullptr) && (stripCount_ > 0U);

    auto vid = lgfx::i2c::readRegister8(0, ICM_TOUCH_I2C_ADDR, 0xA8, ICM_TOUCH_I2C_HZ);
    touchFound_ = vid.has_value();

    // Warm-up touch poll on setup() stack before Task_InputTouch starts
    uint16_t warmX = 0;
    uint16_t warmY = 0;
    (void)tft_.getTouch(&warmX, &warmY);

    lastBl_            = 0U;
    curBl_             = 0U;
    targetBl_          = 0U;
    panelSleeping_     = false;
    wakeFramePending_  = false;
    turnOnAfterRender_ = false;
    snapCaptured_      = false;
    pageTransPending_  = false;
    rampActive_        = false;
    revealTarget_      = 200U;
    revealStyle_       = icmLoadTransitionStyleNvs();
    revealAccent_      = icmLoadTransitionAccentNvs();
    revealPending_     = true;
    initialized_       = true;
    setAutoRevealOnFirstFrame(autoReveal_);
    return spriteReady_;
}

uint8_t DisplayHw::getTouchPoints(int16_t& x, int16_t& y) {
    uint16_t tx = 0;
    uint16_t ty = 0;
    const uint8_t pts = static_cast<uint8_t>(tft_.getTouch(&tx, &ty));
    if (pts == 0U) {
        return 0U;
    }
    x = static_cast<int16_t>(tx);
    y = static_cast<int16_t>(ty);
    return pts;
}

bool DisplayHw::getTouch(int16_t& x, int16_t& y) {
    return getTouchPoints(x, y) > 0U;
}

uint32_t DisplayHw::dirtyMaskForYRange(int16_t yTop, int16_t yBot) const {
    if (yTop < 0) yTop = 0;
    if (yBot > ICM_LCD_HEIGHT)  yBot = ICM_LCD_HEIGHT;
    if (yBot <= yTop) return 0U;

    uint32_t mask = 0U;
    for (uint8_t i = 0U; i < stripCount_; ++i) {
        const int16_t sy0 = strips_[i].y;
        const int16_t sy1 = static_cast<int16_t>(sy0 + strips_[i].h);
        if (sy1 > yTop && sy0 < yBot) {
            mask |= (1UL << i);
        }
    }
    return mask;
}

void DisplayHw::ensureTopCropBlack(uint32_t* outMutexUs) {
    if (panelSleeping_) {
        if (outMutexUs) *outMutexUs = 0U;
        return;
    }
#if (TOP_CROP_PIXELS > 0)
    Spi2Guard guard(false, outMutexUs);
    tft_.startWrite();
    tft_.fillRect(0, 0, ICM_LCD_WIDTH, TOP_CROP_PIXELS, 0x000000);
    tft_.endWrite();
#else
    if (outMutexUs) *outMutexUs = 0U;
#endif
}

void DisplayHw::fillBlackScreen(uint32_t* outMutexUs) {
    if (panelSleeping_) {
        if (outMutexUs) *outMutexUs = 0U;
        return;
    }
    Spi2Guard guard(false, outMutexUs);
    tft_.startWrite();
    tft_.fillScreen(0x000000);
    tft_.endWrite();
}

bool DisplayHw::renderDirtyStrips(uint32_t dirtyMask, StripDrawCallback drawCb, void* ctx, FrameRenderTimings& outTimings) {
    outTimings = FrameRenderTimings{};
    if (panelSleeping_) {
        return false;
    }
    dirtyMask &= allStripsMask();
    if (!spriteReady_ || dirtyMask == 0U || !drawCb) {
        return false;
    }

    uint8_t dirtyList[kMaxViewportStrips]{};
    uint8_t nDirty = 0U;
    for (uint8_t i = 0U; i < stripCount_; ++i) {
        if ((dirtyMask & (1UL << i)) != 0U) {
            dirtyList[nDirty++] = i;
        }
    }
    if (nDirty == 0U) {
        return false;
    }

    constexpr uint8_t kMaxSubPerStrip =
        static_cast<uint8_t>((kMaxStripRows + kDmaBounceRows - 1) / kDmaBounceRows);
    constexpr uint8_t kMaxBounceChunks =
        static_cast<uint8_t>(kMaxViewportStrips * kMaxSubPerStrip);
    StripRegion bounceList[kMaxBounceChunks]{};
    uint8_t nBounce = 0U;

    // Coalesce contiguous dirty strips before slicing into kDmaBounceRows (16-row) DMA bursts,
    // eliminating partial 12-row / 7-row tail fragments across strip boundaries and keeping
    // the top hardware bezel zone (y = 0..TOP_CROP_PIXELS-1) strictly 0x0000 black without
    // wasting CPU draw callbacks on masked pixels.
    constexpr int16_t kBezelTop = static_cast<int16_t>(TOP_CROP_PIXELS);
    bool bezelDirty = false;
    uint8_t idx = 0U;
    while (idx < nDirty) {
        int16_t yStart = strips_[dirtyList[idx]].y;
        int16_t yEnd   = static_cast<int16_t>(yStart + strips_[dirtyList[idx]].h);
        while ((idx + 1U) < nDirty && strips_[dirtyList[idx + 1U]].y == yEnd) {
            idx++;
            yEnd = static_cast<int16_t>(strips_[dirtyList[idx]].y + strips_[dirtyList[idx]].h);
        }
        idx++;

        if (yStart < kBezelTop) {
            bezelDirty = true;
            yStart = kBezelTop;
        }
        int16_t y = yStart;
        while (y < yEnd && nBounce < kMaxBounceChunks) {
            const int16_t h = static_cast<int16_t>(min<int>(kDmaBounceRows, yEnd - y));
            bounceList[nBounce].y = y;
            bounceList[nBounce].h = h;
            nBounce++;
            y = static_cast<int16_t>(y + h);
        }
    }
    if (bezelDirty && kBezelTop > 0) {
        ensureTopCropBlack(&outTimings.mutexUs);
    }
    if (nBounce == 0U) {
        return bezelDirty;
    }

    // Path A: Spatial Transition-ON capture (CRT / Horizontal Iris / Scanline reveal from black)
    const bool wantWakeSpatial = (wakeFramePending_ && !wakeInstant_);
    if ((revealPending_ || wantWakeSpatial || turnOnAfterRender_) && wantSpatialTurnOn() && ensureTransSnap()) {
        if (kBezelTop > 0) {
            memset(transSnap_, 0, static_cast<size_t>(kBezelTop) * ICM_LCD_WIDTH * sizeof(lgfx::swap565_t));
        }
        for (uint8_t k = 0U; k < nBounce; ++k) {
            const StripRegion& sk = bounceList[k];
            stripSprite_[0].setClipRect(0, 0, ICM_LCD_WIDTH, sk.h);
            const int64_t td0 = esp_timer_get_time();
            drawCb(stripSprite_[0], sk.y, sk.h, ctx);
            outTimings.drawUs += static_cast<uint32_t>(esp_timer_get_time() - td0);
            if (sk.y >= 0 && (sk.y + sk.h) <= ICM_LCD_HEIGHT) {
                memcpy(&transSnap_[static_cast<size_t>(sk.y) * ICM_LCD_WIDTH],
                       dmaBuf_[0],
                       static_cast<size_t>(ICM_LCD_WIDTH) * static_cast<size_t>(sk.h) * sizeof(lgfx::swap565_t));
            }
        }
        snapCaptured_         = true;
        outTimings.stripsSent = nDirty;
        if (revealPending_ && autoReveal_) {
            revealAfterFirstFrame(revealTarget_, 220U, true);
        }
        return true;
    }

    // Path B: In-app directional page / swipe transition capture (no backlight drop)
    if (pageTransPending_ && !revealPending_ && !wakeFramePending_ && ensureTransSnap()) {
        for (uint8_t k = 0U; k < nBounce; ++k) {
            const StripRegion& sk = bounceList[k];
            stripSprite_[0].setClipRect(0, 0, ICM_LCD_WIDTH, sk.h);
            const int64_t td0 = esp_timer_get_time();
            drawCb(stripSprite_[0], sk.y, sk.h, ctx);
            outTimings.drawUs += static_cast<uint32_t>(esp_timer_get_time() - td0);

            const int16_t sy0 = sk.y;
            const int16_t sy1 = static_cast<int16_t>(sk.y + sk.h);
            if (sy0 >= 0 && sy1 <= ICM_LCD_HEIGHT) {
                memcpy(&transSnap_[static_cast<size_t>(sy0) * ICM_LCD_WIDTH],
                       dmaBuf_[0],
                       static_cast<size_t>(ICM_LCD_WIDTH) * static_cast<size_t>(sk.h) * sizeof(lgfx::swap565_t));
            }
            // Strips outside the animated band push immediately so static chrome (e.g. footer) stays solid
            if (sy1 <= pageTransY0_ || sy0 >= pageTransY1_) {
                uint32_t mw = 0U;
                Spi2Guard guard(false, &mw);
                outTimings.mutexUs += mw;
                tft_.startWrite();
                tft_.pushImageDMA(0, sk.y, ICM_LCD_WIDTH, sk.h, dmaBuf_[0]);
                tft_.waitDMA();
                tft_.endWrite();
            }
        }
        outTimings.stripsSent = nDirty;
        runPageTransitionNow();
        return true;
    }
    pageTransPending_ = false;

    // Path C: Steady-state single SPI2 transaction with true CPU + DMA ping-pong overlap
    const StripRegion& s0 = bounceList[0];
    stripSprite_[0].setClipRect(0, 0, ICM_LCD_WIDTH, s0.h);
    const int64_t tDraw0 = esp_timer_get_time();
    drawCb(stripSprite_[0], s0.y, s0.h, ctx);
    outTimings.drawUs += static_cast<uint32_t>(esp_timer_get_time() - tDraw0);

    uint32_t mutexWaitUs = 0U;
    {
        Spi2Guard guard(false, &mutexWaitUs);
        outTimings.mutexUs = mutexWaitUs;
        tft_.startWrite();
        tft_.pushImageDMA(0, s0.y, ICM_LCD_WIDTH, s0.h, dmaBuf_[0]);

        const bool dualBuf = (dmaBuf_[1] != nullptr);
        for (uint8_t k = 1U; k < nBounce; ++k) {
            if (!dualBuf) {
                const int64_t tw0 = esp_timer_get_time();
                tft_.waitDMA();
                outTimings.dmaWaitUs += static_cast<uint32_t>(esp_timer_get_time() - tw0);
            }
            const uint8_t bufIdx = dualBuf ? static_cast<uint8_t>(k & 1U) : 0U;
            const StripRegion& sk = bounceList[k];
            stripSprite_[bufIdx].setClipRect(0, 0, ICM_LCD_WIDTH, sk.h);

            // Core 1 draws next strip in internal SRAM while SPI2 GDMA pushes the previous strip
            const int64_t td0 = esp_timer_get_time();
            drawCb(stripSprite_[bufIdx], sk.y, sk.h, ctx);
            outTimings.drawUs += static_cast<uint32_t>(esp_timer_get_time() - td0);

            if (dualBuf) {
                const int64_t tw0 = esp_timer_get_time();
                tft_.waitDMA();
                outTimings.dmaWaitUs += static_cast<uint32_t>(esp_timer_get_time() - tw0);
            }

            tft_.pushImageDMA(0, sk.y, ICM_LCD_WIDTH, sk.h, dmaBuf_[bufIdx]);
        }

        const int64_t te0 = esp_timer_get_time();
        tft_.waitDMA();
        tft_.endWrite();
        outTimings.dmaWaitUs += static_cast<uint32_t>(esp_timer_get_time() - te0);
    }

    outTimings.stripsSent = nDirty;
    if (revealPending_ && autoReveal_) {
        revealAfterFirstFrame(revealTarget_, 220U, true);   // standalone apps: first real frame is in GRAM
    }
    return true;
}

void DisplayHw::pushSwappedRows(const lgfx::swap565_t* srcBuf, int16_t yStart, int16_t totalRows) {
    if (panelSleeping_ || !spriteReady_ || !srcBuf || totalRows <= 0) return;
    if (yStart < 0) yStart = 0;
#if (TOP_CROP_PIXELS > 0)
    if (yStart < TOP_CROP_PIXELS) {
        const int16_t crop = static_cast<int16_t>(min<int>(TOP_CROP_PIXELS - yStart, totalRows));
        ensureTopCropBlack();
        srcBuf    += static_cast<size_t>(crop) * ICM_LCD_WIDTH;
        yStart     = static_cast<int16_t>(yStart + crop);
        totalRows  = static_cast<int16_t>(totalRows - crop);
        if (totalRows <= 0) return;
    }
#endif
    if (yStart >= ICM_LCD_HEIGHT) return;
    if (yStart + totalRows > ICM_LCD_HEIGHT) {
        totalRows = static_cast<int16_t>(ICM_LCD_HEIGHT - yStart);
    }

    const bool wantWakeSpatial = (wakeFramePending_ && !wakeInstant_);
    if ((revealPending_ || wantWakeSpatial || turnOnAfterRender_) && wantSpatialTurnOn() && ensureTransSnap()) {
        memcpy(&transSnap_[static_cast<size_t>(yStart) * ICM_LCD_WIDTH],
               srcBuf,
               static_cast<size_t>(ICM_LCD_WIDTH) * static_cast<size_t>(totalRows) * sizeof(lgfx::swap565_t));
        snapCaptured_ = true;
        if (revealPending_ && autoReveal_) {
            revealAfterFirstFrame(revealTarget_, 220U, true);   // Tech 2 / WIS: play Transition-ON
        }
        return;
    }

    {
    Spi2Guard guard(false);
    tft_.startWrite();
    int16_t offsetY = 0;
    uint8_t bufIdx  = 0U;
    bool    dmaBusy = false;

    const bool dualBuf = (dmaBuf_[1] != nullptr);
    while (offsetY < totalRows) {
        const int16_t h = static_cast<int16_t>(min<int>(kDmaBounceRows, totalRows - offsetY));
        const size_t bytes = static_cast<size_t>(ICM_LCD_WIDTH) * static_cast<size_t>(h) * sizeof(lgfx::swap565_t);
        if (!dualBuf && dmaBusy) {
            tft_.waitDMA();
            dmaBusy = false;
        }
        memcpy(dmaBuf_[bufIdx], srcBuf + static_cast<size_t>(offsetY) * ICM_LCD_WIDTH, bytes);
        if (dmaBusy) {
            tft_.waitDMA();
        }
        tft_.pushImageDMA(0, static_cast<int32_t>(yStart + offsetY), ICM_LCD_WIDTH, h, dmaBuf_[bufIdx]);
        dmaBusy = true;
        if (dualBuf) bufIdx = static_cast<uint8_t>(bufIdx ^ 1U);
        offsetY = static_cast<int16_t>(offsetY + h);
    }
    if (dmaBusy) {
        tft_.waitDMA();
    }
    tft_.endWrite();
    }
    if (revealPending_ && autoReveal_) {
        revealAfterFirstFrame(revealTarget_, 220U, true);   // Tech 2 / WIS: first canvas frame pushed
    }
}


// =============================================================================
// Backlight: linear target stepping + perceptual gamma-2.2 ramps + boot reveal
// =============================================================================
namespace {
portMUX_TYPE s_revealMux = portMUX_INITIALIZER_UNLOCKED;

uint32_t blendRgb(uint32_t a, uint32_t b, uint8_t t255) {
    const uint32_t ar = (a >> 16) & 0xFFU, ag = (a >> 8) & 0xFFU, ab = a & 0xFFU;
    const uint32_t br = (b >> 16) & 0xFFU, bg = (b >> 8) & 0xFFU, bb = b & 0xFFU;
    const uint32_t r  = (ar * (255U - t255) + br * t255) / 255U;
    const uint32_t g  = (ag * (255U - t255) + bg * t255) / 255U;
    const uint32_t bl = (ab * (255U - t255) + bb * t255) / 255U;
    return (r << 16) | (g << 8) | bl;
}

float easeInQuad(float t)    { return t * t; }
float easeOutQuad(float t)   { return 1.0f - (1.0f - t) * (1.0f - t); }
float easeInOutQuad(float t) { return (t < 0.5f) ? (2.0f * t * t) : (1.0f - powf(-2.0f * t + 2.0f, 2.0f) * 0.5f); }
} // namespace

void DisplayHw::applyLevel(uint8_t level) {
    curBl_  = level;
    lastBl_ = level;
    tft_.setBrightness(level);
}

uint8_t DisplayHw::liveBacklightLevel() const {
    return panelSleeping_ ? 0U : curBl_;
}

void DisplayHw::setBacklight(uint8_t level) {
    if (revealPending_ || wakeFramePending_) {
        if (level != 0U) revealTarget_ = level;   // applied by the reveal / wake ramp
        targetBl_ = level;
        return;
    }
    rampActive_ = false;
    targetBl_   = level;
    curBl_      = level;
    if (level == lastBl_) return;
    lastBl_ = level;
    tft_.setBrightness(level);
}

void DisplayHw::setBacklightTarget(uint8_t level) {
    if (revealPending_) {
        if (level != 0U) revealTarget_ = level;
        return;
    }
    targetBl_ = level;
    if (rampActive_) rampTo_ = level;   // gamma ramp converges on the live target
}

void DisplayHw::startGammaRamp(uint8_t from, uint8_t to, uint16_t durMs) {
    rampFrom_    = from;
    rampTo_      = to;
    rampDurMs_   = (durMs == 0U) ? 1U : durMs;
    rampStartMs_ = millis();
    targetBl_    = to;
    rampActive_  = true;
    applyLevel(from);
}

void DisplayHw::gammaRampBlocking(uint8_t from, uint8_t to, uint16_t durMs) {
    rampActive_ = false;
    const uint32_t t0  = millis();
    const uint32_t dur = (durMs == 0U) ? 1U : durMs;
    for (;;) {
        const uint32_t el = millis() - t0;
        const float p = (el >= dur) ? 1.0f : static_cast<float>(el) / static_cast<float>(dur);
        uint8_t lvl;
        if (to >= from) lvl = static_cast<uint8_t>(from + icmGammaRampUp(static_cast<uint8_t>(to - from), p));
        else            lvl = static_cast<uint8_t>(to + icmGammaRampDown(static_cast<uint8_t>(from - to), p));
        applyLevel(lvl);
        if (p >= 1.0f) break;
        vTaskDelay(pdMS_TO_TICKS(6));
    }
    applyLevel(to);
    targetBl_ = to;
}

void DisplayHw::tickBacklight() {
    if (revealPending_ || wakeFramePending_) return;
    if (rampActive_) {
        const uint32_t el = millis() - rampStartMs_;
        const float p = (el >= rampDurMs_) ? 1.0f : static_cast<float>(el) / static_cast<float>(rampDurMs_);
        uint8_t lvl;
        if (rampTo_ >= rampFrom_) lvl = static_cast<uint8_t>(rampFrom_ + icmGammaRampUp(static_cast<uint8_t>(rampTo_ - rampFrom_), p));
        else                      lvl = static_cast<uint8_t>(rampTo_ + icmGammaRampDown(static_cast<uint8_t>(rampFrom_ - rampTo_), p));
        if (lvl != lastBl_) applyLevel(lvl);
        curBl_ = lvl;
        if (p >= 1.0f) {
            rampActive_ = false;
            applyLevel(rampTo_);
        }
        return;
    }
    if (curBl_ == targetBl_) return;
    const uint8_t step = (targetBl_ == 0U) ? 32U : static_cast<uint8_t>(ICM_BL_RAMP_STEP);
    if (curBl_ < targetBl_) {
        const uint16_t next = static_cast<uint16_t>(curBl_) + step;
        curBl_ = (next >= targetBl_) ? targetBl_ : static_cast<uint8_t>(next);
    } else {
        curBl_ = (curBl_ > static_cast<uint8_t>(targetBl_ + step))
                     ? static_cast<uint8_t>(curBl_ - step)
                     : targetBl_;
    }
    if (curBl_ != lastBl_) {
        lastBl_ = curBl_;
        tft_.setBrightness(curBl_);
    }
}

bool DisplayHw::claimReveal() {
    bool claimed = false;
    portENTER_CRITICAL(&s_revealMux);
    if (revealPending_) {
        revealPending_ = false;
        claimed        = true;
    }
    portEXIT_CRITICAL(&s_revealMux);
    if (claimed && revealTimer_) {
        esp_timer_stop(static_cast<esp_timer_handle_t>(revealTimer_));
    }
    return claimed;
}

void DisplayHw::setAutoRevealOnFirstFrame(bool enable) {
    autoReveal_ = enable;
    if (revealTimer_) {
        esp_timer_stop(static_cast<esp_timer_handle_t>(revealTimer_));
    }
    if (!enable || !revealPending_ || !initialized_) return;
    if (!revealTimer_) {
        esp_timer_create_args_t args{};
        args.callback = &DisplayHw::revealTimerCb;
        args.arg      = this;
        args.name     = "bl_reveal";
        esp_timer_handle_t h = nullptr;
        if (esp_timer_create(&args, &h) == ESP_OK) revealTimer_ = h;
    }
    if (revealTimer_) {
        // Fallback for standalone screens drawn directly through tft() (no strip/row push hook)
        esp_timer_start_once(static_cast<esp_timer_handle_t>(revealTimer_), 1200000ULL);
    }
}

void DisplayHw::revealTimerCb(void* arg) {
    DisplayHw* self = static_cast<DisplayHw*>(arg);
    if (self && self->revealPending_ && self->autoReveal_) {
        xTaskCreate(&DisplayHw::revealTaskFn, "bl_reveal", 2560, self, 3, nullptr);
    }
}

bool DisplayHw::wantSpatialTurnOn() const {
    return (revealStyle_ == ICM_TRANS_CRT_BLINK) ||
           (revealStyle_ == ICM_TRANS_H_IRIS) ||
           (revealStyle_ == ICM_TRANS_SCANLINE);
}

bool DisplayHw::ensureTransSnap() {
    if (transSnap_) return true;
    constexpr size_t kSnapBytes =
        static_cast<size_t>(ICM_LCD_WIDTH) * static_cast<size_t>(ICM_LCD_HEIGHT) * sizeof(lgfx::swap565_t);
    transSnap_ = static_cast<lgfx::swap565_t*>(
        heap_caps_calloc(1U, kSnapBytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    return transSnap_ != nullptr;
}

void DisplayHw::freeTransSnap() {
    snapCaptured_ = false;
    if (transSnap_) {
        heap_caps_free(transSnap_);
        transSnap_ = nullptr;
    }
}

void DisplayHw::configureRevealVisual(uint8_t style, uint8_t targetBl, uint32_t accentRgb) {
    revealStyle_ = (style < ICM_TRANS_COUNT) ? style : static_cast<uint8_t>(ICM_TRANS_OFF);
    if (targetBl != 0U) revealTarget_ = targetBl;
    if (accentRgb != 0U) revealAccent_ = accentRgb & 0xFFFFFFUL;
}

void DisplayHw::armTurnOnAfterRender() {
    rampActive_        = false;
    pageTransPending_  = false;
    snapCaptured_      = false;
    turnOnAfterRender_ = true;
    portENTER_CRITICAL(&s_revealMux);
    revealPending_ = true;
    portEXIT_CRITICAL(&s_revealMux);
    applyLevel(0U);
}

void DisplayHw::armPageTransition(int8_t dir, int16_t yTop, int16_t yBot, uint8_t style, uint32_t accentRgb) {
    if (!initialized_ || panelSleeping_ || revealPending_ || wakeFramePending_) return;
    if (yTop < TOP_CROP_PIXELS) yTop = TOP_CROP_PIXELS;
    if (yBot > ICM_LCD_HEIGHT)  yBot = ICM_LCD_HEIGHT;
    if (yBot <= yTop + 16) return;
    pageTransDir_     = dir;
    pageTransY0_      = yTop;
    pageTransY1_      = yBot;
    pageTransStyle_   = (style < ICM_TRANS_COUNT) ? style : static_cast<uint8_t>(ICM_TRANS_OFF);
    pageTransAccent_  = (accentRgb != 0U) ? (accentRgb & 0xFFFFFFUL) : revealAccent_;
    pageTransPending_ = true;
}

void DisplayHw::revealTaskFn(void* arg) {
    DisplayHw* self = static_cast<DisplayHw*>(arg);
    if (self) self->revealAfterFirstFrame(self->revealTarget_, 220U, true);
    vTaskDelete(nullptr);
}

void DisplayHw::revealAfterFirstFrame(uint8_t target, uint16_t rampMs, bool blocking) {
    if (target != 0U) revealTarget_ = target;
    turnOnAfterRender_ = false;
    if (!claimReveal()) return;
    const uint8_t to = (revealTarget_ != 0U) ? revealTarget_ : 200U;
    if (wantSpatialTurnOn() && snapCaptured_ && transSnap_ != nullptr) {
        playTransitionOn(revealStyle_, icmTransitionLaunchMs(revealStyle_), to, revealAccent_);
        freeTransSnap();
        return;
    }
    freeTransSnap();
    const uint16_t dur = (revealStyle_ == ICM_TRANS_SMOOTH_FADE)
                             ? icmTransitionLaunchMs(ICM_TRANS_SMOOTH_FADE)
                             : ((rampMs < 220U) ? 220U : rampMs);
    if (blocking) gammaRampBlocking(0U, to, dur);
    else          startGammaRamp(0U, to, dur);
}

void DisplayHw::cancelReveal() {
    (void)claimReveal();
    turnOnAfterRender_ = false;
    pageTransPending_  = false;
    freeTransSnap();
    rampActive_ = false;
    applyLevel(0U);
    targetBl_ = 0U;
}

// =============================================================================
// Panel sleep / split wake
// =============================================================================
void DisplayHw::enterPanelSleep() {
    (void)claimReveal();      // a pending boot reveal never lights a sleeping panel
    turnOnAfterRender_ = false;
    pageTransPending_  = false;
    freeTransSnap();
    rampActive_       = false;
    wakeFramePending_ = false;
    wakeInstant_      = false;
    setBacklight(0U);         // PWM backlight duty -> 0 immediately
    if (panelSleeping_) {
        return;
    }
    {
        Spi2Guard guard(false);
        tft_.startWrite();
        tft_.writeCommand(0x28U); // ST7796 DISPOFF
        tft_.endWrite();
    }
    vTaskDelay(pdMS_TO_TICKS(10));
    {
        Spi2Guard guard(false);
        tft_.startWrite();
        tft_.writeCommand(0x10U); // ST7796 SLPIN
        tft_.endWrite();
    }
    panelSleeping_ = true;
}

void DisplayHw::beginPanelWake(bool instant) {
    if (!panelSleeping_) {
        if (instant) {
            wakeInstant_      = true;
            wakeFramePending_ = false;
            freeTransSnap();
        }
        return;
    }
    rampActive_   = false;
    snapCaptured_ = false;
    wakeInstant_  = instant;
    revealStyle_  = icmLoadTransitionStyleNvs();
    revealAccent_ = icmLoadTransitionAccentNvs();
    applyLevel(0U);
    targetBl_ = 0U;
    {
        Spi2Guard guard(false);
        tft_.startWrite();
        tft_.writeCommand(0x11U); // ST7796 SLPOUT (display output stays OFF until DISPON)
        tft_.endWrite();
    }
    vTaskDelay(pdMS_TO_TICKS(125)); // ST7796 datasheet >= 120 ms after SLPOUT
    panelSleeping_ = false;        // GRAM writes allowed again: clear stale GRAM while DISPOFF + PWM 0
    fillBlackRaw();
    wakeFramePending_ = true;
}

void DisplayHw::finishPanelWake(uint8_t target, uint16_t rampMs) {
    if (!wakeFramePending_) {
        if (wakeInstant_) {
            wakeInstant_ = false;
            freeTransSnap();
            setBacklight(target);
        } else {
            setBacklightTarget(target);
        }
        return;
    }
    {
        Spi2Guard guard(false);
        tft_.startWrite();
        tft_.writeCommand(0x29U); // ST7796 DISPON (GRAM black or ready for Transition-ON)
        tft_.endWrite();
    }
    wakeFramePending_ = false;
    if (wakeInstant_) {
        wakeInstant_ = false;
        freeTransSnap();
        rampActive_ = false;
        applyLevel(target);
        targetBl_ = target;
        return;
    }
    if (wantSpatialTurnOn() && snapCaptured_ && transSnap_ != nullptr) {
        playTransitionOn(revealStyle_, icmTransitionLaunchMs(revealStyle_), target, revealAccent_);
        freeTransSnap();
        return;
    }
    freeTransSnap();
    const uint16_t dur = (revealStyle_ == ICM_TRANS_SMOOTH_FADE)
                             ? icmTransitionLaunchMs(ICM_TRANS_SMOOTH_FADE)
                             : ((rampMs < 250U) ? 250U : rampMs);
    startGammaRamp(0U, target, dur);
}

void DisplayHw::exitPanelSleep(uint8_t restoreBl) {
    if (!panelSleeping_ && !wakeFramePending_) {
        setBacklightTarget(restoreBl);
        return;
    }
    beginPanelWake();
    finishPanelWake(restoreBl, 250U);
}

// =============================================================================
// Transitions (blocking; drawn straight into ST7796 GRAM through tft_)
// =============================================================================
void DisplayHw::fillBlackRaw() {
    if (!initialized_ || panelSleeping_) return;
    Spi2Guard guard(false);
    tft_.startWrite();
    tft_.fillScreen(0x000000U);
    tft_.endWrite();
}

bool DisplayHw::playTransition(uint8_t style, uint16_t durMs, uint32_t accentRgb, bool allowTouchCancel) {
    if (!initialized_ || panelSleeping_) return true;
    if (style >= ICM_TRANS_COUNT) style = ICM_TRANS_OFF;
    rampActive_ = false;
    const uint8_t start = revealPending_ ? 0U : liveBacklightLevel();   // never jump to 100 % first
    (void)claimReveal();

    if (allowTouchCancel) {
        clearTouchShutoffCancelRequest();
        setTouchShutoffTransitionActive(true);
    }

    constexpr int16_t W    = ICM_LCD_WIDTH;
    constexpr int16_t H    = ICM_LCD_HEIGHT;
    constexpr int16_t top  = TOP_CROP_PIXELS;
    constexpr int16_t visH = H - top;
    constexpr int16_t cy   = top + visH / 2;
    constexpr int16_t cx   = W / 2;
    const uint32_t phosphor = blendRgb(0xFFFFFFUL, accentRgb, 70U);   // theme-tinted bright scanline
    const uint32_t edge     = accentRgb;

    int16_t prevHalfH = visH / 2;
    int16_t prevHalfW = W / 2;
    int16_t prevWipeY = top;
    bool    lineDrawn = false;
    bool    dotDrawn  = false;

    const uint32_t dur = (durMs < 60U) ? 60U : durMs;
    const uint32_t t0  = millis();
    for (;;) {
        if (allowTouchCancel && isTouchShutoffCancelRequested()) {
            setTouchShutoffTransitionActive(false);
            clearTouchShutoffCancelRequest();
            armTouchWakeSwallow();
            rampActive_ = false;
            const uint8_t snapBl = (start != 0U) ? start : ((revealTarget_ != 0U) ? revealTarget_ : 200U);
            applyLevel(snapBl);
            targetBl_ = snapBl;
            return false;
        }

        const uint32_t el = millis() - t0;
        const float p     = (el >= dur) ? 1.0f : static_cast<float>(el) / static_cast<float>(dur);
        uint8_t lvl       = start;
        {
            Spi2Guard guard(false);
            tft_.startWrite();
            switch (style) {
                case ICM_TRANS_CRT_BLINK:
                    if (p < 0.55f) {
                        // 1. Top / bottom black bands collapse vertically onto the centre line
                        const float q = easeInQuad(p / 0.55f);
                        int16_t halfH = static_cast<int16_t>(lroundf(static_cast<float>(visH / 2) * (1.0f - q)));
                        if (halfH < 1) halfH = 1;
                        if (halfH < prevHalfH) {
                            tft_.fillRect(0, cy - prevHalfH, W, prevHalfH - halfH, 0x000000U);
                            tft_.fillRect(0, cy + halfH, W, prevHalfH - halfH, 0x000000U);
                            prevHalfH = halfH;
                        }
                    } else if (p < 0.85f) {
                        // 2. Bright 2 px scanline pinches horizontally to a 4x4 phosphor dot
                        if (!lineDrawn) {
                            tft_.fillRect(0, cy - prevHalfH, W, prevHalfH * 2 + 1, 0x000000U);
                            tft_.fillRect(0, cy - 1, W, 2, phosphor);
                            lineDrawn = true;
                            prevHalfW = W / 2;
                        }
                        const float q = easeOutQuad((p - 0.55f) / 0.30f);
                        int16_t halfW = static_cast<int16_t>(lroundf(static_cast<float>(W / 2) * (1.0f - q)));
                        if (halfW < 2) halfW = 2;
                        if (halfW < prevHalfW) {
                            tft_.fillRect(cx - prevHalfW, cy - 1, prevHalfW - halfW, 2, 0x000000U);
                            tft_.fillRect(cx + halfW, cy - 1, prevHalfW - halfW, 2, 0x000000U);
                            prevHalfW = halfW;
                        }
                        if (halfW <= 2 && !dotDrawn) {
                            tft_.fillRect(cx - 2, cy - 2, 4, 4, phosphor);
                            dotDrawn = true;
                        }
                    } else {
                        // 3. Dot afterglow decays, then blackout
                        if (!lineDrawn) tft_.fillRect(0, top, W, visH, 0x000000U);
                        if (!dotDrawn) {
                            tft_.fillRect(0, cy - 1, W, 2, 0x000000U);
                            tft_.fillRect(cx - 2, cy - 2, 4, 4, phosphor);
                            lineDrawn = true;
                            dotDrawn  = true;
                        }
                        lvl = icmGammaRampDown(start, (p - 0.85f) / 0.15f);
                    }
                    break;

                case ICM_TRANS_H_IRIS: {
                    const float q = easeInOutQuad(p);
                    int16_t halfW = static_cast<int16_t>(lroundf(static_cast<float>(W / 2) * (1.0f - q)));
                    if (halfW < 0) halfW = 0;
                    if (halfW < prevHalfW) {
                        tft_.fillRect(cx - prevHalfW, top, prevHalfW - halfW, visH, 0x000000U);
                        tft_.fillRect(cx + halfW, top, prevHalfW - halfW, visH, 0x000000U);
                        prevHalfW = halfW;
                    }
                    if (halfW > 3) {   // accent shutter edges (blackened by the next step)
                        tft_.fillRect(cx - halfW, top, 2, visH, edge);
                        tft_.fillRect(cx + halfW - 2, top, 2, visH, edge);
                    }
                    lvl = static_cast<uint8_t>(lroundf(static_cast<float>(start) * powf(1.0f - p * p * p, 2.2f)));
                    break;
                }

                case ICM_TRANS_SCANLINE: {
                    const float q = easeInOutQuad(p);
                    int16_t y = static_cast<int16_t>(top + lroundf(static_cast<float>(visH) * q));
                    if (y > H) y = H;
                    if (y > prevWipeY) {
                        tft_.fillRect(0, prevWipeY, W, y - prevWipeY, 0x000000U);
                        prevWipeY = y;
                    }
                    if (y + 2 <= H) tft_.fillRect(0, y, W, 2, phosphor);
                    lvl = static_cast<uint8_t>(lroundf(static_cast<float>(start) * powf(1.0f - p * p * p, 2.2f)));
                    break;
                }

                case ICM_TRANS_SMOOTH_FADE:
                case ICM_TRANS_OFF:
                default:
                    lvl = icmGammaRampDown(start, p);   // duty = start * (1 - progress)^2.2
                    break;
            }
            tft_.endWrite();
        }
        if (lvl != lastBl_) applyLevel(lvl);
        if (p >= 1.0f) break;
        vTaskDelay(pdMS_TO_TICKS(8));
        if (allowTouchCancel && isTouchShutoffCancelRequested()) {
            setTouchShutoffTransitionActive(false);
            clearTouchShutoffCancelRequest();
            armTouchWakeSwallow();
            rampActive_ = false;
            const uint8_t snapBl = (start != 0U) ? start : ((revealTarget_ != 0U) ? revealTarget_ : 200U);
            applyLevel(snapBl);
            targetBl_ = snapBl;
            return false;
        }
    }

    if (allowTouchCancel) {
        setTouchShutoffTransitionActive(false);
        if (isTouchShutoffCancelRequested()) {
            clearTouchShutoffCancelRequest();
            armTouchWakeSwallow();
            rampActive_ = false;
            const uint8_t snapBl = (start != 0U) ? start : ((revealTarget_ != 0U) ? revealTarget_ : 200U);
            applyLevel(snapBl);
            targetBl_ = snapBl;
            return false;
        }
    }
    fillBlackRaw();      // GRAM = 0x0000: no frozen text / stale pixels survive
    applyLevel(0U);
    targetBl_ = 0U;
    return true;
}

void DisplayHw::pushSnapRowsLocked(int16_t y0, int16_t h) {
    if (!transSnap_ || !spriteReady_ || h <= 0) return;
    if (y0 < 0) { h = static_cast<int16_t>(h + y0); y0 = 0; }
    if (y0 + h > ICM_LCD_HEIGHT) h = static_cast<int16_t>(ICM_LCD_HEIGHT - y0);
    if (h <= 0) return;

    int16_t off = 0;
    uint8_t bufIdx = 0U;
    bool dmaBusy = false;
    const bool dualBuf = (dmaBuf_[1] != nullptr);
    while (off < h) {
        const int16_t chunk = static_cast<int16_t>(min<int>(kDmaBounceRows, h - off));
        const size_t bytes  = static_cast<size_t>(ICM_LCD_WIDTH) * static_cast<size_t>(chunk) * sizeof(lgfx::swap565_t);
        if (!dualBuf && dmaBusy) { tft_.waitDMA(); dmaBusy = false; }
        memcpy(dmaBuf_[bufIdx], &transSnap_[static_cast<size_t>(y0 + off) * ICM_LCD_WIDTH], bytes);
        if (dmaBusy) tft_.waitDMA();
        tft_.pushImageDMA(0, y0 + off, ICM_LCD_WIDTH, chunk, dmaBuf_[bufIdx]);
        dmaBusy = true;
        if (dualBuf) bufIdx = static_cast<uint8_t>(bufIdx ^ 1U);
        off     = static_cast<int16_t>(off + chunk);
    }
    if (dmaBusy) tft_.waitDMA();
}

void DisplayHw::pushSnapColsLocked(int16_t x0, int16_t w, int16_t y0, int16_t h) {
    if (!transSnap_ || !spriteReady_ || w <= 0 || h <= 0) return;
    if (x0 < 0) { w = static_cast<int16_t>(w + x0); x0 = 0; }
    if (x0 + w > ICM_LCD_WIDTH) w = static_cast<int16_t>(ICM_LCD_WIDTH - x0);
    if (y0 < 0) { h = static_cast<int16_t>(h + y0); y0 = 0; }
    if (y0 + h > ICM_LCD_HEIGHT) h = static_cast<int16_t>(ICM_LCD_HEIGHT - y0);
    if (w <= 0 || h <= 0) return;

    const int maxRows = max<int>(1, (static_cast<int>(ICM_LCD_WIDTH) * static_cast<int>(kDmaBounceRows)) / static_cast<int>(w));
    int16_t ry = 0;
    uint8_t bufIdx = 0U;
    bool dmaBusy = false;
    const bool dualBuf = (dmaBuf_[1] != nullptr);
    while (ry < h) {
        const int16_t chunkH = static_cast<int16_t>(min<int>(maxRows, h - ry));
        if (!dualBuf && dmaBusy) { tft_.waitDMA(); dmaBusy = false; }
        for (int16_t r = 0; r < chunkH; ++r) {
            memcpy(&dmaBuf_[bufIdx][static_cast<size_t>(r) * static_cast<size_t>(w)],
                   &transSnap_[static_cast<size_t>(y0 + ry + r) * ICM_LCD_WIDTH + static_cast<size_t>(x0)],
                   static_cast<size_t>(w) * sizeof(lgfx::swap565_t));
        }
        if (dmaBusy) tft_.waitDMA();
        tft_.pushImageDMA(x0, y0 + ry, w, chunkH, dmaBuf_[bufIdx]);
        dmaBusy = true;
        if (dualBuf) bufIdx = static_cast<uint8_t>(bufIdx ^ 1U);
        ry      = static_cast<int16_t>(ry + chunkH);
    }
    if (dmaBusy) tft_.waitDMA();
}

void DisplayHw::playTransitionOn(uint8_t style, uint16_t durMs, uint8_t targetBl, uint32_t accentRgb) {
    if (!initialized_ || panelSleeping_ || !transSnap_ || !spriteReady_) return;
    if (style >= ICM_TRANS_COUNT) style = ICM_TRANS_OFF;
    rampActive_ = false;
    const uint8_t to = (targetBl != 0U) ? targetBl : 200U;

    constexpr int16_t W    = ICM_LCD_WIDTH;
    constexpr int16_t H    = ICM_LCD_HEIGHT;
    constexpr int16_t top  = TOP_CROP_PIXELS;
    constexpr int16_t visH = H - top;
    constexpr int16_t cy   = top + visH / 2;
    constexpr int16_t cx   = W / 2;
    const uint32_t phosphor = blendRgb(0xFFFFFFUL, accentRgb, 120U);
    const uint32_t edge     = (accentRgb != 0U) ? accentRgb : 0x30FF60UL;

    if (style == ICM_TRANS_OFF || style == ICM_TRANS_SMOOTH_FADE) {
        {
            Spi2Guard guard(false);
            tft_.startWrite();
            pushSnapRowsLocked(0, H);
            tft_.endWrite();
        }
        gammaRampBlocking(0U, to, (style == ICM_TRANS_SMOOTH_FADE) ? 420U : 220U);
        return;
    }

    fillBlackRaw();
    int16_t prevHalfW = 0;
    int16_t prevHalfH = 0;
    int16_t prevWipeY = top;
    bool    beamReady = false;

    const uint32_t dur = (durMs < 120U) ? 120U : durMs;
    const uint32_t t0  = millis();
    for (;;) {
        const uint32_t el = millis() - t0;
        const float p     = (el >= dur) ? 1.0f : static_cast<float>(el) / static_cast<float>(dur);
        const float blQ   = min<float>(1.0f, p * 1.45f);
        const uint8_t lvl = static_cast<uint8_t>(lroundf(static_cast<float>(to) * powf(blQ, 1.8f)));

        {
            Spi2Guard guard(false);
            tft_.startWrite();
            switch (style) {
                case ICM_TRANS_CRT_BLINK:
                    if (p < 0.24f) {
                        // 1. Center phosphor dot expands horizontally into a 2 px scanline beam
                        const float q = easeOutQuad(p / 0.24f);
                        int16_t halfW = static_cast<int16_t>(2 + lroundf(static_cast<float>(W / 2 - 2) * q));
                        if (halfW > W / 2) halfW = W / 2;
                        if (halfW > prevHalfW) {
                            tft_.fillRect(cx - halfW, cy - 1, (halfW - prevHalfW), 2, phosphor);
                            tft_.fillRect(cx + prevHalfW, cy - 1, (halfW - prevHalfW), 2, phosphor);
                            prevHalfW = halfW;
                        }
                    } else {
                        // 2. Scanline splits vertically outward, revealing the live screen from center
                        if (!beamReady) {
                            beamReady = true;
                            prevHalfH = 0;
                        }
                        const float q = easeOutQuad((p - 0.24f) / 0.76f);
                        int16_t halfH = static_cast<int16_t>(lroundf(static_cast<float>((visH + 1) / 2) * q));
                        if (halfH < 1) halfH = 1;
                        if (halfH > prevHalfH) {
                            const int16_t yTopNew = max<int16_t>(top, static_cast<int16_t>(cy - halfH));
                            const int16_t yTopOld = max<int16_t>(top, static_cast<int16_t>(cy - prevHalfH));
                            if (yTopOld > yTopNew) {
                                pushSnapRowsLocked(yTopNew, static_cast<int16_t>(yTopOld - yTopNew));
                            }
                            const int16_t yBotOld = min<int16_t>(H, static_cast<int16_t>(cy + prevHalfH));
                            const int16_t yBotNew = min<int16_t>(H, static_cast<int16_t>(cy + halfH));
                            if (yBotNew > yBotOld) {
                                pushSnapRowsLocked(yBotOld, static_cast<int16_t>(yBotNew - yBotOld));
                            }
                            if (yTopNew > top + 1) tft_.fillRect(0, yTopNew - 1, W, 1, edge);
                            if (yBotNew < H - 1)   tft_.fillRect(0, yBotNew, W, 1, edge);
                            prevHalfH = halfH;
                        }
                    }
                    break;

                case ICM_TRANS_H_IRIS: {
                    const float q = easeOutQuad(p);
                    int16_t halfW = static_cast<int16_t>(lroundf(static_cast<float>(W / 2) * q));
                    if (halfW > W / 2) halfW = W / 2;
                    if (halfW > prevHalfW) {
                        const int16_t xLeftNew = max<int16_t>(0, static_cast<int16_t>(cx - halfW));
                        const int16_t xLeftOld = max<int16_t>(0, static_cast<int16_t>(cx - prevHalfW));
                        if (xLeftOld > xLeftNew) {
                            pushSnapColsLocked(xLeftNew, static_cast<int16_t>(xLeftOld - xLeftNew), top, visH);
                        }
                        const int16_t xRightOld = min<int16_t>(W, static_cast<int16_t>(cx + prevHalfW));
                        const int16_t xRightNew = min<int16_t>(W, static_cast<int16_t>(cx + halfW));
                        if (xRightNew > xRightOld) {
                            pushSnapColsLocked(xRightOld, static_cast<int16_t>(xRightNew - xRightOld), top, visH);
                        }
                        if (xLeftNew > 2)      tft_.fillRect(xLeftNew - 2, top, 2, visH, edge);
                        if (xRightNew < W - 2) tft_.fillRect(xRightNew, top, 2, visH, edge);
                        prevHalfW = halfW;
                    }
                    break;
                }

                case ICM_TRANS_SCANLINE:
                default: {
                    const float q = easeInOutQuad(p);
                    int16_t y = static_cast<int16_t>(top + lroundf(static_cast<float>(visH) * q));
                    if (y > H) y = H;
                    if (y > prevWipeY) {
                        pushSnapRowsLocked(prevWipeY, static_cast<int16_t>(y - prevWipeY));
                        prevWipeY = y;
                    }
                    if (y + 2 <= H) tft_.fillRect(0, y, W, 2, phosphor);
                    break;
                }
            }
            tft_.endWrite();
        }
        if (lvl != lastBl_) applyLevel(lvl);
        if (p >= 1.0f) break;
        vTaskDelay(pdMS_TO_TICKS(8));
    }

    // Final clean push ensures zero edge-line artifacts remain in GRAM
    {
        Spi2Guard guard(false);
        tft_.startWrite();
        pushSnapRowsLocked(0, H);
        tft_.endWrite();
    }
    applyLevel(to);
    targetBl_ = to;
}

void DisplayHw::runPageTransitionNow() {
    pageTransPending_ = false;
    if (!initialized_ || panelSleeping_ || !transSnap_ || !spriteReady_) {
        freeTransSnap();
        return;
    }
    const int16_t y0 = pageTransY0_;
    const int16_t y1 = pageTransY1_;
    const int16_t h  = static_cast<int16_t>(y1 - y0);
    if (h <= 0) {
        freeTransSnap();
        return;
    }

    constexpr int16_t W = ICM_LCD_WIDTH;
    const int16_t cx    = W / 2;
    const int16_t cy    = static_cast<int16_t>((y0 + y1) / 2);
    const uint32_t edge = (pageTransAccent_ != 0U) ? pageTransAccent_ : 0x30FF60UL;
    const uint32_t dur  = 152U; // Crisp ~150 ms menu transition (within 140-170 ms window)
    const uint32_t t0   = millis();

    // Arm touch_nav mid-transition touch-cancel + touch-up swallow so rapid menu taps stay responsive
    clearTouchShutoffCancelRequest();
    setTouchShutoffTransitionActive(true);
    bool cancelledByTouch = false;

    if (pageTransStyle_ == ICM_TRANS_CRT_BLINK) {
        // Center horizontal phosphor beam splits vertically outward across [y0..y1]
        int16_t prevHalfH = 0;
        for (;;) {
            if (isTouchShutoffCancelRequested()) {
                cancelledByTouch = true;
                break;
            }
            const uint32_t el = millis() - t0;
            const float p     = (el >= dur) ? 1.0f : static_cast<float>(el) / static_cast<float>(dur);
            const float q     = easeOutQuad(p);
            int16_t halfH     = static_cast<int16_t>(lroundf(static_cast<float>((h + 1) / 2) * q));
            if (halfH < 1) halfH = 1;
            if (halfH > prevHalfH) {
                const int16_t yTopNew = max<int16_t>(y0, static_cast<int16_t>(cy - halfH));
                const int16_t yTopOld = max<int16_t>(y0, static_cast<int16_t>(cy - prevHalfH));
                const int16_t yBotOld = min<int16_t>(y1, static_cast<int16_t>(cy + prevHalfH));
                const int16_t yBotNew = min<int16_t>(y1, static_cast<int16_t>(cy + halfH));
                Spi2Guard guard(false);
                tft_.startWrite();
                if (yTopOld > yTopNew) {
                    pushSnapRowsLocked(yTopNew, static_cast<int16_t>(yTopOld - yTopNew));
                }
                if (yBotNew > yBotOld) {
                    pushSnapRowsLocked(yBotOld, static_cast<int16_t>(yBotNew - yBotOld));
                }
                if (yTopNew > y0 + 1) tft_.fillRect(0, yTopNew - 1, W, 1, edge);
                if (yBotNew < y1 - 1) tft_.fillRect(0, yBotNew, W, 1, edge);
                tft_.endWrite();
                prevHalfH = halfH;
            }
            if (p >= 1.0f) break;
            vTaskDelay(pdMS_TO_TICKS(7));
        }
    } else if (pageTransStyle_ == ICM_TRANS_H_IRIS) {
        // Center horizontal shutter opens symmetrically left & right across [0..W]
        int16_t prevHalfW = 0;
        for (;;) {
            if (isTouchShutoffCancelRequested()) {
                cancelledByTouch = true;
                break;
            }
            const uint32_t el = millis() - t0;
            const float p     = (el >= dur) ? 1.0f : static_cast<float>(el) / static_cast<float>(dur);
            int16_t halfW     = static_cast<int16_t>(lroundf(static_cast<float>(W / 2) * easeOutQuad(p)));
            if (halfW > W / 2) halfW = W / 2;
            if (halfW > prevHalfW) {
                const int16_t xLeftNew  = max<int16_t>(0, static_cast<int16_t>(cx - halfW));
                const int16_t xLeftOld  = max<int16_t>(0, static_cast<int16_t>(cx - prevHalfW));
                const int16_t xRightOld = min<int16_t>(W, static_cast<int16_t>(cx + prevHalfW));
                const int16_t xRightNew = min<int16_t>(W, static_cast<int16_t>(cx + halfW));
                Spi2Guard guard(false);
                tft_.startWrite();
                if (xLeftOld > xLeftNew) {
                    pushSnapColsLocked(xLeftNew, static_cast<int16_t>(xLeftOld - xLeftNew), y0, h);
                }
                if (xRightNew > xRightOld) {
                    pushSnapColsLocked(xRightOld, static_cast<int16_t>(xRightNew - xRightOld), y0, h);
                }
                if (xLeftNew > 2)      tft_.fillRect(xLeftNew - 2, y0, 2, h, edge);
                if (xRightNew < W - 2) tft_.fillRect(xRightNew, y0, 2, h, edge);
                tft_.endWrite();
                prevHalfW = halfW;
            }
            if (p >= 1.0f) break;
            vTaskDelay(pdMS_TO_TICKS(7));
        }
    } else if (pageTransStyle_ == ICM_TRANS_SCANLINE) {
        // Vertical top-to-bottom phosphor scanline sweep across [y0..y1]
        int16_t prevY = y0;
        for (;;) {
            if (isTouchShutoffCancelRequested()) {
                cancelledByTouch = true;
                break;
            }
            const uint32_t el = millis() - t0;
            const float p     = (el >= dur) ? 1.0f : static_cast<float>(el) / static_cast<float>(dur);
            const int16_t curY = static_cast<int16_t>(y0 + lroundf(static_cast<float>(h) * easeOutQuad(p)));
            {
                Spi2Guard guard(false);
                tft_.startWrite();
                if (curY > prevY) {
                    pushSnapRowsLocked(prevY, static_cast<int16_t>(curY - prevY));
                    prevY = curY;
                }
                if (curY + 2 <= y1) tft_.fillRect(0, curY, W, 2, edge);
                tft_.endWrite();
            }
            if (p >= 1.0f) break;
            vTaskDelay(pdMS_TO_TICKS(7));
        }
    } else {
        // Smooth Fade / Directional horizontal phosphor sweep matching navigation direction:
        //   dir <= 0 (forward push / swipe-left): sweeps right -> left (x = W -> 0)
        //   dir >  0 (back pop / swipe-right):    sweeps left -> right (x = 0 -> W)
        const bool rightToLeft = (pageTransDir_ <= 0);
        int16_t prevSpan = 0;
        for (;;) {
            if (isTouchShutoffCancelRequested()) {
                cancelledByTouch = true;
                break;
            }
            const uint32_t el = millis() - t0;
            const float p     = (el >= dur) ? 1.0f : static_cast<float>(el) / static_cast<float>(dur);
            int16_t span      = static_cast<int16_t>(lroundf(static_cast<float>(W) * easeInOutQuad(p)));
            if (span > W) span = W;
            if (span > prevSpan) {
                const int16_t bw = static_cast<int16_t>(span - prevSpan);
                const int16_t bx = rightToLeft ? static_cast<int16_t>(W - span) : prevSpan;
                Spi2Guard guard(false);
                tft_.startWrite();
                pushSnapColsLocked(bx, bw, y0, h);
                if (rightToLeft && bx >= 2) {
                    tft_.fillRect(bx - 2, y0, 2, h, edge);
                } else if (!rightToLeft && (bx + bw + 2) <= W) {
                    tft_.fillRect(bx + bw, y0, 2, h, edge);
                }
                tft_.endWrite();
                prevSpan = span;
            }
            if (p >= 1.0f) break;
            vTaskDelay(pdMS_TO_TICKS(7));
        }
    }

    setTouchShutoffTransitionActive(false);
    if (cancelledByTouch) {
        clearTouchShutoffCancelRequest();
        armTouchWakeSwallow();
    }

    {
        Spi2Guard guard(false);
        tft_.startWrite();
        pushSnapRowsLocked(y0, h);
        tft_.endWrite();
    }
    freeTransSnap();
}

bool DisplayHw::comfortShutOff(uint8_t style, uint16_t fadeMs, uint32_t accentRgb, bool deferPanelSleep) {
    if (!initialized_) return true;
    if (panelSleeping_) {
        setBacklight(0U);
        return true;
    }
    if (revealPending_) {           // nothing visible yet: go straight to sleep
        (void)claimReveal();
        freeTransSnap();
        fillBlackRaw();
        if (!deferPanelSleep) {
            enterPanelSleep();
        } else {
            applyLevel(0U);
            targetBl_ = 0U;
        }
        return true;
    }
    if (!playTransition(style, fadeMs, accentRgb, true)) {
        return false;               // aborted mid-transition by user touch!
    }
    if (!deferPanelSleep) {
        enterPanelSleep();          // PWM 0 + DISPOFF (0x28) + SLPIN (0x10)
    }
    return true;
}

void DisplayHw::blackoutForReboot(uint8_t style, uint32_t accentRgb) {
    pageTransPending_ = false;
    freeTransSnap();
    if (initialized_ && !panelSleeping_) {
        playTransition(style, icmTransitionLaunchMs(style), accentRgb);
        fillBlackRaw();
    }
    if (initialized_) applyLevel(0U);
    // Detach LEDC and latch the backlight pad LOW through esp_restart(); DisplayHw::init()
    // releases the hold before re-attaching PWM on the next boot.
    pinMode(PIN_LCD_BL, OUTPUT);
    digitalWrite(PIN_LCD_BL, LOW);
    gpio_hold_en(static_cast<gpio_num_t>(PIN_LCD_BL));
}
