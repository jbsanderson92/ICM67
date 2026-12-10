#include "display_hw.h"
#include <esp_heap_caps.h>
#include <esp_timer.h>
#include <string.h>

DisplayHw g_displayHw;

IcmLgfx::IcmLgfx() {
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
        cfg.invert          = (LCD_INVERT_COLORS != 0);
        cfg.rgb_order       = (LCD_RGB_ORDER != 0);
        cfg.dlen_16bit      = false;
        cfg.bus_shared      = true;
        _panel.config(cfg);
    }
#if (PIN_LCD_BL >= 0)
    {
        auto cfg = _light.config();
        cfg.pin_bl      = PIN_LCD_BL;
        cfg.invert      = false;
        cfg.freq        = ICM_BL_PWM_HZ;
        cfg.pwm_channel = ICM_BL_PWM_CH;
        _light.config(cfg);
        _panel.setLight(&_light);
    }
#endif
#if TOUCH_DRIVER == 1 || TOUCH_DRIVER == 2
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
#elif TOUCH_DRIVER == 3
    {
        auto cfg = _touch.config();
        cfg.spi_host        = SPI2_HOST;
        cfg.freq            = 2000000UL;
        cfg.pin_sclk        = PIN_SPI_SCK;
        cfg.pin_mosi        = PIN_SPI_MOSI;
        cfg.pin_miso        = PIN_SPI_MISO;
        cfg.pin_cs          = PIN_TOUCH_CS;
        cfg.pin_int         = -1;
        cfg.bus_shared      = true;
        cfg.offset_rotation = 0;
        _touch.config(cfg);
        _panel.setTouch(&_touch);
    }
#endif
    setPanel(&_panel);
}

bool DisplayHw::init() {
#if (TOUCH_DRIVER == 1 || TOUCH_DRIVER == 2) && (PIN_CTP_INT >= 0)
    pinMode(PIN_CTP_INT, INPUT_PULLUP);
#endif
#if (TOUCH_DRIVER == 1 || TOUCH_DRIVER == 2) && (PIN_CTP_RST >= 0)
    pinMode(PIN_CTP_RST, OUTPUT);
    digitalWrite(PIN_CTP_RST, LOW);
    delay(25);
    digitalWrite(PIN_CTP_RST, HIGH);
    delay(300);
#elif (TOUCH_DRIVER == 1 || TOUCH_DRIVER == 2)
    delay(50);
#endif

    {
        Spi2Guard guard(false);
        tft_.init();
        tft_.setRotation(ICM_LCD_ROTATION);
        tft_.setBrightness(200);
        tft_.fillScreen(0x000000);
    }

    // Build viewport strip table aligned to decoupled compact top SID (32 px) and tall bottom nav (68 px) bands:
    //   Strip 0:     Top 4-Button SID Dock & Top Error Toast Overlay (32 px: y=15..47) -> single-strip blinker glow!
    //   Strip 1:     SubHeader (26 px: y=47..73)
    //   Strips 2..7: Main Body (179 px in <=32-row GDMA chunks: y=73..252)
    //   Strips 8..10:Tall [ < ] / [ > ] Nav Buttons + Bottom Scroll Lane (68 px: y=252..320)
    const int16_t uiTop     = static_cast<int16_t>(constrain(TOP_CROP_PIXELS, 0, ICM_LCD_HEIGHT - 140));
    const int16_t dockEnd   = static_cast<int16_t>(uiTop + kTopSidDockH);
    const int16_t subEnd    = static_cast<int16_t>(dockEnd + 26);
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

    appendChunks(uiTop, dockEnd);            // Strip 0: Persistent SID Dock / Error Toast (32 px)
    appendChunks(dockEnd, subEnd);           // Strip 1: SubHeader / Gauge top (26 px)
    appendChunks(subEnd, footStart);         // Strips 2..8: Body (<= 32 px each)
    appendChunks(footStart, ICM_LCD_HEIGHT); // Strips 9..10: Taller Footer Dock (43 px)

    // Allocate two ping-pong strip buffers strictly in internal DMA-capable SRAM
    constexpr size_t kBufBytes =
        static_cast<size_t>(ICM_LCD_WIDTH) * static_cast<size_t>(kMaxStripRows) * sizeof(lgfx::swap565_t);
    for (int i = 0; i < 2; ++i) {
        if (!dmaBuf_[i]) {
            dmaBuf_[i] = static_cast<lgfx::swap565_t*>(
                heap_caps_malloc(kBufBytes, MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA));
        }
        if (dmaBuf_[i]) {
            stripSprite_[i].setPsram(false);
            stripSprite_[i].setColorDepth(lgfx::rgb565_2Byte);
            stripSprite_[i].setBuffer(dmaBuf_[i], ICM_LCD_WIDTH, kMaxStripRows);
            stripSprite_[i].setTextSize(1.0f, 1.0f);
        }
    }
    spriteReady_ = (dmaBuf_[0] != nullptr) && (dmaBuf_[1] != nullptr) && (stripCount_ > 0U);

#if TOUCH_DRIVER == 1
    auto vid = lgfx::i2c::readRegister8(0, ICM_TOUCH_I2C_ADDR, 0xA8, ICM_TOUCH_I2C_HZ);
    touchFound_ = vid.has_value();
#elif TOUCH_DRIVER == 2 || TOUCH_DRIVER == 3
    touchFound_ = true;
#else
    touchFound_ = false;
#endif

    // Warm-up touch poll on setup() stack before Task_InputTouch starts
#if TOUCH_DRIVER != 0
    uint16_t warmX = 0;
    uint16_t warmY = 0;
#if TOUCH_DRIVER == 3
    {
        Spi2Guard guard(false);
        (void)tft_.getTouch(&warmX, &warmY);
    }
#else
    (void)tft_.getTouch(&warmX, &warmY);
#endif
#endif

    lastBl_   = 200U;
    curBl_    = 200U;
    targetBl_ = 200U;
    return spriteReady_;
}

uint8_t DisplayHw::getTouchPoints(int16_t& x, int16_t& y) {
#if TOUCH_DRIVER == 0
    (void)x;
    (void)y;
    return 0U;
#else
    uint16_t tx = 0;
    uint16_t ty = 0;
#if TOUCH_DRIVER == 3
    uint8_t pts = 0U;
    {
        Spi2Guard guard(false);
        pts = static_cast<uint8_t>(tft_.getTouch(&tx, &ty));
    }
#else
    const uint8_t pts = static_cast<uint8_t>(tft_.getTouch(&tx, &ty));
#endif
    if (pts == 0U) {
        return 0U;
    }
    x = static_cast<int16_t>(tx);
    y = static_cast<int16_t>(ty);
    return pts;
#endif
}

bool DisplayHw::getTouch(int16_t& x, int16_t& y) {
    return getTouchPoints(x, y) > 0U;
}

uint32_t DisplayHw::dirtyMaskForYRange(int16_t yTop, int16_t yBot) const {
    if (yTop < TOP_CROP_PIXELS) yTop = TOP_CROP_PIXELS;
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
    Spi2Guard guard(false, outMutexUs);
    tft_.startWrite();
    tft_.fillScreen(0x000000);
    tft_.endWrite();
}

bool DisplayHw::renderDirtyStrips(uint32_t dirtyMask, StripDrawCallback drawCb, void* ctx, FrameRenderTimings& outTimings) {
    outTimings = FrameRenderTimings{};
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

    // 1. Render first dirty strip in internal SRAM before taking spi2Mutex
    const StripRegion& s0 = strips_[dirtyList[0]];
    stripSprite_[0].setClipRect(0, 0, ICM_LCD_WIDTH, s0.h);
    const int64_t tDraw0 = esp_timer_get_time();
    drawCb(stripSprite_[0], s0.y, s0.h, ctx);
    outTimings.drawUs += static_cast<uint32_t>(esp_timer_get_time() - tDraw0);

    // 2. Single SPI2 transaction with true CPU + DMA ping-pong overlap
    uint32_t mutexWaitUs = 0U;
    {
        Spi2Guard guard(false, &mutexWaitUs);
        outTimings.mutexUs = mutexWaitUs;
        tft_.startWrite();
        tft_.pushImageDMA(0, s0.y, ICM_LCD_WIDTH, s0.h, dmaBuf_[0]);

        for (uint8_t k = 1U; k < nDirty; ++k) {
            const uint8_t bufIdx = static_cast<uint8_t>(k & 1U);
            const StripRegion& sk = strips_[dirtyList[k]];
            stripSprite_[bufIdx].setClipRect(0, 0, ICM_LCD_WIDTH, sk.h);

            // Core 1 draws next strip in internal SRAM while SPI2 GDMA pushes the previous strip
            const int64_t td0 = esp_timer_get_time();
            drawCb(stripSprite_[bufIdx], sk.y, sk.h, ctx);
            outTimings.drawUs += static_cast<uint32_t>(esp_timer_get_time() - td0);

            const int64_t tw0 = esp_timer_get_time();
            tft_.waitDMA();
            outTimings.dmaWaitUs += static_cast<uint32_t>(esp_timer_get_time() - tw0);

            tft_.pushImageDMA(0, sk.y, ICM_LCD_WIDTH, sk.h, dmaBuf_[bufIdx]);
        }

        const int64_t te0 = esp_timer_get_time();
        tft_.waitDMA();
        tft_.endWrite();
        outTimings.dmaWaitUs += static_cast<uint32_t>(esp_timer_get_time() - te0);
    }

    outTimings.stripsSent = nDirty;
    return true;
}

void DisplayHw::pushSwappedRows(const lgfx::swap565_t* srcBuf, int16_t yStart, int16_t totalRows) {
    if (!spriteReady_ || !srcBuf || totalRows <= 0) return;
    if (yStart < 0) yStart = 0;
    if (yStart >= ICM_LCD_HEIGHT) return;
    if (yStart + totalRows > ICM_LCD_HEIGHT) {
        totalRows = static_cast<int16_t>(ICM_LCD_HEIGHT - yStart);
    }

    Spi2Guard guard(false);
    tft_.startWrite();
    int16_t offsetY = 0;
    uint8_t bufIdx  = 0U;
    bool    dmaBusy = false;

    while (offsetY < totalRows) {
        const int16_t h = static_cast<int16_t>(min<int>(kMaxStripRows, totalRows - offsetY));
        const size_t bytes = static_cast<size_t>(ICM_LCD_WIDTH) * static_cast<size_t>(h) * sizeof(lgfx::swap565_t);
        memcpy(dmaBuf_[bufIdx], srcBuf + static_cast<size_t>(offsetY) * ICM_LCD_WIDTH, bytes);
        if (dmaBusy) {
            tft_.waitDMA();
        }
        tft_.pushImageDMA(0, static_cast<int32_t>(yStart + offsetY), ICM_LCD_WIDTH, h, dmaBuf_[bufIdx]);
        dmaBusy = true;
        bufIdx  = static_cast<uint8_t>(bufIdx ^ 1U);
        offsetY = static_cast<int16_t>(offsetY + h);
    }
    if (dmaBusy) {
        tft_.waitDMA();
    }
    tft_.endWrite();
}

void DisplayHw::setBacklight(uint8_t level) {
    targetBl_ = level;
    curBl_    = level;
    if (level == lastBl_) return;
    lastBl_ = level;
    tft_.setBrightness(level);
}

void DisplayHw::setBacklightTarget(uint8_t level) {
    targetBl_ = level;
}

void DisplayHw::tickBacklight() {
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
