// =============================================================================
// games/game_boot.cpp - Standalone soft-reboot host + dispatcher
// =============================================================================
#include "game_boot.h"

#include <SD.h>
#include <SPI.h>
#include <esp_heap_caps.h>
#include <new>

#include "../user_config.h"
#include "../shared_state.h"
#include "../display_hw.h"
#include "../boot_handoff.h"
#include "game_audio.h"
#include "game_overlay.h"

// ---- Recursive SPI2 SD lock shared with the game cores ------------------------------------
namespace {
alignas(Spi2Guard) uint8_t s_ioGuardMem[sizeof(Spi2Guard)];
TaskHandle_t s_ioOwner = nullptr;
uint32_t     s_ioDepth = 0;
} // namespace

extern "C" void icm_game_io_lock(void) {
    const TaskHandle_t me = xTaskGetCurrentTaskHandle();
    if (s_ioOwner == me) {   // nested (e.g. G_DoLoadGame -> W_CacheLump -> WAD read)
        s_ioDepth++;
        return;
    }
    new (s_ioGuardMem) Spi2Guard(true);   // blocks while core 0 is flushing a frame
    s_ioOwner = me;
    s_ioDepth = 1;
}

extern "C" void icm_game_io_unlock(void) {
    if (s_ioOwner != xTaskGetCurrentTaskHandle() || s_ioDepth == 0) return;
    if (--s_ioDepth == 0) {
        s_ioOwner = nullptr;
        reinterpret_cast<Spi2Guard*>(s_ioGuardMem)->~Spi2Guard();
    }
}

namespace sa {
namespace {
bool     s_sdReady   = false;
bool     s_hwReady   = false;
bool     s_tapDown   = false;
int16_t  s_tapX      = 0;
int16_t  s_tapY      = 0;
int16_t  s_tapLastX  = 0;
int16_t  s_tapLastY  = 0;
uint32_t s_tapDownMs = 0;
} // namespace

bool initHardware(bool wantSd, const char* mountPoint) {
    if (!s_hwReady) {
        setCpuFrequencyMhz(240);   // full-speed standalone: no ICM67 CAN/UART/SID/logger overhead
        initSharedState();
        pinMode(PIN_LCD_CS, OUTPUT);
        digitalWrite(PIN_LCD_CS, HIGH);
        pinMode(PIN_SD_CS, OUTPUT);
        digitalWrite(PIN_SD_CS, HIGH);
        SPI.begin(PIN_SPI_SCK, PIN_SPI_MISO, PIN_SPI_MOSI, PIN_SD_CS);
        g_displayHw.init();
        g_displayHw.setBacklight(200);
        {
            Spi2Guard guard(false);
            tft().fillScreen(TFT_BLACK);
        }
        s_hwReady = true;
    }
    if (wantSd && !s_sdReady) {
        Spi2Guard guard(true);
        s_sdReady = SD.begin(PIN_SD_CS, SPI, ICM_SD_SPI_HZ, mountPoint);
        if (!s_sdReady) {
            s_sdReady = SD.begin(PIN_SD_CS, SPI, ICM_SD_FALLBACK_HZ, mountPoint);
        }
    }
    return s_hwReady;
}

bool sdReady() { return s_sdReady; }

lgfx::LGFX_Device& tft() { return g_displayHw.rawTft(); }

uint8_t readTouch(TouchPt* pts, uint8_t maxPts) {
    if (!pts || maxPts == 0U) return 0U;
    lgfx::touch_point_t tp[5];
    const uint8_t want = (maxPts > 5U) ? 5U : maxPts;
    const uint8_t n = static_cast<uint8_t>(tft().getTouch(tp, want));
    for (uint8_t i = 0; i < n; i++) {
        pts[i].x = tp[i].x;
        pts[i].y = tp[i].y;
    }
    return n;
}

bool pollTap(int16_t& x, int16_t& y) {
    TouchPt p[1];
    const uint8_t n = readTouch(p, 1U);
    const uint32_t now = millis();
    if (n > 0U) {
        if (!s_tapDown) {
            s_tapDown   = true;
            s_tapX      = p[0].x;
            s_tapY      = p[0].y;
            s_tapDownMs = now;
        }
        s_tapLastX = p[0].x;
        s_tapLastY = p[0].y;
        return false;
    }
    if (s_tapDown) {
        s_tapDown = false;
        const int dx = s_tapLastX - s_tapX;
        const int dy = s_tapLastY - s_tapY;
        if ((dx * dx + dy * dy) <= (24 * 24) && (now - s_tapDownMs) < 900UL) {
            x = s_tapX;
            y = s_tapY;
            return true;
        }
    }
    return false;
}

void waitRelease(uint32_t timeoutMs) {
    TouchPt p[1];
    const uint32_t t0 = millis();
    while (readTouch(p, 1U) > 0U && (millis() - t0) < timeoutMs) {
        delay(10);
    }
    s_tapDown = false;
}

void drawButton(lgfx::LovyanGFX& g, int16_t x, int16_t y, int16_t w, int16_t h,
                const char* label, uint32_t bg, uint32_t fg, bool pressed) {
    g.fillRoundRect(x, y, w, h, 8, pressed ? fg : bg);
    g.drawRoundRect(x, y, w, h, 8, pressed ? bg : 0x6A7782UL);
    g.setTextDatum(MC_DATUM);
    g.setTextColor(pressed ? bg : fg);
    g.setFont(&fonts::FreeSansBold9pt7b);
    g.drawString(label, x + w / 2, y + h / 2);
}

void drawHeader(lgfx::LovyanGFX& g, const char* title, uint32_t bg) {
    g.fillRect(0, 0, kW, TOP_CROP_PIXELS + 30, bg);
    g.setTextDatum(ML_DATUM);
    g.setTextColor(TFT_WHITE);
    g.setFont(&fonts::FreeSansBold12pt7b);
    g.drawString(title, 10, TOP_CROP_PIXELS + 15);
}

void fatalMessage(const char* title, const char* line1, const char* line2) {
    for (;;) {
        {
            Spi2Guard guard(false);
            auto& g = tft();
            g.fillScreen(kColBg);
            drawHeader(g, title, kColRed);
            g.setTextDatum(MC_DATUM);
            g.setTextColor(kColText);
            g.setFont(&fonts::FreeSans12pt7b);
            if (line1) g.drawString(line1, kW / 2, 130);
            if (line2) {
                g.setFont(&fonts::FreeSans9pt7b);
                g.setTextColor(kColDim);
                g.drawString(line2, kW / 2, 170);
            }
            drawButton(g, 120, 205, 240, 56, "EXIT TO ICM67", kColAccent, TFT_WHITE);
        }
        waitRelease();
        int16_t x = 0;
        int16_t y = 0;
        for (;;) {
            if (pollTap(x, y) && hit(x, y, 120, 205, 240, 56)) {
                exitToIcm67();
            }
            delay(15);
        }
    }
}

int pickFromList(const char* title, const char* const* items, int count, const char* exitLabel) {
    constexpr int kRowH   = 44;
    constexpr int kTop    = TOP_CROP_PIXELS + 34;
    constexpr int kBot    = kH - 64;
    const int visRows     = (kBot - kTop) / kRowH;
    int first             = 0;
    bool redraw           = true;
    waitRelease();
    for (;;) {
        if (redraw) {
            redraw = false;
            Spi2Guard guard(false);
            auto& g = tft();
            g.fillScreen(kColBg);
            drawHeader(g, title);
            g.setFont(&fonts::FreeSans12pt7b);
            for (int r = 0; r < visRows && (first + r) < count; r++) {
                const int y = kTop + r * kRowH;
                g.fillRoundRect(8, y + 2, kW - 16, kRowH - 4, 6, kColPanel);
                g.setTextDatum(ML_DATUM);
                g.setTextColor(kColText);
                g.drawString(items[first + r], 20, y + kRowH / 2);
            }
            if (count == 0) {
                g.setTextDatum(MC_DATUM);
                g.setTextColor(kColDim);
                g.drawString("(empty)", kW / 2, 140);
            }
            drawButton(g, 8, kH - 58, 110, 50, "UP", kColPanel, kColText);
            drawButton(g, 126, kH - 58, 110, 50, "DOWN", kColPanel, kColText);
            drawButton(g, 244, kH - 58, 228, 50, exitLabel, kColRed, TFT_WHITE);
        }
        int16_t x = 0;
        int16_t y = 0;
        if (pollTap(x, y)) {
            if (hit(x, y, 244, kH - 58, 228, 50)) return -1;
            if (hit(x, y, 8, kH - 58, 110, 50)) {
                if (first > 0) { first = max(0, first - visRows); redraw = true; }
            } else if (hit(x, y, 126, kH - 58, 110, 50)) {
                if (first + visRows < count) { first += visRows; redraw = true; }
            } else if (y >= kTop && y < kTop + visRows * kRowH) {
                const int idx = first + (y - kTop) / kRowH;
                if (idx < count) return idx;
            }
        }
        delay(15);
    }
}

void exitToIcm67() {
    ov::end();      // stop the core-0 presenter (no LCD DMA in flight)
    gaudio::end();  // stop I2S DMA + zero/mute the output before the reboot (no pop)
    {
        Spi2Guard guard(false);
        tft().fillScreen(TFT_BLACK);
        tft().setTextDatum(MC_DATUM);
        tft().setTextColor(TFT_WHITE);
        tft().setFont(&fonts::FreeSans12pt7b);
        tft().drawString("RETURNING TO ICM67...", kW / 2, kH / 2);
    }
    {
        Spi2Guard guard(true);
        SD.end();
    }
    icmExitStandaloneToIcm67();
}

void runInTask(void (*fn)(void*), const char* name, uint32_t stackBytes, void* arg) {
    TaskHandle_t h = nullptr;
    if (xTaskCreatePinnedToCore(fn, name, stackBytes, arg, 5, &h, 1) != pdPASS) {
        fatalMessage("OUT OF MEMORY", "Could not start the standalone task", name);
    }
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}

} // namespace sa

// ---- GAMES submenu (only compiled-in games are listed) -------------------------------------
namespace {
struct GameEntry { const char* name; uint8_t target; };
const GameEntry kGames[] = {
#if ICM_ENABLE_CUBEBOY
    { "CUBE BOY (GB/GBC)", ICM_BOOT_GAME_CUBEBOY },
#endif
#if ICM_ENABLE_DOOM
    { "DOOM", ICM_BOOT_GAME_DOOM },
#endif
#if ICM_ENABLE_OPENLARA
    { "TOMB RAIDER", ICM_BOOT_GAME_OPENLARA },
#endif
    { nullptr, 0U }
};
} // namespace

int gamesEnabledCount() {
    return static_cast<int>(sizeof(kGames) / sizeof(kGames[0])) - 1;
}
const char* gamesEnabledName(int idx) {
    return (idx >= 0 && idx < gamesEnabledCount()) ? kGames[idx].name : "";
}
uint8_t gamesEnabledTarget(int idx) {
    return (idx >= 0 && idx < gamesEnabledCount()) ? kGames[idx].target : ICM_BOOT_NORMAL;
}

bool gamesLaunchAllowed(const VehicleStateSnapshot& st, const char*& reason) {
    reason = "";
    // 1. No active I-Bus (bench / desk, or car locked and asleep): always allowed.
    const bool ibusActive = st.c2LinkOk && st.ibusOk;
    if (!ibusActive) return true;
    // 2. Car awake: must be standing still.
    const bool stopped = (st.speedMph < 0.5f);
    const bool ignOrRun = (st.powerMode == ICM_PWR_IGN_ON) || (st.powerMode == ICM_PWR_RUN_CRANK) || (st.rpm > 0U);
    if (!stopped) {
        reason = ignOrRun ? "SHIFT TO PARK" : "PARK ONLY";
        return false;
    }
    // Key-out / LOCK / ACC with the engine stopped and speed 0 counts as parked (no gear frame).
    if (!ignOrRun) return true;
    // Ignition ON or engine running: gear selector must report Park.
    if (st.gearPrndm == ICM_GEAR_PRNDM_PARK) return true;
    reason = "SHIFT TO PARK";
    return false;
}

void standaloneDispatch(uint8_t target, IcmLinkPort* c6Port, IcmRouter* router) {
    switch (target) {
        case ICM_BOOT_FLASHER:
            standaloneFlasherRun(c6Port, router);
            break;
        case ICM_BOOT_WIS:
            wisStandaloneRun();
            break;
#if ICM_ENABLE_CUBEBOY
        case ICM_BOOT_GAME_CUBEBOY:
            gameCubeBoyRun();
            break;
#endif
#if ICM_ENABLE_DOOM
        case ICM_BOOT_GAME_DOOM:
            gameDoomRun();
            break;
#endif
#if ICM_ENABLE_OPENLARA
        case ICM_BOOT_GAME_OPENLARA:
            gameOpenLaraRun();
            break;
#endif
        default:
            break;
    }
    // Unknown / disabled target: go straight back to ICM67 (target already cleared by the handoff)
    sa::initHardware(false);
    sa::exitToIcm67();
}
