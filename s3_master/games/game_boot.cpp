// =============================================================================
// games/game_boot.cpp - Standalone soft-reboot host + dispatcher
// =============================================================================
#include "game_boot.h"

#include <SD.h>
#include <SPI.h>
#include <esp_heap_caps.h>
#include <new>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/idf_additions.h"

#include "../user_config.h"
#include "../shared_state.h"
#include "../display_hw.h"
#include "../boot_handoff.h"
#include "../ui_theme.h"
#include "../icm2_ui.h"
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
TaskHandle_t  s_hostTask   = nullptr;   // internal-stack task that owns exitToIcm67()
volatile bool s_exitToHost = false;
} // namespace

bool initHardware(bool wantSd, const char* mountPoint, uint8_t maxFiles) {
    if (!s_hwReady) {
        setCpuFrequencyMhz(240);   // full-speed standalone: no ICM67 CAN/UART/SID/logger overhead
        initSharedState();
        pinMode(PIN_LCD_CS, OUTPUT);
        digitalWrite(PIN_LCD_CS, HIGH);
        pinMode(PIN_SD_CS, OUTPUT);
        digitalWrite(PIN_SD_CS, HIGH);
        SPI.begin(PIN_SPI_SCK, PIN_SPI_MISO, PIN_SPI_MOSI, PIN_SD_CS);
        g_displayHw.init();
        g_displayHw.configureRevealVisual(icmHandoffTransitionStyle(),
                                          icmHandoffTargetPwm(200U),
                                          icmHandoffAccentRgb());
        {
            Spi2Guard guard(false);
            tft().fillScreen(TFT_BLACK);
        }
        s_hwReady = true;
    }
    if (wantSd && !s_sdReady) {
        Spi2Guard guard(true);
        s_sdReady = SD.begin(PIN_SD_CS, SPI, ICM_SD_SPI_HZ, mountPoint, maxFiles);
        if (!s_sdReady) {
            s_sdReady = SD.begin(PIN_SD_CS, SPI, ICM_SD_FALLBACK_HZ, mountPoint, maxFiles);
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

void loadBootTheme(UiThemePalette& out) {
    UiThemeConfig cfg = makeStockSaabTheme();
    loadThemeNvs(cfg);
    computeThemePalette(cfg, out);
}

void drawBootCaretV(lgfx::LovyanGFX& g, int cx, int cy, int dir, int halfW, uint32_t col) {
    const int spanY = (halfW * 7) / 10 + 2;
    const int s     = (dir < 0) ? -1 : 1;
    const int tipY  = cy + s * (spanY / 2 + 1);
    const int tailY = tipY - s * spanY;
    g.drawWedgeLine(cx, tipY, cx - halfW, tailY, 2.0f, 1.1f, col);
    g.drawWedgeLine(cx, tipY, cx + halfW, tailY, 2.0f, 1.1f, col);
    const int inHalfW = (halfW * 52) / 100;
    const int inTipY  = tipY - s * ((spanY * 58) / 100 + 2);
    const int inTailY = inTipY - s * ((spanY * 65) / 100);
    g.drawWedgeLine(cx, inTipY, cx - inHalfW, inTailY, 1.15f, 0.7f, col);
    g.drawWedgeLine(cx, inTipY, cx + inHalfW, inTailY, 1.15f, 0.7f, col);
}

void drawBootCaretH(lgfx::LovyanGFX& g, int cx, int cy, int dir, int halfH, uint32_t col) {
    const int s     = (dir < 0) ? -1 : 1;
    const int spanX = (halfH * 7) / 10 + 2;
    const int tipX  = cx + s * (spanX / 2);
    const int tailX = tipX - s * spanX;
    g.drawWedgeLine(tipX, cy, tailX, cy - halfH, 1.9f, 1.1f, col);
    g.drawWedgeLine(tipX, cy, tailX, cy + halfH, 1.9f, 1.1f, col);
}

void drawButton(lgfx::LovyanGFX& g, int16_t x, int16_t y, int16_t w, int16_t h,
                const char* label, uint32_t bg, uint32_t fg, bool pressed) {
    const uint32_t fill = pressed ? fg : bg;
    const uint32_t txt  = pressed ? bg : fg;
    g.fillRoundRect(x, y, w, h, 6, fill);
    if (!pressed && w > 12 && h > 10) {
        g.drawFastHLine(x + 4, y + 1, w - 8, uiBlendRgb(fill, 0xFFFFFFUL, 20U));
    }
    g.drawRoundRect(x, y, w, h, 6, pressed ? bg : uiBlendRgb(fill, fg, 110U));
    g.setTextDatum(MC_DATUM);
    g.setTextColor(txt);
    g.setFont(icm2UiFont24());
    g.drawString(label, x + w / 2, y + h / 2);
}

void drawHeader(lgfx::LovyanGFX& g, const char* title, uint32_t bg) {
    UiThemePalette p{};
    loadBootTheme(p);
    const uint32_t hdrBg = (bg == kColRed) ? 0x260A0CUL : uiBlendRgb(0x0B0F13UL, p.panel, 132U);
    const uint32_t rule  = (bg == kColRed) ? 0xE04448UL : p.primary;
    g.fillRect(0, 0, kW, TOP_CROP_PIXELS + 32, hdrBg);
    g.drawFastHLine(0, TOP_CROP_PIXELS + 31, kW, rule);
    g.setTextDatum(ML_DATUM);
    g.setTextColor((bg == kColRed) ? 0xFF7070UL : p.primary);
    g.setFont(icm2UiFont24());
    g.drawString(title, 12, TOP_CROP_PIXELS + 16);
}

void fatalMessage(const char* title, const char* line1, const char* line2) {
    UiThemePalette p{};
    loadBootTheme(p);
    for (;;) {
        {
            Spi2Guard guard(false);
            auto& g = tft();
            const uint32_t cardBg = uiBlendRgb(0x10151BUL, p.panel, 108U);
            g.fillScreen(p.bg);
            drawHeader(g, title, kColRed);
            g.fillRoundRect(28, 76, kW - 56, 114, 7, cardBg);
            g.drawRoundRect(28, 76, kW - 56, 114, 7, p.line);
            g.setTextDatum(MC_DATUM);
            g.setTextColor(p.bright);
            g.setFont(icm2UiFont24());
            if (line1) g.drawString(line1, kW / 2, 116);
            if (line2) {
                g.setFont(&fonts::Font2);
                g.setTextColor(uiSubtleTextCol(p));
                g.drawString(line2, kW / 2, 154);
            }
            drawButton(g, 120, 205, 240, 52, "Exit to ICM2", p.primary, p.onPrimary);
        }
        if (g_displayHw.isRevealPending()) {
            g_displayHw.revealAfterFirstFrame(icmHandoffTargetPwm(200U), 220U, true);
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
    UiThemePalette p{};
    loadBootTheme(p);
    waitRelease();
    for (;;) {
        if (redraw) {
            redraw = false;
            Spi2Guard guard(false);
            auto& g = tft();
            g.fillScreen(p.bg);
            drawHeader(g, title);

            // OEM Saab ICM2 flat matte rows + 1px hairline dividers + right rectangular scrollbar
            g.setFont(icm2UiFont24());
            const int rowW = kW - 22;
            for (int r = 0; r < visRows && (first + r) < count; r++) {
                const int y = kTop + r * kRowH;
                g.drawFastHLine(10, y + kRowH - 1, rowW - 4, p.dim);
                drawBootCaretH(g, 18, y + kRowH / 2, +1, 5, p.primary);
                g.setClipRect(30, y + 2, rowW - 26, kRowH - 4);
                g.setTextDatum(ML_DATUM);
                g.setTextColor(p.primary);
                g.drawString(items[first + r], 30, y + kRowH / 2);
                g.clearClipRect();
            }
            if (count == 0) {
                g.setTextDatum(MC_DATUM);
                g.setTextColor(uiSubtleTextCol(p));
                g.drawString("No files found on SD card", kW / 2, 140);
            } else {
                const int sbX = kW - 10;
                const int sbY = kTop + 2;
                const int sbH = visRows * kRowH - 4;
                g.drawRect(sbX, sbY, 6, sbH, p.dim);
                if (count > visRows) {
                    const int trkH = sbH - 4;
                    int thmH = (visRows * trkH) / count;
                    if (thmH < 16) thmH = 16;
                    const int thmY = sbY + 2 + ((trkH - thmH) * first) / max(1, count - visRows);
                    g.fillRoundRect(sbX + 1, thmY, 4, thmH, 1, p.primary);
                } else {
                    g.fillRoundRect(sbX + 1, sbY + 2, 4, sbH - 4, 1, p.dim);
                }
            }

            // Matte Saab vector '^' / 'v' page caret buttons + Exit button (exact hitboxes preserved)
            const uint32_t matteBtn = uiBlendRgb(0x131920UL, p.panel, 88U);
            const bool canUp = (first > 0);
            const bool canDn = ((first + visRows) < count);

            g.fillRoundRect(8, kH - 58, 110, 50, 6, canUp ? matteBtn : uiBlendRgb(0x0B0F13UL, p.panel, 64U));
            g.drawRoundRect(8, kH - 58, 110, 50, 6, canUp ? uiBlendRgb(p.line, p.primary, 96U) : p.dim);
            drawBootCaretV(g, 8 + 55, kH - 33, -1, 8, canUp ? p.primary : p.dim);

            g.fillRoundRect(126, kH - 58, 110, 50, 6, canDn ? matteBtn : uiBlendRgb(0x0B0F13UL, p.panel, 64U));
            g.drawRoundRect(126, kH - 58, 110, 50, 6, canDn ? uiBlendRgb(p.line, p.primary, 96U) : p.dim);
            drawBootCaretV(g, 126 + 55, kH - 33, +1, 8, canDn ? p.primary : p.dim);

            drawButton(g, 244, kH - 58, 228, 50, exitLabel, uiBlendRgb(0x1A1012UL, p.panel, 64U), p.primary);
        }
        if (g_displayHw.isRevealPending()) {
            g_displayHw.revealAfterFirstFrame(icmHandoffTargetPwm(200U), 220U, true);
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
    if (s_hostTask && xTaskGetCurrentTaskHandle() != s_hostTask) {
        // Engine task (possibly on a PSRAM stack): the internal-stack host task performs the
        // presenter/audio stop, SD unmount and esp_restart() handoff.
        s_exitToHost = true;
        for (;;) vTaskDelay(portMAX_DELAY);
    }
    ov::end();      // stop the core-0 presenter (no LCD DMA in flight)
    gaudio::end();  // stop I2S DMA + zero/mute the output before the reboot (no pop)
    // Silent return: no "RETURNING TO ..." banner. icmExitStandaloneToIcm67() plays the THEME
    // transition from the current frame, clears GRAM to 0x0000 and drives PWM to 0 first.
    {
        Spi2Guard guard(true);
        SD.end();
    }
    icmExitStandaloneToIcm67();
}

void logHeap(const char* tag) {
    Serial.printf("[SA HEAP] %s | INT free=%u largest=%u | PSRAM free=%u largest=%u\n",
                  tag ? tag : "",
                  static_cast<unsigned>(heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT)),
                  static_cast<unsigned>(heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT)),
                  static_cast<unsigned>(heap_caps_get_free_size(MALLOC_CAP_SPIRAM)),
                  static_cast<unsigned>(heap_caps_get_largest_free_block(MALLOC_CAP_SPIRAM)));
}

void runInTask(void (*fn)(void*), const char* name, uint32_t stackBytes, void* arg, bool allowPsramStack) {
    // Internal DRAM that must stay free after the stack: ESP-IDF keeps every malloc <= 4 KB in
    // internal RAM (engine small objects), plus the I2S DMA ring and the 8 KB engine audio task.
    constexpr uint32_t kInternalHeadroom = 48UL * 1024UL;
    s_hostTask = xTaskGetCurrentTaskHandle();
    TaskHandle_t h = nullptr;
    const uint32_t intLargest =
        static_cast<uint32_t>(heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
    const bool internalFits = intLargest >= (stackBytes + (allowPsramStack ? kInternalHeadroom : 0U));
    if (internalFits && xTaskCreatePinnedToCore(fn, name, stackBytes, arg, 5, &h, 1) != pdPASS) {
        h = nullptr;
    }
    if (!h && allowPsramStack) {
        if (xTaskCreatePinnedToCoreWithCaps(fn, name, stackBytes, arg, 5, &h, 1,
                                            MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT) != pdPASS) {
            h = nullptr;
        }
        Serial.printf("[SA] %s: %lu B stack in PSRAM (internal largest %lu B) -> %s\n", name,
                      static_cast<unsigned long>(stackBytes), static_cast<unsigned long>(intLargest),
                      h ? "OK" : "FAIL");
    }
    logHeap(h ? "task started" : "task create FAILED");
    if (!h) {
        char info[64];
        snprintf(info, sizeof(info), "%s %luKB | INT max %uKB | PSRAM max %uKB",
                 name, static_cast<unsigned long>(stackBytes / 1024UL),
                 static_cast<unsigned>(heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT) / 1024U),
                 static_cast<unsigned>(heap_caps_get_largest_free_block(MALLOC_CAP_SPIRAM) / 1024U));
        s_hostTask = nullptr;   // fatalMessage runs on this host task itself
        fatalMessage("OUT OF MEMORY", "Could not start the standalone task", info);
    }
    for (;;) {
        if (s_exitToHost) exitToIcm67();   // engine-task exit requests run on this internal stack
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}

} // namespace sa

// ---- GAMES submenu (only compiled-in games are listed) -------------------------------------
namespace {
struct GameEntry { const char* name; uint8_t target; };
const GameEntry kGames[] = {
#if ICM_ENABLE_CUBEBOY
    { "CUBE-BOY", ICM_BOOT_GAME_CUBEBOY },
#endif
#if ICM_ENABLE_DOOM
    { "ESP-DOOM", ICM_BOOT_GAME_DOOM },
#endif
#if ICM_ENABLE_OPENLARA
    { "OPENLARA", ICM_BOOT_GAME_OPENLARA },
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
    return (idx >= 0 && idx < gamesEnabledCount()) ? kGames[idx].target : static_cast<uint8_t>(ICM_BOOT_NORMAL);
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
