// =============================================================================
// games/game_openlara.cpp - OpenLara (ESP-LARA S3 software renderer)
// targetMode 5. ICM67 native orientation (DisplayHw rotation). The engine renders
// 240x152 RGB565 on core 1 into a hot internal-SRAM framebuffer (PSRAM fallback); each
// frame is handed to the shared core-0 DMA presenter and scaled 2x to 480x304 (full
// width) with the unified transparent overlay (D-pad | JUMP, ACTION, DRAW, WALK, LOOK |
// INV, START, MENU). Data, cache and saves stay inside /tomb/. SFX via game_audio.
// No CAN / UART tasks are started and nothing is transmitted on any vehicle bus.
// =============================================================================
#include "game_boot.h"

#if ICM_ENABLE_OPENLARA

#include <SD.h>
#include <esp_heap_caps.h>
#include <OpenLaraPort.h>

#include "../user_config.h"
#include "../shared_state.h"
#include "../boot_handoff.h"
#include "../display_hw.h"
#include "game_overlay.h"
#include "game_audio.h"

namespace laragame {
namespace {

using sa::kW;
using sa::kH;

constexpr int kRw = 240, kRh = 152;   // engine render size (2x -> 480x304)

uint16_t* s_fb         = nullptr;
bool      s_exitReq    = false;
uint8_t   s_laraCheats = 0U;
uint16_t  s_cheatPulse[40]{};
uint8_t   s_cheatPos   = 0U;
uint8_t   s_cheatLen   = 0U;
uint8_t   s_cheatHold  = 0U;
bool      s_wasInGame  = false;
uint16_t  s_settleFrm  = 0U;
uint16_t  s_ammoTopFrm = 0U;

void enqueueLaraCheatCombo(uint16_t btnA, uint16_t btnB) {
    for (int i = 0; i < 4 && (s_cheatLen + 4U) <= 40U; ++i) {
        s_cheatPulse[s_cheatLen++] = btnA;
        s_cheatPulse[s_cheatLen++] = 0U;
        s_cheatPulse[s_cheatLen++] = btnB;
        s_cheatPulse[s_cheatLen++] = 0U;
    }
}

void message(const char* msg, uint32_t col) {
    Spi2Guard guard(false);
    auto& g = sa::tft();
    g.fillScreen(TFT_BLACK);
    g.setTextDatum(MC_DATUM);
    g.setTextColor(col);
    g.setFont(&fonts::FreeSansBold12pt7b);
    g.drawString(msg, kW / 2, kH / 2);
}

uint16_t maskFromHeld(uint32_t h) {
    uint16_t m = 0;
    if (h & ov::btnMask(ov::B_UP))    m |= LARA_BTN_UP;
    if (h & ov::btnMask(ov::B_DOWN))  m |= LARA_BTN_DOWN;
    if (h & ov::btnMask(ov::B_LEFT))  m |= LARA_BTN_LEFT;
    if (h & ov::btnMask(ov::B_RIGHT)) m |= LARA_BTN_RIGHT;
    if (h & ov::btnMask(ov::B_A))     m |= LARA_BTN_JUMP;
    if (h & ov::btnMask(ov::B_B))     m |= LARA_BTN_ACTION;
    if (h & ov::btnMask(ov::B_X1))    m |= LARA_BTN_WEAPON;
    if (h & ov::btnMask(ov::B_X2))    m |= LARA_BTN_WALK;
    if (h & ov::btnMask(ov::B_X3))    m |= LARA_BTN_LOOK;
    if (h & ov::btnMask(ov::B_P1))    m |= LARA_BTN_INV;
    if (h & ov::btnMask(ov::B_P2))    m |= LARA_BTN_START;
    return m;
}

void runMenu() {
    const bool hasSkip = (s_laraCheats & ICM_LARA_CHT_SKIP_LVL) != 0U;
    static const char* const kItemsStd[]  = { "QUICK SAVE (/tomb/saves)", "QUICK LOAD", "AUDIO / VOL", "EXIT TO ICM67" };
    static const char* const kItemsSkip[] = { "QUICK SAVE (/tomb/saves)", "QUICK LOAD", "AUDIO / VOL", "SKIP LEVEL (CHEAT)", "EXIT TO ICM67" };
    OpenLara_SetInputMask(0);
    for (;;) {
        const int sel = ov::menu("OPENLARA", hasSkip ? kItemsSkip : kItemsStd, hasSkip ? 5 : 4, true);
        if (sel == 0) { OpenLara_RequestQuickSave(); message("QUICK SAVE REQUESTED", sa::kColGreen); delay(600); }
        else if (sel == 1) OpenLara_RequestQuickLoad();
        else if (sel == 2) { gaudio::runMenu(); continue; }
        else if (hasSkip && sel == 3) {
            s_cheatPos  = 0U;
            s_cheatLen  = 0U;
            s_cheatHold = 0U;
            enqueueLaraCheatCombo(LARA_BTN_JUMP, LARA_BTN_LOOK);
            ov::resume();
            return;
        }
        else if ((!hasSkip && sel == 3) || (hasSkip && sel == 4)) {
            s_exitReq = true;
            OpenLara_RequestQuit();
            return;   // stays paused
        }
        ov::resume();
        return;
    }
}

// Called by OpenLara_Run once per rendered frame (core 1): hand off + input.
void present(const uint16_t* fb, int w, int h) {
    if (s_exitReq) return;
    if (ov::takeMenuTap()) { runMenu(); return; }
    const size_t bytes = static_cast<size_t>(w) * static_cast<size_t>(h) * 2U;
    if (w == kRw && h == kRh) {
        memcpy(ov::back(), fb, bytes);
        ov::submit(true);
    }

    uint16_t inMask = maskFromHeld(ov::held());
    if (s_laraCheats != 0U) {
        LaraHudState hud{};
        OpenLara_GetHud(hud);
        const bool activePlay = hud.inGame && !hud.inMenu;
        if (!activePlay) {
            s_wasInGame = false;
            s_settleFrm = 0U;
        } else {
            if (!s_wasInGame) {
                if (++s_settleFrm >= 24U) {
                    s_wasInGame  = true;
                    s_cheatPos   = 0U;
                    s_cheatLen   = 0U;
                    s_cheatHold  = 0U;
                    s_ammoTopFrm = 0U;
                    if (s_laraCheats & ICM_LARA_CHT_GOD) {
                        enqueueLaraCheatCombo(LARA_BTN_WALK, LARA_BTN_LOOK);
                    }
                    if (s_laraCheats & ICM_LARA_CHT_WEAPONS) {
                        enqueueLaraCheatCombo(LARA_BTN_WEAPON, LARA_BTN_LOOK);
                    }
                }
            } else if ((s_laraCheats & ICM_LARA_CHT_WEAPONS) && s_cheatPos >= s_cheatLen && inMask == 0U) {
                if (++s_ammoTopFrm >= 1800U) {
                    s_ammoTopFrm = 0U;
                    s_cheatPos   = 0U;
                    s_cheatLen   = 0U;
                    s_cheatHold  = 0U;
                    enqueueLaraCheatCombo(LARA_BTN_WEAPON, LARA_BTN_LOOK);
                }
            }
        }
    }
    if (s_cheatPos < s_cheatLen) {
        inMask = s_cheatPulse[s_cheatPos];
        if (++s_cheatHold >= 2U) {
            s_cheatHold = 0U;
            s_cheatPos++;
        }
    }
    OpenLara_SetInputMask(inMask);
}

void audioCb(const int16_t* samples, int frames) {
    gaudio::write(samples, static_cast<size_t>(frames));
}

void laraTask(void* arg) {
    (void)arg;
    // Hot engine framebuffer in internal SRAM only when it fits with headroom (rasterizer writes
    // every pixel); otherwise PSRAM. The display pipeline is already running (host-side init).
    const size_t fbBytes = static_cast<size_t>(kRw) * kRh * 2U;
    if (heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT) > fbBytes + 48000U) {
        s_fb = static_cast<uint16_t*>(heap_caps_calloc(1, fbBytes, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
    }
    if (!s_fb) s_fb = static_cast<uint16_t*>(heap_caps_calloc(1, fbBytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    if (!s_fb) {
        ov::end();
        sa::fatalMessage("OPENLARA", "Out of memory (frame buffer)");
    }
    sa::logHeap("OPENLARA engine start");

    LaraConfig cfg{};
    cfg.renderFb   = s_fb;
    cfg.width      = kRw;
    cfg.height     = kRh;
    cfg.contentDir = "/sdcard/tomb/";
    cfg.cacheDir   = "/sdcard/tomb/cache/";
    cfg.saveDir    = "/sdcard/tomb/saves/";
    cfg.levelPath  = nullptr;           // title / gameflow from /tomb/DATA
    cfg.presentCb  = present;
    cfg.audioCb    = gaudio::begin(44100, true) ? audioCb : nullptr;
    // Engine stdio is wrapped with icm_game_io_lock() (ESP-LARA utils.h patch).
    const bool ok = OpenLara_Run(cfg);
    ov::end();
    if (!ok && !s_exitReq) {
        // Files passed the host pre-flight, so this is a level parse / allocation failure
        sa::logHeap("OPENLARA engine FAILED");
        char info[64];
        snprintf(info, sizeof(info), "Level load failed | PSRAM max %uKB | INT max %uKB",
                 static_cast<unsigned>(heap_caps_get_largest_free_block(MALLOC_CAP_SPIRAM) / 1024U),
                 static_cast<unsigned>(heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT) / 1024U));
        sa::fatalMessage("OPENLARA", "Engine failed to start", info);
    }
    sa::exitToIcm67();
}

} // namespace
} // namespace laragame

void gameOpenLaraRun() {
    using namespace laragame;
    // Boot order matters on the 8 MB-PSRAM S3: internal DRAM is shared by the LovyanGFX DMA strip
    // buffers (2 x 30 KB, internal-DMA only), the overlay LUTs + presenter task, FatFS, I2S DMA
    // and the engine's small mallocs. 1) display + SD, 2) display pipeline (overlay presenter),
    // 3) only THEN the 64 KB engine stack: internal when it still fits with headroom, otherwise
    // PSRAM (safe here: SA_Lara only does CPU-driven SPI/FatFS SD I/O, never SPI-flash/NVS, and
    // its exit/reboot runs on the internal-stack host task).
    constexpr uint32_t kLaraStackBytes = 65536UL;
    sa::logHeap("OPENLARA boot");
    sa::initHardware(true, "/sdcard", 10);   // engine streams level + SFX + cache files concurrently
    sa::logHeap("OPENLARA hw ready");
    if (!sa::sdReady()) sa::fatalMessage("OPENLARA", "No microSD card detected", "Copy the game data to /tomb/");
    // Pre-flight of the exact files the OpenLara gameflow probes (contentDir = /tomb/):
    //   version detect : DATA/GYM.PHD (or GYM.PHD)  -> VER_TR1_PC. Without it the engine falls
    //                    back to level/1/TITLE.PHD and Game::init() fails ("Engine failed").
    //   title level    : DATA/TITLE.PHD (or TITLE.PHD)    first playable: DATA/LEVEL1.PHD
    char missing[64] = "";
    {
        Spi2Guard guard(true);
        if (!SD.exists("/tomb")) SD.mkdir("/tomb");
        if (!SD.exists("/tomb/cache")) SD.mkdir("/tomb/cache");
        if (!SD.exists("/tomb/saves")) SD.mkdir("/tomb/saves");
        auto present = [](const char* a, const char* b) -> bool {
            for (const char* p : { a, b }) {
                if (!p || !SD.exists(p)) continue;
                File f = SD.open(p, FILE_READ);
                const size_t sz = f ? f.size() : 0U;
                if (f) f.close();
                if (sz > 1024U) return true;   // reject 0-byte / truncated copies
            }
            return false;
        };
        const bool gym    = present("/tomb/DATA/GYM.PHD",    "/tomb/GYM.PHD");
        const bool title  = present("/tomb/DATA/TITLE.PHD",  "/tomb/TITLE.PHD");
        const bool level1 = present("/tomb/DATA/LEVEL1.PHD", "/tomb/LEVEL1.PHD");
        if (!gym)    strncat(missing, "GYM.PHD ",    sizeof(missing) - strlen(missing) - 1U);
        if (!title)  strncat(missing, "TITLE.PHD ",  sizeof(missing) - strlen(missing) - 1U);
        if (!level1) strncat(missing, "LEVEL1.PHD ", sizeof(missing) - strlen(missing) - 1U);

        // Serial listing of what is actually on the card (diagnostics)
        File dir = SD.open("/tomb/DATA");
        Serial.printf("[LARA] /tomb/DATA %s\n", (dir && dir.isDirectory()) ? "contents:" : "MISSING");
        if (dir && dir.isDirectory()) {
            int n = 0;
            for (File e = dir.openNextFile(); e && n < 48; e = dir.openNextFile(), n++) {
                Serial.printf("[LARA]   %-16s %10lu\n", e.name(), static_cast<unsigned long>(e.size()));
                e.close();
            }
        }
        if (dir) dir.close();
    }
    if (missing[0]) {
        Serial.printf("[LARA] Missing in /tomb/DATA/: %s\n", missing);
        char line1[72];
        snprintf(line1, sizeof(line1), "Missing: %.60s", missing);
        sa::fatalMessage("OPENLARA", line1, "Copy the full TR1 PC DATA folder (incl. GYM.PHD) to /tomb/DATA/");
    }
    message("LOADING OPENLARA...", TFT_WHITE);

    ov::Layout lay{};
    lay.a = "JUMP";
    lay.b = "ACT";
    lay.x[0] = "DRW";     // X1: draw / holster weapons
    lay.x[1] = "WLK";     // X2: walk
    lay.x[2] = "LK";      // X3: look
    lay.pill[0] = "INV";
    lay.pill[1] = "START";
    const ov::Video vid{ kRw, kRh, 0, static_cast<int16_t>(TOP_CROP_PIXELS + 1), 480, 304, 0x0000 };
    if (!ov::begin(lay, vid, false)) {
        sa::logHeap("OPENLARA display pipeline FAILED");
        char info[64];
        snprintf(info, sizeof(info), "INT max %uKB | PSRAM max %uKB | LCD DMA %s",
                 static_cast<unsigned>(heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT) / 1024U),
                 static_cast<unsigned>(heap_caps_get_largest_free_block(MALLOC_CAP_SPIRAM) / 1024U),
                 g_displayHw.spriteReady() ? "OK" : "NO MEM");
        sa::fatalMessage("OPENLARA", "Display pipeline unavailable", info);
    }
    sa::logHeap("OPENLARA pipeline ready");
    s_laraCheats = icmHandoffCurrent().laraCheatMask;
    sa::runInTask(laraTask, "SA_Lara", kLaraStackBytes, nullptr, true);
}

#endif // ICM_ENABLE_OPENLARA
