// =============================================================================
// games/game_openlara.cpp - OpenLara / TOMB RAIDER (ESP-LARA S3 software renderer)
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
#include "game_overlay.h"
#include "game_audio.h"

namespace laragame {
namespace {

using sa::kW;
using sa::kH;

constexpr int kRw = 240, kRh = 152;   // engine render size (2x -> 480x304)

uint16_t* s_fb      = nullptr;
bool      s_exitReq = false;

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
    static const char* const kItems[] = { "QUICK SAVE (/tomb/saves)", "QUICK LOAD", "AUDIO / VOL", "EXIT TO ICM67" };
    OpenLara_SetInputMask(0);
    for (;;) {
        const int sel = ov::menu("TOMB RAIDER", kItems, 4, true);
        if (sel == 0) { OpenLara_RequestQuickSave(); message("QUICK SAVE REQUESTED", sa::kColGreen); delay(600); }
        else if (sel == 1) OpenLara_RequestQuickLoad();
        else if (sel == 2) { gaudio::runMenu(); continue; }
        else if (sel == 3) { s_exitReq = true; OpenLara_RequestQuit(); return; }   // stays paused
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
    OpenLara_SetInputMask(maskFromHeld(ov::held()));
}

void audioCb(const int16_t* samples, int frames) {
    gaudio::write(samples, static_cast<size_t>(frames));
}

void laraTask(void* arg) {
    (void)arg;
    if (!sa::sdReady()) sa::fatalMessage("TOMB RAIDER", "No microSD card detected", "Copy the game data to /tomb/");
    bool haveData = false;
    {
        Spi2Guard guard(true);
        if (!SD.exists("/tomb")) SD.mkdir("/tomb");
        if (!SD.exists("/tomb/cache")) SD.mkdir("/tomb/cache");
        if (!SD.exists("/tomb/saves")) SD.mkdir("/tomb/saves");
        haveData = SD.exists("/tomb/DATA") || SD.exists("/tomb/data");
    }
    if (!haveData) sa::fatalMessage("TOMB RAIDER", "No game data in /tomb/DATA/", "Copy the Tomb Raider DATA folder to /tomb/");
    // Hot engine framebuffer in internal SRAM when it fits (rasterizer writes every pixel).
    const size_t fbBytes = static_cast<size_t>(kRw) * kRh * 2U;
    if (heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT) > fbBytes + 48000U) {
        s_fb = static_cast<uint16_t*>(heap_caps_calloc(1, fbBytes, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
    }
    if (!s_fb) s_fb = static_cast<uint16_t*>(heap_caps_calloc(1, fbBytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    if (!s_fb) sa::fatalMessage("TOMB RAIDER", "Out of memory (frame buffer)");
    message("LOADING TOMB RAIDER...", TFT_WHITE);

    ov::Layout lay{};
    lay.a = "JUMP";
    lay.b = "ACT";
    lay.x[0] = "DRW";     // X1: draw / holster weapons
    lay.x[1] = "WLK";     // X2: walk
    lay.x[2] = "LK";      // X3: look
    lay.pill[0] = "INV";
    lay.pill[1] = "START";
    const ov::Video vid{ kRw, kRh, 0, static_cast<int16_t>(TOP_CROP_PIXELS + 1), 480, 304, 0x0000 };
    if (!ov::begin(lay, vid, false)) sa::fatalMessage("TOMB RAIDER", "Display pipeline unavailable");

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
    if (!ok && !s_exitReq) sa::fatalMessage("TOMB RAIDER", "Engine failed to start", "Check /tomb/DATA (TITLE.PHD, LEVEL*.PHD)");
    sa::exitToIcm67();
}

} // namespace
} // namespace laragame

void gameOpenLaraRun() {
    sa::initHardware(true, "/sdcard");
    sa::runInTask(laragame::laraTask, "SA_Lara", 65536);
}

#endif // ICM_ENABLE_OPENLARA
