// =============================================================================
// games/game_boot.h - Standalone soft-reboot host (FLASHER, SAAB WIS, games)
// -----------------------------------------------------------------------------
// Every standalone mode uses ONLY ICM67's own ESP32-S3 hardware drivers:
// LovyanGFX ST7796 (landscape 480x320 via DisplayHw), FT5x06 multi-touch,
// the ICM67 microSD pinout on shared SPI2, and OPI PSRAM. No vehicle bus TX
// (except FLASHER, which talks to the C6 nodes with Flash-Safe active).
// =============================================================================
#ifndef S3_MASTER_GAMES_GAME_BOOT_H
#define S3_MASTER_GAMES_GAME_BOOT_H

#include <Arduino.h>
#include <LovyanGFX.hpp>
#include "../build_profile.h"

// ---- Flash-budget & license-gate feature flags ------------------------------------------
#ifndef ICM_ENABLE_CUBEBOY
#define ICM_ENABLE_CUBEBOY   ICM_ENABLE_GPL_GAMES   // Optional GPLv2 Game Boy / Color (off in prebuilt)
#endif
#ifndef ICM_ENABLE_DOOM
#define ICM_ENABLE_DOOM      ICM_ENABLE_GPL_GAMES   // Optional GPLv2 ESP-DOOM (off in prebuilt)
#endif
#ifndef ICM_ENABLE_OPENLARA
#define ICM_ENABLE_OPENLARA  1                      // BSD 2-Clause ESP-LARA (OpenLara software renderer)
#endif

class IcmLinkPort;
class IcmRouter;
struct VehicleStateSnapshot;

// TCM 0x320 d[5]>>2 / I-Bus 0x230 b0[6:4] gear code for 'P'. The ICM67 C6 code already treats
// code 2 as Reverse (P=1, R=2, N=3, D=4 ordering). Override here if a car reports otherwise.
#ifndef ICM_GEAR_PRNDM_PARK
#define ICM_GEAR_PRNDM_PARK  1U
#endif

// SD-lock hooks shared with the vendored game cores (gnuboy, ESP-DOOM, ESP-LARA): recursive
// per-task wrapper around Spi2Guard(true) so core-1 SD reads never collide with the core-0
// LCD DMA flush. Strong definitions live in game_boot.cpp.
extern "C" void icm_game_io_lock(void);
extern "C" void icm_game_io_unlock(void);

namespace sa {

constexpr int16_t kW = 480;
constexpr int16_t kH = 320;

// Colors (RGB888 for LovyanGFX)
constexpr uint32_t kColBg      = 0x101418UL;
constexpr uint32_t kColPanel   = 0x1E252DUL;
constexpr uint32_t kColLine    = 0x3A4652UL;
constexpr uint32_t kColText    = 0xE8EEF2UL;
constexpr uint32_t kColDim     = 0x8A97A3UL;
constexpr uint32_t kColAccent  = 0x2F7DE1UL;
constexpr uint32_t kColRed     = 0xC8262BUL;
constexpr uint32_t kColAmber   = 0xF2A900UL;
constexpr uint32_t kColGreen   = 0x2FB36AUL;

struct TouchPt {
    int16_t x;
    int16_t y;
};

// Hardware bring-up (display + backlight + touch + optional exclusive microSD).
// mountPoint: FAT VFS mount used for stdio (fopen) based cores, e.g. "/sdcard".
bool initHardware(bool wantSd, const char* mountPoint = "/sdcard", uint8_t maxFiles = 5);
bool sdReady();
lgfx::LGFX_Device& tft();

// Multi-touch read (up to maxPts, landscape screen coordinates). Returns point count.
uint8_t readTouch(TouchPt* pts, uint8_t maxPts);
// Single-finger tap helper: true once per release of a short touch (sets x/y of the press).
bool pollTap(int16_t& x, int16_t& y);
// Waits until no finger is on the panel (debounce between screens).
void waitRelease(uint32_t timeoutMs = 1500UL);

inline bool hit(int16_t px, int16_t py, int16_t x, int16_t y, int16_t w, int16_t h) {
    return px >= x && px < (x + w) && py >= y && py < (y + h);
}

// Drawing helpers (draw on any LovyanGFX target: tft() or a sprite)
void drawButton(lgfx::LovyanGFX& g, int16_t x, int16_t y, int16_t w, int16_t h,
                const char* label, uint32_t bg, uint32_t fg, bool pressed = false);
void drawHeader(lgfx::LovyanGFX& g, const char* title, uint32_t bg = kColAccent);

// Blocking full-screen message with a single [EXIT TO ICM67] button (never returns).
void fatalMessage(const char* title, const char* line1, const char* line2 = nullptr);

// Touch list picker. Returns selected index, or -1 when EXIT TO ICM67 was tapped.
int pickFromList(const char* title, const char* const* items, int count, const char* exitLabel = "EXIT TO ICM67");

// Clean exit to normal ICM67 (unmount SD, handoff, esp_restart). Never returns.
void exitToIcm67();

// Runs a standalone body in its own large-stack task (games / engines need > 8 KB).
// Stacks are internal DRAM by default. allowPsramStack: when the largest internal block cannot
// hold the stack PLUS kInternalHeadroom (engine small-mallocs, I2S DMA, audio task), the stack is
// placed in PSRAM instead. That is only passed by engines whose task does SD I/O exclusively via
// the CPU-driven Arduino SPI/FatFS path and never SPI-flash/NVS writes; exitToIcm67() is always
// executed by the internal-stack host task. Failures report free + largest internal/PSRAM blocks.
void runInTask(void (*fn)(void*), const char* name, uint32_t stackBytes, void* arg = nullptr,
               bool allowPsramStack = false);
// Logs free / largest-block internal + PSRAM heap with a tag (Serial).
void logHeap(const char* tag);

} // namespace sa

// Dispatcher called from the very top of setup() (does not return).
void standaloneDispatch(uint8_t target, IcmLinkPort* c6Port, IcmRouter* router);

// Individual standalone entry points (each never returns)
void standaloneFlasherRun(IcmLinkPort* c6Port, IcmRouter* router);
void wisStandaloneRun();
void gameCubeBoyRun();
void gameDoomRun();
void gameOpenLaraRun();

// GAMES submenu helpers for the ICM67 UI (only enabled games are listed)
int         gamesEnabledCount();
const char* gamesEnabledName(int idx);
uint8_t     gamesEnabledTarget(int idx);

// Game launch safety interlock (GAMES only; FLASHER / SAAB WIS are never blocked).
// Allowed when the I-Bus is not connected / not active, OR the car is parked:
//   speedMph == 0 AND (ignition OFF / LOCK / ACC with engine stopped, OR gear == Park).
// Returns false with a short toast text in reason ("SHIFT TO PARK" / "PARK ONLY").
bool        gamesLaunchAllowed(const VehicleStateSnapshot& st, const char*& reason);

#endif // S3_MASTER_GAMES_GAME_BOOT_H
