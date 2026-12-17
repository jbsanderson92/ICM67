// =============================================================================
// games/game_overlay.h - Unified transparent touch controller + dual-core DMA presenter
// -----------------------------------------------------------------------------
// One module shared by Cube Boy, DOOM and OpenLara:
//  * Orientation lock: every game draws through ICM67's own DisplayHw (setRotation(
//    ICM_LCD_ROTATION) = landscape 480x320, same as normal ICM67). Games never rotate.
//  * Presenter: the game (core 1) renders its native RGB565 frame into back(); submit()
//    swaps it to the front buffer. A core-0 task scales it into ICM67's verified ping-pong
//    DMA strips (DisplayHw::renderDirtyStrips -> pushImageDMA @ LCD_SPI_WRITE_FREQ) and
//    alpha-blends the controller overlay into the strip buffer before each DMA push, so
//    the controls never flicker and the game stays visible underneath.
//  * Controls: identical translucent 8-way D-pad (left), A/B circles + up to three compact
//    secondary circles (right), slim top pills (MENU left, up to three game pills right).
//    Multi-touch (up to 5 FT5x06 points) is read on core 0 every presented frame.
// =============================================================================
#ifndef S3_MASTER_GAMES_GAME_OVERLAY_H
#define S3_MASTER_GAMES_GAME_OVERLAY_H

#include <Arduino.h>

namespace ov {

enum Btn : uint8_t {
    B_UP = 0, B_DOWN, B_LEFT, B_RIGHT,   // 8-way D-pad (diagonals = two bits)
    B_A, B_B,                            // primary circles
    B_X1, B_X2, B_X3,                    // compact secondary circles (game specific)
    B_P1, B_P2, B_P3,                    // top-right pills (P1 = rightmost)
    B_MENU,                              // top-left pill
    B_COUNT
};

inline uint32_t btnMask(Btn b) { return 1UL << static_cast<uint8_t>(b); }

struct Layout {
    const char* a;          // label of A (nullptr = hidden)
    const char* b;
    const char* x[3];       // secondary circles X1..X3
    const char* pill[3];    // top-right pills P1..P3
};

struct Video {
    int16_t  srcW, srcH;    // native game frame
    int16_t  dstX, dstY;    // placement inside ICM67's native 480x320 landscape screen
    int16_t  dstW, dstH;    // scaled size (nearest-neighbour LUT)
    uint16_t bg565;         // border colour (native RGB565)
};

// Starts the core-0 presenter. preferInternal: put the two frame buffers in internal SRAM
// when enough remains (fast scaling reads), otherwise OPI PSRAM.
bool      begin(const Layout& layout, const Video& video, bool preferInternal);
uint16_t* back();                 // native RGB565 frame the game renders into (srcW * srcH)
bool      canSubmit();            // true when the front buffer is free (non-blocking frame skip)
void      submit(bool wait);      // publish back() as the next front frame
uint32_t  held();                 // bitmask of held controls (ov::btnMask(B_x))
bool      takeMenuTap();          // MENU press edge (cleared on read)
void      pause();                // stop presenting (game draws a menu with sa:: helpers)
void      resume();               // restart presenting with a full redraw
void      end();                  // stop the presenter task (before exit / reboot)
uint32_t  presentedFps();
// Unified in-game menu: pauses, sa::pickFromList(title, items, n, "RESUME"), resumes unless
// keepPaused. Returns the selected index or -1 for RESUME.
int       menu(const char* title, const char* const* items, int n, bool keepPaused = false);

} // namespace ov

#endif // S3_MASTER_GAMES_GAME_OVERLAY_H
