// =============================================================================
// games/game_overlay.cpp - Unified transparent controller + dual-core DMA presenter
// =============================================================================
#include "game_overlay.h"

#include <esp_heap_caps.h>
#include <LovyanGFX.hpp>

#include "../user_config.h"
#include "../shared_state.h"
#include "../display_hw.h"
#include "game_boot.h"

namespace ov {
namespace {

constexpr int16_t kW = sa::kW;   // 480 (ICM67 native landscape, ICM_LCD_ROTATION)
constexpr int16_t kH = sa::kH;   // 320
constexpr int     kMaxIv = 6;    // overlay x-intervals per row

// ---- Shared control geometry (identical for all three games) -------------------------------
constexpr int16_t kPadCx = 82, kPadCy = 226, kPadR = 66;
constexpr int16_t kACx = 426, kACy = 238, kBCx = 350, kBCy = 274, kAbR = 34;
constexpr int16_t kXCx[3] = { 446, 386, 326 };
constexpr int16_t kXCy[3] = { 160, 178, 206 };
constexpr int16_t kXR = 22;
constexpr int16_t kBarY = TOP_CROP_PIXELS + 4, kBarH = 30, kPillW = 92;
constexpr int16_t kMenuX = 6;
constexpr int16_t kPillX[3] = { kW - 6 - kPillW, kW - 6 - 2 * kPillW - 6, kW - 6 - 3 * kPillW - 12 };

// Overlay paint codes (stored raw in an 8-bit sprite): code -> colour + alpha (0..32)
enum : uint8_t { C_NONE = 0, C_BASE, C_FILL, C_FILL_ON, C_LINE, C_LINE_ON, C_LABEL, C_ARROW, C_ARROW_ON, C_COUNT };
constexpr uint16_t kCodeColor[C_COUNT] = { 0x0000, 0xFFFF, 0xFFFF, 0x9E9F, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0x9E9F };
constexpr uint8_t  kCodeAlpha[C_COUNT] = { 0, 5, 7, 18, 21, 32, 29, 14, 29 };   // /32 (~16%..100%)

enum Kind : uint8_t { K_DPAD, K_CIRCLE, K_PILL };
struct El { Btn id; Kind kind; int16_t x, y, w, h; const char* label; };

El        s_el[B_COUNT];
int       s_nEl = 0;
Layout    s_layout{};
Video     s_video{};
uint16_t* s_buf[2] = { nullptr, nullptr };
volatile int s_backIdx = 0;
volatile int s_frontIdx = 1;
uint16_t* s_xLut = nullptr;
uint16_t* s_yLut = nullptr;
uint8_t*  s_ivN  = nullptr;
uint16_t* s_iv   = nullptr;          // [kH][kMaxIv][2]
LGFX_Sprite* s_ovl = nullptr;        // 480x320 8-bit paint-code layer (PSRAM)
SemaphoreHandle_t s_frontFree  = nullptr;
SemaphoreHandle_t s_frameReady = nullptr;
TaskHandle_t      s_task       = nullptr;
volatile bool     s_run       = false;
volatile bool     s_stopped   = true;
volatile bool     s_pauseReq  = false;
volatile bool     s_paused    = false;
volatile bool     s_forceFull = true;
volatile uint32_t s_held      = 0;
volatile bool     s_menuTap   = false;
volatile uint32_t s_fps       = 0;

inline uint16_t blend565(uint16_t fg, uint16_t bg, uint32_t a32) {
    uint32_t f = (fg | (static_cast<uint32_t>(fg) << 16)) & 0x07E0F81FUL;
    uint32_t b = (bg | (static_cast<uint32_t>(bg) << 16)) & 0x07E0F81FUL;
    uint32_t r = ((f * a32 + b * (32U - a32)) >> 5) & 0x07E0F81FUL;
    return static_cast<uint16_t>(r | (r >> 16));
}

void addEl(Btn id, Kind k, int16_t x, int16_t y, int16_t w, int16_t h, const char* label) {
    if (s_nEl < static_cast<int>(B_COUNT)) s_el[s_nEl++] = El{ id, k, x, y, w, h, label };
}

void buildElements() {
    s_nEl = 0;
    addEl(B_UP, K_DPAD, kPadCx, kPadCy, kPadR, kPadR, nullptr);   // one element for all 4 dirs
    if (s_layout.a) addEl(B_A, K_CIRCLE, kACx, kACy, kAbR, kAbR, s_layout.a);
    if (s_layout.b) addEl(B_B, K_CIRCLE, kBCx, kBCy, kAbR, kAbR, s_layout.b);
    for (int i = 0; i < 3; i++) {
        if (s_layout.x[i]) addEl(static_cast<Btn>(B_X1 + i), K_CIRCLE, kXCx[i], kXCy[i], kXR, kXR, s_layout.x[i]);
    }
    for (int i = 0; i < 3; i++) {
        if (s_layout.pill[i]) addEl(static_cast<Btn>(B_P1 + i), K_PILL, kPillX[i], kBarY, kPillW, kBarH, s_layout.pill[i]);
    }
    addEl(B_MENU, K_PILL, kMenuX, kBarY, kPillW, kBarH, "MENU");
}

// Per-row x-intervals covered by any control bounding box (only these pixels are blended).
void buildIntervals() {
    for (int y = 0; y < kH; y++) {
        uint16_t a0[B_COUNT], a1[B_COUNT];
        int n = 0;
        for (int e = 0; e < s_nEl; e++) {
            const El& el = s_el[e];
            int x0, x1, y0, y1;
            if (el.kind == K_PILL) { x0 = el.x - 1; x1 = el.x + el.w + 1; y0 = el.y - 1; y1 = el.y + el.h + 1; }
            else { x0 = el.x - el.w - 2; x1 = el.x + el.w + 3; y0 = el.y - el.h - 2; y1 = el.y + el.h + 3; }
            if (y < y0 || y >= y1) continue;
            if (x0 < 0) x0 = 0;
            if (x1 > kW) x1 = kW;
            if (x1 <= x0) continue;
            a0[n] = static_cast<uint16_t>(x0); a1[n] = static_cast<uint16_t>(x1); n++;
        }
        for (int i = 1; i < n; i++) {   // sort by start
            const uint16_t s0 = a0[i], s1 = a1[i];
            int j = i - 1;
            while (j >= 0 && a0[j] > s0) { a0[j + 1] = a0[j]; a1[j + 1] = a1[j]; j--; }
            a0[j + 1] = s0; a1[j + 1] = s1;
        }
        int m = 0;
        uint16_t* row = s_iv + y * kMaxIv * 2;
        for (int i = 0; i < n; i++) {
            if (m > 0 && a0[i] <= row[(m - 1) * 2 + 1]) {
                if (a1[i] > row[(m - 1) * 2 + 1]) row[(m - 1) * 2 + 1] = a1[i];
            } else if (m < kMaxIv) {
                row[m * 2] = a0[i]; row[m * 2 + 1] = a1[i]; m++;
            } else {
                row[(m - 1) * 2 + 1] = a1[i];   // overflow: widen the last interval
            }
        }
        s_ivN[y] = static_cast<uint8_t>(m);
    }
}

void drawLabel(LGFX_Sprite& g, const char* s, int16_t cx, int16_t cy, bool big) {
    g.setFont(big ? &fonts::FreeSansBold12pt7b : &fonts::FreeSansBold9pt7b);
    g.setTextDatum(MC_DATUM);
    g.setTextColor(static_cast<uint8_t>(C_LABEL));
    g.drawString(s, cx, cy);
}

// Paints all controls into the code layer for the given held mask (core 0 only).
void renderOverlay(uint32_t held) {
    LGFX_Sprite& g = *s_ovl;
    g.fillScreen(static_cast<uint8_t>(C_NONE));
    for (int e = 0; e < s_nEl; e++) {
        const El& el = s_el[e];
        if (el.kind == K_DPAD) {
            const int cx = el.x, cy = el.y, r = el.w;
            g.fillCircle(cx, cy, r, static_cast<uint8_t>(C_BASE));
            g.drawCircle(cx, cy, r, static_cast<uint8_t>(C_LINE));
            g.drawCircle(cx, cy, r - 1, static_cast<uint8_t>(C_LINE));
            const int a = 20, t = r - 8, in = 22;   // arrow half-width, tip, inner base
            auto arrow = [&](Btn b, int tx, int ty, int bx1, int by1, int bx2, int by2) {
                const bool on = (held & btnMask(b)) != 0U;
                g.fillTriangle(tx, ty, bx1, by1, bx2, by2, static_cast<uint8_t>(on ? C_ARROW_ON : C_ARROW));
            };
            arrow(B_UP,    cx, cy - t, cx - a, cy - in, cx + a, cy - in);
            arrow(B_DOWN,  cx, cy + t, cx - a, cy + in, cx + a, cy + in);
            arrow(B_LEFT,  cx - t, cy, cx - in, cy - a, cx - in, cy + a);
            arrow(B_RIGHT, cx + t, cy, cx + in, cy - a, cx + in, cy + a);
            g.drawCircle(cx, cy, 10, static_cast<uint8_t>(C_LINE));
            continue;
        }
        const bool on = (held & btnMask(el.id)) != 0U;
        if (el.kind == K_CIRCLE) {
            g.fillCircle(el.x, el.y, el.w, static_cast<uint8_t>(on ? C_FILL_ON : C_FILL));
            g.drawCircle(el.x, el.y, el.w, static_cast<uint8_t>(on ? C_LINE_ON : C_LINE));
            g.drawCircle(el.x, el.y, el.w - 1, static_cast<uint8_t>(on ? C_LINE_ON : C_LINE));
            drawLabel(g, el.label, el.x, el.y, el.w >= kAbR);
        } else {
            g.fillRoundRect(el.x, el.y, el.w, el.h, el.h / 2, static_cast<uint8_t>(on ? C_FILL_ON : C_FILL));
            g.drawRoundRect(el.x, el.y, el.w, el.h, el.h / 2, static_cast<uint8_t>(on ? C_LINE_ON : C_LINE));
            drawLabel(g, el.label, el.x + el.w / 2, el.y + el.h / 2, false);
        }
    }
}

uint32_t pollTouch() {
    sa::TouchPt pts[5];
    const uint8_t n = sa::readTouch(pts, 5U);
    uint32_t m = 0;
    for (uint8_t i = 0; i < n; i++) {
        const int x = pts[i].x, y = pts[i].y;
        // D-pad (8-way, diagonals give two bits)
        const int dx = x - kPadCx, dy = y - kPadCy, d2 = dx * dx + dy * dy;
        if (d2 <= (kPadR + 24) * (kPadR + 24) && x < 200 && y > kBarY + kBarH) {
            if (d2 >= 12 * 12) {
                if (dy < 0 && -dy * 5 > abs(dx) * 2) m |= btnMask(B_UP);
                if (dy > 0 &&  dy * 5 > abs(dx) * 2) m |= btnMask(B_DOWN);
                if (dx < 0 && -dx * 5 > abs(dy) * 2) m |= btnMask(B_LEFT);
                if (dx > 0 &&  dx * 5 > abs(dy) * 2) m |= btnMask(B_RIGHT);
            }
            continue;
        }
        // Pills (top bar)
        bool used = false;
        for (int e = 0; e < s_nEl && !used; e++) {
            const El& el = s_el[e];
            if (el.kind == K_PILL && sa::hit(x, y, el.x - 4, el.y - 6, el.w + 8, el.h + 14)) { m |= btnMask(el.id); used = true; }
        }
        if (used) continue;
        // Circles: nearest within radius + 12 (normalised)
        int best = -1;
        int32_t bestScore = INT32_MAX;
        for (int e = 0; e < s_nEl; e++) {
            const El& el = s_el[e];
            if (el.kind != K_CIRCLE) continue;
            const int ex = x - el.x, ey = y - el.y, rr = el.w + 12;
            const int32_t dd = ex * ex + ey * ey;
            if (dd > rr * rr) continue;
            const int32_t score = (dd * 1024) / (rr * rr);
            if (score < bestScore) { bestScore = score; best = e; }
        }
        if (best >= 0) m |= btnMask(s_el[best].id);
    }
    return m;
}

// DisplayHw strip callback (core 0): scale the front frame + blend the overlay in place.
void composeStrip(LGFX_Sprite& sp, int16_t stripY, int16_t stripH, void* ctx) {
    const uint16_t* front = static_cast<const uint16_t*>(ctx);
    uint16_t* buf = static_cast<uint16_t*>(sp.getBuffer());
    const Video& v = s_video;
    const uint16_t bgS = __builtin_bswap16(v.bg565);
    const uint8_t* ovl = static_cast<const uint8_t*>(s_ovl->getBuffer());
    for (int16_t r = 0; r < stripH; r++) {
        const int16_t y = static_cast<int16_t>(stripY + r);
        uint16_t* dst = buf + r * kW;
        if (y >= v.dstY && y < v.dstY + v.dstH) {
            const uint16_t* src = front + static_cast<int32_t>(s_yLut[y - v.dstY]) * v.srcW;
            int x = 0;
            for (; x < v.dstX; x++) dst[x] = bgS;
            uint16_t* d = dst + v.dstX;
            for (int i = 0; i < v.dstW; i++) d[i] = __builtin_bswap16(src[s_xLut[i]]);
            for (x = v.dstX + v.dstW; x < kW; x++) dst[x] = bgS;
        } else {
            for (int x = 0; x < kW; x++) dst[x] = bgS;
        }
        const uint8_t n = s_ivN[y];
        if (n == 0) continue;
        const uint16_t* iv = s_iv + y * kMaxIv * 2;
        const uint8_t* orow = ovl + y * kW;
        for (uint8_t k = 0; k < n; k++) {
            for (int x = iv[k * 2]; x < iv[k * 2 + 1]; x++) {
                const uint8_t c = orow[x];
                if (c == C_NONE || c >= C_COUNT) continue;
                const uint16_t base = __builtin_bswap16(dst[x]);
                dst[x] = __builtin_bswap16(blend565(kCodeColor[c], base, kCodeAlpha[c]));
            }
        }
    }
}

void presenterTask(void* arg) {
    (void)arg;
    uint32_t prevHeld = 0xFFFFFFFFUL;
    uint32_t prevMenu = 0;
    uint32_t frames = 0, fpsT0 = millis();
    while (s_run) {
        if (s_pauseReq) {
            s_paused = true;
            vTaskDelay(pdMS_TO_TICKS(10));
            continue;
        }
        s_paused = false;
        const bool newFrame = xSemaphoreTake(s_frameReady, pdMS_TO_TICKS(30)) == pdTRUE;
        if (s_pauseReq) {                       // paused while waiting: keep the frame for later
            if (newFrame) xSemaphoreGive(s_frameReady);
            continue;
        }
        const uint32_t h = pollTouch();
        const uint32_t menuNow = h & btnMask(B_MENU);
        if (menuNow && !prevMenu) s_menuTap = true;
        prevMenu = menuNow;
        s_held = h;
        bool dirty = newFrame || s_forceFull;
        if (h != prevHeld) { prevHeld = h; renderOverlay(h); dirty = true; }
        if (dirty) {
            s_forceFull = false;
            FrameRenderTimings t{};
            g_displayHw.renderDirtyStrips(g_displayHw.allStripsMask(), composeStrip, s_buf[s_frontIdx], t);
            frames++;
        }
        if (newFrame) xSemaphoreGive(s_frontFree);
        const uint32_t now = millis();
        if (now - fpsT0 >= 1000UL) { s_fps = frames; frames = 0; fpsT0 = now; }
        vTaskDelay(1);   // idle task on core 0 always runs (task watchdog stays fed)
    }
    s_stopped = true;
    vTaskDelete(nullptr);
}

void* allocFrame(size_t bytes, bool preferInternal) {
    void* p = nullptr;
    if (preferInternal && heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT) > bytes + 40000U) {
        p = heap_caps_calloc(1, bytes, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    }
    if (!p) p = heap_caps_calloc(1, bytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    return p;
}

} // namespace

bool begin(const Layout& layout, const Video& video, bool preferInternal) {
    if (s_run) return true;
    s_layout = layout;
    s_video  = video;
    const size_t fb = static_cast<size_t>(video.srcW) * video.srcH * 2U;
    s_buf[0] = static_cast<uint16_t*>(allocFrame(fb, preferInternal));
    s_buf[1] = static_cast<uint16_t*>(allocFrame(fb, preferInternal));
    s_xLut   = static_cast<uint16_t*>(heap_caps_malloc(video.dstW * 2, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
    s_yLut   = static_cast<uint16_t*>(heap_caps_malloc(video.dstH * 2, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
    s_ivN    = static_cast<uint8_t*>(heap_caps_calloc(kH, 1, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
    s_iv     = static_cast<uint16_t*>(heap_caps_calloc(kH * kMaxIv * 2, 2, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
    if (!s_buf[0] || !s_buf[1] || !s_xLut || !s_yLut || !s_ivN || !s_iv || !g_displayHw.spriteReady()) return false;
    for (int i = 0; i < video.dstW; i++) s_xLut[i] = static_cast<uint16_t>((static_cast<int32_t>(i) * video.srcW) / video.dstW);
    for (int i = 0; i < video.dstH; i++) s_yLut[i] = static_cast<uint16_t>((static_cast<int32_t>(i) * video.srcH) / video.dstH);
    s_ovl = new LGFX_Sprite(&sa::tft());
    s_ovl->setPsram(true);
    s_ovl->setColorDepth(8);
    if (!s_ovl->createSprite(kW, kH)) return false;
    buildElements();
    buildIntervals();
    renderOverlay(0);
    s_frontFree  = xSemaphoreCreateBinary();
    s_frameReady = xSemaphoreCreateBinary();
    if (!s_frontFree || !s_frameReady) return false;
    xSemaphoreGive(s_frontFree);
    s_backIdx = 0;
    s_frontIdx = 1;
    s_held = 0;
    s_menuTap = false;
    s_pauseReq = false;
    s_forceFull = true;
    s_run = true;
    s_stopped = false;
    if (xTaskCreatePinnedToCore(presenterTask, "SA_Present", 6144, nullptr, 6, &s_task, 0) != pdPASS) {
        s_run = false;
        s_stopped = true;
        return false;
    }
    return true;
}

uint16_t* back() { return s_buf[s_backIdx]; }

bool canSubmit() { return s_frontFree && uxSemaphoreGetCount(s_frontFree) > 0; }

void submit(bool wait) {
    if (!s_run) return;
    if (xSemaphoreTake(s_frontFree, wait ? pdMS_TO_TICKS(200) : 0) != pdTRUE) return;
    s_frontIdx = s_backIdx;
    s_backIdx ^= 1;
    xSemaphoreGive(s_frameReady);
}

uint32_t held() { return s_held; }

bool takeMenuTap() {
    if (!s_menuTap) return false;
    s_menuTap = false;
    return true;
}

void pause() {
    if (!s_run) return;
    s_pauseReq = true;
    const uint32_t t0 = millis();
    while (!s_paused && (millis() - t0) < 600UL) vTaskDelay(pdMS_TO_TICKS(2));
    s_held = 0;
}

void resume() {
    if (!s_run) return;
    sa::waitRelease();
    s_menuTap = false;
    s_forceFull = true;
    s_pauseReq = false;
}

void end() {
    if (!s_run) return;
    s_run = false;
    const uint32_t t0 = millis();
    while (!s_stopped && (millis() - t0) < 500UL) vTaskDelay(pdMS_TO_TICKS(2));
}

uint32_t presentedFps() { return s_fps; }

int menu(const char* title, const char* const* items, int n, bool keepPaused) {
    pause();
    const int sel = sa::pickFromList(title, items, n, "RESUME");
    if (!keepPaused) resume();
    return sel;
}

} // namespace ov
