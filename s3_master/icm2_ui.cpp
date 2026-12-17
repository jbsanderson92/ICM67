#include "icm2_ui.h"
#include "ui_theme.h"
#include "dtc_decoder.h"
#include "usb_slcan_cli.h"
#include "psram_ring.h"
#include "err_notify.h"
#include "dash_can_ctrl.h"
#include "tech2_mode.h"
#include "flasher/flasher_pkg.h"      // espTECH32 > FLASHER back-end (global scope)
#include "flasher/flasher_engine.h"
#include "usb_sd_app/usb_sd_app.h"    // espTECH32 > USB SD DRIVE (standalone MSC app)
#include "boot_handoff.h"              // unified soft-reboot handoff (FLASHER / SAAB WIS / GAMES)
#include "games/game_boot.h"
#include "wis/wis_mode.h"
#include "sas_card_helper.h"
#include "icm2_coexist.h"
#include "ui_font_24.h"
#include "ui_font_30.h"
#include "ui_font_46.h"
#include <Preferences.h>
#include <esp_heap_caps.h>
#include <esp_timer.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

namespace {

// Native 8-bit anti-aliased LovyanGFX VLW fonts (loaded once in initIcm2Ui, drawn at setTextSize(1.0))
lgfx::PointerWrapper g_vlwWrap24;
lgfx::PointerWrapper g_vlwWrap30;
lgfx::PointerWrapper g_vlwWrap46;
lgfx::VLWfont        g_font24;
lgfx::VLWfont        g_font30;
lgfx::VLWfont        g_font46;

// Zero-overhead strip-local canvas adapter: maps virtual 480x320 coordinates into the
// active 480x32 internal-SRAM DMA strip, performs fast Y-culling before any drawing or
// UTF-8 metric scan, and tracks active font/datum/color to avoid redundant VLW setup.
class StripCanvas {
public:
    StripCanvas(LGFX_Sprite& sp, int16_t stripY, int16_t stripH)
        : sp_(sp),
          stripY_(stripY),
          stripH_(stripH),
          clipY0_(stripY),
          clipY1_(static_cast<int16_t>(stripY + stripH)),
          activeFont_(sp.getFont()),
          datum_(sp.getTextDatum()) {
        sp_.setTextSize(1.0f, 1.0f);
        sp_.setClipRect(0, 0, ICM_LCD_WIDTH, stripH_);
    }

    bool intersectsY(int y, int h) const {
        return !clipEmpty_ && (h > 0) && ((y + h) > clipY0_) && (y < clipY1_);
    }

    void setTextSize(float sx, float sy) {
        if (sx != sizeX_ || sy != sizeY_) {
            sizeX_ = sx;
            sizeY_ = sy;
            sp_.setTextSize(sx, sy);
        }
    }

    void setTextDatum(lgfx::textdatum_t d) {
        if (d != datum_) {
            datum_ = d;
            sp_.setTextDatum(d);
        }
    }

    void setTextDatum(uint8_t d) {
        setTextDatum(static_cast<lgfx::textdatum_t>(d));
    }

    void setTextColor(uint32_t fg) {
        if (!textColSet_ || fg != textCol_) {
            textColSet_ = true;
            textCol_    = fg;
            sp_.setTextColor(fg);
        }
    }

    void setClipRect(int x, int y, int w, int h) {
        int cy0 = (y > stripY_) ? y : stripY_;
        int cy1 = ((y + h) < (stripY_ + stripH_)) ? (y + h) : (stripY_ + stripH_);
        int cx0 = (x > 0) ? x : 0;
        int cx1 = ((x + w) < ICM_LCD_WIDTH) ? (x + w) : ICM_LCD_WIDTH;
        if (cy1 <= cy0 || cx1 <= cx0) {
            clipEmpty_ = true;
            clipY0_    = 0;
            clipY1_    = 0;
            return;
        }
        clipEmpty_ = false;
        clipY0_    = static_cast<int16_t>(cy0);
        clipY1_    = static_cast<int16_t>(cy1);
        sp_.setClipRect(cx0, cy0 - stripY_, cx1 - cx0, cy1 - cy0);
    }

    void clearClipRect() {
        clipEmpty_ = false;
        clipY0_    = stripY_;
        clipY1_    = static_cast<int16_t>(stripY_ + stripH_);
        sp_.setClipRect(0, 0, ICM_LCD_WIDTH, stripH_);
    }

    void fillRect(int x, int y, int w, int h, uint32_t col) {
        if (w <= 0 || !intersectsY(y, h)) return;
        sp_.fillRect(x, y - stripY_, w, h, col);
    }

    void drawRect(int x, int y, int w, int h, uint32_t col) {
        if (w <= 0 || !intersectsY(y, h)) return;
        sp_.drawRect(x, y - stripY_, w, h, col);
    }

    void fillRoundRect(int x, int y, int w, int h, int r, uint32_t col) {
        if (w <= 0 || !intersectsY(y, h)) return;
        sp_.fillRoundRect(x, y - stripY_, w, h, r, col);
    }

    void drawRoundRect(int x, int y, int w, int h, int r, uint32_t col) {
        if (w <= 0 || !intersectsY(y, h)) return;
        sp_.drawRoundRect(x, y - stripY_, w, h, r, col);
    }

    void drawFastHLine(int x, int y, int w, uint32_t col) {
        if (w <= 0 || !intersectsY(y, 1)) return;
        sp_.drawFastHLine(x, y - stripY_, w, col);
    }

    void drawFastVLine(int x, int y, int h, uint32_t col) {
        if (!intersectsY(y, h)) return;
        sp_.drawFastVLine(x, y - stripY_, h, col);
    }

    void drawLine(int x0, int y0, int x1, int y1, uint32_t col) {
        const int minY = (y0 < y1) ? y0 : y1;
        const int maxY = (y0 > y1) ? y0 : y1;
        if (!intersectsY(minY, maxY - minY + 1)) return;
        sp_.drawLine(x0, y0 - stripY_, x1, y1 - stripY_, col);
    }

    void drawWideLine(int x0, int y0, int x1, int y1, float r, uint32_t col) {
        const int pad  = static_cast<int>(ceilf(r)) + 2;
        const int minY = ((y0 < y1) ? y0 : y1) - pad;
        const int maxY = ((y0 > y1) ? y0 : y1) + pad;
        if (!intersectsY(minY, maxY - minY + 1)) return;
        sp_.drawWideLine(x0, y0 - stripY_, x1, y1 - stripY_, r, col);
    }

    void drawWedgeLine(int x0, int y0, int x1, int y1, float r0, float r1, uint32_t col) {
        const int pad  = static_cast<int>(ceilf(fmaxf(r0, r1))) + 2;
        const int minY = ((y0 < y1) ? y0 : y1) - pad;
        const int maxY = ((y0 > y1) ? y0 : y1) + pad;
        if (!intersectsY(minY, maxY - minY + 1)) return;
        sp_.drawWedgeLine(x0, y0 - stripY_, x1, y1 - stripY_, r0, r1, col);
    }

    void fillRectAlpha(int x, int y, int w, int h, uint8_t alpha, uint32_t col) {
        if (w <= 0 || h <= 0 || alpha == 0U || !intersectsY(y, h)) return;
        const int y0 = max<int>(y, clipY0_);
        const int y1 = min<int>(y + h, clipY1_);
        if (y1 > y0) {
            sp_.fillRectAlpha(x, y0 - stripY_, w, y1 - y0, alpha, col);
        }
    }

    void drawCircle(int x, int y, int r, uint32_t col) {
        if (!intersectsY(y - r, r * 2 + 1)) return;
        sp_.drawCircle(x, y - stripY_, r, col);
    }

    void fillCircle(int x, int y, int r, uint32_t col) {
        if (!intersectsY(y - r, r * 2 + 1)) return;
        sp_.fillCircle(x, y - stripY_, r, col);
    }

    int textWidth(const char* txt, const lgfx::IFont* font) {
        if (!txt || txt[0] == '\0') return 0;
        if (font && font != activeFont_) {
            sp_.setFont(font);
            activeFont_ = font;
        }
        return static_cast<int>(sp_.textWidth(txt));
    }

    void fillTriangle(int x0, int y0, int x1, int y1, int x2, int y2, uint32_t col) {
        const int minY = (y0 < y1) ? ((y0 < y2) ? y0 : y2) : ((y1 < y2) ? y1 : y2);
        const int maxY = (y0 > y1) ? ((y0 > y2) ? y0 : y2) : ((y1 > y2) ? y1 : y2);
        if (!intersectsY(minY, maxY - minY + 1)) return;
        sp_.fillTriangle(x0, y0 - stripY_, x1, y1 - stripY_, x2, y2 - stripY_, col);
    }

    void drawString(const char* txt, int x, int y, const lgfx::IFont* font) {
        if (clipEmpty_ || !txt || txt[0] == '\0') return;
        const int fh = conservativeFontHeight(font);
        int yTop = y - 6;
        int yBot = y + fh + 6;
        if ((datum_ & lgfx::middle_left) != 0) {
            const int half = fh / 2 + 6;
            yTop = y - half;
            yBot = y + half;
        } else if ((datum_ & lgfx::bottom_left) != 0) {
            yTop = y - fh - 6;
            yBot = y + 4;
        } else if ((datum_ & lgfx::baseline_left) != 0) {
            yTop = y - fh - 6;
            yBot = y + 14;
        }
        if (yBot <= clipY0_ || yTop >= clipY1_) return;

        if (font && font != activeFont_) {
            sp_.setFont(font);
            activeFont_ = font;
        }
        sp_.drawString(txt, x, y - stripY_);
    }

    LGFX_Sprite& rawSprite() { return sp_; }
    int16_t      stripY() const { return stripY_; }
    int16_t      stripH() const { return stripH_; }

    void resyncAfterDirectSpriteDraw() {
        activeFont_ = nullptr;
        datum_      = static_cast<lgfx::textdatum_t>(0xFF);
        textColSet_ = false;
        sizeX_      = 0.0f;
        sizeY_      = 0.0f;
        clearClipRect();
        sp_.setTextSize(1.0f, 1.0f);
    }

private:
    static int conservativeFontHeight(const lgfx::IFont* font) {
        if (font == &g_font46)      return 54;
        if (font == &g_font30)      return 36;
        if (font == &g_font24)      return 30;
        if (font == &fonts::Font4) return 28;
        if (font == &fonts::Font2) return 18;
        if (font == &fonts::Font0) return 10;
        return 56;
    }

    LGFX_Sprite&       sp_;
    int16_t            stripY_;
    int16_t            stripH_;
    int16_t            clipY0_;
    int16_t            clipY1_;
    bool               clipEmpty_  = false;
    const lgfx::IFont* activeFont_ = nullptr;
    lgfx::textdatum_t  datum_      = lgfx::top_left;
    uint32_t           textCol_    = 0;
    bool               textColSet_ = false;
    float              sizeX_      = 1.0f;
    float              sizeY_      = 1.0f;
};

// =============================================================================
// GLOBAL TOP CROP & LAYOUT GEOMETRY (RESPECTS TOP_CROP_PIXELS GLOBALLY)
// =============================================================================
constexpr int UI_TOP          = TOP_CROP_PIXELS; // Default 15 px pitch-black bezel crop
constexpr int UI_FOOT_H       = DisplayHw::kBottomNavDockH; // 78 px zone for 73 px [ < ] / [ > ] buttons
constexpr int UI_MODAL_TOP    = UI_TOP;          // 15
constexpr int UI_CONTENT_TOP  = UI_TOP;          // 15 (top SID dock removed; content starts at UI_TOP)
constexpr int UI_BODY_BOT     = ICM_LCD_HEIGHT - UI_FOOT_H; // 242 (top of bottom nav button band)
constexpr int UI_MODAL_H      = UI_BODY_BOT - UI_MODAL_TOP; // 227
constexpr int UI_CONTENT_H    = UI_BODY_BOT - UI_CONTENT_TOP; // 227
constexpr int UI_SUB_H        = DisplayHw::kTopSubHeaderH; // 28 px (y=15..43, Strip 0)
constexpr int UI_SUB_BODY_TOP = UI_CONTENT_TOP + UI_SUB_H; // 43 (199 px custom body: 43..242; 277 px list: 43..320)
constexpr int UI_ERR_TOAST_Y   = UI_TOP;                   // 15 (top strip overlay for active ERR toasts)
constexpr int UI_ERR_TOAST_H   = UI_SUB_H;                 // 28
constexpr int UI_ERR_TOAST_BOT = UI_ERR_TOAST_Y + UI_ERR_TOAST_H; // 43

constexpr int ROW_H                 = 40;
constexpr int ROW_H_HOME            = 42;
constexpr int SCROLLBAR_W           = 12;
constexpr int MENU_BOTTOM_FOOTER_PX = 80;              // 50-100 px clear zone above bottom LCD bezel
constexpr int LIST_BOTTOM_PAD       = UI_FOOT_H + 8;   // 86 px bottom scroll padding for Dash Controls
constexpr uint32_t NAV_HIGHLIGHT_MIN_MS      = 130UL;
constexpr uint32_t NAV_RIGHT_TAP_MAX_MS      = 350UL;  // Release < 350 ms on bottom [ > ] -> normal navigation
constexpr uint32_t NAV_RIGHT_CLEAR_HOLD_MS   = 3000UL; // Hold >= 3000 ms on bottom [ > ] -> SID CLEAR
constexpr uint32_t NAV_RIGHT_DONE_PULSE_MS   = 450UL;  // Brief completion pulse on bottom [ > ] after SID CLEAR
constexpr uint32_t NAV_BACK_TRIPLE_WINDOW_MS   = 900UL;  // Rolling window for Main Menu [ < ] triple-tap
constexpr uint32_t NAV_BACK_TRIPLE_GAP_MS      = 450UL;  // Max inter-tap gap for Main Menu [ < ] triple-tap
constexpr uint8_t  NAV_BACK_TRIPLE_COUNT       = 3U;
constexpr uint32_t SWIPE_EDGE_GLOW_MS          = 320UL;  // Smooth swipe-edge glow fade duration
constexpr int      SWIPE_EDGE_GLOW_W           = 20;     // Width of swipe-edge gradient bar
constexpr int      SWIPE_EDGE_HOLD_W           = 32;     // Right-edge 3s SID CLEAR hold strip width
constexpr int      SWIPE_EDGE_HOLD_X           = ICM_LCD_WIDTH - SWIPE_EDGE_HOLD_W; // 448..479
constexpr uint32_t SWIPE_BACK_TRIPLE_WINDOW_MS = 1800UL; // Rolling window for Main Menu triple swipe right
constexpr uint32_t SWIPE_BACK_TRIPLE_GAP_MS    = 850UL;  // Max gap between swipes for Main Menu queue clear

// Main Menu 7-Card Swipeable Gauge Carousel geometry (ONLY rendered on SCR_HOME; zero pagination dots)
constexpr int HOME_GAUGE_Y    = UI_CONTENT_TOP + 3; // 18 (shifted upward into reclaimed top space)
constexpr int HOME_GAUGE_H    = 96;                 // 18..114 (+12 px taller gauge cards)
constexpr int HOME_LIST_Y     = HOME_GAUGE_Y + HOME_GAUGE_H + 6; // 120 (200 px list viewport to y=320)
constexpr uint8_t HOME_GAUGE_CARD_COUNT = 7U;

// Footer Dock ([ < ] resizable on left | Full-Width Menu + Conditional Pills | [ > ] resizable on right)
constexpr int FOOT_BTN_Y      = UI_BODY_BOT + 2;
constexpr int FOOT_BTN_H      = DisplayHw::kClampedNavBtnH; // User-resizable in user_config.h (default 73 px)
constexpr int FOOT_BACK_X     = 6;
constexpr int FOOT_BACK_W     = DisplayHw::kClampedNavBtnW; // User-resizable in user_config.h (default 76 px)
constexpr int FOOT_NEXT_W     = DisplayHw::kClampedNavBtnW;
constexpr int FOOT_NEXT_X     = ICM_LCD_WIDTH - 6 - FOOT_NEXT_W;
constexpr int FOOT_PILL_Y     = ICM_LCD_HEIGHT - 24; // 296
constexpr int FOOT_PILL_H     = 20;              // 296..316 (unobtrusive conditional pills)

// Display & Over-Temp Guard bitmasks (persisted in S3 NVS)
enum DisplayGuardFlags : uint8_t {
    ICM_DISP_AUTO_DIM_SYNC  = (1U << 0),
    ICM_DISP_OVERTEMP_GUARD = (1U << 1),
    ICM_DISP_NIGHT_SCR_OFF  = (1U << 2),
    ICM_DISP_REV_SCR_OFF    = (1U << 3),
    ICM_DISP_CRC_ALERTS     = (1U << 4)
};

constexpr uint8_t DEFAULT_DISP_GUARD_FLAGS =
    (ENABLE_AUTO_DIM_SYNC_DEF ? ICM_DISP_AUTO_DIM_SYNC : 0U) |
    (ENABLE_OVERTEMP_GUARD_DEF ? ICM_DISP_OVERTEMP_GUARD : 0U) |
    (ENABLE_NIGHT_SCR_OFF_DEF ? ICM_DISP_NIGHT_SCR_OFF : 0U) |
    (ENABLE_REV_SCR_OFF_DEF ? ICM_DISP_REV_SCR_OFF : 0U) |
    ICM_DISP_CRC_ALERTS;

// Fixed semantic alert, OEM charcoal surface, & bezel colors
constexpr uint32_t COL_BLACK        = 0x000000UL;
constexpr uint32_t COL_WHITE        = 0xFFFFFFUL;
constexpr uint32_t COL_AMBER        = 0xFFB000UL;
constexpr uint32_t COL_SAAB_ORANGE  = 0xFF7A00UL; // Vibrant blinker glow
constexpr uint32_t COL_BLINK_YELLOW = 0xFFE000UL; // High-contrast yellow turn-signal / hazard blink on < / >
constexpr uint32_t COL_RED          = 0xFF3434UL;
constexpr uint32_t COL_BOOST_RED    = 0xFF1818UL; // Bright redline alert when boost > 15.0 PSI
constexpr uint32_t COL_EMERALD      = 0x18D860UL;
constexpr uint32_t COL_CYAN         = 0x00C8FFUL;
constexpr uint32_t COL_VIOLET       = 0xA855F7UL;
constexpr uint32_t COL_SLATE_BG     = 0x121820UL;
constexpr uint32_t COL_SLATE_BD     = 0x3A4858UL;
constexpr uint32_t COL_SLATE_TX     = 0xC8D6E5UL;
constexpr uint32_t COL_TT_DIM       = 0x263240UL;
constexpr uint32_t COL_OEM_CHARCOAL = 0x181E24UL; // Saab 9-3 matte charcoal switch face
constexpr uint32_t COL_OEM_PRESS    = 0x11161BUL; // Recessed pressed charcoal
constexpr uint32_t COL_OEM_TOP_BEV  = 0x35414EUL; // Subtle upper bevel highlight
constexpr uint32_t COL_OEM_BOT_BEV  = 0x090C10UL; // Subtle lower bevel shadow
constexpr uint32_t COL_OEM_WELL     = 0x0B0F14UL; // Recessed bezel well

// Theme editor geometry (reclaimed SubHeader body y=43..242)
constexpr int THEME_PILL_Y     = UI_SUB_BODY_TOP + 6; // 49
constexpr int THEME_PILL_H     = 28;
constexpr int THEME_PILL_W     = 72;
constexpr int THEME_PILL_GAP   = 5;
constexpr int THEME_PILL_X0    = 10;

constexpr int THEME_SL_X       = 104;
constexpr int THEME_SL_W       = 362;
constexpr int THEME_SL_ROW_H   = 30;
constexpr int THEME_SL_GAP     = 5;
constexpr int THEME_SL_Y0      = THEME_PILL_Y + THEME_PILL_H + 8; // 85

constexpr int THEME_ACT_Y      = THEME_SL_Y0 + 3 * (THEME_SL_ROW_H + THEME_SL_GAP) + 3; // 193
constexpr int THEME_ACT_H      = ((UI_BODY_BOT - THEME_ACT_Y - 2) < 44)
                                     ? (((UI_BODY_BOT - THEME_ACT_Y - 2) > 26) ? (UI_BODY_BOT - THEME_ACT_Y - 2) : 26)
                                     : 44;

// Shared Window Controls two-column widget geometry + OEM Dash Controls virtual scroll height
constexpr int WIN_WIDGET_SCREEN_X = 12;
constexpr int WIN_WIDGET_SCREEN_Y = UI_SUB_BODY_TOP + 20; // 63 (centered inside 43..242)
constexpr int WIN_WIDGET_H        = ((UI_BODY_BOT - WIN_WIDGET_SCREEN_Y - 3) < 158)
                                        ? (UI_BODY_BOT - WIN_WIDGET_SCREEN_Y - 3)
                                        : 158;
constexpr int WIN_WIDGET_SCREEN_W = ICM_LCD_WIDTH - 24;  // 456
constexpr int DASH_WIN_OFFSET_Y   = 192;
constexpr int DASH_CONTENT_H      = 524; // Dash Switches -> Window Controls -> START & TRUNK
constexpr int DASH_TOTAL_H        = DASH_CONTENT_H + LIST_BOTTOM_PAD;

// Date/Time, Logging & Passthrough reclaimed body geometry (UI_SUB_BODY_TOP=43 .. UI_BODY_BOT=242)
constexpr int DATETIME_LIVE_Y  = UI_SUB_BODY_TOP + 12; // 55
constexpr int DATETIME_CARD_Y  = UI_SUB_BODY_TOP + 26; // 69
constexpr int DATETIME_CARD_H  = 112;                  // 69..181
constexpr int DATETIME_ACT_Y   = UI_BODY_BOT - 42;     // 200
constexpr int LOG_CARD_Y       = UI_SUB_BODY_TOP + 6;  // 49
constexpr int LOG_CARD_H       = 50;                   // 49..99
constexpr int LOG_BTN_GY0      = LOG_CARD_Y + LOG_CARD_H + 8; // 107
constexpr int LOG_BTN_H        = 42;
constexpr int LOG_BTN_GAP      = 6;
constexpr int LOG_FLUSH_Y      = UI_BODY_BOT - 34;     // 208
constexpr int PT_OPT_Y0        = UI_SUB_BODY_TOP + 22; // 65
constexpr int PT_OPT_STEP      = 48;
constexpr int PT_OPT_H         = 42;

// GoCAN DTC expanded list & bottom action row (between < and >)
constexpr int GOCAN_LIST_TOP   = UI_SUB_BODY_TOP + 2;                      // 45 (up from 75)
constexpr int GOCAN_LIST_BOT   = UI_BODY_BOT - 2;                          // 240
constexpr int GOCAN_LIST_VIS_H = GOCAN_LIST_BOT - GOCAN_LIST_TOP;          // 195
constexpr int GOCAN_BTN_Y      = FOOT_BTN_Y;                               // 244
constexpr int GOCAN_BTN_H      = (FOOT_BTN_H < 47) ? FOOT_BTN_H : 47;      // 47 (clears pills @ y=296)
constexpr int GOCAN_SCAN_X     = FOOT_BACK_X + FOOT_BACK_W + 10;           // 92
constexpr int GOCAN_BTN_GAP    = 8;
constexpr int GOCAN_BTN_W      = ((FOOT_NEXT_X - 10) - GOCAN_SCAN_X - GOCAN_BTN_GAP) / 2; // 144
constexpr int GOCAN_CLEAR_X    = GOCAN_SCAN_X + GOCAN_BTN_W + GOCAN_BTN_GAP;              // 244

// Full-screen PUSH START LAUNCH button geometry (respects TOP_CROP_PIXELS, omits SID dock)
constexpr int LAUNCH_BTN_X     = 44;
constexpr int LAUNCH_BTN_Y     = UI_MODAL_TOP + 40; // 55
constexpr int LAUNCH_BTN_W     = ICM_LCD_WIDTH - 88; // 392
constexpr int LAUNCH_BTN_H     = ((UI_BODY_BOT - LAUNCH_BTN_Y - 6) < 170)
                                     ? (UI_BODY_BOT - LAUNCH_BTN_Y - 6)
                                     : 170;

// ESP32 Tech 2 Launch & Reboot Confirmation Modal geometry
constexpr int T2_MODAL_X        = 28;
constexpr int T2_MODAL_Y        = 48;
constexpr int T2_MODAL_W        = ICM_LCD_WIDTH - 56; // 424
constexpr int T2_MODAL_H        = 226;
constexpr int T2_MODAL_BTN_Y    = T2_MODAL_Y + 158;   // 206
constexpr int T2_MODAL_BTN_H    = 50;
constexpr int T2_MODAL_BTN_W    = 186;
constexpr int T2_MODAL_CANCEL_X = T2_MODAL_X + 18;    // 46
constexpr int T2_MODAL_OK_X     = T2_MODAL_X + T2_MODAL_W - 18 - T2_MODAL_BTN_W; // 248

enum ScreenId : uint8_t {
    SCR_HOME = 0,
    SCR_TRIP,
    SCR_OBUS_INFO,
    SCR_VEHICLE,
    SCR_DASH_CTRL,
    SCR_SETTINGS,
    SCR_SET_SYSTEM,
    SCR_SET_DATETIME,
    SCR_SET_SOUND,
    SCR_SET_CLIMATE,
    SCR_SET_ALARM,
    SCR_SET_RAIN,
    SCR_SET_DISPLAY,
    SCR_SET_EXTRA,
    SCR_THEME_MENU,
    SCR_THEME_TOUCH,
    SCR_EXTRA_ICM2_OBUS,
    SCR_EXTRA_THEME,
    SCR_WIN_CTRL,
    SCR_EXTRA_SPECIAL,
    SCR_SPECIAL_EXTRA_BLINK,
    SCR_GOCAN_DTC,
    SCR_SPECIAL_LOGGING,
    SCR_SPECIAL_PASSTHROUGH,
    SCR_SYS_INFO,
    SCR_ERR_LOG,
    // espTECH32 > FLASHER (appended: existing IDs unchanged)
    SCR_FLASHER_BROWSER,
    SCR_FLASHER_DETAIL,
    SCR_FLASHER_PROGRESS,
    // espTECH32 > USB SD DRIVE (standalone MSC app)
    SCR_USB_SD_DRIVE,
    // espTECH32 > GAMES (soft-reboot standalone games; only compiled-in games are listed)
    SCR_GAMES,
    // espTECH32 > SECURITY ACCESS (Tech 2 PCMCIA SSA inspector & offline authorizer)
    SCR_SECURITY_ACCESS
};

enum DashCtrlHitId : int8_t {
    DASH_HIT_NONE       = -1,
    DASH_HIT_BRT_DOWN   = 0,  // 60% SIDC Brightness -
    DASH_HIT_BRT_UP     = 1,  // 40% SIDC Brightness +
    DASH_HIT_NIGHTPANEL = 2,  // 30% SIDC NIGHTPANEL
    DASH_HIT_ESP        = 3,  // 20% SIDC ESP / TCS
    DASH_HIT_CUSTOMIZE  = 4,  // 70% SIDC CUSTOMIZE
    DASH_HIT_CLEAR      = 5,  // 80% SIDC CLEAR (+3s Service Reset)
    DASH_HIT_SELECT     = 6,  // SELECT press
    DASH_HIT_START      = 7,  // Momentary Push-to-Start (P-Bus 0x120 / fallback 0x7E0 $AE)
    DASH_HIT_TRUNK      = 8   // Trunk Release (I-Bus REC/BCM $AE or raw frame)
};

enum WinBtnId : int8_t {
    WIN_BTN_NONE     = -1,
    WIN_BTN_DDM_UP   = 0,
    WIN_BTN_DDM_DOWN = 1,
    WIN_BTN_PDM_UP   = 2,
    WIN_BTN_PDM_DOWN = 3
};

enum DashSwitchId : uint8_t {
    DASH_SW_ESP_OFF = 0,
    DASH_SW_NIGHT_PANEL,
    DASH_SW_CLEAR,
    DASH_SW_CUSTOM_MENU,
    DASH_SW_SERVICE_RESET,
    DASH_SW_UNITS,
    DASH_SW_LOCK_CFG,
    DASH_SW_MORE_AUX,
    DASH_SW_DIM_UP,
    DASH_SW_DIM_DOWN,
    DASH_SW_SELECT
};

struct StackFrame {
    ScreenId screen;
    int      selectedIdx;
    float    scrollPx;
};

struct UiState {
    StackFrame     stack[8]{};
    uint8_t        depth                 = 1;
    float          scrollVel             = 0.0f;
    bool           touchDragging         = false;
    bool           touchStartedInFooterNav = false;
    bool           touchClearHeld         = false;
    bool           touchSelectHeld        = false;
    bool           clearPressed           = false;
    bool           selectPressed          = false;
    uint32_t       clearHighlightUntilMs  = 0U;
    uint32_t       selectHighlightUntilMs = 0U;
    uint32_t       dirtyMask             = 0U;
    bool           rowsNeedCheck         = true;
    uint32_t       themeSeq              = 1U;
    bool           topCropPushedOnce     = false;
    bool           lastWasStandbyBlank   = false;
    bool           lcdBackpressurePaused = false;
    uint16_t       measuredFpsX10        = 0;
    uint8_t        targetFpsTier         = 60;
    uint32_t       avgDrawUs             = 0;
    uint32_t       avgDmaWaitUs          = 0;
    uint32_t       avgMutexUs            = 0;
    uint16_t       avgStripsSentX10      = 0;
    uint32_t       freeIntHeapBytes      = 0;
    uint32_t       toastUntilMs          = 0;
    char           toast[32]{};
    bool           wakeOverride          = false;

    // Auto-hiding fault-first P / I bus status timers
    uint32_t       pbusOnlineSinceMs       = 0;
    uint32_t       ibusOnlineSinceMs       = 0;
    uint8_t        pbusVisMode             = 0xFFU; // 0=red, 1=green, 2=hidden
    uint8_t        ibusVisMode             = 0xFFU;

    // Swipeable 7-card Main Menu gauge carousel & Card-7 T8 session delta baselines
    uint8_t        homeGaugeCard           = 0; // 0=BOOST .. 6=TRIONIC
    uint16_t       knkBase[4]{};
    uint16_t       misBase[4]{};
    uint16_t       lastKnkDelta[4]{};
    uint16_t       lastMisDelta[4]{};
    uint32_t       t8FlashUntilMs          = 0;
    uint8_t        lastSentBusModeFlags    = 0xFFU;
    uint8_t        lastSentBusCard         = 0xFFU;
    uint8_t        lastSentBusScr          = 0xFFU;

    // Footer [ > ] 3s SID CLEAR hold & Main Menu [ < ] triple-tap queue-clear tracking
    bool           rightNavHolding         = false;
    bool           rightNavClearFired      = false;
    bool           swallowFooterRightTap   = false;
    uint32_t       rightNavHoldStartMs     = 0;
    uint32_t       rightNavPulseUntilMs    = 0;
    uint8_t        homeBackTapCount        = 0;
    uint32_t       homeBackFirstTapMs      = 0;
    uint32_t       homeBackLastTapMs       = 0;

    // Navigation Mode (BUTTONS vs SWIPE), Accent Color & Swipe-Edge Glow / Hold State
    bool           navSwipeMode            = false;
    uint8_t        navTouchColorIdx        = NAV_TCOL_CURRENT;
    uint32_t       leftEdgeGlowUntilMs     = 0U;
    uint32_t       rightEdgeGlowUntilMs    = 0U;
    bool           rightEdgeHolding        = false;
    bool           rightEdgeClearFired     = false;
    uint32_t       rightEdgeHoldStartMs    = 0U;
    uint32_t       rightEdgePulseUntilMs   = 0U;
    int16_t        rightEdgeStartY         = 0;
    int16_t        touchDownX              = 0;
    int16_t        touchDownY              = 0;
    bool           menuAutoCenterActive    = false;
    float          menuScrollTarget        = 0.0f;
    float          shortListDragPx         = 0.0f;

    // Theme state (persisted in S3 NVS)
    UiThemeConfig  savedTheme{};
    UiThemeConfig  liveTheme{};
    UiThemePalette pal{};
    int8_t         activeSlider      = -1;

    // Unified button feedback & fail-safe momentary hold state (Dash Controls + Window Controls)
    uint32_t       espTxVisUntilMs   = 0;
    uint32_t       clearTxVisUntilMs = 0;
    uint32_t       customTxVisUntilMs= 0;
    uint32_t       selectTxVisUntilMs= 0;
    uint32_t       nightSyncHoldUntilMs = 0;
    uint32_t       unitSyncHoldUntilMs  = 0;
    uint32_t       lockSyncHoldUntilMs  = 0;
    int8_t         activeDashHold    = DASH_HIT_NONE;
    uint32_t       dashHoldStartMs   = 0;
    uint32_t       dashHoldNextRepMs = 0;
    bool           dashClear3sFired  = false;
    int8_t         activeWinHold     = WIN_BTN_NONE;
    bool           winHoldCommitted  = false;
    uint32_t       winHoldDownMs     = 0;
    uint32_t       winHoldLastTxMs   = 0;
    bool           dashStartTouchDown  = false;
    bool           dashStartCommitted  = false;
    bool           dashStartTimedOut   = false;
    uint32_t       dashStartDownMs     = 0;
    uint32_t       dashStartCommitMs   = 0;
    uint32_t       dashStartLastCmdMs  = 0;
    uint32_t       trunkTxVisUntilMs   = 0;
    bool           swallowTopToastTap= false;
    int8_t         navBtnFlashDir    = 0;
    uint32_t       navBtnFlashUntilMs= 0;

    // Editable Settings Mirrors (persisted in S3 NVS "icm2_cfg" w/ 1.5s debounce)
    uint8_t        uiSidPage           = SID_DEFAULT_PAGE;
    uint8_t        sidSpeedWarnMph     = SID_SPEED_WARN_MPH_DEF;
    bool           sidSpeedWarnEnabled = (SID_SPEED_WARN_ENABLED_DEF != 0);
    uint8_t        unitModeIdx       = UI_USE_IMPERIAL_MPG ? 2U : 0U; // 0=Metric, 1=Imperial, 2=US
    uint8_t        lockModeIdx       = 0U; // 0=All Doors, 1=Driver First
    uint8_t        speedScaleIdx     = 0U; // 0=0-260, 1=0-140, 2=Both Scales
    uint8_t        langIdx           = 0U; // 0=US English, 1=UK English
    uint8_t        soundSpdVol       = 2U; // 0=Off, 1=Low, 2=Med, 3=High
    uint8_t        soundTaVol        = 3U;
    uint8_t        climateAcMode     = 0U; // 0=Auto, 1=Manual, 2=A/C Off
    uint8_t        climateZone       = 0U; // 0=Dual Zone, 1=Single Zone
    bool           climateDefrost    = false;
    uint8_t        climateSeatHt     = 0U;
    uint8_t        alarmMode         = 0U; // 0=Full theft alarm, 1=Door alarm only
    uint8_t        rainSens          = 1U; // 0=Low, 1=Med, 2=High
    uint8_t        specialFlags      = 0U; // All SPECIAL lighting/push-start toggles default OFF on first boot
    uint8_t        specialCfgSeq     = 0U;
    uint8_t        debugMode         = DEFAULT_DEBUG_BUS_MODE; // 0=OFF (Full Clone), 1=ON - Passive, 2=ON - ESP Button, 3=ON - FAKE
    uint8_t        busTxFlags        = DEFAULT_BUS_TX_FLAGS;   // Per-feature car-talk enables (coupled on DEBUG mode change)
    uint8_t        savedLogMode      = static_cast<uint8_t>(LOG_OFF);
    uint8_t        dispGuardFlags    = DEFAULT_DISP_GUARD_FLAGS;
    uint8_t        audioSrc          = 0U; // Kept 0 (no audio passthrough HW)
    bool           clock24h          = false;
    bool           nightPanel        = false;
    uint8_t        manualBrt         = 230;
    uint16_t       editYear          = 2026;
    uint8_t        editMonth         = 12;
    uint8_t        editDay           = 7;
    uint8_t        editHour          = 12;
    uint8_t        editMinute        = 0;
    bool           dateTimeInit      = false;

    // Smooth Boost Meter + SID button visual press feedback + NVS debounce state
    float          dispBoostPsi      = 0.0f;
    uint32_t       sidBtnFlashUntilMs= 0;
    int8_t         sidBtnFlashDir    = 0;
    uint32_t       lastCarouselSwipeMs= 0;
    bool           nvsDirty          = false;
    uint32_t       nvsLastChangeMs   = 0;
    bool           prevC2LinkOk      = false;
    bool           prevC1LinkOk      = false;
    bool           pushedBootPrefsC2 = false;
    bool           pushedBootPrefsC1 = false;
    bool           pushedBootSpecial = false;
    uint16_t       lastSyncedC2BootSeq = 0U;
    uint16_t       lastSyncedC1BootSeq = 0U;
    uint32_t       lastC2ResyncTxMs  = 0U;

    // Screen-off temporary wake, standby/idle sleep + Over-Temp Guard hysteresis + GoCAN/SD UI state
    uint32_t       tempWakeUntilMs   = 0;
    uint32_t       standbyWakeUntilMs= 0;
    uint32_t       uiWakeGraceUntilMs= 0;
    uint32_t       lastUserActivityMs= 0;
    bool           screenBlanked     = false;
    bool           standbySleeping   = false;
    bool           prevCarAwake      = false;
    bool           seenCarAwake      = false;
    bool           overTempCoolantHot= false;
    bool           overTempIatHot    = false;
    bool           overTempAcked     = false;
    int16_t        overTempLastCltF  = 0;
    int16_t        overTempLastIatF  = 0;
    uint32_t       dtcClearArmUntilMs= 0;
    uint32_t       lastDtcSaveSeq    = 0;
    SdAlertCode    prevSdAlert       = SD_ALERT_NONE;

    // PUSH START full-screen Launch state & S3-side safety interlocks
    bool           launchOverlayActive    = false;
    bool           launchDismissedKeyCycle= false;
    bool           launchHolding          = false;
    uint32_t       launchHoldStartMs      = 0U;
    uint32_t       launchLastCmdMs        = 0U;
    uint32_t       launchCooldownUntilMs  = 0U;
    uint8_t        launchHoldSeq          = 0U;
    uint32_t       virginArmUntilMs       = 0U;
    bool           tech2ConfirmOpen       = false;
    bool           tech2Rebooting         = false;
    uint32_t       tech2RebootAtMs        = 0U;
};

constexpr uint32_t ICM_CFG_NVS_MAGIC      = 0x49434D32UL;
constexpr uint8_t  ICM_CFG_NVS_VERSION_V2 = 2U;
constexpr uint8_t  ICM_CFG_NVS_VERSION_V3 = 3U;
constexpr uint8_t  ICM_CFG_NVS_VERSION_V4 = 4U;
constexpr uint8_t  ICM_CFG_NVS_VERSION_V5 = 5U;
constexpr uint8_t  ICM_CFG_NVS_VERSION_V6 = 6U;
constexpr uint8_t  ICM_CFG_NVS_VERSION_V7 = 7U;
constexpr uint8_t  ICM_CFG_NVS_VERSION_V8 = 8U;
constexpr uint8_t  ICM_CFG_NVS_VERSION_V9 = 9U;
constexpr uint8_t  ICM_CFG_NVS_VERSION    = 10U;
constexpr uint32_t NVS_SAVE_DEBOUNCE_MS   = 1500UL;

#pragma pack(push, 1)
struct Icm2PersistedSettingsV2 {
    uint32_t magic;
    uint8_t  version;
    uint8_t  sidPage;
    uint8_t  unitModeIdx;
    uint8_t  clock24h;
    uint8_t  speedWarnMph;
    uint8_t  manualBrt;
    uint8_t  nightPanel;
    uint8_t  lockModeIdx;
    uint8_t  speedScaleIdx;
    uint8_t  langIdx;
    uint8_t  soundSpdVol;
    uint8_t  soundTaVol;
    uint8_t  climateAcMode;
    uint8_t  climateZone;
    uint8_t  climateDefrost;
    uint8_t  climateSeatHt;
    uint8_t  alarmMode;
    uint8_t  rainSens;
    uint8_t  comfortBlinkers;
    uint8_t  autoComfortFogs;
    uint8_t  chmsl3Blink;
    uint8_t  crc8;
};

struct Icm2PersistedSettingsV3 {
    uint32_t magic;
    uint8_t  version;
    uint8_t  sidPage;
    uint8_t  unitModeIdx;
    uint8_t  clock24h;
    uint8_t  speedWarnMph;
    uint8_t  manualBrt;
    uint8_t  nightPanel;
    uint8_t  lockModeIdx;
    uint8_t  speedScaleIdx;
    uint8_t  langIdx;
    uint8_t  soundSpdVol;
    uint8_t  soundTaVol;
    uint8_t  climateAcMode;
    uint8_t  climateZone;
    uint8_t  climateDefrost;
    uint8_t  climateSeatHt;
    uint8_t  alarmMode;
    uint8_t  rainSens;
    uint8_t  specialFlags;
    uint8_t  crc8;
};

struct Icm2PersistedSettingsV9 {
    uint32_t magic;
    uint8_t  version;
    uint8_t  sidPage;
    uint8_t  unitModeIdx;
    uint8_t  clock24h;
    uint8_t  speedWarnMph;
    uint8_t  manualBrt;
    uint8_t  nightPanel;
    uint8_t  lockModeIdx;
    uint8_t  speedScaleIdx;
    uint8_t  langIdx;
    uint8_t  soundSpdVol;
    uint8_t  soundTaVol;
    uint8_t  climateAcMode;
    uint8_t  climateZone;
    uint8_t  climateDefrost;
    uint8_t  climateSeatHt;
    uint8_t  alarmMode;
    uint8_t  rainSens;
    uint8_t  specialFlags;
    uint8_t  dispGuardFlags;
    uint8_t  homeGaugeCard;
    uint8_t  debugMode;
    uint8_t  busTxFlags;
    uint8_t  sdLogMode;
    uint8_t  crc8;
};

struct Icm2PersistedSettings {
    uint32_t magic;
    uint8_t  version;
    uint8_t  sidPage;
    uint8_t  unitModeIdx;
    uint8_t  clock24h;
    uint8_t  speedWarnMph;
    uint8_t  manualBrt;
    uint8_t  nightPanel;
    uint8_t  lockModeIdx;
    uint8_t  speedScaleIdx;
    uint8_t  langIdx;
    uint8_t  soundSpdVol;
    uint8_t  soundTaVol;
    uint8_t  climateAcMode;
    uint8_t  climateZone;
    uint8_t  climateDefrost;
    uint8_t  climateSeatHt;
    uint8_t  alarmMode;
    uint8_t  rainSens;
    uint8_t  specialFlags;
    uint8_t  dispGuardFlags;
    uint8_t  homeGaugeCard;
    uint8_t  debugMode;
    uint8_t  busTxFlags;
    uint8_t  sdLogMode;
    uint8_t  speedWarnEnabled;
    uint8_t  crc8;
};

struct Icm2PersistedSettingsV6 {
    uint32_t magic;
    uint8_t  version;
    uint8_t  sidPage;
    uint8_t  unitModeIdx;
    uint8_t  clock24h;
    uint8_t  speedWarnMph;
    uint8_t  manualBrt;
    uint8_t  nightPanel;
    uint8_t  lockModeIdx;
    uint8_t  speedScaleIdx;
    uint8_t  langIdx;
    uint8_t  soundSpdVol;
    uint8_t  soundTaVol;
    uint8_t  climateAcMode;
    uint8_t  climateZone;
    uint8_t  climateDefrost;
    uint8_t  climateSeatHt;
    uint8_t  alarmMode;
    uint8_t  rainSens;
    uint8_t  specialFlags;
    uint8_t  dispGuardFlags;
    uint8_t  homeGaugeCard;
    uint8_t  crc8;
};

struct Icm2PersistedSettingsV5 {
    uint32_t magic;
    uint8_t  version;
    uint8_t  sidPage;
    uint8_t  unitModeIdx;
    uint8_t  clock24h;
    uint8_t  speedWarnMph;
    uint8_t  manualBrt;
    uint8_t  nightPanel;
    uint8_t  lockModeIdx;
    uint8_t  speedScaleIdx;
    uint8_t  langIdx;
    uint8_t  soundSpdVol;
    uint8_t  soundTaVol;
    uint8_t  climateAcMode;
    uint8_t  climateZone;
    uint8_t  climateDefrost;
    uint8_t  climateSeatHt;
    uint8_t  alarmMode;
    uint8_t  rainSens;
    uint8_t  specialFlags;
    uint8_t  dispGuardFlags;
    uint8_t  crc8;
};
#pragma pack(pop)

UiState               g_ui;

// espTECH32 > FLASHER screen hooks (UI fragment, see flasher/flasher_ui.h)
#include "flasher/flasher_ui.h"
Icm2PersistedSettings s_lastSavedCfg{};
bool                  s_hasLastSavedCfg = false;

void buildPersistedSettingsStruct(Icm2PersistedSettings& cfg) {
    cfg.magic          = ICM_CFG_NVS_MAGIC;
    cfg.version        = ICM_CFG_NVS_VERSION;
    cfg.sidPage        = static_cast<uint8_t>(g_ui.uiSidPage % ICM_SID_PAGE_COUNT);
    cfg.unitModeIdx    = static_cast<uint8_t>(g_ui.unitModeIdx % 3U);
    cfg.clock24h       = g_ui.clock24h ? 1U : 0U;
    cfg.speedWarnMph   = static_cast<uint8_t>(constrain(static_cast<int>(g_ui.sidSpeedWarnMph), 20, 150));
    cfg.manualBrt      = static_cast<uint8_t>(constrain(static_cast<int>(g_ui.manualBrt), 35, 255));
    cfg.nightPanel     = g_ui.nightPanel ? 1U : 0U;
    cfg.lockModeIdx    = static_cast<uint8_t>(g_ui.lockModeIdx % 2U);
    cfg.speedScaleIdx  = static_cast<uint8_t>(g_ui.speedScaleIdx % 3U);
    cfg.langIdx        = static_cast<uint8_t>(g_ui.langIdx % 2U);
    cfg.soundSpdVol    = static_cast<uint8_t>(g_ui.soundSpdVol % 4U);
    cfg.soundTaVol     = static_cast<uint8_t>(g_ui.soundTaVol % 4U);
    cfg.climateAcMode  = static_cast<uint8_t>(g_ui.climateAcMode % 3U);
    cfg.climateZone    = static_cast<uint8_t>(g_ui.climateZone % 2U);
    cfg.climateDefrost = g_ui.climateDefrost ? 1U : 0U;
    cfg.climateSeatHt  = static_cast<uint8_t>(g_ui.climateSeatHt % 4U);
    cfg.alarmMode      = static_cast<uint8_t>(g_ui.alarmMode % 2U);
    cfg.rainSens       = static_cast<uint8_t>(g_ui.rainSens % 3U);
    cfg.specialFlags   = g_ui.specialFlags;
    cfg.dispGuardFlags = g_ui.dispGuardFlags;
    cfg.homeGaugeCard  = static_cast<uint8_t>(g_ui.homeGaugeCard % HOME_GAUGE_CARD_COUNT);
    cfg.debugMode      = (g_ui.debugMode <= ICM_DBG_MODE_MAX) ? g_ui.debugMode : DEFAULT_DEBUG_BUS_MODE;
    cfg.busTxFlags       = static_cast<uint8_t>(g_ui.busTxFlags & 0x7FU);
    cfg.sdLogMode        = static_cast<uint8_t>(g_ui.savedLogMode & 0x03U);
    cfg.speedWarnEnabled = g_ui.sidSpeedWarnEnabled ? 1U : 0U;
    cfg.crc8             = icm_crc8_j1850(reinterpret_cast<const uint8_t*>(&cfg), sizeof(cfg) - 1U);
}

uint8_t daysInMonth(uint16_t y, uint8_t m) {
    static const uint8_t kDays[12] = { 31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31 };
    if (m < 1U || m > 12U) return 31U;
    if (m == 2U) {
        const bool leap = ((y % 4U) == 0U && (y % 100U) != 0U) || ((y % 400U) == 0U);
        return leap ? 29U : 28U;
    }
    return kDays[m - 1U];
}

void clampEditDay() {
    const uint8_t maxD = daysInMonth(g_ui.editYear, g_ui.editMonth);
    if (g_ui.editDay < 1U) g_ui.editDay = 1U;
    if (g_ui.editDay > maxD) g_ui.editDay = maxD;
}

void scheduleNvsSave(uint32_t nowMs) {
    g_ui.nvsDirty        = true;
    g_ui.nvsLastChangeMs = nowMs;
}

bool loadAllSettingsNvs() {
    s_hasLastSavedCfg = false;
    Preferences prefs;
    if (!prefs.begin("icm2_cfg", true)) return false;
    uint8_t rawBuf[64]{};
    const size_t n = prefs.getBytes("cfg", rawBuf, sizeof(rawBuf));
    prefs.end();

    if (n == sizeof(Icm2PersistedSettings)) {
        Icm2PersistedSettings cfg{};
        memcpy(&cfg, rawBuf, sizeof(cfg));
        if (cfg.magic == ICM_CFG_NVS_MAGIC && cfg.version == ICM_CFG_NVS_VERSION) {
            const uint8_t calcCrc = icm_crc8_j1850(reinterpret_cast<const uint8_t*>(&cfg), sizeof(cfg) - 1U);
            if (calcCrc != cfg.crc8) return false;

            g_ui.uiSidPage           = static_cast<uint8_t>(cfg.sidPage % ICM_SID_PAGE_COUNT);
            g_ui.unitModeIdx         = static_cast<uint8_t>(cfg.unitModeIdx % 3U);
            g_ui.clock24h            = (cfg.clock24h != 0U);
            g_ui.sidSpeedWarnMph     = static_cast<uint8_t>(constrain(static_cast<int>(cfg.speedWarnMph), 20, 150));
            g_ui.sidSpeedWarnEnabled = (cfg.speedWarnEnabled != 0U);
            g_ui.manualBrt           = static_cast<uint8_t>(constrain(static_cast<int>(cfg.manualBrt), 35, 255));
            g_ui.nightPanel          = (cfg.nightPanel != 0U);
            g_ui.lockModeIdx         = static_cast<uint8_t>(cfg.lockModeIdx % 2U);
            g_ui.speedScaleIdx       = static_cast<uint8_t>(cfg.speedScaleIdx % 3U);
            g_ui.langIdx             = static_cast<uint8_t>(cfg.langIdx % 2U);
            g_ui.soundSpdVol         = static_cast<uint8_t>(cfg.soundSpdVol % 4U);
            g_ui.soundTaVol          = static_cast<uint8_t>(cfg.soundTaVol % 4U);
            g_ui.climateAcMode       = static_cast<uint8_t>(cfg.climateAcMode % 3U);
            g_ui.climateZone         = static_cast<uint8_t>(cfg.climateZone % 2U);
            g_ui.climateDefrost      = (cfg.climateDefrost != 0U);
            g_ui.climateSeatHt       = static_cast<uint8_t>(cfg.climateSeatHt % 4U);
            g_ui.alarmMode           = static_cast<uint8_t>(cfg.alarmMode % 2U);
            g_ui.rainSens            = static_cast<uint8_t>(cfg.rainSens % 3U);
            g_ui.specialFlags        = cfg.specialFlags;
            g_ui.dispGuardFlags      = cfg.dispGuardFlags;
            g_ui.homeGaugeCard       = static_cast<uint8_t>(cfg.homeGaugeCard % HOME_GAUGE_CARD_COUNT);
            g_ui.debugMode           = (cfg.debugMode <= ICM_DBG_MODE_MAX) ? cfg.debugMode : DEFAULT_DEBUG_BUS_MODE;
            g_ui.busTxFlags          = static_cast<uint8_t>(cfg.busTxFlags & 0x7FU);
            g_ui.savedLogMode        = static_cast<uint8_t>(cfg.sdLogMode & 0x03U);
            s_lastSavedCfg           = cfg;
            s_hasLastSavedCfg        = true;
            return true;
        }
    }

    if (n == sizeof(Icm2PersistedSettingsV9)) {
        Icm2PersistedSettingsV9 cfg{};
        memcpy(&cfg, rawBuf, sizeof(cfg));
        if (cfg.magic == ICM_CFG_NVS_MAGIC && cfg.version == ICM_CFG_NVS_VERSION_V9) {
            const uint8_t calcCrc = icm_crc8_j1850(reinterpret_cast<const uint8_t*>(&cfg), sizeof(cfg) - 1U);
            if (calcCrc != cfg.crc8) return false;

            g_ui.uiSidPage           = static_cast<uint8_t>(cfg.sidPage % ICM_SID_PAGE_COUNT);
            g_ui.unitModeIdx         = static_cast<uint8_t>(cfg.unitModeIdx % 3U);
            g_ui.clock24h            = (cfg.clock24h != 0U);
            g_ui.sidSpeedWarnMph     = static_cast<uint8_t>(constrain(static_cast<int>(cfg.speedWarnMph), 20, 150));
            g_ui.sidSpeedWarnEnabled = (SID_SPEED_WARN_ENABLED_DEF != 0);
            g_ui.manualBrt           = static_cast<uint8_t>(constrain(static_cast<int>(cfg.manualBrt), 35, 255));
            g_ui.nightPanel          = (cfg.nightPanel != 0U);
            g_ui.lockModeIdx         = static_cast<uint8_t>(cfg.lockModeIdx % 2U);
            g_ui.speedScaleIdx       = static_cast<uint8_t>(cfg.speedScaleIdx % 3U);
            g_ui.langIdx             = static_cast<uint8_t>(cfg.langIdx % 2U);
            g_ui.soundSpdVol         = static_cast<uint8_t>(cfg.soundSpdVol % 4U);
            g_ui.soundTaVol          = static_cast<uint8_t>(cfg.soundTaVol % 4U);
            g_ui.climateAcMode       = static_cast<uint8_t>(cfg.climateAcMode % 3U);
            g_ui.climateZone         = static_cast<uint8_t>(cfg.climateZone % 2U);
            g_ui.climateDefrost      = (cfg.climateDefrost != 0U);
            g_ui.climateSeatHt       = static_cast<uint8_t>(cfg.climateSeatHt % 4U);
            g_ui.alarmMode           = static_cast<uint8_t>(cfg.alarmMode % 2U);
            g_ui.rainSens            = static_cast<uint8_t>(cfg.rainSens % 3U);
            g_ui.specialFlags        = cfg.specialFlags;
            g_ui.dispGuardFlags      = cfg.dispGuardFlags;
            g_ui.homeGaugeCard       = static_cast<uint8_t>(cfg.homeGaugeCard % HOME_GAUGE_CARD_COUNT);
            g_ui.debugMode           = (cfg.debugMode <= ICM_DBG_MODE_MAX) ? cfg.debugMode : DEFAULT_DEBUG_BUS_MODE;
            g_ui.busTxFlags          = static_cast<uint8_t>(cfg.busTxFlags & 0x7FU);
            g_ui.savedLogMode        = static_cast<uint8_t>(cfg.sdLogMode & 0x03U);
            return true;
        }
        if (cfg.magic == ICM_CFG_NVS_MAGIC && cfg.version == ICM_CFG_NVS_VERSION_V8) {
            const uint8_t calcCrc = icm_crc8_j1850(reinterpret_cast<const uint8_t*>(&cfg), sizeof(cfg) - 1U);
            if (calcCrc != cfg.crc8) return false;

            g_ui.uiSidPage           = static_cast<uint8_t>(cfg.sidPage % ICM_SID_PAGE_COUNT);
            g_ui.unitModeIdx         = static_cast<uint8_t>(cfg.unitModeIdx % 3U);
            g_ui.clock24h            = (cfg.clock24h != 0U);
            g_ui.sidSpeedWarnMph     = static_cast<uint8_t>(constrain(static_cast<int>(cfg.speedWarnMph), 20, 150));
            g_ui.sidSpeedWarnEnabled = (SID_SPEED_WARN_ENABLED_DEF != 0);
            g_ui.manualBrt           = static_cast<uint8_t>(constrain(static_cast<int>(cfg.manualBrt), 35, 255));
            g_ui.nightPanel          = (cfg.nightPanel != 0U);
            g_ui.lockModeIdx         = static_cast<uint8_t>(cfg.lockModeIdx % 2U);
            g_ui.speedScaleIdx       = static_cast<uint8_t>(cfg.speedScaleIdx % 3U);
            g_ui.langIdx             = static_cast<uint8_t>(cfg.langIdx % 2U);
            g_ui.soundSpdVol         = static_cast<uint8_t>(cfg.soundSpdVol % 4U);
            g_ui.soundTaVol          = static_cast<uint8_t>(cfg.soundTaVol % 4U);
            g_ui.climateAcMode       = static_cast<uint8_t>(cfg.climateAcMode % 3U);
            g_ui.climateZone         = static_cast<uint8_t>(cfg.climateZone % 2U);
            g_ui.climateDefrost      = (cfg.climateDefrost != 0U);
            g_ui.climateSeatHt       = static_cast<uint8_t>(cfg.climateSeatHt % 4U);
            g_ui.alarmMode           = static_cast<uint8_t>(cfg.alarmMode % 2U);
            g_ui.rainSens            = static_cast<uint8_t>(cfg.rainSens % 3U);
            g_ui.specialFlags        = cfg.specialFlags;
            g_ui.dispGuardFlags      = cfg.dispGuardFlags;
            g_ui.homeGaugeCard       = static_cast<uint8_t>(cfg.homeGaugeCard % HOME_GAUGE_CARD_COUNT);
            g_ui.debugMode           = (cfg.debugMode <= ICM_DBG_MODE_MAX) ? cfg.debugMode : DEFAULT_DEBUG_BUS_MODE;
            g_ui.busTxFlags          = icm_default_bustx_for_debug(g_ui.debugMode);
            g_ui.savedLogMode        = static_cast<uint8_t>(cfg.sdLogMode & 0x03U);
            return true;
        }
        if (cfg.magic == ICM_CFG_NVS_MAGIC && cfg.version == ICM_CFG_NVS_VERSION_V7) {
            const uint8_t calcCrc = icm_crc8_j1850(reinterpret_cast<const uint8_t*>(&cfg), sizeof(cfg) - 1U);
            if (calcCrc != cfg.crc8) return false;

            g_ui.uiSidPage           = static_cast<uint8_t>(cfg.sidPage % ICM_SID_PAGE_COUNT);
            g_ui.unitModeIdx         = static_cast<uint8_t>(cfg.unitModeIdx % 3U);
            g_ui.clock24h            = (cfg.clock24h != 0U);
            g_ui.sidSpeedWarnMph     = static_cast<uint8_t>(constrain(static_cast<int>(cfg.speedWarnMph), 20, 150));
            g_ui.sidSpeedWarnEnabled = (SID_SPEED_WARN_ENABLED_DEF != 0);
            g_ui.manualBrt           = static_cast<uint8_t>(constrain(static_cast<int>(cfg.manualBrt), 35, 255));
            g_ui.nightPanel          = (cfg.nightPanel != 0U);
            g_ui.lockModeIdx         = static_cast<uint8_t>(cfg.lockModeIdx % 2U);
            g_ui.speedScaleIdx       = static_cast<uint8_t>(cfg.speedScaleIdx % 3U);
            g_ui.langIdx             = static_cast<uint8_t>(cfg.langIdx % 2U);
            g_ui.soundSpdVol         = static_cast<uint8_t>(cfg.soundSpdVol % 4U);
            g_ui.soundTaVol          = static_cast<uint8_t>(cfg.soundTaVol % 4U);
            g_ui.climateAcMode       = static_cast<uint8_t>(cfg.climateAcMode % 3U);
            g_ui.climateZone         = static_cast<uint8_t>(cfg.climateZone % 2U);
            g_ui.climateDefrost      = (cfg.climateDefrost != 0U);
            g_ui.climateSeatHt       = static_cast<uint8_t>(cfg.climateSeatHt % 4U);
            g_ui.alarmMode           = static_cast<uint8_t>(cfg.alarmMode % 2U);
            g_ui.rainSens            = static_cast<uint8_t>(cfg.rainSens % 3U);
            g_ui.specialFlags        = cfg.specialFlags;
            g_ui.dispGuardFlags      = cfg.dispGuardFlags;
            g_ui.homeGaugeCard       = static_cast<uint8_t>(cfg.homeGaugeCard % HOME_GAUGE_CARD_COUNT);
            g_ui.debugMode           = (cfg.debugMode == ICM_DBG_OFF) ? ICM_DBG_OFF : DEFAULT_DEBUG_BUS_MODE;
            g_ui.busTxFlags          = icm_default_bustx_for_debug(g_ui.debugMode);
            g_ui.savedLogMode        = static_cast<uint8_t>(cfg.sdLogMode & 0x03U);
            return true;
        }
    }

    if (n == sizeof(Icm2PersistedSettingsV6)) {
        Icm2PersistedSettingsV6 v6{};
        memcpy(&v6, rawBuf, sizeof(v6));
        if (v6.magic == ICM_CFG_NVS_MAGIC && v6.version == ICM_CFG_NVS_VERSION_V6) {
            const uint8_t calcCrc = icm_crc8_j1850(reinterpret_cast<const uint8_t*>(&v6), sizeof(v6) - 1U);
            if (calcCrc != v6.crc8) return false;

            g_ui.uiSidPage       = static_cast<uint8_t>(v6.sidPage % ICM_SID_PAGE_COUNT);
            g_ui.unitModeIdx     = static_cast<uint8_t>(v6.unitModeIdx % 3U);
            g_ui.clock24h        = (v6.clock24h != 0U);
            g_ui.sidSpeedWarnMph     = static_cast<uint8_t>(constrain(static_cast<int>(v6.speedWarnMph), 20, 150));
            g_ui.sidSpeedWarnEnabled = (SID_SPEED_WARN_ENABLED_DEF != 0);
            g_ui.manualBrt       = static_cast<uint8_t>(constrain(static_cast<int>(v6.manualBrt), 35, 255));
            g_ui.nightPanel      = (v6.nightPanel != 0U);
            g_ui.lockModeIdx     = static_cast<uint8_t>(v6.lockModeIdx % 2U);
            g_ui.speedScaleIdx   = static_cast<uint8_t>(v6.speedScaleIdx % 3U);
            g_ui.langIdx         = static_cast<uint8_t>(v6.langIdx % 2U);
            g_ui.soundSpdVol     = static_cast<uint8_t>(v6.soundSpdVol % 4U);
            g_ui.soundTaVol      = static_cast<uint8_t>(v6.soundTaVol % 4U);
            g_ui.climateAcMode   = static_cast<uint8_t>(v6.climateAcMode % 3U);
            g_ui.climateZone     = static_cast<uint8_t>(v6.climateZone % 2U);
            g_ui.climateDefrost  = (v6.climateDefrost != 0U);
            g_ui.climateSeatHt   = static_cast<uint8_t>(v6.climateSeatHt % 4U);
            g_ui.alarmMode       = static_cast<uint8_t>(v6.alarmMode % 2U);
            g_ui.rainSens        = static_cast<uint8_t>(v6.rainSens % 3U);
            g_ui.specialFlags    = v6.specialFlags;
            g_ui.dispGuardFlags  = v6.dispGuardFlags;
            g_ui.homeGaugeCard   = static_cast<uint8_t>(v6.homeGaugeCard % HOME_GAUGE_CARD_COUNT);
            g_ui.debugMode       = DEFAULT_DEBUG_BUS_MODE;
            g_ui.busTxFlags      = DEFAULT_BUS_TX_FLAGS;
            g_ui.savedLogMode    = static_cast<uint8_t>(LOG_OFF);
            return true;
        }
    }

    if (n == sizeof(Icm2PersistedSettingsV5)) {
        Icm2PersistedSettingsV5 cfg{};
        memcpy(&cfg, rawBuf, sizeof(cfg));
        if (cfg.magic != ICM_CFG_NVS_MAGIC ||
            (cfg.version != ICM_CFG_NVS_VERSION_V5 && cfg.version != ICM_CFG_NVS_VERSION_V4)) {
            return false;
        }
        const uint8_t calcCrc = icm_crc8_j1850(reinterpret_cast<const uint8_t*>(&cfg), sizeof(cfg) - 1U);
        if (calcCrc != cfg.crc8) return false;

        g_ui.uiSidPage           = static_cast<uint8_t>(cfg.sidPage % ICM_SID_PAGE_COUNT);
        g_ui.unitModeIdx         = static_cast<uint8_t>(cfg.unitModeIdx % 3U);
        g_ui.clock24h            = (cfg.clock24h != 0U);
        g_ui.sidSpeedWarnMph     = static_cast<uint8_t>(constrain(static_cast<int>(cfg.speedWarnMph), 20, 150));
        g_ui.sidSpeedWarnEnabled = (SID_SPEED_WARN_ENABLED_DEF != 0);
        g_ui.manualBrt       = static_cast<uint8_t>(constrain(static_cast<int>(cfg.manualBrt), 35, 255));
        g_ui.nightPanel      = (cfg.nightPanel != 0U);
        g_ui.lockModeIdx     = static_cast<uint8_t>(cfg.lockModeIdx % 2U);
        g_ui.speedScaleIdx   = static_cast<uint8_t>(cfg.speedScaleIdx % 3U);
        g_ui.langIdx         = static_cast<uint8_t>(cfg.langIdx % 2U);
        g_ui.soundSpdVol     = static_cast<uint8_t>(cfg.soundSpdVol % 4U);
        g_ui.soundTaVol      = static_cast<uint8_t>(cfg.soundTaVol % 4U);
        g_ui.climateAcMode   = static_cast<uint8_t>(cfg.climateAcMode % 3U);
        g_ui.climateZone     = static_cast<uint8_t>(cfg.climateZone % 2U);
        g_ui.climateDefrost  = (cfg.climateDefrost != 0U);
        g_ui.climateSeatHt   = static_cast<uint8_t>(cfg.climateSeatHt % 4U);
        g_ui.alarmMode       = static_cast<uint8_t>(cfg.alarmMode % 2U);
        g_ui.rainSens        = static_cast<uint8_t>(cfg.rainSens % 3U);
        g_ui.specialFlags    = cfg.specialFlags;
        g_ui.dispGuardFlags  = (cfg.version == ICM_CFG_NVS_VERSION_V4)
                                   ? static_cast<uint8_t>(cfg.dispGuardFlags | ICM_DISP_CRC_ALERTS)
                                   : cfg.dispGuardFlags;
        g_ui.homeGaugeCard   = 0U;
        g_ui.debugMode       = DEFAULT_DEBUG_BUS_MODE;
        g_ui.busTxFlags      = DEFAULT_BUS_TX_FLAGS;
        g_ui.savedLogMode    = static_cast<uint8_t>(LOG_OFF);
        return true;
    }

    if (n == sizeof(Icm2PersistedSettingsV3)) {
        Icm2PersistedSettingsV3 v3{};
        memcpy(&v3, rawBuf, sizeof(v3));
        if (v3.magic != ICM_CFG_NVS_MAGIC || v3.version != ICM_CFG_NVS_VERSION_V3) return false;
        const uint8_t calcCrc = icm_crc8_j1850(reinterpret_cast<const uint8_t*>(&v3), sizeof(v3) - 1U);
        if (calcCrc != v3.crc8) return false;

        g_ui.uiSidPage       = static_cast<uint8_t>(v3.sidPage % ICM_SID_PAGE_COUNT);
        g_ui.unitModeIdx     = static_cast<uint8_t>(v3.unitModeIdx % 3U);
        g_ui.clock24h        = (v3.clock24h != 0U);
        g_ui.sidSpeedWarnMph     = static_cast<uint8_t>(constrain(static_cast<int>(v3.speedWarnMph), 20, 150));
        g_ui.sidSpeedWarnEnabled = (SID_SPEED_WARN_ENABLED_DEF != 0);
        g_ui.manualBrt       = static_cast<uint8_t>(constrain(static_cast<int>(v3.manualBrt), 35, 255));
        g_ui.nightPanel      = (v3.nightPanel != 0U);
        g_ui.lockModeIdx     = static_cast<uint8_t>(v3.lockModeIdx % 2U);
        g_ui.speedScaleIdx   = static_cast<uint8_t>(v3.speedScaleIdx % 3U);
        g_ui.langIdx         = static_cast<uint8_t>(v3.langIdx % 2U);
        g_ui.soundSpdVol     = static_cast<uint8_t>(v3.soundSpdVol % 4U);
        g_ui.soundTaVol      = static_cast<uint8_t>(v3.soundTaVol % 4U);
        g_ui.climateAcMode   = static_cast<uint8_t>(v3.climateAcMode % 3U);
        g_ui.climateZone     = static_cast<uint8_t>(v3.climateZone % 2U);
        g_ui.climateDefrost  = (v3.climateDefrost != 0U);
        g_ui.climateSeatHt   = static_cast<uint8_t>(v3.climateSeatHt % 4U);
        g_ui.alarmMode       = static_cast<uint8_t>(v3.alarmMode % 2U);
        g_ui.rainSens        = static_cast<uint8_t>(v3.rainSens % 3U);
        g_ui.specialFlags    = v3.specialFlags;
        g_ui.dispGuardFlags  = DEFAULT_DISP_GUARD_FLAGS;
        g_ui.debugMode       = DEFAULT_DEBUG_BUS_MODE;
        g_ui.busTxFlags      = DEFAULT_BUS_TX_FLAGS;
        g_ui.savedLogMode    = static_cast<uint8_t>(LOG_OFF);
        return true;
    }

    if (n == sizeof(Icm2PersistedSettingsV2)) {
        Icm2PersistedSettingsV2 v2{};
        memcpy(&v2, rawBuf, sizeof(v2));
        if (v2.magic != ICM_CFG_NVS_MAGIC || v2.version != ICM_CFG_NVS_VERSION_V2) return false;
        const uint8_t calcCrc = icm_crc8_j1850(reinterpret_cast<const uint8_t*>(&v2), sizeof(v2) - 1U);
        if (calcCrc != v2.crc8) return false;

        g_ui.uiSidPage       = static_cast<uint8_t>(v2.sidPage % ICM_SID_PAGE_COUNT);
        g_ui.unitModeIdx     = static_cast<uint8_t>(v2.unitModeIdx % 3U);
        g_ui.clock24h        = (v2.clock24h != 0U);
        g_ui.sidSpeedWarnMph     = static_cast<uint8_t>(constrain(static_cast<int>(v2.speedWarnMph), 20, 150));
        g_ui.sidSpeedWarnEnabled = (SID_SPEED_WARN_ENABLED_DEF != 0);
        g_ui.manualBrt       = static_cast<uint8_t>(constrain(static_cast<int>(v2.manualBrt), 35, 255));
        g_ui.nightPanel      = (v2.nightPanel != 0U);
        g_ui.lockModeIdx     = static_cast<uint8_t>(v2.lockModeIdx % 2U);
        g_ui.speedScaleIdx   = static_cast<uint8_t>(v2.speedScaleIdx % 3U);
        g_ui.langIdx         = static_cast<uint8_t>(v2.langIdx % 2U);
        g_ui.soundSpdVol     = static_cast<uint8_t>(v2.soundSpdVol % 4U);
        g_ui.soundTaVol      = static_cast<uint8_t>(v2.soundTaVol % 4U);
        g_ui.climateAcMode   = static_cast<uint8_t>(v2.climateAcMode % 3U);
        g_ui.climateZone     = static_cast<uint8_t>(v2.climateZone % 2U);
        g_ui.climateDefrost  = (v2.climateDefrost != 0U);
        g_ui.climateSeatHt   = static_cast<uint8_t>(v2.climateSeatHt % 4U);
        g_ui.alarmMode       = static_cast<uint8_t>(v2.alarmMode % 2U);
        g_ui.rainSens        = static_cast<uint8_t>(v2.rainSens % 3U);
        g_ui.specialFlags    = 0U; // Milestone 3 SPECIAL toggles default OFF on first boot
        g_ui.debugMode       = DEFAULT_DEBUG_BUS_MODE;
        g_ui.busTxFlags      = DEFAULT_BUS_TX_FLAGS;
        g_ui.savedLogMode    = static_cast<uint8_t>(LOG_OFF);
        return true;
    }

    return false;
}

void writeAllSettingsNvsNow() {
    Icm2PersistedSettings cfg{};
    buildPersistedSettingsStruct(cfg);

    if (s_hasLastSavedCfg && memcmp(&cfg, &s_lastSavedCfg, sizeof(cfg)) == 0) {
        g_ui.nvsDirty = false;
        return;
    }

    Preferences prefs;
    if (prefs.begin("icm2_cfg", false)) {
        prefs.putBytes("cfg", &cfg, sizeof(cfg));
        prefs.end();
        s_lastSavedCfg    = cfg;
        s_hasLastSavedCfg = true;
    }
    g_ui.nvsDirty = false;
}

void commitSettingsNvsNow() {
    writeAllSettingsNvsNow();
}

void serviceNvsSave(uint32_t nowMs) {
    if (g_ui.nvsDirty && (nowMs - g_ui.nvsLastChangeMs) >= NVS_SAVE_DEBOUNCE_MS) {
        writeAllSettingsNvsNow();
    }
}

StackFrame& curFrame() {
    return g_ui.stack[g_ui.depth - 1U];
}

int rowHeightForScreen(ScreenId scr) {
    return (scr == SCR_HOME) ? ROW_H_HOME : ROW_H;
}

bool isStandaloneToolScreen(ScreenId scr) {
    return scr == SCR_GOCAN_DTC ||
           scr == SCR_USB_SD_DRIVE ||
           scr == SCR_FLASHER_BROWSER ||
           scr == SCR_FLASHER_DETAIL ||
           scr == SCR_FLASHER_PROGRESS;
}

bool isSwipeNavActive(ScreenId scr, bool ptLocked = false) {
    if (!g_ui.navSwipeMode) return false;
    if (isStandaloneToolScreen(scr)) return false;
    if (ptLocked || g_ui.tech2ConfirmOpen || g_ui.tech2Rebooting ||
        g_ui.launchOverlayActive || flasherUiModalActive()) {
        return false;
    }
    return true;
}

int effectiveBodyBot(ScreenId scr, bool ptLocked = false) {
    return isSwipeNavActive(scr, ptLocked) ? (ICM_LCD_HEIGHT - 4) : UI_BODY_BOT;
}

int effectiveListBottomPad(ScreenId scr) {
    return isSwipeNavActive(scr, false)
               ? MENU_BOTTOM_FOOTER_PX
               : max(MENU_BOTTOM_FOOTER_PX, UI_FOOT_H + 2);
}

int effectiveDashTotalH() {
    return DASH_CONTENT_H + (isSwipeNavActive(SCR_DASH_CTRL, false) ? 12 : LIST_BOTTOM_PAD);
}

int themeSliderRowH(ScreenId scr) {
    return isSwipeNavActive(scr, false) ? 38 : THEME_SL_ROW_H;
}

int themeSliderGap(ScreenId scr) {
    return isSwipeNavActive(scr, false) ? 9 : THEME_SL_GAP;
}

int themeActionY(ScreenId scr) {
    return isSwipeNavActive(scr, false) ? 230 : THEME_ACT_Y;
}

int themeActionH(ScreenId scr) {
    return isSwipeNavActive(scr, false) ? 46 : THEME_ACT_H;
}

void emitUiAudioTick(bool holdComplete = false) {
#ifdef PIN_OPT_S3_BUZZER
    tone(PIN_OPT_S3_BUZZER, holdComplete ? 2450U : 2100U, holdComplete ? 14U : 8U);
#elif ENABLE_CHIME_SPEAKER
    UiOutboundCmd cmd{};
    cmd.type       = UI_CMD_AUDIO_TICK;
    cmd.data.u8Val = holdComplete ? 1U : 0U;
    pushUiCommand(cmd);
#else
    (void)holdComplete;
#endif
}

float computeEdgeGlowDimScale(const VehicleStateSnapshot& st) {
    const bool effNight = st.c2LinkOk
        ? (st.nightPanel || ((st.statusBits & ICM_TEL_NIGHT_PANEL) != 0U))
        : g_ui.nightPanel;
    const uint8_t effBrt = st.c2LinkOk ? st.instBrt : g_ui.manualBrt;
    float scale = 1.0f;
    if ((g_ui.dispGuardFlags & ICM_DISP_AUTO_DIM_SYNC) != 0U && st.c2LinkOk) {
        const bool hlOn = (st.statusBits & ICM_TEL_HEADLIGHTS_ON) != 0U;
        if (hlOn || effBrt < 250U) {
            scale = 0.45f + 0.55f * (static_cast<float>(effBrt) / 255.0f);
        }
    }
    if (effNight) {
        scale *= 0.48f;
    }
    return constrain(scale, 0.34f, 1.0f);
}

void syncTouchModeForCurrentScreen() {
    const ScreenId scr = curFrame().screen;
    const bool ptLock  = (scr == SCR_SPECIAL_PASSTHROUGH && getUsbPassthroughMode() != PT_OFF);
    const bool usbSdLock = (scr == SCR_USB_SD_DRIVE);
    const bool modalLock = g_ui.tech2ConfirmOpen || g_ui.tech2Rebooting || flasherUiCapturesNav(scr);
    const bool needRaw = g_ui.launchOverlayActive;
    const bool allowCarousel = !needRaw && !ptLock && !usbSdLock && !modalLock;
    const bool allowSwipeNav = allowCarousel && (isStandaloneToolScreen(scr) || g_ui.navSwipeMode);
    setTouchSwipeBackEnabled(allowSwipeNav);
    setTouchRawDragEnabled(needRaw);
    if (scr == SCR_EXTRA_THEME) {
        const int slRowH = themeSliderRowH(SCR_EXTRA_THEME);
        const int slStep = slRowH + themeSliderGap(SCR_EXTRA_THEME);
        setTouchSliderZone(true,
                           static_cast<int16_t>(THEME_SL_X - 14),
                           static_cast<int16_t>(THEME_SL_Y0 - 4),
                           static_cast<int16_t>(THEME_SL_Y0 + 2 * slStep + slRowH + 2));
    } else {
        setTouchSliderZone(false, 0, 0, 0);
    }
    if (allowCarousel && scr == SCR_HOME) {
        setTouchCarouselZone(true, static_cast<int16_t>(HOME_GAUGE_Y - 2), static_cast<int16_t>(HOME_LIST_Y - 1));
    } else if (allowCarousel && scr == SCR_FLASHER_DETAIL) {
        setTouchCarouselZone(true, static_cast<int16_t>(UI_SUB_BODY_TOP), static_cast<int16_t>(UI_BODY_BOT - 44));
    } else {
        setTouchCarouselZone(false, 0, 0);
    }
    if (scr != SCR_EXTRA_THEME) {
        g_ui.activeSlider = -1;
    }
    if (scr != SCR_GOCAN_DTC) {
        g_ui.dtcClearArmUntilMs = 0U;
    }
}

void markDirtyAll() {
    g_ui.dirtyMask = g_displayHw.allStripsMask();
}

void markDirtyYRange(int y0, int y1) {
    g_ui.dirtyMask |= g_displayHw.dirtyMaskForYRange(static_cast<int16_t>(y0), static_cast<int16_t>(y1));
}

void markDirtyStatus() {
    markDirtyYRange(UI_BODY_BOT, ICM_LCD_HEIGHT);
}

void markDirtySidDock() {
    markDirtyYRange(UI_ERR_TOAST_Y, UI_ERR_TOAST_BOT);
}

void markDirtySubHeader() {
    markDirtyYRange(UI_CONTENT_TOP, UI_SUB_BODY_TOP);
}

void markDirtyBody() {
    markDirtyYRange(UI_MODAL_TOP, UI_BODY_BOT);
}

void markDirtyFooter() {
    markDirtyYRange(UI_BODY_BOT, ICM_LCD_HEIGHT);
}

void triggerClearHighlightFlash(uint32_t nowMs) {
    g_ui.clearHighlightUntilMs = (nowMs + NAV_HIGHLIGHT_MIN_MS) | 1UL;
    markDirtySidDock();
    markDirtyFooter();
}

void triggerSelectHighlightFlash(uint32_t nowMs) {
    g_ui.selectHighlightUntilMs = (nowMs + NAV_HIGHLIGHT_MIN_MS) | 1UL;
    markDirtySidDock();
    markDirtyFooter();
}

bool isClearHighlightActive(uint32_t nowMs) {
    return g_ui.clearPressed ||
           (g_ui.clearHighlightUntilMs != 0U && static_cast<int32_t>(nowMs - g_ui.clearHighlightUntilMs) < 0);
}

bool isSelectHighlightActive(uint32_t nowMs) {
    return g_ui.selectPressed ||
           (g_ui.selectHighlightUntilMs != 0U && static_cast<int32_t>(nowMs - g_ui.selectHighlightUntilMs) < 0);
}

void showToast(const char* msg, uint32_t durMs = 1500UL) {
    strncpy(g_ui.toast, msg, sizeof(g_ui.toast) - 1U);
    g_ui.toast[sizeof(g_ui.toast) - 1U] = '\0';
    g_ui.toastUntilMs = millis() + durMs;
    markDirtyFooter();
}

void releaseAllMomentaryControls(uint32_t nowMs, bool commitTapAction, const VehicleStateSnapshot* st);

SasCardInfo s_sasUiInfo{};
bool        s_sasUiValid      = false;
char        s_sasUiStatus[48] = "READY (/SAS_SD)";

void refreshSasUiInfo() {
    sasInspectCard(s_sasUiInfo);
    s_sasUiValid = true;
}

void pushScreen(ScreenId next, const VehicleStateSnapshot* st = nullptr) {
    if (g_ui.depth >= 8U) return;
    releaseAllMomentaryControls(millis(), false, nullptr);
    g_ui.homeBackTapCount = 0U;
    if (next == SCR_SECURITY_ACCESS) {
        s_sasUiValid = false;
        snprintf(s_sasUiStatus, sizeof(s_sasUiStatus), "READY (/SAS_SD)");
    }
    if (next == SCR_EXTRA_THEME) {
        g_ui.liveTheme = g_ui.savedTheme;
        computeThemePalette(g_ui.liveTheme, g_ui.pal);
        g_ui.themeSeq++;
    } else if (next == SCR_SET_DATETIME && st != nullptr && st->rtcStat >= 1U) {
        g_ui.editYear   = (st->rtcYear >= 2020U && st->rtcYear <= 2099U) ? st->rtcYear : 2026U;
        g_ui.editMonth  = (st->rtcMonth >= 1U && st->rtcMonth <= 12U) ? st->rtcMonth : 1U;
        g_ui.editDay    = (st->rtcDay >= 1U && st->rtcDay <= 31U) ? st->rtcDay : 1U;
        g_ui.editHour   = (st->rtcHour >= 0 && st->rtcHour <= 23) ? static_cast<uint8_t>(st->rtcHour) : 12U;
        g_ui.editMinute = (st->rtcMin >= 0 && st->rtcMin <= 59) ? static_cast<uint8_t>(st->rtcMin) : 0U;
        clampEditDay();
    }
    if (g_ui.depth > 0U && g_ui.menuAutoCenterActive) {
        curFrame().scrollPx = g_ui.menuScrollTarget;
    }
    g_ui.stack[g_ui.depth++]    = { next, 0, 0.0f };
    g_ui.scrollVel              = 0.0f;
    g_ui.menuAutoCenterActive   = false;
    g_ui.menuScrollTarget       = 0.0f;
    g_ui.shortListDragPx        = 0.0f;
    g_ui.rowsNeedCheck          = true;
    markDirtyAll();
    syncTouchModeForCurrentScreen();
}

void popScreen() {
    if (g_ui.depth <= 1U) return;
    releaseAllMomentaryControls(millis(), false, nullptr);
    g_ui.homeBackTapCount = 0U;
    const ScreenId leaving = curFrame().screen;
    g_ui.depth--;
    g_ui.scrollVel              = 0.0f;
    g_ui.menuAutoCenterActive   = false;
    g_ui.menuScrollTarget       = 0.0f;
    g_ui.shortListDragPx        = 0.0f;
    g_ui.rowsNeedCheck          = true;
    if (leaving == SCR_EXTRA_ICM2_OBUS) {
        g_ui.virginArmUntilMs = 0U;
    } else if (leaving == SCR_USB_SD_DRIVE && usbSdAppIsActive()) {
        (void)usbSdAppForceExitAndRemount();
    } else if (leaving == SCR_EXTRA_THEME && !themesEqual(g_ui.liveTheme, g_ui.savedTheme)) {
        g_ui.liveTheme = g_ui.savedTheme;
        computeThemePalette(g_ui.liveTheme, g_ui.pal);
        g_ui.themeSeq++;
        showToast("THEME REVERTED");
    }
    markDirtyAll();
    syncTouchModeForCurrentScreen();
}

void sendDashButton(IcmDashButtonId id, IcmDashButtonAction act, uint16_t pulseMs = 250U, uint8_t brt = 0U) {
    UiOutboundCmd cmd{};
    cmd.type = UI_CMD_DASH_BTN;
    cmd.data.dashBtn.button_id     = static_cast<uint8_t>(id);
    cmd.data.dashBtn.action        = static_cast<uint8_t>(act);
    cmd.data.dashBtn.pulse_ms      = pulseMs;
    cmd.data.dashBtn.manual_dimmer = brt;
    pushUiCommand(cmd);
}

void sendCustom310() {
    UiOutboundCmd cmd{};
    cmd.type = UI_CMD_CUSTOM_310;
    const uint8_t uCfg  = (g_ui.unitModeIdx == 0U) ? 0x10U : 0x20U;
    const uint8_t lMask = (g_ui.lockModeIdx == 1U) ? 0x10U : 0x00U;
    cmd.data.custom310.unit_cfg       = uCfg;
    cmd.data.custom310.door_lock_mask = lMask;
    uint8_t img[8] = {
        uCfg,
        static_cast<uint8_t>(g_ui.unitModeIdx % 3U),
        static_cast<uint8_t>(g_ui.climateAcMode % 3U),
        0x42, 0x40, 0x00, lMask, 0x00
    };
    memcpy(cmd.data.custom310.frame_0x310, img, 8U);
    pushUiCommand(cmd);
}

void sendRtcSync() {
    UiOutboundCmd cmd{};
    cmd.type = UI_CMD_RTC_SET;
    cmd.data.rtcSet.year           = g_ui.editYear;
    cmd.data.rtcSet.month          = g_ui.editMonth;
    cmd.data.rtcSet.day            = g_ui.editDay;
    cmd.data.rtcSet.hour           = g_ui.editHour;
    cmd.data.rtcSet.minute         = g_ui.editMinute;
    cmd.data.rtcSet.second         = 0U;
    cmd.data.rtcSet.sync_bcm_0x670 = 1U;
    pushUiCommand(cmd);
    showToast("SYNCED RTC + 0x670");
}

void sendSidAction(SidUiAction act, uint8_t pageIdx = 0U, int8_t deltaVal = 0) {
    UiOutboundCmd cmd{};
    cmd.type = UI_CMD_SID_ACTION;
    cmd.data.sidAct.action      = static_cast<uint8_t>(act);
    cmd.data.sidAct.pageIdx     = pageIdx;
    cmd.data.sidAct.audioSrc    = g_ui.audioSrc;
    cmd.data.sidAct.clock24h    = g_ui.clock24h ? 1U : 0U;
    cmd.data.sidAct.nightPanel  = g_ui.nightPanel ? 1U : 0U;
    cmd.data.sidAct.manualBrt   = g_ui.manualBrt;
    cmd.data.sidAct.unitModeIdx = g_ui.unitModeIdx;
    cmd.data.sidAct.deltaVal    = deltaVal;
    pushUiCommand(cmd);
}

void sendSidSpeedWarnEnable(bool enabled) {
    UiOutboundCmd cmd{};
    cmd.type = UI_CMD_SID_ACTION;
    cmd.data.sidAct.action           = static_cast<uint8_t>(SID_ACT_SET_SPEED_WARN_EN);
    cmd.data.sidAct.speedWarnEnabled = enabled ? 1U : 0U;
    pushUiCommand(cmd);
}

void handleHomeBackTap(uint32_t nowMs, bool fromSwipe = false) {
    const uint32_t gapMax = fromSwipe ? SWIPE_BACK_TRIPLE_GAP_MS : NAV_BACK_TRIPLE_GAP_MS;
    const uint32_t winMax = fromSwipe ? SWIPE_BACK_TRIPLE_WINDOW_MS : NAV_BACK_TRIPLE_WINDOW_MS;
    if (g_ui.homeBackTapCount == 0U ||
        (nowMs - g_ui.homeBackLastTapMs) > gapMax ||
        (nowMs - g_ui.homeBackFirstTapMs) > winMax) {
        g_ui.homeBackTapCount   = 1U;
        g_ui.homeBackFirstTapMs = nowMs;
        g_ui.homeBackLastTapMs  = nowMs;
        return;
    }

    g_ui.homeBackTapCount++;
    g_ui.homeBackLastTapMs = nowMs;

    if (g_ui.homeBackTapCount >= NAV_BACK_TRIPLE_COUNT &&
        (nowMs - g_ui.homeBackFirstTapMs) <= winMax) {
        g_ui.homeBackTapCount   = 0U;
        g_ui.homeBackFirstTapMs = 0U;
        g_ui.homeBackLastTapMs  = 0U;
        g_ui.overTempAcked      = true;
        sendSidAction(SID_ACT_CLEAR_ALL);
        sendDashButton(ICM_BTN_CLEAR, ICM_BTN_ACT_MOMENTARY_PULSE, 300U);
        g_ui.clearTxVisUntilMs = nowMs + 450UL;
        emitUiAudioTick(true);
        showToast("SID QUEUE CLEARED", 1800UL);
    }
}

// MORE BLINKS: the C6 emulator still gates Extra Fog/Brake/Reverse on ICM_SPEC_EXTRA_MASTER, so
// keep it set exactly when at least one Extra sub-toggle is ON (no separate master row any more).
void normalizeExtraMaster() {
    const uint8_t subs = ICM_SPEC_EXTRA_FRONT_FOG | ICM_SPEC_EXTRA_REAR_FOG |
                         ICM_SPEC_EXTRA_REAR_BRAKE | ICM_SPEC_EXTRA_REAR_REVERSE;
    if ((g_ui.specialFlags & subs) != 0U) g_ui.specialFlags |= ICM_SPEC_EXTRA_MASTER;
    else g_ui.specialFlags = static_cast<uint8_t>(g_ui.specialFlags & ~ICM_SPEC_EXTRA_MASTER);
}

bool dashPushStartEnabled() {
    return (g_ui.specialFlags & ICM_SPEC_PUSH_START) != 0U;
}

void sendSpecialCfg() {
    UiOutboundCmd cmd{};
    cmd.type = UI_CMD_SPECIAL_CFG;
    cmd.data.specialCfg.special_flags = g_ui.specialFlags;
    cmd.data.specialCfg.cfg_seq       = g_ui.specialCfgSeq++;
    cmd.data.specialCfg.debug_mode    = g_ui.debugMode;
    cmd.data.specialCfg.bus_tx_flags  = static_cast<uint8_t>((g_ui.busTxFlags & 0x7FU) | ICM_BUSTX_CFG_VALID);
    pushUiCommand(cmd);
}

void sendCrankCmd(IcmCrankAction act) {
    UiOutboundCmd cmd{};
    cmd.type = UI_CMD_CRANK;
    cmd.data.crankCmd.action      = static_cast<uint8_t>(act);
    cmd.data.crankCmd.hold_seq    = g_ui.launchHoldSeq++;
    cmd.data.crankCmd.hold_ttl_ms = (act == ICM_CRANK_HOLD) ? static_cast<uint16_t>(PUSH_START_CMD_TTL_MS) : 0U;
    pushUiCommand(cmd);
}

void sendDashStartCmd(bool hold) {
    UiOutboundCmd cmd{};
    cmd.type       = UI_CMD_DASH_START;
    cmd.data.u8Val = hold ? 1U : 0U;
    pushUiCommand(cmd);
}

void sendTrunkReleaseCmd() {
    UiOutboundCmd cmd{};
    cmd.type = UI_CMD_TRUNK_RELEASE;
    pushUiCommand(cmd);
}

void stopDashStartCrank() {
    const bool wasActive = g_ui.dashStartTouchDown || g_ui.dashStartCommitted;
    const bool wasComm   = g_ui.dashStartCommitted;
    g_ui.dashStartTouchDown = false;
    g_ui.dashStartCommitted = false;
    if (wasComm) {
        sendDashStartCmd(false);
    }
    if (wasActive && curFrame().screen == SCR_DASH_CTRL) {
        markDirtyYRange(UI_SUB_BODY_TOP, ICM_LCD_HEIGHT);
    }
}

void sendOverTempSidAction(bool coolantHot, bool iatHot, int16_t coolantF, int16_t iatF) {
    UiOutboundCmd cmd{};
    cmd.type = UI_CMD_SID_ACTION;
    cmd.data.sidAct.action        = SID_ACT_SET_OVERTEMP;
    cmd.data.sidAct.overTempFlags = (coolantHot ? 0x01U : 0x00U) | (iatHot ? 0x02U : 0x00U);
    cmd.data.sidAct.coolantF      = coolantF;
    cmd.data.sidAct.iatF          = iatF;
    pushUiCommand(cmd);
}

void sendDiagCmd(uint8_t diagCmd, uint8_t busMask = 0x03U, uint8_t statusMask = 0x1AU) {
    UiOutboundCmd cmd{};
    cmd.type = UI_CMD_DIAG_CMD;
    cmd.data.diagCmd.cmd         = diagCmd;
    cmd.data.diagCmd.bus_mask    = busMask;
    cmd.data.diagCmd.status_mask = statusMask;
    pushUiCommand(cmd);
}

void sendLoggingMode(SdLoggingMode mode, bool persistCfg = true) {
    UiOutboundCmd cmd{};
    cmd.type = UI_CMD_SD_SET_MODE;
    cmd.data.u8Val = static_cast<uint8_t>(mode);
    pushUiCommand(cmd);
    if (persistCfg) {
        g_ui.savedLogMode = static_cast<uint8_t>(mode) & 0x03U;
        commitSettingsNvsNow();
    }
}

void sendPassthroughMode(UsbPassthroughMode mode) {
    UiOutboundCmd cmd{};
    cmd.type = UI_CMD_PASSTHROUGH_SET;
    cmd.data.u8Val = static_cast<uint8_t>(mode);
    pushUiCommand(cmd);
}

void sendWindowCtrl(int8_t winBtn, bool activeHold) {
    if (winBtn < WIN_BTN_DDM_UP || winBtn > WIN_BTN_PDM_DOWN) return;
    UiOutboundCmd cmd{};
    cmd.type = UI_CMD_WINDOW_CTRL;
    cmd.data.winCtrl.door_node = (winBtn <= WIN_BTN_DDM_DOWN) ? ICM_WIN_DDM : ICM_WIN_PDM;
    if (!activeHold) {
        cmd.data.winCtrl.dir         = ICM_WIN_STOP;
        cmd.data.winCtrl.hold_ttl_ms = 0U;
    } else {
        cmd.data.winCtrl.dir         = ((winBtn == WIN_BTN_DDM_UP) || (winBtn == WIN_BTN_PDM_UP))
                                           ? ICM_WIN_UP
                                           : ICM_WIN_DOWN;
        cmd.data.winCtrl.hold_ttl_ms = 350U;
    }
    pushUiCommand(cmd);
}

void stopLaunchCrank(uint32_t nowMs, bool enterCooldown) {
    if (g_ui.launchHolding) {
        g_ui.launchHolding = false;
        sendCrankCmd(ICM_CRANK_STOP);
        markDirtyBody();
    }
    if (enterCooldown) {
        g_ui.launchCooldownUntilMs = nowMs + PUSH_START_COOLDOWN_MS;
        markDirtyBody();
    }
}

void openTech2ConfirmModal() {
    VehicleStateSnapshot snap{};
    readSnapshot(snap);
    const char* blockReason = nullptr;
    if (!icm2CheckTech2LaunchAllowed(snap, millis(), blockReason)) {
        icm2_notify_error(ERR_SRC_CAN_BUS, 0xE1U, blockReason ? blockReason : "TECH 2 BLOCKED: PARK CAR", true);
        return;
    }
    releaseAllMomentaryControls(millis(), false, nullptr);
    g_ui.tech2ConfirmOpen = true;
    g_ui.tech2Rebooting   = false;
    g_ui.tech2RebootAtMs  = 0U;
    g_ui.scrollVel        = 0.0f;
    syncTouchModeForCurrentScreen();
    markDirtyAll();
}

void cancelTech2ConfirmModal() {
    if (g_ui.tech2Rebooting) return;
    g_ui.tech2ConfirmOpen = false;
    syncTouchModeForCurrentScreen();
    markDirtyAll();
}

void confirmTech2Reboot(uint32_t nowMs) {
    if (g_ui.tech2Rebooting) return;
    VehicleStateSnapshot snap{};
    readSnapshot(snap);
    const char* blockReason = nullptr;
    if (!icm2CheckTech2LaunchAllowed(snap, nowMs, blockReason)) {
        g_ui.tech2ConfirmOpen = false;
        syncTouchModeForCurrentScreen();
        markDirtyAll();
        icm2_notify_error(ERR_SRC_CAN_BUS, 0xE1U, blockReason ? blockReason : "TECH 2 BLOCKED: PARK CAR", true);
        return;
    }
    g_ui.tech2ConfirmOpen = true;
    g_ui.tech2Rebooting   = true;
    g_ui.tech2RebootAtMs  = (nowMs + 850UL) | 1UL;
    commitSettingsNvsNow();
    UiOutboundCmd flushCmd{};
    flushCmd.type = UI_CMD_LOG_FLUSH;
    pushUiCommand(flushCmd);
    syncTouchModeForCurrentScreen();
    markDirtyAll();
}

void sendDashButton(IcmDashButtonId id, IcmDashButtonAction act, uint16_t pulseMs, uint8_t brt);
void sendSidAction(SidUiAction act, uint8_t pageIdx, int8_t deltaVal);
void sendCustom310();
void scheduleNvsSave(uint32_t nowMs);
void commitSettingsNvsNow();

const char* debugModeLabel(uint8_t mode) {
    if (mode == ICM_DBG_ON_ESP_BTN) return "ON - ESP Button";
    if (mode == ICM_DBG_ON_FAKE)    return "ON - FAKE";
    if (mode == ICM_DBG_OFF)        return "OFF";
    return "ON - Passive";
}

const char* icm2MarriageStatusLabel(const VehicleStateSnapshot& st) {
    const bool marTxOn   = ((g_ui.busTxFlags & ICM_BUSTX_MARRIAGE_045) != 0U);
    const bool isMarried = (st.statusBits & ICM_TEL_MARRIED_045) != 0U;
    if (g_ui.debugMode == ICM_DBG_ON_FAKE) {
        return marTxOn ? "FAKE MARRIED" : "FAKE (OFF)";
    }
    if (marTxOn) {
        return isMarried ? "MARRIED" : "VIRGIN";
    }
    return isMarried ? "MARRIED (OFF)" : "VIRGIN (OFF)";
}

void cycleDebugMode() {
    if (g_ui.debugMode == ICM_DBG_ON_PASSIVE) {
        g_ui.debugMode = ICM_DBG_ON_ESP_BTN;
    } else if (g_ui.debugMode == ICM_DBG_ON_ESP_BTN) {
        g_ui.debugMode = ICM_DBG_ON_FAKE;
    } else if (g_ui.debugMode == ICM_DBG_ON_FAKE) {
        g_ui.debugMode = ICM_DBG_OFF;
    } else {
        g_ui.debugMode = ICM_DBG_ON_PASSIVE;
    }
    // Automatically turn espTECH32 > ICM2 / O-BUS menu toggles ON or OFF to match DEBUG mode
    g_ui.busTxFlags = icm_default_bustx_for_debug(g_ui.debugMode);

    const bool fullBus = (g_ui.debugMode == ICM_DBG_OFF) || (g_ui.debugMode == ICM_DBG_ON_FAKE);
    if (!fullBus && (g_ui.specialFlags & ICM_SPEC_PUSH_START) != 0U) {
        stopLaunchCrank(millis(), false);
        g_ui.launchOverlayActive = false;
        syncTouchModeForCurrentScreen();
    }
    g_ui.lastSentBusModeFlags = 0xFFU;
    sendSpecialCfg();
    if ((g_ui.busTxFlags & ICM_BUSTX_ICM2_PERIODIC) != 0U) {
        sendDashButton(ICM_BTN_NIGHT_PANEL,
                       g_ui.nightPanel ? ICM_BTN_ACT_PRESS : ICM_BTN_ACT_RELEASE,
                       0U, g_ui.manualBrt);
        sendCustom310();
    }
    commitSettingsNvsNow();
    if (g_ui.debugMode == ICM_DBG_ON_PASSIVE) {
        showToast("DEBUG: ON - PASSIVE");
    } else if (g_ui.debugMode == ICM_DBG_ON_ESP_BTN) {
        showToast("DEBUG: ON - ESP BTN");
    } else if (g_ui.debugMode == ICM_DBG_ON_FAKE) {
        showToast("DEBUG: ON - FAKE");
    } else {
        showToast("DEBUG: OFF (CLONE)");
    }
}

void toggleBusTxFlag(uint8_t bit, const char* name) {
    g_ui.busTxFlags ^= bit;
    g_ui.lastSentBusModeFlags = 0xFFU;
    sendSpecialCfg();
    commitSettingsNvsNow();
    char msg[28];
    snprintf(msg, sizeof(msg), "%.14s: %s", name, (g_ui.busTxFlags & bit) ? "ON" : "OFF");
    showToast(msg);
}

void triggerDashSwitch(DashSwitchId sw, const VehicleStateSnapshot& st);

void releaseAllMomentaryControls(uint32_t nowMs, bool commitTapAction, const VehicleStateSnapshot* st) {
    bool dirtyBody = false;

    if (g_ui.dashStartTouchDown || g_ui.dashStartCommitted) {
        stopDashStartCrank();
        dirtyBody = true;
    }

    if (g_ui.activeWinHold != WIN_BTN_NONE) {
        if (g_ui.winHoldCommitted) {
            sendWindowCtrl(g_ui.activeWinHold, false);
        }
        g_ui.activeWinHold    = WIN_BTN_NONE;
        g_ui.winHoldCommitted = false;
        dirtyBody             = true;
    }

    if (g_ui.activeDashHold != DASH_HIT_NONE) {
        const int8_t held = g_ui.activeDashHold;
        g_ui.activeDashHold    = DASH_HIT_NONE;
        g_ui.dashHoldNextRepMs = 0U;
        dirtyBody              = true;

        // Immediately return to SIDC 50% ("No button pressed") idle state
        if (held == DASH_HIT_ESP || held == DASH_HIT_CLEAR || held == DASH_HIT_NONE) {
            sendDashButton(ICM_BTN_NONE_IDLE, ICM_BTN_ACT_RELEASE, 0U, 0U);
        } else if (held == DASH_HIT_BRT_UP) {
            sendDashButton(ICM_BTN_BRT_UP, ICM_BTN_ACT_RELEASE, 0U, g_ui.manualBrt);
            commitSettingsNvsNow();
        } else if (held == DASH_HIT_BRT_DOWN) {
            sendDashButton(ICM_BTN_BRT_DOWN, ICM_BTN_ACT_RELEASE, 0U, g_ui.manualBrt);
            commitSettingsNvsNow();
        } else if (held == DASH_HIT_SELECT) {
            sendDashButton(ICM_BTN_SELECT, ICM_BTN_ACT_RELEASE, 0U, 0U);
        } else if (held == DASH_HIT_TRUNK) {
            // Virtual trunk switch does not assert 0x310 SIDC idle frame
        } else {
            sendDashButton(ICM_BTN_NONE_IDLE, ICM_BTN_ACT_RELEASE, 0U, 0U);
        }

        if (commitTapAction && st != nullptr) {
            if (held == DASH_HIT_NIGHTPANEL) {
                triggerDashSwitch(DASH_SW_NIGHT_PANEL, *st);
            } else if (held == DASH_HIT_CUSTOMIZE) {
                triggerDashSwitch(DASH_SW_CUSTOM_MENU, *st);
            } else if (held == DASH_HIT_CLEAR && !g_ui.dashClear3sFired) {
                sendSidAction(SID_ACT_CLEAR, 0U, 0);
                showToast("CLEAR 0x310 + SID");
            } else if (held == DASH_HIT_SELECT) {
                sendSidAction(SID_ACT_SELECT, 0U, 0);
                g_ui.selectTxVisUntilMs = nowMs + 350UL;
                showToast("SID SELECT");
            } else if (held == DASH_HIT_TRUNK) {
                if (st->speedMph > TRUNK_MAX_SPEED_MPH || st->speedKph10 > TRUNK_MAX_SPEED_KPH10) {
                    showToast("SPEED > 5 MPH");
                } else if (!st->c2LinkOk && !isGaugeTestMode()) {
                    icm2_notify_error(ERR_SRC_C6_LINK, TRUNK_AE_CAN_ID, "C6_2 I-BUS OFFLINE", true);
                    showToast("ERR: BUS OFFLINE", 2000UL);
                    markDirtySidDock();
                } else {
                    g_ui.trunkTxVisUntilMs = nowMs + 350UL;
                    sendTrunkReleaseCmd();
                    if (isGaugeTestMode()) {
                        showToast("TRUNK SENT", 1600UL);
                    }
                }
            }
        }
        g_ui.dashClear3sFired = false;
    }

    if (dirtyBody) {
        const ScreenId curS = curFrame().screen;
        markDirtyYRange(UI_SUB_BODY_TOP,
                        (curS == SCR_DASH_CTRL || isSwipeNavActive(curS, false)) ? ICM_LCD_HEIGHT : UI_BODY_BOT);
    }
}

// =============================================================================
// UNIFIED DASH SWITCH STATE MACHINE (TOUCHSCREEN + OPTIONAL PHYSICAL PINS)
// =============================================================================
void triggerDashSwitch(DashSwitchId sw, const VehicleStateSnapshot& st) {
    const uint32_t nowMs = millis();

    switch (sw) {
        case DASH_SW_ESP_OFF:
            sendDashButton(ICM_BTN_ESP_OFF, ICM_BTN_ACT_MOMENTARY_PULSE, 300U);
            g_ui.espTxVisUntilMs = nowMs + 450UL;
            showToast(st.c2LinkOk ? "ESP 0x310 PULSE" : "ESP PULSE (NO C2)");
            break;

        case DASH_SW_NIGHT_PANEL: {
            const bool curNp = st.c2LinkOk ? st.nightPanel : g_ui.nightPanel;
            g_ui.nightPanel = !curNp;
            g_ui.nightSyncHoldUntilMs = nowMs + 300UL;
            sendDashButton(ICM_BTN_NIGHT_PANEL,
                           g_ui.nightPanel ? ICM_BTN_ACT_PRESS : ICM_BTN_ACT_RELEASE,
                           0U, g_ui.manualBrt);
            sendSidAction(SID_ACT_SYNC_PREFS);
            showToast(g_ui.nightPanel ? "NIGHT PANEL ON" : "NIGHT PANEL OFF");
            break;
        }

        case DASH_SW_CLEAR:
            sendDashButton(ICM_BTN_CLEAR, ICM_BTN_ACT_MOMENTARY_PULSE, 250U);
            g_ui.clearTxVisUntilMs = nowMs + 400UL;
            showToast("CLEAR 0x310 + SID");
            break;

        case DASH_SW_CUSTOM_MENU:
            sendDashButton(ICM_BTN_CUSTOM_MENU, ICM_BTN_ACT_MOMENTARY_PULSE, 200U);
            g_ui.customTxVisUntilMs = nowMs + 450UL;
            if (curFrame().screen != SCR_SET_SYSTEM) {
                pushScreen(SCR_SET_SYSTEM);
            }
            showToast("CUSTOM MENU 0x310");
            break;

        case DASH_SW_SERVICE_RESET: {
            const bool curReq = (st.dashFbFlags & ICM_DFB_SVC_REQ_ACTIVE) != 0U;
            sendDashButton(ICM_BTN_SERVICE_RESET,
                           curReq ? ICM_BTN_ACT_RELEASE : ICM_BTN_ACT_PRESS, 0U);
            showToast(curReq ? "SVC RESET CANCEL" : "SVC RESET 0x310");
            break;
        }

        case DASH_SW_UNITS: {
            const bool curImp = st.c2LinkOk
                ? ((st.dashFbFlags & ICM_DFB_UNIT_IMPERIAL) != 0U)
                : (g_ui.unitModeIdx != 0U);
            g_ui.unitModeIdx = curImp ? 0U : 2U;
            g_ui.unitSyncHoldUntilMs = nowMs + 300UL;
            sendCustom310();
            sendSidAction(SID_ACT_SYNC_PREFS);
            showToast(g_ui.unitModeIdx == 0U ? "UNITS: METRIC" : "UNITS: US/IMP");
            break;
        }

        case DASH_SW_LOCK_CFG: {
            const bool curDrv = st.c2LinkOk
                ? ((st.dashFbFlags & ICM_DFB_LOCK_DRV_FIRST) != 0U)
                : (g_ui.lockModeIdx == 1U);
            g_ui.lockModeIdx = curDrv ? 0U : 1U;
            g_ui.lockSyncHoldUntilMs = nowMs + 300UL;
            sendCustom310();
            showToast(g_ui.lockModeIdx ? "LOCKS: DRV 1ST" : "LOCKS: ALL DOORS");
            break;
        }

        case DASH_SW_MORE_AUX: {
            const bool curAux = (st.dashFbFlags & ICM_DFB_MORE_AUX_ON) != 0U;
            sendDashButton(ICM_BTN_MORE, ICM_BTN_ACT_TOGGLE, 0U);
            showToast(curAux ? "MORE AUX OFF" : "MORE AUX ON");
            break;
        }

        case DASH_SW_DIM_UP:
            g_ui.manualBrt = (g_ui.manualBrt <= 235U) ? static_cast<uint8_t>(g_ui.manualBrt + 20U) : 255U;
            sendDashButton(ICM_BTN_BRT_UP, ICM_BTN_ACT_PRESS, 0U, g_ui.manualBrt);
            sendSidAction(SID_ACT_SYNC_PREFS);
            commitSettingsNvsNow();
            break;

        case DASH_SW_DIM_DOWN:
            g_ui.manualBrt = (g_ui.manualBrt >= 55U) ? static_cast<uint8_t>(g_ui.manualBrt - 20U) : 35U;
            sendDashButton(ICM_BTN_BRT_DOWN, ICM_BTN_ACT_PRESS, 0U, g_ui.manualBrt);
            sendSidAction(SID_ACT_SYNC_PREFS);
            commitSettingsNvsNow();
            break;

        case DASH_SW_SELECT:
            sendDashButton(ICM_BTN_SELECT, ICM_BTN_ACT_MOMENTARY_PULSE, 180U);
            g_ui.selectTxVisUntilMs = nowMs + 400UL;
            sendSidAction(SID_ACT_SELECT);
            showToast("SID SELECT");
            break;
    }
    if (sw == DASH_SW_NIGHT_PANEL || sw == DASH_SW_UNITS || sw == DASH_SW_LOCK_CFG) {
        commitSettingsNvsNow();
    }
    g_ui.rowsNeedCheck = true;
}

int cToF(int c) {
    return (c * 9 + (c >= 0 ? 2 : -2)) / 5 + 32;
}

struct MenuRow {
    char label[28];
    char value[20];
    bool hasSubmenu;
    bool placeholder;
};

// Off-stack persistent buffers for Task_UiRender (saves >14 KB of stack)
// GoCAN DTC list snapshot: moved from static DRAM to PSRAM (allocated in initIcm2Ui) so the
// standalone games' code can link without starving normal ICM67's internal heap.
DtcEntry             s_uiDtcFallback[1]{};
DtcEntry*            s_uiDtcEntries = s_uiDtcFallback;
size_t               s_uiDtcCap     = 1U;
size_t               s_uiDtcCount = 0U;

// GoCAN -> WIS Fault-Trace cross-link (/wis/9440/dtc.tsv lookup on DTC row tap)
int  s_wisTraceIdx      = -1;
char s_wisTraceCode[16] = "";
char s_wisTraceDoc[24]  = "";

void gocanWisTraceLookup(int idx, const char* code) {
    s_wisTraceIdx  = idx;
    s_wisTraceDoc[0] = '\0';
    strncpy(s_wisTraceCode, code ? code : "", sizeof(s_wisTraceCode) - 1U);
    s_wisTraceCode[sizeof(s_wisTraceCode) - 1U] = '\0';
    if (!s_wisTraceCode[0]) return;
    Spi2Guard guard(true);
    if (!wisLookupDtcDoc("9440", s_wisTraceCode, s_wisTraceDoc, sizeof(s_wisTraceDoc))) {
        s_wisTraceDoc[0] = '\0';
    }
}

bool gocanWisTraceAvailable(int idx, const char* code) {
    return idx == s_wisTraceIdx && s_wisTraceDoc[0] != '\0' && code != nullptr &&
           strcmp(code, s_wisTraceCode) == 0;
}
VehicleStateSnapshot s_uiSnap{};
VehicleStateSnapshot s_uiTestSnap{};
MenuRow              s_cachedRows[24]{};
MenuRow              s_tempRows[24]{};
MenuRow              s_uiTapRows[24]{};
ErrLogEntry          s_errLogEntries[ICM_ERR_RING_CAPACITY]{};
size_t               s_errLogCount = 0U;
uint32_t             s_themeGradCols[3][121]{};
uint16_t             s_themeGradHue = 0xFFFFU;
uint8_t              s_themeGradSat = 0xFFU;

int listStartY(ScreenId scr) {
    if (scr == SCR_HOME) return HOME_LIST_Y;
    return UI_SUB_BODY_TOP;
}

int listVisibleHeight(ScreenId scr) {
    return ICM_LCD_HEIGHT - listStartY(scr);
}

int listTotalHeight(ScreenId scr, int rowCount) {
    if (rowCount <= 0) return 0;
    return rowCount * rowHeightForScreen(scr) + effectiveListBottomPad(scr);
}

void markDirtyList(ScreenId scr) {
    markDirtyYRange(listStartY(scr), ICM_LCD_HEIGHT);
}

int buildMenuRows(ScreenId scr, const VehicleStateSnapshot& st, MenuRow* rows, int maxRows) {
    int n = 0;
    auto add = [&](const char* lbl, const char* val, bool sub = false, bool ph = false) {
        if (n >= maxRows) return;
        strncpy(rows[n].label, lbl, sizeof(rows[n].label) - 1U);
        rows[n].label[sizeof(rows[n].label) - 1U] = '\0';
        strncpy(rows[n].value, val, sizeof(rows[n].value) - 1U);
        rows[n].value[sizeof(rows[n].value) - 1U] = '\0';
        rows[n].hasSubmenu  = sub;
        rows[n].placeholder = ph;
        n++;
    };

    char vbuf[24];
    const bool useImp = (g_ui.unitModeIdx != 0U);

    switch (scr) {
        case SCR_HOME:
            add("Dash Controls", "", true);
            add("Trip Computer", "", true);
            add("System Info", "", true);
            add("Vehicle Status", st.doorMask ? "AJAR" : "", true);
            add("Settings", "", true);
            break;

        case SCR_TRIP: {
            if (st.rangeMiles >= 0.0f) {
                float dte = useImp ? st.rangeMiles : (st.rangeMiles * 1.60934f);
                snprintf(vbuf, sizeof(vbuf), "%.0f %s", dte, useImp ? "mi" : "km");
            } else snprintf(vbuf, sizeof(vbuf), "--");
            add("D.T.E.", vbuf);

            if (st.rpm > 0U && st.instMpg > 0.1f) {
                snprintf(vbuf, sizeof(vbuf), "%.1f mpg", st.instMpg);
            } else snprintf(vbuf, sizeof(vbuf), "--.- mpg");
            add("Inst. Fuel", vbuf);

            if (st.avgMpg > 0.1f) snprintf(vbuf, sizeof(vbuf), "%.1f mpg", st.avgMpg);
            else snprintf(vbuf, sizeof(vbuf), "--.- mpg");
            add("Avg. Fuel", vbuf);

            snprintf(vbuf, sizeof(vbuf), "%.1f %s",
                     useImp ? st.tripMiles : (st.tripMiles * 1.60934f),
                     useImp ? "mi" : "km");
            add("Trip Dist.", vbuf);

            snprintf(vbuf, sizeof(vbuf), "%.0f %s",
                     useImp ? st.speedMph : (static_cast<float>(st.speedKph10) * 0.1f),
                     useImp ? "mph" : "km/h");
            add("Speed", vbuf);

            if (st.coolantC > -60) {
                snprintf(vbuf, sizeof(vbuf), "%d %c", useImp ? cToF(st.coolantC) : st.coolantC, useImp ? 'F' : 'C');
            } else snprintf(vbuf, sizeof(vbuf), "--");
            add("Coolant Temp", vbuf);

            snprintf(vbuf, sizeof(vbuf), "%+.1f PSI (PK %+.1f)", st.boostPsi, st.peakBoostPsi);
            add("Turbo Boost", vbuf);

            snprintf(vbuf, sizeof(vbuf), "%u", static_cast<unsigned>(st.rpm));
            add("Engine RPM", vbuf);

            add("Reset Trip", "TAP/ENT");
            break;
        }

        case SCR_OBUS_INFO: {
            // Software-only Virtual O-Bus status (NO physical audio passthrough / MOST HW)
            add("Audio Passthrough", "NONE (NO HW)");
            add("Physical MOST Ring", "NONE (NO HW)");
            const char* obusState = ((g_ui.busTxFlags & ICM_BUSTX_VIRTUAL_OBUS) != 0U)
                                        ? ((g_ui.debugMode == ICM_DBG_ON_FAKE) ? "FAKE ACTIVE" : "SW ACTIVE")
                                        : "OFF";
            add("O-Bus Emulation", obusState);
            snprintf(vbuf, sizeof(vbuf), "0x%03X", static_cast<unsigned>(st.obusLastReqId));
            add("Last Poll Req ID", st.obusQueries ? vbuf : "--");
            snprintf(vbuf, sizeof(vbuf), "SID %02X / NRC %02X",
                     static_cast<unsigned>(st.obusLastSid),
                     static_cast<unsigned>(st.obusLastNrc));
            add("Last Resp", st.obusQueries ? vbuf : "--");
            snprintf(vbuf, sizeof(vbuf), "%lu / %lu",
                     static_cast<unsigned long>(st.obusQueries),
                     static_cast<unsigned long>(st.obusRejects));
            add("O-Bus Q / Rejects", vbuf);
            break;
        }

        case SCR_VEHICLE: {
            add("Check Status", (st.statusBits & ICM_TEL_MIL_ON) ? "CHECK ENG" : "CHECK OK");
            snprintf(vbuf, sizeof(vbuf), "0x%02X", static_cast<unsigned>(st.doorMask));
            add("Doors / Trunk", st.doorMask ? vbuf : "ALL CLOSED");
            add("Brake Pedal", (st.statusBits & ICM_TEL_BRAKE) ? "PRESSED" : "OFF");
            snprintf(vbuf, sizeof(vbuf), "%.1f V", static_cast<float>(st.batteryMv) / 1000.0f);
            add("Battery", st.batteryMv > 0U ? vbuf : "--.- V");
            snprintf(vbuf, sizeof(vbuf), "%+.1f PSI", st.boostPsi);
            add("Boost / MAP", vbuf);
            snprintf(vbuf, sizeof(vbuf), "0x%04X", static_cast<unsigned>(st.ign060Word));
            add("Ignition 0x060", vbuf);
            add("ICM2 Marriage", icm2MarriageStatusLabel(st));
            add("VIN", st.vin[0] ? st.vin : USER_VEHICLE_VIN);
            break;
        }

        case SCR_DASH_CTRL:
            break;

        case SCR_SETTINGS:
            add("System Settings", "", true);
            add("Date & Time", "", true);
            add("Sound & Signals", "", true);
            add("Climate System", "", true);
            add("Theft Alarm", "", true);
            add("Rain Sensor", "", true);
            add("Display & Night Panel", "", true);
            add("espTECH32", "TECH2/FLASH/BUS", true);
            break;

        case SCR_SET_SYSTEM: {
            static const char* UNITS[3] = { "Metric", "Imperial", "US" };
            static const char* LOCKS[2] = { "All Doors", "Driver 1st" };
            static const char* SCALES[3]= { "0-260 km/h", "0-140 km/h", "Both" };
            static const char* LANGS[2] = { "US English", "UK English" };
            add("Units", UNITS[g_ui.unitModeIdx % 3U]);
            add("Door Locking", LOCKS[g_ui.lockModeIdx % 2U]);
            add("Speed Scale Sel.", SCALES[g_ui.speedScaleIdx % 3U]);
            add("Language", LANGS[g_ui.langIdx % 2U]);
            add("Service Info", (st.statusBits & ICM_TEL_SERVICE_ACK) ? "ACK OK" : "Reset Ind.");
            add("SID Speed Warn", g_ui.sidSpeedWarnEnabled ? "ON" : "OFF");
            break;
        }

        case SCR_SET_DATETIME:
            snprintf(vbuf, sizeof(vbuf), "%02u", static_cast<unsigned>(g_ui.editHour));
            add("Hour", vbuf);
            snprintf(vbuf, sizeof(vbuf), "%02u", static_cast<unsigned>(g_ui.editMinute));
            add("Minute", vbuf);
            snprintf(vbuf, sizeof(vbuf), "%04u", static_cast<unsigned>(g_ui.editYear));
            add("Year", vbuf);
            snprintf(vbuf, sizeof(vbuf), "%02u", static_cast<unsigned>(g_ui.editMonth));
            add("Month", vbuf);
            snprintf(vbuf, sizeof(vbuf), "%02u", static_cast<unsigned>(g_ui.editDay));
            add("Day", vbuf);
            add("Format", g_ui.clock24h ? "24H" : "12H");
            add("Sync DS1339 & BCM", "0x670 TX");
            break;

        case SCR_SET_SOUND: {
            static const char* VOL[4] = { "Off", "Low", "Medium", "High" };
            add("Speed Dependent", VOL[g_ui.soundSpdVol % 4U]);
            add("TA / Alarm Volume", VOL[g_ui.soundTaVol % 4U]);
            add("Chime Speaker", ENABLE_CHIME_SPEAKER ? "ON" : "STUB (OFF)");
            break;
        }

        case SCR_SET_CLIMATE: {
            static const char* AC[3] = { "Auto", "Manual", "A/C Off" };
            add("A/C Mode", AC[g_ui.climateAcMode % 3U]);
            add("Dual / Single Zone", g_ui.climateZone ? "Single" : "Dual");
            add("Rear Defroster", g_ui.climateDefrost ? "Auto" : "Manual");
            snprintf(vbuf, sizeof(vbuf), "Level %u", static_cast<unsigned>(g_ui.climateSeatHt));
            add("Heated Seats", vbuf);
            break;
        }

        case SCR_SET_ALARM:
            add("Theft Alarm", g_ui.alarmMode ? "Door only" : "Full alarm");
            break;

        case SCR_SET_RAIN: {
            static const char* RS[3] = { "Low", "Medium", "High" };
            add("Rain Sensitivity", RS[g_ui.rainSens % 3U]);
            break;
        }

        case SCR_SET_DISPLAY:
            add("Night Panel", g_ui.nightPanel ? "ON" : "OFF");
            add("Auto-Dim Sync", (g_ui.dispGuardFlags & ICM_DISP_AUTO_DIM_SYNC) ? "ON" : "OFF");
            add("Night Scr Off", (g_ui.dispGuardFlags & ICM_DISP_NIGHT_SCR_OFF) ? "ON" : "OFF");
            add("Reverse Scr Off", (g_ui.dispGuardFlags & ICM_DISP_REV_SCR_OFF) ? "ON" : "OFF");
            snprintf(vbuf, sizeof(vbuf), "%u", static_cast<unsigned>(g_ui.manualBrt));
            add("Brightness +", vbuf);
            add("Brightness -", vbuf);
            snprintf(vbuf, sizeof(vbuf), "%d px", TOP_CROP_PIXELS);
            add("Top Bezel Crop", vbuf);
            break;

        case SCR_SET_EXTRA: {
            static const char* const SID_PAGES[ICM_SID_PAGE_COUNT] = {
                "D.T.E+MPG", "Fuel Avg", "Avg Speed", "Speed Warn", "Trip Dist", "Date"
            };
            const bool isMarried = (st.statusBits & ICM_TEL_MARRIED_045) != 0U;
            uint8_t activeSpec = 0U;
            if (g_ui.specialFlags & ICM_SPEC_COMFORT_BLINKERS) activeSpec++;
            if (g_ui.specialFlags & ICM_SPEC_EXTRA_MASTER)     activeSpec++;
            if (g_ui.specialFlags & ICM_SPEC_CHMSL_3BLINK)     activeSpec++;
            if (g_ui.specialFlags & ICM_SPEC_PUSH_START)       activeSpec++;
            snprintf(vbuf, sizeof(vbuf), "%u/4 ON", static_cast<unsigned>(activeSpec));
            add("ESP32 TECH2", "LAUNCH >", true);
            add("FLASHER", flasherEngine().isRunning() ? "RUNNING" : "SD PACKAGES", true);
            add("GoCAN DTC Scanner", st.dtcCount ? "VIEW DTCS" : "SCAN", true);
            add("USB SD DRIVE", usbSdAppIsActive() ? "MOUNTED" : "MSC / PC >", true);
            add("SD Logger Config", (st.loggingMode == LOG_OFF) ? "OFF" : st.sdActivePath, true);
            add("USB Passthrough", (st.ptMode == PT_OFF) ? "OFF" : "ACTIVE", true);
            add("Gauge Test Mode", isGaugeTestMode() ? "ON" : "OFF");
            add("THEME", themeDisplayName(g_ui.savedTheme), true);
            add("Special", activeSpec ? vbuf : "ALL OFF", true);
            const uint8_t txActive = static_cast<uint8_t>(g_ui.busTxFlags & 0x1FU);
            const char* icmSubLbl  = "CUSTOM";
            if (g_ui.debugMode == ICM_DBG_ON_FAKE) {
                icmSubLbl = (g_ui.busTxFlags & ICM_BUSTX_MARRIAGE_045) ? "FAKE MARRIED" : (txActive ? "CUSTOM" : "ALL OFF");
            } else if (g_ui.debugMode == ICM_DBG_OFF) {
                icmSubLbl = (g_ui.busTxFlags & ICM_BUSTX_MARRIAGE_045) ? (isMarried ? "MARRIED" : "VIRGIN")
                                                                       : (txActive ? "CUSTOM" : "ALL OFF");
            } else if (txActive == 0U) {
                icmSubLbl = "ALL OFF";
            } else if (g_ui.debugMode == ICM_DBG_ON_ESP_BTN && txActive == ICM_BUSTX_ICM2_PERIODIC) {
                icmSubLbl = "ESP/SIDC";
            }
            add("ICM2 / O-Bus", icmSubLbl, true);
            add("DEBUG", debugModeLabel(g_ui.debugMode));
            add("SID Active Page", SID_PAGES[g_ui.uiSidPage % ICM_SID_PAGE_COUNT]);
            add("SID Speed Warn", g_ui.sidSpeedWarnEnabled ? "ON" : "OFF");
            const unsigned limitDisp = useImp
                ? static_cast<unsigned>(g_ui.sidSpeedWarnMph)
                : static_cast<unsigned>(lroundf(g_ui.sidSpeedWarnMph * 1.60934f));
            if (g_ui.sidSpeedWarnEnabled) {
                snprintf(vbuf, sizeof(vbuf), "%u %s", limitDisp, useImp ? "mph" : "km/h");
            } else {
                snprintf(vbuf, sizeof(vbuf), "OFF (%u %s)", limitDisp, useImp ? "mph" : "km/h");
            }
            add("Speed Warn Limit", vbuf);
            add("SECURITY ACCESS", "TECH2 SAS >", true);
            add("SAAB WIS", "9-3 / 9-5 WIS >", true);
            add("GAMES", gamesEnabledCount() > 0 ? "PLAY >" : "NONE BUILT", true);
            break;
        }

        case SCR_GAMES:
            for (int gi = 0; gi < gamesEnabledCount(); gi++) {
                add(gamesEnabledName(gi), "LAUNCH >", true);
            }
            break;

        case SCR_THEME_MENU:
            add("COLOR", themeDisplayName(g_ui.savedTheme));
            add("TOUCH", g_ui.navSwipeMode ? "SWIPE" : "BUTTONS", true);
            add("CUSTOM COLOR", "HUE / SAT / BG", true);
            break;

        case SCR_THEME_TOUCH:
            add("SWIPE", g_ui.navSwipeMode ? "SWIPE" : "BUTTONS");
            add("COLOR", navTouchColorName(g_ui.navTouchColorIdx));
            break;

        case SCR_EXTRA_ICM2_OBUS: {
            auto busFeatLabel = [&](uint8_t bit) -> const char* {
                return ((g_ui.busTxFlags & bit) != 0U) ? "ON" : "OFF";
            };
            const bool isMarried = (st.statusBits & ICM_TEL_MARRIED_045) != 0U;
            const bool vArmed    = isMarried && (g_ui.virginArmUntilMs != 0U) &&
                                   (static_cast<int32_t>(millis() - g_ui.virginArmUntilMs) < 0);
            add("Audio / O-Bus Emu", busFeatLabel(ICM_BUSTX_VIRTUAL_OBUS));
            add("ICM2 Marriage TX", busFeatLabel(ICM_BUSTX_MARRIAGE_045));
            add("ICM2 I-Bus TX", busFeatLabel(ICM_BUSTX_ICM2_PERIODIC));
            add("I-Bus 12V Wake", busFeatLabel(ICM_BUSTX_HV_WAKE_100));
            add("T8 Card-7 Poll", busFeatLabel(ICM_BUSTX_T8_CARD7_POLL));
            const char* icmStVal = (g_ui.debugMode == ICM_DBG_ON_FAKE)
                                       ? ((g_ui.busTxFlags & ICM_BUSTX_MARRIAGE_045) ? "FAKE MARRIED" : "FAKE (TX OFF)")
                                       : (vArmed ? "TAP TO VIRGINIZE"
                                                 : (isMarried ? "MARRIED (DIVORCE)" : "VIRGIN (TECH2)"));
            add("ICM2 Status", icmStVal);
            break;
        }

        case SCR_EXTRA_SPECIAL: {
            static const char* const LOG_LBL[4] = { "OFF", "I-BUS", "P-BUS", "BOTH" };
            add("LOGGING", LOG_LBL[static_cast<uint8_t>(st.loggingMode) & 0x03U], true);
            add("Auto-Dim Sync", (g_ui.dispGuardFlags & ICM_DISP_AUTO_DIM_SYNC) ? "ON" : "OFF");
            add("Night Panel Scr Off", (g_ui.dispGuardFlags & ICM_DISP_NIGHT_SCR_OFF) ? "ON" : "OFF");
            add("Reverse Scr Off", (g_ui.dispGuardFlags & ICM_DISP_REV_SCR_OFF) ? "ON" : "OFF");
            add("Over-Temp Guard", (g_ui.dispGuardFlags & ICM_DISP_OVERTEMP_GUARD) ? "ON" : "OFF");
            add("ERR Toast Alerts", (g_ui.dispGuardFlags & ICM_DISP_CRC_ALERTS) ? "ON" : "OFF");
            {
                const uint8_t blinkMask = ICM_SPEC_COMFORT_BLINKERS | ICM_SPEC_EXTRA_FRONT_FOG | ICM_SPEC_EXTRA_REAR_FOG |
                                          ICM_SPEC_CHMSL_3BLINK | ICM_SPEC_EXTRA_REAR_BRAKE | ICM_SPEC_EXTRA_REAR_REVERSE;
                const unsigned onCnt = static_cast<unsigned>(__builtin_popcount(g_ui.specialFlags & blinkMask));
                snprintf(vbuf, sizeof(vbuf), "%u/6 ON", onCnt);
                add("MORE BLINKS", onCnt ? vbuf : "ALL OFF", true);
            }
            add("PUSH START", (g_ui.specialFlags & ICM_SPEC_PUSH_START) ? "ON" : "OFF");
            break;
        }

        case SCR_SPECIAL_EXTRA_BLINK:   // SPECIAL > MORE BLINKS (all lighting assist toggles)
            add("Comfort Turn (3-Blink)", (g_ui.specialFlags & ICM_SPEC_COMFORT_BLINKERS) ? "ON" : "OFF");
            add("Turn Fog (Front)", (g_ui.specialFlags & ICM_SPEC_EXTRA_FRONT_FOG) ? "ON" : "OFF");
            add("Turn Fog (Rear)", (g_ui.specialFlags & ICM_SPEC_EXTRA_REAR_FOG) ? "ON" : "OFF");
            add("High Middle 3-Blink", (g_ui.specialFlags & ICM_SPEC_CHMSL_3BLINK) ? "ON" : "OFF");
            add("Extra Brake Blink", (g_ui.specialFlags & ICM_SPEC_EXTRA_REAR_BRAKE) ? "ON" : "OFF");
            add("Extra Reverse Blink", (g_ui.specialFlags & ICM_SPEC_EXTRA_REAR_REVERSE) ? "ON" : "OFF");
            break;

        case SCR_SYS_INFO: {
            ErrUiState errSt{};
            getErrorUiState(millis(), errSt);
            snprintf(vbuf, sizeof(vbuf), "P:%s  I:%s",
                     (st.c1LinkOk && st.pbusOk) ? "OK" : "OFF",
                     (st.c2LinkOk && st.ibusOk) ? "OK" : "OFF");
            add("P-Bus / I-Bus", vbuf);
            add("C6_2 (I-Bus/RTC)", st.c2LinkOk ? "ONLINE" : "OFFLINE");
            add("C6_1 (P-Bus/HPD)", st.c1LinkOk ? "ONLINE" : "OFFLINE");
            snprintf(vbuf, sizeof(vbuf), "%lu / %lu",
                     static_cast<unsigned long>(st.obusQueries),
                     static_cast<unsigned long>(st.obusRejects));
            add("Virtual O-Bus Q/Rej", vbuf);
            add("ICM2 Marriage", icm2MarriageStatusLabel(st));
            add("VIN", st.vin[0] ? st.vin : USER_VEHICLE_VIN);
            snprintf(vbuf, sizeof(vbuf), "%u ENT (IGN:%lu)",
                     static_cast<unsigned>(errSt.entryCount),
                     static_cast<unsigned long>(st.bootCrcIgnored));
            add("Error Log / Boot", vbuf, true);
            add("Clear All Errors", errSt.badgeActive ? "CLR ERR" : "NONE");
            snprintf(vbuf, sizeof(vbuf), "%lu / %lu",
                     static_cast<unsigned long>(st.uartDrops),
                     static_cast<unsigned long>(st.crcErrors));
            add("UART Drops / CRC", vbuf);
            snprintf(vbuf, sizeof(vbuf), "%lu / %lu",
                     static_cast<unsigned long>(st.c2CrcErrors),
                     static_cast<unsigned long>(st.c1CrcErrors));
            add("C6 CRC (C2 / C1)", vbuf);
            snprintf(vbuf, sizeof(vbuf), "%.1f / %u Hz%s",
                     static_cast<float>(g_ui.measuredFpsX10) * 0.1f,
                     static_cast<unsigned>(g_ui.targetFpsTier),
                     g_ui.lcdBackpressurePaused ? " BP" : "");
            add("FPS", vbuf);
            snprintf(vbuf, sizeof(vbuf), "%.2f / %.2f ms",
                     static_cast<float>(g_ui.avgDrawUs) * 0.001f,
                     static_cast<float>(g_ui.avgDmaWaitUs) * 0.001f);
            add("Draw / DMA Wait", vbuf);
            snprintf(vbuf, sizeof(vbuf), "%.1f/%u (%luKB)",
                     static_cast<float>(g_ui.avgStripsSentX10) * 0.1f,
                     static_cast<unsigned>(g_displayHw.stripCount()),
                     static_cast<unsigned long>(g_ui.freeIntHeapBytes / 1024UL));
            add("Strips / IntHeap", vbuf);
            snprintf(vbuf, sizeof(vbuf), "I:%lu P:%lu",
                     static_cast<unsigned long>(st.loggedIBus),
                     static_cast<unsigned long>(st.loggedPBus));
            add("SD Frames", vbuf);
            add("SD Logger", (st.loggingMode == LOG_OFF) ? "OFF" : (st.logEnabled ? "RECORDING" : "ERR"), true);
            add("Save / Flush SD", "NOW");
            break;
        }

        case SCR_ERR_LOG: {
            copyErrorLogSnapshot(s_errLogEntries, ICM_ERR_RING_CAPACITY, s_errLogCount);
            snprintf(vbuf, sizeof(vbuf), "IGN:%lu", static_cast<unsigned long>(st.bootCrcIgnored));
            add("CLEAR ALL ERRORS", s_errLogCount > 0U ? vbuf : "EMPTY");
            if (s_errLogCount == 0U) {
                add("No Logged Errors", vbuf);
            } else {
                for (size_t i = 0U; i < s_errLogCount && n < maxRows; ++i) {
                    const ErrLogEntry& e = s_errLogEntries[i];
                    const uint32_t secTotal = e.tsMs / 1000UL;
                    char lblBuf[28];
                    snprintf(lblBuf, sizeof(lblBuf), "%02lu:%02lu %s",
                             static_cast<unsigned long>(secTotal / 60UL),
                             static_cast<unsigned long>(secTotal % 60UL),
                             errSourceName(e.src));
                    if (e.count > 1U) {
                        snprintf(vbuf, sizeof(vbuf), "%s x%u", e.msg, static_cast<unsigned>(e.count));
                    } else {
                        strncpy(vbuf, e.msg, sizeof(vbuf) - 1U);
                        vbuf[sizeof(vbuf) - 1U] = '\0';
                    }
                    add(lblBuf, vbuf);
                }
            }
            break;
        }

        case SCR_FLASHER_BROWSER:
            n = flasherUiBuildBrowserRows(rows, maxRows);
            break;

        case SCR_EXTRA_THEME:
        case SCR_WIN_CTRL:
        case SCR_GOCAN_DTC:
        case SCR_SPECIAL_LOGGING:
        case SCR_SPECIAL_PASSTHROUGH:
        case SCR_FLASHER_DETAIL:
        case SCR_FLASHER_PROGRESS:
        case SCR_USB_SD_DRIVE:
            break;
    }
    return n;
}

void clampScroll(ScreenId scr, int rowCount) {
    StackFrame& f = curFrame();
    if (scr == SCR_EXTRA_THEME || scr == SCR_SET_DATETIME ||
        scr == SCR_SPECIAL_LOGGING || scr == SCR_SPECIAL_PASSTHROUGH ||
        scr == SCR_USB_SD_DRIVE) {
        f.selectedIdx = 0;
        f.scrollPx    = 0.0f;
        return;
    }
    if (scr == SCR_WIN_CTRL) {
        if (f.selectedIdx < 0) f.selectedIdx = 0;
        if (f.selectedIdx >= 4) f.selectedIdx = 3;
        f.scrollPx = 0.0f;
        return;
    }
    if (scr == SCR_DASH_CTRL) {
        if (f.selectedIdx < 0) f.selectedIdx = 0;
        if (f.selectedIdx >= 13) f.selectedIdx = 12;
        const int visH       = ICM_LCD_HEIGHT - UI_SUB_BODY_TOP;
        const int totalH     = effectiveDashTotalH();
        const float maxScr   = static_cast<float>((totalH > visH) ? (totalH - visH) : 0);
        if (f.scrollPx < 0.0f) f.scrollPx = 0.0f;
        if (f.scrollPx > maxScr) f.scrollPx = maxScr;
        return;
    }
    if (scr == SCR_GOCAN_DTC) {
        const size_t dtcCnt = dtcStoreCount();
        if (dtcCnt == 0U) {
            f.selectedIdx = 0;
            f.scrollPx    = 0.0f;
            return;
        }
        if (f.selectedIdx < 0) f.selectedIdx = 0;
        if (f.selectedIdx >= static_cast<int>(dtcCnt)) f.selectedIdx = static_cast<int>(dtcCnt) - 1;
        const int cardH    = 66;
        const int dtcVisH  = GOCAN_LIST_VIS_H;
        const int totalH   = static_cast<int>(dtcCnt) * cardH;
        const float maxScr = static_cast<float>((totalH > dtcVisH) ? (totalH - dtcVisH) : 0);
        if (f.scrollPx < 0.0f) f.scrollPx = 0.0f;
        if (f.scrollPx > maxScr) f.scrollPx = maxScr;
        return;
    }
    if (f.selectedIdx < 0) f.selectedIdx = 0;
    if (f.selectedIdx >= rowCount && rowCount > 0) f.selectedIdx = rowCount - 1;
    const int visH        = listVisibleHeight(scr);
    const int totalH      = listTotalHeight(scr, rowCount);
    const float maxScroll = static_cast<float>((totalH > visH) ? (totalH - visH) : 0);
    if (f.scrollPx < 0.0f) f.scrollPx = 0.0f;
    if (f.scrollPx > maxScroll) f.scrollPx = maxScroll;
}

float computeMenuCenterScrollTarget(ScreenId scr, int selectedIdx, int rowCount) {
    if (rowCount <= 0) return 0.0f;
    const int idx        = constrain(selectedIdx, 0, rowCount - 1);
    const int rowH       = rowHeightForScreen(scr);
    const int listVisH   = listVisibleHeight(scr);
    const int totalH     = listTotalHeight(scr, rowCount);
    const float maxScr   = static_cast<float>((totalH > listVisH) ? (totalH - listVisH) : 0);
    const int viewportH  = isSwipeNavActive(scr, false) ? listVisH : (UI_BODY_BOT - listStartY(scr));
    const float itemCenterY = static_cast<float>(idx * rowH) + static_cast<float>(rowH) * 0.5f;
    const float target      = itemCenterY - static_cast<float>(viewportH) * 0.5f;
    return constrain(target, 0.0f, maxScr);
}

void updateMenuSelectionFromScroll(ScreenId scr, int rowCount) {
    if (rowCount <= 0) return;
    StackFrame& f = curFrame();
    if (rowCount == 1) {
        f.selectedIdx = 0;
        return;
    }
    const int visH     = listVisibleHeight(scr);
    const int totalH   = listTotalHeight(scr, rowCount);
    const float maxScr = static_cast<float>((totalH > visH) ? (totalH - visH) : 0);
    if (maxScr >= static_cast<float>(rowCount - 1) * 14.0f) {
        const float norm = constrain(f.scrollPx / maxScr, 0.0f, 1.0f);
        const int idx    = static_cast<int>(lroundf(norm * static_cast<float>(rowCount - 1)));
        f.selectedIdx    = constrain(idx, 0, rowCount - 1);
    }
}

void ensureSelectionVisible(ScreenId scr, int rowCount) {
    StackFrame& f = curFrame();
    clampScroll(scr, rowCount);
    if (scr == SCR_EXTRA_THEME || scr == SCR_WIN_CTRL || scr == SCR_SET_DATETIME ||
        scr == SCR_SPECIAL_LOGGING || scr == SCR_SPECIAL_PASSTHROUGH ||
        scr == SCR_USB_SD_DRIVE) return;
    if (scr == SCR_DASH_CTRL) {
        const int visH     = ICM_LCD_HEIGHT - UI_SUB_BODY_TOP;
        const int totalH   = effectiveDashTotalH();
        const float maxScr = static_cast<float>((totalH > visH) ? (totalH - visH) : 0);
        const float wantY  = (f.selectedIdx >= 11) ? maxScr : ((f.selectedIdx >= 7) ? 180.0f : 0.0f);
        f.scrollPx = wantY;
        clampScroll(scr, 0);
        return;
    }
    if (scr == SCR_GOCAN_DTC) {
        const int cardH    = 66;
        const int dtcVisH  = GOCAN_LIST_VIS_H;
        const float rowTop = static_cast<float>(f.selectedIdx * cardH);
        const float rowBot = rowTop + static_cast<float>(cardH);
        if (rowTop < f.scrollPx) {
            f.scrollPx = rowTop;
        } else if (rowBot > (f.scrollPx + static_cast<float>(dtcVisH))) {
            f.scrollPx = rowBot - static_cast<float>(dtcVisH);
        }
        clampScroll(scr, rowCount);
        return;
    }
    const float target        = computeMenuCenterScrollTarget(scr, f.selectedIdx, rowCount);
    g_ui.menuScrollTarget     = target;
    g_ui.menuAutoCenterActive = (fabsf(target - f.scrollPx) > 0.4f);
    g_ui.scrollVel            = 0.0f;
    if (!g_ui.menuAutoCenterActive) {
        f.scrollPx = target;
    }
    clampScroll(scr, rowCount);
}

void saveLiveThemeToNvs() {
    if (saveThemeNvs(g_ui.liveTheme)) {
        g_ui.savedTheme = g_ui.liveTheme;
        showToast("THEME SAVED");
    } else {
        showToast("NVS SAVE ERR");
    }
    markDirtySubHeader();
    markDirtyYRange(themeActionY(SCR_EXTRA_THEME), effectiveBodyBot(SCR_EXTRA_THEME, false));
}

void handleUsbSdExitAction(uint32_t nowMs) {
    const UsbSdExitResult res = usbSdAppRequestExit(nowMs);
    if (res == USB_SD_EXIT_NEEDS_CONFIRM) {
        showToast("EJECT ON PC OR TAP AGAIN", 2500UL);
        markDirtyBody();
        return;
    }
    popScreen();
    showToast(res == USB_SD_EXIT_DONE_OK ? "SD REMOUNTED OK" : "SD NOT DETECTED", 2000UL);
}

void activateSelectedRow(const VehicleStateSnapshot& st) {
    StackFrame& f = curFrame();
    const int idx = f.selectedIdx;
    const uint32_t nowMs = millis();

    switch (f.screen) {
        case SCR_HOME:
            if      (idx == 0) pushScreen(SCR_DASH_CTRL);
            else if (idx == 1) pushScreen(SCR_TRIP);
            else if (idx == 2) pushScreen(SCR_SYS_INFO);
            else if (idx == 3) pushScreen(SCR_VEHICLE);
            else if (idx == 4) pushScreen(SCR_SETTINGS);
            break;

        case SCR_TRIP:
            if (idx == 8) {
                UiOutboundCmd cmd{};
                cmd.type = UI_CMD_RESET_TRIP;
                pushUiCommand(cmd);
                showToast("TRIP RESET");
            }
            break;

        case SCR_OBUS_INFO:
            break;

        case SCR_DASH_CTRL:
            if      (idx == DASH_HIT_BRT_DOWN)   triggerDashSwitch(DASH_SW_DIM_DOWN, st);
            else if (idx == DASH_HIT_BRT_UP)     triggerDashSwitch(DASH_SW_DIM_UP, st);
            else if (idx == DASH_HIT_NIGHTPANEL) triggerDashSwitch(DASH_SW_NIGHT_PANEL, st);
            else if (idx == DASH_HIT_ESP)        triggerDashSwitch(DASH_SW_ESP_OFF, st);
            else if (idx == DASH_HIT_CUSTOMIZE)  triggerDashSwitch(DASH_SW_CUSTOM_MENU, st);
            else if (idx == DASH_HIT_CLEAR)      triggerDashSwitch(DASH_SW_CLEAR, st);
            else if (idx == DASH_HIT_SELECT)     triggerDashSwitch(DASH_SW_SELECT, st);
            else if (idx <= 10)                  showToast("PRESS & HOLD WINDOW");
            else if (idx == 11)                  showToast("HOLD START TO CRANK");
            else if (idx == 12) {
                if (st.speedMph > TRUNK_MAX_SPEED_MPH || st.speedKph10 > TRUNK_MAX_SPEED_KPH10) {
                    showToast("SPEED > 5 MPH");
                } else if (!st.c2LinkOk && !isGaugeTestMode()) {
                    icm2_notify_error(ERR_SRC_C6_LINK, TRUNK_AE_CAN_ID, "C6_2 I-BUS OFFLINE", true);
                    showToast("ERR: BUS OFFLINE", 2000UL);
                    markDirtySidDock();
                } else {
                    g_ui.trunkTxVisUntilMs = nowMs + 350UL;
                    sendTrunkReleaseCmd();
                    if (isGaugeTestMode()) {
                        showToast("TRUNK SENT", 1600UL);
                    }
                }
            }
            break;

        case SCR_WIN_CTRL:
            showToast("PRESS & HOLD WINDOW");
            break;

        case SCR_SETTINGS:
            if      (idx == 0) pushScreen(SCR_SET_SYSTEM);
            else if (idx == 1) pushScreen(SCR_SET_DATETIME, &st);
            else if (idx == 2) pushScreen(SCR_SET_SOUND);
            else if (idx == 3) pushScreen(SCR_SET_CLIMATE);
            else if (idx == 4) pushScreen(SCR_SET_ALARM);
            else if (idx == 5) pushScreen(SCR_SET_RAIN);
            else if (idx == 6) pushScreen(SCR_SET_DISPLAY);
            else if (idx == 7) pushScreen(SCR_SET_EXTRA);
            break;

        case SCR_SET_SYSTEM:
            if      (idx == 0) {
                g_ui.unitModeIdx = static_cast<uint8_t>((g_ui.unitModeIdx + 1U) % 3U);
                g_ui.unitSyncHoldUntilMs = nowMs + 500UL;
                sendCustom310();
                sendSidAction(SID_ACT_SYNC_PREFS);
                commitSettingsNvsNow();
            }
            else if (idx == 1) {
                g_ui.lockModeIdx = static_cast<uint8_t>((g_ui.lockModeIdx + 1U) % 2U);
                g_ui.lockSyncHoldUntilMs = nowMs + 500UL;
                sendCustom310();
                commitSettingsNvsNow();
            }
            else if (idx == 2) { g_ui.speedScaleIdx = static_cast<uint8_t>((g_ui.speedScaleIdx + 1U) % 3U); commitSettingsNvsNow(); }
            else if (idx == 3) { g_ui.langIdx = static_cast<uint8_t>((g_ui.langIdx + 1U) % 2U); commitSettingsNvsNow(); }
            else if (idx == 4) { triggerDashSwitch(DASH_SW_SERVICE_RESET, st); }
            else if (idx == 5) {
                g_ui.sidSpeedWarnEnabled = !g_ui.sidSpeedWarnEnabled;
                g_ui.sidBtnFlashUntilMs  = nowMs + 350UL;
                sendSidSpeedWarnEnable(g_ui.sidSpeedWarnEnabled);
                commitSettingsNvsNow();
                showToast(g_ui.sidSpeedWarnEnabled ? "SPEED WARN ON" : "SPEED WARN OFF");
            }
            break;

        case SCR_SET_DATETIME:
            // PIN_BTN_RIGHT (NAV_ENTER) saves directly to DS1339 + triggers 0x670 BCM sync
            sendRtcSync();
            commitSettingsNvsNow();
            break;

        case SCR_SET_SOUND:
            if      (idx == 0) { g_ui.soundSpdVol = static_cast<uint8_t>((g_ui.soundSpdVol + 1U) % 4U); commitSettingsNvsNow(); }
            else if (idx == 1) { g_ui.soundTaVol  = static_cast<uint8_t>((g_ui.soundTaVol + 1U) % 4U);  commitSettingsNvsNow(); }
            break;

        case SCR_SET_CLIMATE:
            if      (idx == 0) { g_ui.climateAcMode  = static_cast<uint8_t>((g_ui.climateAcMode + 1U) % 3U); sendCustom310(); commitSettingsNvsNow(); }
            else if (idx == 1) { g_ui.climateZone    = static_cast<uint8_t>((g_ui.climateZone + 1U) % 2U);   commitSettingsNvsNow(); }
            else if (idx == 2) { g_ui.climateDefrost = !g_ui.climateDefrost;                                commitSettingsNvsNow(); }
            else if (idx == 3) { g_ui.climateSeatHt  = static_cast<uint8_t>((g_ui.climateSeatHt + 1U) % 4U); commitSettingsNvsNow(); }
            break;

        case SCR_SET_ALARM:
            g_ui.alarmMode = static_cast<uint8_t>((g_ui.alarmMode + 1U) % 2U);
            commitSettingsNvsNow();
            break;

        case SCR_SET_RAIN:
            g_ui.rainSens = static_cast<uint8_t>((g_ui.rainSens + 1U) % 3U);
            commitSettingsNvsNow();
            break;

        case SCR_SET_DISPLAY:
            if      (idx == 0) triggerDashSwitch(DASH_SW_NIGHT_PANEL, st);
            else if (idx == 1) {
                g_ui.dispGuardFlags ^= ICM_DISP_AUTO_DIM_SYNC;
                commitSettingsNvsNow();
                showToast((g_ui.dispGuardFlags & ICM_DISP_AUTO_DIM_SYNC) ? "AUTO-DIM ON" : "AUTO-DIM OFF");
            } else if (idx == 2) {
                g_ui.dispGuardFlags ^= ICM_DISP_NIGHT_SCR_OFF;
                commitSettingsNvsNow();
                showToast((g_ui.dispGuardFlags & ICM_DISP_NIGHT_SCR_OFF) ? "NIGHT SCR OFF: ON" : "NIGHT SCR OFF: OFF");
            } else if (idx == 3) {
                g_ui.dispGuardFlags ^= ICM_DISP_REV_SCR_OFF;
                commitSettingsNvsNow();
                showToast((g_ui.dispGuardFlags & ICM_DISP_REV_SCR_OFF) ? "REV SCR OFF: ON" : "REV SCR OFF: OFF");
            } else if (idx == 4) triggerDashSwitch(DASH_SW_DIM_UP, st);
            else if (idx == 5) triggerDashSwitch(DASH_SW_DIM_DOWN, st);
            break;

        case SCR_SET_EXTRA:
            if (idx == 0) {
                openTech2ConfirmModal();
            } else if (idx == 1) {
                // Standalone soft-reboot FLASHER (display + touch + SD + minimal Flash-Safe UART router)
                const char* blockReason = nullptr;
                if (!icm2CheckFlasherLaunchAllowed(st, millis(), blockReason)) {
                    icm2_notify_error(ERR_SRC_CAN_BUS, 0xE2U, blockReason ? blockReason : "FLASHER BLOCKED", true);
                } else if (flasherEngine().isRunning() || flasherBusSessionActive()) {
                    showToast("FLASHER BUSY");
                } else if (usbSdAppIsActive()) {
                    showToast("CLOSE USB SD DRIVE FIRST");
                } else {
                    commitSettingsNvsNow();
                    showToast("REBOOTING TO FLASHER...", 1500UL);
                    icmLaunchStandalone(ICM_BOOT_FLASHER);
                }
            } else if (idx == 2) {
                pushScreen(SCR_GOCAN_DTC);
            } else if (idx == 3) {
                if (flasherEngine().isRunning() || flasherBusSessionActive()) {
                    showToast("FLASHER BUSY");
                } else {
                    const UsbSdState stMsc = usbSdAppEnter();
                    pushScreen(SCR_USB_SD_DRIVE);
                    if (stMsc == USB_SD_STATE_MOUNTED_TO_PC) {
                        showToast("USB SD MOUNTED TO PC", 1800UL);
                    } else if (!usbSdAppIsSupportedBuild()) {
                        showToast("ENABLE USB-OTG MODE", 2200UL);
                    } else {
                        showToast("SD NOT READY", 2000UL);
                    }
                }
            } else if (idx == 4) {
                pushScreen(SCR_SPECIAL_LOGGING);
            } else if (idx == 5) {
                pushScreen(SCR_SPECIAL_PASSTHROUGH);
            } else if (idx == 6) {
                const bool on = toggleGaugeTestMode();
                showToast(on ? "GAUGE TEST ON" : "GAUGE TEST OFF");
            } else if (idx == 7) {
                pushScreen(SCR_THEME_MENU);
            } else if (idx == 8) {
                pushScreen(SCR_EXTRA_SPECIAL);
            } else if (idx == 9) {
                pushScreen(SCR_EXTRA_ICM2_OBUS);
            } else if (idx == 10) {
                cycleDebugMode();
            } else if (idx == 11) {
                g_ui.uiSidPage = static_cast<uint8_t>((g_ui.uiSidPage + 1U) % ICM_SID_PAGE_COUNT);
                sendSidAction(SID_ACT_NEXT_PAGE);
                commitSettingsNvsNow();
                showToast("SID PAGE NEXT");
            } else if (idx == 12) {
                g_ui.sidSpeedWarnEnabled = !g_ui.sidSpeedWarnEnabled;
                g_ui.sidBtnFlashUntilMs  = nowMs + 350UL;
                sendSidSpeedWarnEnable(g_ui.sidSpeedWarnEnabled);
                commitSettingsNvsNow();
                showToast(g_ui.sidSpeedWarnEnabled ? "SPEED WARN ON" : "SPEED WARN OFF");
            } else if (idx == 13) {
                g_ui.sidSpeedWarnMph = (g_ui.sidSpeedWarnMph >= 110U) ? 55U : static_cast<uint8_t>(g_ui.sidSpeedWarnMph + 5U);
                sendSidAction(SID_ACT_SET_SPEED_WARN, g_ui.sidSpeedWarnMph);
                commitSettingsNvsNow();
                showToast("SID SPD LIMIT");
            } else if (idx == 14) {
                if (flasherEngine().isRunning() || flasherBusSessionActive() || usbSdAppIsActive()) {
                    showToast("SD BUSY");
                } else {
                    pushScreen(SCR_SECURITY_ACCESS);
                }
            } else if (idx == 15) {
                if (flasherEngine().isRunning() || flasherBusSessionActive() || usbSdAppIsActive()) {
                    showToast("SD BUSY");
                } else {
                    commitSettingsNvsNow();
                    showToast("REBOOTING TO SAAB WIS...", 1500UL);
                    icmLaunchStandalone(ICM_BOOT_WIS);
                }
            } else if (idx == 16) {
                if (gamesEnabledCount() > 0) pushScreen(SCR_GAMES);
                else showToast("NO GAMES IN THIS BUILD");
            }
            break;

        case SCR_GAMES:
            if (idx >= 0 && idx < gamesEnabledCount()) {
                const char* parkReason = "";
                if (flasherEngine().isRunning() || flasherBusSessionActive() || usbSdAppIsActive()) {
                    showToast("SD BUSY");
                } else if (!gamesLaunchAllowed(st, parkReason)) {
                    // Park / No-I-Bus interlock: stay in the GAMES menu, no reboot
                    showToast(parkReason, 1800UL);
                } else {
                    commitSettingsNvsNow();
                    showToast("REBOOTING TO GAME...", 1500UL);
                    icmLaunchStandalone(gamesEnabledTarget(idx));
                }
            }
            break;

        case SCR_THEME_MENU:
            if (idx == 0) {
                const uint8_t nextPreset = (g_ui.savedTheme.presetId >= 0)
                                               ? static_cast<uint8_t>((g_ui.savedTheme.presetId + 1) % THEME_PRESET_COUNT)
                                               : 0U;
                g_ui.savedTheme = makePresetTheme(nextPreset);
                g_ui.liveTheme  = g_ui.savedTheme;
                computeThemePalette(g_ui.liveTheme, g_ui.pal);
                saveThemeNvs(g_ui.savedTheme);
                g_ui.themeSeq++;
                markDirtyAll();
                showToast(themeDisplayName(g_ui.savedTheme), 1400UL);
            } else if (idx == 1) {
                pushScreen(SCR_THEME_TOUCH);
            } else if (idx == 2) {
                pushScreen(SCR_EXTRA_THEME);
            }
            break;

        case SCR_THEME_TOUCH:
            if (idx == 0) {
                g_ui.navSwipeMode = !g_ui.navSwipeMode;
                saveTouchThemeNvs(g_ui.navSwipeMode, g_ui.navTouchColorIdx);
                g_ui.rightNavHolding       = false;
                g_ui.rightNavClearFired    = false;
                g_ui.rightEdgeHolding      = false;
                g_ui.rightEdgeClearFired   = false;
                g_ui.touchClearHeld        = false;
                g_ui.touchSelectHeld       = false;
                if (g_ui.navSwipeMode) {
                    g_ui.leftEdgeGlowUntilMs  = (nowMs + SWIPE_EDGE_GLOW_MS) | 1UL;
                    g_ui.rightEdgeGlowUntilMs = (nowMs + SWIPE_EDGE_GLOW_MS) | 1UL;
                    emitUiAudioTick(false);
                }
                clampScroll(SCR_THEME_TOUCH, 2);
                syncTouchModeForCurrentScreen();
                g_ui.themeSeq++;
                markDirtyAll();
                showToast(g_ui.navSwipeMode ? "NAV: SWIPE" : "NAV: BUTTONS", 1400UL);
            } else if (idx == 1) {
                g_ui.navTouchColorIdx = static_cast<uint8_t>((g_ui.navTouchColorIdx + 1U) % NAV_TOUCH_COLOR_COUNT);
                saveTouchThemeNvs(g_ui.navSwipeMode, g_ui.navTouchColorIdx);
                if (g_ui.navSwipeMode) {
                    g_ui.leftEdgeGlowUntilMs  = (nowMs + SWIPE_EDGE_GLOW_MS) | 1UL;
                    g_ui.rightEdgeGlowUntilMs = (nowMs + SWIPE_EDGE_GLOW_MS) | 1UL;
                    emitUiAudioTick(false);
                }
                g_ui.themeSeq++;
                markDirtyAll();
                showToast(navTouchColorName(g_ui.navTouchColorIdx), 1400UL);
            }
            break;

        case SCR_EXTRA_ICM2_OBUS:
            if (idx == 0) {
                toggleBusTxFlag(ICM_BUSTX_VIRTUAL_OBUS, "O-BUS EMU");
            } else if (idx == 1) {
                toggleBusTxFlag(ICM_BUSTX_MARRIAGE_045, "MARRIAGE TX");
            } else if (idx == 2) {
                toggleBusTxFlag(ICM_BUSTX_ICM2_PERIODIC, "ICM2 IBUS TX");
            } else if (idx == 3) {
                toggleBusTxFlag(ICM_BUSTX_HV_WAKE_100, "HV WAKE 100");
            } else if (idx == 4) {
                toggleBusTxFlag(ICM_BUSTX_T8_CARD7_POLL, "T8 CARD7");
            } else if (idx == 5) {
                if (g_ui.debugMode == ICM_DBG_ON_FAKE) {
                    showToast("FAKE MARRIED (DBG)");
                } else if ((st.statusBits & ICM_TEL_MARRIED_045) == 0U) {
                    showToast("VIRGIN: MARRY W/ TECH2");
                } else if (g_ui.virginArmUntilMs == 0U || static_cast<int32_t>(nowMs - g_ui.virginArmUntilMs) >= 0) {
                    g_ui.virginArmUntilMs = nowMs + 2500UL;
                    showToast("TAP AGAIN TO VIRGINIZE");
                } else {
                    g_ui.virginArmUntilMs = 0U;
                    UiOutboundCmd cmd{};
                    cmd.type = UI_CMD_MARRIAGE_SYNC;
                    cmd.data.marSync.action = ICM_MAR_ACT_VIRGINIZE;
                    pushUiCommand(cmd);
                    showToast("ICM2 VIRGINIZED");
                }
                g_ui.rowsNeedCheck = true;
            }
            break;

        case SCR_EXTRA_SPECIAL:
            if (idx == 0) {
                pushScreen(SCR_SPECIAL_LOGGING);
            } else if (idx == 1) {
                g_ui.dispGuardFlags ^= ICM_DISP_AUTO_DIM_SYNC;
                commitSettingsNvsNow();
                showToast((g_ui.dispGuardFlags & ICM_DISP_AUTO_DIM_SYNC) ? "AUTO-DIM SYNC ON" : "AUTO-DIM SYNC OFF");
            } else if (idx == 2) {
                g_ui.dispGuardFlags ^= ICM_DISP_NIGHT_SCR_OFF;
                commitSettingsNvsNow();
                showToast((g_ui.dispGuardFlags & ICM_DISP_NIGHT_SCR_OFF) ? "NIGHT SCR OFF: ON" : "NIGHT SCR OFF: OFF");
            } else if (idx == 3) {
                g_ui.dispGuardFlags ^= ICM_DISP_REV_SCR_OFF;
                commitSettingsNvsNow();
                showToast((g_ui.dispGuardFlags & ICM_DISP_REV_SCR_OFF) ? "REV SCR OFF: ON" : "REV SCR OFF: OFF");
            } else if (idx == 4) {
                g_ui.dispGuardFlags ^= ICM_DISP_OVERTEMP_GUARD;
                commitSettingsNvsNow();
                showToast((g_ui.dispGuardFlags & ICM_DISP_OVERTEMP_GUARD) ? "OVER-TEMP GUARD ON" : "OVER-TEMP GUARD OFF");
            } else if (idx == 5) {
                g_ui.dispGuardFlags ^= ICM_DISP_CRC_ALERTS;
                const bool en = (g_ui.dispGuardFlags & ICM_DISP_CRC_ALERTS) != 0U;
                setErrorAlertsEnabled(en);
                commitSettingsNvsNow();
                showToast(en ? "ERR ALERTS ON" : "ERR ALERTS OFF");
            } else if (idx == 6) {
                pushScreen(SCR_SPECIAL_EXTRA_BLINK);   // MORE BLINKS submenu
            } else if (idx == 7) {
                g_ui.specialFlags ^= ICM_SPEC_PUSH_START;
                if ((g_ui.specialFlags & ICM_SPEC_PUSH_START) == 0U) {
                    stopLaunchCrank(nowMs, false);
                    if (g_ui.dashStartTouchDown || g_ui.dashStartCommitted) stopDashStartCrank();
                    g_ui.launchOverlayActive = false;
                    syncTouchModeForCurrentScreen();
                }
                sendSpecialCfg();
                commitSettingsNvsNow();
                showToast((g_ui.specialFlags & ICM_SPEC_PUSH_START) ? "PUSH START ON" : "PUSH START OFF");
            }
            break;

        case SCR_SPECIAL_EXTRA_BLINK: {   // SPECIAL > MORE BLINKS
            static const uint8_t kBlinkBits[6] = {
                ICM_SPEC_COMFORT_BLINKERS, ICM_SPEC_EXTRA_FRONT_FOG, ICM_SPEC_EXTRA_REAR_FOG,
                ICM_SPEC_CHMSL_3BLINK, ICM_SPEC_EXTRA_REAR_BRAKE, ICM_SPEC_EXTRA_REAR_REVERSE
            };
            static const char* const kBlinkNames[6] = {
                "COMFORT TURN", "TURN FOG FRONT", "TURN FOG REAR", "HIGH MID 3BLINK", "EXTRA BRAKE", "EXTRA REVERSE"
            };
            if (idx >= 0 && idx < 6) {
                g_ui.specialFlags ^= kBlinkBits[idx];
                normalizeExtraMaster();
                sendSpecialCfg();
                commitSettingsNvsNow();
                char msg[32];
                snprintf(msg, sizeof(msg), "%s %s", kBlinkNames[idx], (g_ui.specialFlags & kBlinkBits[idx]) ? "ON" : "OFF");
                showToast(msg);
            }
            break;
        }

        case SCR_EXTRA_THEME:
            saveLiveThemeToNvs();
            commitSettingsNvsNow();
            break;

        case SCR_SYS_INFO:
            if (idx == 6) {
                pushScreen(SCR_ERR_LOG);
            } else if (idx == 7) {
                clearAllErrors();
                markDirtyStatus();
                showToast("ERRORS CLEARED");
            } else if (idx == 14) {
                pushScreen(SCR_SPECIAL_LOGGING);
            } else if (idx == 15) {
                UiOutboundCmd cmd{};
                cmd.type = UI_CMD_LOG_FLUSH;
                pushUiCommand(cmd);
                showToast("SD FLUSHED");
            }
            break;

        case SCR_ERR_LOG:
            if (idx == 0) {
                clearAllErrors();
                markDirtyStatus();
                showToast("ERROR LOG CLEARED");
            } else if (idx >= 1 && static_cast<size_t>(idx - 1) < s_errLogCount) {
                showToast(s_errLogEntries[idx - 1].msg, 2200UL);
            }
            break;

        case SCR_FLASHER_BROWSER:
            flasherUiActivateBrowserRow(idx);
            break;

        case SCR_FLASHER_DETAIL:
            flasherUiActivateDetail(idx, st);
            break;

        case SCR_GOCAN_DTC: {
            const size_t dtcCnt = dtcStoreCount();
            if (dtcCnt == 0U) {
                sendDiagCmd(ICM_DIAG_SCAN_ALL, 0x03U, 0x1AU);
                showToast("SCANNING 18 ECUs");
            } else {
                f.selectedIdx = (f.selectedIdx + 1) % static_cast<int>(dtcCnt);
                ensureSelectionVisible(SCR_GOCAN_DTC, 0);
            }
            break;
        }

        case SCR_SPECIAL_LOGGING: {
            const SdLoggingMode nextM = static_cast<SdLoggingMode>((static_cast<uint8_t>(st.loggingMode) + 1U) % 4U);
            sendLoggingMode(nextM);
            break;
        }

        case SCR_SPECIAL_PASSTHROUGH:
            if (st.ptMode != PT_OFF) {
                sendPassthroughMode(PT_OFF);
                syncTouchModeForCurrentScreen();
                showToast("PASSTHROUGH OFF");
            } else {
                sendPassthroughMode(PT_PBUS);
                syncTouchModeForCurrentScreen();
            }
            break;

        case SCR_USB_SD_DRIVE:
            handleUsbSdExitAction(nowMs);
            break;

        case SCR_SECURITY_ACCESS: {
            SaabOfflineSas::AuthSummary sum{};
            sasGrantAccess(st.vin, s_sasUiInfo, sum, s_sasUiStatus, sizeof(s_sasUiStatus));
            s_sasUiValid = true;
            showToast(s_sasUiStatus, 1800UL);
            markDirtyAll();
            break;
        }

        default:
            break;
    }
    g_ui.rowsNeedCheck = true;
}

const char* screenTitle(ScreenId scr) {
    switch (scr) {
        case SCR_HOME:          return "SAAB ICM2 MAIN";
        case SCR_TRIP:          return "TRIP COMPUTER";
        case SCR_OBUS_INFO:     return "O-BUS (NO AUDIO HW)";
        case SCR_VEHICLE:       return "VEHICLE STATUS";
        case SCR_DASH_CTRL:     return "DASH CONTROLS";
        case SCR_SETTINGS:      return "SETTINGS";
        case SCR_SET_SYSTEM:    return "SYSTEM SETTINGS";
        case SCR_SET_DATETIME:  return "DS1339 DATE & TIME";
        case SCR_SET_SOUND:     return "SOUND & SIGNALS";
        case SCR_SET_CLIMATE:   return "CLIMATE SYSTEM";
        case SCR_SET_ALARM:     return "THEFT ALARM";
        case SCR_SET_RAIN:      return "RAIN SENSOR";
        case SCR_SET_DISPLAY:   return "DISPLAY & NIGHT";
        case SCR_SET_EXTRA:     return "SETTINGS > espTECH32";
        case SCR_EXTRA_ICM2_OBUS: return "espTECH32 > ICM2 / O-BUS";
        case SCR_THEME_MENU:      return "espTECH32 > THEME";
        case SCR_THEME_TOUCH:     return "THEME > TOUCH";
        case SCR_EXTRA_THEME:     return "THEME > CUSTOM COLOR";
        case SCR_WIN_CTRL:            return "WINDOW CONTROLS";
        case SCR_EXTRA_SPECIAL:       return "espTECH32 > SPECIAL";
        case SCR_SPECIAL_EXTRA_BLINK: return "SPECIAL > MORE BLINKS";
        case SCR_GAMES:               return "espTECH32 > GAMES";
        case SCR_GOCAN_DTC:           return "GoCAN DTC";
        case SCR_SPECIAL_LOGGING:     return "SPECIAL > LOGGING";
        case SCR_SPECIAL_PASSTHROUGH: return "SPECIAL > PASSTHROUGH";
        case SCR_SYS_INFO:            return "3-MCU SYSTEM INFO";
        case SCR_ERR_LOG:             return "DIAGNOSTICS > ERR LOG";
        case SCR_FLASHER_BROWSER:
        case SCR_FLASHER_DETAIL:
        case SCR_FLASHER_PROGRESS:    return flasherUiTitle(scr);
        case SCR_USB_SD_DRIVE:        return "USB SD DRIVE";
        case SCR_SECURITY_ACCESS:     return "espTECH32 > SECURITY ACCESS";
        default:                      return "SAAB ICM2";
    }
}

void drawOemSculptedButton(StripCanvas& c, int x, int y, int w, int h, int r,
                           uint32_t faceCol, uint32_t borderCol, bool pressed, bool activeGlow) {
    c.fillRoundRect(x + 1, y + 2, w - 2, h - 1, r, COL_OEM_BOT_BEV);
    c.fillRoundRect(x, y, w, h - 1, r, pressed && !activeGlow ? COL_OEM_PRESS : faceCol);
    const int inset = (r > 2) ? r : 2;
    if (w > inset * 2) {
        c.drawFastHLine(x + inset, y + 1, w - inset * 2,
                        activeGlow ? COL_WHITE : (pressed ? COL_OEM_BOT_BEV : COL_OEM_TOP_BEV));
        c.drawFastHLine(x + inset, y + h - 2, w - inset * 2, COL_OEM_BOT_BEV);
    }
    c.drawRoundRect(x, y, w, h, r, borderCol);
    if (pressed || activeGlow) {
        c.drawRoundRect(x + 1, y + 1, w - 2, h - 2, (r > 1) ? (r - 1) : r, borderCol);
    }
}

void drawVectorChevronH(StripCanvas& c, int cx, int cy, int dir, int halfH, uint32_t col) {
    const int s     = (dir < 0) ? -1 : 1; // -1 = Back (<), +1 = Forward (>)
    const int tipX  = cx + s * 9;
    const int tailX = cx - s * 6;
    c.drawWedgeLine(tipX, cy, tailX, cy - halfH, 2.35f, 1.30f, col);
    c.drawWedgeLine(tipX, cy, tailX, cy + halfH, 2.35f, 1.30f, col);
    const int inTipX  = cx - s * 1;
    const int inTailX = cx - s * 10;
    const int inHalfH = max(5, (halfH * 5) / 10);
    c.drawWedgeLine(inTipX, cy, inTailX, cy - inHalfH, 1.30f, 0.75f, col);
    c.drawWedgeLine(inTipX, cy, inTailX, cy + inHalfH, 1.30f, 0.75f, col);
}

void drawVectorChevronV(StripCanvas& c, int cx, int cy, int dir, int halfW, uint32_t col) {
    const int dy = (dir < 0) ? 7 : -7;
    c.drawWedgeLine(cx, cy - dy, cx - halfW, cy + dy, 2.1f, 1.2f, col);
    c.drawWedgeLine(cx, cy - dy, cx + halfW, cy + dy, 2.1f, 1.2f, col);
}

void drawOemBrightnessIcon(StripCanvas& c, int cx, int cy, uint32_t col) {
    // Crisp Saab instrument brightness dial / sun icon (8 rays + half-lit core)
    c.drawCircle(cx, cy, 6, col);
    c.drawCircle(cx, cy, 5, col);
    c.fillCircle(cx, cy, 2, col);
    c.drawFastVLine(cx, cy - 11, 3, col);
    c.drawFastVLine(cx, cy + 9, 3, col);
    c.drawFastHLine(cx - 11, cy, 3, col);
    c.drawFastHLine(cx + 9, cy, 3, col);
    c.drawLine(cx - 8, cy - 8, cx - 6, cy - 6, col);
    c.drawLine(cx + 6, cy - 6, cx + 8, cy - 8, col);
    c.drawLine(cx - 8, cy + 8, cx - 6, cy + 6, col);
    c.drawLine(cx + 6, cy + 6, cx + 8, cy + 8, col);
}

void drawOemSkiddingCarIcon(StripCanvas& c, int cx, int cy, uint32_t col) {
    // Factory Saab 9-3 ESP/TCS skidding-car silhouette + S-curved skid tracks
    // Upper car silhouette
    c.drawLine(cx - 8, cy - 13, cx + 8, cy - 13, col);   // roof
    c.drawLine(cx - 8, cy - 13, cx - 12, cy - 8, col);  // left C-pillar
    c.drawLine(cx + 8, cy - 13, cx + 12, cy - 8, col);  // right C-pillar
    c.drawRoundRect(cx - 14, cy - 8, 28, 7, 2, col);    // rear body deck
    c.fillRect(cx - 12, cy - 6, 4, 3, col);             // left taillight
    c.fillRect(cx + 8, cy - 6, 4, 3, col);              // right taillight
    c.fillRect(cx - 12, cy - 1, 5, 4, col);             // left rear tire
    c.fillRect(cx + 7, cy - 1, 5, 4, col);              // right rear tire
    // Twin wavy tire skid tracks underneath
    c.drawLine(cx - 10, cy + 4, cx - 5, cy + 7, col);
    c.drawLine(cx - 5,  cy + 7, cx - 11, cy + 10, col);
    c.drawLine(cx - 11, cy + 10, cx - 6, cy + 13, col);
    c.drawLine(cx - 9, cy + 4, cx - 4, cy + 7, col);
    c.drawLine(cx - 4,  cy + 7, cx - 10, cy + 10, col);

    c.drawLine(cx + 9, cy + 4, cx + 14, cy + 7, col);
    c.drawLine(cx + 14, cy + 7, cx + 8, cy + 10, col);
    c.drawLine(cx + 8, cy + 10, cx + 13, cy + 13, col);
    c.drawLine(cx + 10, cy + 4, cx + 15, cy + 7, col);
    c.drawLine(cx + 15, cy + 7, cx + 9, cy + 10, col);
}

void drawTopErrorToastOverlay(StripCanvas& c, const VehicleStateSnapshot& st) {
    const uint32_t nowMs = millis();
    const bool overTempActive = (g_ui.overTempCoolantHot || g_ui.overTempIatHot) &&
                                ((g_ui.dispGuardFlags & ICM_DISP_OVERTEMP_GUARD) != 0U);
    if (overTempActive || (st.ptMode != PT_OFF)) return;

    ErrUiState errSt{};
    char errToastTxt[56] = "";
    getErrorUiState(nowMs, errSt, errToastTxt, sizeof(errToastTxt));
    if (!errSt.toastActive) return;

    c.setTextSize(1.0f, 1.0f);
    const uint32_t bdCol = errSt.badgeRed ? COL_RED : COL_AMBER;
    const uint32_t bgCol = errSt.badgeRed ? 0x3C0B0BUL : 0x3D2605UL;
    c.fillRoundRect(4, UI_ERR_TOAST_Y + 1, ICM_LCD_WIDTH - 8, UI_ERR_TOAST_H - 2, 5, bgCol);
    c.drawRoundRect(4, UI_ERR_TOAST_Y + 1, ICM_LCD_WIDTH - 8, UI_ERR_TOAST_H - 2, 5, bdCol);
    const lgfx::IFont* tf = (c.textWidth(errToastTxt, &g_font24) <= (ICM_LCD_WIDTH - 48))
                                ? static_cast<const lgfx::IFont*>(&g_font24)
                                : static_cast<const lgfx::IFont*>(&fonts::Font2);
    c.setClipRect(10, UI_ERR_TOAST_Y + 1, ICM_LCD_WIDTH - 40, UI_ERR_TOAST_H - 2);
    c.setTextDatum(ML_DATUM);
    c.setTextColor(COL_WHITE);
    c.drawString(errToastTxt, 12, UI_ERR_TOAST_Y + UI_ERR_TOAST_H / 2, tf);
    c.clearClipRect();
    c.setTextDatum(MR_DATUM);
    c.setTextColor(bdCol);
    c.drawString("X", ICM_LCD_WIDTH - 12, UI_ERR_TOAST_Y + UI_ERR_TOAST_H / 2, &g_font24);
}

// =============================================================================
// MAIN-MENU-ONLY 7-CARD SWIPEABLE GAUGE CAROUSEL
// =============================================================================
void drawGaugeCardBoost(StripCanvas& c, const VehicleStateSnapshot& st, int x, int y, int w, int h) {
    const UiThemePalette& p = g_ui.pal;
    const bool over15       = (st.boostPsi > 15.0f) || (g_ui.dispBoostPsi > 15.0f);
    const uint32_t boostCol = over15 ? COL_BOOST_RED : p.primary;

    c.fillRoundRect(x, y, w, h, 6, p.card);
    c.drawRoundRect(x, y, w, h, 6, over15 ? COL_BOOST_RED : p.line);

    c.setTextDatum(TL_DATUM);
    c.setTextColor(p.dim);
    c.drawString("BOOST", x + 10, y + 12, &g_font24);

    char pkBuf[24];
    snprintf(pkBuf, sizeof(pkBuf), "PEAK %+.1f", st.peakBoostPsi);
    c.fillRoundRect(x + 90, y + 9, 134, 26, 4, p.panel);
    c.drawRoundRect(x + 90, y + 9, 134, 26, 4, (st.peakBoostPsi > 15.0f) ? COL_BOOST_RED : p.dim);
    c.setTextDatum(MC_DATUM);
    c.setTextColor((st.peakBoostPsi > 15.0f) ? COL_BOOST_RED : p.bright);
    c.drawString(pkBuf, x + 157, y + 22, &g_font24);

    char psiNum[16];
    snprintf(psiNum, sizeof(psiNum), "%+.1f", g_ui.dispBoostPsi);
    c.setTextDatum(MR_DATUM);
    c.setTextColor(boostCol);
    c.drawString(psiNum, x + w - 44, y + 30, &g_font46);
    c.setTextColor(p.dim);
    c.drawString("PSI", x + w - 8, y + 35, &g_font24);

    const int gx = x + 10;
    const int gy = y + h - 32;
    const int gw = w - 20;
    const int gh = 22;
    const float clamped   = constrain(g_ui.dispBoostPsi, -15.0f, 25.0f);
    const float clampedPk = constrain(st.peakBoostPsi, 0.0f, 25.0f);
    const int xZero = gx + (15 * gw) / 40;
    const int x15   = gx + (30 * gw) / 40;
    const int xCur  = gx + static_cast<int>(lroundf(((clamped + 15.0f) / 40.0f) * static_cast<float>(gw)));
    const int xPeak = gx + static_cast<int>(lroundf(((clampedPk + 15.0f) / 40.0f) * static_cast<float>(gw)));

    c.fillRoundRect(gx, gy, gw, gh, 4, p.bg);
    c.drawRoundRect(gx, gy, gw, gh, 4, p.dim);

    if (xCur > xZero) {
        c.fillRect(xZero, gy + 2, xCur - xZero, gh - 4, over15 ? COL_BOOST_RED : p.primary);
    } else if (xCur < xZero) {
        c.fillRect(xCur, gy + 2, xZero - xCur, gh - 4, p.dim);
    }
    c.drawFastVLine(xZero, gy + 1, gh - 2, p.bright);
    c.drawFastVLine(x15, gy + 1, gh - 2, over15 ? COL_WHITE : COL_BOOST_RED);
    if (st.peakBoostPsi > 0.2f) {
        const uint32_t pkCol = (st.peakBoostPsi > 15.0f) ? COL_BOOST_RED : COL_AMBER;
        c.fillRect(xPeak - 1, gy - 2, 3, gh + 4, pkCol);
        c.fillTriangle(xPeak - 4, gy - 4, xPeak + 4, gy - 4, xPeak, gy + 1, pkCol);
    }
}

void drawGaugeCardRpm(StripCanvas& c, const VehicleStateSnapshot& st, int x, int y, int w, int h) {
    const UiThemePalette& p = g_ui.pal;
    const bool busOnline    = isGaugeTestMode() || st.pbusOk || st.ibusOk;
    const bool inRedZone    = st.rpm >= 4800U;
    const bool inHighZone   = st.rpm >= 3800U;
    const uint32_t rpmCol   = inRedZone ? COL_BOOST_RED : (inHighZone ? COL_AMBER : ((st.rpm > 0U) ? p.bright : p.dim));

    const char* statusTxt   = "ENG OFF";
    uint32_t    statusCol   = p.dim;
    if (!busOnline && st.rpm == 0U) {
        statusTxt = "WAIT CAN";
        statusCol = p.dim;
    } else if (inRedZone) {
        statusTxt = "REDLINE 4.8K";
        statusCol = COL_BOOST_RED;
    } else if (inHighZone) {
        statusTxt = "POWER";
        statusCol = COL_AMBER;
    } else if (st.rpm > 0U) {
        statusTxt = "RUNNING";
        statusCol = p.primary;
    }

    c.fillRoundRect(x, y, w, h, 6, p.card);
    c.drawRoundRect(x, y, w, h, 6, inRedZone ? COL_BOOST_RED : p.line);

    c.setTextDatum(TL_DATUM);
    c.setTextColor(inRedZone ? COL_BOOST_RED : p.dim);
    c.drawString("TACHOMETER", x + 12, y + 10, &g_font24);

    c.fillRoundRect(x + 164, y + 10, 100, 22, 4, p.panel);
    c.drawRoundRect(x + 164, y + 10, 100, 22, 4, statusCol);
    c.setTextDatum(MC_DATUM);
    c.setTextColor(statusCol);
    c.drawString(statusTxt, x + 214, y + 21, &fonts::Font2);

    char rpmBuf[16];
    if (!busOnline && st.rpm == 0U) {
        snprintf(rpmBuf, sizeof(rpmBuf), "---");
    } else {
        snprintf(rpmBuf, sizeof(rpmBuf), "%u", static_cast<unsigned>(st.rpm));
    }
    c.setTextDatum(MR_DATUM);
    c.setTextColor(rpmCol);
    c.drawString(rpmBuf, x + w - 46, y + 27, &g_font46);
    c.setTextColor(p.dim);
    c.drawString("RPM", x + w - 12, y + 32, &fonts::Font2);

    // 28-segment motorsport tachometer bar (0..7000 RPM, smooth fractional active segment)
    constexpr int kSegs       = 28;
    constexpr int kMaxRpm     = 7000;
    constexpr int kRpmPerSeg  = kMaxRpm / kSegs; // 250 RPM per segment
    const int gx              = x + 12;
    const int gy              = y + 52;
    const int gw              = w - 24;
    const int gap             = 3;
    const int segW            = (gw - (kSegs - 1) * gap) / kSegs;
    const int baseBarH        = h - 70; // 26 px when h == 96
    const int clampedRpm      = constrain(static_cast<int>(st.rpm), 0, kMaxRpm);
    const int fullSegs        = clampedRpm / kRpmPerSeg;
    const int remRpm          = clampedRpm % kRpmPerSeg;
    const int redStartSeg     = (4800 * kSegs) / kMaxRpm;

    for (int i = 0; i < kSegs; ++i) {
        const int sx       = gx + i * (segW + gap);
        const int taper    = (i < 5) ? (5 - i) * 2 : 0;
        const int sh       = baseBarH - taper;
        const int sy       = gy + taper;
        const uint32_t offCol = (i >= redStartSeg) ? 0x3A1010UL : 0x1A222CUL;
        const uint32_t onCol  = (i >= redStartSeg) ? COL_BOOST_RED : ((i >= (redStartSeg - 4)) ? COL_AMBER : p.primary);

        if (i < fullSegs) {
            c.fillRoundRect(sx, sy, segW, sh, 2, onCol);
        } else if (i == fullSegs && remRpm > 0) {
            c.fillRoundRect(sx, sy, segW, sh, 2, offCol);
            const int partW = max(1, (remRpm * segW) / kRpmPerSeg);
            c.fillRoundRect(sx, sy, partW, sh, 2, onCol);
        } else {
            c.fillRoundRect(sx, sy, segW, sh, 2, offCol);
        }
    }

    c.setTextDatum(TC_DATUM);
    for (int k = 0; k <= 7; ++k) {
        const int tx     = gx + (k * gw) / 7;
        const bool isRed = (k >= 5);
        c.drawFastVLine(tx, y + h - 16, 3, isRed ? COL_BOOST_RED : p.dim);
        char lbl[4];
        snprintf(lbl, sizeof(lbl), "%d", k);
        c.setTextColor(isRed ? COL_BOOST_RED : p.dim);
        c.drawString(lbl, tx, y + h - 11, &fonts::Font0);
    }
}

void drawGaugeCardVoltage(StripCanvas& c, const VehicleStateSnapshot& st, int x, int y, int w, int h) {
    const UiThemePalette& p = g_ui.pal;
    const float volts = static_cast<float>(st.batteryMv) * 0.001f;
    const bool valid  = st.batteryMv > 1000U;

    uint32_t vCol = COL_EMERALD;
    const char* healthStr = "HEALTHY";
    if (!valid) {
        vCol      = p.dim;
        healthStr = "WAIT I-BUS";
    } else if (volts < 11.8f) {
        vCol      = COL_BOOST_RED;
        healthStr = "LOW VOLT";
    } else if (volts > 15.2f) {
        vCol      = COL_BOOST_RED;
        healthStr = "OVERCHARGE";
    } else if (volts < 12.6f) {
        vCol      = COL_AMBER;
        healthStr = "DISCHARGE";
    } else if (volts > 14.8f) {
        vCol      = COL_AMBER;
        healthStr = "HIGH CHG";
    }

    c.fillRoundRect(x, y, w, h, 6, p.card);
    c.drawRoundRect(x, y, w, h, 6, (vCol == COL_BOOST_RED) ? COL_BOOST_RED : p.line);

    c.setTextDatum(TL_DATUM);
    c.setTextColor(p.dim);
    c.drawString("BATTERY", x + 12, y + 12, &g_font24);

    c.fillRoundRect(x + 124, y + 11, 108, 22, 4, p.panel);
    c.drawRoundRect(x + 124, y + 11, 108, 22, 4, vCol);
    c.setTextDatum(MC_DATUM);
    c.setTextColor(vCol);
    c.drawString(healthStr, x + 178, y + 22, &fonts::Font2);

    char vBuf[16];
    if (valid) snprintf(vBuf, sizeof(vBuf), "%.1f", volts);
    else       snprintf(vBuf, sizeof(vBuf), "--.-");
    c.setTextDatum(MR_DATUM);
    c.setTextColor(vCol);
    c.drawString(vBuf, x + w - 34, y + 30, &g_font46);
    c.setTextColor(p.dim);
    c.drawString("V", x + w - 12, y + 35, &g_font24);

    const int gx     = x + 12;
    const int gy     = y + h - 31;
    const int gw     = w - 24;
    const int gh     = 21;
    const int innerX = gx + 2;
    const int innerW = gw - 4;
    const int zY     = gy + gh - 5;
    const int zH     = 3;
    const int x118   = innerX + ((18 * innerW) / 60);
    const int x126   = innerX + ((26 * innerW) / 60);
    const int x148   = innerX + ((48 * innerW) / 60);
    const int x152   = innerX + ((52 * innerW) / 60);

    c.fillRect(gx, gy, gw, gh, p.bg);
    c.fillRect(innerX, zY, x118 - innerX,            zH, COL_BOOST_RED);
    c.fillRect(x118,   zY, x126 - x118,              zH, COL_AMBER);
    c.fillRect(x126,   zY, x148 - x126,              zH, COL_EMERALD);
    c.fillRect(x148,   zY, x152 - x148,              zH, COL_AMBER);
    c.fillRect(x152,   zY, (innerX + innerW) - x152, zH, COL_BOOST_RED);
    c.drawRect(gx, gy, gw, gh, p.dim);

    if (valid) {
        const float cv    = constrain(volts, 10.0f, 16.0f);
        const int   fillW = constrain(static_cast<int>(lroundf(((cv - 10.0f) / 6.0f) * static_cast<float>(innerW))), 0, innerW);
        if (fillW > 0) c.fillRect(innerX, gy + 2, fillW, gh - 8, vCol);
    }
}

void drawGaugeCardCoolant(StripCanvas& c, const VehicleStateSnapshot& st, int x, int y, int w, int h) {
    const UiThemePalette& p = g_ui.pal;
    const bool valid  = st.coolantC > -60;
    const int  cltF   = valid ? cToF(st.coolantC) : 0;
    uint32_t   col    = p.primary;
    if (!valid) {
        col = p.dim;
    } else if (cltF >= COOLANT_WARN_F) {
        col = COL_BOOST_RED;
    } else if (cltF >= 220) {
        col = COL_AMBER;
    } else if (cltF < 150) {
        col = COL_CYAN;
    } else {
        col = COL_EMERALD;
    }

    c.fillRoundRect(x, y, w, h, 6, p.card);
    c.drawRoundRect(x, y, w, h, 6, (valid && cltF >= COOLANT_WARN_F) ? COL_BOOST_RED : p.line);

    c.setTextDatum(TL_DATUM);
    c.setTextColor(p.dim);
    c.drawString("COOLANT", x + 12, y + 10, &g_font24);

    char subC[32];
    if (valid) snprintf(subC, sizeof(subC), "%d C  |  WARN %dF", static_cast<int>(st.coolantC), COOLANT_WARN_F);
    else       snprintf(subC, sizeof(subC), "WARN %d F", COOLANT_WARN_F);
    c.setTextColor(p.bright);
    c.drawString(subC, x + 12, y + 39, &fonts::Font2);

    char fBuf[16];
    if (valid) snprintf(fBuf, sizeof(fBuf), "%d", cltF);
    else       snprintf(fBuf, sizeof(fBuf), "--");
    c.setTextDatum(MR_DATUM);
    c.setTextColor(col);
    c.drawString(fBuf, x + w - 34, y + 30, &g_font46);
    c.setTextColor(p.dim);
    c.drawString("F", x + w - 12, y + 35, &g_font24);

    const int gx   = x + 12;
    const int gy   = y + h - 30;
    const int gw   = w - 24;
    const int gh   = 20;
    const int x240 = gx + ((COOLANT_WARN_F - 100) * gw) / 160;
    c.fillRoundRect(gx, gy, gw, gh, 4, p.bg);
    c.drawRoundRect(gx, gy, gw, gh, 4, p.dim);

    if (valid) {
        const int cf = constrain(cltF, 100, 260);
        const int fw = ((cf - 100) * (gw - 4)) / 160;
        if (fw > 0) c.fillRect(gx + 2, gy + 2, fw, gh - 4, col);
    }
    c.fillRect(x240 - 1, gy - 2, 3, gh + 4, COL_BOOST_RED);
    c.fillTriangle(x240 - 4, gy - 4, x240 + 4, gy - 4, x240, gy + 1, COL_BOOST_RED);
}

void drawGaugeCardFuel(StripCanvas& c, const VehicleStateSnapshot& st, int x, int y, int w, int h) {
    const UiThemePalette& p = g_ui.pal;
    const bool valid  = st.remFuelPct >= 0;
    const int  pct    = valid ? constrain(static_cast<int>(st.remFuelPct), 0, 100) : 0;
    const bool low    = valid && (((st.statusBits & ICM_TEL_LOW_FUEL) != 0U) || pct <= 12);
    const bool useImp = (g_ui.unitModeIdx != 0U);
    const uint32_t fCol = !valid ? p.dim : (pct <= 6 ? COL_BOOST_RED : (low ? COL_AMBER : COL_EMERALD));

    c.fillRoundRect(x, y, w, h, 6, p.card);
    c.drawRoundRect(x, y, w, h, 6, low ? COL_AMBER : p.line);

    c.setTextDatum(TL_DATUM);
    c.setTextColor(low ? COL_AMBER : p.dim);
    c.drawString(low ? "FUEL LOW!" : "FUEL + DTE", x + 12, y + 10, &g_font24);

    char pctBuf[16];
    if (valid) snprintf(pctBuf, sizeof(pctBuf), "%d%%", pct);
    else       snprintf(pctBuf, sizeof(pctBuf), "--%%");
    c.setTextColor(fCol);
    c.drawString(pctBuf, x + 12, y + 37, &g_font24);

    char dteBuf[20];
    if (st.rangeMiles >= 0.0f) {
        const float dte = useImp ? st.rangeMiles : (st.rangeMiles * 1.60934f);
        snprintf(dteBuf, sizeof(dteBuf), "%.0f", dte);
    } else {
        snprintf(dteBuf, sizeof(dteBuf), "---");
    }
    c.setTextDatum(MR_DATUM);
    c.setTextColor(p.bright);
    c.drawString(dteBuf, x + w - 42, y + 30, &g_font46);
    c.setTextColor(p.dim);
    c.drawString(useImp ? "MI" : "KM", x + w - 10, y + 35, &g_font24);

    const int gx = x + 12;
    const int gy = y + h - 30;
    const int gw = w - 24;
    const int gh = 20;
    c.fillRoundRect(gx, gy, gw, gh, 4, p.bg);
    c.drawRoundRect(gx, gy, gw, gh, 4, p.dim);
    if (valid) {
        const int fw = (pct * (gw - 4)) / 100;
        if (fw > 0) c.fillRect(gx + 2, gy + 2, fw, gh - 4, fCol);
    }
    for (int q = 1; q < 4; ++q) {
        const int qx = gx + (q * gw) / 4;
        c.drawFastVLine(qx, gy + 1, gh - 2, p.bg);
    }
}

void drawTelltaleGlyph(StripCanvas& c, uint8_t slot, int cx, int cy, uint32_t col, uint32_t bgCol) {
    switch (slot) {
        case 0U: // CEL / MIL engine silhouette (~13 px tall)
            c.fillRoundRect(cx - 8, cy - 2, 16, 8, 2, col);
            c.fillRect(cx - 5, cy - 5, 10, 3, col);
            c.drawFastHLine(cx - 6, cy - 7, 12, col);
            c.fillRect(cx - 11, cy + 1, 3, 3, col);
            c.fillRect(cx + 8, cy - 1, 4, 5, col);
            break;
        case 1U: // TRANS gear cog + ! (~17 px tall vs old 25 px)
            c.drawCircle(cx, cy, 6, col);
            c.drawCircle(cx, cy, 5, col);
            c.fillRect(cx - 1, cy - 8, 3, 2, col);
            c.fillRect(cx - 1, cy + 7, 3, 2, col);
            c.fillRect(cx - 8, cy - 1, 2, 3, col);
            c.fillRect(cx + 7, cy - 1, 2, 3, col);
            c.fillRect(cx, cy - 4, 2, 4, col);
            c.fillRect(cx, cy + 2, 2, 2, col);
            break;
        case 2U: // SRS occupant + airbag (~12 px tall)
            c.drawCircle(cx + 3, cy - 4, 2, col);
            c.drawLine(cx - 4, cy + 5, cx + 5, cy + 5, col);
            c.drawLine(cx + 4, cy - 1, cx + 6, cy + 5, col);
            c.drawLine(cx - 1, cy - 1, cx + 5, cy + 3, col);
            c.fillCircle(cx - 5, cy - 2, 4, col);
            break;
        case 3U: // OIL can + drop (~10 px tall)
            c.fillRoundRect(cx - 7, cy - 1, 11, 6, 2, col);
            c.drawLine(cx - 10, cy - 2, cx - 7, cy + 1, col);
            c.drawLine(cx + 4, cy + 1, cx + 9, cy - 3, col);
            c.drawFastHLine(cx - 4, cy - 3, 5, col);
            c.fillTriangle(cx + 10, cy + 1, cx + 8, cy + 5, cx + 11, cy + 5, col);
            break;
        case 4U: // ABS / ESP circle (~15 px tall)
            c.drawCircle(cx, cy, 7, col);
            c.drawCircle(cx, cy, 6, col);
            c.fillRect(cx - 3, cy - 3, 2, 6, col);
            c.fillRect(cx + 2, cy - 3, 2, 6, col);
            c.drawFastHLine(cx - 1, cy, 3, col);
            break;
        case 5U: // BATT rectangle + terminals (~13 px tall)
            c.drawRect(cx - 9, cy - 4, 18, 10, col);
            c.fillRect(cx - 6, cy - 6, 3, 2, col);
            c.fillRect(cx + 3, cy - 6, 3, 2, col);
            c.drawFastHLine(cx - 6, cy + 1, 3, col);
            c.drawFastHLine(cx + 2, cy + 1, 4, col);
            c.drawFastVLine(cx + 4, cy - 1, 4, col);
            break;
        case 6U: // BRAKE (!) (~13 px tall)
            c.drawCircle(cx, cy, 6, col);
            c.drawCircle(cx - 8, cy, 4, bgCol);
            c.drawCircle(cx + 8, cy, 4, bgCol);
            c.drawFastVLine(cx - 9, cy - 5, 10, col);
            c.drawFastVLine(cx + 9, cy - 5, 10, col);
            c.fillRect(cx - 1, cy - 4, 2, 4, col);
            c.fillRect(cx - 1, cy + 2, 2, 2, col);
            break;
        default: // COOLNT thermometer over waves (~14 px tall)
            c.fillRect(cx - 2, cy - 6, 3, 8, col);
            c.fillCircle(cx - 1, cy + 3, 3, col);
            c.drawFastHLine(cx - 9, cy + 5, 18, col);
            c.drawFastHLine(cx - 7, cy + 7, 14, col);
            break;
    }
}

void drawGaugeCardCel(StripCanvas& c, const VehicleStateSnapshot& st, int x, int y, int w, int h) {
    const UiThemePalette& p = g_ui.pal;
    const uint16_t tt = st.telltaleBits;
    const bool anyRed = (tt & (ICM_TT_SRS | ICM_TT_OIL | ICM_TT_ABS | ICM_TT_ESP_FAULT |
                               ICM_TT_BATT_CHG | ICM_TT_PARK_BRAKE | ICM_TT_BRAKE_FLUID |
                               ICM_TT_COOLANT_HOT)) != 0U;
    const bool anyAmb = (tt & (ICM_TT_CEL | ICM_TT_TRANS | ICM_TT_ESP_OFF | ICM_TT_COOLANT_LOW)) != 0U;

    c.fillRoundRect(x, y, w, h, 6, p.card);
    c.drawRoundRect(x, y, w, h, 6, anyRed ? COL_BOOST_RED : (anyAmb ? COL_AMBER : p.line));

    const bool celOn    = (tt & ICM_TT_CEL) != 0U;
    const bool transOn  = (tt & ICM_TT_TRANS) != 0U;
    const bool srsOn    = (tt & ICM_TT_SRS) != 0U;
    const bool oilOn    = (tt & ICM_TT_OIL) != 0U;
    const bool espFlt   = (tt & ICM_TT_ESP_FAULT) != 0U;
    const bool espOff   = (tt & ICM_TT_ESP_OFF) != 0U;
    const bool absOn    = (tt & ICM_TT_ABS) != 0U;
    const bool absEspOn = absOn || espFlt || espOff;
    const bool battOn   = (tt & ICM_TT_BATT_CHG) != 0U;
    const bool brakeOn  = (tt & (ICM_TT_PARK_BRAKE | ICM_TT_BRAKE_FLUID)) != 0U;
    const bool cltHot   = (tt & ICM_TT_COOLANT_HOT) != 0U;
    const bool cltLow   = (tt & ICM_TT_COOLANT_LOW) != 0U;
    const bool cltOn    = cltHot || cltLow;

    struct TtSpec {
        const char* lbl;
        bool        on;
        uint32_t    onCol;
    };
    const TtSpec specs[8] = {
        { "CEL",    celOn,    COL_AMBER },
        { "TRANS",  transOn,  COL_AMBER },
        { "SRS",    srsOn,    COL_BOOST_RED },
        { "OIL",    oilOn,    COL_BOOST_RED },
        { espFlt ? "ESP!" : (espOff ? "ESP" : "ABS"), absEspOn, (absOn || espFlt) ? COL_BOOST_RED : COL_AMBER },
        { "BATT",   battOn,   COL_BOOST_RED },
        { (tt & ICM_TT_BRAKE_FLUID) ? "FLUID" : "BRAKE", brakeOn, COL_BOOST_RED },
        { cltHot ? "HOT!" : "COOLNT", cltOn, cltHot ? COL_BOOST_RED : COL_AMBER }
    };

    const int cellW  = (w - 16) / 4;
    const int cellH  = 43;
    const int topPad = (h - 2 * cellH + 3) / 2;
    for (uint8_t i = 0U; i < 8U; ++i) {
        const int col = static_cast<int>(i % 4U);
        const int row = static_cast<int>(i / 4U);
        const int cx  = x + 8 + col * cellW;
        const int cy  = y + topPad + row * cellH;
        const bool on = specs[i].on;
        const uint32_t bg  = on ? 0x1E0D08UL : p.panel;
        const uint32_t fg  = on ? specs[i].onCol : COL_TT_DIM;
        c.fillRoundRect(cx + 2, cy, cellW - 4, cellH - 3, 4, bg);
        c.drawRoundRect(cx + 2, cy, cellW - 4, cellH - 3, 4, on ? fg : 0x1D2733UL);
        drawTelltaleGlyph(c, i, cx + cellW / 2, cy + 14, fg, bg);
        c.setTextDatum(BC_DATUM);
        c.setTextColor(on ? fg : COL_SLATE_BD);
        c.drawString(specs[i].lbl, cx + cellW / 2, cy + cellH - 5, &fonts::Font0);
    }
}

void drawGaugeCardTrionic(StripCanvas& c, const VehicleStateSnapshot& st, int x, int y, int w, int h) {
    const UiThemePalette& p = g_ui.pal;
    const uint32_t nowMs    = millis();
    const bool useImp       = (g_ui.unitModeIdx != 0U);
    const bool recentFlash  = (g_ui.t8FlashUntilMs != 0U) && (static_cast<int32_t>(nowMs - g_ui.t8FlashUntilMs) < 0);

    c.fillRoundRect(x, y, w, h, 6, p.card);
    c.drawRoundRect(x, y, w, h, 6, p.line);

    c.setTextDatum(TL_DATUM);
    c.setTextColor(p.primary);
    const char* srcTag = ((st.t8LiveFlags & ICM_T8_LIVE_IGN_VALID) != 0U)
                             ? (((st.t8LiveFlags & ICM_T8_LIVE_IGN_OBD_FB) != 0U) ? "T8 OBD" : "T8 $23")
                             : "T8 LIVE";
    c.drawString(srcTag, x + 8, y + 4, &fonts::Font0);

    c.setTextDatum(TR_DATUM);
    c.setTextColor(p.dim);
    c.drawString("KNOCK / MISFIRE (TAP RST)", x + w - 8, y + 4, &fonts::Font0);

    const int leftW = (w * 59) / 100;
    const int lblX  = x + 8;
    const int barX  = x + 42;
    const int barW  = leftW - 96;
    const int valX  = x + leftW - 4;
    const int rowY0 = y + 18;
    const int rowDy = 19;

    auto drawBarRow = [&](int rowIdx, const char* lbl, float norm01, uint32_t fillCol, const char* valTxt) {
        const int ry = rowY0 + rowIdx * rowDy;
        c.setTextDatum(ML_DATUM);
        c.setTextColor(p.dim);
        c.drawString(lbl, lblX, ry + 8, &fonts::Font0);

        c.fillRoundRect(barX, ry + 2, barW, 12, 2, p.bg);
        c.drawRoundRect(barX, ry + 2, barW, 12, 2, p.dim);
        const int fw = constrain(static_cast<int>(lroundf(constrain(norm01, 0.0f, 1.0f) * static_cast<float>(barW - 2))), 0, barW - 2);
        if (fw > 0) c.fillRect(barX + 1, ry + 3, fw, 10, fillCol);

        c.setTextDatum(MR_DATUM);
        c.setTextColor(p.bright);
        c.drawString(valTxt, valX, ry + 8, &fonts::Font0);
    };

    char vStr[16];
    snprintf(vStr, sizeof(vStr), "%+.1f", g_ui.dispBoostPsi);
    drawBarRow(0, "BST", (g_ui.dispBoostPsi + 15.0f) / 40.0f,
               (g_ui.dispBoostPsi > 15.0f) ? COL_BOOST_RED : p.primary, vStr);

    const bool cltOk = st.coolantC > -60;
    const int  cltVal = cltOk ? (useImp ? cToF(st.coolantC) : st.coolantC) : 0;
    if (cltOk) snprintf(vStr, sizeof(vStr), "%d%c", cltVal, useImp ? 'F' : 'C');
    else       snprintf(vStr, sizeof(vStr), "--");
    const int cltF = cltOk ? cToF(st.coolantC) : 0;
    drawBarRow(1, "CLT", cltOk ? (static_cast<float>(cltF - 100) / 160.0f) : 0.0f,
               (cltF >= COOLANT_WARN_F) ? COL_BOOST_RED : ((cltF >= 220) ? COL_AMBER : COL_EMERALD), vStr);

    {
        const int ry = rowY0 + 2 * rowDy;
        const bool ignOk = (st.t8LiveFlags & ICM_T8_LIVE_IGN_VALID) != 0U;
        const float ignDeg = static_cast<float>(st.t8IgnDegX10) * 0.1f;
        c.setTextDatum(ML_DATUM);
        c.setTextColor(p.dim);
        c.drawString("IGN", lblX, ry + 8, &fonts::Font0);

        c.fillRoundRect(barX, ry + 2, barW, 12, 2, p.bg);
        c.drawRoundRect(barX, ry + 2, barW, 12, 2, p.dim);
        const int xMid = barX + barW / 2;
        if (ignOk) {
            const float cDeg = constrain(ignDeg, -10.0f, 10.0f);
            const int px = static_cast<int>(lroundf((fabsf(cDeg) / 10.0f) * static_cast<float>((barW / 2) - 1)));
            if (cDeg < -0.05f && px > 0) {
                c.fillRect(xMid - px, ry + 3, px, 10, (cDeg < -3.0f) ? COL_BOOST_RED : COL_AMBER);
            } else if (cDeg > 0.05f && px > 0) {
                c.fillRect(xMid, ry + 3, px, 10, COL_CYAN);
            }
            snprintf(vStr, sizeof(vStr), "%+.1f", ignDeg);
        } else {
            snprintf(vStr, sizeof(vStr), "--");
        }
        c.drawFastVLine(xMid, ry + 1, 14, COL_WHITE);
        c.setTextDatum(MR_DATUM);
        c.setTextColor(ignOk ? ((ignDeg < 0.0f) ? COL_AMBER : COL_CYAN) : p.dim);
        c.drawString(vStr, valX, ry + 8, &fonts::Font0);
    }

    if (st.iatValid && st.iatC > -60) {
        const int iatDisp = useImp ? cToF(st.iatC) : st.iatC;
        const int iatF    = cToF(st.iatC);
        snprintf(vStr, sizeof(vStr), "%d%c", iatDisp, useImp ? 'F' : 'C');
        drawBarRow(3, "IAT", static_cast<float>(iatF - 32) / 148.0f,
                   (iatF >= IAT_WARN_F) ? COL_BOOST_RED : COL_AMBER, vStr);
    } else {
        snprintf(vStr, sizeof(vStr), "%u", static_cast<unsigned>(st.rpm));
        drawBarRow(3, "RPM", static_cast<float>(st.rpm) / 7000.0f,
                   (st.rpm >= 4800U) ? COL_BOOST_RED : p.primary, vStr);
    }

    const int rx = x + leftW + 4;
    const int rw = w - leftW - 10;
    auto drawCylPanel = [&](int py, const char* title, bool uncfg, const uint16_t raw[4], const uint16_t base[4], uint32_t actCol) {
        const int ph = 35;
        c.fillRoundRect(rx, py, rw, ph, 4, p.panel);
        c.drawRoundRect(rx, py, rw, ph, 4, recentFlash ? COL_WHITE : p.dim);

        c.setTextDatum(TL_DATUM);
        c.setTextColor(p.bright);
        c.drawString(title, rx + 5, py + 4, &fonts::Font0);

        if (uncfg) {
            c.setTextDatum(MC_DATUM);
            c.setTextColor(COL_AMBER);
            c.drawString("CFG ADDR", rx + rw / 2 + 12, py + 20, &fonts::Font2);
            return;
        }

        const int cw = (rw - 36) / 4;
        for (int i = 0; i < 4; ++i) {
            const uint16_t delta = (raw[i] >= base[i]) ? static_cast<uint16_t>(raw[i] - base[i]) : raw[i];
            const int cx = rx + 34 + i * cw;
            const bool active = delta > 0U;
            if (active) {
                c.fillRect(cx + 1, py + ph - 4, cw - 2, 2, actCol);
            }
            char cLbl[4];
            snprintf(cLbl, sizeof(cLbl), "C%d", i + 1);
            c.setTextDatum(TC_DATUM);
            c.setTextColor(p.dim);
            c.drawString(cLbl, cx + cw / 2, py + 4, &fonts::Font0);

            char dBuf[8];
            snprintf(dBuf, sizeof(dBuf), "%u", static_cast<unsigned>(min<uint16_t>(999U, delta)));
            c.setTextColor(active ? actCol : p.bright);
            c.drawString(dBuf, cx + cw / 2, py + 15, &fonts::Font2);
        }
    };

    const bool knkUncfg = (st.t8LiveFlags & ICM_T8_LIVE_KNK_UNCFG) != 0U;
    const bool misUncfg = (st.t8LiveFlags & ICM_T8_LIVE_MIS_UNCFG) != 0U;
    drawCylPanel(y + 17, "KNK", knkUncfg, st.t8KnkCnt, g_ui.knkBase, COL_AMBER);
    drawCylPanel(y + 56, "MIS", misUncfg, st.t8MissfCnt, g_ui.misBase, COL_BOOST_RED);
}

void drawHomeScreen(StripCanvas& c, const VehicleStateSnapshot& st, const MenuRow* rows, int count) {
    const UiThemePalette& p = g_ui.pal;
    const StackFrame& f     = curFrame();
    const int listX         = 8;
    const int listW         = ICM_LCD_WIDTH - SCROLLBAR_W - 14; // Full screen width (x=8..462)

    c.setTextSize(1.0f, 1.0f);

    if (c.intersectsY(HOME_GAUGE_Y, HOME_GAUGE_H)) {
        const int gx = 8;
        const int gw = ICM_LCD_WIDTH - 16;
        switch (g_ui.homeGaugeCard % HOME_GAUGE_CARD_COUNT) {
            case 0U: drawGaugeCardBoost(c, st, gx, HOME_GAUGE_Y, gw, HOME_GAUGE_H);   break;
            case 1U: drawGaugeCardRpm(c, st, gx, HOME_GAUGE_Y, gw, HOME_GAUGE_H);     break;
            case 2U: drawGaugeCardVoltage(c, st, gx, HOME_GAUGE_Y, gw, HOME_GAUGE_H); break;
            case 3U: drawGaugeCardCoolant(c, st, gx, HOME_GAUGE_Y, gw, HOME_GAUGE_H); break;
            case 4U: drawGaugeCardFuel(c, st, gx, HOME_GAUGE_Y, gw, HOME_GAUGE_H);    break;
            case 5U: drawGaugeCardCel(c, st, gx, HOME_GAUGE_Y, gw, HOME_GAUGE_H);     break;
            default: drawGaugeCardTrionic(c, st, gx, HOME_GAUGE_Y, gw, HOME_GAUGE_H); break;
        }
    }

    const int menuTopY = HOME_LIST_Y;
    const int menuBotY = ICM_LCD_HEIGHT;
    const int visH     = listVisibleHeight(SCR_HOME);
    const int scrollY  = static_cast<int>(lroundf(f.scrollPx));
    if (visH > 0 && c.intersectsY(menuTopY, visH)) {
        c.setClipRect(listX, menuTopY, listW, visH);

        for (int i = 0; i < count; i++) {
            const int ry = menuTopY + i * ROW_H_HOME - scrollY;
            if ((ry + ROW_H_HOME) <= menuTopY || ry >= menuBotY || !c.intersectsY(ry, ROW_H_HOME)) continue;

            const bool sel = (i == f.selectedIdx);
            if (sel) {
                c.fillRoundRect(listX, ry + 2, listW, ROW_H_HOME - 4, 5, p.primary);
            } else {
                c.drawFastHLine(listX + 4, ry + ROW_H_HOME - 1, listW - 8, p.dim);
            }

            const uint32_t fg = sel ? p.onPrimary : p.primary;
            int rightReserve  = 10;
            if (rows[i].hasSubmenu) {
                c.setTextDatum(MR_DATUM);
                c.setTextColor(fg);
                c.drawString(">", listX + listW - 8, ry + ROW_H_HOME / 2, &g_font30);
                rightReserve = 30;
            }
            if (rows[i].value[0] != '\0') {
                c.setTextDatum(MR_DATUM);
                c.setTextColor(sel ? p.onPrimary : COL_AMBER);
                c.drawString(rows[i].value, listX + listW - rightReserve, ry + ROW_H_HOME / 2, &g_font24);
                rightReserve += c.textWidth(rows[i].value, &g_font24) + 10;
            }

            c.setTextDatum(ML_DATUM);
            c.setTextColor(fg);
            const int lblX = listX + (sel ? 30 : 10);
            if (sel) {
                c.drawString(">", listX + 8, ry + ROW_H_HOME / 2, &g_font30);
            }
            const int lblMaxW   = (listX + listW - rightReserve) - lblX;
            const int rowClipY0 = max(menuTopY, ry);
            const int rowClipY1 = min(menuBotY, ry + ROW_H_HOME);
            if (lblMaxW > 16 && rowClipY1 > rowClipY0) {
                c.setClipRect(lblX, rowClipY0, lblMaxW, rowClipY1 - rowClipY0);
                c.drawString(rows[i].label, lblX, ry + ROW_H_HOME / 2, &g_font30);
                c.setClipRect(listX, menuTopY, listW, visH);
            }
        }

        c.clearClipRect();
    }

    const int sbX    = ICM_LCD_WIDTH - SCROLLBAR_W - 4;
    const int sbVisH = effectiveBodyBot(SCR_HOME, false) - menuTopY;
    const int totalH = listTotalHeight(SCR_HOME, count);
    if (sbVisH > 12 && c.intersectsY(menuTopY, sbVisH)) {
        c.drawRect(sbX, menuTopY + 2, SCROLLBAR_W, sbVisH - 4, p.dim);
        if (totalH > visH && totalH > 0) {
            const int trackH    = sbVisH - 8;
            int thumbH          = (visH * trackH) / totalH;
            if (thumbH < 18) thumbH = 18;
            if (thumbH > trackH) thumbH = trackH;
            const int maxScroll = totalH - visH;
            const float ratio   = constrain(f.scrollPx / static_cast<float>(maxScroll), 0.0f, 1.0f);
            const int thumbY    = menuTopY + 4 + static_cast<int>(ratio * static_cast<float>(trackH - thumbH));
            c.fillRoundRect(sbX + 2, thumbY, SCROLLBAR_W - 4, thumbH, 2, p.primary);
        } else {
            c.fillRoundRect(sbX + 2, menuTopY + 4, SCROLLBAR_W - 4, sbVisH - 8, 2, p.dim);
        }
    }
}

int dtCardHeight() {
    return isSwipeNavActive(SCR_SET_DATETIME, false) ? 156 : DATETIME_CARD_H;
}

int dtActionY() {
    return isSwipeNavActive(SCR_SET_DATETIME, false) ? (effectiveBodyBot(SCR_SET_DATETIME, false) - 42) : DATETIME_ACT_Y;
}

void drawDateTimeScreen(StripCanvas& c, const VehicleStateSnapshot& st) {
    const UiThemePalette& p = g_ui.pal;
    const int cardW = 86;
    const int gap   = 6;
    const int x0    = 13;
    const int yTop  = DATETIME_CARD_Y;
    const int cardH = dtCardHeight();
    const bool tall = (cardH > DATETIME_CARD_H);
    const int plusY = tall ? 18 : 16;
    const int plusH = tall ? 40 : 28;
    const int valY  = tall ? 63 : 47;
    const int valH  = tall ? 38 : 30;
    const int minY  = tall ? 106 : 80;
    const int minH  = tall ? 40 : 28;

    const char* kCols[5] = { "YEAR", "MONTH", "DAY", "HOUR", "MIN" };
    char valTxt[5][16]{};
    snprintf(valTxt[0], sizeof(valTxt[0]), "%04u", static_cast<unsigned>(g_ui.editYear));
    snprintf(valTxt[1], sizeof(valTxt[1]), "%02u", static_cast<unsigned>(g_ui.editMonth));
    snprintf(valTxt[2], sizeof(valTxt[2]), "%02u", static_cast<unsigned>(g_ui.editDay));
    if (g_ui.clock24h) {
        snprintf(valTxt[3], sizeof(valTxt[3]), "%02u", static_cast<unsigned>(g_ui.editHour));
    } else {
        int h12 = g_ui.editHour % 12;
        if (h12 == 0) h12 = 12;
        snprintf(valTxt[3], sizeof(valTxt[3]), "%d%s", h12, (g_ui.editHour >= 12U) ? "P" : "A");
    }
    snprintf(valTxt[4], sizeof(valTxt[4]), "%02u", static_cast<unsigned>(g_ui.editMinute));

    char liveLine[48];
    snprintf(liveLine, sizeof(liveLine), "DS1339 LIVE: %04u-%02u-%02u  %02d:%02d:%02d (%s)",
             static_cast<unsigned>(st.rtcYear),
             static_cast<unsigned>(st.rtcMonth),
             static_cast<unsigned>(st.rtcDay),
             static_cast<int>(st.rtcHour >= 0 ? st.rtcHour : 0),
             static_cast<int>(st.rtcMin >= 0 ? st.rtcMin : 0),
             static_cast<int>(st.rtcSec >= 0 ? st.rtcSec : 0),
             (st.rtcStat == 2U) ? "OK" : ((st.rtcStat == 1U) ? "SET" : "ERR"));
    c.setTextDatum(MC_DATUM);
    c.setTextColor(p.dim);
    c.drawString(liveLine, ICM_LCD_WIDTH / 2, DATETIME_LIVE_Y, &fonts::Font2);

    for (int col = 0; col < 5; col++) {
        const int cx = x0 + col * (cardW + gap);
        c.fillRoundRect(cx, yTop, cardW, cardH, 6, p.panel);
        c.drawRoundRect(cx, yTop, cardW, cardH, 6, p.line);

        c.setTextDatum(MC_DATUM);
        c.setTextColor(p.bright);
        c.drawString(kCols[col], cx + cardW / 2, yTop + 9, &fonts::Font0);

        c.fillRoundRect(cx + 6, yTop + plusY, cardW - 12, plusH, 4, p.card);
        c.drawRoundRect(cx + 6, yTop + plusY, cardW - 12, plusH, 4, p.primary);
        c.setTextColor(p.primary);
        c.drawString("+", cx + cardW / 2, yTop + plusY + plusH / 2, &fonts::Font4);

        c.fillRoundRect(cx + 4, yTop + valY, cardW - 8, valH, 4, p.bg);
        c.setTextColor(COL_WHITE);
        c.drawString(valTxt[col], cx + cardW / 2, yTop + valY + valH / 2, &fonts::Font4);

        c.fillRoundRect(cx + 6, yTop + minY, cardW - 12, minH, 4, p.card);
        c.drawRoundRect(cx + 6, yTop + minY, cardW - 12, minH, 4, p.primary);
        c.setTextColor(p.primary);
        c.drawString("-", cx + cardW / 2, yTop + minY + minH / 2, &fonts::Font4);
    }

    const int by = dtActionY();
    const int bh = 36;
    c.fillRoundRect(12, by, 134, bh, 6, p.card);
    c.drawRoundRect(12, by, 134, bh, 6, p.line);
    c.setTextDatum(MC_DATUM);
    c.setTextColor(p.bright);
    c.drawString(g_ui.clock24h ? "FMT: 24H" : "FMT: 12H", 79, by + bh / 2, &fonts::Font2);

    c.fillRoundRect(156, by, 112, bh, 6, p.card);
    c.drawRoundRect(156, by, 112, bh, 6, p.dim);
    c.setTextColor(p.bright);
    c.drawString("BACK", 212, by + bh / 2, &fonts::Font2);

    c.fillRoundRect(278, by, 190, bh, 6, p.primary);
    c.drawRoundRect(278, by, 190, bh, 6, COL_WHITE);
    c.setTextColor(p.onPrimary);
    c.drawString("SAVE TO RTC", 373, by + bh / 2, &fonts::Font4);
}

void drawSubHeader(StripCanvas& c, ScreenId scr, const VehicleStateSnapshot& st) {
    const UiThemePalette& p = g_ui.pal;
    const int subY = (scr == SCR_SPECIAL_PASSTHROUGH && st.ptMode != PT_OFF) ? UI_MODAL_TOP : UI_CONTENT_TOP;
    c.setTextSize(1.0f, 1.0f);
    c.fillRect(0, subY, ICM_LCD_WIDTH, UI_SUB_H, p.panel);
    c.drawFastHLine(0, subY + UI_SUB_H - 1, ICM_LCD_WIDTH, p.line);
    c.setTextDatum(ML_DATUM);
    c.setTextColor(p.bright);
    c.drawString(screenTitle(scr), 12, subY + UI_SUB_H / 2, &g_font24);

    if (scr == SCR_EXTRA_THEME) {
        const bool unsaved = !themesEqual(g_ui.liveTheme, g_ui.savedTheme);
        char hexBuf[20];
        snprintf(hexBuf, sizeof(hexBuf), "#%06lX", static_cast<unsigned long>(p.primary));
        c.setTextDatum(MR_DATUM);
        c.setTextColor(p.bright);
        c.drawString(hexBuf, ICM_LCD_WIDTH - 84, subY + UI_SUB_H / 2, &fonts::Font2);

        c.fillRoundRect(ICM_LCD_WIDTH - 78, subY + 3, 70, 20, 4, unsaved ? COL_AMBER : p.card);
        if (!unsaved) c.drawRoundRect(ICM_LCD_WIDTH - 78, subY + 3, 70, 20, 4, p.line);
        c.setTextDatum(MC_DATUM);
        c.setTextColor(unsaved ? COL_BLACK : p.primary);
        c.drawString(unsaved ? "UNSAVED" : "SAVED", ICM_LCD_WIDTH - 43, subY + UI_SUB_H / 2, &fonts::Font2);
    } else if (scr == SCR_DASH_CTRL || scr == SCR_WIN_CTRL) {
        const bool ibusLive = st.c2LinkOk && st.ibusOk;
        const bool hlOn     = (st.statusBits & ICM_TEL_HEADLIGHTS_ON) != 0U;

        c.fillRoundRect(ICM_LCD_WIDTH - 156, subY + 3, 82, 20, 4, ibusLive ? COL_EMERALD : COL_SLATE_BG);
        if (!ibusLive) c.drawRoundRect(ICM_LCD_WIDTH - 156, subY + 3, 82, 20, 4, COL_SLATE_BD);
        c.setTextDatum(MC_DATUM);
        c.setTextColor(ibusLive ? COL_BLACK : COL_AMBER);
        c.drawString(ibusLive ? "IBUS LIVE" : "IBUS WAIT", ICM_LCD_WIDTH - 115, subY + UI_SUB_H / 2, &fonts::Font2);

        c.fillRoundRect(ICM_LCD_WIDTH - 68, subY + 3, 60, 20, 4, hlOn ? COL_CYAN : COL_SLATE_BG);
        if (!hlOn) c.drawRoundRect(ICM_LCD_WIDTH - 68, subY + 3, 60, 20, 4, COL_SLATE_BD);
        c.setTextColor(hlOn ? COL_BLACK : COL_SLATE_TX);
        c.drawString(hlOn ? "HL ON" : "HL OFF", ICM_LCD_WIDTH - 38, subY + UI_SUB_H / 2, &fonts::Font2);
    } else if (scr == SCR_GOCAN_DTC) {
        char dtcBadge[20];
        uint32_t bg = COL_SLATE_BG;
        uint32_t bd = COL_SLATE_BD;
        uint32_t fg = p.bright;
        if (st.dtcScanRunning) {
            snprintf(dtcBadge, sizeof(dtcBadge), "SCANNING");
            bg = COL_AMBER; bd = COL_AMBER; fg = COL_BLACK;
        } else if (st.dtcClearRunning) {
            snprintf(dtcBadge, sizeof(dtcBadge), "CLEARING");
            bg = COL_AMBER; bd = COL_AMBER; fg = COL_BLACK;
        } else {
            snprintf(dtcBadge, sizeof(dtcBadge), "%u DTC", static_cast<unsigned>(s_uiDtcCount));
            if (s_uiDtcCount > 0U) {
                bg = 0x3C0B0BUL; bd = COL_RED; fg = COL_WHITE;
            }
        }
        const int bw = 86;
        const int bx = ICM_LCD_WIDTH - 10 - bw;
        c.fillRoundRect(bx, subY + 3, bw, 20, 4, bg);
        c.drawRoundRect(bx, subY + 3, bw, 20, 4, bd);
        c.setTextDatum(MC_DATUM);
        c.setTextColor(fg);
        c.drawString(dtcBadge, bx + bw / 2, subY + UI_SUB_H / 2, &fonts::Font2);
    }
}

void drawScrollableList(StripCanvas& c, ScreenId scr, const MenuRow* rows, int count) {
    const UiThemePalette& p = g_ui.pal;
    const StackFrame& f = curFrame();
    const int menuTopY  = listStartY(scr);
    const int menuBotY  = ICM_LCD_HEIGHT;
    const int visH      = listVisibleHeight(scr);
    const int rowH      = rowHeightForScreen(scr);
    const int listX     = 8;
    const int listW     = ICM_LCD_WIDTH - SCROLLBAR_W - 14; // Full screen width (x=8..462)

    c.setTextSize(1.0f, 1.0f);
    if (visH > 0 && c.intersectsY(menuTopY, visH)) {
        c.setClipRect(listX, menuTopY, listW, visH);

        for (int i = 0; i < count; i++) {
            const int ry = menuTopY + i * rowH - static_cast<int>(lroundf(f.scrollPx));
            if ((ry + rowH) <= menuTopY || ry >= menuBotY || !c.intersectsY(ry, rowH)) continue;

            const bool sel = (i == f.selectedIdx);
            if (sel) {
                c.fillRoundRect(listX, ry + 2, listW, rowH - 4, 5, p.primary);
            } else {
                c.drawFastHLine(listX + 4, ry + rowH - 1, listW - 8, p.dim);
            }

            const uint32_t fg = sel ? p.onPrimary : (rows[i].placeholder ? p.bright : p.primary);
            int rightReserve  = 10;
            if (rows[i].hasSubmenu) {
                c.setTextDatum(MR_DATUM);
                c.setTextColor(fg);
                c.drawString(">", listX + listW - 6, ry + rowH / 2, &g_font30);
                rightReserve = 28;
            }
            if (rows[i].value[0] != '\0') {
                c.setTextDatum(MR_DATUM);
                c.setTextColor(sel ? p.onPrimary : p.bright);
                c.drawString(rows[i].value, listX + listW - rightReserve, ry + rowH / 2, &g_font24);
                rightReserve += c.textWidth(rows[i].value, &g_font24) + 10;
            }

            c.setTextDatum(ML_DATUM);
            c.setTextColor(fg);
            const int lblX = listX + (sel ? 28 : 10);
            if (sel) {
                c.drawString(">", listX + 6, ry + rowH / 2, &g_font30);
            }
            const int lblMaxW   = (listX + listW - rightReserve) - lblX;
            const int rowClipY0 = max(menuTopY, ry);
            const int rowClipY1 = min(menuBotY, ry + rowH);
            if (lblMaxW > 16 && rowClipY1 > rowClipY0) {
                c.setClipRect(lblX, rowClipY0, lblMaxW, rowClipY1 - rowClipY0);
                c.drawString(rows[i].label, lblX, ry + rowH / 2, &g_font30);
                c.setClipRect(listX, menuTopY, listW, visH);
            }
        }

        c.clearClipRect();
    }

    const int sbX    = ICM_LCD_WIDTH - SCROLLBAR_W - 4;
    const int sbVisH = effectiveBodyBot(scr, false) - menuTopY;
    const int totalH = listTotalHeight(scr, count);
    if (sbVisH > 12 && c.intersectsY(menuTopY, sbVisH)) {
        c.drawRect(sbX, menuTopY + 2, SCROLLBAR_W, sbVisH - 4, p.dim);
        if (totalH > visH && totalH > 0) {
            const int trackH    = sbVisH - 8;
            int thumbH          = (visH * trackH) / totalH;
            if (thumbH < 18) thumbH = 18;
            if (thumbH > trackH) thumbH = trackH;
            const int maxScroll = totalH - visH;
            const float ratio   = constrain(f.scrollPx / static_cast<float>(maxScroll), 0.0f, 1.0f);
            const int thumbY    = menuTopY + 4 + static_cast<int>(ratio * static_cast<float>(trackH - thumbH));
            c.fillRoundRect(sbX + 2, thumbY, SCROLLBAR_W - 4, thumbH, 2, p.primary);
        } else {
            c.fillRoundRect(sbX + 2, menuTopY + 4, SCROLLBAR_W - 4, sbVisH - 8, 2, p.dim);
        }
    }
}

void drawExtraThemeScreen(StripCanvas& c) {
    const UiThemePalette& p = g_ui.pal;
    const int slRowH = themeSliderRowH(SCR_EXTRA_THEME);
    const int slGap  = themeSliderGap(SCR_EXTRA_THEME);
    const int actY   = themeActionY(SCR_EXTRA_THEME);
    const int actH   = themeActionH(SCR_EXTRA_THEME);

    // 1. Quick Presets Strip (6 presets)
    if (c.intersectsY(THEME_PILL_Y, THEME_PILL_H)) {
        for (uint8_t i = 0U; i < THEME_PRESET_COUNT; i++) {
            const int px = THEME_PILL_X0 + static_cast<int>(i) * (THEME_PILL_W + THEME_PILL_GAP);
            const bool active = (g_ui.liveTheme.presetId == static_cast<int8_t>(i));
            c.fillRoundRect(px, THEME_PILL_Y, THEME_PILL_W, THEME_PILL_H, 5, active ? p.card : p.panel);
            c.drawRoundRect(px, THEME_PILL_Y, THEME_PILL_W, THEME_PILL_H, 5, active ? COL_WHITE : p.line);
            c.fillRoundRect(px + 6, THEME_PILL_Y + 5, THEME_PILL_W - 12, 8, 2, kThemePresets[i].swatchRgb);
            c.setTextDatum(MC_DATUM);
            c.setTextColor(active ? p.bright : p.primary);
            c.drawString(kThemePresets[i].shortLabel, px + THEME_PILL_W / 2, THEME_PILL_Y + 20, &fonts::Font2);
        }
    }

    // Recompute gradient LUT only when hue/sat changes
    if (s_themeGradHue != g_ui.liveTheme.hueDeg || s_themeGradSat != g_ui.liveTheme.accentSat) {
        const bool firstInit = (s_themeGradHue == 0xFFFFU);
        s_themeGradHue = g_ui.liveTheme.hueDeg;
        s_themeGradSat = g_ui.liveTheme.accentSat;
        for (int idx = 0; idx < 121; ++idx) {
            const int dx = idx * 3;
            if (dx >= THEME_SL_W) break;
            if (firstInit) {
                const uint16_t h = static_cast<uint16_t>((dx * 359) / (THEME_SL_W - 1));
                s_themeGradCols[0][idx] = hsvToRgb24(h, 100U, 100U);
            }
            const uint8_t s = static_cast<uint8_t>((dx * 100) / (THEME_SL_W - 1));
            s_themeGradCols[1][idx] = hsvToRgb24(s_themeGradHue, s, 100U);
            const uint8_t bgL = static_cast<uint8_t>((dx * 100) / (THEME_SL_W - 1));
            UiThemeConfig tmp = g_ui.liveTheme;
            tmp.presetId = -1;
            tmp.bgLevel  = bgL;
            UiThemePalette tp{};
            computeThemePalette(tmp, tp);
            s_themeGradCols[2][idx] = tp.panel;
        }
    }

    // 2. Live Sliders (Hue, Accent, Background)
    auto drawSliderRow = [&](uint8_t rowIdx, const char* lbl, const char* valStr, int thumbPct) {
        const int ry = THEME_SL_Y0 + static_cast<int>(rowIdx) * (slRowH + slGap);
        if (!c.intersectsY(ry - 2, slRowH + 4)) return;
        const int ty = ry + 4;
        const int th = slRowH - 8;

        c.setTextDatum(TL_DATUM);
        c.setTextColor(p.bright);
        c.drawString(lbl, 10, ry + 0, &fonts::Font2);
        c.setTextColor(p.primary);
        c.drawString(valStr, 10, ry + 14, &fonts::Font2);

        const int step = 3;
        int colIdx = 0;
        for (int dx = 0; dx < THEME_SL_W; dx += step, ++colIdx) {
            const int w = min(step, THEME_SL_W - dx);
            c.fillRect(THEME_SL_X + dx, ty, w, th, s_themeGradCols[rowIdx][colIdx]);
        }
        c.drawRoundRect(THEME_SL_X, ty, THEME_SL_W, th, 4, (g_ui.activeSlider == static_cast<int8_t>(rowIdx)) ? COL_WHITE : p.line);

        const int clamped = constrain(thumbPct, 0, 100);
        const int tx = THEME_SL_X + (clamped * (THEME_SL_W - 10)) / 100;
        c.fillRoundRect(tx, ty - 2, 10, th + 4, 3, COL_WHITE);
        c.drawRoundRect(tx, ty - 2, 10, th + 4, 3, COL_BLACK);
    };

    char bHue[12], bSat[12], bBg[12];
    snprintf(bHue, sizeof(bHue), "%u deg", static_cast<unsigned>(g_ui.liveTheme.hueDeg));
    snprintf(bSat, sizeof(bSat), "%u%%", static_cast<unsigned>(g_ui.liveTheme.accentSat));
    snprintf(bBg,  sizeof(bBg),  "%u%%", static_cast<unsigned>(g_ui.liveTheme.bgLevel));

    drawSliderRow(0U, "HUE",    bHue, (static_cast<int>(g_ui.liveTheme.hueDeg) * 100) / 359);
    drawSliderRow(1U, "ACCENT", bSat, static_cast<int>(g_ui.liveTheme.accentSat));
    drawSliderRow(2U, "BG TINT",bBg,  static_cast<int>(g_ui.liveTheme.bgLevel));

    // 3. Bottom Live Preview + [ BACK ] + [ STOCK ] + [ SAVE ]
    if (c.intersectsY(actY, actH)) {
        c.fillRoundRect(10, actY, 132, actH, 5, p.card);
        c.drawRoundRect(10, actY, 132, actH, 5, p.line);
        c.setTextDatum(TL_DATUM);
        c.setTextColor(p.primary);
        c.drawString("SAAB ICM2", 16, actY + 5, &fonts::Font2);
        c.fillRoundRect(16, actY + 22, 120, actH - 27, 4, p.primary);
        c.setTextDatum(MC_DATUM);
        c.setTextColor(p.onPrimary);
        c.drawString("PREVIEW", 76, actY + 22 + (actH - 27) / 2, &fonts::Font2);

        c.fillRoundRect(150, actY, 100, actH, 5, p.card);
        c.drawRoundRect(150, actY, 100, actH, 5, p.bright);
        drawVectorChevronH(c, 167, actY + actH / 2, -1, 8, p.primary);
        c.setTextDatum(MC_DATUM);
        c.setTextColor(p.bright);
        c.drawString("BACK", 208, actY + actH / 2, &fonts::Font4);

        c.fillRoundRect(258, actY, 100, actH, 5, p.panel);
        c.drawRoundRect(258, actY, 100, actH, 5, p.line);
        c.setTextDatum(MC_DATUM);
        c.setTextColor(p.bright);
        c.drawString("STOCK", 308, actY + 15, &fonts::Font4);
        c.setTextColor(p.dim);
        c.drawString("SAAB GRN", 308, actY + 36, &fonts::Font2);

        const bool unsaved = !themesEqual(g_ui.liveTheme, g_ui.savedTheme);
        c.fillRoundRect(366, actY, 104, actH, 5, p.primary);
        c.drawRoundRect(366, actY, 104, actH, 5, unsaved ? COL_WHITE : p.bright);
        c.setTextDatum(MC_DATUM);
        c.setTextColor(p.onPrimary);
        c.drawString("SAVE", 418, actY + 15, &fonts::Font4);
        c.drawString("TO NVS", 418, actY + 36, &fonts::Font2);
    }
}

struct UiRect {
    int x;
    int y;
    int w;
    int h;
    bool contains(int16_t px, int16_t py) const {
        return px >= x && px <= (x + w) && py >= y && py <= (y + h);
    }
};

int winWidgetPodH(int baseY) {
    return (baseY == WIN_WIDGET_SCREEN_Y && isSwipeNavActive(SCR_WIN_CTRL, false)) ? 210 : WIN_WIDGET_H;
}

int winWidgetBtnH(int baseY) {
    return (baseY == WIN_WIDGET_SCREEN_Y && isSwipeNavActive(SCR_WIN_CTRL, false)) ? 80 : 58;
}

UiRect windowBtnRect(int baseX, int baseY, int totalW, WinBtnId btn) {
    const int colGap = 12;
    const int colW   = (totalW - colGap) / 2;
    const int padX   = 10;
    const int btnW   = colW - padX * 2;
    const int btnH   = winWidgetBtnH(baseY);
    const int col    = (btn <= WIN_BTN_DDM_DOWN) ? 0 : 1;
    const int row    = (btn == WIN_BTN_DDM_UP || btn == WIN_BTN_PDM_UP) ? 0 : 1;
    const int px     = baseX + col * (colW + colGap) + padX;
    const int py     = baseY + 24 + row * (btnH + 7);
    return { px, py, btnW, btnH };
}

WinBtnId hitTestWindowControlsWidget(int baseX, int baseY, int totalW, int16_t px, int16_t py) {
    for (int i = 0; i < 4; ++i) {
        const WinBtnId id = static_cast<WinBtnId>(i);
        if (windowBtnRect(baseX, baseY, totalW, id).contains(px, py)) {
            return id;
        }
    }
    return WIN_BTN_NONE;
}

void drawWindowControlsWidget(StripCanvas& c, int baseX, int baseY, int totalW,
                              const VehicleStateSnapshot& st, int focusBaseIdx) {
    const UiThemePalette& p = g_ui.pal;
    const int selIdx = curFrame().selectedIdx;
    const int colGap = 12;
    const int colW   = (totalW - colGap) / 2;
    const int podH   = winWidgetPodH(baseY);
    (void)st;

    const char* kHdrs[2] = { "DRIVER", "PASSENGER" };
    for (int col = 0; col < 2; ++col) {
        const int podX = baseX + col * (colW + colGap);
        if (c.intersectsY(baseY, podH)) {
            c.fillRoundRect(podX, baseY, colW, podH, 8, COL_OEM_WELL);
            c.drawRoundRect(podX, baseY, colW, podH, 8, p.line);
            c.setTextDatum(MC_DATUM);
            c.setTextColor(p.bright);
            c.drawString(kHdrs[col], podX + colW / 2, baseY + 13, &g_font24);
        }

        for (int row = 0; row < 2; ++row) {
            const WinBtnId btnId = static_cast<WinBtnId>(col * 2 + row);
            const UiRect r = windowBtnRect(baseX, baseY, totalW, btnId);
            if (!c.intersectsY(r.y, r.h)) continue;

            const bool held   = (g_ui.activeWinHold == btnId);
            const bool sel    = (focusBaseIdx >= 0) && (selIdx == (focusBaseIdx + static_cast<int>(btnId)));
            const uint32_t bg = held ? p.primary : COL_OEM_CHARCOAL;
            const uint32_t bd = held ? COL_WHITE : (sel ? p.primary : p.line);
            const uint32_t fg = held ? p.onPrimary : p.bright;
            const uint32_t ic = held ? p.onPrimary : p.primary;

            drawOemSculptedButton(c, r.x, r.y, r.w, r.h, 7, bg, bd, held, held);
            drawVectorChevronV(c, r.x + 36, r.y + r.h / 2, (row == 0) ? -1 : +1, 12, ic);
            c.setTextDatum(MC_DATUM);
            c.setTextColor(fg);
            c.drawString((row == 0) ? "UP" : "DOWN", r.x + (r.w / 2) + 18, r.y + r.h / 2, &g_font24);
        }
    }
}

void drawWindowControlsScreen(StripCanvas& c, const VehicleStateSnapshot& st) {
    c.setTextSize(1.0f, 1.0f);
    drawWindowControlsWidget(c, WIN_WIDGET_SCREEN_X, WIN_WIDGET_SCREEN_Y, WIN_WIDGET_SCREEN_W, st, 0);
}

UiRect dashCtrlRect(int scrollY, DashCtrlHitId id) {
    const int oy = UI_SUB_BODY_TOP - scrollY;
    switch (id) {
        case DASH_HIT_BRT_DOWN:   return { 10,  oy + 4,   180, 39 };
        case DASH_HIT_BRT_UP:     return { 276, oy + 4,   180, 39 };
        case DASH_HIT_NIGHTPANEL: return { 10,  oy + 48,  446, 39 };
        case DASH_HIT_ESP:        return { 10,  oy + 92,  446, 40 };
        case DASH_HIT_CUSTOMIZE:  return { 10,  oy + 137, 144, 39 };
        case DASH_HIT_CLEAR:      return { 161, oy + 137, 144, 39 };
        case DASH_HIT_SELECT:     return { 312, oy + 137, 144, 39 };
        case DASH_HIT_START:      return { 10,  oy + 390, 446, 74 };
        case DASH_HIT_TRUNK:      return { 10,  oy + 472, 446, 44 };
        default:                  return { 0, 0, 0, 0 };
    }
}

static inline bool dashOpenAreaContains(int16_t px, int16_t py) {
    if (py < UI_SUB_BODY_TOP || py >= ICM_LCD_HEIGHT) return false;
    if (!isSwipeNavActive(SCR_DASH_CTRL, false) &&
        py >= (FOOT_BTN_Y - 2) &&
        (px <= (FOOT_BACK_X + FOOT_BACK_W + 4) || px >= (FOOT_NEXT_X - 4))) {
        return false;
    }
    return true;
}

DashCtrlHitId hitTestDashControls(int scrollY, int16_t px, int16_t py) {
    if (!dashOpenAreaContains(px, py)) return DASH_HIT_NONE;
    for (int i = 0; i <= static_cast<int>(DASH_HIT_TRUNK); ++i) {
        const DashCtrlHitId id = static_cast<DashCtrlHitId>(i);
        if (id == DASH_HIT_START && !dashPushStartEnabled()) continue;   // PUSH START OFF: hidden
        if (dashCtrlRect(scrollY, id).contains(px, py)) {
            return id;
        }
    }
    return DASH_HIT_NONE;
}

void drawDashControlsScreen(StripCanvas& c, const VehicleStateSnapshot& st) {
    const UiThemePalette& p = g_ui.pal;
    const StackFrame& f     = curFrame();
    const uint32_t nowMs    = millis();
    const int scrollY       = static_cast<int>(lroundf(f.scrollPx));
    const int oy            = UI_SUB_BODY_TOP - scrollY;
    const int visH          = ICM_LCD_HEIGHT - UI_SUB_BODY_TOP;
    const int selIdx        = f.selectedIdx;
    if (!c.intersectsY(UI_SUB_BODY_TOP, visH)) return;

    const bool espTxPulse   = (g_ui.espTxVisUntilMs != 0U) && (static_cast<int32_t>(nowMs - g_ui.espTxVisUntilMs) < 0);
    const bool clrTxPulse   = (g_ui.clearTxVisUntilMs != 0U) && (static_cast<int32_t>(nowMs - g_ui.clearTxVisUntilMs) < 0);
    const bool custTxPulse  = (g_ui.customTxVisUntilMs != 0U) && (static_cast<int32_t>(nowMs - g_ui.customTxVisUntilMs) < 0);
    const bool selTxPulse   = (g_ui.selectTxVisUntilMs != 0U) && (static_cast<int32_t>(nowMs - g_ui.selectTxVisUntilMs) < 0);
    const bool esp210Off    = (st.dashFbFlags & ICM_DFB_ESP_210_OFF) != 0U;
    const bool esp210Fault  = (st.dashFbFlags & ICM_DFB_ESP_210_FAULT) != 0U;
    const bool npActive     = st.c2LinkOk ? st.nightPanel : g_ui.nightPanel;
    const uint8_t effBrt    = st.c2LinkOk ? st.instBrt : g_ui.manualBrt;
    const int brtPct        = static_cast<int>((static_cast<uint16_t>(effBrt) * 100U) / 255U);

    c.setTextSize(1.0f, 1.0f);
    c.setClipRect(0, UI_SUB_BODY_TOP, ICM_LCD_WIDTH - 14, visH);

    // 1. Factory Wide Split Brightness Rocker (- | Sun/Dial Icon + % | +) (60% / 40%)
    if (c.intersectsY(oy + 4, 39)) {
        const UiRect rDown = dashCtrlRect(scrollY, DASH_HIT_BRT_DOWN);
        const UiRect rUp   = dashCtrlRect(scrollY, DASH_HIT_BRT_UP);
        const bool downHeld = (g_ui.activeDashHold == DASH_HIT_BRT_DOWN);
        const bool upHeld   = (g_ui.activeDashHold == DASH_HIT_BRT_UP);

        drawOemSculptedButton(c, rDown.x, rDown.y, rDown.w, rDown.h, 7,
                              downHeld ? p.primary : COL_OEM_CHARCOAL,
                              downHeld ? COL_WHITE : ((selIdx == DASH_HIT_BRT_DOWN) ? p.primary : p.line),
                              downHeld, downHeld);
        c.setTextDatum(MC_DATUM);
        c.setTextColor(downHeld ? p.onPrimary : p.bright);
        c.drawString("-", rDown.x + rDown.w / 2, rDown.y + rDown.h / 2, &g_font30);

        // Compact 80 px center brightness badge flanked cleanly by - and +
        c.fillRoundRect(193, oy + 4, 80, 39, 5, COL_OEM_WELL);
        c.drawRoundRect(193, oy + 4, 80, 39, 5, p.line);
        drawOemBrightnessIcon(c, 206, oy + 23, p.primary);
        char brtTxt[12];
        snprintf(brtTxt, sizeof(brtTxt), "%d%%", brtPct);
        const lgfx::IFont* brtFont = (c.textWidth(brtTxt, &g_font24) <= 48)
                                         ? static_cast<const lgfx::IFont*>(&g_font24)
                                         : static_cast<const lgfx::IFont*>(&fonts::Font2);
        c.setTextDatum(MR_DATUM);
        c.setTextColor(p.primary);
        c.drawString(brtTxt, 270, oy + 23, brtFont);

        drawOemSculptedButton(c, rUp.x, rUp.y, rUp.w, rUp.h, 7,
                              upHeld ? p.primary : COL_OEM_CHARCOAL,
                              upHeld ? COL_WHITE : ((selIdx == DASH_HIT_BRT_UP) ? p.primary : p.line),
                              upHeld, upHeld);
        c.setTextDatum(MC_DATUM);
        c.setTextColor(upHeld ? p.onPrimary : p.bright);
        c.drawString("+", rUp.x + rUp.w / 2, rUp.y + rUp.h / 2, &g_font30);
    }

    // 2. Wide OEM NIGHTPANEL Switch (30%)
    {
        const UiRect r = dashCtrlRect(scrollY, DASH_HIT_NIGHTPANEL);
        if (c.intersectsY(r.y, r.h)) {
            const bool held = (g_ui.activeDashHold == DASH_HIT_NIGHTPANEL);
            const bool glow = held || npActive;
            drawOemSculptedButton(c, r.x, r.y, r.w, r.h, 7,
                                  held ? p.primary : COL_OEM_CHARCOAL,
                                  held ? COL_WHITE : (npActive ? p.primary : ((selIdx == DASH_HIT_NIGHTPANEL) ? p.primary : p.line)),
                                  held, glow);
            c.setTextDatum(MC_DATUM);
            c.setTextColor(held ? p.onPrimary : (npActive ? p.primary : p.bright));
            c.drawString("NIGHTPANEL", r.x + r.w / 2, r.y + r.h / 2, &g_font24);
            // Right indicator LED bar
            c.fillRoundRect(r.x + r.w - 36, r.y + 12, 22, 14, 3, npActive ? p.primary : COL_TT_DIM);
            c.drawRoundRect(r.x + r.w - 36, r.y + 12, 22, 14, 3, npActive ? COL_WHITE : p.dim);
        }
    }

    // 3. Wide OEM ESP / TCS Switch (20%) with custom skidding-car icon
    {
        const UiRect r = dashCtrlRect(scrollY, DASH_HIT_ESP);
        if (c.intersectsY(r.y, r.h)) {
            const bool held   = (g_ui.activeDashHold == DASH_HIT_ESP);
            const bool glow   = held || espTxPulse || esp210Off || esp210Fault;
            const uint32_t bd = esp210Fault ? COL_RED : (esp210Off ? COL_AMBER : ((held || espTxPulse) ? COL_WHITE : ((selIdx == DASH_HIT_ESP) ? p.primary : p.line)));
            const uint32_t bg = held ? p.primary : COL_OEM_CHARCOAL;
            drawOemSculptedButton(c, r.x, r.y, r.w, r.h, 7, bg, bd, held, glow);

            const uint32_t icoCol = held ? p.onPrimary : (esp210Fault ? COL_RED : (esp210Off ? COL_AMBER : p.primary));
            drawOemSkiddingCarIcon(c, r.x + 92, r.y + r.h / 2, icoCol);

            c.setTextDatum(MC_DATUM);
            c.setTextColor(held ? p.onPrimary : p.bright);
            c.drawString("ESP / TCS", r.x + r.w / 2 + 16, r.y + r.h / 2, &g_font24);

            if (esp210Fault || esp210Off) {
                const uint32_t pillCol = esp210Fault ? COL_RED : COL_AMBER;
                c.fillRoundRect(r.x + r.w - 72, r.y + 8, 58, 24, 4, pillCol);
                c.setTextColor(esp210Fault ? COL_WHITE : COL_BLACK);
                c.drawString(esp210Fault ? "FLT" : "OFF", r.x + r.w - 43, r.y + r.h / 2, &fonts::Font2);
            }
        }
    }

    // 4. Sculpted Bottom Switch Trio: CUSTOMIZE (70%) | CLEAR (80%) | SELECT
    {
        const UiRect rCus = dashCtrlRect(scrollY, DASH_HIT_CUSTOMIZE);
        if (c.intersectsY(rCus.y, rCus.h)) {
            const bool held = (g_ui.activeDashHold == DASH_HIT_CUSTOMIZE);
            const bool glow = held || custTxPulse;
            drawOemSculptedButton(c, rCus.x, rCus.y, rCus.w, rCus.h, 7,
                                  held ? p.primary : COL_OEM_CHARCOAL,
                                  glow ? COL_WHITE : ((selIdx == DASH_HIT_CUSTOMIZE) ? p.primary : p.line),
                                  held, glow);
            c.setTextDatum(MC_DATUM);
            c.setTextColor(held ? p.onPrimary : p.bright);
            c.drawString("CUSTOMIZE", rCus.x + rCus.w / 2, rCus.y + rCus.h / 2, &g_font24);
        }

        const UiRect rClr = dashCtrlRect(scrollY, DASH_HIT_CLEAR);
        if (c.intersectsY(rClr.y, rClr.h)) {
            const bool held    = (g_ui.activeDashHold == DASH_HIT_CLEAR);
            const bool warnOn  = (st.sidWarnCount > 0U);
            const bool glow    = held || clrTxPulse || warnOn;
            drawOemSculptedButton(c, rClr.x, rClr.y, rClr.w, rClr.h, 7,
                                  held ? p.primary : (warnOn ? COL_AMBER : COL_OEM_CHARCOAL),
                                  (held || clrTxPulse) ? COL_WHITE : ((selIdx == DASH_HIT_CLEAR) ? p.primary : p.line),
                                  held, glow);
            c.setTextDatum(MC_DATUM);
            c.setTextColor((held || warnOn) ? COL_BLACK : p.bright);
            c.drawString(held ? "HOLD 3S" : "CLEAR", rClr.x + rClr.w / 2, rClr.y + rClr.h / 2, &g_font24);
            if (held && !g_ui.dashClear3sFired) {
                const uint32_t el = min<uint32_t>(3000UL, nowMs - g_ui.dashHoldStartMs);
                const int pw = static_cast<int>(((rClr.w - 16) * el) / 3000UL);
                c.fillRect(rClr.x + 8, rClr.y + rClr.h - 6, rClr.w - 16, 3, COL_BLACK);
                if (pw > 0) c.fillRect(rClr.x + 8, rClr.y + rClr.h - 6, pw, 3, COL_WHITE);
            }
        }

        const UiRect rSel = dashCtrlRect(scrollY, DASH_HIT_SELECT);
        if (c.intersectsY(rSel.y, rSel.h)) {
            const bool held = (g_ui.activeDashHold == DASH_HIT_SELECT);
            const bool glow = held || selTxPulse;
            drawOemSculptedButton(c, rSel.x, rSel.y, rSel.w, rSel.h, 7,
                                  held ? p.primary : COL_OEM_CHARCOAL,
                                  glow ? COL_WHITE : ((selIdx == DASH_HIT_SELECT) ? p.primary : p.line),
                                  held, glow);
            c.setTextDatum(MC_DATUM);
            c.setTextColor(held ? p.onPrimary : p.bright);
            c.drawString("SELECT", rSel.x + rSel.w / 2, rSel.y + rSel.h / 2, &g_font24);
        }
    }

    // 5. Section Divider + Scroll-Down Shared Window Controls
    if (c.intersectsY(oy + 179, 12)) {
        c.drawFastHLine(12, oy + 184, 120, p.dim);
        c.setTextDatum(MC_DATUM);
        c.setTextColor(p.dim);
        c.drawString("WINDOW CONTROLS", 233, oy + 184, &fonts::Font2);
        c.drawFastHLine(334, oy + 184, 120, p.dim);
    }

    drawWindowControlsWidget(c, 10, oy + DASH_WIN_OFFSET_Y, 446, st, 7);

    // 6. Scroll-Down Vehicle Controls (START + TRUNK)
    if (c.intersectsY(oy + 356, 30)) {
        c.drawFastHLine(12, oy + 362, 120, p.dim);
        c.setTextDatum(MC_DATUM);
        c.setTextColor(p.dim);
        c.drawString("VEHICLE CONTROLS", 233, oy + 362, &fonts::Font2);
        c.drawFastHLine(334, oy + 362, 120, p.dim);

        c.setTextColor(p.dim);
        c.drawString("PARK/NEUTRAL    IGN ON", 233, oy + 378, &fonts::Font2);
        c.fillCircle(229, oy + 378, 2, p.dim);
    }

    {
        const UiRect rStart = dashCtrlRect(scrollY, DASH_HIT_START);
        if (dashPushStartEnabled() && c.intersectsY(rStart.y, rStart.h)) {
            const bool engineRunning = (st.rpm >= CRANK_RPM_CUTOFF);
            const bool crankingNow   = !engineRunning && (g_ui.dashStartCommitted || dashCanCtrlIsCranking());
            const bool armHeld       = !engineRunning && g_ui.dashStartTouchDown && !crankingNow;
            const bool sel           = (selIdx == 11);
            const uint32_t bg = engineRunning ? COL_OEM_CHARCOAL
                              : (crankingNow ? COL_BOOST_RED
                              : (armHeld ? 0x6A1212UL : 0x3A0B0BUL));
            const uint32_t bd = engineRunning ? p.dim
                              : (crankingNow ? COL_WHITE
                              : (sel ? COL_WHITE : COL_RED));
            const uint32_t fg = engineRunning ? p.dim : COL_WHITE;

            drawOemSculptedButton(c, rStart.x, rStart.y, rStart.w, rStart.h, 10, bg, bd,
                                  crankingNow || armHeld, crankingNow);
            c.setTextDatum(MC_DATUM);
            c.setTextColor(fg);
            if (engineRunning) {
                char rpmBuf[28];
                snprintf(rpmBuf, sizeof(rpmBuf), "%u RPM", static_cast<unsigned>(st.rpm));
                c.drawString("RUNNING", rStart.x + rStart.w / 2, rStart.y + 26, &g_font30);
                c.setTextColor(p.dim);
                c.drawString(rpmBuf, rStart.x + rStart.w / 2, rStart.y + 54, &fonts::Font2);
            } else if (crankingNow) {
                c.drawString("CRANKING...", rStart.x + rStart.w / 2, rStart.y + 28, &g_font30);
                const uint32_t el = min<uint32_t>(MAX_CRANK_MS, nowMs - g_ui.dashStartCommitMs);
                const int pw = static_cast<int>((static_cast<uint32_t>(rStart.w - 32) * el) / MAX_CRANK_MS);
                c.fillRoundRect(rStart.x + 16, rStart.y + rStart.h - 16, rStart.w - 32, 6, 3, COL_OEM_WELL);
                if (pw > 2) {
                    c.fillRoundRect(rStart.x + 16, rStart.y + rStart.h - 16, pw, 6, 3, COL_WHITE);
                }
            } else {
                c.drawString("START", rStart.x + rStart.w / 2, rStart.y + 28, &g_font30);
                c.setTextColor(COL_RED);
                c.drawString("HOLD TO CRANK", rStart.x + rStart.w / 2, rStart.y + 56, &fonts::Font2);
            }
        }

        const UiRect rTrunk = dashCtrlRect(scrollY, DASH_HIT_TRUNK);
        if (c.intersectsY(rTrunk.y, rTrunk.h)) {
            const bool spdLock = (st.speedMph > TRUNK_MAX_SPEED_MPH) || (st.speedKph10 > TRUNK_MAX_SPEED_KPH10);
            const bool held    = !spdLock && (g_ui.activeDashHold == DASH_HIT_TRUNK);
            const bool txPulse = !spdLock && (g_ui.trunkTxVisUntilMs != 0U) &&
                                 (static_cast<int32_t>(nowMs - g_ui.trunkTxVisUntilMs) < 0);
            const bool glow    = held || txPulse;
            const bool sel     = (selIdx == 12);
            const uint32_t bg  = held ? p.primary : COL_OEM_CHARCOAL;
            const uint32_t bd  = spdLock ? p.dim : (glow ? COL_WHITE : (sel ? p.primary : p.line));
            const uint32_t fg  = spdLock ? p.dim : (held ? p.onPrimary : p.bright);

            drawOemSculptedButton(c, rTrunk.x, rTrunk.y, rTrunk.w, rTrunk.h, 8, bg, bd, held, glow);
            c.setTextDatum(MC_DATUM);
            c.setTextColor(fg);
            c.drawString(spdLock ? "TRUNK (LOCKED >5 MPH)" : "TRUNK",
                         rTrunk.x + rTrunk.w / 2, rTrunk.y + rTrunk.h / 2, &g_font24);
        }
    }

    c.clearClipRect();

    // Right scrollbar indicator (stops above bottom-right [ > ] button in BUTTONS mode)
    const int sbX    = ICM_LCD_WIDTH - 12;
    const int sbVisH = effectiveBodyBot(SCR_DASH_CTRL, false) - UI_SUB_BODY_TOP;
    const int totalH = effectiveDashTotalH();
    c.drawRect(sbX, UI_SUB_BODY_TOP + 2, 8, sbVisH - 4, p.dim);
    const int trackH = sbVisH - 8;
    const int thumbH = max(24, (visH * trackH) / totalH);
    const int maxScr = max(1, totalH - visH);
    const int thumbY = UI_SUB_BODY_TOP + 4 + static_cast<int>((f.scrollPx / static_cast<float>(maxScr)) * static_cast<float>(trackH - thumbH));
    c.fillRoundRect(sbX + 1, thumbY, 6, thumbH, 2, p.primary);
}

int computeFooterPillsWidth(const ErrUiState& errSt, const VehicleStateSnapshot& st, uint32_t nowMs,
                            bool otActive, bool toastActive, int& outErrOffset) {
    int totalW   = 0;
    outErrOffset = -1;
    auto addW = [&](int w) {
        if (totalW > 0) totalW += 4;
        totalW += w;
    };
    if (errSt.badgeActive) {
        outErrOffset = 0;
        addW(38);
    }
    if (g_ui.pbusVisMode != 2U) addW(22);
    if (g_ui.ibusVisMode != 2U) addW(22);
    if (st.loggingMode != LOG_OFF) addW(34);
    if (otActive) addW(86);
    else if (toastActive) addW(132);
    return totalW;
}

void drawFooterBar(StripCanvas& c, ScreenId scr, const VehicleStateSnapshot& st) {
    const UiThemePalette& p = g_ui.pal;
    const uint32_t nowMs    = millis();
    c.setTextSize(1.0f, 1.0f);

    const bool hasBack         = (g_ui.depth > 1U) && !flasherUiBackLocked(scr);
    const bool ptActive        = (scr == SCR_SPECIAL_PASSTHROUGH && getUsbPassthroughMode() != PT_OFF);
    const bool overTempBanner  = (g_ui.overTempCoolantHot || g_ui.overTempIatHot) &&
                                 ((g_ui.dispGuardFlags & ICM_DISP_OVERTEMP_GUARD) != 0U) &&
                                 !g_ui.overTempAcked;
    const bool hideButtons     = !overTempBanner && isSwipeNavActive(scr, ptActive);
    const bool backFl          = isClearHighlightActive(nowMs);
    const bool nextFl          = isSelectHighlightActive(nowMs);
    const bool leftBlinkOn     = (st.statusBits & ICM_TEL_LEFT_BLINK) != 0U;
    const bool rightBlinkOn    = (st.statusBits & ICM_TEL_RIGHT_BLINK) != 0U;
    const uint32_t rightHeldMs = g_ui.rightNavHolding ? (nowMs - g_ui.rightNavHoldStartMs) : 0UL;
    const bool rightHoldAnim   = g_ui.rightNavHolding && !g_ui.rightNavClearFired &&
                                 (rightHeldMs >= NAV_RIGHT_TAP_MAX_MS);
    const bool rightPulseOn    = (g_ui.rightNavPulseUntilMs != 0U) &&
                                 (static_cast<int32_t>(nowMs - g_ui.rightNavPulseUntilMs) < 0);

    const NavAccentPalette nav = isStandaloneToolScreen(scr)
                                     ? resolveNavAccentPalette(NAV_TCOL_CURRENT, p)
                                     : resolveNavAccentPalette(g_ui.navTouchColorIdx, p);

    constexpr int kFootBtnR = 8;
    auto drawBottomNavBtn = [&](int bx, int by, int bw, int bh, uint32_t fillCol,
                                uint32_t borderCol, bool doubleBorder) {
        c.fillRoundRect(bx + 1, by + 1, bw - 2, bh - 2, kFootBtnR - 1, fillCol);
        c.drawRoundRect(bx, by, bw, bh, kFootBtnR, borderCol);
        if (doubleBorder) {
            c.drawRoundRect(bx + 1, by + 1, bw - 2, bh - 2, kFootBtnR - 1, borderCol);
        }
    };

    if (!hideButtons) {
        // 1. Left Back Button (<) — blinks yellow for left turn signal / hazards, smooth vector chevron
        {
            const uint32_t lFill = leftBlinkOn ? COL_BLINK_YELLOW : (backFl ? nav.primary : COL_BLACK);
            const uint32_t lBd   = leftBlinkOn ? COL_WHITE : (backFl ? COL_WHITE : (hasBack ? nav.primary : nav.dim));
            const uint32_t lFg   = leftBlinkOn ? COL_BLACK : (backFl ? nav.onPrimary : (hasBack ? nav.bright : nav.dim));
            drawBottomNavBtn(FOOT_BACK_X, FOOT_BTN_Y, FOOT_BACK_W, FOOT_BTN_H, lFill, lBd, leftBlinkOn || backFl);
            if (ptActive) {
                c.setTextDatum(MC_DATUM);
                c.setTextColor(leftBlinkOn ? COL_BLACK : COL_AMBER);
                c.drawString("HLD[6]", FOOT_BACK_X + FOOT_BACK_W / 2, FOOT_BTN_Y + FOOT_BTN_H / 2, &fonts::Font2);
            } else {
                drawVectorChevronH(c, FOOT_BACK_X + FOOT_BACK_W / 2, FOOT_BTN_Y + FOOT_BTN_H / 2, -1, 13, lFg);
            }
        }

        // 2. Right Enter Button (>) — blinks yellow for right turn signal / hazards, 3.0s hold fills progress for SID CLEAR
        if (rightPulseOn) {
            drawBottomNavBtn(FOOT_NEXT_X, FOOT_BTN_Y, FOOT_NEXT_W, FOOT_BTN_H, COL_EMERALD, COL_WHITE, true);
            c.setTextDatum(MC_DATUM);
            c.setTextColor(COL_BLACK);
            c.drawString("CLR", FOOT_NEXT_X + FOOT_NEXT_W / 2, FOOT_BTN_Y + FOOT_BTN_H / 2, &g_font24);
        } else if (rightHoldAnim) {
            constexpr uint32_t kHoldSpanMs = (NAV_RIGHT_CLEAR_HOLD_MS > NAV_RIGHT_TAP_MAX_MS)
                                                 ? (NAV_RIGHT_CLEAR_HOLD_MS - NAV_RIGHT_TAP_MAX_MS)
                                                 : 1UL;
            const uint32_t progMs = min<uint32_t>(kHoldSpanMs, rightHeldMs - NAV_RIGHT_TAP_MAX_MS);
            const int innerW      = FOOT_NEXT_W - 6;
            const int fillW       = static_cast<int>((static_cast<uint64_t>(innerW) * progMs) / kHoldSpanMs);
            drawBottomNavBtn(FOOT_NEXT_X, FOOT_BTN_Y, FOOT_NEXT_W, FOOT_BTN_H, COL_OEM_WELL, COL_BLINK_YELLOW, true);
            if (fillW > 2) {
                c.fillRoundRect(FOOT_NEXT_X + 3, FOOT_BTN_Y + 3, fillW, FOOT_BTN_H - 10, 5, COL_BLINK_YELLOW);
                if (fillW < innerW - 2) {
                    c.drawFastVLine(FOOT_NEXT_X + 2 + fillW, FOOT_BTN_Y + 4, FOOT_BTN_H - 12, COL_WHITE);
                }
            }
            c.fillRect(FOOT_NEXT_X + 4, FOOT_BTN_Y + FOOT_BTN_H - 6, FOOT_NEXT_W - 8, 3, COL_BLACK);
            if (fillW > 2) {
                c.fillRect(FOOT_NEXT_X + 4, FOOT_BTN_Y + FOOT_BTN_H - 6, min(FOOT_NEXT_W - 8, fillW), 3, COL_WHITE);
            }
            const int cx = FOOT_NEXT_X + FOOT_NEXT_W / 2;
            const int cy = FOOT_BTN_Y + (FOOT_BTN_H - 6) / 2;
            c.fillRoundRect(cx - 24, cy - 12, 48, 24, 4, COL_BLACK);
            c.drawRoundRect(cx - 24, cy - 12, 48, 24, 4, COL_BLINK_YELLOW);
            c.setTextDatum(MC_DATUM);
            c.setTextColor(COL_WHITE);
            c.drawString("CLR", cx, cy, &g_font24);
        } else {
            const uint32_t rFill = rightBlinkOn ? COL_BLINK_YELLOW : (nextFl ? nav.primary : COL_BLACK);
            const uint32_t rBd   = rightBlinkOn ? COL_WHITE : (nextFl ? COL_WHITE : nav.primary);
            const uint32_t rFg   = rightBlinkOn ? COL_BLACK : (nextFl ? nav.onPrimary : nav.primary);
            drawBottomNavBtn(FOOT_NEXT_X, FOOT_BTN_Y, FOOT_NEXT_W, FOOT_BTN_H, rFill, rBd, rightBlinkOn || nextFl);
            drawVectorChevronH(c, FOOT_NEXT_X + FOOT_NEXT_W / 2, FOOT_BTN_Y + FOOT_BTN_H / 2, +1, 13, rFg);
        }
    }

    // 3. Conditional-Only Floating Pills in Bottom Center (ZERO capsule/background when healthy!)
    const bool otActive    = (g_ui.overTempCoolantHot || g_ui.overTempIatHot) &&
                             ((g_ui.dispGuardFlags & ICM_DISP_OVERTEMP_GUARD) != 0U);
    const bool toastActive = !otActive && (nowMs < g_ui.toastUntilMs) && (g_ui.toast[0] != '\0');
    ErrUiState errSt{};
    getErrorUiState(nowMs, errSt);

    int errOffset = -1;
    const int pillsW = computeFooterPillsWidth(errSt, st, nowMs, otActive, toastActive, errOffset);
    if (pillsW <= 0) return;

    int lx = (ICM_LCD_WIDTH - pillsW) / 2;
    const int pillY = FOOT_PILL_Y;
    const int pillH = FOOT_PILL_H;
    const int cy    = pillY + pillH / 2;

    if (errSt.badgeActive) {
        const int errW = 38;
        const uint32_t errBg = errSt.badgeRed ? COL_RED : COL_AMBER;
        c.fillRoundRect(lx, pillY, errW, pillH, 4, errBg);
        c.drawRoundRect(lx, pillY, errW, pillH, 4, COL_BLACK);
        c.setTextDatum(MC_DATUM);
        c.setTextColor(errSt.badgeRed ? COL_WHITE : COL_BLACK);
        c.drawString("ERR", lx + errW / 2, cy, &fonts::Font2);
        lx += errW + 4;
    }

    auto drawAutoBusBadge = [&](const char* lbl, uint8_t visMode) {
        if (visMode == 2U) return; // Completely hidden after 5 s continuous online
        const uint32_t fg = (visMode == 1U) ? COL_EMERALD : COL_RED;
        c.fillRoundRect(lx, pillY, 22, pillH, 4, (visMode == 1U) ? 0x092412UL : 0x2C0808UL);
        c.drawRoundRect(lx, pillY, 22, pillH, 4, fg);
        c.setTextDatum(MC_DATUM);
        c.setTextColor(fg);
        c.drawString(lbl, lx + 11, cy, &fonts::Font2);
        lx += 26;
    };
    drawAutoBusBadge("P", g_ui.pbusVisMode);
    drawAutoBusBadge("I", g_ui.ibusVisMode);

    if (st.loggingMode != LOG_OFF) {
        c.fillRoundRect(lx, pillY, 34, pillH, 4, (st.sdAlert != SD_ALERT_NONE) ? COL_AMBER : COL_RED);
        c.drawRoundRect(lx, pillY, 34, pillH, 4, COL_BLACK);
        c.setTextDatum(MC_DATUM);
        c.setTextColor(COL_WHITE);
        c.drawString((st.sdAlert != SD_ALERT_NONE) ? "SD!" : "REC", lx + 17, cy, &fonts::Font2);
        lx += 38;
    }

    if (otActive) {
        char hotBadge[20];
        if (g_ui.overTempCoolantHot) {
            snprintf(hotBadge, sizeof(hotBadge), "HOT %dF", static_cast<int>(g_ui.overTempLastCltF));
        } else {
            snprintf(hotBadge, sizeof(hotBadge), "IAT %dF", static_cast<int>(g_ui.overTempLastIatF));
        }
        c.fillRoundRect(lx, pillY, 86, pillH, 4, COL_BOOST_RED);
        c.drawRoundRect(lx, pillY, 86, pillH, 4, COL_WHITE);
        c.setTextDatum(MC_DATUM);
        c.setTextColor(COL_WHITE);
        c.drawString(hotBadge, lx + 43, cy, &fonts::Font2);
    } else if (toastActive) {
        c.fillRoundRect(lx, pillY, 132, pillH, 4, p.primary);
        c.drawRoundRect(lx, pillY, 132, pillH, 4, COL_BLACK);
        c.setClipRect(lx + 2, pillY, 128, pillH);
        c.setTextDatum(MC_DATUM);
        c.setTextColor(p.onPrimary);
        c.drawString(g_ui.toast, lx + 66, cy, &fonts::Font2);
        c.clearClipRect();
    }
}

void drawSwipeEdgeOverlays(StripCanvas& c, ScreenId scr, const VehicleStateSnapshot& st, uint32_t nowMs) {
    if (!isSwipeNavActive(scr, scr == SCR_SPECIAL_PASSTHROUGH && st.ptMode != PT_OFF)) {
        return;
    }

    const int y0 = UI_CONTENT_TOP;
    const int h  = ICM_LCD_HEIGHT - UI_CONTENT_TOP;
    if (!c.intersectsY(y0, h)) return;

    const NavAccentPalette nav = resolveNavAccentPalette(g_ui.navTouchColorIdx, g_ui.pal);
    const float dimScale       = computeEdgeGlowDimScale(st);
    const bool leftBlinkOn     = (st.statusBits & ICM_TEL_LEFT_BLINK) != 0U;
    const bool rightBlinkOn    = (st.statusBits & ICM_TEL_RIGHT_BLINK) != 0U;
    const uint32_t rEdgeHeldMs = g_ui.rightEdgeHolding ? (nowMs - g_ui.rightEdgeHoldStartMs) : 0UL;
    const bool rEdgeHoldAnim   = g_ui.rightEdgeHolding && !g_ui.rightEdgeClearFired &&
                                 (rEdgeHeldMs >= NAV_RIGHT_TAP_MAX_MS);
    const bool rEdgePulseOn    = (g_ui.rightEdgePulseUntilMs != 0U) &&
                                 (static_cast<int32_t>(nowMs - g_ui.rightEdgePulseUntilMs) < 0);

    static const uint8_t kEdgeAlpha[10] = { 215U, 168U, 126U, 92U, 64U, 43U, 28U, 17U, 9U, 4U };
    auto drawEdgeGradient = [&](int side, int gy, int gh, uint32_t coreCol, uint32_t glowCol, float intensity) {
        if (gh <= 0 || intensity <= 0.01f) return;
        const float eff = constrain(intensity * dimScale, 0.0f, 1.0f);
        for (int b = 0; b < 10; ++b) {
            const uint8_t a = static_cast<uint8_t>(lroundf(static_cast<float>(kEdgeAlpha[b]) * eff));
            if (a < 2U) continue;
            const int bx = (side < 0) ? (b * 2) : (ICM_LCD_WIDTH - 2 - b * 2);
            c.fillRectAlpha(bx, gy, 2, gh, a, (b == 0) ? coreCol : glowCol);
        }
    };

    // Left edge: yellow turn-signal blink OR 320 ms cubic ease-out swipe-back glow
    if (leftBlinkOn) {
        drawEdgeGradient(-1, y0, h, COL_WHITE, COL_BLINK_YELLOW, 0.95f);
    } else if (g_ui.leftEdgeGlowUntilMs != 0U && static_cast<int32_t>(nowMs - g_ui.leftEdgeGlowUntilMs) < 0) {
        const float rem = static_cast<float>(g_ui.leftEdgeGlowUntilMs - nowMs) / static_cast<float>(SWIPE_EDGE_GLOW_MS);
        const float k   = rem * rem * (3.0f - 2.0f * rem);
        drawEdgeGradient(-1, y0, h, nav.bright, nav.primary, k);
    }

    // Right edge: 3s SID CLEAR hold progress / completion pulse / right turn-signal blink / swipe-next glow
    if (rEdgePulseOn) {
        drawEdgeGradient(+1, y0, h, COL_WHITE, COL_EMERALD, 1.0f);
        if (c.intersectsY(ICM_LCD_HEIGHT / 2 - 12, 24)) {
            c.fillRoundRect(ICM_LCD_WIDTH - 54, ICM_LCD_HEIGHT / 2 - 12, 46, 24, 5, COL_EMERALD);
            c.drawRoundRect(ICM_LCD_WIDTH - 54, ICM_LCD_HEIGHT / 2 - 12, 46, 24, 5, COL_WHITE);
            c.setTextDatum(MC_DATUM);
            c.setTextColor(COL_BLACK);
            c.drawString("CLR", ICM_LCD_WIDTH - 31, ICM_LCD_HEIGHT / 2, &g_font24);
        }
    } else if (rEdgeHoldAnim) {
        constexpr uint32_t kHoldSpanMs = (NAV_RIGHT_CLEAR_HOLD_MS > NAV_RIGHT_TAP_MAX_MS)
                                             ? (NAV_RIGHT_CLEAR_HOLD_MS - NAV_RIGHT_TAP_MAX_MS)
                                             : 1UL;
        const uint32_t progMs = min<uint32_t>(kHoldSpanMs, rEdgeHeldMs - NAV_RIGHT_TAP_MAX_MS);
        const int fillH       = static_cast<int>((static_cast<uint64_t>(h) * progMs) / kHoldSpanMs);
        drawEdgeGradient(+1, y0, h, nav.bright, COL_BLINK_YELLOW, 0.22f);
        if (fillH > 0) {
            const int fillTop = ICM_LCD_HEIGHT - fillH;
            drawEdgeGradient(+1, fillTop, fillH, COL_WHITE, COL_BLINK_YELLOW, 0.96f);
            c.fillRect(ICM_LCD_WIDTH - 12, fillTop, 12, 2, COL_WHITE);
        }
        const int badgeY = constrain(static_cast<int>(g_ui.rightEdgeStartY) - 12, y0 + 8, ICM_LCD_HEIGHT - 32);
        if (c.intersectsY(badgeY, 24)) {
            c.fillRoundRect(ICM_LCD_WIDTH - 62, badgeY, 50, 24, 5, COL_BLACK);
            c.drawRoundRect(ICM_LCD_WIDTH - 62, badgeY, 50, 24, 5, COL_BLINK_YELLOW);
            c.setTextDatum(MC_DATUM);
            c.setTextColor(COL_WHITE);
            c.drawString("CLR", ICM_LCD_WIDTH - 37, badgeY + 12, &g_font24);
        }
    } else if (rightBlinkOn) {
        drawEdgeGradient(+1, y0, h, COL_WHITE, COL_BLINK_YELLOW, 0.95f);
    } else if (g_ui.rightEdgeGlowUntilMs != 0U && static_cast<int32_t>(nowMs - g_ui.rightEdgeGlowUntilMs) < 0) {
        const float rem = static_cast<float>(g_ui.rightEdgeGlowUntilMs - nowMs) / static_cast<float>(SWIPE_EDGE_GLOW_MS);
        const float k   = rem * rem * (3.0f - 2.0f * rem);
        drawEdgeGradient(+1, y0, h, nav.bright, nav.primary, k);
    }
}

void drawGoCanDtcScreen(StripCanvas& c, const VehicleStateSnapshot& st) {
    const UiThemePalette& p = g_ui.pal;
    const StackFrame& f     = curFrame();
    const uint32_t nowMs    = millis();
    const size_t count      = s_uiDtcCount;
    c.setTextSize(1.0f, 1.0f);

    const int listTop  = GOCAN_LIST_TOP;
    const int listBot  = GOCAN_LIST_BOT;
    const int listVisH = GOCAN_LIST_VIS_H;
    const int cardH    = 66;
    const int listW    = ICM_LCD_WIDTH - SCROLLBAR_W - 10;

    if (c.intersectsY(listTop, listVisH)) {
        c.setClipRect(0, listTop, ICM_LCD_WIDTH, listVisH);
        if (count == 0U) {
            c.fillRoundRect(10, listTop + 28, ICM_LCD_WIDTH - 20, 96, 8, p.panel);
            c.drawRoundRect(10, listTop + 28, ICM_LCD_WIDTH - 20, 96, 8, p.line);
            c.setTextDatum(MC_DATUM);
            c.setTextColor(st.dtcScanRunning ? COL_AMBER : p.primary);
            c.drawString(st.dtcScanRunning ? "QUERYING MODULES..." : "NO DTCs STORED",
                         ICM_LCD_WIDTH / 2, listTop + 60, &g_font30);
            c.setTextColor(p.dim);
            const char* subTxt = st.dtcScanRunning ? "KEEPING ICM2 & O-BUS ALIVE"
                               : (st.dtcLastOpResult == 1U ? "ABORTED: STOP ENGINE (RPM>0)"
                                                           : "TAP SCAN BELOW TO QUERY P+I BUS");
            c.drawString(subTxt, ICM_LCD_WIDTH / 2, listTop + 98, &g_font24);
        } else {
            const int scrollY = static_cast<int>(lroundf(f.scrollPx));
            for (size_t i = 0; i < count; i++) {
                const int cy = listTop + static_cast<int>(i) * cardH - scrollY;
                if (!c.intersectsY(cy, cardH)) continue;

                const bool sel      = (static_cast<int>(i) == f.selectedIdx);
                const DtcEntry& e   = s_uiDtcEntries[i];
                const bool isMil    = (e.status & 0x80U) != 0U;
                const bool isActive = (e.status & 0x09U) != 0U;
                const uint32_t bd   = sel ? COL_WHITE : (isMil ? COL_BOOST_RED : (isActive ? COL_AMBER : p.line));

                c.fillRoundRect(8, cy + 2, listW - 8, cardH - 4, 6, sel ? p.card : p.panel);
                c.drawRoundRect(8, cy + 2, listW - 8, cardH - 4, 6, bd);

                c.setTextDatum(TL_DATUM);
                c.setTextColor(isMil ? COL_BOOST_RED : (isActive ? COL_AMBER : p.primary));
                c.drawString(e.code, 18, cy + 6, &g_font30);

                char modBuf[20];
                snprintf(modBuf, sizeof(modBuf), "%s [%c]", e.ecu_tag, (e.bus_id == ICM_BUS_IBUS) ? 'I' : 'P');
                c.setTextColor(p.bright);
                c.drawString(modBuf, 122, cy + 10, &g_font24);

                c.fillRoundRect(listW - 118, cy + 6, 102, 22, 4, isMil ? COL_BOOST_RED : (isActive ? COL_AMBER : p.card));
                c.setTextDatum(MC_DATUM);
                c.setTextColor((isMil || isActive) ? COL_WHITE : p.bright);
                c.drawString(e.stateStr, listW - 67, cy + 17, &fonts::Font2);

                char descLine[64];
                snprintf(descLine, sizeof(descLine), "%s (%02X: %s)", e.desc, static_cast<unsigned>(e.failure_type), e.symptom);
                c.setTextDatum(TL_DATUM);
                c.setTextColor(p.dim);
                c.drawString(descLine, 18, cy + 38, &g_font24);
                if (sel && gocanWisTraceAvailable(static_cast<int>(i), e.code)) {
                    // [WIS FAULT TRACE] -> soft-reboot into Standalone SAAB WIS on the matched document
                    c.fillRoundRect(listW - 118, cy + 34, 102, 26, 4, 0x1A3FA8UL);
                    c.drawRoundRect(listW - 118, cy + 34, 102, 26, 4, COL_WHITE);
                    c.setTextDatum(MC_DATUM);
                    c.setTextColor(COL_WHITE);
                    c.drawString("WIS TRACE", listW - 67, cy + 47, &fonts::Font2);
                }
            }
        }
        c.clearClipRect();

        const int sbX = ICM_LCD_WIDTH - SCROLLBAR_W - 4;
        const int totalH = static_cast<int>(count) * cardH;
        c.drawRect(sbX, listTop + 2, SCROLLBAR_W, listVisH - 4, p.dim);
        if (totalH > listVisH && totalH > 0) {
            const int trackH    = listVisH - 8;
            int thumbH          = (listVisH * trackH) / totalH;
            if (thumbH < 18) thumbH = 18;
            const int maxScroll = totalH - listVisH;
            const int thumbY    = listTop + 4 + static_cast<int>((f.scrollPx / static_cast<float>(maxScroll)) * static_cast<float>(trackH - thumbH));
            c.fillRoundRect(sbX + 2, thumbY, SCROLLBAR_W - 4, thumbH, 2, p.primary);
        } else {
            c.fillRoundRect(sbX + 2, listTop + 4, SCROLLBAR_W - 4, listVisH - 8, 2, p.dim);
        }
    }

    if (c.intersectsY(GOCAN_BTN_Y, GOCAN_BTN_H + 2)) {
        const bool clrArmed = (g_ui.dtcClearArmUntilMs != 0U) && (static_cast<int32_t>(nowMs - g_ui.dtcClearArmUntilMs) < 0);
        drawOemSculptedButton(c, GOCAN_SCAN_X, GOCAN_BTN_Y, GOCAN_BTN_W, GOCAN_BTN_H, 7,
                              st.dtcScanRunning ? COL_AMBER : p.primary,
                              COL_WHITE, st.dtcScanRunning, st.dtcScanRunning);
        c.setTextDatum(MC_DATUM);
        c.setTextColor(st.dtcScanRunning ? COL_BLACK : p.onPrimary);
        c.drawString(st.dtcScanRunning ? "SCANNING" : "SCAN",
                     GOCAN_SCAN_X + GOCAN_BTN_W / 2, GOCAN_BTN_Y + GOCAN_BTN_H / 2, &g_font24);

        drawOemSculptedButton(c, GOCAN_CLEAR_X, GOCAN_BTN_Y, GOCAN_BTN_W, GOCAN_BTN_H, 7,
                              clrArmed ? COL_BOOST_RED : COL_OEM_CHARCOAL,
                              clrArmed ? COL_WHITE : COL_RED, clrArmed, clrArmed);
        c.setTextColor(clrArmed ? COL_WHITE : COL_RED);
        c.drawString(clrArmed ? "CONFIRM" : "CLEAR",
                     GOCAN_CLEAR_X + GOCAN_BTN_W / 2, GOCAN_BTN_Y + GOCAN_BTN_H / 2, &g_font24);
    }
}

int logBtnHeight() {
    return isSwipeNavActive(SCR_SPECIAL_LOGGING, false) ? 58 : LOG_BTN_H;
}

int logFlushBtnY() {
    return isSwipeNavActive(SCR_SPECIAL_LOGGING, false) ? (effectiveBodyBot(SCR_SPECIAL_LOGGING, false) - 34) : LOG_FLUSH_Y;
}

void drawSecurityAccessScreen(StripCanvas& c, const VehicleStateSnapshot& st) {
    (void)st;
    if (!s_sasUiValid) {
        refreshSasUiInfo();
    }
    const UiThemePalette& p = g_ui.pal;
    c.setTextSize(1.0f, 1.0f);

    constexpr int kCardX = 8;
    constexpr int kCardY = UI_SUB_BODY_TOP + 4; // 47
    constexpr int kCardW = ICM_LCD_WIDTH - 16;  // 464
    constexpr int kCardH = 144;                 // 47..191

    if (c.intersectsY(kCardY, kCardH)) {
        uint32_t stCol = COL_RED;
        const char* stTxt = "NO BIN";
        if (s_sasUiInfo.status == SasCardStatus::POST_AUTH) {
            stCol = COL_EMERALD;
            stTxt = "POST_AUTH";
        } else if (s_sasUiInfo.status == SasCardStatus::PRE_AUTH) {
            stCol = COL_BLINK_YELLOW;
            stTxt = "PRE_AUTH";
        } else if (s_sasUiInfo.status == SasCardStatus::VIRGIN) {
            stCol = COL_RED;
            stTxt = "VIRGIN";
        }

        c.fillRoundRect(kCardX, kCardY, kCardW, kCardH, 6, p.card);
        c.drawRoundRect(kCardX, kCardY, kCardW, kCardH, 6, p.line);

        c.setTextDatum(TL_DATUM);
        c.setTextColor(p.bright);
        c.drawString(s_sasUiInfo.cardName, kCardX + 10, kCardY + 6, &g_font24);

        c.fillRoundRect(kCardX + kCardW - 122, kCardY + 5, 114, 24, 5, 0x0A1014UL);
        c.drawRoundRect(kCardX + kCardW - 122, kCardY + 5, 114, 24, 5, stCol);
        c.setTextDatum(MC_DATUM);
        c.setTextColor(stCol);
        c.drawString(stTxt, kCardX + kCardW - 65, kCardY + 17, &fonts::Font2);

        char lineBuf[64];
        c.setTextDatum(TL_DATUM);

        snprintf(lineBuf, sizeof(lineBuf), "VIN: %s", s_sasUiInfo.vin);
        c.setTextColor(p.bright);
        c.drawString(lineBuf, kCardX + 10, kCardY + 34, &g_font24);

        snprintf(lineBuf, sizeof(lineBuf), "CODES: %s / %s", s_sasUiInfo.code1, s_sasUiInfo.code2);
        c.setTextColor(p.primary);
        c.drawString(lineBuf, kCardX + 10, kCardY + 60, &g_font24);

        snprintf(lineBuf, sizeof(lineBuf), "DB VER: 0x%04X    SHOTS: %u/16",
                 static_cast<unsigned>(s_sasUiInfo.dbVersion),
                 static_cast<unsigned>(s_sasUiInfo.freeShotsLeft));
        c.setTextColor(p.bright);
        c.drawString(lineBuf, kCardX + 10, kCardY + 86, &fonts::Font2);

        if (s_sasUiInfo.seedsPending > 0U) {
            snprintf(lineBuf, sizeof(lineBuf), "SEEDS: %u/%u (%u PENDING)",
                     static_cast<unsigned>(s_sasUiInfo.seedsSolved),
                     static_cast<unsigned>(s_sasUiInfo.seedsTotal),
                     static_cast<unsigned>(s_sasUiInfo.seedsPending));
            c.setTextColor(COL_BLINK_YELLOW);
        } else {
            snprintf(lineBuf, sizeof(lineBuf), "SEEDS: %u/%u SOLVED",
                     static_cast<unsigned>(s_sasUiInfo.seedsSolved),
                     static_cast<unsigned>(s_sasUiInfo.seedsTotal));
            c.setTextColor(p.dim);
        }
        c.drawString(lineBuf, kCardX + 10, kCardY + 105, &fonts::Font2);

        c.setTextColor(p.dim);
        c.drawString(s_sasUiStatus, kCardX + 10, kCardY + 123, &fonts::Font2);
    }

    constexpr int kBtnY = 195;
    constexpr int kBtnH = 42;
    if (c.intersectsY(kBtnY, kBtnH)) {
        drawOemSculptedButton(c, 8, kBtnY, 150, kBtnH, 6, 0x0D3B1EUL, COL_EMERALD, false, false);
        c.setTextDatum(MC_DATUM);
        c.setTextColor(COL_EMERALD);
        c.drawString("ACCESS", 8 + 75, kBtnY + kBtnH / 2, &g_font24);

        drawOemSculptedButton(c, 166, kBtnY, 150, kBtnH, 6, 0x3B0D0DUL, COL_RED, false, false);
        c.setTextColor(COL_RED);
        c.drawString("REMOVE", 166 + 75, kBtnY + kBtnH / 2, &g_font24);

        drawOemSculptedButton(c, 324, kBtnY, 148, kBtnH, 6, p.panel, p.line, false, false);
        c.setTextColor(p.bright);
        c.drawString("BACK", 324 + 74, kBtnY + kBtnH / 2, &g_font24);
    }
}

void drawLoggingScreen(StripCanvas& c, const VehicleStateSnapshot& st) {
    const UiThemePalette& p = g_ui.pal;
    c.setTextSize(1.0f, 1.0f);

    const int cardY = LOG_CARD_Y;
    const int cardH = LOG_CARD_H;
    if (c.intersectsY(cardY, cardH)) {
        const bool hasAlert = (st.sdAlert != SD_ALERT_NONE) || (!st.sdReady);
        c.fillRoundRect(8, cardY, ICM_LCD_WIDTH - 16, cardH, 6, hasAlert ? 0x280606UL : p.card);
        c.drawRoundRect(8, cardY, ICM_LCD_WIDTH - 16, cardH, 6, hasAlert ? COL_BOOST_RED : p.line);

        const char* alertTxt = "SD CARD READY (CORE 0 PSRAM RING)";
        if (!st.sdReady || st.sdAlert == SD_ALERT_MISSING)      alertTxt = "ALERT: SD CARD MISSING!";
        else if (st.sdAlert == SD_ALERT_WRITE_FAIL)              alertTxt = "ALERT: SD WRITE FAILED!";
        else if (st.sdAlert == SD_ALERT_FULL)                    alertTxt = "ALERT: SD CARD FULL (<2MB)!";
        else if (st.sdAlert == SD_ALERT_DROPS)                   alertTxt = "ALERT: RING / UART DROPS!";
        else if (st.loggingMode != LOG_OFF)                      alertTxt = st.sdActivePath;

        c.setTextDatum(TL_DATUM);
        c.setTextColor(hasAlert ? COL_BOOST_RED : p.bright);
        c.drawString(alertTxt, 18, cardY + 5, &g_font24);

        char statBuf[64];
        snprintf(statBuf, sizeof(statBuf), "I:%lu (%luK)  P:%lu (%luK)  DRP:%lu",
                 static_cast<unsigned long>(st.loggedIBus),
                 static_cast<unsigned long>(st.ibusBytes / 1024UL),
                 static_cast<unsigned long>(st.loggedPBus),
                 static_cast<unsigned long>(st.pbusBytes / 1024UL),
                 static_cast<unsigned long>(st.sdDrops));
        c.setTextColor(p.dim);
        c.drawString(statBuf, 18, cardY + 28, &fonts::Font2);
    }

    struct LogBtn { SdLoggingMode m; const char* title; const char* sub; };
    static const LogBtn kLogBtns[4] = {
        { LOG_OFF,  "OFF",    "BOOT DEFAULT" },
        { LOG_IBUS, "I-BUS",  "33.3K SWCAN" },
        { LOG_PBUS, "P-BUS",  "500K HSCAN" },
        { LOG_BOTH, "BOTH",   "HIGH LOAD NOTICE" }
    };

    const int gy0 = LOG_BTN_GY0;
    const int bw  = 226;
    const int bh  = logBtnHeight();
    for (int i = 0; i < 4; i++) {
        const int col = i % 2;
        const int row = i / 2;
        const int bx  = 8 + col * (bw + 12);
        const int by  = gy0 + row * (bh + LOG_BTN_GAP);
        if (!c.intersectsY(by, bh)) continue;
        const bool act = (st.loggingMode == kLogBtns[i].m);

        c.fillRoundRect(bx, by, bw, bh, 6, act ? p.primary : p.panel);
        c.drawRoundRect(bx, by, bw, bh, 6, act ? COL_WHITE : (i == 3 ? COL_AMBER : p.line));
        c.setTextDatum(MC_DATUM);
        c.setTextColor(act ? p.onPrimary : (i == 3 ? COL_AMBER : p.bright));
        c.drawString(kLogBtns[i].title, bx + bw / 2, by + bh / 2 - 8, &g_font24);
        c.setTextColor(act ? p.onPrimary : p.dim);
        c.drawString(kLogBtns[i].sub, bx + bw / 2, by + bh / 2 + 12, &fonts::Font0);
    }

    const int flY = logFlushBtnY();
    if (c.intersectsY(flY, 30)) {
        c.fillRoundRect(8, flY, 226, 30, 6, p.card);
        c.drawRoundRect(8, flY, 226, 30, 6, p.line);
        c.setTextDatum(MC_DATUM);
        c.setTextColor(p.primary);
        c.drawString("FLUSH SD NOW", 121, flY + 15, &g_font24);

        c.setTextDatum(MR_DATUM);
        c.setTextColor(p.dim);
        c.drawString("/logs/{I-bus,P-bus}/", ICM_LCD_WIDTH - 12, flY + 15, &fonts::Font2);
    }
}

int ptIdleOptStep() {
    return isSwipeNavActive(SCR_SPECIAL_PASSTHROUGH, false) ? 64 : PT_OPT_STEP;
}

int ptIdleOptH() {
    return isSwipeNavActive(SCR_SPECIAL_PASSTHROUGH, false) ? 54 : PT_OPT_H;
}

void drawPassthroughScreen(StripCanvas& c, const VehicleStateSnapshot& st) {
    const UiThemePalette& p = g_ui.pal;
    c.setTextSize(1.0f, 1.0f);

    if (st.ptMode == PT_OFF) {
        const int step = ptIdleOptStep();
        const int optH = ptIdleOptH();
        c.setTextDatum(TC_DATUM);
        c.setTextColor(p.bright);
        c.drawString("USB-C SLCAN / goCAN PASSTHROUGH", ICM_LCD_WIDTH / 2, UI_SUB_BODY_TOP + 5, &fonts::Font2);

        struct PtOpt { UsbPassthroughMode m; const char* title; const char* sub; };
        static const PtOpt kPts[3] = {
            { PT_PBUS, "P-BUS (500k)", "TrionicCANFlasher / goCAN / SavvyCAN" },
            { PT_IBUS, "I-BUS (33.3k)", "Body SWCAN / SavvyCAN / goCAN" },
            { PT_DUAL, "DUAL (P + I)", "Combined Lawicel SLCAN Bridge" }
        };
        for (int i = 0; i < 3; i++) {
            const int by = PT_OPT_Y0 + i * step;
            if (!c.intersectsY(by, optH)) continue;
            c.fillRoundRect(12, by, ICM_LCD_WIDTH - 24, optH, 6, p.card);
            c.drawRoundRect(12, by, ICM_LCD_WIDTH - 24, optH, 6, p.primary);
            c.setTextDatum(ML_DATUM);
            c.setTextColor(p.primary);
            c.drawString(kPts[i].title, 24, by + optH / 2 - 8, &g_font24);
            c.setTextColor(p.dim);
            c.drawString(kPts[i].sub, 24, by + optH / 2 + 12, &fonts::Font0);
        }

        c.setTextDatum(MC_DATUM);
        c.setTextColor(COL_AMBER);
        c.drawString("ENABLES FLASH-SAFE MODE (SD OFF, SID PAUSED)", ICM_LCD_WIDTH / 2, effectiveBodyBot(SCR_SPECIAL_PASSTHROUGH, false) - 14, &fonts::Font2);
        return;
    }

    // PASSTHROUGH ACTIVE VIEW (full-screen modal below subheader at UI_MODAL_TOP)
    if (c.intersectsY(UI_MODAL_TOP + 34, 30)) {
        const char* busName = (st.ptMode == PT_PBUS) ? "P-BUS 500k"
                            : ((st.ptMode == PT_IBUS) ? "I-BUS 33.3k" : "DUAL P+I");
        c.fillRoundRect(8, UI_MODAL_TOP + 34, 236, 30, 5, p.primary);
        c.setTextDatum(MC_DATUM);
        c.setTextColor(p.onPrimary);
        c.drawString("PASSTHROUGH ACTIVE", 126, UI_MODAL_TOP + 49, &g_font24);

        c.fillRoundRect(252, UI_MODAL_TOP + 34, 220, 30, 5, st.ptChannelOpen ? COL_EMERALD : COL_AMBER);
        c.setTextColor(COL_BLACK);
        char chBuf[28];
        snprintf(chBuf, sizeof(chBuf), "%s | %s", busName, st.ptChannelOpen ? "OPEN" : "WAIT 'O'");
        c.drawString(chBuf, 362, UI_MODAL_TOP + 49, &g_font24);
    }

    // 3 Live Counter Cards: PC TX, PC RX, UART DROPS (red if > 0)
    const int cy = UI_MODAL_TOP + 74;
    const int cw = 148;
    const int ch = 82;
    if (c.intersectsY(cy, ch)) {
        auto drawCtr = [&](int cx, const char* lbl, uint32_t val, bool errHighlight) {
            c.fillRoundRect(cx, cy, cw, ch, 6, errHighlight ? COL_BOOST_RED : p.card);
            c.drawRoundRect(cx, cy, cw, ch, 6, errHighlight ? COL_WHITE : p.line);
            c.setTextDatum(TC_DATUM);
            c.setTextColor(errHighlight ? COL_WHITE : p.dim);
            c.drawString(lbl, cx + cw / 2, cy + 8, &g_font24);
            char vStr[16];
            snprintf(vStr, sizeof(vStr), "%lu", static_cast<unsigned long>(val));
            c.setTextDatum(MC_DATUM);
            c.setTextColor(errHighlight ? COL_WHITE : p.bright);
            c.drawString(vStr, cx + cw / 2, cy + 54, &g_font30);
        };
        drawCtr(8,   "PC TX",    st.ptTxFrames, false);
        drawCtr(166, "PC RX",    st.ptRxFrames, false);
        drawCtr(324, "UART DRP", st.uartDrops, st.uartDrops > 0U);
    }

    c.setTextDatum(MC_DATUM);
    c.setTextColor(p.bright);
    c.drawString("FLASH-SAFE: SD OFF | SID PAUSED | OBD OFF", ICM_LCD_WIDTH / 2, cy + 102, &g_font24);

    // Large Exit Button
    const int exY = UI_BODY_BOT - 48;
    if (c.intersectsY(exY, 42)) {
        c.fillRoundRect(24, exY, ICM_LCD_WIDTH - 48, 42, 7, COL_RED);
        c.drawRoundRect(24, exY, ICM_LCD_WIDTH - 48, 42, 7, COL_WHITE);
        c.setTextColor(COL_WHITE);
        c.drawString("EXIT PASSTHROUGH", ICM_LCD_WIDTH / 2, exY + 21, &g_font30);
    }
}

void drawOverTempBanner(StripCanvas& c, const VehicleStateSnapshot& st) {
    (void)st;
    c.setTextSize(1.0f, 1.0f);
    c.fillRect(0, UI_MODAL_TOP, ICM_LCD_WIDTH, UI_MODAL_H, COL_BOOST_RED);
    c.drawRect(4, UI_MODAL_TOP + 4, ICM_LCD_WIDTH - 8, UI_MODAL_H - 8, COL_WHITE);

    c.setTextDatum(MC_DATUM);
    c.setTextColor(COL_WHITE);
    c.drawString("OVER-TEMP WARNING!", ICM_LCD_WIDTH / 2, UI_MODAL_TOP + 38, &g_font30);

    char tempLine[32];
    if (g_ui.overTempCoolantHot) {
        snprintf(tempLine, sizeof(tempLine), "%d°F", static_cast<int>(g_ui.overTempLastCltF));
    } else {
        snprintf(tempLine, sizeof(tempLine), "%d°F", static_cast<int>(g_ui.overTempLastIatF));
    }
    c.drawString(tempLine, ICM_LCD_WIDTH / 2, UI_MODAL_TOP + 96, &g_font46);

    const char* sub = g_ui.overTempCoolantHot
        ? "COOLANT >= 240F! MAKE A SAFE STOP"
        : "INTAKE AIR >= 165F! REDUCE LOAD";
    c.drawString(sub, ICM_LCD_WIDTH / 2, UI_MODAL_TOP + 156, &g_font24);

    c.fillRoundRect(70, UI_BODY_BOT - 58, ICM_LCD_WIDTH - 140, 46, 8, COL_BLACK);
    c.drawRoundRect(70, UI_BODY_BOT - 58, ICM_LCD_WIDTH - 140, 46, 8, COL_WHITE);
    c.setTextColor(COL_WHITE);
    c.drawString("TAP OR [6] TO ACK / MUTE", ICM_LCD_WIDTH / 2, UI_BODY_BOT - 35, &g_font24);
}

void drawPushStartScreen(StripCanvas& c, const VehicleStateSnapshot& st) {
    const UiThemePalette& p = g_ui.pal;
    const uint32_t nowMs = millis();

    const bool crankActiveC1 = (st.crankStatus & ICM_CRANK_ST_ACTIVE) != 0U;
    const bool cooldownC1    = (st.crankStatus & ICM_CRANK_ST_COOLDOWN) != 0U;
    const bool immoReady     = (st.crankStatus & ICM_CRANK_ST_IMMO_RDY) != 0U;
    const bool seen110       = (st.crankStatus & ICM_CRANK_ST_SEEN_110) != 0U;
    const bool localCooldown = (g_ui.launchCooldownUntilMs != 0U) &&
                               (static_cast<int32_t>(nowMs - g_ui.launchCooldownUntilMs) < 0);
    const bool inCooldown    = cooldownC1 || localCooldown;
    const bool holding       = g_ui.launchHolding || crankActiveC1;

    // Interlock & telemetry pill strip above main Launch button
    if (c.intersectsY(UI_MODAL_TOP, 32)) {
        c.fillRect(0, UI_MODAL_TOP, ICM_LCD_WIDTH, 32, p.panel);
        c.drawFastHLine(0, UI_MODAL_TOP + 31, ICM_LCD_WIDTH, p.line);

        auto drawPill = [&](int px, int pw, const char* txt, uint32_t fill, uint32_t bd, uint32_t fg) {
            c.fillRoundRect(px, UI_MODAL_TOP + 5, pw, 22, 4, fill);
            c.drawRoundRect(px, UI_MODAL_TOP + 5, pw, 22, 4, bd);
            c.setTextDatum(MC_DATUM);
            c.setTextColor(fg);
            c.drawString(txt, px + pw / 2, UI_MODAL_TOP + 16, &fonts::Font2);
        };

        drawPill(10, 82, "KEY: ON", p.card, p.primary, p.primary);
        char rpmBuf[20];
        snprintf(rpmBuf, sizeof(rpmBuf), "RPM: %u", static_cast<unsigned>(st.rpm));
        drawPill(98, 108, rpmBuf, seen110 ? p.card : COL_SLATE_BG,
                 seen110 ? p.line : COL_AMBER, seen110 ? p.bright : COL_AMBER);
        drawPill(212, 128, immoReady ? "IMMO: READY" : "IMMO: WAIT",
                 p.card, immoReady ? p.primary : p.dim, immoReady ? p.primary : p.dim);
        char batBuf[16];
        if (st.batteryMv > 0U) {
            snprintf(batBuf, sizeof(batBuf), "%.1f V", static_cast<float>(st.batteryMv) / 1000.0f);
        } else {
            snprintf(batBuf, sizeof(batBuf), "--.- V");
        }
        drawPill(346, 124, batBuf, p.card, p.line, p.bright);
    }

    // Big full-screen ICM2-themed LAUNCH / START touch button
    if (c.intersectsY(LAUNCH_BTN_Y, LAUNCH_BTN_H)) {
        uint32_t btnFill   = p.card;
        uint32_t btnBorder = p.primary;
        uint32_t btnTitle  = p.primary;
        uint32_t btnSub    = p.bright;
        const char* mainTxt = "LAUNCH / START";
        char subTxt[40] = "PRESS & HOLD TO CRANK ENGINE";

        if (holding) {
            btnFill   = p.primary;
            btnBorder = COL_WHITE;
            btnTitle  = p.onPrimary;
            btnSub    = p.onPrimary;
            mainTxt   = "CRANKING...";
            const uint32_t elapsed = (g_ui.launchHoldStartMs != 0U) ? (nowMs - g_ui.launchHoldStartMs) : 0UL;
            const float remSec = max(0.0f, static_cast<float>(PUSH_START_MAX_CRANK_MS - min<uint32_t>(PUSH_START_MAX_CRANK_MS, elapsed)) / 1000.0f);
            snprintf(subTxt, sizeof(subTxt), "RELEASE TO STOP  |  %.1fs LIMIT", remSec);
        } else if (inCooldown) {
            btnFill   = COL_SLATE_BG;
            btnBorder = COL_AMBER;
            btnTitle  = COL_AMBER;
            btnSub    = COL_WHITE;
            mainTxt   = "COOLDOWN";
            const uint32_t remMs = localCooldown ? (g_ui.launchCooldownUntilMs - nowMs) : 1000UL;
            snprintf(subTxt, sizeof(subTxt), "WAIT %.1fs BEFORE RE-CRANK",
                     static_cast<float>(remMs) / 1000.0f);
        }

        c.fillRoundRect(LAUNCH_BTN_X, LAUNCH_BTN_Y, LAUNCH_BTN_W, LAUNCH_BTN_H, 12, btnFill);
        c.drawRoundRect(LAUNCH_BTN_X, LAUNCH_BTN_Y, LAUNCH_BTN_W, LAUNCH_BTN_H, 12, btnBorder);
        c.drawRoundRect(LAUNCH_BTN_X + 3, LAUNCH_BTN_Y + 3, LAUNCH_BTN_W - 6, LAUNCH_BTN_H - 6, 10, btnBorder);

        c.setTextSize(1.0f, 1.0f);
        c.setTextDatum(MC_DATUM);
        c.setTextColor(btnTitle);
        c.drawString(mainTxt, LAUNCH_BTN_X + LAUNCH_BTN_W / 2, LAUNCH_BTN_Y + 62, &g_font30);
        c.setTextColor(btnSub);
        c.drawString(subTxt, LAUNCH_BTN_X + LAUNCH_BTN_W / 2, LAUNCH_BTN_Y + 110, &g_font24);

        if (holding) {
            const uint32_t elapsed = (g_ui.launchHoldStartMs != 0U) ? (nowMs - g_ui.launchHoldStartMs) : 0UL;
            const int barX = LAUNCH_BTN_X + 24;
            const int barY = LAUNCH_BTN_Y + LAUNCH_BTN_H - 22;
            const int barW = LAUNCH_BTN_W - 48;
            const int fillW = static_cast<int>((min<uint32_t>(PUSH_START_MAX_CRANK_MS, elapsed) * static_cast<uint32_t>(barW)) / PUSH_START_MAX_CRANK_MS);
            c.fillRoundRect(barX, barY, barW, 10, 4, p.bg);
            if (fillW > 0) {
                c.fillRoundRect(barX, barY, fillW, 10, 4, COL_WHITE);
            }
        }
    }

    // Bottom dismiss footer
    if (c.intersectsY(UI_BODY_BOT, UI_FOOT_H)) {
        c.fillRect(0, UI_BODY_BOT, ICM_LCD_WIDTH, UI_FOOT_H, p.panel);
        c.drawFastHLine(0, UI_BODY_BOT, ICM_LCD_WIDTH, p.line);
        c.setTextDatum(ML_DATUM);
        c.setTextColor(p.primary);
        c.drawString("< DISMISS [6]", 10, UI_BODY_BOT + UI_FOOT_H / 2, &fonts::Font2);
        c.setTextDatum(MR_DATUM);
        c.setTextColor(p.dim);
        c.drawString("CUTS > 300 RPM | 4.0S MAX", ICM_LCD_WIDTH - 10, UI_BODY_BOT + UI_FOOT_H / 2, &fonts::Font2);
    }
}

void drawTech2ConfirmModal(StripCanvas& c, uint32_t nowMs) {
    const UiThemePalette& p = g_ui.pal;
    c.fillRect(0, UI_TOP, ICM_LCD_WIDTH, ICM_LCD_HEIGHT - UI_TOP, COL_OEM_WELL);

    if (c.intersectsY(T2_MODAL_Y, T2_MODAL_H)) {
        c.fillRoundRect(T2_MODAL_X, T2_MODAL_Y, T2_MODAL_W, T2_MODAL_H, 10, p.card);
        c.drawRoundRect(T2_MODAL_X, T2_MODAL_Y, T2_MODAL_W, T2_MODAL_H, 10,
                        g_ui.tech2Rebooting ? COL_AMBER : p.primary);
        c.drawRoundRect(T2_MODAL_X + 2, T2_MODAL_Y + 2, T2_MODAL_W - 4, T2_MODAL_H - 4, 8, p.line);

        c.setTextSize(1.0f, 1.0f);
        c.setTextDatum(MC_DATUM);

        if (!g_ui.tech2Rebooting) {
            c.setTextColor(p.primary);
            c.drawString("LAUNCH ESP32 TECH 2?", T2_MODAL_X + T2_MODAL_W / 2, T2_MODAL_Y + 30, &g_font30);
            c.drawFastHLine(T2_MODAL_X + 16, T2_MODAL_Y + 54, T2_MODAL_W - 32, p.line);

            c.setTextColor(p.bright);
            c.drawString("Restarts S3 into dedicated Tech 2 Mode", T2_MODAL_X + T2_MODAL_W / 2, T2_MODAL_Y + 80, &g_font24);
            c.setTextColor(p.dim);
            c.drawString("SD: /tech2/eprom.bin + Saab 148.bin", T2_MODAL_X + T2_MODAL_W / 2, T2_MODAL_Y + 112, &fonts::Font2);
            c.setTextColor(COL_EMERALD);
            c.drawString("Dual-C6 P-Bus & I-Bus CANdi Modems Active", T2_MODAL_X + T2_MODAL_W / 2, T2_MODAL_Y + 134, &fonts::Font2);

            const bool clearHi  = isClearHighlightActive(nowMs);
            const bool selectHi = isSelectHighlightActive(nowMs);

            drawOemSculptedButton(c, T2_MODAL_CANCEL_X, T2_MODAL_BTN_Y, T2_MODAL_BTN_W, T2_MODAL_BTN_H, 8,
                                  clearHi ? p.primary : COL_OEM_CHARCOAL,
                                  clearHi ? COL_WHITE : p.line, clearHi, clearHi);
            c.setTextColor(clearHi ? p.onPrimary : p.bright);
            c.drawString("CANCEL", T2_MODAL_CANCEL_X + T2_MODAL_BTN_W / 2, T2_MODAL_BTN_Y + T2_MODAL_BTN_H / 2, &g_font24);

            drawOemSculptedButton(c, T2_MODAL_OK_X, T2_MODAL_BTN_Y, T2_MODAL_BTN_W, T2_MODAL_BTN_H, 8,
                                  selectHi ? COL_WHITE : p.primary,
                                  COL_WHITE, selectHi, true);
            c.setTextColor(selectHi ? COL_BLACK : p.onPrimary);
            c.drawString("RESTART", T2_MODAL_OK_X + T2_MODAL_BTN_W / 2, T2_MODAL_BTN_Y + T2_MODAL_BTN_H / 2, &g_font24);
        } else {
            c.setTextColor(COL_AMBER);
            c.drawString("RESTARTING INTO TECH 2 MODE...", T2_MODAL_X + T2_MODAL_W / 2, T2_MODAL_Y + 38, &g_font24);
            c.drawFastHLine(T2_MODAL_X + 16, T2_MODAL_Y + 64, T2_MODAL_W - 32, p.line);

            c.setTextColor(COL_WHITE);
            c.drawString("Saving NVS & flushing SD card...", T2_MODAL_X + T2_MODAL_W / 2, T2_MODAL_Y + 100, &g_font24);
            c.setTextColor(p.dim);
            c.drawString("Booting 68332 + CANdi 68331 Emulator", T2_MODAL_X + T2_MODAL_W / 2, T2_MODAL_Y + 134, &fonts::Font2);

            const uint32_t rem     = (g_ui.tech2RebootAtMs > nowMs) ? (g_ui.tech2RebootAtMs - nowMs) : 0UL;
            const uint32_t elapsed = (850UL > rem) ? (850UL - rem) : 850UL;
            const int barX         = T2_MODAL_X + 28;
            const int barY         = T2_MODAL_Y + 174;
            const int barW         = T2_MODAL_W - 56;
            const int fillW        = static_cast<int>((elapsed * static_cast<uint32_t>(barW)) / 850UL);
            c.fillRoundRect(barX, barY, barW, 18, 5, p.bg);
            c.drawRoundRect(barX, barY, barW, 18, 5, p.line);
            if (fillW > 2) {
                c.fillRoundRect(barX + 1, barY + 1, fillW - 2, 16, 4, COL_AMBER);
            }
        }
    }
}

struct StripRenderCtx {
    const VehicleStateSnapshot* st;
    ScreenId                    scr;
    bool                        overTempBanner;
    bool                        launchOverlay;
    bool                        tech2Modal;
    int                         rowCount;
};

void renderStripCallback(LGFX_Sprite& sp, int16_t stripY, int16_t stripH, void* rawCtx) {
    const StripRenderCtx* rctx = static_cast<const StripRenderCtx*>(rawCtx);
    const VehicleStateSnapshot& st = *rctx->st;
    const ScreenId scr = rctx->scr;
    StripCanvas c(sp, stripY, stripH);

    if (rctx->overTempBanner) {
        if (c.intersectsY(UI_MODAL_TOP, UI_MODAL_H)) {
            drawOverTempBanner(c, st);
        }
        if (c.intersectsY(UI_BODY_BOT, UI_FOOT_H)) {
            c.fillRect(0, UI_BODY_BOT, ICM_LCD_WIDTH, UI_FOOT_H, g_ui.pal.bg);
            drawFooterBar(c, scr, st);
        }
        return;
    }

    if (rctx->tech2Modal) {
        if (c.intersectsY(UI_TOP, ICM_LCD_HEIGHT - UI_TOP)) {
            drawTech2ConfirmModal(c, millis());
        }
        return;
    }

    if (flasherUiModalActive()) {
        flasherUiDrawConfirmModal(c, st, millis());
        return;
    }

    if (rctx->launchOverlay) {
        if (c.intersectsY(UI_MODAL_TOP, ICM_LCD_HEIGHT - UI_MODAL_TOP)) {
            c.fillRect(0, UI_MODAL_TOP + 32, ICM_LCD_WIDTH, UI_MODAL_H - 32, g_ui.pal.bg);
            drawPushStartScreen(c, st);
        }
        return;
    }

    const bool ptOverride = (scr == SCR_SPECIAL_PASSTHROUGH && st.ptMode != PT_OFF);
    if (!ptOverride) {
        if (c.intersectsY(UI_CONTENT_TOP, ICM_LCD_HEIGHT - UI_CONTENT_TOP)) {
            if (scr != SCR_HOME) {
                if (c.intersectsY(UI_CONTENT_TOP, UI_SUB_H)) {
                    drawSubHeader(c, scr, st);
                }
                c.fillRect(0, UI_SUB_BODY_TOP, ICM_LCD_WIDTH, ICM_LCD_HEIGHT - UI_SUB_BODY_TOP, g_ui.pal.bg);
            } else {
                c.fillRect(0, UI_CONTENT_TOP, ICM_LCD_WIDTH, ICM_LCD_HEIGHT - UI_CONTENT_TOP, g_ui.pal.bg);
            }
        }
    } else if (c.intersectsY(UI_MODAL_TOP, ICM_LCD_HEIGHT - UI_MODAL_TOP)) {
        if (c.intersectsY(UI_MODAL_TOP, UI_SUB_H)) {
            drawSubHeader(c, scr, st);
        }
        c.fillRect(0, UI_MODAL_TOP + UI_SUB_H, ICM_LCD_WIDTH, ICM_LCD_HEIGHT - (UI_MODAL_TOP + UI_SUB_H), g_ui.pal.bg);
    }

    if (c.intersectsY(UI_MODAL_TOP, ICM_LCD_HEIGHT - UI_MODAL_TOP)) {
        if (scr == SCR_HOME) {
            drawHomeScreen(c, st, s_cachedRows, rctx->rowCount);
        } else if (scr == SCR_DASH_CTRL) {
            drawDashControlsScreen(c, st);
        } else if (scr == SCR_WIN_CTRL) {
            drawWindowControlsScreen(c, st);
        } else if (scr == SCR_EXTRA_THEME) {
            drawExtraThemeScreen(c);
        } else if (scr == SCR_SET_DATETIME) {
            drawDateTimeScreen(c, st);
        } else if (scr == SCR_GOCAN_DTC) {
            drawGoCanDtcScreen(c, st);
        } else if (scr == SCR_SPECIAL_LOGGING) {
            drawLoggingScreen(c, st);
        } else if (scr == SCR_SPECIAL_PASSTHROUGH) {
            drawPassthroughScreen(c, st);
        } else if (scr == SCR_SECURITY_ACCESS) {
            drawSecurityAccessScreen(c, st);
        } else if (scr == SCR_FLASHER_DETAIL) {
            flasherUiDrawDetail(c, st);
        } else if (scr == SCR_FLASHER_PROGRESS) {
            flasherUiDrawProgress(c, st);
        } else if (scr == SCR_USB_SD_DRIVE) {
            UsbSdUiDrawArgs args{
                &c.rawSprite(),
                c.stripY(),
                c.stripH(),
                static_cast<int16_t>(UI_SUB_BODY_TOP),
                static_cast<int16_t>(UI_BODY_BOT),
                &g_ui.pal,
                &g_font24,
                &g_font30
            };
            usbSdAppDrawScreen(args, millis());
            c.resyncAfterDirectSpriteDraw();
        } else {
            drawScrollableList(c, scr, s_cachedRows, rctx->rowCount);
            if (scr == SCR_FLASHER_BROWSER) {
                flasherUiDrawBrowserOverlay(c, rctx->rowCount);
            }
        }
    }

    if (!ptOverride && c.intersectsY(UI_ERR_TOAST_Y, UI_ERR_TOAST_H)) {
        drawTopErrorToastOverlay(c, st);
    }

    if (c.intersectsY(UI_BODY_BOT, UI_FOOT_H)) {
        drawFooterBar(c, scr, st);
    }

    if (!rctx->overTempBanner && isSwipeNavActive(scr, ptOverride)) {
        drawSwipeEdgeOverlays(c, scr, st, millis());
    }
}

struct SidDockSig {
    bool     valid        = false;
    bool     errToastShow = false;
    bool     errBadgeRed  = false;
    uint32_t errToastSeq  = 0U;
    uint32_t themeSeq     = 0U;
};

struct FooterSig {
    bool     valid          = false;
    ScreenId scr            = SCR_HOME;
    bool     hasBack        = false;
    bool     ptActive       = false;
    bool     launchOverlay  = false;
    bool     overTempBanner = false;
    bool     clearHi        = false;
    bool     selectHi       = false;
    bool     leftBlink      = false;
    bool     rightBlink     = false;
    bool     rightHoldAnim  = false;
    uint16_t rightHoldStep  = 0U;
    bool     rightPulse     = false;
    uint8_t  pbusVis        = 0xFFU;
    uint8_t  ibusVis        = 0xFFU;
    uint8_t  loggingMode    = 0;
    uint8_t  sdAlert        = 0;
    bool     otActive       = false;
    bool     otCoolant      = false;
    int16_t  otTempF        = 0;
    bool     toastActive    = false;
    char     toast[32]{};
    uint8_t  rtcMonth       = 0;
    uint8_t  rtcDay         = 0;
    int8_t   rtcHour        = -1;
    int8_t   rtcMin         = -1;
    bool     clock24h       = false;
    bool     errBadgeActive = false;
    bool     errBadgeRed    = false;
    bool     swipeNav       = false;
    uint8_t  navTouchCol    = 0U;
    uint32_t themeSeq       = 0;
};

struct HomeWidgetsSig {
    bool     valid    = false;
    uint8_t  card     = 0xFFU;
    uint32_t hash     = 0U;
    uint32_t themeSeq = 0U;
};

SidDockSig     s_sidDockSig{};
FooterSig      s_footerSig{};
HomeWidgetsSig s_homeSig{};
uint32_t       s_prevEdgeOverlaySig = 0U;
ScreenId       s_cachedScreen     = SCR_SYS_INFO;
int            s_cachedRowCount   = 0;
int            s_prevSelectedIdx  = -1;
int            s_prevScrollY      = 0;
uint32_t       s_lastRowsPollMs   = 0U;
bool           s_prevOtBanner     = false;
bool           s_prevLaunchOv     = false;
bool           s_prevTech2Modal   = false;
uint32_t       s_prevTech2Hash    = 0U;
int16_t        s_prevOtCltF       = -999;
int16_t        s_prevOtIatF       = -999;
bool           s_prevOtCoolant    = false;
uint32_t       s_prevLaunchHash   = 0U;
uint32_t       s_prevDtLiveHash   = 0U;
uint32_t       s_prevDtEditHash   = 0U;
uint32_t       s_prevDashSubHash  = 0U;
uint32_t       s_prevDashBodyHash = 0U;
uint32_t       s_prevWinBodyHash  = 0U;
uint32_t       s_prevLogCardHash  = 0U;
uint8_t        s_prevLogMode      = 0xFFU;
uint8_t        s_prevPtMode       = 0xFFU;
uint32_t       s_prevPtCtrHash    = 0U;
uint32_t       s_prevUsbSdHash    = 0U;
uint32_t       s_prevDtcRibHash   = 0U;
uint32_t       s_prevDtcBarHash   = 0U;
int            s_prevDtcSelIdx    = -1;
int            s_prevDtcScrollY   = 0;
size_t         s_prevDtcCount     = 0U;

uint32_t fnvHash(uint32_t h, uint32_t v) {
    h ^= v;
    h *= 16777619UL;
    return h;
}

uint32_t fnvHashStr(uint32_t h, const char* s) {
    while (*s) {
        h ^= static_cast<uint8_t>(*s++);
        h *= 16777619UL;
    }
    return h;
}

// espTECH32 > FLASHER screens (UI fragment: shares this anonymous namespace;
// hooks are declared earlier via flasher/flasher_ui.h)
#include "flasher/flasher_ui.cpp"

bool isMenuScreen(ScreenId scr) {
    return scr != SCR_DASH_CTRL &&
           scr != SCR_WIN_CTRL &&
           scr != SCR_EXTRA_THEME &&
           scr != SCR_SET_DATETIME &&
           scr != SCR_GOCAN_DTC &&
           scr != SCR_SPECIAL_LOGGING &&
           scr != SCR_SPECIAL_PASSTHROUGH &&
           scr != SCR_FLASHER_DETAIL &&
           scr != SCR_FLASHER_PROGRESS &&
           scr != SCR_USB_SD_DRIVE &&
           scr != SCR_SECURITY_ACCESS;   // SCR_GAMES is a normal menu list
}

bool isLiveTelemetryMenu(ScreenId scr) {
    return scr == SCR_HOME || scr == SCR_TRIP || scr == SCR_OBUS_INFO ||
           scr == SCR_VEHICLE || scr == SCR_SET_SYSTEM ||
           scr == SCR_SET_EXTRA || scr == SCR_EXTRA_ICM2_OBUS || scr == SCR_EXTRA_SPECIAL;
}

void markRowDirty(ScreenId scr, int rowIdx, int curScrollY) {
    if (rowIdx < 0 || rowIdx >= s_cachedRowCount) return;
    const int rowH     = rowHeightForScreen(scr);
    const int listTopY = listStartY(scr);
    const int ry       = listTopY + rowIdx * rowH - curScrollY;
    const int y0       = max(listTopY, ry);
    const int y1       = min(ICM_LCD_HEIGHT, ry + rowH);
    if (y1 > y0) {
        markDirtyYRange(y0, y1);
    }
}

void updateUiDirtyState(const VehicleStateSnapshot& st, uint32_t nowMs, bool overTempBanner) {
    const ScreenId scr = curFrame().screen;

    // 1. Auto-hiding fault-first P / I bus status tracking
    const bool pOnline = st.c1LinkOk && st.pbusOk;
    if (!pOnline) {
        g_ui.pbusOnlineSinceMs = 0U;
        g_ui.pbusVisMode       = 0U;
    } else {
        if (g_ui.pbusOnlineSinceMs == 0U) {
            g_ui.pbusOnlineSinceMs = (nowMs != 0U) ? nowMs : 1U;
        }
        g_ui.pbusVisMode = ((nowMs - g_ui.pbusOnlineSinceMs) < 5000UL) ? 1U : 2U;
    }

    const bool iOnline = st.c2LinkOk && st.ibusOk;
    if (!iOnline) {
        g_ui.ibusOnlineSinceMs = 0U;
        g_ui.ibusVisMode       = 0U;
    } else {
        if (g_ui.ibusOnlineSinceMs == 0U) {
            g_ui.ibusOnlineSinceMs = (nowMs != 0U) ? nowMs : 1U;
        }
        g_ui.ibusVisMode = ((nowMs - g_ui.ibusOnlineSinceMs) < 5000UL) ? 1U : 2U;
    }

    const bool otActive    = (g_ui.overTempCoolantHot || g_ui.overTempIatHot) &&
                             ((g_ui.dispGuardFlags & ICM_DISP_OVERTEMP_GUARD) != 0U);
    const bool toastActive = (nowMs < g_ui.toastUntilMs) && (g_ui.toast[0] != '\0');
    const int16_t otTempF  = g_ui.overTempCoolantHot ? g_ui.overTempLastCltF : g_ui.overTempLastIatF;
    ErrUiState errSt{};
    getErrorUiState(nowMs, errSt);
    const bool errToastShow = errSt.toastActive && !otActive && (st.ptMode == PT_OFF);

    // 2. Top Error Toast Overlay diff (Strip 0 = 28 px)
    const bool clearHi  = isClearHighlightActive(nowMs);
    const bool selectHi = isSelectHighlightActive(nowMs);
    const bool tech2Modal = g_ui.tech2ConfirmOpen || g_ui.tech2Rebooting;
    const bool topStripVisible = !overTempBanner && !g_ui.launchOverlayActive && !tech2Modal &&
                                 !(scr == SCR_SPECIAL_PASSTHROUGH && st.ptMode != PT_OFF);
    if (topStripVisible) {
        if (!s_sidDockSig.valid ||
            s_sidDockSig.errToastShow != errToastShow ||
            (errToastShow && (s_sidDockSig.errToastSeq != errSt.toastSeq || s_sidDockSig.errBadgeRed != errSt.badgeRed)) ||
            s_sidDockSig.themeSeq     != g_ui.themeSeq) {
            s_sidDockSig.valid        = true;
            s_sidDockSig.errToastShow = errToastShow;
            s_sidDockSig.errBadgeRed  = errSt.badgeRed;
            s_sidDockSig.errToastSeq  = errSt.toastSeq;
            s_sidDockSig.themeSeq     = g_ui.themeSeq;
            markDirtySidDock();
        }
    }

    // 3. Footer Dock diff ([ < ] [ Conditional Center Pills ] [ > ])
    const bool hasBack  = (g_ui.depth > 1U) && !flasherUiBackLocked(scr);
    const bool ptActive = (st.ptMode != PT_OFF);
    const bool leftBlink  = (st.statusBits & ICM_TEL_LEFT_BLINK) != 0U;
    const bool rightBlink = (st.statusBits & ICM_TEL_RIGHT_BLINK) != 0U;
    const uint32_t rHeldMs   = g_ui.rightNavHolding ? (nowMs - g_ui.rightNavHoldStartMs) : 0UL;
    const bool rightHoldAnim = g_ui.rightNavHolding && !g_ui.rightNavClearFired &&
                               (rHeldMs >= NAV_RIGHT_TAP_MAX_MS);
    const uint16_t rightHoldStep = rightHoldAnim
                                       ? static_cast<uint16_t>((rHeldMs - NAV_RIGHT_TAP_MAX_MS) / 25UL)
                                       : 0U;
    const bool rightPulse = (g_ui.rightNavPulseUntilMs != 0U) &&
                            (static_cast<int32_t>(nowMs - g_ui.rightNavPulseUntilMs) < 0);
    const bool swipeNavNow = !overTempBanner && isSwipeNavActive(scr, ptActive);
    if (!s_footerSig.valid ||
        s_footerSig.scr            != scr ||
        s_footerSig.hasBack        != hasBack ||
        s_footerSig.ptActive       != ptActive ||
        s_footerSig.launchOverlay  != g_ui.launchOverlayActive ||
        s_footerSig.overTempBanner != overTempBanner ||
        s_footerSig.swipeNav       != swipeNavNow ||
        s_footerSig.navTouchCol    != g_ui.navTouchColorIdx ||
        s_footerSig.clearHi        != clearHi ||
        s_footerSig.selectHi       != selectHi ||
        s_footerSig.leftBlink      != leftBlink ||
        s_footerSig.rightBlink     != rightBlink ||
        s_footerSig.rightHoldAnim  != rightHoldAnim ||
        s_footerSig.rightHoldStep  != rightHoldStep ||
        s_footerSig.rightPulse     != rightPulse ||
        s_footerSig.pbusVis        != g_ui.pbusVisMode ||
        s_footerSig.ibusVis        != g_ui.ibusVisMode ||
        s_footerSig.loggingMode    != static_cast<uint8_t>(st.loggingMode) ||
        s_footerSig.sdAlert        != static_cast<uint8_t>(st.sdAlert) ||
        s_footerSig.otActive       != otActive ||
        s_footerSig.otCoolant      != g_ui.overTempCoolantHot ||
        s_footerSig.otTempF        != otTempF ||
        s_footerSig.toastActive    != toastActive ||
        (toastActive && strcmp(s_footerSig.toast, g_ui.toast) != 0) ||
        (!toastActive && !otActive && (s_footerSig.rtcMonth != st.rtcMonth || s_footerSig.rtcDay != st.rtcDay ||
                                       s_footerSig.rtcHour != st.rtcHour || s_footerSig.rtcMin != st.rtcMin ||
                                       s_footerSig.clock24h != g_ui.clock24h)) ||
        s_footerSig.errBadgeActive != errSt.badgeActive ||
        s_footerSig.errBadgeRed    != errSt.badgeRed ||
        s_footerSig.themeSeq       != g_ui.themeSeq) {
        s_footerSig.valid          = true;
        s_footerSig.scr            = scr;
        s_footerSig.hasBack        = hasBack;
        s_footerSig.ptActive       = ptActive;
        s_footerSig.launchOverlay  = g_ui.launchOverlayActive;
        s_footerSig.overTempBanner = overTempBanner;
        s_footerSig.swipeNav       = swipeNavNow;
        s_footerSig.navTouchCol    = g_ui.navTouchColorIdx;
        s_footerSig.clearHi        = clearHi;
        s_footerSig.selectHi       = selectHi;
        s_footerSig.leftBlink      = leftBlink;
        s_footerSig.rightBlink     = rightBlink;
        s_footerSig.rightHoldAnim  = rightHoldAnim;
        s_footerSig.rightHoldStep  = rightHoldStep;
        s_footerSig.rightPulse     = rightPulse;
        s_footerSig.pbusVis        = g_ui.pbusVisMode;
        s_footerSig.ibusVis        = g_ui.ibusVisMode;
        s_footerSig.loggingMode    = static_cast<uint8_t>(st.loggingMode);
        s_footerSig.sdAlert        = static_cast<uint8_t>(st.sdAlert);
        s_footerSig.otActive       = otActive;
        s_footerSig.otCoolant      = g_ui.overTempCoolantHot;
        s_footerSig.otTempF        = otTempF;
        s_footerSig.toastActive    = toastActive;
        strncpy(s_footerSig.toast, g_ui.toast, sizeof(s_footerSig.toast) - 1U);
        s_footerSig.toast[sizeof(s_footerSig.toast) - 1U] = '\0';
        s_footerSig.rtcMonth       = st.rtcMonth;
        s_footerSig.rtcDay         = st.rtcDay;
        s_footerSig.rtcHour        = st.rtcHour;
        s_footerSig.rtcMin         = st.rtcMin;
        s_footerSig.clock24h       = g_ui.clock24h;
        s_footerSig.errBadgeActive = errSt.badgeActive;
        s_footerSig.errBadgeRed    = errSt.badgeRed;
        s_footerSig.themeSeq       = g_ui.themeSeq;
        markDirtyFooter();
    }

    // 3b. Full-height swipe-edge glow / blinker / 3s SID-clear edge indicator diff
    {
        uint32_t edgeSig = 2166136261UL;
        const bool edgeActive = !overTempBanner && !tech2Modal && !g_ui.launchOverlayActive &&
                                !flasherUiModalActive() && isSwipeNavActive(scr, scr == SCR_SPECIAL_PASSTHROUGH && ptActive);
        edgeSig = fnvHash(edgeSig, edgeActive ? 1U : 0U);
        if (edgeActive) {
            const uint32_t rEdgeMs     = g_ui.rightEdgeHolding ? (nowMs - g_ui.rightEdgeHoldStartMs) : 0UL;
            const bool rEdgeAnim       = g_ui.rightEdgeHolding && !g_ui.rightEdgeClearFired && (rEdgeMs >= NAV_RIGHT_TAP_MAX_MS);
            const bool rEdgePulse      = (g_ui.rightEdgePulseUntilMs != 0U) && (static_cast<int32_t>(nowMs - g_ui.rightEdgePulseUntilMs) < 0);
            const uint32_t lGlowStep   = (g_ui.leftEdgeGlowUntilMs != 0U && static_cast<int32_t>(nowMs - g_ui.leftEdgeGlowUntilMs) < 0)
                                             ? ((g_ui.leftEdgeGlowUntilMs - nowMs) / 16UL + 1U) : 0U;
            const uint32_t rGlowStep   = (g_ui.rightEdgeGlowUntilMs != 0U && static_cast<int32_t>(nowMs - g_ui.rightEdgeGlowUntilMs) < 0)
                                             ? ((g_ui.rightEdgeGlowUntilMs - nowMs) / 16UL + 1U) : 0U;
            edgeSig = fnvHash(edgeSig, leftBlink ? 1U : 0U);
            edgeSig = fnvHash(edgeSig, rightBlink ? 1U : 0U);
            edgeSig = fnvHash(edgeSig, lGlowStep);
            edgeSig = fnvHash(edgeSig, rGlowStep);
            edgeSig = fnvHash(edgeSig, rEdgeAnim ? ((rEdgeMs - NAV_RIGHT_TAP_MAX_MS) / 25UL + 1U) : 0U);
            edgeSig = fnvHash(edgeSig, rEdgePulse ? 1U : 0U);
            edgeSig = fnvHash(edgeSig, static_cast<uint32_t>(lroundf(computeEdgeGlowDimScale(st) * 32.0f)));
            edgeSig = fnvHash(edgeSig, g_ui.navTouchColorIdx);
            edgeSig = fnvHash(edgeSig, g_ui.themeSeq);
        }
        if (edgeSig != s_prevEdgeOverlaySig) {
            s_prevEdgeOverlaySig = edgeSig;
            markDirtyYRange(UI_CONTENT_TOP, ICM_LCD_HEIGHT);
        }
    }

    if (tech2Modal != s_prevTech2Modal) {
        s_prevTech2Modal = tech2Modal;
        s_prevTech2Hash  = 0U;
        g_ui.rowsNeedCheck = true;
        markDirtyAll();
    }

    if (tech2Modal) {
        uint32_t h = 2166136261UL;
        h = fnvHash(h, g_ui.tech2Rebooting ? 1U : 0U);
        h = fnvHash(h, clearHi ? 1U : 0U);
        h = fnvHash(h, selectHi ? 1U : 0U);
        h = fnvHash(h, g_ui.themeSeq);
        if (g_ui.tech2Rebooting) {
            h = fnvHash(h, (nowMs / 40UL) & 0xFFU);
        }
        if (h != s_prevTech2Hash) {
            s_prevTech2Hash = h;
            markDirtyAll();
        }
        return;
    }

    // 3. Overlay transitions & live diffs
    if (overTempBanner != s_prevOtBanner || g_ui.launchOverlayActive != s_prevLaunchOv) {
        s_prevOtBanner = overTempBanner;
        s_prevLaunchOv = g_ui.launchOverlayActive;
        g_ui.rowsNeedCheck = true;
        markDirtyAll();
    }

    if (overTempBanner) {
        if (s_prevOtCoolant != g_ui.overTempCoolantHot ||
            (g_ui.overTempCoolantHot && s_prevOtCltF != g_ui.overTempLastCltF) ||
            (!g_ui.overTempCoolantHot && s_prevOtIatF != g_ui.overTempLastIatF)) {
            s_prevOtCoolant = g_ui.overTempCoolantHot;
            s_prevOtCltF    = g_ui.overTempLastCltF;
            s_prevOtIatF    = g_ui.overTempLastIatF;
            markDirtyBody();
        }
        return;
    }

    if (g_ui.launchOverlayActive) {
        const bool holding    = g_ui.launchHolding || ((st.crankStatus & ICM_CRANK_ST_ACTIVE) != 0U);
        const bool localCd    = (g_ui.launchCooldownUntilMs != 0U) &&
                                (static_cast<int32_t>(nowMs - g_ui.launchCooldownUntilMs) < 0);
        const bool inCooldown = ((st.crankStatus & ICM_CRANK_ST_COOLDOWN) != 0U) || localCd;
        const uint32_t elapsed = holding && (g_ui.launchHoldStartMs != 0U) ? (nowMs - g_ui.launchHoldStartMs) : 0UL;
        const uint32_t barW    = static_cast<uint32_t>(LAUNCH_BTN_W - 48);
        const uint32_t fillW   = holding ? ((min<uint32_t>(PUSH_START_MAX_CRANK_MS, elapsed) * barW) / PUSH_START_MAX_CRANK_MS) : 0U;
        const uint32_t cdTenths = localCd ? ((g_ui.launchCooldownUntilMs - nowMs) / 100UL) : 0U;
        uint32_t h = 2166136261UL;
        h = fnvHash(h, st.rpm);
        h = fnvHash(h, st.batteryMv / 100U);
        h = fnvHash(h, st.crankStatus);
        h = fnvHash(h, holding ? 1U : 0U);
        h = fnvHash(h, inCooldown ? 1U : 0U);
        h = fnvHash(h, elapsed / 100UL);
        h = fnvHash(h, fillW);
        h = fnvHash(h, cdTenths);
        h = fnvHash(h, g_ui.themeSeq);
        if (h != s_prevLaunchHash) {
            s_prevLaunchHash = h;
            markDirtyBody();
        }
        return;
    }

    // 4. Active Screen Body Diffing
    const bool screenChanged = (scr != s_cachedScreen);
    if (screenChanged) {
        s_cachedScreen     = scr;
        s_prevSelectedIdx  = curFrame().selectedIdx;
        s_prevScrollY      = static_cast<int>(lroundf(curFrame().scrollPx));
        s_sidDockSig.valid = false;
        s_homeSig.valid    = false;
        s_prevDtLiveHash   = 0U;
        s_prevDtEditHash   = 0U;
        s_prevDashSubHash  = 0U;
        s_prevDashBodyHash = 0U;
        s_prevWinBodyHash  = 0U;
        s_prevLogCardHash  = 0U;
        s_prevLogMode      = 0xFFU;
        s_prevPtMode       = 0xFFU;
        s_prevPtCtrHash    = 0U;
        s_prevUsbSdHash    = 0U;
        s_prevDtcRibHash   = 0U;
        s_prevDtcBarHash   = 0U;
        s_prevDtcSelIdx    = -1;
        s_prevDtcScrollY   = -1;
        g_ui.rowsNeedCheck = true;
        markDirtyAll();
    }

    if (isMenuScreen(scr)) {
        bool pollRows = screenChanged || g_ui.rowsNeedCheck;
        if (!pollRows && isLiveTelemetryMenu(scr) && (nowMs - s_lastRowsPollMs) >= 50UL) {
            pollRows = true;
        } else if (!pollRows && (scr == SCR_SYS_INFO || scr == SCR_ERR_LOG) && (nowMs - s_lastRowsPollMs) >= 100UL) {
            pollRows = true;
        }

        const int maxR = (scr == SCR_HOME) ? 8 : 24;
        if (pollRows) {
            s_lastRowsPollMs   = nowMs;
            g_ui.rowsNeedCheck = false;
            const int newCount = buildMenuRows(scr, st, s_tempRows, maxR);
            clampScroll(scr, newCount);
            const int curScrollY = static_cast<int>(lroundf(curFrame().scrollPx));
            if (screenChanged || newCount != s_cachedRowCount) {
                s_cachedRowCount = newCount;
                for (int i = 0; i < newCount; ++i) {
                    s_cachedRows[i] = s_tempRows[i];
                }
                if (!screenChanged) {
                    markDirtyList(scr);
                }
            } else {
                for (int i = 0; i < newCount; ++i) {
                    if (strcmp(s_tempRows[i].label, s_cachedRows[i].label) != 0 ||
                        strcmp(s_tempRows[i].value, s_cachedRows[i].value) != 0 ||
                        s_tempRows[i].hasSubmenu != s_cachedRows[i].hasSubmenu ||
                        s_tempRows[i].placeholder != s_cachedRows[i].placeholder) {
                        s_cachedRows[i] = s_tempRows[i];
                        markRowDirty(scr, i, curScrollY);
                    }
                }
            }
        } else {
            clampScroll(scr, s_cachedRowCount);
        }

        const int curScrollY = static_cast<int>(lroundf(curFrame().scrollPx));
        if (!screenChanged) {
            if (curScrollY != s_prevScrollY) {
                s_prevScrollY     = curScrollY;
                s_prevSelectedIdx = curFrame().selectedIdx;
                markDirtyList(scr);
            } else if (curFrame().selectedIdx != s_prevSelectedIdx) {
                markRowDirty(scr, s_prevSelectedIdx, curScrollY);
                markRowDirty(scr, curFrame().selectedIdx, curScrollY);
                s_prevSelectedIdx = curFrame().selectedIdx;
            }
        }

        if (scr == SCR_HOME) {
            const uint8_t card = static_cast<uint8_t>(g_ui.homeGaugeCard % HOME_GAUGE_CARD_COUNT);
            uint32_t h = 2166136261UL;
            switch (card) {
                case 0U: // BOOST
                    h = fnvHash(h, static_cast<uint32_t>(lroundf(g_ui.dispBoostPsi * 10.0f)));
                    h = fnvHash(h, static_cast<uint32_t>(lroundf(st.peakBoostPsi * 10.0f)));
                    break;
                case 1U: // RPM
                    h = fnvHash(h, st.rpm);
                    h = fnvHash(h, (isGaugeTestMode() || st.pbusOk || st.ibusOk) ? 1U : 0U);
                    break;
                case 2U: // VOLTAGE
                    h = fnvHash(h, st.batteryMv / 10U);
                    break;
                case 3U: // COOLANT
                    h = fnvHash(h, static_cast<uint32_t>(st.coolantC + 200));
                    h = fnvHash(h, g_ui.unitModeIdx);
                    break;
                case 4U: // FUEL
                    h = fnvHash(h, static_cast<uint32_t>(st.remFuelPct + 10));
                    h = fnvHash(h, st.rangeMiles);
                    h = fnvHash(h, g_ui.unitModeIdx);
                    break;
                case 5U: // CEL
                    h = fnvHash(h, st.telltaleBits);
                    break;
                default: { // TRIONIC (Card 6)
                    const bool flashAct = (g_ui.t8FlashUntilMs != 0U) && (static_cast<int32_t>(nowMs - g_ui.t8FlashUntilMs) < 0);
                    h = fnvHash(h, static_cast<uint32_t>(lroundf(g_ui.dispBoostPsi * 10.0f)));
                    h = fnvHash(h, static_cast<uint32_t>(st.coolantC + 200));
                    h = fnvHash(h, st.t8LiveFlags);
                    h = fnvHash(h, static_cast<uint32_t>(st.t8IgnDegX10 + 1000));
                    h = fnvHash(h, st.iatValid ? 1U : 0U);
                    h = fnvHash(h, static_cast<uint32_t>(st.iatC + 200));
                    h = fnvHash(h, st.rpm);
                    h = fnvHash(h, flashAct ? 1U : 0U);
                    for (uint8_t c = 0U; c < 4U; c++) {
                        h = fnvHash(h, static_cast<uint16_t>(st.t8KnkCnt[c] - g_ui.knkBase[c]));
                        h = fnvHash(h, static_cast<uint16_t>(st.t8MissfCnt[c] - g_ui.misBase[c]));
                    }
                    break;
                }
            }
            if (!s_homeSig.valid || s_homeSig.card != card || s_homeSig.hash != h || s_homeSig.themeSeq != g_ui.themeSeq) {
                s_homeSig.valid    = true;
                s_homeSig.card     = card;
                s_homeSig.hash     = h;
                s_homeSig.themeSeq = g_ui.themeSeq;
                markDirtyYRange(HOME_GAUGE_Y, HOME_LIST_Y);
            }
        }
        return;
    }

    if (scr == SCR_SET_DATETIME) {
        uint32_t hLive = 2166136261UL;
        hLive = fnvHash(hLive, st.rtcYear);
        hLive = fnvHash(hLive, st.rtcMonth);
        hLive = fnvHash(hLive, st.rtcDay);
        hLive = fnvHash(hLive, static_cast<uint32_t>(st.rtcHour + 2));
        hLive = fnvHash(hLive, static_cast<uint32_t>(st.rtcMin + 2));
        hLive = fnvHash(hLive, static_cast<uint32_t>(st.rtcSec + 2));
        hLive = fnvHash(hLive, st.rtcStat);
        if (hLive != s_prevDtLiveHash) {
            s_prevDtLiveHash = hLive;
            markDirtyYRange(UI_SUB_BODY_TOP, DATETIME_CARD_Y - 1);
        }

        uint32_t hEdit = 2166136261UL;
        hEdit = fnvHash(hEdit, g_ui.editYear);
        hEdit = fnvHash(hEdit, g_ui.editMonth);
        hEdit = fnvHash(hEdit, g_ui.editDay);
        hEdit = fnvHash(hEdit, g_ui.editHour);
        hEdit = fnvHash(hEdit, g_ui.editMinute);
        hEdit = fnvHash(hEdit, g_ui.clock24h ? 1U : 0U);
        hEdit = fnvHash(hEdit, g_ui.themeSeq);
        if (hEdit != s_prevDtEditHash) {
            s_prevDtEditHash = hEdit;
            markDirtyYRange(DATETIME_CARD_Y - 1, effectiveBodyBot(SCR_SET_DATETIME, false));
        }
        return;
    }

    if (scr == SCR_DASH_CTRL || scr == SCR_WIN_CTRL) {
        const bool ibusLive = st.c2LinkOk && st.ibusOk;
        const bool hlOn     = (st.statusBits & ICM_TEL_HEADLIGHTS_ON) != 0U;
        const uint32_t subH = (ibusLive ? 1U : 0U) | (hlOn ? 2U : 0U) |
                              (static_cast<uint32_t>(scr) << 2) | (g_ui.themeSeq << 8);
        if (subH != s_prevDashSubHash) {
            s_prevDashSubHash = subH;
            markDirtySubHeader();
        }

        if (scr == SCR_WIN_CTRL) {
            uint32_t wh = 2166136261UL;
            wh = fnvHash(wh, static_cast<uint32_t>(g_ui.activeWinHold + 2));
            wh = fnvHash(wh, static_cast<uint32_t>(curFrame().selectedIdx + 1));
            wh = fnvHash(wh, g_ui.themeSeq);
            if (wh != s_prevWinBodyHash) {
                s_prevWinBodyHash = wh;
                markDirtyYRange(UI_SUB_BODY_TOP, effectiveBodyBot(SCR_WIN_CTRL, false));
            }
            return;
        }

        clampScroll(SCR_DASH_CTRL, 0);
        const int curScrollY = static_cast<int>(lroundf(curFrame().scrollPx));
        const bool espPulse  = (g_ui.espTxVisUntilMs != 0U) && (static_cast<int32_t>(nowMs - g_ui.espTxVisUntilMs) < 0);
        const bool clrPulse  = (g_ui.clearTxVisUntilMs != 0U) && (static_cast<int32_t>(nowMs - g_ui.clearTxVisUntilMs) < 0);
        const bool custPulse = (g_ui.customTxVisUntilMs != 0U) && (static_cast<int32_t>(nowMs - g_ui.customTxVisUntilMs) < 0);
        const bool selPulse  = (g_ui.selectTxVisUntilMs != 0U) && (static_cast<int32_t>(nowMs - g_ui.selectTxVisUntilMs) < 0);
        const bool clrHold   = (g_ui.activeDashHold == DASH_HIT_CLEAR) && !g_ui.dashClear3sFired;
        const uint32_t clrTenths = clrHold ? ((3000UL - min<uint32_t>(3000UL, nowMs - g_ui.dashHoldStartMs)) / 100UL) : 0xFFU;
        const uint8_t effBrt = st.c2LinkOk ? st.instBrt : g_ui.manualBrt;
        const bool npActive  = st.c2LinkOk ? st.nightPanel : g_ui.nightPanel;
        const bool startCrank = g_ui.dashStartCommitted || dashCanCtrlIsCranking();
        const uint32_t crankT = g_ui.dashStartCommitted
                                    ? (min<uint32_t>(MAX_CRANK_MS, nowMs - g_ui.dashStartCommitMs) / 100UL)
                                    : 0xFFU;
        const bool trunkPulse = (g_ui.trunkTxVisUntilMs != 0U) &&
                                (static_cast<int32_t>(nowMs - g_ui.trunkTxVisUntilMs) < 0);
        const bool spdLocked  = (st.speedMph > TRUNK_MAX_SPEED_MPH) || (st.speedKph10 > TRUNK_MAX_SPEED_KPH10);

        uint32_t dh = 2166136261UL;
        dh = fnvHash(dh, static_cast<uint32_t>(curScrollY + 10));
        dh = fnvHash(dh, static_cast<uint32_t>(curFrame().selectedIdx + 1));
        dh = fnvHash(dh, static_cast<uint32_t>(g_ui.activeDashHold + 2));
        dh = fnvHash(dh, static_cast<uint32_t>(g_ui.activeWinHold + 2));
        dh = fnvHash(dh, espPulse ? 1U : 0U);
        dh = fnvHash(dh, clrPulse ? 1U : 0U);
        dh = fnvHash(dh, custPulse ? 1U : 0U);
        dh = fnvHash(dh, selPulse ? 1U : 0U);
        dh = fnvHash(dh, clrTenths);
        dh = fnvHash(dh, st.dashFbFlags);
        dh = fnvHash(dh, npActive ? 1U : 0U);
        dh = fnvHash(dh, st.sidWarnCount);
        dh = fnvHash(dh, effBrt);
        dh = fnvHash(dh, (st.rpm >= CRANK_RPM_CUTOFF) ? st.rpm : 0U);
        dh = fnvHash(dh, g_ui.dashStartTouchDown ? 1U : 0U);
        dh = fnvHash(dh, startCrank ? 1U : 0U);
        dh = fnvHash(dh, crankT);
        dh = fnvHash(dh, trunkPulse ? 1U : 0U);
        dh = fnvHash(dh, spdLocked ? 1U : 0U);
        dh = fnvHash(dh, g_ui.themeSeq);
        if (dh != s_prevDashBodyHash) {
            s_prevDashBodyHash = dh;
            markDirtyYRange(UI_SUB_BODY_TOP, ICM_LCD_HEIGHT);
        }
        return;
    }

    if (scr == SCR_GOCAN_DTC) {
        if (screenChanged || g_ui.rowsNeedCheck || (nowMs - s_lastRowsPollMs) >= 60UL) {
            s_lastRowsPollMs   = nowMs;
            g_ui.rowsNeedCheck = false;
            dtcStoreSnapshot(s_uiDtcEntries, s_uiDtcCap, s_uiDtcCount);
            clampScroll(SCR_GOCAN_DTC, 0);
        }
        const int curScrollY = static_cast<int>(lroundf(curFrame().scrollPx));
        uint32_t hRib = 2166136261UL;
        hRib = fnvHash(hRib, static_cast<uint32_t>(s_uiDtcCount));
        hRib = fnvHash(hRib, st.dtcScanRunning ? 1U : 0U);
        hRib = fnvHash(hRib, st.dtcClearRunning ? 1U : 0U);
        hRib = fnvHash(hRib, g_ui.themeSeq);
        if (hRib != s_prevDtcRibHash) {
            s_prevDtcRibHash = hRib;
            markDirtySubHeader();
        }
        const bool clrArmed = (g_ui.dtcClearArmUntilMs != 0U) && (static_cast<int32_t>(nowMs - g_ui.dtcClearArmUntilMs) < 0);
        const uint32_t hBar = (st.dtcScanRunning ? 1U : 0U) | (clrArmed ? 2U : 0U) | (g_ui.themeSeq << 2);
        if (hBar != s_prevDtcBarHash) {
            s_prevDtcBarHash = hBar;
            markDirtyYRange(FOOT_BTN_Y - 2, ICM_LCD_HEIGHT);
        }
        static uint8_t s_prevDtcScanState = 0xFFU;
        const uint8_t scanSt = static_cast<uint8_t>((st.dtcScanRunning ? 1U : 0U) | (st.dtcLastOpResult << 2));
        if (s_uiDtcCount != s_prevDtcCount ||
            curFrame().selectedIdx != s_prevDtcSelIdx ||
            curScrollY != s_prevDtcScrollY ||
            scanSt != s_prevDtcScanState) {
            s_prevDtcCount     = s_uiDtcCount;
            s_prevDtcSelIdx    = curFrame().selectedIdx;
            s_prevDtcScrollY   = curScrollY;
            s_prevDtcScanState = scanSt;
            markDirtyYRange(GOCAN_LIST_TOP, GOCAN_LIST_BOT);
        }
        return;
    }

    if (scr == SCR_SPECIAL_LOGGING) {
        uint32_t hCard = 2166136261UL;
        hCard = fnvHash(hCard, st.sdReady ? 1U : 0U);
        hCard = fnvHash(hCard, static_cast<uint32_t>(st.sdAlert));
        hCard = fnvHash(hCard, static_cast<uint32_t>(st.loggingMode));
        hCard = fnvHash(hCard, st.loggedIBus);
        hCard = fnvHash(hCard, st.loggedPBus);
        hCard = fnvHash(hCard, st.ibusBytes / 1024UL);
        hCard = fnvHash(hCard, st.pbusBytes / 1024UL);
        hCard = fnvHash(hCard, st.sdDrops);
        hCard = fnvHashStr(hCard, st.sdActivePath);
        if (hCard != s_prevLogCardHash) {
            s_prevLogCardHash = hCard;
            markDirtyYRange(UI_SUB_BODY_TOP, LOG_BTN_GY0 - 2);
        }
        if (static_cast<uint8_t>(st.loggingMode) != s_prevLogMode) {
            s_prevLogMode = static_cast<uint8_t>(st.loggingMode);
            markDirtyYRange(LOG_BTN_GY0 - 2, effectiveBodyBot(SCR_SPECIAL_LOGGING, false));
        }
        return;
    }

    if (scr == SCR_SPECIAL_PASSTHROUGH) {
        if (static_cast<uint8_t>(st.ptMode) != s_prevPtMode) {
            s_prevPtMode = static_cast<uint8_t>(st.ptMode);
            markDirtyAll();
            return;
        }
        if (st.ptMode != PT_OFF) {
            uint32_t hCtr = 2166136261UL;
            hCtr = fnvHash(hCtr, st.ptChannelOpen ? 1U : 0U);
            hCtr = fnvHash(hCtr, st.ptTxFrames);
            hCtr = fnvHash(hCtr, st.ptRxFrames);
            hCtr = fnvHash(hCtr, st.uartDrops);
            if (hCtr != s_prevPtCtrHash) {
                s_prevPtCtrHash = hCtr;
                markDirtyYRange(UI_MODAL_TOP + 30, UI_BODY_BOT - 50);
            }
        }
        return;
    }

    if (scr == SCR_USB_SD_DRIVE) {
        usbSdAppTick(nowMs);
        const uint32_t hUsb = usbSdAppComputeUiHash(nowMs, g_ui.themeSeq);
        if (hUsb != s_prevUsbSdHash) {
            s_prevUsbSdHash = hUsb;
            markDirtyYRange(UI_SUB_BODY_TOP, UI_BODY_BOT);
        }
        return;
    }
}

bool renderUi(const VehicleStateSnapshot& st, FrameRenderTimings& outTimings) {
    outTimings = FrameRenderTimings{};
    if (!g_displayHw.spriteReady()) return false;

    const bool overTempActive = (g_ui.overTempCoolantHot || g_ui.overTempIatHot) &&
                                ((g_ui.dispGuardFlags & ICM_DISP_OVERTEMP_GUARD) != 0U);
    const bool overTempBanner = overTempActive && !g_ui.overTempAcked;

    if (!g_ui.topCropPushedOnce && !g_ui.lcdBackpressurePaused) {
        uint32_t mUs = 0U;
        g_displayHw.ensureTopCropBlack(&mUs);
        outTimings.mutexUs += mUs;
        g_ui.topCropPushedOnce = true;
    }

    if (g_ui.lcdBackpressurePaused || g_ui.dirtyMask == 0U) {
        return false;
    }

    const ScreenId scr = curFrame().screen;
    if (scr == SCR_GOCAN_DTC && !overTempBanner && !g_ui.launchOverlayActive && s_uiDtcCount == 0U) {
        dtcStoreSnapshot(s_uiDtcEntries, s_uiDtcCap, s_uiDtcCount);
    }

    StripRenderCtx rctx{
        &st,
        scr,
        overTempBanner,
        g_ui.launchOverlayActive,
        g_ui.tech2ConfirmOpen || g_ui.tech2Rebooting,
        s_cachedRowCount
    };

    const uint32_t maskToDraw = g_ui.dirtyMask;
    g_ui.dirtyMask = 0U;

    FrameRenderTimings stripTimings{};
    const bool drew = g_displayHw.renderDirtyStrips(maskToDraw, renderStripCallback, &rctx, stripTimings);
    outTimings.drawUs     += stripTimings.drawUs;
    outTimings.dmaWaitUs  += stripTimings.dmaWaitUs;
    outTimings.mutexUs    += stripTimings.mutexUs;
    outTimings.stripsSent  = stripTimings.stripsSent;
    return drew;
}

void applySliderCoordinate(int8_t sliderIdx, int16_t x) {
    if (sliderIdx < 0 || sliderIdx > 2) return;
    const int relX = constrain(static_cast<int>(x) - THEME_SL_X, 0, THEME_SL_W - 1);
    g_ui.liveTheme.presetId = -1;
    if (sliderIdx == 0) {
        g_ui.liveTheme.hueDeg = static_cast<uint16_t>((relX * 359) / (THEME_SL_W - 1));
    } else if (sliderIdx == 1) {
        g_ui.liveTheme.accentSat = static_cast<uint8_t>((relX * 100) / (THEME_SL_W - 1));
    } else {
        g_ui.liveTheme.bgLevel = static_cast<uint8_t>((relX * 100) / (THEME_SL_W - 1));
    }
    computeThemePalette(g_ui.liveTheme, g_ui.pal);
    g_ui.themeSeq++;
    markDirtyAll();
}

int8_t hitTestThemeSlider(int16_t x, int16_t y) {
    if (x < (THEME_SL_X - 10) || x > (THEME_SL_X + THEME_SL_W + 10)) return -1;
    const int slRowH = themeSliderRowH(SCR_EXTRA_THEME);
    const int slGap  = themeSliderGap(SCR_EXTRA_THEME);
    for (int8_t i = 0; i < 3; i++) {
        const int ry = THEME_SL_Y0 + static_cast<int>(i) * (slRowH + slGap);
        if (y >= ry && y <= (ry + slRowH)) {
            return i;
        }
    }
    return -1;
}

void syncUiBusMode(const VehicleStateSnapshot& st, uint32_t nowMs, bool overTempBanner, bool screenSleeping, bool forceSend = false) {
    static uint32_t s_lastSendMs = 0U;
    static uint8_t  s_seq        = 0U;
    const ScreenId scr  = curFrame().screen;
    const uint8_t  card = static_cast<uint8_t>(g_ui.homeGaugeCard % HOME_GAUGE_CARD_COUNT);
    const bool ptOrSafe = (st.ptMode != PT_OFF) || isFlashSafeActive() || flasherBusSessionActive();
    const bool awake    = (!screenSleeping || overTempBanner) && !ptOrSafe;

    uint8_t flags = 0U;
    if (awake) {
        flags |= ICM_UIBUS_SCREEN_AWAKE;
        const bool homeNeedsPbus = (scr == SCR_HOME) && (card != 2U && card != 4U);
        const bool menuNeedsPbus = (scr == SCR_SYS_INFO || scr == SCR_VEHICLE || scr == SCR_TRIP ||
                                    scr == SCR_GOCAN_DTC || scr == SCR_DASH_CTRL);
        const bool pushOn        = (g_ui.specialFlags & ICM_SPEC_PUSH_START) != 0U;
        if (overTempBanner || g_ui.launchOverlayActive || homeNeedsPbus || menuNeedsPbus || pushOn || !st.ibusOk) {
            flags |= ICM_UIBUS_NEED_PBUS_SUMMARY;
        }
        if (scr == SCR_HOME && card == 6U &&
            ((g_ui.busTxFlags & ICM_BUSTX_T8_CARD7_POLL) != 0U) &&
            !overTempBanner && !g_ui.launchOverlayActive &&
            !st.dtcScanRunning && !st.dtcClearRunning) {
            flags |= ICM_UIBUS_POLL_T8_CARD7;
        }
    }
    if (scr == SCR_GOCAN_DTC) {
        flags |= ICM_UIBUS_OVR_GOCAN_SCR;
    }
    if (g_ui.tech2ConfirmOpen || g_ui.tech2Rebooting) {
        flags |= ICM_UIBUS_OVR_TECH2_MODAL;
    }
    if (scr == SCR_FLASHER_PROGRESS) {
        flags |= ICM_UIBUS_OVR_FLASHER_SCR;
    }

    const uint8_t repCard = (scr == SCR_HOME) ? card : 0xFFU;
    const uint8_t repScr  = static_cast<uint8_t>(scr);
    const bool changed    = forceSend ||
                            (flags != g_ui.lastSentBusModeFlags) ||
                            (repCard != g_ui.lastSentBusCard) ||
                            (repScr != g_ui.lastSentBusScr);
    const bool leaseDue   = (flags != 0U) && ((nowMs - s_lastSendMs) >= 600UL);
    if (changed || leaseDue) {
        g_ui.lastSentBusModeFlags = flags;
        g_ui.lastSentBusCard      = repCard;
        g_ui.lastSentBusScr       = repScr;
        s_lastSendMs              = nowMs;
        UiOutboundCmd cmd{};
        cmd.type                     = UI_CMD_BUS_MODE;
        cmd.data.busMode.mode_flags  = flags;
        cmd.data.busMode.active_card = repCard;
        cmd.data.busMode.active_scr  = repScr;
        cmd.data.busMode.seq         = ++s_seq;
        pushUiCommand(cmd);
    }
}

void handleTap(int16_t x, int16_t y, const VehicleStateSnapshot& st) {
    if (y < UI_TOP) return;
    const uint32_t nowMs = millis();

    const bool overTempBanner = (g_ui.overTempCoolantHot || g_ui.overTempIatHot) &&
                                ((g_ui.dispGuardFlags & ICM_DISP_OVERTEMP_GUARD) != 0U) &&
                                !g_ui.overTempAcked;
    if (overTempBanner) {
        g_ui.overTempAcked = true;
        sendSidAction(SID_ACT_CLEAR);
        showToast("OVER-TEMP ACKED");
        return;
    }

    ErrUiState errSt{};
    getErrorUiState(nowMs, errSt);
    if (errSt.toastActive && (st.ptMode == PT_OFF) && y >= UI_ERR_TOAST_Y && y < UI_ERR_TOAST_BOT) {
        dismissActiveErrorToast(nowMs);
        markDirtySidDock();
        return;
    }

    const ScreenId scr    = curFrame().screen;
    const bool ptOverride = (scr == SCR_SPECIAL_PASSTHROUGH && st.ptMode != PT_OFF);
    const bool swipeMode  = isSwipeNavActive(scr, ptOverride);

    // Bottom [ < ] and [ > ] buttons checked FIRST in BUTTONS mode; in SWIPE mode only ERR pill tap applies
    if (!swipeMode && y >= (FOOT_BTN_Y - 2)) {
        if (x <= (FOOT_BACK_X + FOOT_BACK_W + 4)) {
            triggerClearHighlightFlash(nowMs);
            if (ptOverride) {
                showToast("HOLD [6] OR TAP EXIT");
            } else if (scr == SCR_USB_SD_DRIVE) {
                handleUsbSdExitAction(nowMs);
            } else if (scr == SCR_HOME && g_ui.depth <= 1U) {
                handleHomeBackTap(nowMs, false);
            } else {
                popScreen();
            }
            return;
        }
        if (x >= (FOOT_NEXT_X - 4)) {
            triggerSelectHighlightFlash(nowMs);
            activateSelectedRow(st);
            return;
        }
        if (errSt.badgeActive && !ptOverride && scr != SCR_ERR_LOG && scr != SCR_USB_SD_DRIVE && y >= (FOOT_PILL_Y - 2)) {
            const bool otActive    = (g_ui.overTempCoolantHot || g_ui.overTempIatHot) &&
                                     ((g_ui.dispGuardFlags & ICM_DISP_OVERTEMP_GUARD) != 0U);
            const bool toastActive = !otActive && (nowMs < g_ui.toastUntilMs) && (g_ui.toast[0] != '\0');
            int errOff             = -1;
            const int pillsW       = computeFooterPillsWidth(errSt, st, nowMs, otActive, toastActive, errOff);
            if (pillsW > 0 && errOff >= 0) {
                const int errX = (ICM_LCD_WIDTH - pillsW) / 2 + errOff;
                if (x >= (errX - 4) && x <= (errX + 42)) {
                    pushScreen(SCR_ERR_LOG);
                    return;
                }
            }
        }
        if (scr == SCR_FLASHER_DETAIL && !ptOverride) {
            flasherUiTapDetail(x, y, st);
            return;
        }
        if (scr == SCR_GOCAN_DTC && !ptOverride && y >= GOCAN_BTN_Y && y <= (GOCAN_BTN_Y + GOCAN_BTN_H)) {
            if (x >= GOCAN_SCAN_X && x <= (GOCAN_SCAN_X + GOCAN_BTN_W)) {
                sendDiagCmd(ICM_DIAG_SCAN_ALL, 0x03U, 0x1AU);
                showToast("SCANNING 18 ECUs");
            } else if (x >= GOCAN_CLEAR_X && x <= (GOCAN_CLEAR_X + GOCAN_BTN_W)) {
                if (st.rpm > 0U) {
                    showToast("STOP ENGINE TO CLR");
                } else if (g_ui.dtcClearArmUntilMs != 0U &&
                           static_cast<int32_t>(nowMs - g_ui.dtcClearArmUntilMs) < 0) {
                    g_ui.dtcClearArmUntilMs = 0U;
                    sendDiagCmd(ICM_DIAG_CLEAR_ALL, 0x03U, 0x00U);
                    showToast("CLEARING DTCs ($04)");
                } else {
                    g_ui.dtcClearArmUntilMs = nowMs + 2500UL;
                    showToast("TAP CLEAR AGAIN");
                }
            }
            return;
        }
        // Other non-list custom screens stop at UI_BODY_BOT
        if (ptOverride || !isMenuScreen(scr)) {
            return;
        }
    } else if (swipeMode && errSt.badgeActive && scr != SCR_ERR_LOG && y >= (FOOT_PILL_Y - 2)) {
        const bool otActive    = (g_ui.overTempCoolantHot || g_ui.overTempIatHot) &&
                                 ((g_ui.dispGuardFlags & ICM_DISP_OVERTEMP_GUARD) != 0U);
        const bool toastActive = !otActive && (nowMs < g_ui.toastUntilMs) && (g_ui.toast[0] != '\0');
        int errOff             = -1;
        const int pillsW       = computeFooterPillsWidth(errSt, st, nowMs, otActive, toastActive, errOff);
        if (pillsW > 0 && errOff >= 0) {
            const int errX = (ICM_LCD_WIDTH - pillsW) / 2 + errOff;
            if (x >= (errX - 4) && x <= (errX + 42)) {
                pushScreen(SCR_ERR_LOG);
                return;
            }
        }
    }

    if (scr == SCR_FLASHER_DETAIL) {
        flasherUiTapDetail(x, y, st);
        return;
    }

    if (scr == SCR_USB_SD_DRIVE) {
        if (usbSdAppHitExitButton(x, y, UI_SUB_BODY_TOP, UI_BODY_BOT)) {
            triggerSelectHighlightFlash(nowMs);
            handleUsbSdExitAction(nowMs);
        }
        return;
    }

    if (scr == SCR_SET_DATETIME) {
        const int cardW = 86;
        const int gap   = 6;
        const int x0    = 13;
        const int yTop  = DATETIME_CARD_Y;
        const bool tall = (dtCardHeight() > DATETIME_CARD_H);
        const int plusY0 = tall ? 16 : 14;
        const int plusY1 = tall ? 60 : 45;
        const int minY0  = tall ? 104 : 78;
        const int minY1  = tall ? 150 : 110;

        for (int col = 0; col < 5; col++) {
            const int cx = x0 + col * (cardW + gap);
            if (x >= cx && x <= (cx + cardW)) {
                int delta = 0;
                if (y >= (yTop + plusY0) && y <= (yTop + plusY1))      delta = 1;
                else if (y >= (yTop + minY0) && y <= (yTop + minY1)) delta = -1;
                if (delta != 0) {
                    if (col == 0) {
                        int ny = static_cast<int>(g_ui.editYear) + delta;
                        if (ny < 2020) ny = 2050;
                        if (ny > 2050) ny = 2020;
                        g_ui.editYear = static_cast<uint16_t>(ny);
                        clampEditDay();
                    } else if (col == 1) {
                        int nm = static_cast<int>(g_ui.editMonth) + delta;
                        if (nm < 1) nm = 12;
                        if (nm > 12) nm = 1;
                        g_ui.editMonth = static_cast<uint8_t>(nm);
                        clampEditDay();
                    } else if (col == 2) {
                        const int maxD = static_cast<int>(daysInMonth(g_ui.editYear, g_ui.editMonth));
                        int nd = static_cast<int>(g_ui.editDay) + delta;
                        if (nd < 1) nd = maxD;
                        if (nd > maxD) nd = 1;
                        g_ui.editDay = static_cast<uint8_t>(nd);
                    } else if (col == 3) {
                        g_ui.editHour = static_cast<uint8_t>((static_cast<int>(g_ui.editHour) + delta + 24) % 24);
                    } else if (col == 4) {
                        g_ui.editMinute = static_cast<uint8_t>((static_cast<int>(g_ui.editMinute) + delta + 60) % 60);
                    }
                }
                return;
            }
        }

        const int by = dtActionY();
        if (y >= by && y <= (by + 36)) {
            if (x >= 12 && x <= 146) {
                g_ui.clock24h = !g_ui.clock24h;
                sendSidAction(SID_ACT_SYNC_PREFS);
                commitSettingsNvsNow();
                showToast(g_ui.clock24h ? "CLOCK: 24H" : "CLOCK: 12H");
            } else if (x >= 156 && x <= 268) {
                popScreen();
            } else if (x >= 278 && x <= 468) {
                sendRtcSync();
                commitSettingsNvsNow();
            }
        }
        return;
    }

    if (scr == SCR_EXTRA_THEME) {
        // Preset pills
        if (y >= THEME_PILL_Y && y <= (THEME_PILL_Y + THEME_PILL_H)) {
            for (uint8_t i = 0U; i < THEME_PRESET_COUNT; i++) {
                const int px = THEME_PILL_X0 + static_cast<int>(i) * (THEME_PILL_W + THEME_PILL_GAP);
                if (x >= px && x <= (px + THEME_PILL_W)) {
                    g_ui.liveTheme = makePresetTheme(i);
                    computeThemePalette(g_ui.liveTheme, g_ui.pal);
                    g_ui.themeSeq++;
                    markDirtyAll();
                    break;
                }
            }
            return;
        }
        // Bottom Back / Stock / Save buttons
        const int actY = themeActionY(SCR_EXTRA_THEME);
        const int actH = themeActionH(SCR_EXTRA_THEME);
        if (y >= actY && y <= (actY + actH)) {
            if (x >= 150 && x <= 250) {
                triggerClearHighlightFlash(nowMs);
                popScreen();
            } else if (x >= 258 && x <= 358) {
                g_ui.liveTheme = makeStockSaabTheme();
                computeThemePalette(g_ui.liveTheme, g_ui.pal);
                g_ui.themeSeq++;
                markDirtyAll();
                showToast("STOCK PREVIEW");
            } else if (x >= 366 && x <= 470) {
                saveLiveThemeToNvs();
            }
        }
        return;
    }

    if (scr == SCR_DASH_CTRL || scr == SCR_WIN_CTRL) {
        // Actuated exclusively via fail-safe touch-down / move / release in taskUiRender
        return;
    }

    if (scr == SCR_GOCAN_DTC) {
        const int listTop = GOCAN_LIST_TOP;
        if (y >= listTop && y < GOCAN_LIST_BOT) {
            const size_t dtcCnt = dtcStoreCount();
            if (dtcCnt > 0U) {
                const int hit = static_cast<int>((static_cast<float>(y - listTop) + curFrame().scrollPx) / 66.0f);
                if (hit >= 0 && hit < static_cast<int>(dtcCnt)) {
                    const int listW = ICM_LCD_WIDTH - SCROLLBAR_W - 10;
                    const int cy    = listTop + hit * 66 - static_cast<int>(lroundf(curFrame().scrollPx));
                    if (hit == curFrame().selectedIdx && gocanWisTraceAvailable(hit, s_uiDtcEntries[hit].code) &&
                        x >= listW - 118 && x < listW - 16 && y >= cy + 30 && y < cy + 64) {
                        if (flasherEngine().isRunning() || flasherBusSessionActive() || usbSdAppIsActive() ||
                            (st.dtcScanRunning || st.dtcClearRunning)) {
                            showToast("BUSY - TRY AGAIN");
                        } else {
                            commitSettingsNvsNow();
                            showToast("OPENING WIS FAULT TRACE...", 1500UL);
                            icmLaunchStandalone(ICM_BOOT_WIS, "9440", "2006", s_wisTraceDoc);
                        }
                        return;
                    }
                    curFrame().selectedIdx = hit;
                    ensureSelectionVisible(SCR_GOCAN_DTC, 0);
                    gocanWisTraceLookup(hit, s_uiDtcEntries[hit].code);
                }
            }
        }
        return;
    }

    if (scr == SCR_SPECIAL_LOGGING) {
        const int gy0 = LOG_BTN_GY0;
        const int bw  = 226;
        const int bh  = logBtnHeight();
        for (int i = 0; i < 4; i++) {
            const int col = i % 2;
            const int row = i / 2;
            const int bx  = 8 + col * (bw + 12);
            const int by  = gy0 + row * (bh + LOG_BTN_GAP);
            if (x >= bx && x <= (bx + bw) && y >= by && y <= (by + bh)) {
                const SdLoggingMode modes[4] = { LOG_OFF, LOG_IBUS, LOG_PBUS, LOG_BOTH };
                sendLoggingMode(modes[i]);
                static const char* const kMsgs[4] = { "LOG: OFF", "LOG: I-BUS", "LOG: P-BUS", "LOG: BOTH (HI LOAD)" };
                showToast(kMsgs[i]);
                return;
            }
        }
        const int flY = logFlushBtnY();
        if (y >= flY && y <= (flY + 34) && x >= 8 && x <= 234) {
            UiOutboundCmd cmd{};
            cmd.type = UI_CMD_LOG_FLUSH;
            pushUiCommand(cmd);
            showToast("SD FLUSHED");
        }
        return;
    }

    if (scr == SCR_SECURITY_ACCESS) {
        if (y >= 195 && y <= 237) {
            if (x >= 8 && x <= 158) {
                SaabOfflineSas::AuthSummary sum{};
                sasGrantAccess(st.vin, s_sasUiInfo, sum, s_sasUiStatus, sizeof(s_sasUiStatus));
                s_sasUiValid = true;
                showToast(s_sasUiStatus, 1800UL);
                markDirtyAll();
            } else if (x >= 166 && x <= 316) {
                sasRemoveAccess(s_sasUiInfo, s_sasUiStatus, sizeof(s_sasUiStatus));
                s_sasUiValid = true;
                showToast(s_sasUiStatus, 1800UL);
                markDirtyAll();
            } else if (x >= 324 && x <= 472) {
                popScreen();
            }
        } else if (y >= (UI_SUB_BODY_TOP + 4) && y < 191) {
            refreshSasUiInfo();
            snprintf(s_sasUiStatus, sizeof(s_sasUiStatus), "REFRESHED FROM SD");
            markDirtyAll();
        }
        return;
    }

    if (scr == SCR_SPECIAL_PASSTHROUGH) {
        if (st.ptMode == PT_OFF) {
            const int step = ptIdleOptStep();
            const int optH = ptIdleOptH();
            const UsbPassthroughMode opts[3] = { PT_PBUS, PT_IBUS, PT_DUAL };
            for (int i = 0; i < 3; i++) {
                const int by = PT_OPT_Y0 + i * step;
                if (x >= 12 && x <= (ICM_LCD_WIDTH - 12) && y >= by && y <= (by + optH)) {
                    sendPassthroughMode(opts[i]);
                    syncTouchModeForCurrentScreen();
                    showToast("PASSTHROUGH ON");
                    return;
                }
            }
        } else {
            const int exY = UI_BODY_BOT - 48;
            if (y >= exY && x >= 24 && x <= (ICM_LCD_WIDTH - 24)) {
                sendPassthroughMode(PT_OFF);
                syncTouchModeForCurrentScreen();
                showToast("PASSTHROUGH OFF");
            }
        }
        return;
    }

    if (scr == SCR_HOME) {
        if (y >= HOME_GAUGE_Y && y < HOME_LIST_Y) {
            const uint8_t card = static_cast<uint8_t>(g_ui.homeGaugeCard % HOME_GAUGE_CARD_COUNT);
            if (card == 0U) {
                UiOutboundCmd cmd{};
                cmd.type = UI_CMD_RESET_PEAK_BOOST;
                pushUiCommand(cmd);
                showToast("PEAK BOOST RESET");
            } else if (card == 6U) {
                for (uint8_t c = 0U; c < 4U; c++) {
                    g_ui.knkBase[c] = st.t8KnkCnt[c];
                    g_ui.misBase[c] = st.t8MissfCnt[c];
                }
                markDirtyYRange(HOME_GAUGE_Y, HOME_LIST_Y);
                showToast("T8 DELTAS RESET");
            }
            return;
        }
        if (y >= HOME_LIST_Y) {
            const int listMaxX = 8 + (ICM_LCD_WIDTH - SCROLLBAR_W - 14);
            if (x < 8 || x > listMaxX) return;
            const int count  = buildMenuRows(SCR_HOME, st, s_uiTapRows, 8);
            const float relY = static_cast<float>(y - HOME_LIST_Y) + curFrame().scrollPx;
            if (count <= 0 || relY < 0.0f || relY >= static_cast<float>(count * ROW_H_HOME)) {
                return; // Ignore taps in empty bottom overscroll footer below last item
            }
            const int hitIdx = static_cast<int>(relY / static_cast<float>(ROW_H_HOME));
            if (hitIdx >= 0 && hitIdx < count) {
                curFrame().selectedIdx = hitIdx;
                ensureSelectionVisible(SCR_HOME, count);
                activateSelectedRow(st);
            }
        }
        return;
    }

    const int topY     = listStartY(scr);
    const int listMaxX = 8 + (ICM_LCD_WIDTH - SCROLLBAR_W - 14);
    if (y < topY || x < 8 || x > listMaxX) {
        return;
    }

    const int count  = buildMenuRows(scr, st, s_uiTapRows, 24);
    const int rowH   = rowHeightForScreen(scr);
    const float relY = static_cast<float>(y - topY) + curFrame().scrollPx;
    if (count <= 0 || relY < 0.0f || relY >= static_cast<float>(count * rowH)) {
        return; // Ignore taps in empty bottom overscroll footer below last item
    }
    const int hitIdx = static_cast<int>(relY / static_cast<float>(rowH));
    if (hitIdx >= 0 && hitIdx < count) {
        curFrame().selectedIdx = hitIdx;
        ensureSelectionVisible(scr, count);
        activateSelectedRow(st);
    }
}

} // namespace

void initIcm2Ui() {
    if (s_uiDtcEntries == s_uiDtcFallback) {
        void* p = heap_caps_calloc(MAX_DTC_ENTRIES, sizeof(DtcEntry), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        if (!p) p = heap_caps_calloc(MAX_DTC_ENTRIES, sizeof(DtcEntry), MALLOC_CAP_8BIT);
        if (p) {
            s_uiDtcEntries = static_cast<DtcEntry*>(p);
            s_uiDtcCap     = MAX_DTC_ENTRIES;
        }
    }
    g_vlwWrap24.set(kUiFont24Vlw, sizeof(kUiFont24Vlw));
    g_vlwWrap30.set(kUiFont30Vlw, sizeof(kUiFont30Vlw));
    g_vlwWrap46.set(kUiFont46Vlw, sizeof(kUiFont46Vlw));
    g_font24.loadFont(&g_vlwWrap24);
    g_font30.loadFont(&g_vlwWrap30);
    g_font46.loadFont(&g_vlwWrap46);

    g_ui.depth    = 1U;
    g_ui.stack[0] = { SCR_HOME, 0, 0.0f };
    loadThemeNvs(g_ui.savedTheme);
    loadTouchThemeNvs(g_ui.navSwipeMode, g_ui.navTouchColorIdx);
    g_ui.liveTheme = g_ui.savedTheme;
    computeThemePalette(g_ui.liveTheme, g_ui.pal);
    g_ui.themeSeq++;

    const bool cfgOk = loadAllSettingsNvs();
    if (cfgOk && !s_hasLastSavedCfg) {
        // Migrated from an older NVS struct: Comfort Turn + Extra Turn Fog, PUSH START (Dash START
        // button) and SID Speed Warn start OFF
        g_ui.specialFlags = static_cast<uint8_t>(g_ui.specialFlags &
            ~(ICM_SPEC_COMFORT_BLINKERS | ICM_SPEC_EXTRA_FRONT_FOG | ICM_SPEC_EXTRA_REAR_FOG | ICM_SPEC_PUSH_START));
        g_ui.sidSpeedWarnEnabled = false;
        commitSettingsNvsNow();
    }
    {
        // MORE BLINKS: the old separate EXTRA master switch is folded into the sub-toggles. If the
        // master was OFF, its sub-toggles were inactive -> clear them (nothing new activates).
        const uint8_t before = g_ui.specialFlags;
        if ((g_ui.specialFlags & ICM_SPEC_EXTRA_MASTER) == 0U) {
            g_ui.specialFlags = static_cast<uint8_t>(g_ui.specialFlags &
                ~(ICM_SPEC_EXTRA_FRONT_FOG | ICM_SPEC_EXTRA_REAR_FOG | ICM_SPEC_EXTRA_REAR_BRAKE | ICM_SPEC_EXTRA_REAR_REVERSE));
        }
        normalizeExtraMaster();
        if (cfgOk && g_ui.specialFlags != before) commitSettingsNvsNow();
    }
    setErrorAlertsEnabled((g_ui.dispGuardFlags & ICM_DISP_CRC_ALERTS) != 0U);
    g_ui.nightSyncHoldUntilMs = millis() + (cfgOk ? 1500UL : 0UL);
    g_ui.unitSyncHoldUntilMs  = millis() + (cfgOk ? 1500UL : 0UL);
    g_ui.lockSyncHoldUntilMs  = millis() + (cfgOk ? 1500UL : 0UL);

    // Push persisted UI settings to Core 0 / SidRenderer / C6_2 / C6_1 immediately at boot
    sendSidAction(SID_ACT_SET_PAGE, g_ui.uiSidPage);
    sendSidAction(SID_ACT_SET_SPEED_WARN, g_ui.sidSpeedWarnMph);
    sendSidSpeedWarnEnable(g_ui.sidSpeedWarnEnabled);
    sendSidAction(SID_ACT_SYNC_PREFS);
    if ((g_ui.busTxFlags & ICM_BUSTX_ICM2_PERIODIC) != 0U) {
        sendDashButton(ICM_BTN_NIGHT_PANEL,
                       g_ui.nightPanel ? ICM_BTN_ACT_PRESS : ICM_BTN_ACT_RELEASE,
                       0U, g_ui.manualBrt);
        sendCustom310();
    }
    // SD bus logging ALWAYS starts OFF on boot: P-Bus / I-Bus CSVs are only created after the user
    // explicitly turns logging ON in the UI (no automatic boot/wake logging, no empty files).
    sendSpecialCfg();

    g_ui.lastUserActivityMs = millis();
    g_ui.freeIntHeapBytes   = static_cast<uint32_t>(heap_caps_get_free_size(MALLOC_CAP_INTERNAL));
    g_ui.rowsNeedCheck      = true;
    markDirtyAll();
    setTouchScreenBlanked(false);
    syncTouchModeForCurrentScreen();
    syncUiBusMode(s_uiSnap, millis(), false, false, true);
}

void taskUiRender(void* param) {
    (void)param;
    int64_t  prevLoopUs        = esp_timer_get_time();
    uint64_t lastRenderStartUs = 0ULL;
    uint64_t prevRenderEndUs   = 0ULL;
    uint64_t avgInterFrameUs   = 16667ULL;
    uint8_t  prevPerfTierFps   = 0U;
    bool     hasPerfSample     = false;
    uint32_t lastPerfPublishMs = 0U;
    bool     prevTestMode      = false;
    uint8_t  testLegIdx        = 0U;
    float    testLegElapsed    = 0.0f;
    float    testElapsedSec    = 0.0f;
    uint32_t testCycleIdx      = 0U;
    bool     testPullAct       = false;
    uint32_t testLowSinceMs    = 0U;
    float    testPeakPsi       = 0.0f;

    struct TestSweepLeg { float a; float b; float durSec; };
    static constexpr TestSweepLeg kTestLegs[] = {
        // 1. Slow sweep: 0 -> 100 -> 0 -> 100 (~2.75 s/leg)
        {   0.0f, 100.0f, 2.75f },
        { 100.0f,   0.0f, 2.75f },
        {   0.0f, 100.0f, 2.75f },
        // 2. Fast sweep: 0 -> 100 -> 0 -> 100 (~0.50 s/leg, seamless from 100)
        { 100.0f,   0.0f, 0.50f },
        {   0.0f, 100.0f, 0.50f },
        { 100.0f,   0.0f, 0.50f },
        {   0.0f, 100.0f, 0.50f },
        { 100.0f,   0.0f, 0.50f },
        // 3. Half sweep: 0 -> 50 -> 0 -> 50 -> 0 (~0.90 s/leg)
        {   0.0f,  50.0f, 0.90f },
        {  50.0f,   0.0f, 0.90f },
        {   0.0f,  50.0f, 0.90f },
        {  50.0f,   0.0f, 0.90f }
    };
    constexpr uint8_t kTestLegCount = static_cast<uint8_t>(sizeof(kTestLegs) / sizeof(kTestLegs[0]));

    while (true) {
        const int64_t  nowUs    = esp_timer_get_time();
        const uint32_t nowMs    = millis();
        const float    dtSec    = constrain(static_cast<float>(nowUs - prevLoopUs) * 1.0e-6f, 0.0005f, 0.20f);
        prevLoopUs = nowUs;

        readSnapshot(s_uiSnap);
        const VehicleStateSnapshot& rawSt = s_uiSnap;
        const bool testMode = isGaugeTestMode();
        if (testMode != prevTestMode) {
            prevTestMode       = testMode;
            g_ui.rowsNeedCheck = true;
            if (testMode) {
                testLegIdx     = 0U;
                testLegElapsed = 0.0f;
                testElapsedSec = 0.0f;
                testCycleIdx   = 0U;
                testPullAct    = false;
                testLowSinceMs = 0U;
                testPeakPsi    = 0.0f;
                g_ui.dispBoostPsi       = -10.0f;
                g_ui.standbySleeping    = false;
                g_ui.screenBlanked      = false;
                g_ui.lastUserActivityMs = nowMs;
                setTouchScreenBlanked(false);
            } else {
                g_ui.dispBoostPsi   = rawSt.boostPsi;
                g_ui.t8FlashUntilMs = 0U;
            }
            markDirtyAll();
        }

        if (testMode) {
            testElapsedSec += dtSec;
            testLegElapsed += dtSec;
            while (testLegElapsed >= kTestLegs[testLegIdx].durSec) {
                testLegElapsed -= kTestLegs[testLegIdx].durSec;
                testLegIdx++;
                if (testLegIdx >= kTestLegCount) {
                    testLegIdx = 0U;
                    testCycleIdx++;
                }
            }
            const TestSweepLeg& leg = kTestLegs[testLegIdx];
            const float u   = constrain(testLegElapsed / leg.durSec, 0.0f, 1.0f);
            const float pct = constrain(leg.a + (leg.b - leg.a) * u, 0.0f, 100.0f);
            const float n01 = pct * 0.01f;

            s_uiTestSnap = rawSt;
            // Card 1: BOOST (-10 to +22 PSI) + last-pull PEAK tracker
            s_uiTestSnap.boostPsi = -10.0f + n01 * 32.0f;
            s_uiTestSnap.boostPct = static_cast<uint8_t>(lroundf(pct));
            if (!testPullAct) {
                if (s_uiTestSnap.boostPsi >= BOOST_PULL_START_PSI) {
                    testPullAct    = true;
                    testLowSinceMs = 0U;
                    testPeakPsi    = s_uiTestSnap.boostPsi;
                }
            } else {
                if (s_uiTestSnap.boostPsi > testPeakPsi) {
                    testPeakPsi = s_uiTestSnap.boostPsi;
                }
                if (s_uiTestSnap.boostPsi <= BOOST_PULL_END_PSI) {
                    if (testLowSinceMs == 0U) {
                        testLowSinceMs = nowMs;
                    } else if ((nowMs - testLowSinceMs) >= BOOST_PULL_HOLD_MS) {
                        testPullAct    = false;
                        testLowSinceMs = 0U;
                    }
                } else {
                    testLowSinceMs = 0U;
                }
            }
            s_uiTestSnap.peakBoostPsi = testPeakPsi;

            // Card 2: RPM (0 to 6800 RPM, crossing 4800 red zone)
            s_uiTestSnap.rpm = static_cast<uint16_t>(lroundf(n01 * 6800.0f));

            // Card 3: VOLTAGE (11.0 to 15.5 V)
            s_uiTestSnap.batteryMv = static_cast<uint16_t>(lroundf(11000.0f + n01 * 4500.0f));

            // Card 4: COOLANT (100 to 235 F == 38 to 113 C, strictly < 240 F Over-Temp modal)
            s_uiTestSnap.coolantC = static_cast<int16_t>(lroundf(38.0f + n01 * 75.0f));

            // Card 5: FUEL (0-100%, DTE 0-400 mi) & simulated trip MPG
            s_uiTestSnap.remFuelPct = static_cast<int8_t>(lroundf(pct));
            s_uiTestSnap.rangeMiles = n01 * 400.0f;
            s_uiTestSnap.speedMph   = n01 * 85.0f;
            s_uiTestSnap.instMpg    = 12.0f + n01 * 28.0f;
            s_uiTestSnap.avgMpg     = 24.6f;
            s_uiTestSnap.tripMiles  = 142.8f;
            if (s_uiTestSnap.remFuelPct <= 12) {
                s_uiTestSnap.statusBits |= ICM_TEL_LOW_FUEL;
            } else {
                s_uiTestSnap.statusBits &= static_cast<uint16_t>(~ICM_TEL_LOW_FUEL);
            }

            // Card 6: CEL (cycle/blink all 8 passive warning icons)
            static const uint16_t kTestTtSteps[8] = {
                ICM_TT_CEL,
                ICM_TT_TRANS,
                ICM_TT_SRS,
                ICM_TT_OIL,
                ICM_TT_ABS,
                ICM_TT_BATT_CHG,
                ICM_TT_PARK_BRAKE,
                ICM_TT_COOLANT_LOW
            };
            const uint32_t ttTick = static_cast<uint32_t>(testElapsedSec * 4.0f);
            const uint8_t  ttSlot = static_cast<uint8_t>(ttTick % 10U);
            const bool     ttBlinkOn = ((ttTick & 1U) == 0U);
            uint16_t ttBits = 0U;
            if (ttSlot < 8U) {
                if (ttBlinkOn || (ttSlot % 2U == 0U)) {
                    ttBits = kTestTtSteps[ttSlot];
                }
            } else if (ttSlot == 8U) {
                ttBits = ICM_TT_CEL | ICM_TT_TRANS | ICM_TT_SRS | ICM_TT_OIL |
                         ICM_TT_ESP_FAULT | ICM_TT_BATT_CHG | ICM_TT_BRAKE_FLUID | ICM_TT_COOLANT_LOW;
            }
            s_uiTestSnap.telltaleBits = ttBits;

            // Card 7: TRIONIC (4 bars + KNK/MIS 0..9; override CFG ADDR only in Test Mode)
            s_uiTestSnap.t8LiveFlags = ICM_T8_LIVE_IGN_VALID | ICM_T8_LIVE_KNK_VALID |
                                       ICM_T8_LIVE_MIS_VALID | ICM_T8_LIVE_POLL_ACTIVE;
            s_uiTestSnap.t8IgnDegX10 = static_cast<int16_t>(lroundf(-100.0f + n01 * 200.0f));
            s_uiTestSnap.iatValid    = ((testCycleIdx & 1U) == 0U);
            s_uiTestSnap.iatC        = static_cast<int16_t>(lroundf(16.0f + n01 * 47.0f)); // 61..145 F (< 165 F)
            const uint16_t ramp09    = static_cast<uint16_t>(lroundf(n01 * 9.0f));
            for (uint8_t c = 0U; c < 4U; ++c) {
                s_uiTestSnap.t8KnkCnt[c]   = static_cast<uint16_t>(g_ui.knkBase[c] + ((ramp09 + c) % 10U));
                s_uiTestSnap.t8MissfCnt[c] = static_cast<uint16_t>(g_ui.misBase[c] + ((ramp09 + 3U - c) % 10U));
            }
        }

        const VehicleStateSnapshot& st = testMode ? s_uiTestSnap : rawSt;

        // Dynamic FPS tier by live state:
        //   LOG_OFF & PT_OFF = 60 FPS (16 ms, uncapped when active), LOG_IBUS = 20 FPS (50 ms),
        //   LOG_PBUS/LOG_BOTH = 10 FPS (100 ms), PASSTHROUGH = 5 FPS (200 ms)
        uint64_t minRenderPeriodUs = 16000ULL;
        uint8_t  targetFps         = 60U;
        if (st.ptMode != PT_OFF || isFlashSafeActive() || flasherBusSessionActive()) {
            minRenderPeriodUs = 200000ULL;
            targetFps         = 5U;
        } else if (st.loggingMode == LOG_PBUS || st.loggingMode == LOG_BOTH) {
            minRenderPeriodUs = 100000ULL;
            targetFps         = 10U;
        } else if (st.loggingMode == LOG_IBUS) {
            minRenderPeriodUs = 50000ULL;
            targetFps         = 20U;
        }
        g_ui.targetFpsTier = targetFps;

        if (targetFps != prevPerfTierFps) {
            prevPerfTierFps        = targetFps;
            hasPerfSample          = false;
            prevRenderEndUs        = 0ULL;
            avgInterFrameUs        = minRenderPeriodUs;
            g_ui.measuredFpsX10    = static_cast<uint16_t>(targetFps) * 10U;
            g_ui.freeIntHeapBytes  = static_cast<uint32_t>(heap_caps_get_free_size(MALLOC_CAP_INTERNAL));
            UiPerfStats pf{};
            pf.measuredFpsX10     = g_ui.measuredFpsX10;
            pf.targetFps          = targetFps;
            pf.backpressurePaused = g_ui.lcdBackpressurePaused;
            pf.avgDrawUs          = g_ui.avgDrawUs;
            pf.avgDmaWaitUs       = g_ui.avgDmaWaitUs;
            pf.avgMutexUs         = g_ui.avgMutexUs;
            pf.avgStripsSentX10   = g_ui.avgStripsSentX10;
            pf.totalStrips        = g_displayHw.stripCount();
            pf.spiHz              = LCD_SPI_WRITE_FREQ;
            pf.freeIntHeapBytes   = g_ui.freeIntHeapBytes;
            setUiPerfStats(pf);
        }

        // PSRAM Ring Backpressure Safety Valve (>60% skips LCD SPI2 pushes until <30%)
        const bool loggingActive = (st.loggingMode != LOG_OFF) || isSdLoggingActive();
        if (loggingActive) {
            const uint8_t ringFill = getMaxLogRingFillPct();
            if (!g_ui.lcdBackpressurePaused && ringFill > 60U) {
                g_ui.lcdBackpressurePaused = true;
            } else if (g_ui.lcdBackpressurePaused && ringFill < 30U) {
                g_ui.lcdBackpressurePaused = false;
                markDirtyAll();
            }
        } else if (g_ui.lcdBackpressurePaused) {
            g_ui.lcdBackpressurePaused = false;
            markDirtyAll();
        }

        if (!g_ui.dateTimeInit && st.rtcStat >= 1U) {
            g_ui.editYear     = (st.rtcYear >= 2020U) ? st.rtcYear : 2026U;
            g_ui.editMonth    = (st.rtcMonth >= 1U && st.rtcMonth <= 12U) ? st.rtcMonth : 1U;
            g_ui.editDay      = (st.rtcDay >= 1U && st.rtcDay <= 31U) ? st.rtcDay : 1U;
            g_ui.editHour     = (st.rtcHour >= 0) ? static_cast<uint8_t>(st.rtcHour) : 12U;
            g_ui.editMinute   = (st.rtcMin >= 0)  ? static_cast<uint8_t>(st.rtcMin)  : 0U;
            clampEditDay();
            g_ui.dateTimeInit = true;
        }

        // Ignition / 0x060 standby & bench idle backlight sleep state machine
        const bool carAwake = testMode || (rawSt.powerMode != ICM_PWR_SLEEP_OFF) || (rawSt.ign060Word != 0U);
        if (carAwake) {
            g_ui.seenCarAwake       = true;
            g_ui.standbySleeping    = false;
            g_ui.standbyWakeUntilMs = 0U;
            g_ui.lastUserActivityMs = nowMs;
        } else {
            if (g_ui.prevCarAwake) {
                // 0x060 -> 00 00 shutdown edge: immediately commit NVS & enter standby sleep
                if (g_ui.nvsDirty) {
                    writeAllSettingsNvsNow();
                }
                stopLaunchCrank(nowMs, false);
                g_ui.standbySleeping    = true;
                g_ui.standbyWakeUntilMs = 0U;
                g_ui.tempWakeUntilMs    = 0U;
            } else {
                const uint32_t idleElapsedMs = (g_ui.lastUserActivityMs != 0U)
                                                   ? (nowMs - g_ui.lastUserActivityMs)
                                                   : ICM_STANDBY_WAKE_MS;
                const bool recentUserWake    = (g_ui.lastUserActivityMs != 0U) &&
                                               (idleElapsedMs < ICM_STANDBY_WAKE_MS);
                if ((rawSt.powerFlags & ICM_PWR_FLG_SID_SLEEPING) != 0U) {
                    g_ui.standbySleeping = true;
                    if (recentUserWake && g_ui.standbyWakeUntilMs == 0U) {
                        g_ui.standbyWakeUntilMs = (g_ui.lastUserActivityMs + ICM_STANDBY_WAKE_MS) | 1UL;
                    }
                } else {
                    const uint32_t noCarTimeoutMs = rawSt.ibusOk ? ICM_IDLE_SLEEP_MS : ICM_STANDBY_WAKE_MS;
                    if (!g_ui.standbySleeping && rawSt.rpm == 0U && rawSt.ptMode == PT_OFF &&
                        idleElapsedMs >= noCarTimeoutMs) {
                        g_ui.standbySleeping = true;
                    }
                }
            }
        }
        g_ui.prevCarAwake = carAwake;
        if (st.powerMode != ICM_PWR_SLEEP_OFF) {
            g_ui.wakeOverride = false;
        }

        // Keep local SID page & Speed Warn enable mirrors synced if changed externally (e.g. USB CLI or SID SELECT)
        if (static_cast<int32_t>(nowMs - g_ui.sidBtnFlashUntilMs) >= 0) {
            if (st.sidPage < ICM_SID_PAGE_COUNT && st.sidPage != g_ui.uiSidPage) {
                g_ui.uiSidPage     = st.sidPage;
                g_ui.rowsNeedCheck = true;
            }
        }
        // Speed Warn ON/OFF: adopt the renderer state ONLY on a real change edge (SID SELECT / CLI).
        // A plain mismatch compare raced the boot push (snapshot default vs NVS value) and could
        // silently flip a user's saved OFF back to ON and persist it.
        {
            static bool s_spdEnSeen = false;
            static bool s_prevSnapSpdEn = false;
            if (!s_spdEnSeen) {
                s_spdEnSeen     = true;
                s_prevSnapSpdEn = st.sidSpeedWarnEnabled;
            } else if (st.sidSpeedWarnEnabled != s_prevSnapSpdEn) {
                s_prevSnapSpdEn = st.sidSpeedWarnEnabled;
                if (st.sidSpeedWarnEnabled != g_ui.sidSpeedWarnEnabled) {
                    g_ui.sidSpeedWarnEnabled = st.sidSpeedWarnEnabled;
                    g_ui.rowsNeedCheck       = true;
                    scheduleNvsSave(nowMs);
                }
            }
        }

        // Delta-time smooth Boost Meter EMA animation
        bool boostAnimating = false;
        if (testMode) {
            g_ui.dispBoostPsi = st.boostPsi;
            boostAnimating    = true;
        } else {
            const float boostDiff = rawSt.boostPsi - g_ui.dispBoostPsi;
            if (fabsf(boostDiff) > 0.03f) {
                const float alphaB = 1.0f - expf(-14.0f * dtSec);
                g_ui.dispBoostPsi += boostDiff * alphaB;
                boostAnimating     = true;
            } else if (g_ui.dispBoostPsi != rawSt.boostPsi) {
                g_ui.dispBoostPsi = rawSt.boostPsi;
            }
        }

        // Push NVS-persisted settings to C6_2 / C6_1 on initial connect or node reboot/reconnect
        if (rawSt.c2LinkOk && (!g_ui.prevC2LinkOk || !g_ui.pushedBootPrefsC2 || rawSt.c2BootSeq != g_ui.lastSyncedC2BootSeq)) {
            g_ui.pushedBootPrefsC2   = true;
            g_ui.lastSyncedC2BootSeq = rawSt.c2BootSeq;
            g_ui.lastC2ResyncTxMs    = nowMs;
            if ((g_ui.busTxFlags & ICM_BUSTX_ICM2_PERIODIC) != 0U) {
                sendDashButton(ICM_BTN_NIGHT_PANEL,
                               g_ui.nightPanel ? ICM_BTN_ACT_PRESS : ICM_BTN_ACT_RELEASE,
                               0U, g_ui.manualBrt);
                sendCustom310();
            }
            sendSpecialCfg();
        }
        if (rawSt.c1LinkOk && (!g_ui.prevC1LinkOk || !g_ui.pushedBootPrefsC1 || rawSt.c1BootSeq != g_ui.lastSyncedC1BootSeq)) {
            g_ui.pushedBootPrefsC1   = true;
            g_ui.lastSyncedC1BootSeq = rawSt.c1BootSeq;
            sendSidAction(SID_ACT_SET_PAGE, g_ui.uiSidPage);
            sendSidAction(SID_ACT_SET_SPEED_WARN, g_ui.sidSpeedWarnMph);
            sendSidSpeedWarnEnable(g_ui.sidSpeedWarnEnabled);
            sendSidAction(SID_ACT_SYNC_PREFS);
            sendSpecialCfg();
        }
        if ((rawSt.c2LinkOk && !g_ui.prevC2LinkOk) ||
            (rawSt.c1LinkOk && !g_ui.prevC1LinkOk) ||
            (!g_ui.pushedBootSpecial && (rawSt.c2LinkOk || rawSt.c1LinkOk))) {
            g_ui.pushedBootSpecial = true;
            sendSpecialCfg();
        }
        g_ui.prevC2LinkOk = rawSt.c2LinkOk;
        g_ui.prevC1LinkOk = rawSt.c1LinkOk;

        // Clear local Launch cooldown once expired
        if (g_ui.launchCooldownUntilMs != 0U &&
            static_cast<int32_t>(nowMs - g_ui.launchCooldownUntilMs) >= 0) {
            g_ui.launchCooldownUntilMs = 0U;
        }

        // PUSH START auto-display + hard S3-side safety interlocks (disabled in DEBUG, PASSTHROUGH & wake lockout)
        const bool pushEnabled  = (g_ui.debugMode == ICM_DBG_OFF || g_ui.debugMode == ICM_DBG_ON_FAKE) &&
                                  ((g_ui.specialFlags & ICM_SPEC_PUSH_START) != 0U);
        const bool flashSafe    = (rawSt.ptMode != PT_OFF) || isFlashSafeActive() ||
                                  flasherBusSessionActive() || flasherUiKeepAwake() ||
                                  usbSdAppIsActive();
        const bool keyOn        = (rawSt.powerMode >= ICM_PWR_IGN_ON) && ((rawSt.statusBits & ICM_TEL_IGN_ON) != 0U);
        const bool hbFresh      = (rawSt.c2LastRxMs != 0U && (nowMs - rawSt.c2LastRxMs) <= 1800UL) &&
                                  (rawSt.c1LastRxMs != 0U && (nowMs - rawSt.c1LastRxMs) <= 1800UL);
        const bool crankLinksOk = rawSt.c2LinkOk && rawSt.c1LinkOk && rawSt.ibusOk && rawSt.pbusOk && hbFresh &&
                                  ((rawSt.crankStatus & ICM_CRANK_ST_SEEN_110) != 0U);
        if (!keyOn) {
            g_ui.launchDismissedKeyCycle = false;
        }
        if (g_ui.launchHolding) {
            if (!pushEnabled || flashSafe || !keyOn || !crankLinksOk || g_ui.screenBlanked) {
                stopLaunchCrank(nowMs, false);
            } else if (rawSt.rpm > PUSH_START_RPM_CUTOFF) {
                stopLaunchCrank(nowMs, true);
                showToast("STARTED >300 RPM");
            } else if ((nowMs - g_ui.launchHoldStartMs) >= PUSH_START_MAX_CRANK_MS) {
                stopLaunchCrank(nowMs, true);
                showToast("4.0S CRANK LIMIT");
            } else if ((nowMs - g_ui.launchLastCmdMs) >= PUSH_START_CMD_PERIOD_MS) {
                g_ui.launchLastCmdMs = nowMs;
                sendCrankCmd(ICM_CRANK_HOLD);
            }
        }

        const bool hideByRpm = (rawSt.rpm > PUSH_START_RPM_CUTOFF) || (!g_ui.launchHolding && rawSt.rpm > 0U);
        const bool wantLaunchOverlay = pushEnabled && !flashSafe && keyOn && crankLinksOk &&
                                       !hideByRpm && !g_ui.launchDismissedKeyCycle;
        if (wantLaunchOverlay != g_ui.launchOverlayActive) {
            if (!wantLaunchOverlay) {
                stopLaunchCrank(nowMs, false);
            }
            g_ui.launchOverlayActive = wantLaunchOverlay;
            syncTouchModeForCurrentScreen();
        }

        // Keep C6_2 / vehicle state synced to S3 NVS-persisted settings whenever ICM2 I-Bus TX is active
        if (rawSt.c2LinkOk &&
            ((g_ui.busTxFlags & ICM_BUSTX_ICM2_PERIODIC) != 0U) &&
            (nowMs - g_ui.lastC2ResyncTxMs) >= 800UL) {
            const bool needNightResync = (rawSt.nightPanel != g_ui.nightPanel);
            const bool busImp          = (rawSt.dashFbFlags & ICM_DFB_UNIT_IMPERIAL) != 0U;
            const bool wantImp         = (g_ui.unitModeIdx != 0U);
            const uint8_t busLock      = (rawSt.dashFbFlags & ICM_DFB_LOCK_DRV_FIRST) ? 1U : 0U;
            const bool need310Resync   = (busImp != wantImp) || (busLock != g_ui.lockModeIdx);
            if (needNightResync) {
                sendDashButton(ICM_BTN_NIGHT_PANEL,
                               g_ui.nightPanel ? ICM_BTN_ACT_PRESS : ICM_BTN_ACT_RELEASE,
                               0U, g_ui.manualBrt);
            }
            if (need310Resync) {
                sendCustom310();
            }
            if (needNightResync || need310Resync) {
                g_ui.lastC2ResyncTxMs = nowMs;
            }
        }

        // Over-Temp Guard hysteresis (240 F trip / 238 F clear; IAT 165 F trip / 155 F clear)
        const bool otGuardOn = (g_ui.dispGuardFlags & ICM_DISP_OVERTEMP_GUARD) != 0U;
        const int16_t cltF = (rawSt.coolantC > -60) ? static_cast<int16_t>(cToF(rawSt.coolantC)) : -99;
        const int16_t iatF = (rawSt.iatValid && rawSt.iatC > -60) ? static_cast<int16_t>(cToF(rawSt.iatC)) : -99;
        const bool prevCltHot = g_ui.overTempCoolantHot;
        const bool prevIatHot = g_ui.overTempIatHot;
        if (!otGuardOn) {
            g_ui.overTempCoolantHot = false;
            g_ui.overTempIatHot     = false;
            g_ui.overTempAcked      = false;
        } else {
            if (cltF >= COOLANT_WARN_F) g_ui.overTempCoolantHot = true;
            else if (cltF > -60 && cltF < COOLANT_CLEAR_F) g_ui.overTempCoolantHot = false;
            else if (!rawSt.pbusOk && !rawSt.ibusOk) g_ui.overTempCoolantHot = false;

            if (iatF >= IAT_WARN_F) g_ui.overTempIatHot = true;
            else if (iatF > -60 && iatF < IAT_CLEAR_F) g_ui.overTempIatHot = false;
            else if (!rawSt.pbusOk) g_ui.overTempIatHot = false;
        }
        if ((g_ui.overTempCoolantHot && !prevCltHot) || (g_ui.overTempIatHot && !prevIatHot)) {
            g_ui.overTempAcked = false;
        }
        if (!g_ui.overTempCoolantHot && !g_ui.overTempIatHot) {
            g_ui.overTempAcked = false;
        }
        if (g_ui.overTempCoolantHot != prevCltHot ||
            g_ui.overTempIatHot != prevIatHot ||
            (g_ui.overTempCoolantHot && cltF != g_ui.overTempLastCltF) ||
            (g_ui.overTempIatHot && iatF != g_ui.overTempLastIatF)) {
            g_ui.overTempLastCltF = cltF;
            g_ui.overTempLastIatF = iatF;
            sendOverTempSidAction(g_ui.overTempCoolantHot, g_ui.overTempIatHot, cltF, iatF);
        }

        // Over-Temp Guard immediate wake override (even if standby/Night/Reverse blanked)
        const bool overTempNow = (g_ui.overTempCoolantHot || g_ui.overTempIatHot) &&
                                 ((g_ui.dispGuardFlags & ICM_DISP_OVERTEMP_GUARD) != 0U);
        if (overTempNow && g_ui.screenBlanked) {
            g_ui.screenBlanked = false;
            setTouchScreenBlanked(false);
        }

        // Immediate SD alert / DTC export notifications
        if (rawSt.loggingMode != LOG_OFF && rawSt.sdAlert != SD_ALERT_NONE && rawSt.sdAlert != g_ui.prevSdAlert) {
            if (rawSt.sdAlert == SD_ALERT_MISSING)         showToast("ALERT: NO SD CARD!", 2500UL);
            else if (rawSt.sdAlert == SD_ALERT_WRITE_FAIL) showToast("ALERT: SD WRITE ERR!", 2500UL);
            else if (rawSt.sdAlert == SD_ALERT_FULL)       showToast("ALERT: SD CARD FULL!", 2500UL);
            else if (rawSt.sdAlert == SD_ALERT_DROPS)      showToast("ALERT: LOG DROPS!", 2500UL);
        }
        g_ui.prevSdAlert = rawSt.sdAlert;

        if (rawSt.dtcSaveSeq != g_ui.lastDtcSaveSeq) {
            g_ui.lastDtcSaveSeq = rawSt.dtcSaveSeq;
            if (rawSt.dtcLastSavedOk) {
                showToast("CSV SAVED", 1800UL);
            } else {
                showToast("DTC SD SAVE ERR", 2200UL);
            }
        }

        const TrunkTxFeedback trkFb = dashCanCtrlConsumeTrunkFeedback();
        if (trkFb == TRUNK_FB_SENT_OK) {
            showToast("TRUNK SENT", 1600UL);
        } else if (trkFb == TRUNK_FB_ERR_OFFLINE) {
            showToast("ERR: BUS OFFLINE", 2000UL);
            markDirtySidDock();
        }

        // Keep 15s idle/standby timer fresh while a finger or physical button stays held
        if (!g_ui.screenBlanked && isTouchOrButtonHeldNow()) {
            g_ui.lastUserActivityMs = nowMs;
            if (!carAwake || g_ui.standbySleeping) {
                g_ui.standbyWakeUntilMs = (nowMs + ICM_STANDBY_WAKE_MS) | 1UL;
            }
            if (g_ui.tempWakeUntilMs != 0U ||
                ((g_ui.dispGuardFlags & (ICM_DISP_NIGHT_SCR_OFF | ICM_DISP_REV_SCR_OFF)) != 0U)) {
                g_ui.tempWakeUntilMs = (nowMs + ICM_SCREEN_WAKE_MS) | 1UL;
            }
        }

        // Process touch / physical button navigation events
        NavEvent ev{};
        while (popNavEvent(ev)) {
            g_ui.lastUserActivityMs = nowMs;
            const ScreenId scr = curFrame().screen;

            // First touch / physical button wakes blanked/sleeping display ONLY (swallowed until release + 300ms)
            if (ev.type == NAV_WAKE_ONLY || g_ui.screenBlanked) {
                g_ui.wakeOverride       = true;
                g_ui.tempWakeUntilMs    = (nowMs + ICM_SCREEN_WAKE_MS) | 1UL;
                g_ui.standbyWakeUntilMs = (nowMs + ICM_STANDBY_WAKE_MS) | 1UL;
                g_ui.screenBlanked      = false;
                setTouchScreenBlanked(false);
                g_ui.uiWakeGraceUntilMs = (nowMs + ICM_TOUCH_WAKE_GRACE_MS) | 1UL;
                g_ui.scrollVel              = 0.0f;
                g_ui.touchDragging          = false;
                g_ui.touchStartedInFooterNav= false;
                g_ui.touchClearHeld         = false;
                g_ui.touchSelectHeld        = false;
                g_ui.clearPressed           = false;
                g_ui.selectPressed          = false;
                g_ui.clearHighlightUntilMs  = 0U;
                g_ui.selectHighlightUntilMs = 0U;
                g_ui.activeSlider           = -1;
                g_ui.rightNavHolding        = false;
                g_ui.rightNavClearFired     = false;
                g_ui.rightEdgeHolding       = false;
                g_ui.rightEdgeClearFired    = false;
                g_ui.swallowFooterRightTap  = false;
                g_ui.swallowTopToastTap     = false;
                g_ui.menuAutoCenterActive   = false;
                g_ui.shortListDragPx        = 0.0f;
                releaseAllMomentaryControls(nowMs, false, nullptr);
                continue;
            }

            // Refresh active 15s wake windows on any follow-up touch/button event (including during grace/hold)
            if (!carAwake || g_ui.standbySleeping) {
                g_ui.standbyWakeUntilMs = (nowMs + ICM_STANDBY_WAKE_MS) | 1UL;
            }
            if (g_ui.tempWakeUntilMs != 0U ||
                ((g_ui.dispGuardFlags & (ICM_DISP_NIGHT_SCR_OFF | ICM_DISP_REV_SCR_OFF)) != 0U)) {
                g_ui.tempWakeUntilMs = (nowMs + ICM_SCREEN_WAKE_MS) | 1UL;
            }

            if (isTouchWakeLockoutActive() ||
                (g_ui.uiWakeGraceUntilMs != 0U &&
                 static_cast<int32_t>(nowMs - g_ui.uiWakeGraceUntilMs) < 0)) {
                continue;
            }

            if (g_ui.tech2ConfirmOpen || g_ui.tech2Rebooting) {
                if (!g_ui.tech2Rebooting) {
                    const bool inCancel = (ev.x >= T2_MODAL_CANCEL_X && ev.x <= (T2_MODAL_CANCEL_X + T2_MODAL_BTN_W) &&
                                           ev.y >= T2_MODAL_BTN_Y && ev.y <= (T2_MODAL_BTN_Y + T2_MODAL_BTN_H)) ||
                                          (ev.y >= (FOOT_BTN_Y - 2) && ev.x <= (FOOT_BACK_X + FOOT_BACK_W + 4));
                    const bool inOk     = (ev.x >= T2_MODAL_OK_X && ev.x <= (T2_MODAL_OK_X + T2_MODAL_BTN_W) &&
                                           ev.y >= T2_MODAL_BTN_Y && ev.y <= (T2_MODAL_BTN_Y + T2_MODAL_BTN_H)) ||
                                          (ev.y >= (FOOT_BTN_Y - 2) && ev.x >= (FOOT_NEXT_X - 4));
                    switch (ev.type) {
                        case NAV_BACK:
                            triggerClearHighlightFlash(nowMs);
                            cancelTech2ConfirmModal();
                            break;
                        case NAV_ENTER:
                            triggerSelectHighlightFlash(nowMs);
                            confirmTech2Reboot(nowMs);
                            break;
                        case NAV_TOUCH_DOWN:
                            g_ui.touchClearHeld  = inCancel;
                            g_ui.touchSelectHeld = inOk;
                            if (inCancel) triggerClearHighlightFlash(nowMs);
                            if (inOk)     triggerSelectHighlightFlash(nowMs);
                            break;
                        case NAV_TOUCH_MOVE:
                            if (!inCancel) g_ui.touchClearHeld  = false;
                            if (!inOk)     g_ui.touchSelectHeld = false;
                            break;
                        case NAV_TOUCH_UP:
                            g_ui.touchClearHeld  = false;
                            g_ui.touchSelectHeld = false;
                            break;
                        case NAV_TAP:
                            g_ui.touchClearHeld  = false;
                            g_ui.touchSelectHeld = false;
                            if (inCancel) {
                                triggerClearHighlightFlash(nowMs);
                                cancelTech2ConfirmModal();
                            } else if (inOk) {
                                triggerSelectHighlightFlash(nowMs);
                                confirmTech2Reboot(nowMs);
                            }
                            break;
                        default:
                            break;
                    }
                }
                continue;
            }

            // espTECH32 > FLASHER: confirmation modal / live progress own every nav event
            if (flasherUiCapturesNav(scr)) {
                flasherUiHandleNav(ev, nowMs, rawSt);
                continue;
            }

            if (g_ui.launchOverlayActive) {
                const bool inLaunchBtn = (ev.x >= LAUNCH_BTN_X && ev.x <= (LAUNCH_BTN_X + LAUNCH_BTN_W) &&
                                          ev.y >= LAUNCH_BTN_Y && ev.y <= (LAUNCH_BTN_Y + LAUNCH_BTN_H));
                const bool inCooldown  = ((st.crankStatus & ICM_CRANK_ST_COOLDOWN) != 0U) ||
                                         (g_ui.launchCooldownUntilMs != 0U &&
                                          static_cast<int32_t>(nowMs - g_ui.launchCooldownUntilMs) < 0);
                switch (ev.type) {
                    case NAV_BACK:
                        stopLaunchCrank(nowMs, false);
                        g_ui.launchDismissedKeyCycle = true;
                        g_ui.launchOverlayActive     = false;
                        g_ui.depth                   = 1U;
                        g_ui.stack[0]                = { SCR_HOME, 0, 0.0f };
                        syncTouchModeForCurrentScreen();
                        showToast("LAUNCH DISMISSED");
                        break;

                    case NAV_TOUCH_DOWN:
                        if (ev.y >= UI_BODY_BOT && ev.x < 160) {
                            stopLaunchCrank(nowMs, false);
                            g_ui.launchDismissedKeyCycle = true;
                            g_ui.launchOverlayActive     = false;
                            g_ui.depth                   = 1U;
                            g_ui.stack[0]                = { SCR_HOME, 0, 0.0f };
                            syncTouchModeForCurrentScreen();
                            showToast("LAUNCH DISMISSED");
                        } else if (inLaunchBtn && pushEnabled && !flashSafe && keyOn && crankLinksOk &&
                                   rawSt.rpm == 0U && !inCooldown && !isTouchWakeLockoutActive()) {
                            g_ui.launchHolding     = true;
                            g_ui.launchHoldStartMs = nowMs;
                            g_ui.launchLastCmdMs   = nowMs;
                            sendCrankCmd(ICM_CRANK_HOLD);
                        }
                        break;

                    case NAV_TOUCH_MOVE:
                        if (g_ui.launchHolding && !inLaunchBtn) {
                            stopLaunchCrank(nowMs, false);
                        }
                        break;

                    case NAV_TOUCH_UP:
                        stopLaunchCrank(nowMs, false);
                        break;

                    default:
                        break;
                }
                continue;
            }

            const bool swNav = isSwipeNavActive(scr, scr == SCR_SPECIAL_PASSTHROUGH && st.ptMode != PT_OFF);
            switch (ev.type) {
                case NAV_BACK:
                    if ((ev.x != 0 || ev.y != 0) && g_ui.touchStartedInFooterNav) {
                        break;
                    }
                    g_ui.rightEdgeHolding    = false;
                    g_ui.rightEdgeClearFired = false;
                    if (ev.isSwipe && swNav) {
                        g_ui.leftEdgeGlowUntilMs = (nowMs + SWIPE_EDGE_GLOW_MS) | 1UL;
                        emitUiAudioTick(false);
                    }
                    triggerClearHighlightFlash(nowMs);
                    releaseAllMomentaryControls(nowMs, false, nullptr);
                    if ((g_ui.overTempCoolantHot || g_ui.overTempIatHot) && !g_ui.overTempAcked) {
                        g_ui.overTempAcked = true;
                        sendSidAction(SID_ACT_CLEAR);
                        showToast("OVER-TEMP ACKED");
                    } else if (scr == SCR_SPECIAL_PASSTHROUGH && st.ptMode != PT_OFF) {
                        showToast("HOLD [6] 1.5S TO EXIT");
                    } else if (scr == SCR_USB_SD_DRIVE) {
                        handleUsbSdExitAction(nowMs);
                    } else if (scr == SCR_GOCAN_DTC && curFrame().selectedIdx > 0) {
                        curFrame().selectedIdx--;
                        ensureSelectionVisible(SCR_GOCAN_DTC, 0);
                    } else if (scr == SCR_HOME && g_ui.depth <= 1U &&
                               ((ev.x == 0 && ev.y == 0) || (ev.isSwipe && swNav))) {
                        handleHomeBackTap(nowMs, ev.isSwipe);
                    } else {
                        popScreen();
                    }
                    break;

                case NAV_BACK_LONG:
                    triggerClearHighlightFlash(nowMs);
                    releaseAllMomentaryControls(nowMs, false, nullptr);
                    if (scr == SCR_SPECIAL_PASSTHROUGH && st.ptMode != PT_OFF) {
                        sendPassthroughMode(PT_OFF);
                        syncTouchModeForCurrentScreen();
                        showToast("PASSTHROUGH OFF");
                    } else if (scr == SCR_USB_SD_DRIVE) {
                        handleUsbSdExitAction(nowMs);
                    }
                    break;

                case NAV_ENTER:
                    if ((ev.x != 0 || ev.y != 0) && g_ui.touchStartedInFooterNav) {
                        break;
                    }
                    g_ui.rightEdgeHolding    = false;
                    g_ui.rightEdgeClearFired = false;
                    if (ev.isSwipe && swNav) {
                        g_ui.rightEdgeGlowUntilMs = (nowMs + SWIPE_EDGE_GLOW_MS) | 1UL;
                        emitUiAudioTick(false);
                    }
                    triggerSelectHighlightFlash(nowMs);
                    releaseAllMomentaryControls(nowMs, false, nullptr);
                    activateSelectedRow(rawSt);
                    break;

                case NAV_TAP:
                    if (g_ui.swallowTopToastTap || g_ui.swallowFooterRightTap) {
                        g_ui.swallowTopToastTap    = false;
                        g_ui.swallowFooterRightTap = false;
                    } else {
                        handleTap(ev.x, ev.y, rawSt);
                    }
                    break;

                case NAV_TOUCH_DOWN: {
                    g_ui.swallowTopToastTap       = false;
                    g_ui.swallowFooterRightTap    = false;
                    const bool inBottomBack       = !swNav && (ev.y >= (FOOT_BTN_Y - 2)) && (ev.x <= (FOOT_BACK_X + FOOT_BACK_W + 4));
                    const bool inBottomNext       = !swNav && (ev.y >= (FOOT_BTN_Y - 2)) && (ev.x >= (FOOT_NEXT_X - 4));
                    g_ui.touchStartedInFooterNav  = inBottomBack || inBottomNext;
                    ErrUiState errSt{};
                    getErrorUiState(nowMs, errSt);
                    if (!overTempNow && !g_ui.launchOverlayActive && (st.ptMode == PT_OFF) &&
                        errSt.toastActive && ev.y >= UI_ERR_TOAST_Y && ev.y < UI_ERR_TOAST_BOT) {
                        // Active error toast overlays top 28 px strip: tap dismisses immediately and swallows tap
                        dismissActiveErrorToast(nowMs);
                        g_ui.swallowTopToastTap = true;
                        g_ui.rightNavHolding    = false;
                        g_ui.rightEdgeHolding   = false;
                        markDirtySidDock();
                        break;
                    }
                    if (inBottomBack) {
                        g_ui.touchClearHeld = true;
                        triggerClearHighlightFlash(nowMs);
                        break;
                    }
                    if (inBottomNext) {
                        g_ui.touchSelectHeld    = true;
                        g_ui.rightNavHolding    = true;
                        g_ui.rightNavClearFired = false;
                        g_ui.rightNavHoldStartMs= nowMs;
                        triggerSelectHighlightFlash(nowMs);
                        break;
                    }
                    if (g_ui.touchStartedInFooterNav) {
                        break;
                    }
                    g_ui.shortListDragPx = 0.0f;
                    if (isMenuScreen(scr) && ev.y >= listStartY(scr)) {
                        g_ui.menuAutoCenterActive = false;
                    }
                    if (scr == SCR_EXTRA_THEME) {
                        g_ui.activeSlider = hitTestThemeSlider(ev.x, ev.y);
                        if (g_ui.activeSlider >= 0) {
                            applySliderCoordinate(g_ui.activeSlider, ev.x);
                        }
                    } else if (scr == SCR_WIN_CTRL && ev.y >= UI_SUB_BODY_TOP && ev.y < effectiveBodyBot(SCR_WIN_CTRL, false)) {
                        const WinBtnId wHit = hitTestWindowControlsWidget(
                            WIN_WIDGET_SCREEN_X, WIN_WIDGET_SCREEN_Y, WIN_WIDGET_SCREEN_W, ev.x, ev.y);
                        if (wHit != WIN_BTN_NONE) {
                            curFrame().selectedIdx  = static_cast<int>(wHit);
                            g_ui.activeWinHold      = wHit;
                            g_ui.winHoldCommitted   = true;
                            g_ui.winHoldDownMs      = nowMs;
                            g_ui.winHoldLastTxMs    = nowMs;
                            sendWindowCtrl(wHit, true);
                        }
                    } else if (scr == SCR_DASH_CTRL && dashOpenAreaContains(ev.x, ev.y)) {
                        const int scrollY = static_cast<int>(lroundf(curFrame().scrollPx));
                        const int winY    = UI_SUB_BODY_TOP + DASH_WIN_OFFSET_Y - scrollY;
                        const WinBtnId wHit = hitTestWindowControlsWidget(10, winY, 446, ev.x, ev.y);
                        if (wHit != WIN_BTN_NONE) {
                            curFrame().selectedIdx  = 7 + static_cast<int>(wHit);
                            g_ui.activeWinHold      = wHit;
                            g_ui.winHoldCommitted   = false; // 75 ms scroll disambiguation on scrollable Dash Controls
                            g_ui.winHoldDownMs      = nowMs;
                            g_ui.winHoldLastTxMs    = 0U;
                        } else {
                            const DashCtrlHitId dHit = hitTestDashControls(scrollY, ev.x, ev.y);
                            if (dHit == DASH_HIT_START) {
                                curFrame().selectedIdx = 11;
                                const bool busBusy = (rawSt.ptMode != PT_OFF) || isFlashSafeActive() ||
                                                     flasherBusSessionActive() || flasherUiKeepAwake() ||
                                                     usbSdAppIsActive();
                                if (rawSt.rpm >= CRANK_RPM_CUTOFF) {
                                    showToast("ENGINE RUNNING");
                                } else if (rawSt.rpm != 0U && !testMode) {
                                    showToast("RPM NOT ZERO");          // $AE START only with engine_rpm == 0
                                } else if (busBusy) {
                                    showToast("BUS BUSY");
                                } else if (g_ui.debugMode == ICM_DBG_ON_PASSIVE && !testMode) {
                                    showToast("PASSIVE: NO TX");        // Passive = zero frames on P-Bus
                                } else if (dashStartAeReadiness() == START_AE_NEED_CPID && !testMode) {
                                    showToast("SET AE CPID", 2000UL);   // starter_ae.cpid == 0x00: transmit nothing
                                } else if (dashStartAeReadiness() == START_AE_DISABLED && !testMode) {
                                    showToast("AE START OFF", 2000UL);  // starter_ae.enabled == false
                                } else if (!rawSt.c1LinkOk && !testMode) {
                                    icm2_notify_error(ERR_SRC_C6_LINK, CRANK_PBUS_CAN_ID, "C6_1 P-BUS OFFLINE", true);
                                    showToast("ERR: BUS OFFLINE", 2000UL);
                                    markDirtySidDock();
                                } else {
                                    g_ui.dashStartTouchDown = true;
                                    g_ui.dashStartCommitted = false;
                                    g_ui.dashStartTimedOut  = false;
                                    g_ui.dashStartDownMs    = nowMs;
                                }
                            } else if (dHit == DASH_HIT_TRUNK) {
                                curFrame().selectedIdx = 12;
                                g_ui.activeDashHold    = DASH_HIT_TRUNK;
                                g_ui.dashHoldStartMs   = nowMs;
                                g_ui.dashClear3sFired  = false;
                                g_ui.dashHoldNextRepMs = 0U;
                            } else if (dHit != DASH_HIT_NONE) {
                                curFrame().selectedIdx = static_cast<int>(dHit);
                                g_ui.activeDashHold    = dHit;
                                g_ui.dashHoldStartMs   = nowMs;
                                g_ui.dashClear3sFired  = false;
                                g_ui.dashHoldNextRepMs = 0U;
                                if (dHit == DASH_HIT_ESP) {
                                    sendDashButton(ICM_BTN_ESP_OFF, ICM_BTN_ACT_PRESS, 0U);
                                    g_ui.espTxVisUntilMs = nowMs + 350UL;
                                } else if (dHit == DASH_HIT_CLEAR) {
                                    sendDashButton(ICM_BTN_CLEAR, ICM_BTN_ACT_PRESS, 0U);
                                    g_ui.clearTxVisUntilMs = nowMs + 350UL;
                                } else if (dHit == DASH_HIT_SELECT) {
                                    sendDashButton(ICM_BTN_SELECT, ICM_BTN_ACT_PRESS, 0U);
                                    g_ui.selectTxVisUntilMs = nowMs + 350UL;
                                } else if (dHit == DASH_HIT_BRT_DOWN) {
                                    g_ui.manualBrt = (g_ui.manualBrt >= 47U) ? static_cast<uint8_t>(g_ui.manualBrt - 12U) : 35U;
                                    sendDashButton(ICM_BTN_BRT_DOWN, ICM_BTN_ACT_PRESS, 0U, g_ui.manualBrt);
                                    sendSidAction(SID_ACT_SYNC_PREFS);
                                    scheduleNvsSave(nowMs);
                                    g_ui.dashHoldNextRepMs = nowMs + 320UL;
                                } else if (dHit == DASH_HIT_BRT_UP) {
                                    g_ui.manualBrt = (g_ui.manualBrt <= 243U) ? static_cast<uint8_t>(g_ui.manualBrt + 12U) : 255U;
                                    sendDashButton(ICM_BTN_BRT_UP, ICM_BTN_ACT_PRESS, 0U, g_ui.manualBrt);
                                    sendSidAction(SID_ACT_SYNC_PREFS);
                                    scheduleNvsSave(nowMs);
                                    g_ui.dashHoldNextRepMs = nowMs + 320UL;
                                }
                            }
                        }
                    }
                    if (swNav && ev.y >= UI_CONTENT_TOP && ev.x >= SWIPE_EDGE_HOLD_X &&
                        g_ui.activeSlider < 0 && g_ui.activeWinHold == WIN_BTN_NONE &&
                        !g_ui.dashStartTouchDown && g_ui.activeDashHold == DASH_HIT_NONE) {
                        g_ui.rightEdgeHolding    = true;
                        g_ui.rightEdgeClearFired = false;
                        g_ui.rightEdgeHoldStartMs= nowMs;
                        g_ui.rightEdgeStartY     = ev.y;
                    }
                    break;
                }

                case NAV_TOUCH_MOVE:
                    if (g_ui.rightEdgeHolding) {
                        if (ev.x < (SWIPE_EDGE_HOLD_X - 10) || abs(ev.y - g_ui.rightEdgeStartY) > 22) {
                            g_ui.rightEdgeHolding    = false;
                            g_ui.rightEdgeClearFired = false;
                        }
                    }
                    if (g_ui.touchClearHeld) {
                        const bool inBotBack = (ev.y >= (FOOT_BTN_Y - 2)) && (ev.x <= (FOOT_BACK_X + FOOT_BACK_W + 4));
                        if (!inBotBack) {
                            g_ui.touchClearHeld = false;
                        }
                    }
                    if (g_ui.touchSelectHeld || g_ui.rightNavHolding) {
                        const bool inBotNext = (ev.y >= (FOOT_BTN_Y - 6)) && (ev.x >= (FOOT_NEXT_X - 8));
                        if (!inBotNext) {
                            if (g_ui.rightNavHolding) {
                                g_ui.rightNavHolding       = false;
                                g_ui.rightNavClearFired    = false;
                                g_ui.swallowFooterRightTap = true;
                                markDirtyFooter();
                            }
                            g_ui.touchSelectHeld = false;
                        }
                    }
                    if (scr == SCR_EXTRA_THEME && g_ui.activeSlider >= 0) {
                        applySliderCoordinate(g_ui.activeSlider, ev.x);
                    } else if (g_ui.activeWinHold != WIN_BTN_NONE) {
                        const WinBtnId held = static_cast<WinBtnId>(g_ui.activeWinHold);
                        bool stillInside = false;
                        if (scr == SCR_WIN_CTRL) {
                            stillInside = windowBtnRect(WIN_WIDGET_SCREEN_X, WIN_WIDGET_SCREEN_Y, WIN_WIDGET_SCREEN_W, held)
                                              .contains(ev.x, ev.y);
                        } else if (scr == SCR_DASH_CTRL) {
                            const int scrollY = static_cast<int>(lroundf(curFrame().scrollPx));
                            stillInside = dashOpenAreaContains(ev.x, ev.y) &&
                                          windowBtnRect(10, UI_SUB_BODY_TOP + DASH_WIN_OFFSET_Y - scrollY, 446, held).contains(ev.x, ev.y);
                        }
                        if (!stillInside) {
                            releaseAllMomentaryControls(nowMs, false, nullptr);
                        }
                    } else if (g_ui.dashStartTouchDown && scr == SCR_DASH_CTRL) {
                        const int scrollY = static_cast<int>(lroundf(curFrame().scrollPx));
                        const bool stillInside = dashOpenAreaContains(ev.x, ev.y) &&
                                                 dashCtrlRect(scrollY, DASH_HIT_START).contains(ev.x, ev.y);
                        if (!stillInside) {
                            releaseAllMomentaryControls(nowMs, false, nullptr);
                        }
                    } else if (g_ui.activeDashHold != DASH_HIT_NONE && scr == SCR_DASH_CTRL) {
                        const int scrollY = static_cast<int>(lroundf(curFrame().scrollPx));
                        const bool stillInside = dashOpenAreaContains(ev.x, ev.y) &&
                                                 dashCtrlRect(scrollY, static_cast<DashCtrlHitId>(g_ui.activeDashHold))
                                                     .contains(ev.x, ev.y);
                        if (!stillInside) {
                            releaseAllMomentaryControls(nowMs, false, nullptr);
                        }
                    }
                    break;

                case NAV_TOUCH_UP:
                    if (g_ui.rightNavHolding) {
                        const uint32_t heldMs = nowMs - g_ui.rightNavHoldStartMs;
                        const bool suppressTap = g_ui.rightNavClearFired || (heldMs >= NAV_RIGHT_TAP_MAX_MS);
                        g_ui.rightNavHolding       = false;
                        g_ui.rightNavClearFired    = false;
                        g_ui.swallowFooterRightTap = suppressTap;
                        markDirtyFooter();
                    }
                    if (g_ui.rightEdgeHolding) {
                        const uint32_t heldMs = nowMs - g_ui.rightEdgeHoldStartMs;
                        if (g_ui.rightEdgeClearFired || heldMs >= NAV_RIGHT_TAP_MAX_MS) {
                            g_ui.swallowFooterRightTap = true;
                        }
                        g_ui.rightEdgeHolding    = false;
                        g_ui.rightEdgeClearFired = false;
                    }
                    g_ui.activeSlider            = -1;
                    g_ui.touchStartedInFooterNav = false;
                    g_ui.touchClearHeld          = false;
                    g_ui.touchSelectHeld         = false;
                    releaseAllMomentaryControls(nowMs, true, &rawSt);
                    break;

                case NAV_CAROUSEL_SWIPE:
                    g_ui.rightNavHolding         = false;
                    g_ui.rightNavClearFired      = false;
                    g_ui.rightEdgeHolding        = false;
                    g_ui.rightEdgeClearFired     = false;
                    g_ui.touchStartedInFooterNav = false;
                    g_ui.touchClearHeld          = false;
                    g_ui.touchSelectHeld         = false;
                    releaseAllMomentaryControls(nowMs, false, nullptr);
                    if (scr == SCR_HOME) {
                        g_ui.lastCarouselSwipeMs = nowMs;
                        if (ev.deltaX < 0) {
                            g_ui.homeGaugeCard = static_cast<uint8_t>((g_ui.homeGaugeCard + 1U) % HOME_GAUGE_CARD_COUNT);
                        } else if (ev.deltaX > 0) {
                            g_ui.homeGaugeCard = static_cast<uint8_t>((g_ui.homeGaugeCard + HOME_GAUGE_CARD_COUNT - 1U) % HOME_GAUGE_CARD_COUNT);
                        }
                        commitSettingsNvsNow();
                        markDirtyYRange(HOME_GAUGE_Y, HOME_LIST_Y);
                    } else if (scr == SCR_FLASHER_DETAIL) {
                        g_ui.lastCarouselSwipeMs = nowMs;
                        flasherUiSwipeDetail(ev.deltaX);
                    }
                    break;

                case NAV_SCROLL_DELTA: {
                    if (g_ui.touchStartedInFooterNav) break;
                    g_ui.rightNavHolding     = false;
                    g_ui.rightEdgeHolding    = false;
                    g_ui.rightEdgeClearFired = false;
                    g_ui.touchClearHeld      = false;
                    g_ui.touchSelectHeld     = false;
                    g_ui.menuAutoCenterActive = false;
                    releaseAllMomentaryControls(nowMs, false, nullptr);
                    g_ui.touchDragging     = true;
                    g_ui.scrollVel         = 0.0f;
                    const int effCnt = (scr == SCR_GOCAN_DTC || scr == SCR_DASH_CTRL) ? 0
                                     : ((scr == s_cachedScreen) ? s_cachedRowCount : buildMenuRows(scr, st, s_tempRows, (scr == SCR_HOME) ? 8 : 24));
                    curFrame().scrollPx += ev.deltaYf;
                    clampScroll(scr, effCnt);
                    if (scr == SCR_GOCAN_DTC) {
                        const size_t dtcCnt = dtcStoreCount();
                        if (dtcCnt > 0U) {
                            const int idx = static_cast<int>((curFrame().scrollPx + 34.0f) / 66.0f);
                            curFrame().selectedIdx = constrain(idx, 0, static_cast<int>(dtcCnt) - 1);
                        }
                    } else if (isMenuScreen(scr) && effCnt > 0) {
                        const int visH     = listVisibleHeight(scr);
                        const int totalH   = listTotalHeight(scr, effCnt);
                        const float maxScr = static_cast<float>((totalH > visH) ? (totalH - visH) : 0);
                        if (effCnt > 1 && maxScr < static_cast<float>(effCnt - 1) * 14.0f) {
                            g_ui.shortListDragPx += ev.deltaYf;
                            constexpr float kShortStepPx = 26.0f;
                            while (g_ui.shortListDragPx >= kShortStepPx) {
                                g_ui.shortListDragPx -= kShortStepPx;
                                if (curFrame().selectedIdx < effCnt - 1) curFrame().selectedIdx++;
                            }
                            while (g_ui.shortListDragPx <= -kShortStepPx) {
                                g_ui.shortListDragPx += kShortStepPx;
                                if (curFrame().selectedIdx > 0) curFrame().selectedIdx--;
                            }
                        } else {
                            updateMenuSelectionFromScroll(scr, effCnt);
                        }
                    }
                    break;
                }

                case NAV_SCROLL_RELEASE:
                    g_ui.touchDragging   = false;
                    g_ui.shortListDragPx = 0.0f;
                    if (g_ui.touchStartedInFooterNav) {
                        g_ui.touchStartedInFooterNav = false;
                        break;
                    }
                    g_ui.scrollVel     = constrain(ev.velocityPxPerSec, -1800.0f, 1800.0f);
                    break;

                case NAV_OPT_ESP_OFF:
                    triggerDashSwitch(DASH_SW_ESP_OFF, rawSt);
                    break;

                case NAV_OPT_NIGHT_PANEL:
                    triggerDashSwitch(DASH_SW_NIGHT_PANEL, rawSt);
                    break;

                case NAV_OPT_CLEAR:
                    if ((g_ui.overTempCoolantHot || g_ui.overTempIatHot) && !g_ui.overTempAcked) {
                        g_ui.overTempAcked = true;
                        sendSidAction(SID_ACT_CLEAR);
                        showToast("OVER-TEMP ACKED");
                    } else {
                        triggerDashSwitch(DASH_SW_CLEAR, rawSt);
                    }
                    break;

                case NAV_OPT_CLEAR_HOLD_3S:
                    triggerDashSwitch(DASH_SW_SERVICE_RESET, rawSt);
                    break;

                case NAV_OPT_CUSTOM_MENU:
                    triggerDashSwitch(DASH_SW_CUSTOM_MENU, rawSt);
                    break;

                case NAV_OPT_MORE:
                    triggerDashSwitch(DASH_SW_MORE_AUX, rawSt);
                    break;

                default:
                    break;
            }
        }

        // espTECH32 > FLASHER: hold-to-confirm timer, engine progress polling, dirty strips
        flasherUiTick(nowMs, rawSt);

        // Hold bottom [ > ] or right screen edge (SWIPE mode) for 3.0s -> trigger SID CLEAR once; finger lift cancels early holds cleanly
        if (g_ui.rightNavHolding && !g_ui.rightNavClearFired &&
            (nowMs - g_ui.rightNavHoldStartMs) >= NAV_RIGHT_CLEAR_HOLD_MS) {
            g_ui.rightNavClearFired    = true;
            g_ui.swallowFooterRightTap = true;
            g_ui.rightNavPulseUntilMs  = (nowMs + NAV_RIGHT_DONE_PULSE_MS) | 1UL;
            if ((g_ui.overTempCoolantHot || g_ui.overTempIatHot) && !g_ui.overTempAcked) {
                g_ui.overTempAcked = true;
            }
            sendDashButton(ICM_BTN_CLEAR, ICM_BTN_ACT_MOMENTARY_PULSE, 250U);
            g_ui.clearTxVisUntilMs = nowMs + 400UL;
            sendSidAction(SID_ACT_CLEAR);
            emitUiAudioTick(true);
            showToast("SID CLEAR", 1600UL);
            markDirtyFooter();
        }
        if (g_ui.rightEdgeHolding && !g_ui.rightEdgeClearFired &&
            (nowMs - g_ui.rightEdgeHoldStartMs) >= NAV_RIGHT_CLEAR_HOLD_MS) {
            g_ui.rightEdgeClearFired   = true;
            g_ui.swallowFooterRightTap = true;
            g_ui.rightEdgePulseUntilMs = (nowMs + NAV_RIGHT_DONE_PULSE_MS) | 1UL;
            if ((g_ui.overTempCoolantHot || g_ui.overTempIatHot) && !g_ui.overTempAcked) {
                g_ui.overTempAcked = true;
            }
            sendDashButton(ICM_BTN_CLEAR, ICM_BTN_ACT_MOMENTARY_PULSE, 250U);
            g_ui.clearTxVisUntilMs = nowMs + 400UL;
            sendSidAction(SID_ACT_CLEAR);
            emitUiAudioTick(true);
            showToast("SID CLEAR", 1600UL);
        }
        if (g_ui.rightNavPulseUntilMs != 0U && static_cast<int32_t>(nowMs - g_ui.rightNavPulseUntilMs) >= 0) {
            g_ui.rightNavPulseUntilMs = 0U;
            markDirtyFooter();
        }
        if (g_ui.rightEdgePulseUntilMs != 0U && static_cast<int32_t>(nowMs - g_ui.rightEdgePulseUntilMs) >= 0) {
            g_ui.rightEdgePulseUntilMs = 0U;
        }
        if (g_ui.leftEdgeGlowUntilMs != 0U && static_cast<int32_t>(nowMs - g_ui.leftEdgeGlowUntilMs) >= 0) {
            g_ui.leftEdgeGlowUntilMs = 0U;
        }
        if (g_ui.rightEdgeGlowUntilMs != 0U && static_cast<int32_t>(nowMs - g_ui.rightEdgeGlowUntilMs) >= 0) {
            g_ui.rightEdgeGlowUntilMs = 0U;
        }

        const ScreenId curScrNow = curFrame().screen;
        if (g_ui.dashStartTouchDown || g_ui.dashStartCommitted) {
            const bool busSafeNow = (rawSt.ptMode == PT_OFF) && !isFlashSafeActive() &&
                                    !flasherBusSessionActive() && !flasherUiKeepAwake() &&
                                    !usbSdAppIsActive() && !g_ui.screenBlanked;
            const bool linkAlive  = rawSt.c1LinkOk || testMode;
            if (curScrNow != SCR_DASH_CTRL || !busSafeNow || !linkAlive || rawSt.rpm >= CRANK_RPM_CUTOFF ||
                !dashPushStartEnabled()) {
                const bool hitRpm = (rawSt.rpm >= CRANK_RPM_CUTOFF);
                stopDashStartCrank();
                if (hitRpm && curScrNow == SCR_DASH_CTRL) {
                    showToast("ENGINE RUNNING");
                }
            } else if (!g_ui.dashStartCommitted && (nowMs - g_ui.dashStartDownMs) >= 75UL) {
                g_ui.dashStartCommitted = true;
                g_ui.dashStartCommitMs  = nowMs;
                g_ui.dashStartLastCmdMs = nowMs;
                sendDashStartCmd(true);
            } else if (g_ui.dashStartCommitted && (nowMs - g_ui.dashStartCommitMs) >= MAX_CRANK_MS) {
                stopDashStartCrank();
                g_ui.dashStartTimedOut = true;
                showToast("8.0S CRANK LIMIT", 2000UL);
            } else if (g_ui.dashStartCommitted && (nowMs - g_ui.dashStartLastCmdMs) >= 50UL) {
                g_ui.dashStartLastCmdMs = nowMs;
                sendDashStartCmd(true);
            }
        }
        if (g_ui.activeWinHold != WIN_BTN_NONE) {
            if (curScrNow != SCR_WIN_CTRL && curScrNow != SCR_DASH_CTRL) {
                releaseAllMomentaryControls(nowMs, false, nullptr);
            } else if (!g_ui.winHoldCommitted && (nowMs - g_ui.winHoldDownMs) >= 75UL) {
                g_ui.winHoldCommitted = true;
                g_ui.winHoldLastTxMs  = nowMs;
                sendWindowCtrl(g_ui.activeWinHold, true);
            } else if (g_ui.winHoldCommitted && (nowMs - g_ui.winHoldLastTxMs) >= 100UL) {
                g_ui.winHoldLastTxMs = nowMs;
                sendWindowCtrl(g_ui.activeWinHold, true);
            }
        }
        if (g_ui.activeDashHold != DASH_HIT_NONE) {
            if (curScrNow != SCR_DASH_CTRL) {
                releaseAllMomentaryControls(nowMs, false, nullptr);
            } else if ((g_ui.activeDashHold == DASH_HIT_BRT_DOWN || g_ui.activeDashHold == DASH_HIT_BRT_UP) &&
                       g_ui.dashHoldNextRepMs != 0U && static_cast<int32_t>(nowMs - g_ui.dashHoldNextRepMs) >= 0) {
                if (g_ui.activeDashHold == DASH_HIT_BRT_DOWN) {
                    g_ui.manualBrt = (g_ui.manualBrt >= 47U) ? static_cast<uint8_t>(g_ui.manualBrt - 12U) : 35U;
                    sendDashButton(ICM_BTN_BRT_DOWN, ICM_BTN_ACT_PRESS, 0U, g_ui.manualBrt);
                } else {
                    g_ui.manualBrt = (g_ui.manualBrt <= 243U) ? static_cast<uint8_t>(g_ui.manualBrt + 12U) : 255U;
                    sendDashButton(ICM_BTN_BRT_UP, ICM_BTN_ACT_PRESS, 0U, g_ui.manualBrt);
                }
                sendSidAction(SID_ACT_SYNC_PREFS);
                scheduleNvsSave(nowMs);
                g_ui.dashHoldNextRepMs = nowMs + 120UL;
            } else if (g_ui.activeDashHold == DASH_HIT_CLEAR && !g_ui.dashClear3sFired &&
                       (nowMs - g_ui.dashHoldStartMs) >= 3000UL) {
                g_ui.dashClear3sFired = true;
                triggerDashSwitch(DASH_SW_SERVICE_RESET, rawSt);
            }
        }

        // Strictly dt-based kinetic scroll inertia + smooth row-snap glide
        const ScreenId curScr = curFrame().screen;
        bool scrollGliding = false;
        if (!g_ui.touchDragging && (isMenuScreen(curScr) || curScr == SCR_GOCAN_DTC || curScr == SCR_DASH_CTRL)) {
            const int effCount = (curScr == SCR_GOCAN_DTC || curScr == SCR_DASH_CTRL) ? static_cast<int>(dtcStoreCount())
                               : ((curScr == s_cachedScreen) ? s_cachedRowCount : buildMenuRows(curScr, st, s_tempRows, (curScr == SCR_HOME) ? 8 : 24));
            const int visH = (curScr == SCR_GOCAN_DTC) ? GOCAN_LIST_VIS_H
                           : ((curScr == SCR_DASH_CTRL) ? (ICM_LCD_HEIGHT - UI_SUB_BODY_TOP) : listVisibleHeight(curScr));
            const int rowH = (curScr == SCR_GOCAN_DTC) ? 66 : rowHeightForScreen(curScr);
            const int totalH = (curScr == SCR_DASH_CTRL) ? effectiveDashTotalH()
                             : ((curScr == SCR_GOCAN_DTC) ? (effCount * rowH) : listTotalHeight(curScr, effCount));
            const float maxScroll = static_cast<float>((totalH > visH) ? (totalH - visH) : 0);

            if (fabsf(g_ui.scrollVel) > 8.0f) {
                g_ui.menuAutoCenterActive = false;
                constexpr float kFriction = 4.2f;
                const float decay = expf(-kFriction * dtSec);
                curFrame().scrollPx += g_ui.scrollVel * ((1.0f - decay) / kFriction);
                g_ui.scrollVel      *= decay;
                if (curFrame().scrollPx <= 0.0f || curFrame().scrollPx >= maxScroll) {
                    g_ui.scrollVel = 0.0f;
                }
                clampScroll(curScr, effCount);
                if (isMenuScreen(curScr)) {
                    updateMenuSelectionFromScroll(curScr, effCount);
                }
                scrollGliding = true;
            } else {
                g_ui.scrollVel = 0.0f;
                if (curScr == SCR_GOCAN_DTC) {
                    const float target = constrain(roundf(curFrame().scrollPx / static_cast<float>(rowH)) * static_cast<float>(rowH), 0.0f, maxScroll);
                    const float err = target - curFrame().scrollPx;
                    if (fabsf(err) > 0.4f) {
                        curFrame().scrollPx += err * (1.0f - expf(-16.0f * dtSec));
                        clampScroll(curScr, effCount);
                        scrollGliding = true;
                    } else if (err != 0.0f) {
                        curFrame().scrollPx = target;
                        clampScroll(curScr, effCount);
                    }
                } else if (isMenuScreen(curScr) && g_ui.menuAutoCenterActive) {
                    const float target = computeMenuCenterScrollTarget(curScr, curFrame().selectedIdx, effCount);
                    g_ui.menuScrollTarget = target;
                    const float err = target - curFrame().scrollPx;
                    if (fabsf(err) > 0.4f) {
                        curFrame().scrollPx += err * (1.0f - expf(-18.0f * dtSec));
                        clampScroll(curScr, effCount);
                        scrollGliding = true;
                    } else {
                        curFrame().scrollPx       = target;
                        g_ui.menuAutoCenterActive = false;
                        clampScroll(curScr, effCount);
                    }
                }
            }
        }

        serviceNvsSave(nowMs);

        if (g_ui.tempWakeUntilMs != 0U && static_cast<int32_t>(nowMs - g_ui.tempWakeUntilMs) >= 0) {
            g_ui.tempWakeUntilMs = 0U;
        }
        if (g_ui.standbyWakeUntilMs != 0U && static_cast<int32_t>(nowMs - g_ui.standbyWakeUntilMs) >= 0) {
            g_ui.standbyWakeUntilMs = 0U;
        }
        if (g_ui.uiWakeGraceUntilMs != 0U && static_cast<int32_t>(nowMs - g_ui.uiWakeGraceUntilMs) >= 0) {
            g_ui.uiWakeGraceUntilMs = 0U;
        }
        if (g_ui.dtcClearArmUntilMs != 0U && static_cast<int32_t>(nowMs - g_ui.dtcClearArmUntilMs) >= 0) {
            g_ui.dtcClearArmUntilMs = 0U;
        }
        if (g_ui.sidBtnFlashUntilMs != 0U && static_cast<int32_t>(nowMs - g_ui.sidBtnFlashUntilMs) >= 0) {
            g_ui.sidBtnFlashUntilMs = 0U;
            g_ui.sidBtnFlashDir     = 0;
        }
        if (g_ui.clearTxVisUntilMs != 0U && static_cast<int32_t>(nowMs - g_ui.clearTxVisUntilMs) >= 0) {
            g_ui.clearTxVisUntilMs = 0U;
        }
        if (g_ui.selectTxVisUntilMs != 0U && static_cast<int32_t>(nowMs - g_ui.selectTxVisUntilMs) >= 0) {
            g_ui.selectTxVisUntilMs = 0U;
        }
        if (g_ui.navBtnFlashUntilMs != 0U && static_cast<int32_t>(nowMs - g_ui.navBtnFlashUntilMs) >= 0) {
            g_ui.navBtnFlashUntilMs = 0U;
            g_ui.navBtnFlashDir     = 0;
        }
        if (g_ui.clearHighlightUntilMs != 0U && static_cast<int32_t>(nowMs - g_ui.clearHighlightUntilMs) >= 0) {
            g_ui.clearHighlightUntilMs = 0U;
            markDirtySidDock();
            markDirtyFooter();
        }
        if (g_ui.selectHighlightUntilMs != 0U && static_cast<int32_t>(nowMs - g_ui.selectHighlightUntilMs) >= 0) {
            g_ui.selectHighlightUntilMs = 0U;
            markDirtySidDock();
            markDirtyFooter();
        }
        if (g_ui.toastUntilMs != 0U && nowMs >= g_ui.toastUntilMs) {
            g_ui.toastUntilMs = 0U;
        }

        // Couple CLEAR / SELECT press highlight across Top SID Dock, Bottom Arrows, and GPIO 6 / 21
        {
            const bool newClearPressed  = g_ui.touchClearHeld || isPhysLeftButtonHeld();
            const bool newSelectPressed = g_ui.touchSelectHeld || isPhysRightButtonHeld();
            if (newClearPressed && !g_ui.clearPressed) {
                triggerClearHighlightFlash(nowMs);
            }
            if (newSelectPressed && !g_ui.selectPressed) {
                triggerSelectHighlightFlash(nowMs);
            }
            if (newClearPressed != g_ui.clearPressed || newSelectPressed != g_ui.selectPressed) {
                g_ui.clearPressed  = newClearPressed;
                g_ui.selectPressed = newSelectPressed;
                markDirtySidDock();
                markDirtyFooter();
            }
        }

        // Blank / Backlight state machine (runs every iteration, independent of dirty strips)
        const bool overTempBanner = (g_ui.overTempCoolantHot || g_ui.overTempIatHot) &&
                                    ((g_ui.dispGuardFlags & ICM_DISP_OVERTEMP_GUARD) != 0U) &&
                                    !g_ui.overTempAcked;
        const bool standbyWakeAlive = (g_ui.standbyWakeUntilMs != 0U) &&
                                      (static_cast<int32_t>(nowMs - g_ui.standbyWakeUntilMs) < 0);
        const bool tech2ModalNow = g_ui.tech2ConfirmOpen || g_ui.tech2Rebooting;
        const bool standbyBlank = !testMode && !overTempNow && !tech2ModalNow && (rawSt.ptMode == PT_OFF) &&
                                  !g_ui.launchHolding && !g_ui.dashStartCommitted &&
                                  !flasherUiKeepAwake() && !usbSdAppIsActive() && g_ui.standbySleeping && !standbyWakeAlive;
        const bool blankByNight = ((g_ui.dispGuardFlags & ICM_DISP_NIGHT_SCR_OFF) != 0U) && g_ui.nightPanel;
        const bool blankByRev   = ((g_ui.dispGuardFlags & ICM_DISP_REV_SCR_OFF) != 0U) && rawSt.reverseActive;
        const bool allowGuardBlank = !testMode && (blankByNight || blankByRev) && !overTempNow &&
                                     !tech2ModalNow && !g_ui.launchOverlayActive && !g_ui.dashStartCommitted &&
                                     (rawSt.ptMode == PT_OFF) && !flasherUiKeepAwake() && !usbSdAppIsActive();
        const bool tempWakeAlive = (g_ui.tempWakeUntilMs != 0U) &&
                                   (static_cast<int32_t>(nowMs - g_ui.tempWakeUntilMs) < 0);
        const bool guardBlank = allowGuardBlank && !tempWakeAlive;

        const bool wantBlank = standbyBlank || guardBlank;
        if (wantBlank != g_ui.screenBlanked) {
            g_ui.screenBlanked = wantBlank;
            setTouchScreenBlanked(wantBlank);
            if (wantBlank) {
                g_ui.scrollVel              = 0.0f;
                g_ui.touchDragging          = false;
                g_ui.touchStartedInFooterNav= false;
                g_ui.touchClearHeld         = false;
                g_ui.touchSelectHeld        = false;
                g_ui.clearPressed           = false;
                g_ui.selectPressed          = false;
                g_ui.clearHighlightUntilMs  = 0U;
                g_ui.selectHighlightUntilMs = 0U;
                g_ui.activeSlider           = -1;
                g_ui.rightNavHolding        = false;
                g_ui.rightNavClearFired     = false;
                g_ui.rightEdgeHolding       = false;
                g_ui.rightEdgeClearFired    = false;
                g_ui.swallowFooterRightTap  = false;
                g_ui.swallowTopToastTap     = false;
                g_ui.menuAutoCenterActive   = false;
                g_ui.shortListDragPx        = 0.0f;
                releaseAllMomentaryControls(nowMs, false, nullptr);
                stopLaunchCrank(nowMs, false);
            }
        }
        if (overTempBanner || g_ui.launchOverlayActive || rawSt.ptMode != PT_OFF || g_ui.screenBlanked) {
            releaseAllMomentaryControls(nowMs, false, nullptr);
        }

        // Card-7 ("TRIONIC") knock/misfire delta flash + S3->C6 UI bus/poll gate
        static bool s_t8BaseSynced = false;
        if (!testMode && (rawSt.t8LiveFlags & (ICM_T8_LIVE_KNK_VALID | ICM_T8_LIVE_MIS_VALID)) != 0U) {
            if (!s_t8BaseSynced) {
                s_t8BaseSynced = true;
                for (uint8_t c = 0U; c < 4U; c++) {
                    g_ui.knkBase[c]      = rawSt.t8KnkCnt[c];
                    g_ui.misBase[c]      = rawSt.t8MissfCnt[c];
                    g_ui.lastKnkDelta[c] = 0U;
                    g_ui.lastMisDelta[c] = 0U;
                }
            } else {
                bool deltaInc = false;
                for (uint8_t c = 0U; c < 4U; c++) {
                    const uint16_t kDelta = static_cast<uint16_t>(rawSt.t8KnkCnt[c] - g_ui.knkBase[c]);
                    const uint16_t mDelta = static_cast<uint16_t>(rawSt.t8MissfCnt[c] - g_ui.misBase[c]);
                    if (((rawSt.t8LiveFlags & ICM_T8_LIVE_KNK_VALID) != 0U && kDelta > g_ui.lastKnkDelta[c]) ||
                        ((rawSt.t8LiveFlags & ICM_T8_LIVE_MIS_VALID) != 0U && mDelta > g_ui.lastMisDelta[c])) {
                        deltaInc = true;
                    }
                    g_ui.lastKnkDelta[c] = kDelta;
                    g_ui.lastMisDelta[c] = mDelta;
                }
                if (deltaInc) {
                    g_ui.t8FlashUntilMs = nowMs + 260UL;
                }
            }
        }
        if (g_ui.t8FlashUntilMs != 0U && static_cast<int32_t>(nowMs - g_ui.t8FlashUntilMs) >= 0) {
            g_ui.t8FlashUntilMs = 0U;
        }

        syncUiBusMode(rawSt, nowMs, overTempBanner, g_ui.screenBlanked || standbyBlank);

        if (standbyBlank) {
            g_displayHw.setBacklight(0U);
            if (!g_ui.lastWasStandbyBlank && !g_ui.lcdBackpressurePaused) {
                g_displayHw.fillBlackScreen();
                g_ui.lastWasStandbyBlank = true;
                g_ui.topCropPushedOnce   = true;
            }
            g_ui.dirtyMask = 0U;
        } else {
            if (g_ui.lastWasStandbyBlank) {
                g_ui.lastWasStandbyBlank = false;
                markDirtyAll();
            }

            if (overTempBanner) {
                g_displayHw.setBacklight(255U);
            } else if (g_ui.screenBlanked) {
                g_displayHw.setBacklightTarget(0U);
                g_displayHw.tickBacklight();
            } else {
                uint8_t targetBl = g_ui.manualBrt;
                if ((g_ui.dispGuardFlags & ICM_DISP_AUTO_DIM_SYNC) != 0U && rawSt.c2LinkOk) {
                    const bool hlOn = (rawSt.statusBits & ICM_TEL_HEADLIGHTS_ON) != 0U;
                    if (hlOn || rawSt.instBrt < 250U) {
                        const uint16_t span = (g_ui.manualBrt > ICM_BL_NIGHT_MIN)
                                                  ? static_cast<uint16_t>(g_ui.manualBrt - ICM_BL_NIGHT_MIN)
                                                  : 0U;
                        targetBl = static_cast<uint8_t>(ICM_BL_NIGHT_MIN + ((static_cast<uint32_t>(rawSt.instBrt) * span) / 255UL));
                    }
                }
                const bool effNightBl = rawSt.c2LinkOk
                                            ? (rawSt.nightPanel || ((rawSt.statusBits & ICM_TEL_NIGHT_PANEL) != 0U))
                                            : g_ui.nightPanel;
                if (effNightBl && !overTempNow) {
                    targetBl = static_cast<uint8_t>(max<int>(static_cast<int>(ICM_BL_NIGHT_MIN), static_cast<int>(targetBl) / 2));
                }
                if (overTempNow && targetBl < 180U) {
                    targetBl = 180U;
                }
                g_displayHw.setBacklightTarget(targetBl);
                g_displayHw.tickBacklight();
            }

            // Compute minimal dirty-strip bitmask from actual changed UI/telemetry state
            updateUiDirtyState(st, nowMs, overTempBanner);

            // Render dirty strips if pacing allows (60 FPS / uncapped when LOG_OFF, throttled when logging/PT)
            const uint64_t renderCheckUs = static_cast<uint64_t>(esp_timer_get_time());
            if (g_ui.dirtyMask != 0U &&
                !g_ui.lcdBackpressurePaused &&
                (lastRenderStartUs == 0ULL || (renderCheckUs - lastRenderStartUs) >= minRenderPeriodUs)) {
                lastRenderStartUs = renderCheckUs;
                FrameRenderTimings timings{};
                if (renderUi(st, timings) && timings.stripsSent > 0U) {
                    const uint64_t renderEndUs = static_cast<uint64_t>(esp_timer_get_time());
                    const uint64_t frameDurUs  = renderEndUs - lastRenderStartUs;
                    if (!hasPerfSample) {
                        hasPerfSample        = true;
                        g_ui.avgDrawUs       = timings.drawUs;
                        g_ui.avgDmaWaitUs    = timings.dmaWaitUs;
                        g_ui.avgMutexUs      = timings.mutexUs;
                        g_ui.avgStripsSentX10 = static_cast<uint16_t>(timings.stripsSent) * 10U;
                        avgInterFrameUs      = max<uint64_t>(minRenderPeriodUs, frameDurUs + 500ULL);
                    } else {
                        g_ui.avgDrawUs       = (g_ui.avgDrawUs * 7U + timings.drawUs) / 8U;
                        g_ui.avgDmaWaitUs    = (g_ui.avgDmaWaitUs * 7U + timings.dmaWaitUs) / 8U;
                        g_ui.avgMutexUs      = (g_ui.avgMutexUs * 7U + timings.mutexUs) / 8U;
                        const uint32_t sx10  = static_cast<uint32_t>(timings.stripsSent) * 10U;
                        g_ui.avgStripsSentX10 = static_cast<uint16_t>((static_cast<uint32_t>(g_ui.avgStripsSentX10) * 7U + sx10) / 8U);
                        const uint64_t gapUs = (prevRenderEndUs != 0ULL) ? (renderEndUs - prevRenderEndUs) : 0ULL;
                        const uint64_t maxGap = max<uint64_t>(260000ULL, minRenderPeriodUs + 80000ULL);
                        if (gapUs > 0ULL && gapUs <= maxGap) {
                            avgInterFrameUs = (avgInterFrameUs * 7ULL + gapUs) / 8ULL;
                        }
                    }
                    prevRenderEndUs       = renderEndUs;
                    g_ui.measuredFpsX10   = static_cast<uint16_t>(constrain(10000000ULL / max<uint64_t>(1000ULL, avgInterFrameUs), 1ULL, 9999ULL));
                    g_ui.freeIntHeapBytes = static_cast<uint32_t>(heap_caps_get_free_size(MALLOC_CAP_INTERNAL));
                    lastPerfPublishMs     = nowMs;

                    UiPerfStats pf{};
                    pf.measuredFpsX10     = g_ui.measuredFpsX10;
                    pf.targetFps          = targetFps;
                    pf.backpressurePaused = g_ui.lcdBackpressurePaused;
                    pf.avgDrawUs          = g_ui.avgDrawUs;
                    pf.avgDmaWaitUs       = g_ui.avgDmaWaitUs;
                    pf.avgMutexUs         = g_ui.avgMutexUs;
                    pf.avgStripsSentX10   = g_ui.avgStripsSentX10;
                    pf.totalStrips        = g_displayHw.stripCount();
                    pf.spiHz              = LCD_SPI_WRITE_FREQ;
                    pf.freeIntHeapBytes   = g_ui.freeIntHeapBytes;
                    setUiPerfStats(pf);
                }
            }
        }

        if (g_ui.tech2Rebooting && g_ui.tech2RebootAtMs != 0U &&
            static_cast<int32_t>(nowMs - g_ui.tech2RebootAtMs) >= 0) {
            requestTech2Reboot();
        }

        if ((nowMs - lastPerfPublishMs) >= 500UL) {
            lastPerfPublishMs     = nowMs;
            g_ui.freeIntHeapBytes = static_cast<uint32_t>(heap_caps_get_free_size(MALLOC_CAP_INTERNAL));
            UiPerfStats pf{};
            pf.measuredFpsX10     = g_ui.measuredFpsX10;
            pf.targetFps          = targetFps;
            pf.backpressurePaused = g_ui.lcdBackpressurePaused;
            pf.avgDrawUs          = g_ui.avgDrawUs;
            pf.avgDmaWaitUs       = g_ui.avgDmaWaitUs;
            pf.avgMutexUs         = g_ui.avgMutexUs;
            pf.avgStripsSentX10   = g_ui.avgStripsSentX10;
            pf.totalStrips        = g_displayHw.stripCount();
            pf.spiHz              = LCD_SPI_WRITE_FREQ;
            pf.freeIntHeapBytes   = g_ui.freeIntHeapBytes;
            setUiPerfStats(pf);
        }

        // Smart pacing: wake instantly on touch/button notify when idle; enforce logging/PT caps
        const bool activeAnim = testMode ||
                                g_ui.tech2Rebooting ||
                                g_ui.touchDragging ||
                                scrollGliding ||
                                g_ui.menuAutoCenterActive ||
                                boostAnimating ||
                                g_ui.dashStartTouchDown ||
                                g_ui.dashStartCommitted ||
                                g_ui.clearPressed ||
                                g_ui.selectPressed ||
                                g_ui.rightNavHolding ||
                                g_ui.rightEdgeHolding ||
                                (g_ui.rightNavPulseUntilMs != 0U) ||
                                (g_ui.rightEdgePulseUntilMs != 0U) ||
                                (g_ui.leftEdgeGlowUntilMs != 0U) ||
                                (g_ui.rightEdgeGlowUntilMs != 0U) ||
                                (g_ui.clearHighlightUntilMs != 0U) ||
                                (g_ui.selectHighlightUntilMs != 0U) ||
                                g_displayHw.isBacklightRamping() ||
                                (g_ui.dirtyMask != 0U && !g_ui.lcdBackpressurePaused);
        if (!activeAnim) {
            ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(25));
        } else {
            const uint64_t afterUs   = static_cast<uint64_t>(esp_timer_get_time());
            const uint64_t elapsedUs = (lastRenderStartUs != 0ULL) ? (afterUs - lastRenderStartUs) : minRenderPeriodUs;
            if (elapsedUs + 1500ULL < minRenderPeriodUs) {
                const uint32_t waitMs = static_cast<uint32_t>((minRenderPeriodUs - elapsedUs) / 1000ULL);
                if (targetFps < 60U) {
                    vTaskDelay(pdMS_TO_TICKS((waitMs > 0U) ? waitMs : 1U));
                } else {
                    ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS((waitMs > 0U) ? waitMs : 1U));
                }
            } else {
                vTaskDelay(1);
            }
        }
    }
}
