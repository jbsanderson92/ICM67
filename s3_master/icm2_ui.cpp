#include "icm2_ui.h"
#include "build_profile.h"
#include "ui_theme.h"
#include "dtc_decoder.h"
#include "can_log_filter.h"
#include "usb_slcan_cli.h"
#include "psram_ring.h"
#include "err_notify.h"
#include "dash_can_ctrl.h"
#include "tech2_mode.h"
#include "sid_renderer.h"
#include "flasher/flasher_pkg.h"      // espTECH32 > FLASHER back-end (global scope)
#include "flasher/flasher_engine.h"
#include "saab_diag/saab_diag_engine.h" // espTECH32 > SAAB DIAG native Tech 2 VM back-end
#include "saab_diag/saab_diag_standalone.h"
#include "tcm_mod/tcm_mod_standalone.h" // espTECH32 > TCM Mod (AW55-50SN / SH7055 editor & flasher)
#include "usb_sd_app/usb_sd_app.h"    // espTECH32 > USB SD DRIVE (standalone MSC app)
#include "boot_handoff.h"              // unified soft-reboot handoff (FLASHER / SAAB WIS / GAMES)
#include "games/game_boot.h"
#include "wis/wis_mode.h"
#include "sas_card_helper.h"
#include "sec_vault.h"
#include "../icm2_virtual_eeprom.h"
#include "icm2_coexist.h"
#include "acc_auto_mgr.h"
#include "s3_fw_update.h"              // SYSTEM > S3 USB UPDATE / UPDATE S3 FROM SD
#include "sd_logger.h"                 // sdEnsureMounted() for CIM SCL Delete package builder
#include "ui_font_24.h"
#include "ui_font_30.h"
#include "ui_font_46.h"
#include <Preferences.h>
#include <SD.h>
#include <esp_attr.h>
#include <esp_heap_caps.h>
#include <esp_timer.h>
#include <math.h>
#include <mbedtls/sha256.h>
#include <new>
#include <stdio.h>
#include <string.h>
#include <time.h>

namespace {

// Native 8-bit anti-aliased LovyanGFX VLW fonts (loaded once in initIcm2Ui, drawn at setTextSize(1.0))
lgfx::PointerWrapper g_vlwWrap24;
lgfx::PointerWrapper g_vlwWrap30;
lgfx::PointerWrapper g_vlwWrap46;
lgfx::VLWfont        g_font24;
lgfx::VLWfont        g_font30;
lgfx::VLWfont        g_font46;
bool                 g_vlwFontsLoaded = false;

void ensureVlwFontsLoaded() {
    if (g_vlwFontsLoaded) return;
    g_vlwWrap24.set(kUiFont24Vlw, sizeof(kUiFont24Vlw));
    g_vlwWrap30.set(kUiFont30Vlw, sizeof(kUiFont30Vlw));
    g_vlwWrap46.set(kUiFont46Vlw, sizeof(kUiFont46Vlw));
    g_font24.loadFont(&g_vlwWrap24);
    g_font30.loadFont(&g_vlwWrap30);
    g_font46.loadFont(&g_vlwWrap46);
    g_vlwFontsLoaded = true;
}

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
constexpr int UI_SUB_H          = DisplayHw::kTopSubHeaderH; // 28 px (y=15..43 on all screens with top header)
constexpr int UI_HUB_ZERO_HDR_H = UI_SUB_H;                  // 28 px < BACK matte bar starting at UI_TOP=15 (y=15..43; y=0..14 stays 0x0000 bezel)
constexpr int UI_SUB_BODY_TOP   = UI_CONTENT_TOP + UI_SUB_H; // 43 (all headered screen bodies start at y=43)
constexpr int UI_ERR_TOAST_Y    = UI_TOP;                    // 15 (top strip overlay for active ERR toasts on SCR_HOME)
constexpr int UI_ERR_TOAST_H    = UI_SUB_H;                  // 28
constexpr int UI_ERR_TOAST_BOT  = UI_ERR_TOAST_Y + UI_ERR_TOAST_H; // 43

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
    (ENABLE_AUTO_DIM_SYNC_DEF ? static_cast<uint8_t>(ICM_DISP_AUTO_DIM_SYNC) : 0U) |
    (ENABLE_OVERTEMP_GUARD_DEF ? static_cast<uint8_t>(ICM_DISP_OVERTEMP_GUARD) : 0U) |
    (ENABLE_NIGHT_SCR_OFF_DEF ? static_cast<uint8_t>(ICM_DISP_NIGHT_SCR_OFF) : 0U) |
    (ENABLE_REV_SCR_OFF_DEF ? static_cast<uint8_t>(ICM_DISP_REV_SCR_OFF) : 0U) |
    static_cast<uint8_t>(ICM_DISP_CRC_ALERTS);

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

// Theme editor geometry (hub body y=43..242, strictly below y=0..14 bezel + y=15..43 < BACK bar)
constexpr int THEME_PILL_Y     = UI_SUB_BODY_TOP + 4; // 47
constexpr int THEME_PILL_H     = 26;
constexpr int THEME_PILL_W     = 72;
constexpr int THEME_PILL_GAP   = 5;
constexpr int THEME_PILL_X0    = 10;

constexpr int THEME_SL_X       = 104;
constexpr int THEME_SL_W       = 362;
constexpr int THEME_SL_ROW_H   = 31;
constexpr int THEME_SL_GAP     = 5;
constexpr int THEME_SL_Y0      = THEME_PILL_Y + THEME_PILL_H + 6; // 79

constexpr int THEME_ACT_Y      = THEME_SL_Y0 + 3 * (THEME_SL_ROW_H + THEME_SL_GAP) + 4; // 191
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

// Date/Time, Logging & Passthrough (y=43..242 below 15 px bezel + 28 px < BACK bar)
constexpr int DATETIME_LIVE_Y  = UI_SUB_BODY_TOP + 12; // 55
constexpr int DATETIME_CARD_Y  = UI_SUB_BODY_TOP + 26; // 69
constexpr int DATETIME_CARD_H  = 112;                  // 69..181
constexpr int DATETIME_ACT_Y   = UI_BODY_BOT - 42;     // 200
constexpr int LOG_CARD_Y       = UI_SUB_BODY_TOP + 4;  // 47
constexpr int LOG_CARD_H       = 46;                   // 47..93 (card drawn 45..95)
constexpr int LOG_BTN_GY0      = LOG_CARD_Y + LOG_CARD_H + 7; // 100
constexpr int LOG_BTN_H        = 45;
constexpr int LOG_BTN_GAP      = 5;
constexpr int LOG_FLUSH_Y      = UI_BODY_BOT - 34;     // 208
constexpr int PT_OPT_Y0        = UI_SUB_BODY_TOP + 20; // 63
constexpr int PT_OPT_STEP      = 50;
constexpr int PT_OPT_H         = 45;

// Quick DTC expanded list & bottom action row (between < and >)
constexpr int QSCAN_LIST_TOP   = UI_SUB_BODY_TOP + 2;                      // 45
constexpr int QSCAN_LIST_BOT   = UI_BODY_BOT - 2;                          // 240
constexpr int QSCAN_LIST_VIS_H = QSCAN_LIST_BOT - QSCAN_LIST_TOP;          // 195
constexpr int QSCAN_BTN_Y      = FOOT_BTN_Y;                               // 244
constexpr int QSCAN_BTN_H      = (FOOT_BTN_H < 47) ? FOOT_BTN_H : 47;      // 47 (clears pills @ y=296)
constexpr int QSCAN_SCAN_X     = FOOT_BACK_X + FOOT_BACK_W + 10;           // 92
constexpr int QSCAN_BTN_GAP    = 8;
constexpr int QSCAN_BTN_W      = ((FOOT_NEXT_X - 10) - QSCAN_SCAN_X - QSCAN_BTN_GAP) / 2; // 144
constexpr int QSCAN_CLEAR_X    = QSCAN_SCAN_X + QSCAN_BTN_W + QSCAN_BTN_GAP;              // 244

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

// Navigation tree (single-level parent navigation, zero orphaned states):
//   Dashboard (SCR_HOME) -> SETTINGS 4-tile hub -> APPS | GAMES | THEME | SYSTEM -> sub-screen
enum ScreenId : uint8_t {
    SCR_HOME = 0,
    SCR_TRIP,
    SCR_OBUS_INFO,            // SYSTEM > Bus Mode > O-Bus Status
    SCR_VEHICLE,
    SCR_DASH_CTRL,
    SCR_SETTINGS,             // SETTINGS 4-tile hub (APPS / GAMES / THEME / SYSTEM)
    SCR_SET_SYSTEM,           // SYSTEM > Vehicle Settings > Vehicle Preferences
    SCR_SET_DATETIME,
    SCR_SET_SOUND,
    SCR_SET_CLIMATE,
    SCR_SET_ALARM,
    SCR_SET_RAIN,
    SCR_CAT_APPS,
    SCR_CAT_GAMES,
    SCR_CAT_THEME,
    SCR_CAT_SYSTEM,
    SCR_APP_USB_CAN,          // APPS > USB & CAN TOOLS
    SCR_TH_COLORS,            // THEME > Colors & Palette
    SCR_TH_TRANSITIONS,       // THEME > Transitions & Comfort Off
    SCR_TH_AUTODIM,           // THEME > Auto-Dim & Night Panel
    SCR_TH_REVERSE,           // THEME > Reverse Screen
    SCR_TH_SID,               // THEME > SID & Speed Warning
    SCR_TH_SID_CUSTOM,        // THEME > SID & Speed Warning > Custom SID Editor
    SCR_TH_MAIN_GAUGES,       // THEME > Main Gauges (directly above Gauge Test Mode)
    SCR_TH_GAUGE_TEST,        // THEME > Gauge Test Mode
    SCR_SYS_BUS_MODE,         // SYSTEM > Bus Mode
    SCR_SYS_ACC_START,        // SYSTEM > ACC Start Options (openACC normal-mode I-Bus)
    SCR_SYS_ERR_TOAST,        // SYSTEM > ERR Toast Alerts
    SCR_SYS_OVERTEMP,         // SYSTEM > Over-Temp Guard
    SCR_SYS_HW_STATUS,        // SYSTEM > Hardware & Bus Status
    SCR_SYS_VEHICLE,          // SYSTEM > Vehicle Settings
    SCR_EXTRA_ICM2_OBUS,      // SYSTEM > Bus Mode > ICM2 / O-Bus Options
    SCR_EXTRA_THEME,          // THEME > Colors & Palette > Custom Color Editor
    SCR_WIN_CTRL,             // SYSTEM > Vehicle Settings > Window Controls
    SCR_SPECIAL_EXTRA_BLINK,  // Legacy Blink Extras
    SCR_BLINKERS_APP,         // APPS > Comfort & Extra Blinkers (2-page Saab Matte app)
    SCR_QSCAN_DTC,            // APPS > Quick DTC Scanner
    SCR_SPECIAL_LOGGING,      // APPS > USB & CAN TOOLS > CAN Logger
    SCR_SPECIAL_PASSTHROUGH,  // APPS > USB & CAN TOOLS > USB Passthrough
    SCR_SYS_INFO,
    SCR_ERR_LOG,
    // SD FLASHER standalone shell (BOOT_MODE_FLASHER)
    SCR_FLASHER_BROWSER,
    SCR_FLASHER_DETAIL,
    SCR_FLASHER_PROGRESS,
    SCR_FLASHER_SETTINGS,
    SCR_USB_SD_DRIVE,         // APPS > USB & CAN TOOLS > USB SD Drive
    SCR_SECURITY_ACCESS,      // APPS > Security Access
    SCR_SECURITY_RESTORE,     // APPS > Security Access > Restore SSA (.ssa picker)
    SCR_CAN_LOGGER_FILTER,    // APPS > USB & CAN TOOLS > CAN Logger > ID Filter
    SCR_GAME_DETAIL,          // GAMES > Per-Game Hub (Play, ROM, Saves & Backups, Cheats/GameShark)
    SCR_GAME_ROM_PICK,        // GAMES > CubeBoy > Select Active ROM (/roms/*.gb, *.gbc)
    SCR_GAME_SAVES,           // GAMES > Saves & Backups
    SCR_GAME_CHEATS,          // GAMES > Cheats / GameShark
    // SAAB DIAG standalone shell (BOOT_MODE_SAAB_DIAG)
    SCR_SAAB_DIAG_HOME,
    SCR_SAAB_DIAG_MODULE,
    SCR_SAAB_DIAG_DTCS,
    SCR_SAAB_DIAG_PIDS,
    SCR_SAAB_DIAG_ACTUATORS,
    SCR_SAAB_DIAG_CFG3B,
    SCR_SAAB_DIAG_CFG3B_EDIT,
    // TCM Mod standalone shell (ICM_BOOT_TCM_MOD)
    SCR_TCM_MOD_MAIN
};

// Standalone shell apps hosted by this renderer after a soft reboot
enum UiShellApp : uint8_t {
    UI_SHELL_NONE      = 0,
    UI_SHELL_FLASHER   = 1,
    UI_SHELL_SAAB_DIAG = 2,
    UI_SHELL_TCM_MOD   = 3
};

// Unified confirmation modal + deferred (post-dismiss) actions
enum UiConfirmKind : uint8_t {
    UI_CONFIRM_NONE         = 0,
    UI_CONFIRM_LAUNCH       = 1,   // "Are you sure you want to launch?"  [ CANCEL ] / [ LAUNCH ]
    UI_CONFIRM_EXIT         = 2,   // "Are you sure you want to exit?"    [ CANCEL ] / [ EXIT ]
    UI_CONFIRM_WIS_DTC      = 3,   // "ARE YOU SURE?" / "OPEN SAABWIS FOR [DTC]?" [ CANCEL ] / [ YES ]
    UI_CONFIRM_SAS_GRANT    = 4,   // "GRANT SECURITY ACCESS?" [ CANCEL ] / [ GRANT ]
    UI_CONFIRM_SAS_VIRGIN   = 5,   // "VIRGINIZE SSA SECTOR?"  [ CANCEL ] / [ VIRGINIZE ]
    UI_CONFIRM_SAS_RESTORE  = 6,   // "RESTORE SSA BACKUP?"    [ CANCEL ] / [ RESTORE ]
    UI_CONFIRM_CAN_FILT_CLR = 7,   // "CLEAR CAN WHITELIST?"   [ CANCEL ] / [ CLEAR ]
    UI_CONFIRM_LED_ENABLE          = 8,   // "ARE YOU SURE?" / "REBOOT INTO BULB CHECK?"            [ CANCEL ] / [ REBOOT ]
    UI_CONFIRM_S3_USB       = 9,   // "ARE YOU SURE?" / "REBOOT S3 INTO USB DOWNLOAD MODE?"  [ CANCEL ] / [ REBOOT ]
    UI_CONFIRM_S3_SD_UPD    = 10,  // "ARE YOU SURE?" / "FLASH S3 FIRMWARE FROM SD?"         [ CANCEL ] / [ FLASH ]
    UI_CONFIRM_GAME_RESTORE = 11,  // "RESTORE SELECTED BACKUP?"                             [ CANCEL ] / [ RESTORE ]
    UI_CONFIRM_GAME_DEL_BAK = 12   // "DELETE SELECTED BACKUP?"                              [ CANCEL ] / [ DELETE ]
};

enum UiPendingAction : uint8_t {
    UI_ACT_NONE = 0,
    UI_ACT_LAUNCH_SAAB_DIAG,
    UI_ACT_LAUNCH_TECH2,
    UI_ACT_LAUNCH_FLASHER,
    UI_ACT_LAUNCH_WIS,
    UI_ACT_LAUNCH_GAME_LARA,
    UI_ACT_LAUNCH_GAME_DOOM,
    UI_ACT_LAUNCH_GAME_CUBEBOY,
    UI_ACT_LAUNCH_WIS_TRACE,
    UI_ACT_EXIT_SHELL,
    UI_ACT_SAS_GRANT,
    UI_ACT_SAS_VIRGIN,
    UI_ACT_SAS_RESTORE,
    UI_ACT_CAN_FILT_CLR,
    UI_ACT_LAUNCH_LED_ENABLE,         // APPS > Lighting Mod (standalone openUEC/openREC LED Enable)
    UI_ACT_LAUNCH_TCM_MOD,     // APPS > TCM Adjustments (AW55-50SN / SH7055 calibration editor & flasher)
    UI_ACT_LAUNCH_MARRIAGE,    // APPS > Marriage & Divorce (standalone SaabDiagLaunchRole shell)
    UI_ACT_LAUNCH_KEYS,        // APPS > Keys (standalone SaabDiagLaunchRole shell)
    UI_ACT_S3_USB_DL,          // SYSTEM > S3 USB Update (ROM download mode)
    UI_ACT_S3_SD_UPDATE,       // SYSTEM > Update S3 From SD (/FIRMWARE/s3_master.bin)
    UI_ACT_GAME_RESTORE_BAK,   // GAMES > Saves & Backups > Restore Backup
    UI_ACT_GAME_DELETE_BAK     // GAMES > Saves & Backups > Delete Backup
};

// Menu row presentation kinds (one shared list renderer for every category / sub-screen)
enum UiRowKind : uint8_t {
    ROW_NORMAL  = 0,   // label [value] [>]
    ROW_STEPPER = 1,   // label  [-10][-1] value [+1][+10]
    ROW_SWATCH  = 2,   // colour swatch + label, value = ACTIVE marker
    ROW_ACTION  = 3,   // full-width action button style
    ROW_INFO    = 4    // read-only telemetry
};

constexpr uint8_t LCD_TEST_STEPS = 9U;   // THEME > Gauge Test > LCD COLOR / PIXEL TEST patterns

enum UiConfirmHit : uint8_t {
    UI_CHIT_NONE    = 0,
    UI_CHIT_CANCEL  = 1,
    UI_CHIT_CONFIRM = 2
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
    DASH_HIT_START      = 7,  // Momentary Push-to-Start (P-Bus 0x245 $28/$20 + 0x380 CRANK on C6_1)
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

// =============================================================================
// UX settings (THEME / SYSTEM / FLASHER sub-screens) persisted in NVS "icm2_ux"
// =============================================================================
struct IcmUxSettingsV1 {
    uint8_t ver;
    uint8_t transStyle;
    uint8_t comfortOn;
    uint8_t comfortSpeed;
    uint8_t borderStyle;
    uint8_t autoDimMode;
    uint8_t nightFloorPct;
    uint8_t dayCeilPct;
    uint8_t nightPanelScr;
    uint8_t nightWakeRule;
    uint8_t reverseMode;
    uint8_t reverseHold;
    uint8_t sidWarnMode;
    uint8_t speedUnitKmh;
    uint8_t speedLimitKmh;
    uint8_t blinkCount;
    uint8_t errFilter;
    uint8_t errSrcMask;
    uint8_t errDurIdx;
    uint8_t otMode;
    uint8_t otThreshIdx;
    uint8_t tempUnitF;
    uint8_t flEnforcePart;
    uint8_t flDryRun;
    uint8_t flSaveLog;
    uint8_t flMinBattIdx;
    uint8_t crc8;
};

struct IcmUxSettingsV2 {
    uint8_t ver;
    uint8_t transStyle;
    uint8_t comfortOn;
    uint8_t comfortSpeed;
    uint8_t borderStyle;
    uint8_t autoDimMode;
    uint8_t nightFloorPct;
    uint8_t dayCeilPct;
    uint8_t nightPanelScr;
    uint8_t nightWakeRule;
    uint8_t reverseMode;
    uint8_t reverseHold;
    uint8_t sidWarnMode;
    uint8_t speedUnitKmh;
    uint8_t speedLimitKmh;
    uint8_t blinkCount;
    uint8_t errFilter;
    uint8_t errSrcMask;
    uint8_t errDurIdx;
    uint8_t otMode;
    uint8_t otThreshIdx;
    uint8_t tempUnitF;
    uint8_t flEnforcePart;
    uint8_t flDryRun;
    uint8_t flSaveLog;
    uint8_t flMinBattIdx;
    uint8_t sidTransMode;
    uint8_t crc8;
};

struct IcmUxSettingsV3 {
    uint8_t ver;
    uint8_t transStyle;
    uint8_t comfortOn;
    uint8_t comfortSpeed;
    uint8_t borderStyle;
    uint8_t autoDimMode;
    uint8_t nightFloorPct;
    uint8_t dayCeilPct;
    uint8_t nightPanelScr;
    uint8_t nightWakeRule;
    uint8_t reverseMode;
    uint8_t reverseHold;
    uint8_t sidWarnMode;
    uint8_t speedUnitKmh;
    uint8_t speedLimitKmh;
    uint8_t blinkCount;
    uint8_t errFilter;
    uint8_t errSrcMask;
    uint8_t errDurIdx;
    uint8_t otMode;
    uint8_t otThreshIdx;
    uint8_t tempUnitF;
    uint8_t flEnforcePart;
    uint8_t flDryRun;
    uint8_t flSaveLog;
    uint8_t flMinBattIdx;
    uint8_t sidTransMode;
    uint8_t espBtnPassive;
    uint8_t blinkersMaster;
    uint8_t blinkTapWin;
    uint8_t blinkOppCancel;
    uint8_t blinkHwyPlus2;
    uint8_t blinkHazAbort;
    uint8_t fogLowSpdOnly;
    uint8_t crc8;
};

struct IcmUxSettings {
    uint8_t ver;
    uint8_t transStyle;      // IcmTransitionStyle (DEFAULT OFF)
    uint8_t comfortOn;       // Comfort Shut-Off (DEFAULT ON)
    uint8_t comfortSpeed;    // 0 Fast 400 ms, 1 Smooth 850 ms, 2 Luxury 1500 ms
    uint8_t borderStyle;     // 0 Subtle, 1 Accent, 2 Bold
    uint8_t autoDimMode;     // 0 OFF, 1 I-Bus 0x460 Sync, 2 Manual Fixed
    uint8_t nightFloorPct;   // 5..50 %
    uint8_t dayCeilPct;      // 50..100 %
    uint8_t nightPanelScr;   // 0 OFF, 1 Full Panel Sleep, 2 Speed Readout Only, 3 Dim Clock Only
    uint8_t nightWakeRule;   // 0 Touch Only, 1 Speed Above Limit, 2 Alerts + Touch
    uint8_t reverseMode;     // 0 OFF, 1 SPA Radar View, 2 Rear Telemetry & Volts, 3 High-Contrast Aux
    uint8_t reverseHold;     // 0 = 0 s, 1 = 2 s, 2 = 5 s
    uint8_t sidWarnMode;     // 0 OFF, 1 Visual SID Banner, 2 Visual + Chime, 3 Wake Night-Panel + Warn
    uint8_t speedUnitKmh;    // 0 MPH, 1 km/h
    uint8_t speedLimitKmh;   // 60..220 (km/h mode)
    uint8_t blinkCount;      // 0 OFF, 3, 4, 5 comfort turn flashes
    uint8_t errFilter;       // 0 All Alerts, 1 Critical Only, 2 Muted
    uint8_t errSrcMask;      // bit0 CAN Bus, bit1 Thermal, bit2 Storage
    uint8_t errDurIdx;       // 0 = 2 s, 1 = 4 s, 2 = 8 s
    uint8_t otMode;          // 0 OFF, 1 Auto-Dim Backlight, 2 Dim + Thermal Sleep
    uint8_t otThreshIdx;     // 0 = 65 C, 1 = 70 C, 2 = 75 C, 3 = 80 C
    uint8_t tempUnitF;       // 0 C, 1 F
    uint8_t flEnforcePart;   // FLASHER: Enforce Part Match (DEFAULT ON)
    uint8_t flDryRun;        // FLASHER: Verify / Dry-Run Mode
    uint8_t flSaveLog;       // FLASHER: Save Session Log to SD
    uint8_t flMinBattIdx;    // FLASHER: Min Battery Gate 0 OFF, 1 11.5 V, 2 12.0 V, 3 12.5 V
    uint8_t sidTransMode;    // 0 = OFF (instant), 1 = FADE (smooth brightness ramp, DEFAULT)
    uint8_t espBtnPassive;   // 1 = ON (DEFAULT ON in PASSIVE), 0 = OFF
    uint8_t blinkersMaster;  // 1 = ON (enables passive Blinkers + reveals Comfort & Extra Blinkers in APPS), 0 = OFF
    uint8_t blinkTapWin;     // 0 = Normal 350ms, 1 = Short 250ms, 2 = Relaxed 450ms
    uint8_t blinkOppCancel;  // 1 = ON (DEFAULT), 0 = OFF
    uint8_t blinkHwyPlus2;   // 0 = OFF (DEFAULT), 1 = ON (>55 MPH)
    uint8_t blinkHazAbort;   // 1 = ON (DEFAULT), 0 = OFF
    uint8_t fogLowSpdOnly;   // 1 = ON (<25 MPH, DEFAULT), 0 = OFF
    uint8_t hideQscanScan;   // 1 = ON (DEFAULT ON: hides Quick DTC Scanner from APPS), 0 = OFF
    uint8_t crc8;
};
constexpr uint8_t ICM_UX_NVS_VERSION_V1 = 1U;
constexpr uint8_t ICM_UX_NVS_VERSION_V2 = 2U;
constexpr uint8_t ICM_UX_NVS_VERSION_V3 = 3U;
constexpr uint8_t ICM_UX_NVS_VERSION    = 4U;
constexpr uint8_t UX_ERR_SRC_CAN     = 0x01U;
constexpr uint8_t UX_ERR_SRC_THERMAL = 0x02U;
constexpr uint8_t UX_ERR_SRC_STORAGE = 0x04U;

IcmUxSettings g_ux{};
bool          s_uxDirty = false;

struct UiState {
    StackFrame     stack[10]{};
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

    // Screen-off temporary wake, standby/idle sleep + Over-Temp Guard hysteresis + QuickDtc/SD UI state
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

    // Unified confirmation modal ("Are you sure you want to launch / exit?") + deferred action that
    // runs only after the dialog has been dismissed and a clean frame is back in GRAM.
    UiConfirmKind   confirmKind           = UI_CONFIRM_NONE;
    UiPendingAction confirmAction         = UI_ACT_NONE;
    char            confirmSubtitle[28]{};
    UiPendingAction pendingAction         = UI_ACT_NONE;
    bool            pendingFrameDone      = false;

    // Standalone shell host (SD FLASHER / SAAB DIAG soft-reboot apps)
    uint8_t         shellApp              = UI_SHELL_NONE;

    // Boot reveal / comfort / night / reverse / gauge-test runtime state
    bool            bootRevealDone        = false;
    bool            bootAsleep            = false;
    bool            darkByComfort         = false;
    uint8_t         nightViewMode         = 0U;   // 0 none, 2 speed readout, 3 dim clock (minimal overlay)
    bool            reverseViewActive     = false;
    uint32_t        reverseHoldUntilMs    = 0U;
    bool            prevOverLimit         = false;
    uint32_t        lastChimeMs           = 0U;
    uint8_t         lcdTestStep           = 0U;   // 0 = off, 1..N = full-screen LCD colour / pixel pattern
    bool            gaugeSingleSweep      = false;
    uint32_t        sidTestUntilMs        = 0U;
    uint32_t        sidTestNextMs         = 0U;
    uint8_t         sidTestPage           = 0U;
    float           dieTempC              = 0.0f;
    uint32_t        lastDieTempMs         = 0U;
    bool            thermalDim            = false;
    bool            thermalSleep          = false;
    uint32_t        errSeenSeq            = 0U;
    uint32_t        errShownAtMs          = 0U;
    uint32_t        lastBusDiagReqMs      = 0U;
    uint32_t        lcdTestNextMs         = 0U;
    // Stepper hold-to-repeat state (SCR_TH_SID, SCR_TH_AUTODIM, SCR_TH_SID_CUSTOM, SCR_SYS_ACC_START)
    bool            stepperHolding        = false;
    ScreenId        stepperHoldScr        = SCR_HOME;
    int16_t         stepperHoldRow        = -1;
    int8_t          stepperHoldDir        = 0;
    uint32_t        stepperHoldNextMs     = 0U;
    bool            stepperHoldFired      = false;
    bool            wakeFinishPending     = false;   // split wake: DISPON + ramp after the next full frame
    bool            quickWakeSnapPending  = false;   // <=500 ms post-off instant wake: snap full BL on first frame
    uint32_t        offTimestampMs        = 0U;      // exact millis() when screen finished turning off
    uint16_t        rampAfterRenderMs     = 0U;      // PREVIEW (no sleep): gamma ramp after next frame
    bool            forceFullRefresh      = false;
    int8_t          hubPressedTile        = -1;      // 4-tile hub: highlight ONLY while actively pressed
    int16_t         listPressedRow        = -1;      // custom app list: active press highlight while touching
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
// espTECH32 > SAAB DIAG screen hooks (UI fragment, see saab_diag/saab_diag_ui.h)
#include "saab_diag/saab_diag_ui.h"
// espTECH32 > TCM Mod screen hooks (UI fragment, see tcm_mod/tcm_mod_ui.h)
#include "tcm_mod/tcm_mod_ui.h"
void     drawCanLoggerFilterScreen(StripCanvas& c, const VehicleStateSnapshot& st);
void     tapCanLoggerFilterScreen(int16_t x, int16_t y, const VehicleStateSnapshot& st);
uint32_t canFilterUiComputeHash(uint32_t nowMs);
Icm2PersistedSettings s_lastSavedCfg{};
bool                  s_hasLastSavedCfg = false;

void buildPersistedSettingsStruct(Icm2PersistedSettings& cfg) {
    cfg.magic          = ICM_CFG_NVS_MAGIC;
    cfg.version        = ICM_CFG_NVS_VERSION;
    cfg.sidPage        = static_cast<uint8_t>(g_ui.uiSidPage % SID_PAGE_TOTAL);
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

            g_ui.uiSidPage           = static_cast<uint8_t>(cfg.sidPage % SID_PAGE_TOTAL);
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

            g_ui.uiSidPage           = static_cast<uint8_t>(cfg.sidPage % SID_PAGE_TOTAL);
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

            g_ui.uiSidPage           = static_cast<uint8_t>(cfg.sidPage % SID_PAGE_TOTAL);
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

            g_ui.uiSidPage           = static_cast<uint8_t>(cfg.sidPage % SID_PAGE_TOTAL);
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

            g_ui.uiSidPage       = static_cast<uint8_t>(v6.sidPage % SID_PAGE_TOTAL);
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

        g_ui.uiSidPage           = static_cast<uint8_t>(cfg.sidPage % SID_PAGE_TOTAL);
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

        g_ui.uiSidPage       = static_cast<uint8_t>(v3.sidPage % SID_PAGE_TOTAL);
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

        g_ui.uiSidPage       = static_cast<uint8_t>(v2.sidPage % SID_PAGE_TOTAL);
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

// ---- UX settings (icm2_ux) ---------------------------------------------------------------------
uint8_t uxCrc(const IcmUxSettings& u) {
    return icm_crc8_j1850(reinterpret_cast<const uint8_t*>(&u), sizeof(u) - 1U);
}

void uxDefaults(IcmUxSettings& u) {
    memset(&u, 0, sizeof(u));
    u.ver           = ICM_UX_NVS_VERSION;
    u.transStyle    = ICM_TRANS_OFF;                 // Transition MUST default to OFF
    u.comfortOn     = 1U;                            // Comfort Shut-Off defaults ON
    u.comfortSpeed  = 1U;                            // Smooth 850 ms
    u.borderStyle   = 1U;
    u.autoDimMode   = ((g_ui.dispGuardFlags & ICM_DISP_AUTO_DIM_SYNC) != 0U) ? 1U : 0U;
    u.nightFloorPct = 15U;
    u.dayCeilPct    = 100U;
    u.nightPanelScr = ((g_ui.dispGuardFlags & ICM_DISP_NIGHT_SCR_OFF) != 0U) ? 1U : 0U;
    u.nightWakeRule = 0U;
    u.reverseMode   = 0U;
    u.reverseHold   = 1U;
    u.sidWarnMode   = g_ui.sidSpeedWarnEnabled ? 1U : 0U;
    u.speedUnitKmh  = (g_ui.unitModeIdx == 0U) ? 1U : 0U;
    u.speedLimitKmh = static_cast<uint8_t>(constrain(static_cast<int>(lroundf(g_ui.sidSpeedWarnMph * 1.60934f)), 60, 220));
    u.blinkCount    = ((g_ui.specialFlags & ICM_SPEC_COMFORT_BLINKERS) != 0U) ? 3U : 0U;
    u.errFilter     = ((g_ui.dispGuardFlags & ICM_DISP_CRC_ALERTS) != 0U) ? 0U : 2U;
    u.errSrcMask    = UX_ERR_SRC_CAN | UX_ERR_SRC_THERMAL | UX_ERR_SRC_STORAGE;
    u.errDurIdx     = 1U;
    u.otMode        = 1U;
    u.otThreshIdx   = 2U;
    u.tempUnitF     = 1U;                            // Global TEMP UNITS defaults strictly to Fahrenheit (°F)
    u.flEnforcePart = 1U;
    u.flDryRun      = 0U;
    u.flSaveLog     = 1U;
    u.flMinBattIdx  = 1U;
    u.sidTransMode  = ICM_SID_TRANS_FADE;            // SID brightness transition defaults to FADE
    u.espBtnPassive = 1U;                            // ESP / Traction Button defaults ON in PASSIVE
    const uint8_t kAnyLegacyBlink = ICM_SPEC_COMFORT_BLINKERS | ICM_SPEC_EXTRA_FRONT_FOG |
                                    ICM_SPEC_EXTRA_REAR_FOG | ICM_SPEC_EXTRA_REAR_BRAKE |
                                    ICM_SPEC_EXTRA_REAR_REVERSE | ICM_SPEC_CHMSL_3BLINK;
    u.blinkersMaster = ((g_ui.specialFlags & kAnyLegacyBlink) != 0U || u.blinkCount != 0U) ? 1U : 0U;
    u.blinkTapWin    = 0U;                           // Normal 350ms
    u.blinkOppCancel = 1U;                           // Opposite-Tap Cancel ON
    u.blinkHwyPlus2  = 0U;                           // Highway Auto +2 OFF
    u.blinkHazAbort  = 1U;                           // Hazard / Full-Latch Abort ON
    u.fogLowSpdOnly  = 1U;                           // Front Fog Low-Speed (<25 MPH) ON
    u.hideQscanScan  = 1U;                           // Hide QuickDtc Scan defaults ON (true)
}

void uxSanitize(IcmUxSettings& u) {
    if (u.transStyle >= ICM_TRANS_COUNT) u.transStyle = ICM_TRANS_OFF;
    u.comfortOn     = (u.comfortOn != 0U) ? 1U : 0U;
    if (u.comfortSpeed > 2U)  u.comfortSpeed = 1U;
    if (u.borderStyle > 2U)   u.borderStyle = 1U;
    if (u.autoDimMode > 2U)   u.autoDimMode = 0U;
    u.nightFloorPct = static_cast<uint8_t>(constrain(static_cast<int>(u.nightFloorPct), 5, 50));
    u.dayCeilPct    = static_cast<uint8_t>(constrain(static_cast<int>(u.dayCeilPct), 50, 100));
    if (u.nightPanelScr > 3U) u.nightPanelScr = 0U;
    if (u.nightWakeRule > 2U) u.nightWakeRule = 0U;
    if (u.reverseMode > 3U)   u.reverseMode = 0U;
    if (u.reverseHold > 2U)   u.reverseHold = 1U;
    if (u.sidWarnMode > 3U)   u.sidWarnMode = 0U;
    u.speedUnitKmh  = (u.speedUnitKmh != 0U) ? 1U : 0U;
    u.speedLimitKmh = static_cast<uint8_t>(constrain(static_cast<int>(u.speedLimitKmh), 60, 220));
    if (u.blinkCount != 0U && (u.blinkCount < 3U || u.blinkCount > 5U)) u.blinkCount = 3U;
    if (u.errFilter > 2U)     u.errFilter = 0U;
    u.errSrcMask   &= 0x07U;
    if (u.errDurIdx > 2U)     u.errDurIdx = 1U;
    if (u.otMode > 2U)        u.otMode = 1U;
    if (u.otThreshIdx > 3U)   u.otThreshIdx = 2U;
    u.tempUnitF     = (u.tempUnitF != 0U) ? 1U : 0U;
    u.flEnforcePart = (u.flEnforcePart != 0U) ? 1U : 0U;
    u.flDryRun      = (u.flDryRun != 0U) ? 1U : 0U;
    u.flSaveLog     = (u.flSaveLog != 0U) ? 1U : 0U;
    if (u.flMinBattIdx > 3U)  u.flMinBattIdx = 1U;
    u.sidTransMode   = (u.sidTransMode != 0U) ? ICM_SID_TRANS_FADE : ICM_SID_TRANS_OFF;
    u.espBtnPassive  = (u.espBtnPassive != 0U) ? 1U : 0U;
    u.blinkersMaster = (u.blinkersMaster != 0U) ? 1U : 0U;
    if (u.blinkTapWin > 2U)   u.blinkTapWin = 0U;
    u.blinkOppCancel = (u.blinkOppCancel != 0U) ? 1U : 0U;
    u.blinkHwyPlus2  = (u.blinkHwyPlus2 != 0U) ? 1U : 0U;
    u.blinkHazAbort  = (u.blinkHazAbort != 0U) ? 1U : 0U;
    u.fogLowSpdOnly  = (u.fogLowSpdOnly != 0U) ? 1U : 0U;
    u.hideQscanScan  = (u.hideQscanScan != 0U) ? 1U : 0U;
}

// Keep the legacy NVS flags (and the C6 SPECIAL config) coherent with the new UX settings.
void uxApplyToLegacy() {
    uint8_t g = g_ui.dispGuardFlags;
    g = (g_ux.autoDimMode == 1U) ? static_cast<uint8_t>(g | ICM_DISP_AUTO_DIM_SYNC) : static_cast<uint8_t>(g & ~ICM_DISP_AUTO_DIM_SYNC);
    g = (g_ux.nightPanelScr == 1U) ? static_cast<uint8_t>(g | ICM_DISP_NIGHT_SCR_OFF) : static_cast<uint8_t>(g & ~ICM_DISP_NIGHT_SCR_OFF);
    g = static_cast<uint8_t>(g & ~ICM_DISP_REV_SCR_OFF);   // superseded by THEME > Reverse Screen modes
    g = (g_ux.errFilter != 2U) ? static_cast<uint8_t>(g | ICM_DISP_CRC_ALERTS) : static_cast<uint8_t>(g & ~ICM_DISP_CRC_ALERTS);
    g_ui.dispGuardFlags = g;
    g_ui.specialFlags = (g_ux.blinkCount != 0U) ? static_cast<uint8_t>(g_ui.specialFlags | ICM_SPEC_COMFORT_BLINKERS)
                                                : static_cast<uint8_t>(g_ui.specialFlags & ~ICM_SPEC_COMFORT_BLINKERS);
    g_ui.sidSpeedWarnEnabled = (g_ux.sidWarnMode != 0U);
    setErrorAlertsEnabled(g_ux.errFilter != 2U);
}

void saveUxSettingsNvs();

// ---- MAIN GAUGES configuration (APPS -> THEME -> MAIN GAUGES, persisted in NVS "icm2_gauges") --
struct __attribute__((packed)) MainGaugesConfig {
    uint32_t magic;       // 'MG01' = 0x4D473031UL
    uint8_t  showGauges;  // 1 = ON (default), 0 = OFF (minimalist OEM ICM2 main menu)
    uint8_t  enabledMask; // bits 0..6 for physical gauge IDs 0..6 (default 0x7F = all ON)
    uint8_t  slotOrder[HOME_GAUGE_CARD_COUNT]; // permutation of 0..6 defining carousel order
    uint8_t  crc8;
};

constexpr uint32_t MAIN_GAUGES_NVS_MAGIC = 0x4D473031UL;
MainGaugesConfig g_mainGauges{};

const char* homeGaugeName(uint8_t gid) {
    static const char* const kNames[HOME_GAUGE_CARD_COUNT] = {
        "BOOST", "RPM", "VOLTAGE", "COOLANT", "FUEL", "CEL", "TRIONIC"
    };
    return kNames[gid % HOME_GAUGE_CARD_COUNT];
}

[[maybe_unused]] const char* homeGaugeSubtitle(uint8_t gid) {
    static const char* const kSubs[HOME_GAUGE_CARD_COUNT] = {
        "Live & peak turbo boost (PSI)",
        "0-7000 RPM motorsport bar",
        "Battery voltage & charge zone",
        "Engine coolant temp & warn",
        "Fuel tank % & distance to empty",
        "Check Engine & active telltales",
        "T8 live timing, knock & misfire"
    };
    return kSubs[gid % HOME_GAUGE_CARD_COUNT];
}

void mainGaugesSetDefaults(MainGaugesConfig& cfg) {
    memset(&cfg, 0, sizeof(cfg));
    cfg.magic       = MAIN_GAUGES_NVS_MAGIC;
    cfg.showGauges  = 1U;
    cfg.enabledMask = 0x7FU;
    for (uint8_t i = 0U; i < HOME_GAUGE_CARD_COUNT; ++i) {
        cfg.slotOrder[i] = i;
    }
    cfg.crc8 = icm_crc8_j1850(reinterpret_cast<const uint8_t*>(&cfg), sizeof(cfg) - 1U);
}

void sanitizeMainGaugesConfig(MainGaugesConfig& cfg) {
    cfg.magic       = MAIN_GAUGES_NVS_MAGIC;
    cfg.showGauges  = (cfg.showGauges != 0U) ? 1U : 0U;
    cfg.enabledMask &= 0x7FU;
    uint8_t seen = 0U;
    uint8_t outIdx = 0U;
    uint8_t cleanOrder[HOME_GAUGE_CARD_COUNT]{};
    for (uint8_t i = 0U; i < HOME_GAUGE_CARD_COUNT; ++i) {
        const uint8_t g = cfg.slotOrder[i];
        if (g < HOME_GAUGE_CARD_COUNT && (seen & (1U << g)) == 0U) {
            seen |= static_cast<uint8_t>(1U << g);
            cleanOrder[outIdx++] = g;
        }
    }
    for (uint8_t g = 0U; g < HOME_GAUGE_CARD_COUNT; ++g) {
        if ((seen & (1U << g)) == 0U) {
            cleanOrder[outIdx++] = g;
        }
    }
    memcpy(cfg.slotOrder, cleanOrder, sizeof(cleanOrder));
    cfg.crc8 = icm_crc8_j1850(reinterpret_cast<const uint8_t*>(&cfg), sizeof(cfg) - 1U);
}

void saveMainGaugesNvs() {
    sanitizeMainGaugesConfig(g_mainGauges);
    Preferences p;
    if (p.begin("icm2_gauges", false)) {
        p.putBytes("mg_v1", &g_mainGauges, sizeof(g_mainGauges));
        p.end();
    }
}

void loadMainGaugesNvs() {
    mainGaugesSetDefaults(g_mainGauges);
    Preferences p;
    if (!p.begin("icm2_gauges", true)) return;
    MainGaugesConfig tmp{};
    const size_t n = p.getBytes("mg_v1", &tmp, sizeof(tmp));
    p.end();
    if (n == sizeof(tmp) && tmp.magic == MAIN_GAUGES_NVS_MAGIC) {
        const uint8_t crc = icm_crc8_j1850(reinterpret_cast<const uint8_t*>(&tmp), sizeof(tmp) - 1U);
        if (crc == tmp.crc8) {
            g_mainGauges = tmp;
            sanitizeMainGaugesConfig(g_mainGauges);
        }
    }
}

uint8_t activeHomeGaugeSlots(uint8_t outIds[HOME_GAUGE_CARD_COUNT]) {
    uint8_t cnt = 0U;
    for (uint8_t i = 0U; i < HOME_GAUGE_CARD_COUNT; ++i) {
        const uint8_t gid = g_mainGauges.slotOrder[i] % HOME_GAUGE_CARD_COUNT;
        if ((g_mainGauges.enabledMask & (1U << gid)) != 0U) {
            if (outIds) outIds[cnt] = gid;
            cnt++;
        }
    }
    return cnt;
}

uint8_t activeHomeGaugeCount() {
    return activeHomeGaugeSlots(nullptr);
}

bool isHomeGaugesVisible() {
    return (g_mainGauges.showGauges != 0U) && (activeHomeGaugeCount() > 0U);
}

int effectiveHomeListY() {
    return isHomeGaugesVisible() ? HOME_LIST_Y : (UI_CONTENT_TOP + 4);
}

uint8_t resolveActiveHomeGaugeId() {
    uint8_t ids[HOME_GAUGE_CARD_COUNT]{};
    const uint8_t cnt = activeHomeGaugeSlots(ids);
    if (cnt == 0U) {
        return static_cast<uint8_t>(g_ui.homeGaugeCard % HOME_GAUGE_CARD_COUNT);
    }
    const uint8_t cur = static_cast<uint8_t>(g_ui.homeGaugeCard % HOME_GAUGE_CARD_COUNT);
    for (uint8_t i = 0U; i < cnt; ++i) {
        if (ids[i] == cur) return cur;
    }
    g_ui.homeGaugeCard = ids[0];
    return ids[0];
}

void stepHomeGaugeCarousel(int dir) {
    uint8_t ids[HOME_GAUGE_CARD_COUNT]{};
    const uint8_t cnt = activeHomeGaugeSlots(ids);
    if (cnt <= 1U) {
        if (cnt == 1U) g_ui.homeGaugeCard = ids[0];
        return;
    }
    const uint8_t cur = resolveActiveHomeGaugeId();
    uint8_t curSlot = 0U;
    for (uint8_t i = 0U; i < cnt; ++i) {
        if (ids[i] == cur) {
            curSlot = i;
            break;
        }
    }
    const uint8_t nextSlot = (dir >= 0)
                                 ? static_cast<uint8_t>((curSlot + 1U) % cnt)
                                 : static_cast<uint8_t>((curSlot + cnt - 1U) % cnt);
    g_ui.homeGaugeCard = ids[nextSlot];
}

bool loadUxSettingsNvs() {
    IcmUxSettings u{};
    bool ok = false;
    bool migrated = false;
    const uint8_t kAnyLegacyBlink = ICM_SPEC_COMFORT_BLINKERS | ICM_SPEC_EXTRA_FRONT_FOG |
                                    ICM_SPEC_EXTRA_REAR_FOG | ICM_SPEC_EXTRA_REAR_BRAKE |
                                    ICM_SPEC_EXTRA_REAR_REVERSE | ICM_SPEC_CHMSL_3BLINK;
    auto seedV3Fields = [&](IcmUxSettings& dst) {
        dst.ver            = ICM_UX_NVS_VERSION;
        dst.espBtnPassive  = 1U; // defaults to ON across cold boots
        dst.blinkersMaster = (dst.blinkCount != 0U || (g_ui.specialFlags & kAnyLegacyBlink) != 0U) ? 1U : 0U;
        dst.blinkTapWin    = 0U; // Normal 350ms
        dst.blinkOppCancel = 1U; // ON
        dst.blinkHwyPlus2  = 0U; // OFF
        dst.blinkHazAbort  = 1U; // ON
        dst.fogLowSpdOnly  = 1U; // ON (<25 MPH)
        dst.hideQscanScan  = 1U; // ON (default hidden)
    };
    Preferences prefs;
    if (prefs.begin("icm2_ux", true)) {
        uint8_t raw[sizeof(IcmUxSettings)]{};
        const size_t n = prefs.getBytes("cfg", raw, sizeof(raw));
        prefs.end();
        if (n == sizeof(IcmUxSettings)) {
            memcpy(&u, raw, sizeof(u));
            ok = (u.ver == ICM_UX_NVS_VERSION) && (u.crc8 == uxCrc(u));
        } else if (n == sizeof(IcmUxSettingsV3)) {
            IcmUxSettingsV3 v3{};
            memcpy(&v3, raw, sizeof(v3));
            const uint8_t c3 = icm_crc8_j1850(reinterpret_cast<const uint8_t*>(&v3), sizeof(v3) - 1U);
            if (v3.ver == ICM_UX_NVS_VERSION_V3 && v3.crc8 == c3) {
                memset(&u, 0, sizeof(u));
                memcpy(&u, &v3, sizeof(v3) - 1U);
                u.ver           = ICM_UX_NVS_VERSION;
                u.hideQscanScan = 1U; // Default ON on first upgrade to v4
                ok              = true;
                migrated        = true;
            }
        } else if (n == sizeof(IcmUxSettingsV2)) {
            IcmUxSettingsV2 v2{};
            memcpy(&v2, raw, sizeof(v2));
            const uint8_t c2 = icm_crc8_j1850(reinterpret_cast<const uint8_t*>(&v2), sizeof(v2) - 1U);
            if (v2.ver == ICM_UX_NVS_VERSION_V2 && v2.crc8 == c2) {
                memset(&u, 0, sizeof(u));
                memcpy(&u, &v2, sizeof(v2) - 1U);
                seedV3Fields(u);
                ok       = true;
                migrated = true;
            }
        } else if (n == sizeof(IcmUxSettingsV1)) {
            IcmUxSettingsV1 v1{};
            memcpy(&v1, raw, sizeof(v1));
            const uint8_t c1 = icm_crc8_j1850(reinterpret_cast<const uint8_t*>(&v1), sizeof(v1) - 1U);
            if (v1.ver == ICM_UX_NVS_VERSION_V1 && v1.crc8 == c1) {
                memset(&u, 0, sizeof(u));
                memcpy(&u, &v1, sizeof(v1) - 1U);
                u.sidTransMode = ICM_SID_TRANS_FADE;
                seedV3Fields(u);
                ok       = true;
                migrated = true;
            }
        }
    }
    if (!ok) {
        uxDefaults(u);   // first boot / migration: seeded from the legacy toggles
    }
    bool hadGlobalTemp = false;
    const bool globalTempF = icmLoadGlobalTempUnitF(&hadGlobalTemp);
    if (hadGlobalTemp) {
        u.tempUnitF = globalTempF ? 1U : 0U;
    } else {
        u.tempUnitF = 1U; // Default to Fahrenheit (°F) when dedicated temp-unit record is first initialized
    }
    uxSanitize(u);
    g_ux = u;
    if (migrated || !hadGlobalTemp) {
        saveUxSettingsNvs();
    }
    return ok;
}

void saveUxSettingsNvs() {
    uxSanitize(g_ux);
    g_ux.ver  = ICM_UX_NVS_VERSION;
    g_ux.crc8 = uxCrc(g_ux);
    Preferences prefs;
    if (prefs.begin("icm2_ux", false)) {
        prefs.putBytes("cfg", &g_ux, sizeof(g_ux));
        prefs.end();
    }
    icmSaveGlobalTempUnitF(g_ux.tempUnitF != 0U);
    icmSaveTransitionStyleNvs(g_ux.transStyle);   // readable from every standalone boot mode
    icmSaveTransitionAccentNvs(g_ui.pal.primary);
    g_displayHw.configureRevealVisual(g_ux.transStyle, 0U, g_ui.pal.primary);
    s_uxDirty = false;
}

// Commit a UX change: legacy mirrors + both NVS blobs immediately (user taps are rare).
void uxCommit() {
    uxApplyToLegacy();
    saveUxSettingsNvs();
    commitSettingsNvsNow();
    g_ui.rowsNeedCheck = true;
}

uint16_t uxComfortFadeMs() {
    static const uint16_t kMs[3] = { 400U, 850U, 1500U };
    return kMs[g_ux.comfortSpeed % 3U];
}

uint8_t uxPctToLevel(uint8_t pct) {
    return static_cast<uint8_t>((static_cast<uint16_t>(pct) * 255U + 50U) / 100U);
}

uint8_t uxThresholdC() {
    static const uint8_t kC[4] = { 65U, 70U, 75U, 80U };
    return kC[g_ux.otThreshIdx % 4U];
}

uint16_t uxErrDurationMs() {
    static const uint16_t kMs[3] = { 2000U, 4000U, 8000U };
    return kMs[g_ux.errDurIdx % 3U];
}

uint16_t uxFlasherMinMv() {
    static const uint16_t kMv[4] = { 0U, 11500U, 12000U, 12500U };
    return kMv[g_ux.flMinBattIdx % 4U];
}

// Speed warning limit in MPH (the SID renderer / C6 always work in MPH)
uint8_t uxSpeedLimitMph() {
    if (g_ux.speedUnitKmh != 0U) {
        return static_cast<uint8_t>(constrain(static_cast<int>(lroundf(g_ux.speedLimitKmh / 1.60934f)), 20, 150));
    }
    return static_cast<uint8_t>(constrain(static_cast<int>(g_ui.sidSpeedWarnMph), 35, 140));
}

StackFrame& curFrame() {
    return g_ui.stack[g_ui.depth - 1U];
}

bool gameHexModalOpen();
bool vehicleAlertModalActive();
void onEnterHubSubScreen(ScreenId next);

bool isZeroTopHubScreen(ScreenId scr) {
    if (g_ui.shellApp != UI_SHELL_NONE) return false;
    switch (scr) {
        case SCR_SETTINGS:
        case SCR_CAT_APPS:
        case SCR_CAT_GAMES:
        case SCR_CAT_THEME:
        case SCR_CAT_SYSTEM:
        case SCR_APP_USB_CAN:
        case SCR_SPECIAL_LOGGING:
        case SCR_CAN_LOGGER_FILTER:
        case SCR_SPECIAL_PASSTHROUGH:
        case SCR_USB_SD_DRIVE:
        case SCR_SECURITY_ACCESS:
        case SCR_SECURITY_RESTORE:
        case SCR_BLINKERS_APP:
        case SCR_QSCAN_DTC:
        case SCR_GAME_DETAIL:
        case SCR_GAME_ROM_PICK:
        case SCR_GAME_SAVES:
        case SCR_GAME_CHEATS:
        case SCR_TH_COLORS:
        case SCR_TH_TRANSITIONS:
        case SCR_TH_AUTODIM:
        case SCR_TH_REVERSE:
        case SCR_TH_SID:
        case SCR_TH_SID_CUSTOM:
        case SCR_TH_MAIN_GAUGES:
        case SCR_TH_GAUGE_TEST:
        case SCR_EXTRA_THEME:
        case SCR_SYS_BUS_MODE:
        case SCR_SYS_ACC_START:
        case SCR_SYS_ERR_TOAST:
        case SCR_SYS_OVERTEMP:
        case SCR_SYS_HW_STATUS:
        case SCR_EXTRA_ICM2_OBUS:
        case SCR_OBUS_INFO:
        case SCR_SPECIAL_EXTRA_BLINK:
        case SCR_SYS_INFO:
        case SCR_ERR_LOG:
            return true;
        default:
            return false;
    }
}

bool isHeaderlessShellScreen(ScreenId scr) {
    return saabDiagUiIsScreen(scr) &&
           (saabDiagUiGetLaunchRole() == SAAB_ROLE_MARRIAGE ||
            saabDiagUiGetLaunchRole() == SAAB_ROLE_KEYS);
}

int subHeaderHeight(ScreenId scr) {
    if (isHeaderlessShellScreen(scr)) return 0;
    return isZeroTopHubScreen(scr) ? UI_HUB_ZERO_HDR_H : UI_SUB_H;
}

int subBodyTopY(ScreenId scr) {
    if (isHeaderlessShellScreen(scr)) return UI_CONTENT_TOP;
    return UI_SUB_BODY_TOP;
}

bool isCustomAppMatteListScreen(ScreenId scr) {
    switch (scr) {
        case SCR_CAT_APPS:
        case SCR_APP_USB_CAN:
        case SCR_SECURITY_ACCESS:
        case SCR_SECURITY_RESTORE:
        case SCR_BLINKERS_APP:
        case SCR_CAT_GAMES:
        case SCR_GAME_DETAIL:
        case SCR_GAME_ROM_PICK:
        case SCR_GAME_SAVES:
        case SCR_GAME_CHEATS:
        case SCR_CAT_THEME:
        case SCR_TH_COLORS:
        case SCR_TH_TRANSITIONS:
        case SCR_TH_AUTODIM:
        case SCR_TH_REVERSE:
        case SCR_TH_SID:
        case SCR_TH_SID_CUSTOM:
        case SCR_TH_MAIN_GAUGES:
        case SCR_TH_GAUGE_TEST:
        case SCR_CAT_SYSTEM:
        case SCR_SYS_BUS_MODE:
        case SCR_SYS_ACC_START:
        case SCR_SYS_ERR_TOAST:
        case SCR_SYS_OVERTEMP:
        case SCR_SYS_HW_STATUS:
        case SCR_EXTRA_ICM2_OBUS:
        case SCR_OBUS_INFO:
        case SCR_SPECIAL_EXTRA_BLINK:
        case SCR_SYS_INFO:
        case SCR_ERR_LOG:
        case SCR_FLASHER_BROWSER:
        case SCR_FLASHER_SETTINGS:
            return true;
        default:
            return false;
    }
}

int rowHeightForScreen(ScreenId scr) {
    if (scr == SCR_HOME) return ROW_H_HOME;
    if (scr == SCR_SECURITY_RESTORE) return 58;
    if (scr == SCR_FLASHER_BROWSER) return 52;
    if (isCustomAppMatteListScreen(scr)) return 50;
    return ROW_H;
}

bool isStandaloneToolScreen(ScreenId scr) {
    return scr == SCR_QSCAN_DTC ||
           scr == SCR_CAN_LOGGER_FILTER ||
           scr == SCR_USB_SD_DRIVE ||
           scr == SCR_FLASHER_BROWSER ||
           scr == SCR_FLASHER_DETAIL ||
           scr == SCR_FLASHER_PROGRESS ||
           saabDiagUiIsScreen(scr) ||
           tcmModUiIsScreen(scr);
}

bool isSwipeNavActive(ScreenId scr, bool ptLocked = false) {
    if (!g_ui.navSwipeMode) return false;
    if (isStandaloneToolScreen(scr)) return false;
    if (ptLocked || (g_ui.confirmKind != UI_CONFIRM_NONE) ||
        g_ui.launchOverlayActive || flasherUiModalActive() || tcmModUiModalActive() ||
        gameHexModalOpen() || vehicleAlertModalActive()) {
        return false;
    }
    return true;
}

int effectiveBodyBot(ScreenId scr, bool ptLocked = false) {
    if (isHeaderlessShellScreen(scr)) return ICM_LCD_HEIGHT - 2;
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
    return isSwipeNavActive(scr, false) ? 36 : THEME_SL_ROW_H;
}

int themeSliderGap(ScreenId scr) {
    return isSwipeNavActive(scr, false) ? 8 : THEME_SL_GAP;
}

int themeActionY(ScreenId scr) {
    return isSwipeNavActive(scr, false) ? 236 : THEME_ACT_Y;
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
    const bool modalLock = (g_ui.confirmKind != UI_CONFIRM_NONE) || (g_ui.lcdTestStep != 0U) ||
                           flasherUiCapturesNav(scr) || tcmModUiCapturesNav(scr) ||
                           gameHexModalOpen() || vehicleAlertModalActive();
    const bool needRaw = g_ui.launchOverlayActive;
    const bool allowCarousel = !needRaw && !ptLock && !usbSdLock && !modalLock;
    const bool allowSwipeNav = allowCarousel && (scr != SCR_CAN_LOGGER_FILTER) &&
                               (isStandaloneToolScreen(scr) || g_ui.navSwipeMode);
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
    canLogFilterSetUiLiveActive(scr == SCR_SPECIAL_LOGGING || scr == SCR_CAN_LOGGER_FILTER);
    if (allowCarousel && scr == SCR_HOME && isHomeGaugesVisible()) {
        setTouchCarouselZone(true, static_cast<int16_t>(HOME_GAUGE_Y - 2), static_cast<int16_t>(effectiveHomeListY() - 1));
    } else if (allowCarousel && scr == SCR_FLASHER_DETAIL) {
        setTouchCarouselZone(true, static_cast<int16_t>(UI_SUB_BODY_TOP), static_cast<int16_t>(UI_BODY_BOT - 44));
    } else if (allowCarousel && scr == SCR_QSCAN_DTC) {
        setTouchCarouselZone(true, static_cast<int16_t>(QSCAN_LIST_TOP + 24), static_cast<int16_t>(QSCAN_LIST_BOT));
    } else {
        setTouchCarouselZone(false, 0, 0);
    }
    if (scr != SCR_EXTRA_THEME) {
        g_ui.activeSlider = -1;
    }
    if (scr != SCR_QSCAN_DTC) {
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
    markDirtyYRange(UI_TOP, UI_ERR_TOAST_BOT);
}

void markDirtySubHeader() {
    markDirtyYRange(UI_TOP, UI_SUB_BODY_TOP);
}

void markDirtyBody() {
    markDirtyYRange(UI_TOP, UI_BODY_BOT);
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

SasCardInfo     s_sasUiInfo{};
SecVaultStatus  s_secVaultStatus{};
bool            s_sasUiValid      = false;
char            s_sasUiStatus[48] = "READY";
uint32_t        s_sasVirginArmUntilMs = 0U;
bool            s_prevSasArmed        = false;
SasBackupEntry* s_sasBackups          = nullptr; // Allocated dynamically in OPI PSRAM (160 vehicles)
size_t          s_sasBackupsCap       = 0U;
size_t          s_sasBackupCount      = 0U;
char            s_sasRestorePendingFile[96] = "";
char            s_sasRestorePendingVin[24]  = "";
uint8_t         s_blinkersTab               = 0U; // 0 = COMFORT, 1 = EXTRA BLINKERS

void ensureSasBackupsPsram() {
    if (s_sasBackups != nullptr) return;
    void* p = heap_caps_calloc(SAS_MAX_BACKUP_CARS, sizeof(SasBackupEntry), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (p) {
        s_sasBackups    = static_cast<SasBackupEntry*>(p);
        s_sasBackupsCap = SAS_MAX_BACKUP_CARS;
        return;
    }
    p = heap_caps_calloc(32U, sizeof(SasBackupEntry), MALLOC_CAP_8BIT);
    if (p) {
        s_sasBackups    = static_cast<SasBackupEntry*>(p);
        s_sasBackupsCap = 32U;
    }
}

bool sasVirginArmed(uint32_t nowMs) {
    return (s_sasVirginArmUntilMs != 0U) && (static_cast<int32_t>(nowMs - s_sasVirginArmUntilMs) < 0);
}

// USB PASSTHROUGH screen session: keeps the ACTIVE/STOPPED panel (with frozen counters) after STOP
UsbPassthroughMode s_ptLastMode    = PT_OFF;
bool               s_ptSessionView = false;

void refreshSasBackupsList() {
    ensureSasBackupsPsram();
    if (!s_sasBackups || s_sasBackupsCap == 0U) {
        s_sasBackupCount = 0U;
        return;
    }
    s_sasBackupCount = sasListBackups(s_sasBackups, s_sasBackupsCap);
}

void refreshSasUiInfo() {
    UiBusyLockScope busyLock("PLEASE WAIT...", "Scanning SD Security Vault...");
    sasInspectCard(s_sasUiInfo);
    secVaultSyncFromTech2(s_secVaultStatus);
    refreshSasBackupsList();
    if (s_secVaultStatus.bannerTitle[0] != '\0') {
        strncpy(s_sasUiStatus, s_secVaultStatus.bannerTitle, sizeof(s_sasUiStatus) - 1U);
        s_sasUiStatus[sizeof(s_sasUiStatus) - 1U] = '\0';
    }
    s_sasUiValid = true;
    g_ui.rowsNeedCheck = true;
}

void pushScreen(ScreenId next, const VehicleStateSnapshot* st = nullptr) {
    if (g_ui.depth >= 10U) return;
    releaseAllMomentaryControls(millis(), false, nullptr);
    g_ui.homeBackTapCount = 0U;
    if (next == SCR_SECURITY_ACCESS) {
        s_sasUiValid = false;
        s_sasVirginArmUntilMs = 0U;
        refreshSasUiInfo();
    } else if (next == SCR_SECURITY_RESTORE) {
        UiBusyLockScope busyLock("PLEASE WAIT...", "Reading SD Backups...");
        refreshSasBackupsList();
    } else if (next == SCR_GAME_DETAIL || next == SCR_GAME_ROM_PICK ||
               next == SCR_GAME_SAVES  || next == SCR_GAME_CHEATS) {
        onEnterHubSubScreen(next);
    }
    if (next == SCR_SPECIAL_PASSTHROUGH) {
        s_ptSessionView = (getUsbPassthroughMode() != PT_OFF);
        if (s_ptSessionView) s_ptLastMode = getUsbPassthroughMode();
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
    if (g_ui.depth > 0U && curFrame().screen == SCR_SAAB_DIAG_ACTUATORS && next != SCR_SAAB_DIAG_ACTUATORS) {
        saabDiagUiOnLeaveScreen(SCR_SAAB_DIAG_ACTUATORS);
    }
    if (g_ui.depth > 0U && g_ui.menuAutoCenterActive) {
        curFrame().scrollPx = g_ui.menuScrollTarget;
    }
    const bool allowPageTrans =
        (g_ux.transStyle != ICM_TRANS_OFF) && g_ui.bootRevealDone &&
        ((g_ui.shellApp == UI_SHELL_FLASHER && !flasherEngine().isRunning()) ||
         g_ui.shellApp == UI_SHELL_SAAB_DIAG ||
         saabDiagUiIsScreen(next));
    if (allowPageTrans) {
        const bool hdrless = isHeaderlessShellScreen(next);
        g_displayHw.armPageTransition(-1,
                                      hdrless ? UI_CONTENT_TOP : UI_SUB_BODY_TOP,
                                      hdrless ? ICM_LCD_HEIGHT : UI_BODY_BOT,
                                      g_ux.transStyle, g_ui.pal.primary);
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
    } else if (saabDiagUiIsScreen(leaving)) {
        saabDiagUiOnLeaveScreen(leaving);
    } else if (leaving == SCR_EXTRA_THEME && !themesEqual(g_ui.liveTheme, g_ui.savedTheme)) {
        g_ui.liveTheme = g_ui.savedTheme;
        computeThemePalette(g_ui.liveTheme, g_ui.pal);
        g_ui.themeSeq++;
        showToast("THEME REVERTED");
    }
    const bool allowPageTrans =
        (g_ux.transStyle != ICM_TRANS_OFF) && g_ui.bootRevealDone &&
        ((g_ui.shellApp == UI_SHELL_FLASHER && !flasherEngine().isRunning()) ||
         g_ui.shellApp == UI_SHELL_SAAB_DIAG ||
         saabDiagUiIsScreen(leaving));
    if (allowPageTrans) {
        const bool hdrless = isHeaderlessShellScreen(curFrame().screen);
        g_displayHw.armPageTransition(+1,
                                      hdrless ? UI_CONTENT_TOP : UI_SUB_BODY_TOP,
                                      hdrless ? ICM_LCD_HEIGHT : UI_BODY_BOT,
                                      g_ux.transStyle, g_ui.pal.primary);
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
    const uint8_t uCfg  = (g_ux.tempUnitF != 0U) ? 0x20U : 0x10U;
    const uint8_t lMask = (g_ui.lockModeIdx == 1U) ? 0x10U : 0x00U;
    cmd.data.custom310.unit_cfg       = uCfg;
    cmd.data.custom310.door_lock_mask = lMask;
    uint8_t img[8] = {
        uCfg,
        static_cast<uint8_t>(g_ui.unitModeIdx % 3U),
        static_cast<uint8_t>(g_ui.climateAcMode % 3U),
        0x42, 0x40, 0x00, lMask,
        static_cast<uint8_t>(0x80U | (g_ux.tempUnitF ? 0x01U : 0x00U))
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
    cmd.data.sidAct.action       = static_cast<uint8_t>(act);
    cmd.data.sidAct.pageIdx      = pageIdx;
    cmd.data.sidAct.audioSrc     = g_ui.audioSrc;
    cmd.data.sidAct.clock24h     = g_ui.clock24h ? 1U : 0U;
    cmd.data.sidAct.nightPanel   = g_ui.nightPanel ? 1U : 0U;
    cmd.data.sidAct.manualBrt    = g_ui.manualBrt;
    cmd.data.sidAct.unitModeIdx  = g_ui.unitModeIdx;
    cmd.data.sidAct.deltaVal     = deltaVal;
    cmd.data.sidAct.sidTransMode = g_ux.sidTransMode;
    cmd.data.sidAct.tempUnitF    = g_ux.tempUnitF ? 1U : 0U;
    pushUiCommand(cmd);
}

void toggleGlobalTempUnit() {
    g_ux.tempUnitF = g_ux.tempUnitF ? 0U : 1U;
    uxCommit();
    sendSidAction(SID_ACT_SYNC_PREFS);
    // Sync outbound 0x310 unit bits (s3_master.ino transmits 0x310 ONLY when Bus Mode is ACTIVE; silent in PASSIVE)
    sendCustom310();
    g_ui.rowsNeedCheck = true;
    markDirtyAll();
    showToast(g_ux.tempUnitF ? "TEMP UNITS: F" : "TEMP UNITS: C", 1100UL);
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

bool pushStartBusSessionBusy(ScreenId scr, const VehicleStateSnapshot& st) {
    return (st.ptMode != PT_OFF) || isFlashSafeActive() ||
           flasherBusSessionActive() || flasherUiKeepAwake() ||
           saabDiagBusSessionActive() || saabDiagUiKeepAwake(scr) ||
           tcmModUiKeepAwake(scr) ||
           usbSdAppIsActive();
}

bool pushStartKeyOn(const VehicleStateSnapshot& st) {
    return (st.powerMode >= ICM_PWR_IGN_ON) && ((st.statusBits & ICM_TEL_IGN_ON) != 0U);
}

bool pushStartGearParked(const VehicleStateSnapshot& st) {
    return (!st.reverseActive) &&
           (st.gearPrndm == 0U || st.gearPrndm == 1U || st.gearPrndm == 3U);
}

bool pushStartStationary500ms(const VehicleStateSnapshot& st, uint32_t nowMs) {
    return (st.speedKph10 == 0U) && (st.zeroSpeedSinceMs != 0U) &&
           (icm_elapsed_ms(nowMs, st.zeroSpeedSinceMs) >= 500UL);
}

uint8_t composeBusTxFlagsForMode(uint8_t baseFlags) {
    uint8_t f = static_cast<uint8_t>(baseFlags & ~(ICM_BUSTX_ESP_BTN_PASSIVE | ICM_BUSTX_BLINKERS_MASTER));
    if (g_ux.espBtnPassive != 0U)  f = static_cast<uint8_t>(f | ICM_BUSTX_ESP_BTN_PASSIVE);
    if (g_ux.blinkersMaster != 0U) f = static_cast<uint8_t>(f | ICM_BUSTX_BLINKERS_MASTER);
    return f;
}

uint8_t packBlinkCountByte() {
    if (g_ux.blinkersMaster == 0U) return 0U;
    uint8_t b = 0U;
    if (g_ux.blinkCount >= 3U && g_ux.blinkCount <= 5U) {
        b |= static_cast<uint8_t>(g_ux.blinkCount & ICM_BLINK_CNT_MASK);
    }
    if (g_ux.blinkTapWin == 1U)      b |= ICM_BLINK_TAP_SHORT_250;
    else if (g_ux.blinkTapWin == 2U) b |= ICM_BLINK_TAP_RELAXED_450;
    else                             b |= ICM_BLINK_TAP_NORMAL_350;
    if (g_ux.blinkOppCancel == 0U)   b |= ICM_BLINK_OPT_NO_OPP_CANCEL;
    if (g_ux.blinkHwyPlus2 != 0U)    b |= ICM_BLINK_OPT_HIGHWAY_PLUS2;
    if (g_ux.blinkHazAbort == 0U)    b |= ICM_BLINK_OPT_NO_HAZ_ABORT;
    if (g_ux.fogLowSpdOnly == 0U)    b |= ICM_BLINK_OPT_FOG_ALL_SPEEDS;
    return b;
}

void sendSpecialCfg() {
    normalizeExtraMaster();
    g_ui.busTxFlags = composeBusTxFlagsForMode(g_ui.busTxFlags);
    constexpr uint8_t kAllLightingFlags =
        ICM_SPEC_COMFORT_BLINKERS | ICM_SPEC_EXTRA_MASTER |
        ICM_SPEC_EXTRA_FRONT_FOG | ICM_SPEC_EXTRA_REAR_FOG |
        ICM_SPEC_EXTRA_REAR_BRAKE | ICM_SPEC_EXTRA_REAR_REVERSE |
        ICM_SPEC_CHMSL_3BLINK;
    uint8_t outSpec = g_ui.specialFlags;
    if (g_ux.blinkersMaster == 0U) {
        outSpec = static_cast<uint8_t>(outSpec & ~kAllLightingFlags);
    } else if (g_ux.blinkCount >= 3U && g_ux.blinkCount <= 5U) {
        outSpec = static_cast<uint8_t>(outSpec | ICM_SPEC_COMFORT_BLINKERS);
    } else {
        outSpec = static_cast<uint8_t>(outSpec & ~ICM_SPEC_COMFORT_BLINKERS);
    }
    UiOutboundCmd cmd{};
    cmd.type = UI_CMD_SPECIAL_CFG;
    cmd.data.specialCfg.special_flags = outSpec;
    cmd.data.specialCfg.cfg_seq       = g_ui.specialCfgSeq++;
    cmd.data.specialCfg.debug_mode    = g_ui.debugMode;
    cmd.data.specialCfg.bus_tx_flags  = static_cast<uint8_t>((g_ui.busTxFlags & 0x7FU) | ICM_BUSTX_CFG_VALID);
    cmd.data.specialCfg.blink_count   = packBlinkCountByte();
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
        sendCrankCmd(ICM_CRANK_STOP);
    }
    if (wasActive && curFrame().screen == SCR_DASH_CTRL) {
        markDirtyYRange(UI_SUB_BODY_TOP, ICM_LCD_HEIGHT);
    }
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

// =============================================================================
// UNIFIED CONFIRMATION MODAL ("Are you sure you want to launch?" / "... exit?")
// =============================================================================
[[maybe_unused]] bool uiConfirmOpen() {
    return g_ui.confirmKind != UI_CONFIRM_NONE;
}

void openConfirm(UiConfirmKind kind, UiPendingAction act, const char* subtitle) {
    releaseAllMomentaryControls(millis(), false, nullptr);
    g_ui.confirmKind   = kind;
    g_ui.confirmAction = act;
    strncpy(g_ui.confirmSubtitle, subtitle ? subtitle : "", sizeof(g_ui.confirmSubtitle) - 1U);
    g_ui.confirmSubtitle[sizeof(g_ui.confirmSubtitle) - 1U] = '\0';
    g_ui.scrollVel     = 0.0f;
    syncTouchModeForCurrentScreen();
    markDirtyAll();
}

void cancelConfirm() {
    g_ui.confirmKind   = UI_CONFIRM_NONE;
    g_ui.confirmAction = UI_ACT_NONE;
    syncTouchModeForCurrentScreen();
    markDirtyAll();
}

void gameRestoreSelectedBackup();
void gameDeleteSelectedBackup();

// Dismiss the dialog cleanly (no status text). Immediate in-app actions (SECURITY ACCESS / CAN FILTER / GAMES)
// execute directly here; standalone reboot actions defer until a clean frame is back in GRAM.
void acceptConfirm() {
    const UiPendingAction act = g_ui.confirmAction;
    g_ui.confirmKind   = UI_CONFIRM_NONE;
    g_ui.confirmAction = UI_ACT_NONE;

    if (act == UI_ACT_GAME_RESTORE_BAK) {
        gameRestoreSelectedBackup();
        syncTouchModeForCurrentScreen();
        markDirtyAll();
        return;
    }
    if (act == UI_ACT_GAME_DELETE_BAK) {
        gameDeleteSelectedBackup();
        syncTouchModeForCurrentScreen();
        markDirtyAll();
        return;
    }

    if (act == UI_ACT_SAS_GRANT) {
        showToast("SAS GRANT DISABLED IN BUILD", 2000UL);
        syncTouchModeForCurrentScreen();
        markDirtyAll();
        return;
    }
    if (act == UI_ACT_SAS_VIRGIN) {
        const bool ok = sasRemoveAccess(s_sasUiInfo, s_sasUiStatus, sizeof(s_sasUiStatus));
        secVaultSyncFromTech2(s_secVaultStatus);
        refreshSasBackupsList();
        s_sasUiValid = true;
        g_ui.rowsNeedCheck = true;
        showToast(ok ? "VIRGINIZED (ROLLBACK SAVED)" : s_sasUiStatus, 2400UL);
        syncTouchModeForCurrentScreen();
        markDirtyAll();
        return;
    }
    if (act == UI_ACT_SAS_RESTORE) {
        const bool ok = sasRestoreSsa(s_sasRestorePendingFile, s_sasUiInfo, s_sasUiStatus, sizeof(s_sasUiStatus));
        secVaultSyncFromTech2(s_secVaultStatus);
        refreshSasBackupsList();
        s_sasUiValid = true;
        g_ui.rowsNeedCheck = true;
        if (ok && curFrame().screen == SCR_SECURITY_RESTORE) {
            popScreen();
        }
        showToast(ok ? "LOADED TO TECH2.BIN + VAULT" : s_sasUiStatus, 2400UL);
        syncTouchModeForCurrentScreen();
        markDirtyAll();
        return;
    }
    if (act == UI_ACT_CAN_FILT_CLR) {
        canLogFilterClearAllIds(true);
        showToast("CLEARED ALL WHITELIST IDs", 1600UL);
        syncTouchModeForCurrentScreen();
        markDirtyAll();
        return;
    }

    g_ui.pendingAction    = act;
    g_ui.pendingFrameDone = false;
    if (g_ui.shellApp == UI_SHELL_NONE) {
        commitSettingsNvsNow();
    }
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

void applyDebugMode(uint8_t mode) {
    g_ui.debugMode = (mode <= ICM_DBG_MODE_MAX) ? mode : static_cast<uint8_t>(ICM_DBG_ON_PASSIVE);
    // Automatically turn SYSTEM > Bus Mode > ICM2 / O-BUS toggles ON or OFF to match the mode,
    // while preserving persisted PASSIVE ESP / Blinkers master switches.
    g_ui.busTxFlags = composeBusTxFlagsForMode(icm_default_bustx_for_debug(g_ui.debugMode));

    g_ui.lastSentBusModeFlags = 0xFFU;
    sendSpecialCfg();
    if ((g_ui.busTxFlags & ICM_BUSTX_ICM2_PERIODIC) != 0U) {
        sendDashButton(ICM_BTN_NIGHT_PANEL,
                       g_ui.nightPanel ? ICM_BTN_ACT_PRESS : ICM_BTN_ACT_RELEASE,
                       0U, g_ui.manualBrt);
        sendCustom310();
    }
    commitSettingsNvsNow();
    g_ui.rowsNeedCheck = true;
    if (g_ui.debugMode == ICM_DBG_ON_PASSIVE) {
        showToast("BUS MODE: PASSIVE");
    } else if (g_ui.debugMode == ICM_DBG_ON_FAKE) {
        showToast("BUS MODE: ACTIVE (FAKE ICM)");
    } else {
        showToast("BUS MODE: ACTIVE");
    }
}

void cycleDebugMode() {
    uint8_t next = ICM_DBG_ON_PASSIVE;
    if (g_ui.debugMode == ICM_DBG_ON_PASSIVE)      next = ICM_DBG_ON_ESP_BTN;
    else if (g_ui.debugMode == ICM_DBG_ON_ESP_BTN) next = ICM_DBG_ON_FAKE;
    else if (g_ui.debugMode == ICM_DBG_ON_FAKE)    next = ICM_DBG_OFF;
    applyDebugMode(next);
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

    if (g_ui.hubPressedTile >= 0) {
        g_ui.hubPressedTile = -1;
        dirtyBody = true;
    }
    if (g_ui.listPressedRow >= 0) {
        g_ui.listPressedRow = -1;
        dirtyBody = true;
    }

    if (g_ui.stepperHolding) {
        g_ui.stepperHolding    = false;
        g_ui.stepperHoldNextMs = 0U;
        dirtyBody              = true;
    }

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
            if (g_ui.debugMode == ICM_DBG_ON_PASSIVE && g_ux.espBtnPassive == 0U) {
                showToast("ENABLE ESP BTN IN BUS MODE", 1800UL);
                break;
            }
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
    char     label[36];
    char     value[28];
    bool     hasSubmenu;
    bool     placeholder;
    uint8_t  kind;     // UiRowKind
    uint32_t swatch;   // ROW_SWATCH colour (RGB888)
};

// Off-stack persistent buffers for Task_UiRender (saves >14 KB of stack)
// Quick DTC list snapshot: moved from static DRAM to PSRAM (allocated in initIcm2Ui) so the
// standalone games' code can link without starving normal ICM67's internal heap.
DtcEntry             s_uiDtcFallback[1]{};
DtcEntry*            s_uiDtcEntries = s_uiDtcFallback;
size_t               s_uiDtcCap     = 1U;
size_t               s_uiDtcCount = 0U;

// QuickDtc -> SAABWIS Fault-Trace handoff (direct DTC code + module/VIN context)
int  s_wisTraceIdx       = -1;
char s_wisTraceCode[16]  = "";
char s_wisTraceDoc[24]   = "";
char s_wisJumpModel[8]   = "9440";
char s_wisJumpYear[6]    = "2006";
char s_wisModalPrompt[44]= "";
char s_wisModalSub[52]   = "";
// SYSTEM > UPDATE S3 FROM SD: validated /FIRMWARE/s3_master.bin description (confirm modal sub-line)
char s_s3FwSdInfo[64]    = "";

void qscanDeriveWisModelYear(const char* vin, char outModel[8], char outYear[6]) {
    strcpy(outModel, "9440");
    strcpy(outYear,  "2006");
    if (!vin || strlen(vin) < 10U) return;
    if ((vin[0] == 'Y' || vin[0] == 'y') && (vin[1] == 'S' || vin[1] == 's') && vin[2] == '3') {
        if (vin[3] == 'E' || vin[3] == 'e') strcpy(outModel, "9600");
        else                                strcpy(outModel, "9440");
    }
    const char yc = vin[9];
    if (yc >= '3' && yc <= '9') {
        snprintf(outYear, 6U, "200%c", yc);
    } else if (yc == 'A' || yc == 'a') {
        strcpy(outYear, "2010");
    } else if (yc == 'B' || yc == 'b') {
        strcpy(outYear, "2011");
    } else if (yc == 'C' || yc == 'c') {
        strcpy(outYear, "2012");
    }
}

void qscanOpenSaabWisConfirm(const DtcEntry& e, const VehicleStateSnapshot& st) {
    qscanDeriveWisModelYear(st.vin, s_wisJumpModel, s_wisJumpYear);
    strncpy(s_wisTraceCode, e.code, sizeof(s_wisTraceCode) - 1U);
    s_wisTraceCode[sizeof(s_wisTraceCode) - 1U] = '\0';
    snprintf(s_wisTraceDoc, sizeof(s_wisTraceDoc), "DTC:%s", s_wisTraceCode);

    if (e.failure_type != 0U) {
        snprintf(s_wisModalPrompt, sizeof(s_wisModalPrompt),
                 "OPEN SAABWIS FOR %s-%02X?", e.code, static_cast<unsigned>(e.failure_type));
    } else {
        snprintf(s_wisModalPrompt, sizeof(s_wisModalPrompt), "OPEN SAABWIS FOR %s?", e.code);
    }
    snprintf(s_wisModalSub, sizeof(s_wisModalSub), "%s (%s) · MY %s Fault Trace",
             e.ecu_tag[0] ? e.ecu_tag : "ECU",
             (e.bus_id == ICM_BUS_IBUS) ? "I-BUS" : "P-BUS",
             s_wisJumpYear);
    openConfirm(UI_CONFIRM_WIS_DTC, UI_ACT_LAUNCH_WIS_TRACE, "ARE YOU SURE?");
}
VehicleStateSnapshot s_uiSnap{};
VehicleStateSnapshot s_uiTestSnap{};
constexpr int        kMaxMenuRows = 164; // Supports 160+ PSRAM backup cars + action rows (OPI PSRAM allocated)
MenuRow*             s_cachedRowsPtr = nullptr;
MenuRow*             s_tempRowsPtr   = nullptr;
MenuRow*             s_uiTapRowsPtr  = nullptr;

MenuRow* ensureMenuRowSlot(MenuRow*& slot) {
    if (!slot) {
        void* p = heap_caps_calloc(kMaxMenuRows, sizeof(MenuRow), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        if (!p) p = heap_caps_calloc(kMaxMenuRows, sizeof(MenuRow), MALLOC_CAP_8BIT);
        slot = static_cast<MenuRow*>(p);
    }
    return slot;
}
#define s_cachedRows (ensureMenuRowSlot(s_cachedRowsPtr))
#define s_tempRows   (ensureMenuRowSlot(s_tempRowsPtr))
#define s_uiTapRows  (ensureMenuRowSlot(s_uiTapRowsPtr))
EXT_RAM_BSS_ATTR ErrLogEntry s_errLogEntries[ICM_ERR_RING_CAPACITY];
size_t               s_errLogCount = 0U;
EXT_RAM_BSS_ATTR uint32_t   s_themeGradCols[3][121];
uint16_t             s_themeGradHue = 0xFFFFU;
uint8_t              s_themeGradSat = 0xFFU;

// Custom SID Builder pinned top dot-matrix preview banner geometry (384x64 1:1 Saab SID matrix)
constexpr int SID_CUST_BANNER_Y   = UI_SUB_BODY_TOP + 2; // 45
constexpr int SID_CUST_BANNER_H   = 74;                  // 45..119
constexpr int SID_CUST_LIST_TOP_Y = SID_CUST_BANNER_Y + SID_CUST_BANNER_H + 4; // 123

// ACC Start Options pinned live status ribbon geometry (CLT | AMB | STATE | UNITS)
constexpr int ACC_AUTO_RIBBON_Y   = UI_SUB_BODY_TOP + 2; // 45
constexpr int ACC_AUTO_RIBBON_H   = 26;                  // 45..71
constexpr int ACC_AUTO_LIST_TOP_Y = ACC_AUTO_RIBBON_Y + ACC_AUTO_RIBBON_H + 3; // 74

// Engine, Oil & Thermal Warnings pinned live sensor ribbon geometry (COOLANT | TRANS ATF | OIL PRESS | SCREEN)
constexpr int OVERTEMP_RIBBON_Y   = UI_SUB_BODY_TOP + 2; // 45
constexpr int OVERTEMP_RIBBON_H   = 28;                  // 45..73
constexpr int OVERTEMP_LIST_TOP_Y = OVERTEMP_RIBBON_Y + OVERTEMP_RIBBON_H + 3; // 76

// Security Access pinned Saab Matte authorization/vault card geometry + scrollable list
constexpr int SAS_BANNER_Y        = UI_SUB_BODY_TOP + 2; // 45
constexpr int SAS_BANNER_H        = 82;                  // 45..127
constexpr int SAS_LIST_TOP_Y      = SAS_BANNER_Y + SAS_BANNER_H + 4; // 131

// Comfort & Extra Blinkers pinned 32 px Saab Matte segmented tab bar + scrollable list
constexpr int BLINKERS_TAB_Y      = UI_SUB_BODY_TOP + 3; // 46
constexpr int BLINKERS_TAB_H      = 32;                  // 46..78
constexpr int BLINKERS_LIST_TOP_Y = BLINKERS_TAB_Y + BLINKERS_TAB_H + 4; // 82

// =============================================================================
// ENGINE, OIL & THERMAL WARNINGS CONFIG + SMART RE-ARM HYSTERESIS
// =============================================================================
struct __attribute__((packed)) EngineAlertConfig {
    uint32_t magic;           // 'EA01' = 0x45413031UL
    uint8_t  coolantOn;       // 1 = ON (default)
    uint16_t coolantLimitF;   // 215..250 step 5 (default 235 F / 113 C)
    uint8_t  lowCoolantLvlOn; // 1 = ON (default, 0x440 b0[6])
    uint8_t  lowOilPressOn;   // 1 = ON (default, 0x170 b0[1] while rpm > 400)
    uint8_t  atfOn;           // 1 = ON (default, 0x518 atfC)
    uint16_t atfLimitF;       // 225..265 step 5 (default 245 F / 118 C)
    uint8_t  alertOutputs;    // 0 = Screen+SID+Chime, 1 = Screen+SID, 2 = Screen Only
    uint8_t  crc8;
};

constexpr uint32_t ENGINE_ALERT_NVS_MAGIC = 0x45413031UL;
EngineAlertConfig  g_engAlert{};

enum VehicleAlertKind : uint8_t {
    VALERT_NONE         = 0,
    VALERT_OIL_PRESS    = 1, // Critical RED
    VALERT_COOLANT_TEMP = 2, // Critical RED
    VALERT_COOLANT_LOW  = 3, // Critical RED
    VALERT_ATF_TEMP     = 4, // Caution ORANGE
    VALERT_SCREEN_HEAT  = 5  // Caution ORANGE
};

struct VehicleAlertRuntime {
    bool             cltTripped       = false;
    bool             cltAcked         = false;
    int16_t          cltAckF          = 0;
    bool             atfTripped       = false;
    bool             atfAcked         = false;
    int16_t          atfAckF          = 0;
    bool             scrTripped       = false;
    bool             scrAcked         = false;
    int16_t          scrAckF          = 0;
    bool             oilTripped       = false;
    uint32_t         oilActiveSinceMs = 0U;
    uint32_t         oilClearSinceMs  = 0U;
    bool             lvlTripped       = false;
    uint32_t         lvlActiveSinceMs = 0U;
    uint32_t         lvlClearSinceMs  = 0U;
    uint8_t          ackFaultMask     = 0U; // bit0=oil, bit1=coolant level
    uint8_t          testStep         = 0U;
    VehicleAlertKind testKind         = VALERT_NONE;
    int16_t          testTempF        = 242;
    VehicleAlertKind activeModalKind  = VALERT_NONE;
    int16_t          liveCltF         = -999;
    int16_t          liveAtfF         = -999;
    int16_t          liveDieF         = 80;
    bool             ackBtnPressed    = false;
    uint8_t          lastSentSidFlags = 0xFFU;
    int16_t          lastSentCltF     = -999;
    int16_t          lastSentAtfF     = -999;
};

VehicleAlertRuntime s_alertRt{};

int fToCRound(int degF) {
    return static_cast<int>(lroundf((static_cast<float>(degF) - 32.0f) * (5.0f / 9.0f)));
}

void engineAlertsSetDefaults(EngineAlertConfig& cfg) {
    memset(&cfg, 0, sizeof(cfg));
    cfg.magic           = ENGINE_ALERT_NVS_MAGIC;
    cfg.coolantOn       = 1U;
    cfg.coolantLimitF   = 235U;
    cfg.lowCoolantLvlOn = 1U;
    cfg.lowOilPressOn   = 1U;
    cfg.atfOn           = 1U;
    cfg.atfLimitF       = 245U;
    cfg.alertOutputs    = 0U;
    cfg.crc8            = icm_crc8_j1850(reinterpret_cast<const uint8_t*>(&cfg), sizeof(cfg) - 1U);
}

void sanitizeEngineAlerts(EngineAlertConfig& cfg) {
    cfg.magic           = ENGINE_ALERT_NVS_MAGIC;
    cfg.coolantOn       = cfg.coolantOn ? 1U : 0U;
    int clt             = ((static_cast<int>(cfg.coolantLimitF) + 2) / 5) * 5;
    cfg.coolantLimitF   = static_cast<uint16_t>(constrain(clt, 215, 250));
    cfg.lowCoolantLvlOn = cfg.lowCoolantLvlOn ? 1U : 0U;
    cfg.lowOilPressOn   = cfg.lowOilPressOn ? 1U : 0U;
    cfg.atfOn           = cfg.atfOn ? 1U : 0U;
    int atf             = ((static_cast<int>(cfg.atfLimitF) + 2) / 5) * 5;
    cfg.atfLimitF       = static_cast<uint16_t>(constrain(atf, 225, 265));
    cfg.alertOutputs    = static_cast<uint8_t>(cfg.alertOutputs % 3U);
    cfg.crc8            = icm_crc8_j1850(reinterpret_cast<const uint8_t*>(&cfg), sizeof(cfg) - 1U);
}

void saveEngineAlertsNvs() {
    sanitizeEngineAlerts(g_engAlert);
    Preferences p;
    if (p.begin("icm2_ux", false)) {
        p.putBytes("eng_v1", &g_engAlert, sizeof(g_engAlert));
        p.end();
    }
}

void loadEngineAlertsNvs() {
    engineAlertsSetDefaults(g_engAlert);
    Preferences p;
    if (!p.begin("icm2_ux", true)) return;
    EngineAlertConfig tmp{};
    const size_t n = p.getBytes("eng_v1", &tmp, sizeof(tmp));
    p.end();
    if (n == sizeof(tmp) && tmp.magic == ENGINE_ALERT_NVS_MAGIC) {
        const uint8_t crc = icm_crc8_j1850(reinterpret_cast<const uint8_t*>(&tmp), sizeof(tmp) - 1U);
        if (crc == tmp.crc8) {
            g_engAlert = tmp;
            sanitizeEngineAlerts(g_engAlert);
        }
    }
}

const char* alertOutputsLabel(uint8_t v) {
    static const char* const k[3] = { "Screen+SID+Chime", "Screen + SID", "Screen Only" };
    return k[v % 3U];
}

const char* screenHeatModeShortLabel(uint8_t v) {
    static const char* const k[3] = { "OFF", "Auto-Dim", "Dim + Sleep" };
    return k[v % 3U];
}

bool isOverTempStepperRow(int rowIdx) {
    return rowIdx == 1 || rowIdx == 5;
}

void stepEngineAlertRow(int rowIdx, int dir) {
    const int delta = (dir >= 0) ? +5 : -5;
    if (rowIdx == 1) {
        g_engAlert.coolantLimitF = static_cast<uint16_t>(constrain(static_cast<int>(g_engAlert.coolantLimitF) + delta, 215, 250));
    } else if (rowIdx == 5) {
        g_engAlert.atfLimitF = static_cast<uint16_t>(constrain(static_cast<int>(g_engAlert.atfLimitF) + delta, 225, 265));
    } else {
        return;
    }
    saveEngineAlertsNvs();
    g_ui.rowsNeedCheck = true;
    markDirtyYRange(OVERTEMP_RIBBON_Y, ICM_LCD_HEIGHT);
}

bool vehicleAlertModalActive() {
    return (g_ui.shellApp == UI_SHELL_NONE) && (s_alertRt.activeModalKind != VALERT_NONE);
}

bool vehicleAlertIsCritical(VehicleAlertKind k) {
    return k == VALERT_OIL_PRESS || k == VALERT_COOLANT_TEMP || k == VALERT_COOLANT_LOW;
}

void emitWarningChime() {
#ifdef PIN_OPT_S3_BUZZER
    tone(PIN_OPT_S3_BUZZER, 2200U, 220U);
#endif
    UiOutboundCmd cmd{};
    cmd.type       = UI_CMD_AUDIO_TICK;
    cmd.data.u8Val = 2U; // ICM_CHIME_WARNING_DING on C6_2
    pushUiCommand(cmd);
}

void sendVehicleAlertSidFlags(uint8_t flags, int16_t cltF, int16_t atfF) {
    UiOutboundCmd cmd{};
    cmd.type = UI_CMD_SID_ACTION;
    cmd.data.sidAct.action        = SID_ACT_SET_OVERTEMP;
    cmd.data.sidAct.overTempFlags = flags;
    cmd.data.sidAct.coolantF      = cltF;
    cmd.data.sidAct.iatF          = 0;
    cmd.data.sidAct.atfF          = atfF;
    pushUiCommand(cmd);
}

void triggerTestWarningPopup() {
    const uint8_t step = static_cast<uint8_t>(s_alertRt.testStep % 3U);
    s_alertRt.testStep = static_cast<uint8_t>((step + 1U) % 3U);
    if (step == 0U) {
        s_alertRt.testKind  = VALERT_COOLANT_TEMP;
        s_alertRt.testTempF = 242;
    } else if (step == 1U) {
        s_alertRt.testKind  = VALERT_OIL_PRESS;
        s_alertRt.testTempF = 0;
    } else {
        s_alertRt.testKind  = VALERT_ATF_TEMP;
        s_alertRt.testTempF = 248;
    }
    s_alertRt.activeModalKind = s_alertRt.testKind;
    s_alertRt.ackBtnPressed   = false;

    const uint32_t nowMs = millis();
    g_ui.screenBlanked      = false;
    g_ui.standbySleeping    = false;
    g_ui.tempWakeUntilMs    = (nowMs + ICM_SCREEN_WAKE_MS) | 1UL;
    g_ui.standbyWakeUntilMs = (nowMs + ICM_STANDBY_WAKE_MS) | 1UL;
    setTouchScreenBlanked(false);

    if (g_engAlert.alertOutputs <= 1U) {
        uint8_t sFlg = 0U;
        if (s_alertRt.testKind == VALERT_COOLANT_TEMP) sFlg |= SID_OT_FLG_COOLANT;
        else if (s_alertRt.testKind == VALERT_OIL_PRESS) sFlg |= SID_OT_FLG_OIL_PRESS;
        else if (s_alertRt.testKind == VALERT_ATF_TEMP)  sFlg |= SID_OT_FLG_ATF;
        s_alertRt.lastSentSidFlags = 0xFFU; // force resync
        sendVehicleAlertSidFlags(sFlg, 242, 248);
    }
    if (g_engAlert.alertOutputs == 0U) {
        emitWarningChime();
    }
    syncTouchModeForCurrentScreen();
    markDirtyAll();
}

void acknowledgeVehicleAlert() {
    const VehicleAlertKind cur = s_alertRt.activeModalKind;
    s_alertRt.ackBtnPressed = false;
    if (s_alertRt.testKind != VALERT_NONE) {
        s_alertRt.testKind = VALERT_NONE;
    } else {
        switch (cur) {
            case VALERT_OIL_PRESS:
                s_alertRt.ackFaultMask |= 0x01U;
                break;
            case VALERT_COOLANT_TEMP:
                s_alertRt.cltAcked = true;
                s_alertRt.cltAckF  = s_alertRt.liveCltF;
                break;
            case VALERT_COOLANT_LOW:
                s_alertRt.ackFaultMask |= 0x02U;
                break;
            case VALERT_ATF_TEMP:
                s_alertRt.atfAcked = true;
                s_alertRt.atfAckF  = s_alertRt.liveAtfF;
                break;
            case VALERT_SCREEN_HEAT:
                s_alertRt.scrAcked = true;
                s_alertRt.scrAckF  = s_alertRt.liveDieF;
                break;
            default:
                break;
        }
    }
    s_alertRt.activeModalKind  = VALERT_NONE;
    s_alertRt.lastSentSidFlags = 0xFFU;
    sendSidAction(SID_ACT_CLEAR);
    emitUiAudioTick(true);
    syncTouchModeForCurrentScreen();
    markDirtyAll();
}

constexpr int VALERT_MODAL_X = 22;
constexpr int VALERT_MODAL_Y = 36;
constexpr int VALERT_MODAL_W = ICM_LCD_WIDTH - 44; // 436
constexpr int VALERT_MODAL_H = 248;                // 36..284
constexpr int VALERT_ACK_X   = 64;
constexpr int VALERT_ACK_Y   = VALERT_MODAL_Y + VALERT_MODAL_H - 62; // 222
constexpr int VALERT_ACK_W   = ICM_LCD_WIDTH - 128; // 352
constexpr int VALERT_ACK_H   = 50;

bool hitVehicleAlertAckBtn(int16_t x, int16_t y) {
    return x >= (VALERT_ACK_X - 4) && x <= (VALERT_ACK_X + VALERT_ACK_W + 4) &&
           y >= (VALERT_ACK_Y - 4) && y <= (VALERT_ACK_Y + VALERT_ACK_H + 4);
}

void serviceVehicleAlerts(const VehicleStateSnapshot& rawSt, uint32_t nowMs, bool gaugeTestMode) {
    if (g_ui.shellApp != UI_SHELL_NONE) {
        s_alertRt.activeModalKind = VALERT_NONE;
        return;
    }

    const bool busLive = !gaugeTestMode && (rawSt.pbusOk || rawSt.ibusOk);
    const int16_t cltF = (rawSt.coolantC > -60) ? static_cast<int16_t>(cToF(rawSt.coolantC)) : -999;
    const int16_t atfF = (rawSt.atfC > -60)     ? static_cast<int16_t>(cToF(rawSt.atfC))     : -999;
    const int16_t dieF = static_cast<int16_t>(lroundf(g_ui.dieTempC * 1.8f + 32.0f));
    s_alertRt.liveCltF = cltF;
    s_alertRt.liveAtfF = atfF;
    s_alertRt.liveDieF = dieF;

    // 1. Engine Coolant Alert (+5 F climb re-pop / -6 F cool-down re-arm)
    const int16_t cltLimF = static_cast<int16_t>(g_engAlert.coolantLimitF);
    if (g_engAlert.coolantOn == 0U || !busLive || cltF < -90) {
        s_alertRt.cltTripped = false;
        s_alertRt.cltAcked   = false;
    } else if (cltF >= cltLimF) {
        s_alertRt.cltTripped = true;
        if (s_alertRt.cltAcked && cltF >= static_cast<int16_t>(s_alertRt.cltAckF + 5)) {
            s_alertRt.cltAcked = false;
        }
    } else if (cltF <= static_cast<int16_t>(cltLimF - 6)) {
        s_alertRt.cltTripped = false;
        s_alertRt.cltAcked   = false;
    }

    // 2. Trans ATF Temp Alert (+5 F climb re-pop / -6 F cool-down re-arm)
    const int16_t atfLimF = static_cast<int16_t>(g_engAlert.atfLimitF);
    if (g_engAlert.atfOn == 0U || !busLive || atfF < -90) {
        s_alertRt.atfTripped = false;
        s_alertRt.atfAcked   = false;
    } else if (atfF >= atfLimF) {
        s_alertRt.atfTripped = true;
        if (s_alertRt.atfAcked && atfF >= static_cast<int16_t>(s_alertRt.atfAckF + 5)) {
            s_alertRt.atfAcked = false;
        }
    } else if (atfF <= static_cast<int16_t>(atfLimF - 6)) {
        s_alertRt.atfTripped = false;
        s_alertRt.atfAcked   = false;
    }

    // 3. Low Oil Pressure Alert (0x170 b0[1] ICM_TT_OIL while rpm > 400)
    const bool rawOil = (g_engAlert.lowOilPressOn != 0U) && busLive &&
                        (rawSt.rpm > 400U) && ((rawSt.telltaleBits & ICM_TT_OIL) != 0U);
    if (rawOil) {
        s_alertRt.oilClearSinceMs = 0U;
        if (s_alertRt.oilActiveSinceMs == 0U) s_alertRt.oilActiveSinceMs = nowMs | 1UL;
        if ((nowMs - s_alertRt.oilActiveSinceMs) >= 350UL) {
            s_alertRt.oilTripped = true;
        }
    } else {
        s_alertRt.oilActiveSinceMs = 0U;
        if (s_alertRt.oilTripped) {
            if (s_alertRt.oilClearSinceMs == 0U) s_alertRt.oilClearSinceMs = nowMs | 1UL;
            if ((nowMs - s_alertRt.oilClearSinceMs) >= 1000UL) {
                s_alertRt.oilTripped   = false;
                s_alertRt.ackFaultMask = static_cast<uint8_t>(s_alertRt.ackFaultMask & ~0x01U);
            }
        } else {
            s_alertRt.ackFaultMask = static_cast<uint8_t>(s_alertRt.ackFaultMask & ~0x01U);
        }
    }

    // 4. Low Coolant Level Alert (0x440 b0[6] ICM_TT_COOLANT_LOW while ignition ON)
    const bool ignOn  = (rawSt.powerMode >= ICM_PWR_IGN_ON) ||
                        ((rawSt.statusBits & ICM_TEL_IGN_ON) != 0U) ||
                        (rawSt.rpm > 0U);
    const bool rawLvl = (g_engAlert.lowCoolantLvlOn != 0U) && busLive && ignOn &&
                        ((rawSt.telltaleBits & ICM_TT_COOLANT_LOW) != 0U);
    if (rawLvl) {
        s_alertRt.lvlClearSinceMs = 0U;
        if (s_alertRt.lvlActiveSinceMs == 0U) s_alertRt.lvlActiveSinceMs = nowMs | 1UL;
        if ((nowMs - s_alertRt.lvlActiveSinceMs) >= 500UL) {
            s_alertRt.lvlTripped = true;
        }
    } else {
        s_alertRt.lvlActiveSinceMs = 0U;
        if (s_alertRt.lvlTripped) {
            if (s_alertRt.lvlClearSinceMs == 0U) s_alertRt.lvlClearSinceMs = nowMs | 1UL;
            if ((nowMs - s_alertRt.lvlClearSinceMs) >= 1200UL) {
                s_alertRt.lvlTripped   = false;
                s_alertRt.ackFaultMask = static_cast<uint8_t>(s_alertRt.ackFaultMask & ~0x02U);
            }
        } else {
            s_alertRt.ackFaultMask = static_cast<uint8_t>(s_alertRt.ackFaultMask & ~0x02U);
        }
    }

    // 5. Screen Thermal Caution
    const int16_t scrLimF = static_cast<int16_t>(lroundf((static_cast<float>(uxThresholdC()) + 6.0f) * 1.8f + 32.0f));
    if (g_ux.otMode == 0U) {
        s_alertRt.scrTripped = false;
        s_alertRt.scrAcked   = false;
    } else if (dieF >= scrLimF) {
        s_alertRt.scrTripped = true;
        if (s_alertRt.scrAcked && dieF >= static_cast<int16_t>(s_alertRt.scrAckF + 5)) {
            s_alertRt.scrAcked = false;
        }
    } else if (dieF <= static_cast<int16_t>(scrLimF - 6)) {
        s_alertRt.scrTripped = false;
        s_alertRt.scrAcked   = false;
    }

    // Keep legacy g_ui mirrors coherent for footer status pill
    g_ui.overTempCoolantHot = s_alertRt.cltTripped;
    g_ui.overTempIatHot     = s_alertRt.atfTripped;
    g_ui.overTempLastCltF   = (cltF > -90) ? cltF : static_cast<int16_t>(g_engAlert.coolantLimitF);
    g_ui.overTempLastIatF   = (atfF > -90) ? atfF : static_cast<int16_t>(g_engAlert.atfLimitF);

    VehicleAlertKind nextModal = VALERT_NONE;
    if (s_alertRt.testKind != VALERT_NONE) {
        nextModal = s_alertRt.testKind;
    } else if (s_alertRt.oilTripped && (s_alertRt.ackFaultMask & 0x01U) == 0U) {
        nextModal = VALERT_OIL_PRESS;
    } else if (s_alertRt.cltTripped && !s_alertRt.cltAcked) {
        nextModal = VALERT_COOLANT_TEMP;
    } else if (s_alertRt.lvlTripped && (s_alertRt.ackFaultMask & 0x02U) == 0U) {
        nextModal = VALERT_COOLANT_LOW;
    } else if (s_alertRt.atfTripped && !s_alertRt.atfAcked) {
        nextModal = VALERT_ATF_TEMP;
    } else if (s_alertRt.scrTripped && !s_alertRt.scrAcked) {
        nextModal = VALERT_SCREEN_HEAT;
    }

    const VehicleAlertKind prevModal = s_alertRt.activeModalKind;
    s_alertRt.activeModalKind = nextModal;
    g_ui.overTempAcked        = (nextModal == VALERT_NONE);

    // Sync SID Check-Control banner when Alert Outputs includes SID (<= 1)
    uint8_t sidFlags = 0U;
    int16_t sidCltF  = (s_alertRt.testKind == VALERT_COOLANT_TEMP) ? s_alertRt.testTempF : cltF;
    int16_t sidAtfF  = (s_alertRt.testKind == VALERT_ATF_TEMP)     ? s_alertRt.testTempF : atfF;
    if (g_engAlert.alertOutputs <= 1U) {
        if (s_alertRt.oilTripped || s_alertRt.testKind == VALERT_OIL_PRESS)    sidFlags |= SID_OT_FLG_OIL_PRESS;
        if (s_alertRt.cltTripped || s_alertRt.testKind == VALERT_COOLANT_TEMP) sidFlags |= SID_OT_FLG_COOLANT;
        if (s_alertRt.lvlTripped || s_alertRt.testKind == VALERT_COOLANT_LOW)  sidFlags |= SID_OT_FLG_COOLANT_LVL;
        if (s_alertRt.atfTripped || s_alertRt.testKind == VALERT_ATF_TEMP)     sidFlags |= SID_OT_FLG_ATF;
    }
    if (sidFlags != s_alertRt.lastSentSidFlags ||
        ((sidFlags & SID_OT_FLG_COOLANT) != 0U && sidCltF != s_alertRt.lastSentCltF) ||
        ((sidFlags & SID_OT_FLG_ATF) != 0U && sidAtfF != s_alertRt.lastSentAtfF)) {
        s_alertRt.lastSentSidFlags = sidFlags;
        s_alertRt.lastSentCltF     = sidCltF;
        s_alertRt.lastSentAtfF     = sidAtfF;
        sendVehicleAlertSidFlags(sidFlags, sidCltF, sidAtfF);
    }

    if (nextModal != prevModal) {
        if (nextModal != VALERT_NONE) {
            s_alertRt.ackBtnPressed = false;
            g_ui.screenBlanked      = false;
            g_ui.standbySleeping    = false;
            g_ui.tempWakeUntilMs    = (nowMs + ICM_SCREEN_WAKE_MS) | 1UL;
            g_ui.standbyWakeUntilMs = (nowMs + ICM_STANDBY_WAKE_MS) | 1UL;
            setTouchScreenBlanked(false);
            if (s_alertRt.testKind == VALERT_NONE && g_engAlert.alertOutputs == 0U) {
                emitWarningChime();
            }
        }
        syncTouchModeForCurrentScreen();
        markDirtyAll();
    }
}

// =============================================================================
// GAMES SUBMENUS: SAVES, BACKUPS & GAMESHARK / CHEAT ENGINE (OPI PSRAM BACKED)
// =============================================================================
enum UiGameId : uint8_t {
    GAME_ID_CUBEBOY  = 0,
    GAME_ID_DOOM     = 1,
    GAME_ID_OPENLARA = 2,
    GAME_ID_COUNT    = 3
};

struct __attribute__((packed)) GamePersistedConfig {
    uint32_t magic;          // 'GM01' = 0x474D3031UL
    char     activeRom[64];  // Selected CubeBoy ROM filename in /roms/
    uint8_t  doomCheatMask;  // enum IcmDoomCheatBits
    uint8_t  laraCheatMask;  // enum IcmLaraCheatBits
    uint8_t  crc8;
};

constexpr uint32_t GAME_CFG_NVS_MAGIC = 0x474D3031UL;
GamePersistedConfig g_gameCfg{};
UiGameId            s_activeGameId = GAME_ID_CUBEBOY;

struct GameBackupItem {
    char     fileName[80];
    uint32_t sizeBytes;
    time_t   modTime;
};

struct GbCheatSlot {
    bool enabled;
    char code[9]; // 8-char hex 01VVAAAA + NUL
};

struct GameHubPsramWorkspace {
    static constexpr int kMaxRoms    = 160;
    static constexpr int kMaxBackups = 64;
    char           romNames[kMaxRoms][64];
    int            romCount;
    GameBackupItem backups[kMaxBackups];
    int            backupCount;
    int            selectedBackupIdx;
    bool           activeSaveExists;
    char           activeSavePath[96];
    char           activeSaveLabel[40];
    uint32_t       activeSaveBytes;
    time_t         activeSaveTime;
    bool           hasRtcSidecar;
    char           activeRtcPath[96];
    uint8_t        doomSaveSlot; // 0..5 -> doomsav0.dsg..doomsav5.dsg
    bool           doomSlotAutoPicked;
    GbCheatSlot    gbCheats[8];
    char           loadedCheatBase[64];
    bool           hexModalOpen;
    uint8_t        hexEditSlot;
    char           hexEditBuf[9];
    uint8_t        hexEditLen;
    int8_t         hexPressedKey; // -1 none, 0..15 hex digit, 16 cancel, 17 bksp, 18 save
    uint8_t        copyBuf[4096];
};

GameHubPsramWorkspace* s_gameWs = nullptr;

GameHubPsramWorkspace* ensureGameWs() {
    if (!s_gameWs) {
        void* p = heap_caps_calloc(1U, sizeof(GameHubPsramWorkspace), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        if (!p) p = heap_caps_calloc(1U, sizeof(GameHubPsramWorkspace), MALLOC_CAP_8BIT);
        s_gameWs = static_cast<GameHubPsramWorkspace*>(p);
        if (s_gameWs) {
            s_gameWs->hexPressedKey = -1;
        }
    }
    return s_gameWs;
}

bool gameHexModalOpen() {
    return (s_gameWs != nullptr) && s_gameWs->hexModalOpen && (curFrame().screen == SCR_GAME_CHEATS);
}

void saveGameConfigNvs() {
    g_gameCfg.magic = GAME_CFG_NVS_MAGIC;
    g_gameCfg.activeRom[sizeof(g_gameCfg.activeRom) - 1U] = '\0';
    g_gameCfg.crc8 = icm_crc8_j1850(reinterpret_cast<const uint8_t*>(&g_gameCfg), sizeof(g_gameCfg) - 1U);
    Preferences p;
    if (p.begin("icm2_games", false)) {
        p.putBytes("gcfg_v1", &g_gameCfg, sizeof(g_gameCfg));
        p.end();
    }
}

void loadGameConfigNvs() {
    memset(&g_gameCfg, 0, sizeof(g_gameCfg));
    g_gameCfg.magic = GAME_CFG_NVS_MAGIC;
    Preferences p;
    if (!p.begin("icm2_games", true)) return;
    GamePersistedConfig tmp{};
    const size_t n = p.getBytes("gcfg_v1", &tmp, sizeof(tmp));
    p.end();
    if (n == sizeof(tmp) && tmp.magic == GAME_CFG_NVS_MAGIC) {
        const uint8_t crc = icm_crc8_j1850(reinterpret_cast<const uint8_t*>(&tmp), sizeof(tmp) - 1U);
        if (crc == tmp.crc8) {
            g_gameCfg = tmp;
            g_gameCfg.activeRom[sizeof(g_gameCfg.activeRom) - 1U] = '\0';
        }
    }
}

bool gameEndsWithCi(const char* s, const char* suf) {
    const size_t n = strlen(s), m = strlen(suf);
    return n >= m && strcasecmp(s + n - m, suf) == 0;
}

void gameExtractRomBase(const char* romFile, char* outBase, size_t cap) {
    if (!outBase || cap == 0U) return;
    outBase[0] = '\0';
    if (!romFile || !romFile[0]) return;
    strncpy(outBase, romFile, cap - 1U);
    outBase[cap - 1U] = '\0';
    char* dot = strrchr(outBase, '.');
    if (dot) *dot = '\0';
}

void gameSanitizeTag(const char* src, char* dst, size_t cap) {
    if (!dst || cap == 0U) return;
    size_t j = 0U;
    if (src) {
        for (size_t i = 0U; src[i] != '\0' && (j + 1U) < cap; ++i) {
            const char c = src[i];
            if ((c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') || (c >= '0' && c <= '9') || c == '-') {
                dst[j++] = c;
            } else if (c == ' ' || c == '_') {
                if (j > 0U && dst[j - 1U] != '_') dst[j++] = '_';
            }
        }
    }
    while (j > 0U && dst[j - 1U] == '_') --j;
    if (j == 0U && cap > 3U) {
        strcpy(dst, "rom");
        return;
    }
    dst[j] = '\0';
}

void gameScanRomsSd() {
    GameHubPsramWorkspace* ws = ensureGameWs();
    if (!ws) return;
    ws->romCount = 0;
    {
        Spi2Guard guard(true);
        File dir = SD.open("/roms");
        if (dir && dir.isDirectory()) {
            File f = dir.openNextFile();
            while (f && ws->romCount < GameHubPsramWorkspace::kMaxRoms) {
                if (!f.isDirectory()) {
                    const char* nm = f.name();
                    const char* base = strrchr(nm, '/');
                    base = base ? (base + 1) : nm;
                    if (strncmp(base, "._", 2) != 0 &&
                        (gameEndsWithCi(base, ".gb") || gameEndsWithCi(base, ".gbc"))) {
                        strncpy(ws->romNames[ws->romCount], base, 63U);
                        ws->romNames[ws->romCount][63] = '\0';
                        ws->romCount++;
                    }
                }
                f.close();
                f = dir.openNextFile();
            }
            if (f) f.close();
        }
        if (dir) dir.close();
    }
    for (int i = 1; i < ws->romCount; ++i) {
        char key[64];
        memcpy(key, ws->romNames[i], sizeof(key));
        int j = i - 1;
        while (j >= 0 && strcasecmp(ws->romNames[j], key) > 0) {
            memcpy(ws->romNames[j + 1], ws->romNames[j], 64U);
            --j;
        }
        memcpy(ws->romNames[j + 1], key, 64U);
    }
    if (ws->romCount > 0) {
        bool found = false;
        if (g_gameCfg.activeRom[0] != '\0') {
            for (int i = 0; i < ws->romCount; ++i) {
                if (strcasecmp(ws->romNames[i], g_gameCfg.activeRom) == 0) {
                    strncpy(g_gameCfg.activeRom, ws->romNames[i], sizeof(g_gameCfg.activeRom) - 1U);
                    found = true;
                    break;
                }
            }
        }
        if (!found) {
            strncpy(g_gameCfg.activeRom, ws->romNames[0], sizeof(g_gameCfg.activeRom) - 1U);
            saveGameConfigNvs();
        }
    }
}

int gameParseHexNib(char c) {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'A' && c <= 'F') return 10 + (c - 'A');
    if (c >= 'a' && c <= 'f') return 10 + (c - 'a');
    return -1;
}

bool gameValidateGameShark(const char* code, uint16_t* outAddr = nullptr, uint8_t* outVal = nullptr) {
    if (!code || strlen(code) != 8U) return false;
    uint8_t b[4]{};
    for (int i = 0; i < 4; ++i) {
        const int hi = gameParseHexNib(code[i * 2]);
        const int lo = gameParseHexNib(code[i * 2 + 1]);
        if (hi < 0 || lo < 0) return false;
        b[i] = static_cast<uint8_t>((hi << 4) | lo);
    }
    if (b[0] != 0x01U) return false; // 01 = 8-bit WRAM write
    const uint16_t addr = static_cast<uint16_t>(b[2]) | (static_cast<uint16_t>(b[3]) << 8);
    if (addr < 0xC000U || addr > 0xDFFFU) return false;
    if (outAddr) *outAddr = addr;
    if (outVal)  *outVal  = b[1];
    return true;
}

void gameLoadCubeBoyCheatsSd() {
    GameHubPsramWorkspace* ws = ensureGameWs();
    if (!ws) return;
    memset(ws->gbCheats, 0, sizeof(ws->gbCheats));
    char romBase[64];
    gameExtractRomBase(g_gameCfg.activeRom, romBase, sizeof(romBase));
    strncpy(ws->loadedCheatBase, romBase, sizeof(ws->loadedCheatBase) - 1U);
    if (!romBase[0]) return;

    char path[128];
    snprintf(path, sizeof(path), "/GAMES/CHEATS/%s.cht", romBase);
    Spi2Guard guard(true);
    if (!SD.exists(path)) return;
    File f = SD.open(path, FILE_READ);
    if (!f) return;
    int slot = 0;
    char line[64];
    while (f.available() && slot < 8) {
        size_t len = 0U;
        while (f.available() && len + 1U < sizeof(line)) {
            const char ch = static_cast<char>(f.read());
            if (ch == '\n') break;
            if (ch != '\r') line[len++] = ch;
        }
        line[len] = '\0';
        char* p = line;
        while (*p == ' ' || *p == '\t') ++p;
        if (*p == '\0' || *p == '#') continue;
        bool en = true;
        if ((*p == '0' || *p == '1') && (p[1] == ' ' || p[1] == '\t' || p[1] == ',')) {
            en = (*p == '1');
            p += 2;
            while (*p == ' ' || *p == '\t') ++p;
        }
        char code[9]{};
        for (int k = 0; k < 8 && p[k]; ++k) {
            const char c = p[k];
            code[k] = (c >= 'a' && c <= 'f') ? static_cast<char>(c - 'a' + 'A') : c;
        }
        code[8] = '\0';
        if (gameValidateGameShark(code)) {
            ws->gbCheats[slot].enabled = en;
            memcpy(ws->gbCheats[slot].code, code, 9U);
            ++slot;
        }
    }
    f.close();
}

bool gameSaveCubeBoyCheatsSd() {
    GameHubPsramWorkspace* ws = ensureGameWs();
    if (!ws) return false;
    char romBase[64];
    gameExtractRomBase(g_gameCfg.activeRom, romBase, sizeof(romBase));
    if (!romBase[0]) return false;

    char path[128];
    snprintf(path, sizeof(path), "/GAMES/CHEATS/%s.cht", romBase);
    Spi2Guard guard(true);
    if (!SD.exists("/GAMES")) SD.mkdir("/GAMES");
    if (!SD.exists("/GAMES/CHEATS")) SD.mkdir("/GAMES/CHEATS");
    if (SD.exists(path)) SD.remove(path);
    File f = SD.open(path, FILE_WRITE);
    if (!f) return false;
    for (int i = 0; i < 8; ++i) {
        if (ws->gbCheats[i].code[0] != '\0') {
            char ln[24];
            snprintf(ln, sizeof(ln), "%u %s\n", ws->gbCheats[i].enabled ? 1U : 0U, ws->gbCheats[i].code);
            f.print(ln);
        }
    }
    f.close();
    return true;
}

uint8_t gameCountEnabledCheats(UiGameId gid) {
    if (gid == GAME_ID_CUBEBOY) {
        GameHubPsramWorkspace* ws = ensureGameWs();
        if (!ws) return 0U;
        char romBase[64];
        gameExtractRomBase(g_gameCfg.activeRom, romBase, sizeof(romBase));
        if (strcmp(ws->loadedCheatBase, romBase) != 0) {
            gameLoadCubeBoyCheatsSd();
        }
        uint8_t cnt = 0U;
        for (int i = 0; i < 8; ++i) {
            if (ws->gbCheats[i].enabled && ws->gbCheats[i].code[0] != '\0') cnt++;
        }
        return cnt;
    }
    const uint8_t mask = (gid == GAME_ID_DOOM) ? g_gameCfg.doomCheatMask : g_gameCfg.laraCheatMask;
    uint8_t cnt = 0U;
    for (uint8_t b = 0U; b < 8U; ++b) {
        if (mask & (1U << b)) cnt++;
    }
    return cnt;
}

void gameBuildBackupPrefix(UiGameId gid, char* outPrefix, size_t cap) {
    GameHubPsramWorkspace* ws = ensureGameWs();
    if (gid == GAME_ID_CUBEBOY) {
        char romBase[48], cleanRom[32];
        gameExtractRomBase(g_gameCfg.activeRom, romBase, sizeof(romBase));
        gameSanitizeTag(romBase, cleanRom, sizeof(cleanRom));
        snprintf(outPrefix, cap, "gbc_%s_", cleanRom);
    } else if (gid == GAME_ID_DOOM) {
        const unsigned sl = ws ? static_cast<unsigned>(ws->doomSaveSlot % 6U) : 0U;
        snprintf(outPrefix, cap, "doom_slot%u_", sl + 1U);
    } else {
        snprintf(outPrefix, cap, "lara_tr1_");
    }
}

void gameFormatFileMeta(uint32_t bytes, time_t modTime, char* outBuf, size_t cap) {
    char szStr[16];
    if (bytes >= 1024UL) {
        snprintf(szStr, sizeof(szStr), "%.1fKB", static_cast<float>(bytes) / 1024.0f);
    } else {
        snprintf(szStr, sizeof(szStr), "%luB", static_cast<unsigned long>(bytes));
    }
    if (modTime > 1704067200) {
        tm lt{};
        localtime_r(&modTime, &lt);
        snprintf(outBuf, cap, "%s %02d/%02d", szStr, lt.tm_mon + 1, lt.tm_mday);
    } else {
        snprintf(outBuf, cap, "%s", szStr);
    }
}

void gameRefreshSavesAndBackups() {
    GameHubPsramWorkspace* ws = ensureGameWs();
    if (!ws) return;
    ws->activeSaveExists = false;
    ws->activeSavePath[0]= '\0';
    ws->activeSaveLabel[0]= '\0';
    ws->activeSaveBytes  = 0U;
    ws->activeSaveTime   = 0;
    ws->hasRtcSidecar    = false;
    ws->activeRtcPath[0] = '\0';
    ws->backupCount      = 0;

    Spi2Guard guard(true);
    if (s_activeGameId == GAME_ID_CUBEBOY) {
        char romBase[64];
        gameExtractRomBase(g_gameCfg.activeRom, romBase, sizeof(romBase));
        if (romBase[0]) {
            snprintf(ws->activeSavePath, sizeof(ws->activeSavePath), "/saves/%s.sav", romBase);
            snprintf(ws->activeRtcPath, sizeof(ws->activeRtcPath), "/saves/%s.rtc", romBase);
            snprintf(ws->activeSaveLabel, sizeof(ws->activeSaveLabel), "%.26s.sav", romBase);
            if (SD.exists(ws->activeSavePath)) {
                File f = SD.open(ws->activeSavePath, FILE_READ);
                if (f) {
                    ws->activeSaveExists = true;
                    ws->activeSaveBytes  = static_cast<uint32_t>(f.size());
                    ws->activeSaveTime   = f.getLastWrite();
                    f.close();
                }
            }
            ws->hasRtcSidecar = SD.exists(ws->activeRtcPath);
        }
    } else if (s_activeGameId == GAME_ID_DOOM) {
        if (!ws->doomSlotAutoPicked) {
            ws->doomSlotAutoPicked = true;
            for (uint8_t s = 0U; s < 6U; ++s) {
                char probe[48];
                snprintf(probe, sizeof(probe), "/doom/saves/doomsav%u.dsg", static_cast<unsigned>(s));
                if (SD.exists(probe)) {
                    ws->doomSaveSlot = s;
                    break;
                }
            }
        }
        const unsigned sl = static_cast<unsigned>(ws->doomSaveSlot % 6U);
        snprintf(ws->activeSavePath, sizeof(ws->activeSavePath), "/doom/saves/doomsav%u.dsg", sl);
        snprintf(ws->activeSaveLabel, sizeof(ws->activeSaveLabel), "doomsav%u.dsg", sl);
        if (SD.exists(ws->activeSavePath)) {
            File f = SD.open(ws->activeSavePath, FILE_READ);
            if (f) {
                ws->activeSaveExists = true;
                ws->activeSaveBytes  = static_cast<uint32_t>(f.size());
                ws->activeSaveTime   = f.getLastWrite();
                f.close();
            }
        }
    } else {
        snprintf(ws->activeSavePath, sizeof(ws->activeSavePath), "/tomb/saves/savegame.dat");
        snprintf(ws->activeSaveLabel, sizeof(ws->activeSaveLabel), "savegame.dat");
        if (SD.exists(ws->activeSavePath)) {
            File f = SD.open(ws->activeSavePath, FILE_READ);
            if (f) {
                ws->activeSaveExists = true;
                ws->activeSaveBytes  = static_cast<uint32_t>(f.size());
                ws->activeSaveTime   = f.getLastWrite();
                f.close();
            }
        } else if (SD.exists("/tomb/saves")) {
            File dir = SD.open("/tomb/saves");
            if (dir && dir.isDirectory()) {
                for (File f = dir.openNextFile(); f; f = dir.openNextFile()) {
                    if (!f.isDirectory()) {
                        const char* nm = f.name();
                        const char* base = strrchr(nm, '/');
                        base = base ? (base + 1) : nm;
                        if (strncmp(base, "._", 2) != 0) {
                            snprintf(ws->activeSavePath, sizeof(ws->activeSavePath), "/tomb/saves/%s", base);
                            snprintf(ws->activeSaveLabel, sizeof(ws->activeSaveLabel), "%.32s", base);
                            ws->activeSaveExists = true;
                            ws->activeSaveBytes  = static_cast<uint32_t>(f.size());
                            ws->activeSaveTime   = f.getLastWrite();
                            f.close();
                            break;
                        }
                    }
                    f.close();
                }
            }
            if (dir) dir.close();
        }
    }

    char prefix[48];
    gameBuildBackupPrefix(s_activeGameId, prefix, sizeof(prefix));
    const size_t prefLen = strlen(prefix);
    if (SD.exists("/GAMES/BACKUPS")) {
        File dir = SD.open("/GAMES/BACKUPS");
        if (dir && dir.isDirectory()) {
            for (File f = dir.openNextFile(); f && ws->backupCount < GameHubPsramWorkspace::kMaxBackups; f = dir.openNextFile()) {
                if (!f.isDirectory()) {
                    const char* nm = f.name();
                    const char* base = strrchr(nm, '/');
                    base = base ? (base + 1) : nm;
                    if (strncasecmp(base, prefix, prefLen) == 0 && gameEndsWithCi(base, ".bak")) {
                        GameBackupItem& it = ws->backups[ws->backupCount++];
                        strncpy(it.fileName, base, sizeof(it.fileName) - 1U);
                        it.fileName[sizeof(it.fileName) - 1U] = '\0';
                        it.sizeBytes = static_cast<uint32_t>(f.size());
                        it.modTime   = f.getLastWrite();
                    }
                }
                f.close();
            }
        }
        if (dir) dir.close();
    }
    // Sort backups newest first
    for (int i = 1; i < ws->backupCount; ++i) {
        GameBackupItem key = ws->backups[i];
        int j = i - 1;
        while (j >= 0 && strcmp(ws->backups[j].fileName, key.fileName) < 0) {
            ws->backups[j + 1] = ws->backups[j];
            --j;
        }
        ws->backups[j + 1] = key;
    }
    if (ws->selectedBackupIdx >= ws->backupCount) ws->selectedBackupIdx = 0;
    if (ws->selectedBackupIdx < 0) ws->selectedBackupIdx = 0;
}

bool gameCopyFileSdLocked(GameHubPsramWorkspace* ws, const char* srcPath, const char* dstPath) {
    if (!ws || !srcPath || !dstPath || !SD.exists(srcPath)) return false;
    File src = SD.open(srcPath, FILE_READ);
    if (!src) return false;
    if (SD.exists(dstPath)) SD.remove(dstPath);
    File dst = SD.open(dstPath, FILE_WRITE);
    if (!dst) {
        src.close();
        return false;
    }
    bool ok = true;
    while (src.available()) {
        const size_t rd = src.read(ws->copyBuf, sizeof(ws->copyBuf));
        if (rd == 0U) break;
        if (dst.write(ws->copyBuf, rd) != rd) {
            ok = false;
            break;
        }
    }
    dst.close();
    src.close();
    if (!ok) SD.remove(dstPath);
    return ok;
}

void gameBackupActiveSave(const VehicleStateSnapshot& st) {
    GameHubPsramWorkspace* ws = ensureGameWs();
    if (!ws) return;
    gameRefreshSavesAndBackups();
    if (!ws->activeSaveExists || !ws->activeSavePath[0]) {
        showToast("NO ACTIVE SAVE ON SD", 1600UL);
        return;
    }
    char prefix[48];
    gameBuildBackupPrefix(s_activeGameId, prefix, sizeof(prefix));
    char ts[24];
    if (st.rtcStat >= 1U && st.rtcHour >= 0 && st.rtcMin >= 0 && st.rtcYear >= 2024U) {
        snprintf(ts, sizeof(ts), "%04u%02u%02u_%02d%02d%02d",
                 static_cast<unsigned>(st.rtcYear), static_cast<unsigned>(st.rtcMonth), static_cast<unsigned>(st.rtcDay),
                 static_cast<int>(st.rtcHour), static_cast<int>(st.rtcMin), static_cast<int>(st.rtcSec >= 0 ? st.rtcSec : 0));
    } else {
        const time_t nowT = time(nullptr);
        if (nowT > 1704067200) {
            tm lt{};
            localtime_r(&nowT, &lt);
            snprintf(ts, sizeof(ts), "%04d%02d%02d_%02d%02d%02d",
                     lt.tm_year + 1900, lt.tm_mon + 1, lt.tm_mday, lt.tm_hour, lt.tm_min, lt.tm_sec);
        } else {
            snprintf(ts, sizeof(ts), "t%lu", static_cast<unsigned long>(millis() / 1000UL));
        }
    }
    char dstPath[128];
    snprintf(dstPath, sizeof(dstPath), "/GAMES/BACKUPS/%s%s.bak", prefix, ts);
    bool ok = false;
    {
        Spi2Guard guard(true);
        if (!SD.exists("/GAMES")) SD.mkdir("/GAMES");
        if (!SD.exists("/GAMES/BACKUPS")) SD.mkdir("/GAMES/BACKUPS");
        ok = gameCopyFileSdLocked(ws, ws->activeSavePath, dstPath);
        if (ok && ws->hasRtcSidecar && ws->activeRtcPath[0]) {
            char rtcBak[136];
            snprintf(rtcBak, sizeof(rtcBak), "%s.rtc", dstPath);
            (void)gameCopyFileSdLocked(ws, ws->activeRtcPath, rtcBak);
        }
    }
    gameRefreshSavesAndBackups();
    ws->selectedBackupIdx = 0;
    g_ui.rowsNeedCheck = true;
    markDirtyBody();
    showToast(ok ? "SAVE BACKED UP" : "SD BACKUP FAILED", 1600UL);
}

void gameRestoreSelectedBackup() {
    GameHubPsramWorkspace* ws = ensureGameWs();
    if (!ws || ws->backupCount <= 0 || ws->selectedBackupIdx < 0 || ws->selectedBackupIdx >= ws->backupCount) {
        showToast("NO BACKUP SELECTED", 1500UL);
        return;
    }
    if (!ws->activeSavePath[0]) {
        showToast("NO TARGET SAVE PATH", 1500UL);
        return;
    }
    char srcPath[128];
    snprintf(srcPath, sizeof(srcPath), "/GAMES/BACKUPS/%s", ws->backups[ws->selectedBackupIdx].fileName);
    bool ok = false;
    {
        Spi2Guard guard(true);
        if (s_activeGameId == GAME_ID_CUBEBOY && !SD.exists("/saves")) SD.mkdir("/saves");
        if (s_activeGameId == GAME_ID_DOOM) {
            if (!SD.exists("/doom")) SD.mkdir("/doom");
            if (!SD.exists("/doom/saves")) SD.mkdir("/doom/saves");
        }
        if (s_activeGameId == GAME_ID_OPENLARA) {
            if (!SD.exists("/tomb")) SD.mkdir("/tomb");
            if (!SD.exists("/tomb/saves")) SD.mkdir("/tomb/saves");
        }
        ok = gameCopyFileSdLocked(ws, srcPath, ws->activeSavePath);
        if (ok && s_activeGameId == GAME_ID_CUBEBOY && ws->activeRtcPath[0]) {
            char rtcBak[136];
            snprintf(rtcBak, sizeof(rtcBak), "%s.rtc", srcPath);
            if (SD.exists(rtcBak)) {
                (void)gameCopyFileSdLocked(ws, rtcBak, ws->activeRtcPath);
            }
        }
    }
    gameRefreshSavesAndBackups();
    g_ui.rowsNeedCheck = true;
    showToast(ok ? "SAVE RESTORED" : "RESTORE FAILED", 1600UL);
}

void gameDeleteSelectedBackup() {
    GameHubPsramWorkspace* ws = ensureGameWs();
    if (!ws || ws->backupCount <= 0 || ws->selectedBackupIdx < 0 || ws->selectedBackupIdx >= ws->backupCount) {
        showToast("NO BACKUP SELECTED", 1500UL);
        return;
    }
    char path[128], rtcPath[136];
    snprintf(path, sizeof(path), "/GAMES/BACKUPS/%s", ws->backups[ws->selectedBackupIdx].fileName);
    snprintf(rtcPath, sizeof(rtcPath), "%s.rtc", path);
    bool ok = false;
    {
        Spi2Guard guard(true);
        if (SD.exists(rtcPath)) SD.remove(rtcPath);
        ok = SD.exists(path) && SD.remove(path);
    }
    gameRefreshSavesAndBackups();
    g_ui.rowsNeedCheck = true;
    showToast(ok ? "BACKUP DELETED" : "DELETE FAILED", 1500UL);
}

void gameOpenHexModal(uint8_t slot) {
    GameHubPsramWorkspace* ws = ensureGameWs();
    if (!ws || slot >= 8U) return;
    ws->hexEditSlot   = slot;
    ws->hexPressedKey = -1;
    if (ws->gbCheats[slot].code[0] != '\0') {
        memcpy(ws->hexEditBuf, ws->gbCheats[slot].code, 9U);
        ws->hexEditLen = static_cast<uint8_t>(strlen(ws->hexEditBuf));
    } else {
        strcpy(ws->hexEditBuf, "01");
        ws->hexEditLen = 2U;
    }
    ws->hexModalOpen = true;
    syncTouchModeForCurrentScreen();
    markDirtyAll();
}

void gameCloseHexModal() {
    if (!s_gameWs) return;
    s_gameWs->hexModalOpen  = false;
    s_gameWs->hexPressedKey = -1;
    syncTouchModeForCurrentScreen();
    markDirtyAll();
}

void onEnterHubSubScreen(ScreenId next) {
    GameHubPsramWorkspace* ws = ensureGameWs();
    if (!ws) return;
    UiBusyLockScope busyLock("PLEASE WAIT...", "Reading SD Game Files...");
    ws->hexModalOpen = false;
    if (next == SCR_GAME_DETAIL) {
        if (s_activeGameId == GAME_ID_CUBEBOY) {
            gameScanRomsSd();
            gameLoadCubeBoyCheatsSd();
        }
        ws->doomSlotAutoPicked = false;
        gameRefreshSavesAndBackups();
    } else if (next == SCR_GAME_ROM_PICK) {
        gameScanRomsSd();
    } else if (next == SCR_GAME_SAVES) {
        gameRefreshSavesAndBackups();
    } else if (next == SCR_GAME_CHEATS) {
        if (s_activeGameId == GAME_ID_CUBEBOY) {
            if (g_gameCfg.activeRom[0] == '\0') gameScanRomsSd();
            gameLoadCubeBoyCheatsSd();
        }
    }
}

enum GameDetailRowId : uint8_t {
    GDET_ROW_PLAY = 0,
    GDET_ROW_ACTIVE_ROM,
    GDET_ROW_SAVES,
    GDET_ROW_CHEATS
};

int buildGameDetailRowIds(GameDetailRowId* outIds, int maxIds) {
    int n = 0;
    auto push = [&](GameDetailRowId id) {
        if (n < maxIds) {
            if (outIds) outIds[n] = id;
            n++;
        }
    };
    push(GDET_ROW_PLAY);
    if (s_activeGameId == GAME_ID_CUBEBOY) {
        push(GDET_ROW_ACTIVE_ROM);
    }
    push(GDET_ROW_SAVES);
    push(GDET_ROW_CHEATS);
    return n;
}

// Dynamic row-ID enums for APPS (SCR_CAT_APPS), SYSTEM (SCR_CAT_SYSTEM), BUS MODE, and SECURITY ACCESS
enum AppMenuRowId : uint8_t {
    APP_ROW_SECURITY_ACCESS = 0,
    APP_ROW_ESPTECH32,
    APP_ROW_QSCAN_DTC,
    APP_ROW_SAAB_DIAG,
    APP_ROW_CIM_ADJUST,
    APP_ROW_MODULE_FLASHER,
    APP_ROW_TCM_ADJUST,
    APP_ROW_LIGHTING_MOD,
    APP_ROW_ACC_START,
    APP_ROW_BLINKERS,
    APP_ROW_SAAB_WIS,
    APP_ROW_USB_CAN,
};

int buildAppsMenuRowIds(AppMenuRowId* outIds, int maxIds) {
    int n = 0;
    auto push = [&](AppMenuRowId id) {
        if (n < maxIds) {
            if (outIds) outIds[n] = id;
            n++;
        }
    };
    push(APP_ROW_SECURITY_ACCESS);
    push(APP_ROW_ESPTECH32);
    if (g_ux.hideQscanScan == 0U) {
        push(APP_ROW_QSCAN_DTC);
    }
    push(APP_ROW_SAAB_DIAG);
    push(APP_ROW_CIM_ADJUST);
    push(APP_ROW_MODULE_FLASHER);
    push(APP_ROW_TCM_ADJUST);
    push(APP_ROW_LIGHTING_MOD);
    push(APP_ROW_ACC_START);
    if (g_ux.blinkersMaster != 0U) {
        push(APP_ROW_BLINKERS);
    }
    push(APP_ROW_SAAB_WIS);
    push(APP_ROW_USB_CAN);
    return n;
}

enum SystemMenuRowId : uint8_t {
    SYS_ROW_BUS_MODE = 0,
    SYS_ROW_TEMP_UNITS,
    SYS_ROW_ERR_TOAST,
    SYS_ROW_OVERTEMP,
    SYS_ROW_HW_STATUS,
    SYS_ROW_S3_USB_UPD,
    SYS_ROW_S3_SD_UPD
};

int buildSystemMenuRowIds(SystemMenuRowId* outIds, int maxIds) {
    int n = 0;
    auto push = [&](SystemMenuRowId id) {
        if (n < maxIds) {
            if (outIds) outIds[n] = id;
            n++;
        }
    };
    push(SYS_ROW_BUS_MODE);
    push(SYS_ROW_TEMP_UNITS);
    push(SYS_ROW_ERR_TOAST);
    push(SYS_ROW_OVERTEMP);
    push(SYS_ROW_HW_STATUS);
    push(SYS_ROW_S3_USB_UPD);
    push(SYS_ROW_S3_SD_UPD);
    return n;
}

int findAppsMenuRowIndex(AppMenuRowId targetId) {
    AppMenuRowId ids[16]{};
    const int n = buildAppsMenuRowIds(ids, 16);
    for (int i = 0; i < n; ++i) {
        if (ids[i] == targetId) return i;
    }
    return 0;
}

enum BusModeRowId : uint8_t {
    BM_ROW_BUS_MODE = 0,
    BM_ROW_FAKE_ICM,
    BM_ROW_ICM2_OBUS,
    BM_ROW_ESP_BTN,
    BM_ROW_BLINKERS,
    BM_ROW_OPEN_BLINKERS,
    BM_ROW_PUSH_START
};

int buildBusModeRowIds(BusModeRowId* outIds, int maxIds) {
    int n = 0;
    auto push = [&](BusModeRowId id) {
        if (n < maxIds) {
            if (outIds) outIds[n] = id;
            n++;
        }
    };
    push(BM_ROW_BUS_MODE);
    if (g_ui.debugMode != ICM_DBG_ON_PASSIVE) {
        push(BM_ROW_FAKE_ICM);
        push(BM_ROW_ICM2_OBUS);
    }
    push(BM_ROW_ESP_BTN);
    push(BM_ROW_BLINKERS);
    if (g_ux.blinkersMaster != 0U) {
        push(BM_ROW_OPEN_BLINKERS);
    }
    push(BM_ROW_PUSH_START);
    return n;
}

enum SecurityAccessRowId : uint8_t {
    SAS_ROW_BACKUPS = 0,
    SAS_ROW_BACKUP_CURRENT,
    SAS_ROW_RESCAN,
    SAS_ROW_VIRGINIZE,
};

int buildSecurityAccessRowIds(SecurityAccessRowId* outIds, int maxIds) {
    int n = 0;
    auto push = [&](SecurityAccessRowId id) {
        if (n < maxIds) {
            if (outIds) outIds[n] = id;
            n++;
        }
    };
    push(SAS_ROW_BACKUPS);
    push(SAS_ROW_BACKUP_CURRENT);
    push(SAS_ROW_RESCAN);
    push(SAS_ROW_VIRGINIZE);
    return n;
}

const char* uxTapWinName(uint8_t v) {
    if (v == 1U) return "Short 250ms";
    if (v == 2U) return "Relaxed 450ms";
    return "Normal 350ms";
}

void stepBlinkersComfortRow(int rowIdx, int dir) {
    const int step = (dir >= 0) ? +1 : -1;
    if (rowIdx == 0) {
        static const uint8_t kOrder[4] = { 0U, 3U, 4U, 5U };
        int cur = 0;
        for (int i = 0; i < 4; ++i) {
            if (kOrder[i] == g_ux.blinkCount) { cur = i; break; }
        }
        cur = (cur + step + 4) % 4;
        g_ux.blinkCount = kOrder[cur];
    } else if (rowIdx == 1) {
        static const uint8_t kWinOrder[3] = { 1U, 0U, 2U }; // Short 250ms -> Normal 350ms -> Relaxed 450ms
        int cur = 1;
        for (int i = 0; i < 3; ++i) {
            if (kWinOrder[i] == g_ux.blinkTapWin) { cur = i; break; }
        }
        cur = (cur + step + 3) % 3;
        g_ux.blinkTapWin = kWinOrder[cur];
    } else {
        return;
    }
    uxCommit();
    sendSpecialCfg();
    markDirtyYRange(BLINKERS_LIST_TOP_Y, ICM_LCD_HEIGHT);
}

EXT_RAM_BSS_ATTR uint8_t s_csidPreviewFb[SID_PANEL_GREEN_BYTES];
uint8_t s_csidTagCursor = 0U;

static constexpr char kSafeSidTagAlphabet[] = " ABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789-:/";
static constexpr int  kSafeSidTagAlphaLen   = static_cast<int>(sizeof(kSafeSidTagAlphabet) - 1U);

void stepCustomSidTagChar(int dir) {
    CustomSidConfig cfg{};
    customSidGetConfig(cfg);
    const uint8_t pos = static_cast<uint8_t>(s_csidTagCursor % CSID_TAG_MAX_LEN);
    char cur = cfg.customTag[pos];
    int idx = 0;
    for (int i = 0; i < kSafeSidTagAlphaLen; ++i) {
        if (kSafeSidTagAlphabet[i] == cur) {
            idx = i;
            break;
        }
    }
    idx = (idx + dir) % kSafeSidTagAlphaLen;
    if (idx < 0) idx += kSafeSidTagAlphaLen;
    cfg.customTag[pos] = kSafeSidTagAlphabet[idx];
    customSidSetConfig(cfg, true);
}

int listStartY(ScreenId scr) {
    if (scr == SCR_HOME)                                return effectiveHomeListY();
    if (scr == SCR_TH_SID || scr == SCR_TH_SID_CUSTOM)  return SID_CUST_LIST_TOP_Y;
    if (scr == SCR_SYS_ACC_START)                       return ACC_AUTO_LIST_TOP_Y;
    if (scr == SCR_SYS_OVERTEMP)                        return OVERTEMP_LIST_TOP_Y;
    if (scr == SCR_SECURITY_ACCESS)                     return SAS_LIST_TOP_Y;
    if (scr == SCR_BLINKERS_APP)                        return BLINKERS_LIST_TOP_Y;
    return subBodyTopY(scr);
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

// ---- THEME / SYSTEM label helpers ---------------------------------------------------------------
struct UiNamedPreset { const char* name; uint8_t presetIdx; };
constexpr uint8_t UI_NAMED_PRESET_COUNT = 5U;
const UiNamedPreset kUiNamedPresets[UI_NAMED_PRESET_COUNT] = {
    { "Classic Saab Green", 0U },
    { "Night Amber",        1U },
    { "Turbo Red",          3U },
    { "Hirsch White",       4U },
    { "Aero Cyan",          2U }
};

[[maybe_unused]] const char* uxThemeName() {
    for (uint8_t i = 0U; i < UI_NAMED_PRESET_COUNT; i++) {
        if (g_ui.savedTheme.presetId == static_cast<int8_t>(kUiNamedPresets[i].presetIdx)) return kUiNamedPresets[i].name;
    }
    return themeDisplayName(g_ui.savedTheme);
}
const char* uxBorderName(uint8_t v)    { static const char* const k[3] = { "Subtle", "Accent", "Bold" }; return k[v % 3U]; }
const char* uxFadeName(uint8_t v)      { static const char* const k[3] = { "Fast 400ms", "Smooth 850ms", "Luxury 1500ms" }; return k[v % 3U]; }
const char* uxAutoDimName(uint8_t v)   { static const char* const k[3] = { "OFF", "I-Bus 0x460 Sync", "Manual Fixed" }; return k[v % 3U]; }
const char* uxNightScrName(uint8_t v)  { static const char* const k[4] = { "OFF", "Full Panel Sleep", "Speed Readout Only", "Dim Clock Only" }; return k[v % 4U]; }
const char* uxWakeRuleName(uint8_t v)  { static const char* const k[3] = { "Touch Only", "Speed Above Limit", "Alerts + Touch" }; return k[v % 3U]; }
const char* uxReverseName(uint8_t v)   { static const char* const k[4] = { "OFF", "SPA Radar View", "Rear Telemetry & Volts", "High-Contrast Aux" }; return k[v % 4U]; }
const char* uxSidWarnName(uint8_t v)   { static const char* const k[4] = { "OFF", "Visual SID Banner", "Visual + Chime", "Wake Night-Panel + Warn" }; return k[v % 4U]; }
const char* uxErrFilterName(uint8_t v) { static const char* const k[3] = { "All Alerts", "Critical Only", "Muted" }; return k[v % 3U]; }
const char* uxOtModeName(uint8_t v)    { static const char* const k[3] = { "OFF", "Auto-Dim Backlight", "Dim + Thermal Sleep" }; return k[v % 3U]; }
const char* uxBlinkName(uint8_t v) {
    if (v == 3U) return "3 Blinks";
    if (v == 4U) return "4 Blinks";
    if (v == 5U) return "5 Blinks";
    return "OFF";
}
const char* sidPageUiName(uint8_t page) {
    switch (page) {
        case SID_PAGE_CLOCK_TEMP:   return "CLOCK & TEMP";
        case SID_PAGE_BOOST_ENGINE: return "BOOST & ENG";
        case SID_PAGE_BATT_BUS:     return "BATT & BUS";
        case SID_PAGE_SPEED_TRIP:   return "SPEED & TRIP";
        case SID_PAGE_CUSTOM:       return "CUSTOM";
        default:                    return "CLOCK & TEMP";
    }
}

uint8_t nextSidDisplayCyclePage(uint8_t curPage) {
    static const uint8_t kCycle[5] = {
        SID_PAGE_CLOCK_TEMP,
        SID_PAGE_BOOST_ENGINE,
        SID_PAGE_BATT_BUS,
        SID_PAGE_SPEED_TRIP,
        SID_PAGE_CUSTOM
    };
    for (uint8_t i = 0U; i < 5U; ++i) {
        if (kCycle[i] == curPage) {
            return kCycle[(i + 1U) % 5U];
        }
    }
    return SID_PAGE_CLOCK_TEMP;
}

// Honest link-state badge colours (fill, border, text)
[[maybe_unused]] void linkStateColors(uint8_t st, uint32_t& fill, uint32_t& border, uint32_t& text) {
    switch (st) {
        case ICM_LINK_ST_LIVE:   fill = COL_EMERALD; border = COL_EMERALD; text = COL_BLACK;   break;  // green
        case ICM_LINK_ST_NO_BUS: fill = COL_SLATE_BG; border = COL_AMBER;  text = COL_AMBER;   break;  // gray / amber
        case ICM_LINK_ST_QUIET:  fill = 0x0B2A33UL;  border = 0x2A8FA8UL;  text = 0x6FD3EAUL;  break;  // dim cyan
        default:                 fill = 0x3C0B0BUL;  border = COL_RED;     text = COL_WHITE;   break;  // red
    }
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
        rows[n].kind        = ROW_NORMAL;
        rows[n].swatch      = 0U;
        n++;
    };
    auto addK = [&](const char* lbl, const char* val, UiRowKind kind, uint32_t swatch = 0U) {
        if (n >= maxRows) return;
        add(lbl, val, false, false);
        rows[n - 1].kind   = kind;
        rows[n - 1].swatch = swatch;
    };
    (void)addK;

    char vbuf[24];
    const bool useImp = (g_ui.unitModeIdx != 0U);

    switch (scr) {
        case SCR_HOME:
            add("Dash Controls", "", true);
            add("Trip Computer", "", true);
            add("System Info", "", true);
            add("Vehicle Status", st.doorMask ? "AJAR" : "", true);
            add("Apps", "", true);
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
                const bool useF = (g_ux.tempUnitF != 0U);
                snprintf(vbuf, sizeof(vbuf), "%d\xC2\xB0%c", useF ? cToF(st.coolantC) : st.coolantC, useF ? 'F' : 'C');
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

        // ---- APPS 4-tile hub (APPS | GAMES | THEME | SYSTEM) -----------------------------------
        case SCR_SETTINGS:
            add("APPS", "DIAG & TOOLS", true);
            add("GAMES", "ARCADE", true);
            add("THEME", "COLORS & FX", true);
            add("SYSTEM", (g_ui.debugMode == ICM_DBG_ON_PASSIVE) ? "BUS PASSIVE" : "BUS ACTIVE", true);
            break;

        // ---- APPS (dynamic row-ID dispatch: zero off-by-one shifts) ----------------------------
        case SCR_CAT_APPS: {
            AppMenuRowId ids[16]{};
            const int cnt = buildAppsMenuRowIds(ids, 16);
            const bool usbCanAct = (st.ptMode != PT_OFF || usbSdAppIsActive() || st.loggingMode != LOG_OFF);
            for (int i = 0; i < cnt; ++i) {
                switch (ids[i]) {
                    case APP_ROW_SECURITY_ACCESS:
                        add("Security Access", s_secVaultStatus.vaultReady ? "VAULT" : "", true);
                        break;
                    case APP_ROW_ESPTECH32:
                        add("espTECH 32", "", true);
                        break;
                    case APP_ROW_QSCAN_DTC:
                        add("Quick DTC Scanner", "", true);
                        break;
                    case APP_ROW_SAAB_DIAG:
                        add("Gunk Diagnostics", "", true);
                        break;
                    case APP_ROW_CIM_ADJUST:
                        add("CIM Adjustment", "", true);
                        break;
                    case APP_ROW_MODULE_FLASHER:
                        add("Module Flasher", "", true);
                        break;
                    case APP_ROW_TCM_ADJUST:
                        add("TCM Adjustments", "", true);
                        break;
                    case APP_ROW_LIGHTING_MOD:
                        add("LED Enable", "", true);
                        break;
                    case APP_ROW_ACC_START: {
                        AccAutoConfig accCfg{};
                        accAutoGetConfig(accCfg);
                        add("ACC Start", (accCfg.masterEnable != 0U) ? "ON" : "", true);
                        break;
                    }
                    case APP_ROW_BLINKERS:
                        add("Comfort & Extra Blinkers", "", true);
                        break;
                    case APP_ROW_SAAB_WIS:
                        add("Saab WIS", "", true);
                        break;
                    case APP_ROW_USB_CAN:
                        add("USB & CAN Tools", usbCanAct ? "ACTIVE" : "", true);
                        break;
                }
            }
            break;
        }

        case SCR_APP_USB_CAN: {
            char filtBadge[24];
            canLogFilterFormatBadge(filtBadge, sizeof(filtBadge));
            add("CAN Logger", (st.loggingMode != LOG_OFF) ? "REC" : "", true);
            add("CAN ID Filter", filtBadge, true);
            add("USB SD Drive", usbSdAppIsActive() ? "LIVE" : "", true);
            add("USB Passthrough", (st.ptMode == PT_OFF) ? "" : "LIVE", true);
            break;
        }

        case SCR_SECURITY_ACCESS: {
            SecurityAccessRowId ids[8]{};
            const int cnt = buildSecurityAccessRowIds(ids, 8);
            for (int i = 0; i < cnt; ++i) {
                switch (ids[i]) {
                    case SAS_ROW_BACKUPS:
                        snprintf(vbuf, sizeof(vbuf), "%u SAVED", static_cast<unsigned>(s_sasBackupCount));
                        add("Backups", vbuf, true);
                        break;
                    case SAS_ROW_BACKUP_CURRENT:
                        addK("Backup sec_vault.bin", "SAVE", ROW_ACTION);
                        break;
                    case SAS_ROW_RESCAN:
                        addK("Rescan sec_vault.bin", "SYNC", ROW_ACTION);
                        break;
                    case SAS_ROW_VIRGINIZE:
                        addK("Clear Active Vault", "WIPE", ROW_ACTION);
                        break;
                }
            }
            break;
        }

        case SCR_SECURITY_RESTORE: {
            addK("Backup sec_vault.bin", "SAVE", ROW_ACTION);
            if (s_sasBackupCount == 0U || s_sasBackups == nullptr) {
                addK("No Saved Vehicle Backups", "/SECURITY/BACKUPS", ROW_INFO);
            } else {
                for (size_t i = 0U; i < s_sasBackupCount && n < maxRows; ++i) {
                    const SasBackupEntry& b = s_sasBackups[i];
                    if (b.status == SasCardStatus::POST_AUTH && b.seedsSolved > 0U && b.seedsPending == 0U) {
                        snprintf(vbuf, sizeof(vbuf), "AUTH %u/%u",
                                 static_cast<unsigned>(b.seedsSolved), static_cast<unsigned>(b.seedsTotal));
                    } else if (b.hollowNoSeeds) {
                        snprintf(vbuf, sizeof(vbuf), "HOLLOW");
                    } else if (b.seedsTotal > 0U) {
                        snprintf(vbuf, sizeof(vbuf), "PRE %uS", static_cast<unsigned>(b.seedsTotal));
                    } else {
                        snprintf(vbuf, sizeof(vbuf), "EMPTY");
                    }
                    const char* rowTitle = (b.vin[0] && strcmp(b.vin, "-----------------") != 0)
                                               ? b.vin
                                               : b.fileName;
                    add(rowTitle, vbuf, false);
                }
            }
            break;
        }

        case SCR_BLINKERS_APP: {
            if (s_blinkersTab == 0U) {
                add("Comfort Flashes", uxBlinkName(g_ux.blinkCount));
                add("Stalk Tap Window", uxTapWinName(g_ux.blinkTapWin));
                add("Opposite-Tap Cancel", g_ux.blinkOppCancel ? "ON" : "OFF");
                add("Highway Auto +2 (>55 MPH)", g_ux.blinkHwyPlus2 ? "ON" : "OFF");
                add("Hazard / Full-Latch Abort", g_ux.blinkHazAbort ? "ON" : "OFF");
            } else {
                add("Front Fog Blink", (g_ui.specialFlags & ICM_SPEC_EXTRA_FRONT_FOG) ? "ON" : "OFF");
                add("Front Fog Low-Speed (<25 MPH)", g_ux.fogLowSpdOnly ? "ON" : "OFF");
                add("Rear Fog Blink", (g_ui.specialFlags & ICM_SPEC_EXTRA_REAR_FOG) ? "ON" : "OFF");
                add("Rear Brake Blink", (g_ui.specialFlags & ICM_SPEC_EXTRA_REAR_BRAKE) ? "ON" : "OFF");
                add("Reverse Lamp Blink", (g_ui.specialFlags & ICM_SPEC_EXTRA_REAR_REVERSE) ? "ON" : "OFF");
                add("3rd Brake 3-Pulse + Hold", (g_ui.specialFlags & ICM_SPEC_CHMSL_3BLINK) ? "ON" : "OFF");
            }
            break;
        }

        // ---- GAMES -----------------------------------------------------------------------------
        case SCR_CAT_GAMES:
            add("Game Boy Color (CubeBoy)", ICM_ENABLE_CUBEBOY ? "" : "N/A", ICM_ENABLE_CUBEBOY != 0);
            add("DOOM", ICM_ENABLE_DOOM ? "" : "N/A", ICM_ENABLE_DOOM != 0);
            add("Tomb Raider (OpenLara)", ICM_ENABLE_OPENLARA ? "" : "N/A", ICM_ENABLE_OPENLARA != 0);
            break;

        case SCR_GAME_DETAIL: {
            GameHubPsramWorkspace* ws = ensureGameWs();
            GameDetailRowId ids[6]{};
            const int cnt = buildGameDetailRowIds(ids, 6);
            for (int i = 0; i < cnt; ++i) {
                switch (ids[i]) {
                    case GDET_ROW_PLAY:
                        addK("Play Game", "PLAY", ROW_ACTION);
                        break;
                    case GDET_ROW_ACTIVE_ROM: {
                        char rBase[28];
                        if (g_gameCfg.activeRom[0] != '\0') {
                            gameExtractRomBase(g_gameCfg.activeRom, rBase, sizeof(rBase));
                        } else {
                            strcpy(rBase, "SELECT ROM");
                        }
                        add("Active ROM", rBase, true);
                        break;
                    }
                    case GDET_ROW_SAVES:
                        add("Saves & Backups", (ws && ws->activeSaveExists) ? "SAVED" : "", true);
                        break;
                    case GDET_ROW_CHEATS: {
                        const uint8_t nEn = gameCountEnabledCheats(s_activeGameId);
                        if (nEn > 0U) snprintf(vbuf, sizeof(vbuf), "%u ON", static_cast<unsigned>(nEn));
                        else          vbuf[0] = '\0';
                        add((s_activeGameId == GAME_ID_CUBEBOY) ? "GameShark Cheats" : "Cheats", vbuf, true);
                        break;
                    }
                }
            }
            break;
        }

        case SCR_GAME_ROM_PICK: {
            GameHubPsramWorkspace* ws = ensureGameWs();
            if (!ws || ws->romCount <= 0) {
                addK("No .gb / .gbc ROMs Found", "/roms/", ROW_INFO);
            } else {
                for (int i = 0; i < ws->romCount && n < maxRows; ++i) {
                    const bool isAct = (strcasecmp(ws->romNames[i], g_gameCfg.activeRom) == 0);
                    add(ws->romNames[i], isAct ? "ACTIVE" : "", false);
                }
            }
            break;
        }

        case SCR_GAME_SAVES: {
            GameHubPsramWorkspace* ws = ensureGameWs();
            if (s_activeGameId == GAME_ID_DOOM && ws) {
                snprintf(vbuf, sizeof(vbuf), "SLOT %u", static_cast<unsigned>((ws->doomSaveSlot % 6U) + 1U));
                add("Active Save Slot", vbuf);
            }
            if (ws && ws->activeSaveExists) {
                gameFormatFileMeta(ws->activeSaveBytes, ws->activeSaveTime, vbuf, sizeof(vbuf));
            } else {
                strcpy(vbuf, "NO SAVE");
            }
            addK((ws && ws->activeSaveLabel[0]) ? ws->activeSaveLabel : "Active Save", vbuf, ROW_INFO);
            addK("Backup Save", (ws && ws->activeSaveExists) ? "BACKUP" : "NO SAVE", ROW_ACTION);
            addK("Restore Backup", (ws && ws->backupCount > 0) ? "RESTORE" : "NONE", ROW_ACTION);
            addK("Delete Backup", (ws && ws->backupCount > 0) ? "DELETE" : "NONE", ROW_ACTION);
            if (!ws || ws->backupCount <= 0) {
                addK("No Saved Backups", "/GAMES/BACKUPS", ROW_INFO);
            } else {
                char prefix[48];
                gameBuildBackupPrefix(s_activeGameId, prefix, sizeof(prefix));
                const size_t prefLen = strlen(prefix);
                for (int i = 0; i < ws->backupCount && n < maxRows; ++i) {
                    const GameBackupItem& bk = ws->backups[i];
                    const char* disp = (strncasecmp(bk.fileName, prefix, prefLen) == 0 && bk.fileName[prefLen] != '\0')
                                           ? (bk.fileName + prefLen)
                                           : bk.fileName;
                    char lbl[36];
                    strncpy(lbl, disp, sizeof(lbl) - 1U);
                    lbl[sizeof(lbl) - 1U] = '\0';
                    if (i == ws->selectedBackupIdx) {
                        strcpy(vbuf, "SELECTED");
                    } else {
                        gameFormatFileMeta(bk.sizeBytes, bk.modTime, vbuf, sizeof(vbuf));
                    }
                    add(lbl, vbuf, false);
                }
            }
            break;
        }

        case SCR_GAME_CHEATS: {
            if (s_activeGameId == GAME_ID_CUBEBOY) {
                GameHubPsramWorkspace* ws = ensureGameWs();
                for (int i = 0; i < 8; ++i) {
                    char lbl[36];
                    if (ws && ws->gbCheats[i].code[0] != '\0') {
                        snprintf(lbl, sizeof(lbl), "Slot %d:  %s", i + 1, ws->gbCheats[i].code);
                        add(lbl, ws->gbCheats[i].enabled ? "ON" : "OFF");
                    } else {
                        snprintf(lbl, sizeof(lbl), "Slot %d:  Empty", i + 1);
                        addK(lbl, "EDIT", ROW_ACTION);
                    }
                }
                addK("Clear All Codes", "CLEAR", ROW_ACTION);
            } else if (s_activeGameId == GAME_ID_DOOM) {
                add("God Mode (IDDQD)", (g_gameCfg.doomCheatMask & ICM_DOOM_CHT_GOD) ? "ON" : "OFF");
                add("All Weapons & Keys (IDKFA)", (g_gameCfg.doomCheatMask & ICM_DOOM_CHT_IDKFA) ? "ON" : "OFF");
                add("Weapons & Ammo (IDFA)", (g_gameCfg.doomCheatMask & ICM_DOOM_CHT_IDFA) ? "ON" : "OFF");
                add("No-Clip Walls (IDCLIP)", (g_gameCfg.doomCheatMask & ICM_DOOM_CHT_NOCLIP) ? "ON" : "OFF");
                add("Full Automap (IDDT)", (g_gameCfg.doomCheatMask & ICM_DOOM_CHT_AUTOMAP) ? "ON" : "OFF");
            } else {
                add("God Mode / Invincible", (g_gameCfg.laraCheatMask & ICM_LARA_CHT_GOD) ? "ON" : "OFF");
                add("All Weapons & Infinite Ammo", (g_gameCfg.laraCheatMask & ICM_LARA_CHT_WEAPONS) ? "ON" : "OFF");
                add("Level Skip Unlock", (g_gameCfg.laraCheatMask & ICM_LARA_CHT_SKIP_LVL) ? "ON" : "OFF");
            }
            break;
        }

        // ---- THEME -----------------------------------------------------------------------------
        case SCR_CAT_THEME:
            add("Colors & Palette", "", true);
            add("Transitions & Comfort", "", true);
            add("Auto-Dim & Night Panel", "", true);
            add("Reverse Screen", "", true);
            add("SID & Speed Warning", "", true);
            add("Main Gauges", isHomeGaugesVisible() ? "" : "OFF", true);
            add("Gauge Test Mode", isGaugeTestMode() ? "ON" : "", true);
            add("Hide QuickDtc Scan", (g_ux.hideQscanScan != 0U) ? "ON" : "OFF");
            break;

        case SCR_TH_COLORS:
            for (uint8_t i = 0U; i < UI_NAMED_PRESET_COUNT; i++) {
                const bool active = (g_ui.savedTheme.presetId == static_cast<int8_t>(kUiNamedPresets[i].presetIdx));
                addK(kUiNamedPresets[i].name, active ? "ACTIVE" : "", ROW_SWATCH,
                     kThemePresets[kUiNamedPresets[i].presetIdx].swatchRgb);
            }
            add("Border Accent", uxBorderName(g_ux.borderStyle));
            add("Touch Navigation", g_ui.navSwipeMode ? "SWIPE" : "BUTTONS");
            add("Nav Accent Color", navTouchColorName(g_ui.navTouchColorIdx));
            add("Custom Color Editor", (g_ui.savedTheme.presetId < 0) ? "ACTIVE" : "", true);
            break;

        case SCR_TH_TRANSITIONS:
            add("Transition", icmTransitionName(g_ux.transStyle));
            add("SID Transition", g_ux.sidTransMode ? "FADE" : "OFF");
            add("Comfort Shut-Off", g_ux.comfortOn ? "ON" : "OFF");
            add("Fade Speed", uxFadeName(g_ux.comfortSpeed));
            addK("Preview Transition", "PLAY", ROW_ACTION);
            break;

        case SCR_TH_AUTODIM:
            add("Auto-Dim Sync", uxAutoDimName(g_ux.autoDimMode));
            snprintf(vbuf, sizeof(vbuf), "%u%%", static_cast<unsigned>(g_ux.nightFloorPct));
            addK("Night Floor", vbuf, ROW_STEPPER);
            snprintf(vbuf, sizeof(vbuf), "%u%%", static_cast<unsigned>(g_ux.dayCeilPct));
            addK("Day Ceiling", vbuf, ROW_STEPPER);
            add("Night Panel Scr", uxNightScrName(g_ux.nightPanelScr));
            add("Wake Rule", uxWakeRuleName(g_ux.nightWakeRule));
            add("Night Panel", g_ui.nightPanel ? "ON" : "OFF");
            snprintf(vbuf, sizeof(vbuf), "%u%%", static_cast<unsigned>((static_cast<uint16_t>(g_ui.manualBrt) * 100U + 127U) / 255U));
            addK("Brightness", vbuf, ROW_STEPPER);
            break;

        case SCR_TH_REVERSE:
            add("Mode", uxReverseName(g_ux.reverseMode));
            add("Exit Hold Delay", (g_ux.reverseHold == 0U) ? "0s" : ((g_ux.reverseHold == 1U) ? "2s" : "5s"));
            addK("Preview Reverse", "3 S", ROW_ACTION);
            break;

        case SCR_TH_SID: {
            const bool isCustom = (g_ui.uiSidPage == SID_PAGE_CUSTOM);
            add("SID Display", sidPageUiName(g_ui.uiSidPage));
            if (isCustom) {
                add("Customize SID Screen", "EDIT", true);
            }
            if (!g_ui.sidSpeedWarnEnabled || g_ux.sidWarnMode == 0U) {
                snprintf(vbuf, sizeof(vbuf), "OFF");
            } else if (g_ux.speedUnitKmh != 0U) {
                snprintf(vbuf, sizeof(vbuf), "%u km/h", static_cast<unsigned>(g_ux.speedLimitKmh));
            } else {
                snprintf(vbuf, sizeof(vbuf), "%u MPH", static_cast<unsigned>(uxSpeedLimitMph()));
            }
            add("Speed Warn Limit", vbuf);
            add("Speed Warn Alert", uxSidWarnName(g_ux.sidWarnMode));
            add("Limit Units", g_ux.speedUnitKmh ? "km/h" : "MPH");
            break;
        }

        case SCR_TH_SID_CUSTOM: {
            CustomSidConfig csid{};
            customSidGetConfig(csid);
            static const char* const kSlotLabels[CSID_SLOT_COUNT] = {
                "Top Left Slot",
                "Top Center Slot",
                "Top Right Slot",
                "Row 2 Left Slot",
                "Row 2 Center Slot",
                "Row 2 Right Slot"
            };
            add("Label Format", (csid.labeledFormat != 0U) ? "LABELED" : "COMPACT");
            for (uint8_t s = 0U; s < CSID_SLOT_COUNT; ++s) {
                add(kSlotLabels[s], customSidTokenName(csid.slots[s]));
            }
            snprintf(vbuf, sizeof(vbuf), "POS %u / %u",
                     static_cast<unsigned>((s_csidTagCursor % CSID_TAG_MAX_LEN) + 1U),
                     static_cast<unsigned>(CSID_TAG_MAX_LEN));
            add("Custom Tag Cursor", vbuf);
            const char curCh = csid.customTag[s_csidTagCursor % CSID_TAG_MAX_LEN];
            if (curCh == ' ') snprintf(vbuf, sizeof(vbuf), "SPACE");
            else              snprintf(vbuf, sizeof(vbuf), "'%c'", curCh);
            add("Custom Tag Char", vbuf);
            addK("Reset Custom SID", "RESET", ROW_ACTION);
            break;
        }

        case SCR_TH_MAIN_GAUGES: {
            add("Show Main Gauges", (g_mainGauges.showGauges != 0U) ? "ON" : "OFF");
            for (uint8_t s = 0U; s < HOME_GAUGE_CARD_COUNT; ++s) {
                const uint8_t gid = g_mainGauges.slotOrder[s] % HOME_GAUGE_CARD_COUNT;
                const bool    on  = (g_mainGauges.enabledMask & (1U << gid)) != 0U;
                add(homeGaugeName(gid), on ? "ON" : "OFF");
            }
            addK("Reset Default Order", "RESET", ROW_ACTION);
            break;
        }

        case SCR_TH_GAUGE_TEST: {
            const bool running = isGaugeTestMode();
            addK("Single Sweep", (running && g_ui.gaugeSingleSweep) ? "RUNNING" : "RUN", ROW_ACTION);
            addK("Continuous Demo", (running && !g_ui.gaugeSingleSweep) ? "STOP" : "START", ROW_ACTION);
            addK("LCD Color / Pixel Test", "RUN", ROW_ACTION);
            addK("SID Display Test", (g_ui.sidTestUntilMs != 0U) ? "RUNNING" : "RUN", ROW_ACTION);
            addK("Auto-Cancel", "SPEED > 0", ROW_INFO);
            break;
        }

        // ---- SYSTEM ----------------------------------------------------------------------------
        case SCR_CAT_SYSTEM: {
            SystemMenuRowId ids[10]{};
            const int cnt = buildSystemMenuRowIds(ids, 10);
            for (int i = 0; i < cnt; ++i) {
                switch (ids[i]) {
                    case SYS_ROW_BUS_MODE:
                        add("Bus Mode", "", true);
                        break;
                    case SYS_ROW_TEMP_UNITS:
                        add("Temp Units", g_ux.tempUnitF ? "\xC2\xB0" "F" : "\xC2\xB0" "C");
                        break;
                    case SYS_ROW_ERR_TOAST:
                        add("ERR Toast Alerts", "", true);
                        break;
                    case SYS_ROW_OVERTEMP:
                        add("Engine & Temp Alerts", "", true);
                        break;
                    case SYS_ROW_HW_STATUS:
                        add("Hardware & Bus Status", "", true);
                        break;
                    case SYS_ROW_S3_USB_UPD:
                        add("S3 USB Update", "", true);
                        break;
                    case SYS_ROW_S3_SD_UPD:
                        add("Update S3 From SD", "", true);
                        break;
                }
            }
            break;
        }

        case SCR_SYS_ACC_START: {
            AccAutoConfig acc{};
            AccLiveStatusSnapshot accSnap{};
            accAutoGetConfig(acc);
            accAutoGetLiveStatus(accSnap);
            const bool useF = (g_ux.tempUnitF != 0U);
            char tbuf[16];
            char sbuf1[16];
            char sbuf2[16];
            add("Master Enable", (acc.masterEnable != 0U) ? "ON" : "OFF");
            add("Zone Mode", (acc.zoneSyncBoth != 0U) ? "SYNC BOTH" : "DUAL SPLIT");
            add("Driver Temp", accTempSettingLabel(acc.driverTemp, useF, tbuf, sizeof(tbuf), true));
            if (acc.zoneSyncBoth != 0U) {
                add("Passenger Temp", accTempSettingLabel(acc.driverTemp, useF, tbuf, sizeof(tbuf), true));
            } else {
                add("Passenger Temp", accTempSettingLabel(acc.passengerTemp, useF, tbuf, sizeof(tbuf), true));
            }
            add("Start Fan Speed", accFanSettingLabel(acc.startFan));
            add("Start Airflow", accAirflowSettingLabel(acc.startAirflow));
            add("A/C Mode", accAcModeSettingLabel(acc.acMode));
            add("Recirculation", accRecircSettingLabel(acc.recircMode));
            add("Driver Seat Heat", accSeatHeatLabel(acc.driverSeatHeat, false, useF, sbuf1, sizeof(sbuf1), true));
            add("Pass. Seat Heat", accSeatHeatLabel(acc.passengerSeatHeat, true, useF, sbuf2, sizeof(sbuf2), true));
            add("Coolant Warmup", (acc.warmupEnable != 0U) ? "ON" : "OFF");
            add("Trigger Temp", accWarmupTempLabel(acc.warmupHalfC, useF, vbuf, sizeof(vbuf), true));
            add("Warmup Fan", accFanSettingLabel(acc.warmupFan));
            add("Warmup Airflow", accAirflowSettingLabel(acc.warmupAirflow));
            add("Cold Defrost Assist", accColdDefrostLabel(acc.coldDefrostAssist, useF, vbuf, sizeof(vbuf), false));
            addK("Test Apply Now",
                 accSnap.busBlocked ? "BUSY" : ((accSnap.runState == ACC_RUN_TEST_APPLY) ? "SENDING" : "APPLY"),
                 ROW_ACTION);
            break;
        }

        case SCR_SYS_BUS_MODE: {
            BusModeRowId ids[8]{};
            const int cnt = buildBusModeRowIds(ids, 8);
            const bool isActive = (g_ui.debugMode != ICM_DBG_ON_PASSIVE);
            const bool isMarried = (st.statusBits & ICM_TEL_MARRIED_045) != 0U;
            for (int i = 0; i < cnt; ++i) {
                switch (ids[i]) {
                    case BM_ROW_BUS_MODE:
                        add("Bus Mode", isActive ? "ACTIVE" : "PASSIVE");
                        break;
                    case BM_ROW_FAKE_ICM:
                        add("Fake ICM (Tech 2)", (g_ui.debugMode == ICM_DBG_ON_FAKE) ? "ON" : "OFF");
                        break;
                    case BM_ROW_ICM2_OBUS: {
                        const char* sub = (g_ui.debugMode == ICM_DBG_ON_FAKE)
                                              ? "FAKE MARRIED"
                                              : ((g_ui.busTxFlags & ICM_BUSTX_MARRIAGE_045)
                                                     ? (isMarried ? "MARRIED" : "VIRGIN")
                                                     : "CUSTOM");
                        add("ICM2 / O-Bus Options", sub, true);
                        break;
                    }
                    case BM_ROW_ESP_BTN:
                        add("ESP / Traction Button", g_ux.espBtnPassive ? "ON" : "OFF");
                        break;
                    case BM_ROW_BLINKERS:
                        add("Blinkers", g_ux.blinkersMaster ? "ON" : "OFF");
                        break;
                    case BM_ROW_OPEN_BLINKERS:
                        add("Open Blinker Settings", "", true);
                        break;
                    case BM_ROW_PUSH_START:
                        add("Push Start", (g_ui.specialFlags & ICM_SPEC_PUSH_START) ? "ON" : "OFF");
                        break;
                }
            }
            break;
        }

        case SCR_SYS_ERR_TOAST: {
            add("Filter", uxErrFilterName(g_ux.errFilter));
            add("CAN Bus", (g_ux.errSrcMask & UX_ERR_SRC_CAN) ? "ON" : "OFF");
            add("Thermal", (g_ux.errSrcMask & UX_ERR_SRC_THERMAL) ? "ON" : "OFF");
            add("Storage", (g_ux.errSrcMask & UX_ERR_SRC_STORAGE) ? "ON" : "OFF");
            add("Duration", (g_ux.errDurIdx == 0U) ? "2s" : ((g_ux.errDurIdx == 1U) ? "4s" : "8s"));
            ErrUiState errSt{};
            getErrorUiState(millis(), errSt);
            snprintf(vbuf, sizeof(vbuf), "%u ENT", static_cast<unsigned>(errSt.entryCount));
            add("Error Log", vbuf, true);
            break;
        }

        case SCR_SYS_OVERTEMP: {
            const bool useF = (g_ux.tempUnitF != 0U);
            add("Engine Coolant Alert", g_engAlert.coolantOn ? "ON" : "OFF");
            if (useF) snprintf(vbuf, sizeof(vbuf), "%u\xC2\xB0" "F", static_cast<unsigned>(g_engAlert.coolantLimitF));
            else      snprintf(vbuf, sizeof(vbuf), "%d\xC2\xB0" "C", fToCRound(static_cast<int>(g_engAlert.coolantLimitF)));
            addK("Coolant Limit", vbuf, ROW_STEPPER);
            add("Low Coolant Level Alert", g_engAlert.lowCoolantLvlOn ? "ON" : "OFF");
            add("Low Oil Pressure Alert", g_engAlert.lowOilPressOn ? "ON" : "OFF");
            add("Trans ATF Temp Alert", g_engAlert.atfOn ? "ON" : "OFF");
            if (useF) snprintf(vbuf, sizeof(vbuf), "%u\xC2\xB0" "F", static_cast<unsigned>(g_engAlert.atfLimitF));
            else      snprintf(vbuf, sizeof(vbuf), "%d\xC2\xB0" "C", fToCRound(static_cast<int>(g_engAlert.atfLimitF)));
            addK("ATF Temp Limit", vbuf, ROW_STEPPER);
            add("Alert Outputs", alertOutputsLabel(g_engAlert.alertOutputs));
            add("Screen Heat Auto-Dim", screenHeatModeShortLabel(g_ux.otMode));
            addK("Test Warning Popup", "TEST", ROW_ACTION);
            break;
        }

        case SCR_SYS_HW_STATUS: {
            const uint8_t pSt = icmS3BusLinkState(ICM_BUS_PBUS);
            const uint8_t iSt = icmS3BusLinkState(ICM_BUS_IBUS);
            addK("P-Bus Link", icm_bus_link_label(true, pSt), ROW_INFO);
            addK("I-Bus Link", icm_bus_link_label(false, iSt), ROW_INFO);
            auto twaiStateName = [](uint8_t s) -> const char* {
                switch (s) { case 0: return "STOP"; case 1: return "RUN"; case 2: return "BUS-OFF"; case 3: return "RECOV"; default: return "--"; }
            };
            if (st.c1BusDiagValid) {
                snprintf(vbuf, sizeof(vbuf), "%s T%u R%u", twaiStateName(st.c1BusDiag.twai_state),
                         static_cast<unsigned>(st.c1BusDiag.tec), static_cast<unsigned>(st.c1BusDiag.rec));
            } else {
                snprintf(vbuf, sizeof(vbuf), "POLLING...");
            }
            addK("P TWAI (C6_1)", vbuf, ROW_INFO);
            if (st.c2BusDiagValid) {
                snprintf(vbuf, sizeof(vbuf), "%s T%u R%u M%u", twaiStateName(st.c2BusDiag.twai_state),
                         static_cast<unsigned>(st.c2BusDiag.tec), static_cast<unsigned>(st.c2BusDiag.rec),
                         static_cast<unsigned>(st.c2BusDiag.th8056_mode));
            } else {
                snprintf(vbuf, sizeof(vbuf), "POLLING...");
            }
            addK("I TWAI (C6_2)", vbuf, ROW_INFO);
            addK("C6_1 P-Bus/HPD", st.c1LinkOk ? "ONLINE" : "NO LINK", ROW_INFO);
            addK("C6_2 I-Bus/RTC", st.c2LinkOk ? "ONLINE" : "NO LINK", ROW_INFO);
            if (st.rtcStat >= 1U && st.rtcHour >= 0 && st.rtcMin >= 0) {
                snprintf(vbuf, sizeof(vbuf), "%02d:%02d:%02d %02u/%02u", static_cast<int>(st.rtcHour), static_cast<int>(st.rtcMin),
                         static_cast<int>(st.rtcSec < 0 ? 0 : st.rtcSec), static_cast<unsigned>(st.rtcMonth),
                         static_cast<unsigned>(st.rtcDay));
            } else {
                snprintf(vbuf, sizeof(vbuf), "NO RTC");
            }
            addK("DS1339 RTC", vbuf, ROW_INFO);
            snprintf(vbuf, sizeof(vbuf), "%lu KB", static_cast<unsigned long>(heap_caps_get_free_size(MALLOC_CAP_INTERNAL) / 1024UL));
            addK("Free DRAM", vbuf, ROW_INFO);
            snprintf(vbuf, sizeof(vbuf), "%lu KB", static_cast<unsigned long>(heap_caps_get_free_size(MALLOC_CAP_SPIRAM) / 1024UL));
            addK("Free PSRAM", vbuf, ROW_INFO);
            break;
        }

        case SCR_SYS_VEHICLE:
            add("Vehicle Preferences", "", true);
            add("Date & Time", "", true);
            add("Sound & Signals", "", true);
            add("Climate System", "", true);
            add("Theft Alarm", "", true);
            add("Rain Sensor", "", true);
            add("Window Controls", "", true);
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
            add("O-Bus Poll Status", "", true);
            break;
        }

        case SCR_SPECIAL_EXTRA_BLINK:   // SYSTEM > Bus Mode > Blink Extras
            add("Turn Fog (Front)", (g_ui.specialFlags & ICM_SPEC_EXTRA_FRONT_FOG) ? "ON" : "OFF");
            add("Turn Fog (Rear)", (g_ui.specialFlags & ICM_SPEC_EXTRA_REAR_FOG) ? "ON" : "OFF");
            add("High Middle 3-Blink", (g_ui.specialFlags & ICM_SPEC_CHMSL_3BLINK) ? "ON" : "OFF");
            add("Extra Brake Blink", (g_ui.specialFlags & ICM_SPEC_EXTRA_REAR_BRAKE) ? "ON" : "OFF");
            add("Extra Reverse Blink", (g_ui.specialFlags & ICM_SPEC_EXTRA_REAR_REVERSE) ? "ON" : "OFF");
            break;

        case SCR_FLASHER_SETTINGS:
            add("Enforce Part Match", g_ux.flEnforcePart ? "ON" : "OFF");
            add("Verify / Dry-Run Mode", g_ux.flDryRun ? "ON" : "OFF");
            add("Save Session Log to SD", g_ux.flSaveLog ? "ON" : "OFF");
            add("Min Battery Voltage Gate", (g_ux.flMinBattIdx == 0U) ? "OFF" : ((g_ux.flMinBattIdx == 1U) ? "11.5 V" :
                                            ((g_ux.flMinBattIdx == 2U) ? "12.0 V" : "12.5 V")));
            break;

        case SCR_SYS_INFO: {
            ErrUiState errSt{};
            getErrorUiState(millis(), errSt);
            snprintf(vbuf, sizeof(vbuf), "%s  %s",
                     icm_bus_link_label(true, icmS3BusLinkState(ICM_BUS_PBUS)),
                     icm_bus_link_label(false, icmS3BusLinkState(ICM_BUS_IBUS)));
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
        case SCR_QSCAN_DTC:
        case SCR_SPECIAL_LOGGING:
        case SCR_SPECIAL_PASSTHROUGH:
        case SCR_FLASHER_DETAIL:
        case SCR_FLASHER_PROGRESS:
        case SCR_USB_SD_DRIVE:
        case SCR_CAN_LOGGER_FILTER:
        case SCR_SAAB_DIAG_HOME:
        case SCR_SAAB_DIAG_MODULE:
        case SCR_SAAB_DIAG_DTCS:
        case SCR_SAAB_DIAG_PIDS:
        case SCR_SAAB_DIAG_ACTUATORS:
        case SCR_SAAB_DIAG_CFG3B:
        case SCR_SAAB_DIAG_CFG3B_EDIT:
            break;
    }
    return n;
}

void clampScroll(ScreenId scr, int rowCount) {
    StackFrame& f = curFrame();
    if (scr == SCR_EXTRA_THEME || scr == SCR_SET_DATETIME ||
        scr == SCR_SPECIAL_LOGGING || scr == SCR_CAN_LOGGER_FILTER ||
        scr == SCR_SPECIAL_PASSTHROUGH || scr == SCR_USB_SD_DRIVE) {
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
    if (tcmModUiIsScreen(scr)) {
        const int cnt = tcmModUiItemCount(scr);
        if (cnt <= 0) {
            f.selectedIdx = 0;
            f.scrollPx    = 0.0f;
            return;
        }
        f.selectedIdx = constrain(f.selectedIdx, 0, cnt - 1);
        const int rowH     = tcmModUiRowHeight(scr);
        const int visH     = tcmModUiListVisH(scr);
        const int totalH   = cnt * rowH;
        const float maxScr = static_cast<float>((totalH > visH) ? (totalH - visH) : 0);
        f.scrollPx = constrain(f.scrollPx, 0.0f, maxScr);
        return;
    }
    if (saabDiagUiIsScreen(scr)) {
        const int cnt = saabDiagUiItemCount(scr);
        if (cnt <= 0 || scr == SCR_SAAB_DIAG_MODULE) {
            f.selectedIdx = (cnt > 0) ? constrain(f.selectedIdx, 0, cnt - 1) : 0;
            f.scrollPx    = 0.0f;
            return;
        }
        f.selectedIdx = constrain(f.selectedIdx, 0, cnt - 1);
        const int rowH     = saabDiagUiRowHeight(scr);
        const int visH     = saabDiagUiListVisH(scr);
        const int totalH   = cnt * rowH;
        const float maxScr = static_cast<float>((totalH > visH) ? (totalH - visH) : 0);
        f.scrollPx = constrain(f.scrollPx, 0.0f, maxScr);
        return;
    }
    if (scr == SCR_QSCAN_DTC) {
        const size_t dtcCnt = dtcStoreCount();
        f.scrollPx = 0.0f;
        if (dtcCnt == 0U) {
            f.selectedIdx = 0;
            return;
        }
        if (f.selectedIdx < 0) f.selectedIdx = 0;
        if (f.selectedIdx >= static_cast<int>(dtcCnt)) f.selectedIdx = static_cast<int>(dtcCnt) - 1;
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
        scr == SCR_SPECIAL_LOGGING || scr == SCR_CAN_LOGGER_FILTER ||
        scr == SCR_SPECIAL_PASSTHROUGH || scr == SCR_USB_SD_DRIVE ||
        scr == SCR_QSCAN_DTC) return;
    if (scr == SCR_DASH_CTRL) {
        const int visH     = ICM_LCD_HEIGHT - UI_SUB_BODY_TOP;
        const int totalH   = effectiveDashTotalH();
        const float maxScr = static_cast<float>((totalH > visH) ? (totalH - visH) : 0);
        const float wantY  = (f.selectedIdx >= 11) ? maxScr : ((f.selectedIdx >= 7) ? 180.0f : 0.0f);
        f.scrollPx = wantY;
        clampScroll(scr, 0);
        return;
    }
    if (saabDiagUiIsScreen(scr)) {
        if (scr == SCR_SAAB_DIAG_MODULE) return;
        const int cnt  = saabDiagUiItemCount(scr);
        if (cnt <= 0) return;
        const int rowH = saabDiagUiRowHeight(scr);
        const int visH = saabDiagUiListVisH(scr);
        const float rowTop = static_cast<float>(f.selectedIdx * rowH);
        const float rowBot = rowTop + static_cast<float>(rowH);
        if (rowTop < f.scrollPx) {
            f.scrollPx = rowTop;
        } else if (rowBot > (f.scrollPx + static_cast<float>(visH))) {
            f.scrollPx = rowBot - static_cast<float>(visH);
        }
        clampScroll(scr, 0);
        return;
    }
    if (tcmModUiIsScreen(scr)) {
        const int cnt = tcmModUiItemCount(scr);
        if (cnt <= 0) return;
        const int rowH = tcmModUiRowHeight(scr);
        const int visH = tcmModUiListVisH(scr);
        const float rowTop = static_cast<float>(f.selectedIdx * rowH);
        const float rowBot = rowTop + static_cast<float>(rowH);
        if (rowTop < f.scrollPx) f.scrollPx = rowTop;
        else if (rowBot > (f.scrollPx + static_cast<float>(visH))) f.scrollPx = rowBot - static_cast<float>(visH);
        clampScroll(scr, 0);
        return;
    }
    if (scr == SCR_QSCAN_DTC) {
        const int cardH    = 66;
        const int dtcVisH  = QSCAN_LIST_VIS_H;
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
        icmSaveTransitionAccentNvs(g_ui.pal.primary);
        g_displayHw.configureRevealVisual(g_ux.transStyle, 0U, g_ui.pal.primary);
        showToast("THEME SAVED");
    } else {
        showToast("NVS SAVE ERR");
    }
    markDirtySubHeader();
    markDirtyYRange(themeActionY(SCR_EXTRA_THEME), effectiveBodyBot(SCR_EXTRA_THEME, false));
}

void handleUsbSdExitAction(uint32_t nowMs) {
    if (!usbSdAppIsActive()) {   // SD READY (local FAT still mounted): nothing to hand back
        popScreen();
        return;
    }
    const UsbSdExitResult res = usbSdAppRequestExit(nowMs);
    if (res == USB_SD_EXIT_NEEDS_CONFIRM) {
        showToast("EJECT ON PC OR TAP AGAIN", 2500UL);
        markDirtyBody();
        return;
    }
    popScreen();
    showToast(res == USB_SD_EXIT_DONE_OK ? "SD REMOUNTED OK" : "SD NOT DETECTED", 2000UL);
}

// USB SD DRIVE ENABLE / EJECT button: stays on the screen (BACK is the top-left header button)
void usbSdToggleEnableEject(uint32_t nowMs) {
    if (usbSdAppIsActive()) {
        const UsbSdExitResult res = usbSdAppRequestExit(nowMs);   // flush + LUN removal + local remount
        if (res == USB_SD_EXIT_NEEDS_CONFIRM) {
            showToast("EJECT ON PC OR TAP AGAIN", 2500UL);
        } else {
            showToast(res == USB_SD_EXIT_DONE_OK ? "EJECTED - SD READY" : "EJECTED - SD NOT DETECTED", 2000UL);
        }
    } else if (flasherEngine().isRunning() || flasherBusSessionActive() || saabDiagBusSessionActive()) {
        showToast("DIAG / FLASHER BUSY");
    } else {
        const UsbSdState stMsc = usbSdAppEnter();
        if (stMsc == USB_SD_STATE_MOUNTED_TO_PC) {
            showToast("USB ACTIVE - MOUNTED TO PC", 1800UL);
        } else if (!usbSdAppIsSupportedBuild()) {
            showToast("ENABLE USB-OTG MODE", 2200UL);
        } else {
            showToast("SD NOT READY", 2000UL);
        }
    }
    markDirtyBody();
}

// ---- Launch requests (APPS / GAMES): interlocks first, then the unified LAUNCH confirmation ------
void requestLaunch(UiPendingAction act, const VehicleStateSnapshot& st) {
    const bool sdBusy = flasherEngine().isRunning() || flasherBusSessionActive() || saabDiagBusSessionActive();
    const char* blockReason = nullptr;
    switch (act) {
        case UI_ACT_LAUNCH_SAAB_DIAG:
        case UI_ACT_LAUNCH_MARRIAGE:
        case UI_ACT_LAUNCH_KEYS:
        {
            if (sdBusy)                                     { showToast("FLASHER / DIAG BUSY"); return; }
            if (usbSdAppIsActive())                         { showToast("CLOSE USB SD DRIVE FIRST"); return; }
            if (st.ptMode != PT_OFF || isFlashSafeActive()) { showToast("STOP USB PASSTHROUGH FIRST"); return; }
            const char* sub = "GUNK DIAGNOSTICS";
            if (act == UI_ACT_LAUNCH_MARRIAGE || act == UI_ACT_LAUNCH_KEYS) sub = "CIM ADJUSTMENT";
            openConfirm(UI_CONFIRM_LAUNCH, act, sub);
            return;
        }
        case UI_ACT_LAUNCH_TECH2:
            if (!icm2CheckTech2LaunchAllowed(st, millis(), blockReason)) {
                icm2_notify_error(ERR_SRC_CAN_BUS, 0xE1U, blockReason ? blockReason : "TECH 2 BLOCKED: PARK CAR", true);
                return;
            }
            openConfirm(UI_CONFIRM_LAUNCH, act, "ESPTECH 32");
            return;
        case UI_ACT_LAUNCH_FLASHER:
            if (!icm2CheckFlasherLaunchAllowed(st, millis(), blockReason)) {
                icm2_notify_error(ERR_SRC_CAN_BUS, 0xE2U, blockReason ? blockReason : "FLASHER BLOCKED", true);
                return;
            }
            if (sdBusy)             { showToast("FLASHER / DIAG BUSY"); return; }
            if (usbSdAppIsActive()) { showToast("CLOSE USB SD DRIVE FIRST"); return; }
            openConfirm(UI_CONFIRM_LAUNCH, act, "MODULE FLASHER");
            return;
        case UI_ACT_LAUNCH_TCM_MOD:
            if (st.speedKph10 > 0U)                         { showToast("STOP CAR FIRST (SPEED 0)", 1800UL); return; }
            if (sdBusy)                                     { showToast("FLASHER / DIAG BUSY"); return; }
            if (usbSdAppIsActive())                         { showToast("CLOSE USB SD DRIVE FIRST"); return; }
            if (st.ptMode != PT_OFF || isFlashSafeActive()) { showToast("STOP USB PASSTHROUGH FIRST"); return; }
            openConfirm(UI_CONFIRM_LAUNCH, act, "TCM ADJUSTMENTS");
            return;
        case UI_ACT_LAUNCH_WIS:
        case UI_ACT_LAUNCH_WIS_TRACE:
            if (sdBusy || usbSdAppIsActive()) { showToast("SD BUSY"); return; }
            openConfirm(UI_CONFIRM_LAUNCH, act, (act == UI_ACT_LAUNCH_WIS) ? "SAAB WIS" : "WIS FAULT TRACE");
            return;
        case UI_ACT_LAUNCH_GAME_LARA:
        case UI_ACT_LAUNCH_GAME_DOOM:
        case UI_ACT_LAUNCH_GAME_CUBEBOY: {
            const bool built = (act == UI_ACT_LAUNCH_GAME_LARA) ? (ICM_ENABLE_OPENLARA != 0)
                             : (act == UI_ACT_LAUNCH_GAME_DOOM) ? (ICM_ENABLE_DOOM != 0)
                                                                : (ICM_ENABLE_CUBEBOY != 0);
            if (!built) { showToast("NOT IN THIS BUILD"); return; }
            if (flasherEngine().isRunning() || flasherBusSessionActive() || usbSdAppIsActive()) { showToast("SD BUSY"); return; }
            const char* parkReason = "";
            if (!gamesLaunchAllowed(st, parkReason)) { showToast(parkReason, 1800UL); return; }
            openConfirm(UI_CONFIRM_LAUNCH, act, (act == UI_ACT_LAUNCH_GAME_LARA) ? "OpenLara"
                                              : (act == UI_ACT_LAUNCH_GAME_DOOM) ? "ESP-DOOM" : "Cube-Boy");
            return;
        }
        case UI_ACT_LAUNCH_LED_ENABLE:
            if (st.speedKph10 > 0U)                         { showToast("STOP CAR FIRST (SPEED 0)", 1800UL); return; }
            if (sdBusy)                                     { showToast("FLASHER / DIAG BUSY"); return; }
            if (usbSdAppIsActive())                         { showToast("CLOSE USB SD DRIVE FIRST"); return; }
            if (st.ptMode != PT_OFF || isFlashSafeActive()) { showToast("STOP USB PASSTHROUGH FIRST"); return; }
            openConfirm(UI_CONFIRM_LED_ENABLE, act, "LED ENABLE");
            return;
        case UI_ACT_S3_USB_DL:
            if (st.speedKph10 > 0U)         { showToast("STOP CAR FIRST (SPEED 0)", 1800UL); return; }
            if (sdBusy)                     { showToast("FLASHER / DIAG BUSY"); return; }
            if (usbSdAppIsActive())         { showToast("CLOSE USB SD DRIVE FIRST"); return; }
            openConfirm(UI_CONFIRM_S3_USB, act, "ARE YOU SURE?");
            return;
        case UI_ACT_S3_SD_UPDATE: {
            if (st.speedKph10 > 0U)         { showToast("STOP CAR FIRST (SPEED 0)", 1800UL); return; }
            if (sdBusy)                     { showToast("FLASHER / DIAG BUSY"); return; }
            if (usbSdAppIsActive())         { showToast("CLOSE USB SD DRIVE FIRST"); return; }
            uint32_t fwSize = 0U;
            if (!s3FwSdImageCheck(fwSize, s_s3FwSdInfo, sizeof(s_s3FwSdInfo))) {
                showToast(s_s3FwSdInfo, 2200UL);
                return;
            }
            openConfirm(UI_CONFIRM_S3_SD_UPD, act, "ARE YOU SURE?");
            return;
        }
        default:
            return;
    }
}

void applyNamedPreset(uint8_t i) {
    if (i >= UI_NAMED_PRESET_COUNT) return;
    g_ui.savedTheme = makePresetTheme(kUiNamedPresets[i].presetIdx);
    g_ui.liveTheme  = g_ui.savedTheme;
    computeThemePalette(g_ui.liveTheme, g_ui.pal);
    saveThemeNvs(g_ui.savedTheme);
    icmSaveTransitionAccentNvs(g_ui.pal.primary);
    g_displayHw.configureRevealVisual(g_ux.transStyle, 0U, g_ui.pal.primary);
    g_ui.themeSeq++;
    g_ui.rowsNeedCheck = true;
    markDirtyAll();
    showToast(kUiNamedPresets[i].name, 1400UL);
}

void stepSidSpeedWarnLimit(int stepDir) {
    const int step = stepDir * 5;
    if (!g_ui.sidSpeedWarnEnabled || g_ux.sidWarnMode == 0U) {
        g_ui.sidSpeedWarnEnabled = true;
        if (g_ux.sidWarnMode == 0U) g_ux.sidWarnMode = 1U;
    }
    if (g_ux.speedUnitKmh != 0U) {
        int nextK = ((static_cast<int>(g_ux.speedLimitKmh) + 2) / 5) * 5 + step;
        g_ux.speedLimitKmh = static_cast<uint8_t>(constrain(nextK, 60, 220));
    } else {
        int nextM = ((static_cast<int>(uxSpeedLimitMph()) + 2) / 5) * 5 + step;
        g_ui.sidSpeedWarnMph = static_cast<uint8_t>(constrain(nextM, 35, 140));
    }
    g_ui.sidSpeedWarnMph    = uxSpeedLimitMph();
    g_ui.sidBtnFlashUntilMs = millis() + 600UL;
    uxCommit();
    sendSidSpeedWarnEnable(g_ui.sidSpeedWarnEnabled);
    sendSidAction(SID_ACT_SET_SPEED_WARN, g_ui.sidSpeedWarnMph);
    commitSettingsNvsNow();
    g_ui.rowsNeedCheck = true;
    markDirtyList(SCR_TH_SID);
}

void toggleSidSpeedWarnMaster() {
    if (g_ui.sidSpeedWarnEnabled && g_ux.sidWarnMode != 0U) {
        g_ui.sidSpeedWarnEnabled = false;
        g_ux.sidWarnMode         = 0U;
    } else {
        g_ui.sidSpeedWarnEnabled = true;
        if (g_ux.sidWarnMode == 0U) g_ux.sidWarnMode = 1U;
    }
    g_ui.sidBtnFlashUntilMs = millis() + 600UL;
    uxCommit();
    sendSidSpeedWarnEnable(g_ui.sidSpeedWarnEnabled);
    sendSidAction(SID_ACT_SET_SPEED_WARN, uxSpeedLimitMph());
    commitSettingsNvsNow();
    g_ui.rowsNeedCheck = true;
    markDirtyList(SCR_TH_SID);
}

bool isAccStartStepperRow(int rowIdx) {
    return (rowIdx >= 2 && rowIdx <= 5) || rowIdx == 8 || rowIdx == 9 || (rowIdx >= 11 && rowIdx <= 13);
}

void stepAccStartRow(int rowIdx, int dir) {
    AccAutoConfig acc{};
    accAutoGetConfig(acc);
    const int step = (dir >= 0) ? +1 : -1;
    auto wrapStep = [&](uint8_t cur, uint8_t count) -> uint8_t {
        int next = (static_cast<int>(cur) + step) % static_cast<int>(count);
        if (next < 0) next += static_cast<int>(count);
        return static_cast<uint8_t>(next);
    };

    const bool useF = (g_ux.tempUnitF != 0U);
    switch (rowIdx) {
        case 2: // DRIVER TEMP
            acc.driverTemp = accStepCabinTemp(acc.driverTemp, step, useF);
            if (acc.zoneSyncBoth != 0U) acc.passengerTemp = acc.driverTemp;
            break;
        case 3: // PASSENGER TEMP
            if (acc.zoneSyncBoth != 0U) {
                acc.zoneSyncBoth  = 0U; // automatically split dual zones when adjusting passenger temp
                acc.passengerTemp = accStepCabinTemp(acc.driverTemp, step, useF);
            } else {
                acc.passengerTemp = accStepCabinTemp(acc.passengerTemp, step, useF);
            }
            break;
        case 4: // START FAN SPEED
            acc.startFan = wrapStep(acc.startFan, ACC_FAN_COUNT);
            break;
        case 5: // START AIRFLOW
            acc.startAirflow = wrapStep(acc.startAirflow, ACC_AIR_COUNT);
            break;
        case 8: // DRIVER SEAT HEAT (12758248CA 0x310 B4b6 -> Driver + SRS-0x070-occupied Passenger)
            acc.driverSeatHeat    = wrapStep(acc.driverSeatHeat, ACC_SEAT_HEAT_COUNT);
            acc.passengerSeatHeat = acc.driverSeatHeat;
            break;
        case 9: // PASSENGER SEAT HEAT (linked to 0x310 B4b6 + SRS 0x070 seat occupancy on 12758248CA)
            acc.passengerSeatHeat = wrapStep(acc.passengerSeatHeat, ACC_SEAT_HEAT_COUNT);
            acc.driverSeatHeat    = acc.passengerSeatHeat;
            break;
        case 11: // TRIGGER TEMP (120..190°F or 49..88°C stored losslessly in half-degrees C)
            acc.warmupHalfC = accStepWarmupTemp(acc.warmupHalfC, step, useF);
            break;
        case 12: // WARMUP FAN
            acc.warmupFan = wrapStep(acc.warmupFan, ACC_FAN_COUNT);
            break;
        case 13: // WARMUP AIRFLOW
            acc.warmupAirflow = wrapStep(acc.warmupAirflow, ACC_AIR_COUNT);
            break;
        default:
            return;
    }
    accAutoSetConfig(acc, true);
    g_ui.rowsNeedCheck = true;
    markDirtyList(SCR_SYS_ACC_START);
}

// -5 / +5 modern touch steppers (physical ENTER = +5)
void uxStepper(ScreenId scr, int idx, int delta) {
    if (scr == SCR_TH_AUTODIM) {
        if (idx == 1) {
            g_ux.nightFloorPct = static_cast<uint8_t>(constrain(static_cast<int>(g_ux.nightFloorPct) + delta, 5, 50));
            uxCommit();
        } else if (idx == 2) {
            g_ux.dayCeilPct = static_cast<uint8_t>(constrain(static_cast<int>(g_ux.dayCeilPct) + delta, 50, 100));
            uxCommit();
        } else if (idx == 6) {
            const int pct = constrain(static_cast<int>((static_cast<uint16_t>(g_ui.manualBrt) * 100U + 127U) / 255U) + delta, 14, 100);
            const uint8_t prev = g_ui.manualBrt;
            g_ui.manualBrt = static_cast<uint8_t>(constrain((pct * 255 + 50) / 100, 35, 255));
            sendDashButton((g_ui.manualBrt >= prev) ? ICM_BTN_BRT_UP : ICM_BTN_BRT_DOWN, ICM_BTN_ACT_PRESS, 0U, g_ui.manualBrt);
            sendSidAction(SID_ACT_SYNC_PREFS);
            commitSettingsNvsNow();
        }
        markDirtyList(SCR_TH_AUTODIM);
    } else if (scr == SCR_TH_SID) {
        stepSidSpeedWarnLimit((delta >= 0) ? +1 : -1);
    } else if (scr == SCR_SYS_OVERTEMP && isOverTempStepperRow(idx)) {
        stepEngineAlertRow(idx, (delta >= 0) ? +1 : -1);
    }
    g_ui.rowsNeedCheck = true;
}

// [ PREVIEW ]: play the selected Transition-OFF live and immediately reveal back with Transition-ON.
void previewTransition() {
    releaseAllMomentaryControls(millis(), false, nullptr);
    const uint32_t accent = g_ui.pal.primary;
    g_displayHw.configureRevealVisual(g_ux.transStyle, 0U, accent);
    if (g_ux.comfortOn != 0U) {
        if (!g_displayHw.comfortShutOff(g_ux.transStyle, uxComfortFadeMs(), accent, false)) {
            armTouchWakeSwallow();
            g_ui.forceFullRefresh = true;
            markDirtyAll();
            return;
        }
        vTaskDelay(pdMS_TO_TICKS(280));
        g_displayHw.beginPanelWake(false);                                        // SLPOUT + 125 ms
        g_displayHw.configureRevealVisual(g_ux.transStyle, 0U, accent);
        g_ui.wakeFinishPending = true;                                            // DISPON + Transition-ON after frame
    } else {
        if (!g_displayHw.playTransition(g_ux.transStyle, icmTransitionLaunchMs(g_ux.transStyle), accent, true)) {
            armTouchWakeSwallow();
            g_ui.forceFullRefresh = true;
            markDirtyAll();
            return;
        }
        vTaskDelay(pdMS_TO_TICKS(220));
        g_displayHw.configureRevealVisual(g_ux.transStyle, 0U, accent);
        g_displayHw.armTurnOnAfterRender();
        g_ui.bootRevealDone = false;                                              // Transition-ON after frame
    }
    g_ui.forceFullRefresh = true;
    markDirtyAll();
}

void advanceLcdTest() {
    g_ui.lcdTestStep = static_cast<uint8_t>(g_ui.lcdTestStep + 1U);
    if (g_ui.lcdTestStep > LCD_TEST_STEPS) {
        g_ui.lcdTestStep = 0U;
        showToast("LCD TEST DONE");
    }
    g_ui.lcdTestNextMs = millis() + 1600UL;
    markDirtyAll();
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
            else if (idx == 4) pushScreen(SCR_SETTINGS);      // "Apps" -> 4-tile hub (APPS | GAMES | THEME | SYSTEM)
            else if (idx == 5) pushScreen(SCR_SYS_VEHICLE);   // "Settings" -> Vehicle Settings (stock Saab ICM2 UI)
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
            else if (idx == 11)                  showToast(dashPushStartEnabled() ? "HOLD START TO CRANK" : "ENABLE PUSH START IN SETTINGS", 2000UL);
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

        // ---- SETTINGS 4-tile hub -> categories ---------------------------------------------------
        case SCR_SETTINGS:
            if      (idx == 0) pushScreen(SCR_CAT_APPS);
            else if (idx == 1) pushScreen(SCR_CAT_GAMES);
            else if (idx == 2) pushScreen(SCR_CAT_THEME);
            else if (idx == 3) pushScreen(SCR_CAT_SYSTEM);
            break;

        case SCR_CAT_APPS: {
            AppMenuRowId ids[16]{};
            const int cnt = buildAppsMenuRowIds(ids, 16);
            if (idx >= 0 && idx < cnt) {
                switch (ids[idx]) {
                    case APP_ROW_SECURITY_ACCESS:
                        if (flasherEngine().isRunning() || flasherBusSessionActive() || saabDiagBusSessionActive() || usbSdAppIsActive()) {
                            showToast("SD BUSY");
                        } else {
                            pushScreen(SCR_SECURITY_ACCESS);
                        }
                        break;
                    case APP_ROW_ESPTECH32:
                        requestLaunch(UI_ACT_LAUNCH_TECH2, st);
                        break;
                    case APP_ROW_QSCAN_DTC:
                        pushScreen(SCR_QSCAN_DTC);
                        break;
                    case APP_ROW_SAAB_DIAG:
                        requestLaunch(UI_ACT_LAUNCH_SAAB_DIAG, st);
                        break;
                    case APP_ROW_CIM_ADJUST:
                        requestLaunch(UI_ACT_LAUNCH_MARRIAGE, st);
                        break;
                    case APP_ROW_MODULE_FLASHER:
                        requestLaunch(UI_ACT_LAUNCH_FLASHER, st);
                        break;
                    case APP_ROW_TCM_ADJUST:
                        requestLaunch(UI_ACT_LAUNCH_TCM_MOD, st);
                        break;
                    case APP_ROW_LIGHTING_MOD:
                        requestLaunch(UI_ACT_LAUNCH_LED_ENABLE, st);
                        break;
                    case APP_ROW_ACC_START:
                        pushScreen(SCR_SYS_ACC_START);
                        break;
                    case APP_ROW_BLINKERS:
                        pushScreen(SCR_BLINKERS_APP);
                        break;
                    case APP_ROW_SAAB_WIS:
                        requestLaunch(UI_ACT_LAUNCH_WIS, st);
                        break;
                    case APP_ROW_USB_CAN:
                        pushScreen(SCR_APP_USB_CAN);
                        break;
                }
            }
            break;
        }

        case SCR_APP_USB_CAN:
            if (idx == 0) {
                pushScreen(SCR_SPECIAL_LOGGING);
            } else if (idx == 1) {
                pushScreen(SCR_CAN_LOGGER_FILTER);
            } else if (idx == 2) {
                if (flasherEngine().isRunning() || flasherBusSessionActive() || saabDiagBusSessionActive()) {
                    showToast("FLASHER / DIAG BUSY");
                } else {
                    // Opens in the local "SD READY" state; the on-screen ENABLE button hands the card to the PC.
                    usbSdAppRefreshLocalStats();
                    pushScreen(SCR_USB_SD_DRIVE);
                    showToast(usbSdAppIsSupportedBuild() ? "TAP ENABLE FOR USB MSC" : "ENABLE USB-OTG MODE", 1800UL);
                }
            } else if (idx == 3) {
                pushScreen(SCR_SPECIAL_PASSTHROUGH);
            }
            break;

        case SCR_SECURITY_ACCESS: {
            if (!s_sasUiValid) refreshSasUiInfo();
            SecurityAccessRowId ids[8]{};
            const int cnt = buildSecurityAccessRowIds(ids, 8);
            if (idx >= 0 && idx < cnt) {
                switch (ids[idx]) {
                    case SAS_ROW_BACKUPS:
                        pushScreen(SCR_SECURITY_RESTORE);
                        break;
                    case SAS_ROW_BACKUP_CURRENT: {
                        char savedName[64] = "";
                        const bool ok = sasBackupSsa(nullptr, savedName, sizeof(savedName),
                                                     s_sasUiStatus, sizeof(s_sasUiStatus));
                        refreshSasBackupsList();
                        g_ui.rowsNeedCheck = true;
                        showToast(ok ? s_sasUiStatus : (s_sasUiStatus[0] ? s_sasUiStatus : "NO SAS ON TECH2.BIN"), 2200UL);
                        markDirtyAll();
                        break;
                    }
                    case SAS_ROW_RESCAN:
                        refreshSasUiInfo();
                        showToast(s_secVaultStatus.vaultReady ? "VAULT READY" : "NO SAS ON TECH2.BIN", 1600UL);
                        markDirtyAll();
                        break;
                    case SAS_ROW_VIRGINIZE:
                        if (s_sasUiInfo.status == SasCardStatus::NO_BIN) {
                            showToast("NO TECH2.BIN ON SD", 1800UL);
                        } else {
                            openConfirm(UI_CONFIRM_SAS_VIRGIN, UI_ACT_SAS_VIRGIN, "CLEAR SEC_VAULT.BIN");
                        }
                        break;
                }
            }
            break;
        }

        case SCR_SECURITY_RESTORE: {
            if (idx == 0) {
                char savedName[64] = "";
                const bool ok = sasBackupSsa(nullptr, savedName, sizeof(savedName),
                                             s_sasUiStatus, sizeof(s_sasUiStatus));
                refreshSasBackupsList();
                s_sasUiValid = false;
                g_ui.rowsNeedCheck = true;
                showToast(ok ? s_sasUiStatus : (s_sasUiStatus[0] ? s_sasUiStatus : "NO SAS ON TECH2.BIN"), 2200UL);
                markDirtyAll();
            } else if (s_sasBackups != nullptr && s_sasBackupCount > 0U && (idx - 1) < static_cast<int>(s_sasBackupCount)) {
                const SasBackupEntry& b = s_sasBackups[idx - 1];
                const char* srcPath = b.fullPath[0] ? b.fullPath : b.fileName;
                strncpy(s_sasRestorePendingFile, srcPath, sizeof(s_sasRestorePendingFile) - 1U);
                s_sasRestorePendingFile[sizeof(s_sasRestorePendingFile) - 1U] = '\0';
                if (b.vin[0] && strcmp(b.vin, "-----------------") != 0) {
                    if (b.modelYear >= 1998U) {
                        snprintf(s_sasRestorePendingVin, sizeof(s_sasRestorePendingVin), "%.17s (MY%u)",
                                 b.vin, static_cast<unsigned>(b.modelYear));
                    } else {
                        snprintf(s_sasRestorePendingVin, sizeof(s_sasRestorePendingVin), "%.17s", b.vin);
                    }
                } else {
                    strncpy(s_sasRestorePendingVin, b.fileName, sizeof(s_sasRestorePendingVin) - 1U);
                    s_sasRestorePendingVin[sizeof(s_sasRestorePendingVin) - 1U] = '\0';
                }
                openConfirm(UI_CONFIRM_SAS_RESTORE, UI_ACT_SAS_RESTORE, "LOAD BACKUP TO TECH2.BIN");
            }
            break;
        }

        case SCR_BLINKERS_APP: {
            if (s_blinkersTab == 0U) {
                if (idx == 0 || idx == 1) {
                    stepBlinkersComfortRow(idx, +1);
                } else if (idx == 2) {
                    g_ux.blinkOppCancel = g_ux.blinkOppCancel ? 0U : 1U;
                    uxCommit();
                    sendSpecialCfg();
                } else if (idx == 3) {
                    g_ux.blinkHwyPlus2 = g_ux.blinkHwyPlus2 ? 0U : 1U;
                    uxCommit();
                    sendSpecialCfg();
                } else if (idx == 4) {
                    g_ux.blinkHazAbort = g_ux.blinkHazAbort ? 0U : 1U;
                    uxCommit();
                    sendSpecialCfg();
                }
            } else {
                if (idx == 0) {
                    g_ui.specialFlags ^= ICM_SPEC_EXTRA_FRONT_FOG;
                } else if (idx == 1) {
                    g_ux.fogLowSpdOnly = g_ux.fogLowSpdOnly ? 0U : 1U;
                } else if (idx == 2) {
                    g_ui.specialFlags ^= ICM_SPEC_EXTRA_REAR_FOG;
                } else if (idx == 3) {
                    g_ui.specialFlags ^= ICM_SPEC_EXTRA_REAR_BRAKE;
                } else if (idx == 4) {
                    g_ui.specialFlags ^= ICM_SPEC_EXTRA_REAR_REVERSE;
                } else if (idx == 5) {
                    g_ui.specialFlags ^= ICM_SPEC_CHMSL_3BLINK;
                }
                normalizeExtraMaster();
                uxCommit();
                sendSpecialCfg();
            }
            markDirtyList(SCR_BLINKERS_APP);
            break;
        }

        case SCR_CAT_GAMES: {
            if (idx >= 0 && idx < static_cast<int>(GAME_ID_COUNT)) {
                const bool built = (idx == GAME_ID_CUBEBOY)  ? (ICM_ENABLE_CUBEBOY != 0)
                                 : (idx == GAME_ID_DOOM)     ? (ICM_ENABLE_DOOM != 0)
                                                             : (ICM_ENABLE_OPENLARA != 0);
                if (!built) {
                    showToast("NOT IN THIS BUILD");
                } else if (flasherEngine().isRunning() || flasherBusSessionActive() || saabDiagBusSessionActive() || usbSdAppIsActive()) {
                    showToast("SD BUSY");
                } else {
                    s_activeGameId = static_cast<UiGameId>(idx);
                    pushScreen(SCR_GAME_DETAIL);
                }
            }
            break;
        }

        case SCR_GAME_DETAIL: {
            GameDetailRowId ids[6]{};
            const int cnt = buildGameDetailRowIds(ids, 6);
            if (idx >= 0 && idx < cnt) {
                switch (ids[idx]) {
                    case GDET_ROW_PLAY: {
                        icmHandoffPrepareGameConfig(
                            (s_activeGameId == GAME_ID_CUBEBOY) ? g_gameCfg.activeRom : "",
                            g_gameCfg.doomCheatMask,
                            g_gameCfg.laraCheatMask);
                        const UiPendingAction act = (s_activeGameId == GAME_ID_CUBEBOY) ? UI_ACT_LAUNCH_GAME_CUBEBOY
                                                  : (s_activeGameId == GAME_ID_DOOM)    ? UI_ACT_LAUNCH_GAME_DOOM
                                                                                        : UI_ACT_LAUNCH_GAME_LARA;
                        requestLaunch(act, st);
                        break;
                    }
                    case GDET_ROW_ACTIVE_ROM:
                        pushScreen(SCR_GAME_ROM_PICK);
                        break;
                    case GDET_ROW_SAVES:
                        pushScreen(SCR_GAME_SAVES);
                        break;
                    case GDET_ROW_CHEATS:
                        pushScreen(SCR_GAME_CHEATS);
                        break;
                }
            }
            break;
        }

        case SCR_GAME_ROM_PICK: {
            GameHubPsramWorkspace* ws = ensureGameWs();
            if (ws && ws->romCount > 0 && idx >= 0 && idx < ws->romCount) {
                strncpy(g_gameCfg.activeRom, ws->romNames[idx], sizeof(g_gameCfg.activeRom) - 1U);
                g_gameCfg.activeRom[sizeof(g_gameCfg.activeRom) - 1U] = '\0';
                saveGameConfigNvs();
                gameLoadCubeBoyCheatsSd();
                gameRefreshSavesAndBackups();
                showToast(g_gameCfg.activeRom, 1300UL);
                popScreen();
            }
            break;
        }

        case SCR_GAME_SAVES: {
            GameHubPsramWorkspace* ws = ensureGameWs();
            if (!ws) break;
            const int base = (s_activeGameId == GAME_ID_DOOM) ? 1 : 0;
            if (s_activeGameId == GAME_ID_DOOM && idx == 0) {
                ws->doomSaveSlot = static_cast<uint8_t>((ws->doomSaveSlot + 1U) % 6U);
                gameRefreshSavesAndBackups();
                markDirtyList(SCR_GAME_SAVES);
            } else if (idx == base + 1) {
                gameBackupActiveSave(st);
            } else if (idx == base + 2) {
                if (ws->backupCount <= 0) {
                    showToast("NO BACKUPS SAVED");
                } else {
                    openConfirm(UI_CONFIRM_GAME_RESTORE, UI_ACT_GAME_RESTORE_BAK, "RESTORE SAVE BACKUP");
                }
            } else if (idx == base + 3) {
                if (ws->backupCount <= 0) {
                    showToast("NO BACKUPS SAVED");
                } else {
                    openConfirm(UI_CONFIRM_GAME_DEL_BAK, UI_ACT_GAME_DELETE_BAK, "DELETE SAVE BACKUP");
                }
            } else if (idx >= (base + 4) && ws->backupCount > 0) {
                const int bIdx = idx - (base + 4);
                if (bIdx >= 0 && bIdx < ws->backupCount) {
                    ws->selectedBackupIdx = bIdx;
                    markDirtyList(SCR_GAME_SAVES);
                }
            }
            g_ui.rowsNeedCheck = true;
            break;
        }

        case SCR_GAME_CHEATS: {
            if (s_activeGameId == GAME_ID_CUBEBOY) {
                GameHubPsramWorkspace* ws = ensureGameWs();
                if (!ws) break;
                if (idx >= 0 && idx < 8) {
                    if (ws->gbCheats[idx].code[0] != '\0') {
                        ws->gbCheats[idx].enabled = !ws->gbCheats[idx].enabled;
                        (void)gameSaveCubeBoyCheatsSd();
                        markDirtyList(SCR_GAME_CHEATS);
                    } else {
                        gameOpenHexModal(static_cast<uint8_t>(idx));
                    }
                } else if (idx == 8) {
                    memset(ws->gbCheats, 0, sizeof(ws->gbCheats));
                    (void)gameSaveCubeBoyCheatsSd();
                    showToast("GAMESHARK CODES CLEARED", 1400UL);
                    markDirtyList(SCR_GAME_CHEATS);
                }
            } else if (s_activeGameId == GAME_ID_DOOM) {
                static const uint8_t kDoomBits[5] = {
                    ICM_DOOM_CHT_GOD, ICM_DOOM_CHT_IDKFA, ICM_DOOM_CHT_IDFA,
                    ICM_DOOM_CHT_NOCLIP, ICM_DOOM_CHT_AUTOMAP
                };
                if (idx >= 0 && idx < 5) {
                    g_gameCfg.doomCheatMask ^= kDoomBits[idx];
                    saveGameConfigNvs();
                    markDirtyList(SCR_GAME_CHEATS);
                }
            } else {
                static const uint8_t kLaraBits[3] = {
                    ICM_LARA_CHT_GOD, ICM_LARA_CHT_WEAPONS, ICM_LARA_CHT_SKIP_LVL
                };
                if (idx >= 0 && idx < 3) {
                    g_gameCfg.laraCheatMask ^= kLaraBits[idx];
                    saveGameConfigNvs();
                    markDirtyList(SCR_GAME_CHEATS);
                }
            }
            g_ui.rowsNeedCheck = true;
            break;
        }

        // ---- THEME -------------------------------------------------------------------------------
        case SCR_CAT_THEME:
            if      (idx == 0) pushScreen(SCR_TH_COLORS);
            else if (idx == 1) pushScreen(SCR_TH_TRANSITIONS);
            else if (idx == 2) pushScreen(SCR_TH_AUTODIM);
            else if (idx == 3) pushScreen(SCR_TH_REVERSE);
            else if (idx == 4) pushScreen(SCR_TH_SID);
            else if (idx == 5) pushScreen(SCR_TH_MAIN_GAUGES);
            else if (idx == 6) pushScreen(SCR_TH_GAUGE_TEST);
            else if (idx == 7) {
                g_ux.hideQscanScan = (g_ux.hideQscanScan != 0U) ? 0U : 1U;
                uxCommit();
                markDirtyList(SCR_CAT_THEME);
                showToast((g_ux.hideQscanScan != 0U) ? "HIDE QSCAN SCAN: ON" : "HIDE QSCAN SCAN: OFF", 1300UL);
            }
            break;

        case SCR_TH_MAIN_GAUGES:
            if (idx == 0) {
                g_mainGauges.showGauges = (g_mainGauges.showGauges != 0U) ? 0U : 1U;
                saveMainGaugesNvs();
                syncTouchModeForCurrentScreen();
                g_ui.rowsNeedCheck = true;
                markDirtyAll();
                showToast((g_mainGauges.showGauges != 0U) ? "MAIN GAUGES: ON" : "MAIN GAUGES: OFF", 1200UL);
            } else if (idx >= 1 && idx <= static_cast<int>(HOME_GAUGE_CARD_COUNT)) {
                const uint8_t slot = static_cast<uint8_t>(idx - 1);
                const uint8_t gid  = g_mainGauges.slotOrder[slot] % HOME_GAUGE_CARD_COUNT;
                g_mainGauges.enabledMask ^= static_cast<uint8_t>(1U << gid);
                (void)resolveActiveHomeGaugeId();
                saveMainGaugesNvs();
                commitSettingsNvsNow();
                syncTouchModeForCurrentScreen();
                g_ui.rowsNeedCheck = true;
                markDirtyAll();
                char msg[32];
                snprintf(msg, sizeof(msg), "%s: %s", homeGaugeName(gid),
                         ((g_mainGauges.enabledMask & (1U << gid)) != 0U) ? "ON" : "OFF");
                showToast(msg, 1100UL);
            } else if (idx == static_cast<int>(HOME_GAUGE_CARD_COUNT) + 1) {
                mainGaugesSetDefaults(g_mainGauges);
                g_ui.homeGaugeCard = 0U;
                saveMainGaugesNvs();
                commitSettingsNvsNow();
                syncTouchModeForCurrentScreen();
                g_ui.rowsNeedCheck = true;
                markDirtyAll();
                showToast("GAUGES RESET TO DEFAULT", 1400UL);
            }
            break;

        case SCR_TH_COLORS:
            if (idx >= 0 && idx < static_cast<int>(UI_NAMED_PRESET_COUNT)) {
                applyNamedPreset(static_cast<uint8_t>(idx));
            } else if (idx == 5) {
                g_ux.borderStyle = static_cast<uint8_t>((g_ux.borderStyle + 1U) % 3U);
                uxCommit();
                g_ui.themeSeq++;
                markDirtyAll();
                showToast(uxBorderName(g_ux.borderStyle), 1200UL);
            } else if (idx == 6) {
                g_ui.navSwipeMode = !g_ui.navSwipeMode;
                saveTouchThemeNvs(g_ui.navSwipeMode, g_ui.navTouchColorIdx);
                g_ui.rightNavHolding     = false;
                g_ui.rightNavClearFired  = false;
                g_ui.rightEdgeHolding    = false;
                g_ui.rightEdgeClearFired = false;
                g_ui.touchClearHeld      = false;
                g_ui.touchSelectHeld     = false;
                if (g_ui.navSwipeMode) {
                    g_ui.leftEdgeGlowUntilMs  = (nowMs + SWIPE_EDGE_GLOW_MS) | 1UL;
                    g_ui.rightEdgeGlowUntilMs = (nowMs + SWIPE_EDGE_GLOW_MS) | 1UL;
                    emitUiAudioTick(false);
                }
                syncTouchModeForCurrentScreen();
                g_ui.themeSeq++;
                markDirtyAll();
                showToast(g_ui.navSwipeMode ? "NAV: SWIPE" : "NAV: BUTTONS", 1400UL);
            } else if (idx == 7) {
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
            } else if (idx == 8) {
                pushScreen(SCR_EXTRA_THEME);
            }
            break;

        case SCR_TH_TRANSITIONS:
            if (idx == 0) {
                g_ux.transStyle = static_cast<uint8_t>((g_ux.transStyle + 1U) % ICM_TRANS_COUNT);
                uxCommit();
            } else if (idx == 1) {
                g_ux.sidTransMode = g_ux.sidTransMode ? ICM_SID_TRANS_OFF : ICM_SID_TRANS_FADE;
                uxCommit();
                sendSidAction(SID_ACT_SYNC_PREFS);
                showToast(g_ux.sidTransMode ? "SID TRANSITION: FADE" : "SID TRANSITION: OFF", 1300UL);
            } else if (idx == 2) {
                g_ux.comfortOn = g_ux.comfortOn ? 0U : 1U;
                uxCommit();
            } else if (idx == 3) {
                g_ux.comfortSpeed = static_cast<uint8_t>((g_ux.comfortSpeed + 1U) % 3U);
                uxCommit();
            } else if (idx == 4) {
                previewTransition();
            }
            break;

        case SCR_TH_AUTODIM:
            if (idx == 0) {
                g_ux.autoDimMode = static_cast<uint8_t>((g_ux.autoDimMode + 1U) % 3U);
                uxCommit();
            } else if (idx == 1 || idx == 2 || idx == 6) {
                uxStepper(SCR_TH_AUTODIM, idx, +5);
            } else if (idx == 3) {
                g_ux.nightPanelScr = static_cast<uint8_t>((g_ux.nightPanelScr + 1U) % 4U);
                uxCommit();
            } else if (idx == 4) {
                g_ux.nightWakeRule = static_cast<uint8_t>((g_ux.nightWakeRule + 1U) % 3U);
                uxCommit();
            } else if (idx == 5) {
                triggerDashSwitch(DASH_SW_NIGHT_PANEL, st);
            }
            break;

        case SCR_TH_REVERSE:
            if (idx == 0) {
                g_ux.reverseMode = static_cast<uint8_t>((g_ux.reverseMode + 1U) % 4U);
                uxCommit();
            } else if (idx == 1) {
                g_ux.reverseHold = static_cast<uint8_t>((g_ux.reverseHold + 1U) % 3U);
                uxCommit();
            } else if (idx == 2) {
                if (g_ux.reverseMode == 0U) {
                    showToast("SELECT A MODE FIRST");
                } else {
                    g_ui.reverseHoldUntilMs = (nowMs + 3000UL) | 1UL;   // live 3 s preview
                    markDirtyAll();
                }
            }
            break;

        case SCR_TH_SID: {
            const bool isCustom    = (g_ui.uiSidPage == SID_PAGE_CUSTOM);
            const int  warnLimIdx  = isCustom ? 2 : 1;
            const int  warnModeIdx = isCustom ? 3 : 2;
            const int  unitIdx     = isCustom ? 4 : 3;
            if (idx == 0) {
                const uint8_t nextPage  = nextSidDisplayCyclePage(g_ui.uiSidPage);
                g_ui.uiSidPage          = nextPage;
                g_ui.sidBtnFlashUntilMs = nowMs + 800UL;
                sendSidAction(SID_ACT_SET_PAGE, nextPage);
                commitSettingsNvsNow();
                g_ui.rowsNeedCheck = true;
                markDirtyAll();
                showToast(sidPageUiName(nextPage), 1100UL);
            } else if (isCustom && idx == 1) {
                pushScreen(SCR_TH_SID_CUSTOM);
            } else if (idx == warnLimIdx) {
                toggleSidSpeedWarnMaster();
            } else if (idx == warnModeIdx) {
                g_ux.sidWarnMode         = static_cast<uint8_t>((g_ux.sidWarnMode + 1U) % 4U);
                g_ui.sidSpeedWarnEnabled = (g_ux.sidWarnMode != 0U);
                uxCommit();
                g_ui.sidBtnFlashUntilMs  = nowMs + 600UL;
                sendSidSpeedWarnEnable(g_ui.sidSpeedWarnEnabled);
                sendSidAction(SID_ACT_SET_SPEED_WARN, uxSpeedLimitMph());
                commitSettingsNvsNow();
                g_ui.rowsNeedCheck = true;
                markDirtyList(SCR_TH_SID);
            } else if (idx == unitIdx) {
                if (g_ux.speedUnitKmh == 0U) {
                    const int rawK = static_cast<int>(lroundf(uxSpeedLimitMph() * 1.60934f));
                    g_ux.speedLimitKmh = static_cast<uint8_t>(constrain(((rawK + 2) / 5) * 5, 60, 220));
                    g_ux.speedUnitKmh  = 1U;
                } else {
                    const int rawM = static_cast<int>(lroundf(g_ux.speedLimitKmh / 1.60934f));
                    g_ui.sidSpeedWarnMph = static_cast<uint8_t>(constrain(((rawM + 2) / 5) * 5, 35, 140));
                    g_ux.speedUnitKmh    = 0U;
                }
                g_ui.sidSpeedWarnMph = uxSpeedLimitMph();
                g_ui.unitModeIdx     = (g_ux.speedUnitKmh != 0U) ? 0U : 2U;
                uxCommit();
                sendSidAction(SID_ACT_SET_SPEED_WARN, g_ui.sidSpeedWarnMph);
                sendSidAction(SID_ACT_SYNC_PREFS);
                commitSettingsNvsNow();
                g_ui.rowsNeedCheck = true;
                markDirtyBody();
            }
            break;
        }

        case SCR_TH_SID_CUSTOM: {
            CustomSidConfig csid{};
            customSidGetConfig(csid);
            if (idx == 0) {
                csid.labeledFormat = (csid.labeledFormat != 0U) ? 0U : 1U;
                customSidSetConfig(csid, true);
                g_ui.rowsNeedCheck = true;
                markDirtyBody();
                showToast((csid.labeledFormat != 0U) ? "FORMAT: LABELED" : "FORMAT: COMPACT", 1000UL);
            } else if (idx >= 1 && idx <= static_cast<int>(CSID_SLOT_COUNT)) {
                const uint8_t s = static_cast<uint8_t>(idx - 1);
                csid.slots[s] = static_cast<uint8_t>((csid.slots[s] + 1U) % CSID_TOK_COUNT);
                customSidSetConfig(csid, true);
                g_ui.rowsNeedCheck = true;
                markDirtyBody();
            } else if (idx == 7) {
                s_csidTagCursor = static_cast<uint8_t>((s_csidTagCursor + 1U) % CSID_TAG_MAX_LEN);
                g_ui.rowsNeedCheck = true;
                markDirtyBody();
            } else if (idx == 8) {
                stepCustomSidTagChar(+1);
                g_ui.rowsNeedCheck = true;
                markDirtyBody();
            } else if (idx == 9) {
                customSidSetDefaults(csid);
                s_csidTagCursor = 0U;
                customSidSetConfig(csid, true);
                g_ui.rowsNeedCheck = true;
                markDirtyBody();
                showToast("CUSTOM SID RESET", 1200UL);
            }
            break;
        }

        case SCR_TH_GAUGE_TEST:
            if (st.speedKph10 > 0U && idx <= 3) {
                showToast("STOP VEHICLE FIRST");
            } else if (idx == 0) {
                g_ui.gaugeSingleSweep = true;
                if (!isGaugeTestMode()) (void)toggleGaugeTestMode();
                showToast("SINGLE SWEEP");
            } else if (idx == 1) {
                if (isGaugeTestMode() && !g_ui.gaugeSingleSweep) {
                    (void)toggleGaugeTestMode();
                    showToast("DEMO STOPPED");
                } else {
                    g_ui.gaugeSingleSweep = false;
                    if (!isGaugeTestMode()) (void)toggleGaugeTestMode();
                    showToast("CONTINUOUS DEMO");
                }
            } else if (idx == 2) {
                g_ui.lcdTestStep = 1U;
                syncTouchModeForCurrentScreen();
                markDirtyAll();
            } else if (idx == 3) {
                g_ui.sidTestUntilMs = (nowMs + 7000UL) | 1UL;
                g_ui.sidTestNextMs  = nowMs;
                g_ui.sidTestPage    = 0U;
                showToast("SID TEST RUNNING", 1500UL);
            }
            break;

        // ---- SYSTEM ------------------------------------------------------------------------------
        case SCR_CAT_SYSTEM: {
            SystemMenuRowId ids[10]{};
            const int cnt = buildSystemMenuRowIds(ids, 10);
            if (idx >= 0 && idx < cnt) {
                switch (ids[idx]) {
                    case SYS_ROW_BUS_MODE:
                        pushScreen(SCR_SYS_BUS_MODE);
                        break;
                    case SYS_ROW_TEMP_UNITS:
                        toggleGlobalTempUnit();
                        break;
                    case SYS_ROW_ERR_TOAST:
                        pushScreen(SCR_SYS_ERR_TOAST);
                        break;
                    case SYS_ROW_OVERTEMP:
                        pushScreen(SCR_SYS_OVERTEMP);
                        break;
                    case SYS_ROW_HW_STATUS:
                        pushScreen(SCR_SYS_HW_STATUS);
                        break;
                    case SYS_ROW_S3_USB_UPD:
                        requestLaunch(UI_ACT_S3_USB_DL, st);
                        break;
                    case SYS_ROW_S3_SD_UPD:
                        requestLaunch(UI_ACT_S3_SD_UPDATE, st);
                        break;
                }
            }
            break;
        }

        case SCR_SYS_ACC_START: {
            AccAutoConfig acc{};
            AccLiveStatusSnapshot accSnap{};
            accAutoGetConfig(acc);
            accAutoGetLiveStatus(accSnap);
            if (idx == 0) {
                acc.masterEnable = (acc.masterEnable != 0U) ? 0U : 1U;
                accAutoSetConfig(acc, true);
                showToast((acc.masterEnable != 0U) ? "ACC AUTO START: ON" : "ACC AUTO START: OFF", 1200UL);
                markDirtyBody();
            } else if (idx == 1) {
                acc.zoneSyncBoth = (acc.zoneSyncBoth != 0U) ? 0U : 1U;
                if (acc.zoneSyncBoth != 0U) acc.passengerTemp = acc.driverTemp;
                accAutoSetConfig(acc, true);
                showToast((acc.zoneSyncBoth != 0U) ? "ZONE: SYNC BOTH" : "ZONE: DUAL SPLIT", 1100UL);
                markDirtyList(SCR_SYS_ACC_START);
            } else if (isAccStartStepperRow(idx)) {
                stepAccStartRow(idx, +1);
            } else if (idx == 6) {
                acc.acMode = static_cast<uint8_t>((acc.acMode + 1U) % ACC_AC_COUNT);
                accAutoSetConfig(acc, true);
                markDirtyList(SCR_SYS_ACC_START);
            } else if (idx == 7) {
                acc.recircMode = static_cast<uint8_t>((acc.recircMode + 1U) % ACC_REC_COUNT);
                accAutoSetConfig(acc, true);
                markDirtyList(SCR_SYS_ACC_START);
            } else if (idx == 10) {
                acc.warmupEnable = (acc.warmupEnable != 0U) ? 0U : 1U;
                accAutoSetConfig(acc, true);
                showToast((acc.warmupEnable != 0U) ? "COOLANT WARMUP: ON" : "COOLANT WARMUP: OFF", 1200UL);
                markDirtyBody();
            } else if (idx == 14) {
                acc.coldDefrostAssist = (acc.coldDefrostAssist != 0U) ? 0U : 1U;
                accAutoSetConfig(acc, true);
                showToast((acc.coldDefrostAssist != 0U)
                              ? ((g_ux.tempUnitF != 0U) ? "COLD DEFROST <=38F" : "COLD DEFROST <=3C")
                              : "COLD DEFROST OFF",
                          1200UL);
                markDirtyList(SCR_SYS_ACC_START);
            } else if (idx == 15) {
                const bool busBusy = accSnap.busBlocked || isFlashSafeActive() ||
                                     flasherBusSessionActive() || saabDiagBusSessionActive() ||
                                     (st.ptMode != PT_OFF) ||
                                     ((st.powerFlags & ICM_PWR_FLG_COMM_MUTED_28) != 0U);
                if (busBusy) {
                    showToast("BUS BUSY (DIAG / FLASH)", 1800UL);
                } else {
                    accAutoRequestTestApply();
                    showToast("ACC PRESET APPLYING...", 1500UL);
                    markDirtyBody();
                }
            }
            g_ui.rowsNeedCheck = true;
            break;
        }

        case SCR_SYS_BUS_MODE: {
            BusModeRowId ids[8]{};
            const int cnt = buildBusModeRowIds(ids, 8);
            if (idx >= 0 && idx < cnt) {
                switch (ids[idx]) {
                    case BM_ROW_BUS_MODE:
                        applyDebugMode((g_ui.debugMode == ICM_DBG_ON_PASSIVE) ? ICM_DBG_OFF : ICM_DBG_ON_PASSIVE);
                        markDirtyList(SCR_SYS_BUS_MODE);
                        break;
                    case BM_ROW_FAKE_ICM:
                        applyDebugMode((g_ui.debugMode == ICM_DBG_ON_FAKE) ? ICM_DBG_OFF : ICM_DBG_ON_FAKE);
                        markDirtyList(SCR_SYS_BUS_MODE);
                        break;
                    case BM_ROW_ICM2_OBUS:
                        pushScreen(SCR_EXTRA_ICM2_OBUS);
                        break;
                    case BM_ROW_ESP_BTN:
                        g_ux.espBtnPassive = g_ux.espBtnPassive ? 0U : 1U;
                        g_ui.busTxFlags    = composeBusTxFlagsForMode(g_ui.busTxFlags);
                        uxCommit();
                        sendSpecialCfg();
                        showToast(g_ux.espBtnPassive ? "ESP / TRACTION BTN: ON" : "ESP / TRACTION BTN: OFF", 1300UL);
                        markDirtyList(SCR_SYS_BUS_MODE);
                        break;
                    case BM_ROW_BLINKERS: {
                        g_ux.blinkersMaster = g_ux.blinkersMaster ? 0U : 1U;
                        if (g_ux.blinkersMaster != 0U) {
                            constexpr uint8_t kAnyExtra = ICM_SPEC_EXTRA_FRONT_FOG | ICM_SPEC_EXTRA_REAR_FOG |
                                                          ICM_SPEC_EXTRA_REAR_BRAKE | ICM_SPEC_EXTRA_REAR_REVERSE |
                                                          ICM_SPEC_CHMSL_3BLINK;
                            if (g_ux.blinkCount == 0U && (g_ui.specialFlags & kAnyExtra) == 0U) {
                                g_ux.blinkCount = 3U; // 3-blink comfort ready out of the box when enabled
                            }
                        }
                        g_ui.busTxFlags = composeBusTxFlagsForMode(g_ui.busTxFlags);
                        uxCommit();
                        sendSpecialCfg();
                        showToast(g_ux.blinkersMaster ? "BLINKERS: ON" : "BLINKERS: OFF", 1300UL);
                        markDirtyList(SCR_SYS_BUS_MODE);
                        break;
                    }
                    case BM_ROW_OPEN_BLINKERS:
                        pushScreen(SCR_BLINKERS_APP);
                        break;
                    case BM_ROW_PUSH_START:
                        g_ui.specialFlags ^= ICM_SPEC_PUSH_START;
                        if ((g_ui.specialFlags & ICM_SPEC_PUSH_START) == 0U) {
                            stopLaunchCrank(nowMs, false);
                            if (g_ui.dashStartTouchDown || g_ui.dashStartCommitted) stopDashStartCrank();
                            g_ui.launchOverlayActive = false;
                            syncTouchModeForCurrentScreen();
                        }
                        sendSpecialCfg();
                        commitSettingsNvsNow();
                        showToast((g_ui.specialFlags & ICM_SPEC_PUSH_START) ? "PUSH START: ON" : "PUSH START: OFF", 1300UL);
                        markDirtyList(SCR_SYS_BUS_MODE);
                        break;
                }
            }
            break;
        }

        case SCR_SYS_ERR_TOAST:
            if (idx == 0) {
                g_ux.errFilter = static_cast<uint8_t>((g_ux.errFilter + 1U) % 3U);
            } else if (idx == 1) {
                g_ux.errSrcMask ^= UX_ERR_SRC_CAN;
            } else if (idx == 2) {
                g_ux.errSrcMask ^= UX_ERR_SRC_THERMAL;
            } else if (idx == 3) {
                g_ux.errSrcMask ^= UX_ERR_SRC_STORAGE;
            } else if (idx == 4) {
                g_ux.errDurIdx = static_cast<uint8_t>((g_ux.errDurIdx + 1U) % 3U);
            } else if (idx == 5) {
                pushScreen(SCR_ERR_LOG);
                break;
            }
            uxCommit();
            break;

        case SCR_SYS_OVERTEMP:
            if (idx == 0) {
                g_engAlert.coolantOn = g_engAlert.coolantOn ? 0U : 1U;
                saveEngineAlertsNvs();
            } else if (idx == 1 || idx == 5) {
                stepEngineAlertRow(idx, +1);
            } else if (idx == 2) {
                g_engAlert.lowCoolantLvlOn = g_engAlert.lowCoolantLvlOn ? 0U : 1U;
                saveEngineAlertsNvs();
            } else if (idx == 3) {
                g_engAlert.lowOilPressOn = g_engAlert.lowOilPressOn ? 0U : 1U;
                saveEngineAlertsNvs();
            } else if (idx == 4) {
                g_engAlert.atfOn = g_engAlert.atfOn ? 0U : 1U;
                saveEngineAlertsNvs();
            } else if (idx == 6) {
                g_engAlert.alertOutputs = static_cast<uint8_t>((g_engAlert.alertOutputs + 1U) % 3U);
                saveEngineAlertsNvs();
            } else if (idx == 7) {
                g_ux.otMode = static_cast<uint8_t>((g_ux.otMode + 1U) % 3U);
                uxCommit();
            } else if (idx == 8) {
                triggerTestWarningPopup();
            }
            markDirtyList(SCR_SYS_OVERTEMP);
            break;

        case SCR_SYS_HW_STATUS:
            icmS3RequestBusDiagPoll();
            showToast("BUS DIAG REFRESH", 900UL);
            break;

        case SCR_SYS_VEHICLE:
            if      (idx == 0) pushScreen(SCR_SET_SYSTEM);
            else if (idx == 1) pushScreen(SCR_SET_DATETIME, &st);
            else if (idx == 2) pushScreen(SCR_SET_SOUND);
            else if (idx == 3) pushScreen(SCR_SET_CLIMATE);
            else if (idx == 4) pushScreen(SCR_SET_ALARM);
            else if (idx == 5) pushScreen(SCR_SET_RAIN);
            else if (idx == 6) pushScreen(SCR_WIN_CTRL);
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
                    showToast("VIRGINIZED");
                }
                g_ui.rowsNeedCheck = true;
            } else if (idx == 6) {
                pushScreen(SCR_OBUS_INFO);
            }
            break;

        case SCR_SPECIAL_EXTRA_BLINK: {   // SYSTEM > Bus Mode > Blink Extras
            static const uint8_t kBlinkBits[5] = {
                ICM_SPEC_EXTRA_FRONT_FOG, ICM_SPEC_EXTRA_REAR_FOG, ICM_SPEC_CHMSL_3BLINK,
                ICM_SPEC_EXTRA_REAR_BRAKE, ICM_SPEC_EXTRA_REAR_REVERSE
            };
            static const char* const kBlinkNames[5] = {
                "TURN FOG FRONT", "TURN FOG REAR", "HIGH MID 3BLINK", "EXTRA BRAKE", "EXTRA REVERSE"
            };
            if (idx >= 0 && idx < 5) {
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

        case SCR_FLASHER_SETTINGS:
            if      (idx == 0) g_ux.flEnforcePart = g_ux.flEnforcePart ? 0U : 1U;
            else if (idx == 1) g_ux.flDryRun      = g_ux.flDryRun ? 0U : 1U;
            else if (idx == 2) g_ux.flSaveLog     = g_ux.flSaveLog ? 0U : 1U;
            else if (idx == 3) g_ux.flMinBattIdx  = static_cast<uint8_t>((g_ux.flMinBattIdx + 1U) % 4U);
            saveUxSettingsNvs();
            g_ui.rowsNeedCheck = true;
            break;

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

        case SCR_QSCAN_DTC: {
            const size_t dtcCnt = dtcStoreCount();
            if (dtcCnt == 0U) {
                sendDiagCmd(ICM_DIAG_SCAN_ALL, 0x03U, 0x1AU);
                showToast("SCANNING 18 ECUs");
            } else if (dtcCnt > 1U) {
                f.selectedIdx = (f.selectedIdx + 1) % static_cast<int>(dtcCnt);
                g_displayHw.armPageTransition(-1, QSCAN_LIST_TOP + 25, UI_BODY_BOT, g_ux.transStyle, g_ui.pal.primary);
                markDirtyYRange(UI_CONTENT_TOP, ICM_LCD_HEIGHT);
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
                s_ptLastMode    = st.ptMode;
                s_ptSessionView = true;
                sendPassthroughMode(PT_OFF);
                syncTouchModeForCurrentScreen();
                showToast("PASSTHROUGH STOPPED");
            } else {
                const UsbPassthroughMode m = (s_ptSessionView && s_ptLastMode != PT_OFF) ? s_ptLastMode : PT_PBUS;
                s_ptLastMode    = m;
                s_ptSessionView = true;
                sendPassthroughMode(m);
                syncTouchModeForCurrentScreen();
                showToast("PASSTHROUGH STARTED");
            }
            markDirtyAll();
            break;

        case SCR_USB_SD_DRIVE:
            usbSdToggleEnableEject(nowMs);
            break;

        case SCR_SAAB_DIAG_HOME:
        case SCR_SAAB_DIAG_MODULE:
        case SCR_SAAB_DIAG_DTCS:
        case SCR_SAAB_DIAG_PIDS:
        case SCR_SAAB_DIAG_ACTUATORS:
        case SCR_SAAB_DIAG_CFG3B:
        case SCR_SAAB_DIAG_CFG3B_EDIT:
            saabDiagUiActivateSelected(f.screen, st);
            break;

        case SCR_TCM_MOD_MAIN:
            tcmModUiNextTab();
            break;

        default:
            break;
    }
    g_ui.rowsNeedCheck = true;
}

const char* screenTitle(ScreenId scr) {
    switch (scr) {
        case SCR_HOME:                return "MAIN";
        case SCR_TRIP:                return "TRIP COMPUTER";
        case SCR_OBUS_INFO:           return "O-BUS STATUS";
        case SCR_VEHICLE:             return "VEHICLE STATUS";
        case SCR_DASH_CTRL:           return "DASH CONTROLS";
        case SCR_SETTINGS:            return "";
        case SCR_CAT_APPS:            return "APPS";
        case SCR_CAT_GAMES:           return "GAMES";
        case SCR_CAT_THEME:           return "THEME";
        case SCR_CAT_SYSTEM:          return "SYSTEM";
        case SCR_APP_USB_CAN:         return "USB & CAN TOOLS";
        case SCR_TH_COLORS:           return "COLORS & PALETTE";
        case SCR_TH_TRANSITIONS:      return "TRANSITIONS";
        case SCR_TH_AUTODIM:          return "AUTO-DIM & NIGHT";
        case SCR_TH_REVERSE:          return "REVERSE SCREEN";
        case SCR_TH_SID:              return "SID & SPEED WARN";
        case SCR_TH_SID_CUSTOM:       return "CUSTOM SID";
        case SCR_TH_MAIN_GAUGES:      return "MAIN GAUGES";
        case SCR_TH_GAUGE_TEST:       return "GAUGE TEST";
        case SCR_SYS_BUS_MODE:        return "BUS MODE";
        case SCR_SYS_ACC_START:       return "ACC START";
        case SCR_SYS_ERR_TOAST:       return "ERR TOAST ALERTS";
        case SCR_SYS_OVERTEMP:        return "ENGINE & TEMP ALERTS";
        case SCR_SYS_HW_STATUS:       return "HW & BUS STATUS";
        case SCR_SYS_VEHICLE:         return "VEHICLE SETTINGS";
        case SCR_SET_SYSTEM:          return "PREFERENCES";
        case SCR_SET_DATETIME:        return "DATE & TIME";
        case SCR_SET_SOUND:           return "SOUND & SIGNALS";
        case SCR_SET_CLIMATE:         return "CLIMATE";
        case SCR_SET_ALARM:           return "THEFT ALARM";
        case SCR_SET_RAIN:            return "RAIN SENSOR";
        case SCR_WIN_CTRL:            return "WINDOWS";
        case SCR_EXTRA_ICM2_OBUS:     return "ICM2 & O-BUS";
        case SCR_EXTRA_THEME:         return "CUSTOM COLOR";
        case SCR_SPECIAL_EXTRA_BLINK: return "BLINK EXTRAS";
        case SCR_BLINKERS_APP:        return "BLINKERS";
        case SCR_QSCAN_DTC:           return "DTC SCANNER";
        case SCR_SPECIAL_LOGGING:     return "CAN LOGGER";
        case SCR_SPECIAL_PASSTHROUGH: return "USB PASSTHROUGH";
        case SCR_SYS_INFO:            return "SYSTEM INFO";
        case SCR_ERR_LOG:             return "ERROR LOG";
        case SCR_FLASHER_SETTINGS:    return "SETTINGS";
        case SCR_FLASHER_BROWSER:
        case SCR_FLASHER_DETAIL:
        case SCR_FLASHER_PROGRESS:    return flasherUiTitle(scr);
        case SCR_USB_SD_DRIVE:        return "USB SD DRIVE";
        case SCR_SECURITY_ACCESS:     return "SECURITY ACCESS";
        case SCR_SECURITY_RESTORE:    return "BACKUPS";
        case SCR_CAN_LOGGER_FILTER:   return "CAN ID FILTER";
        case SCR_GAME_DETAIL:
            return (s_activeGameId == GAME_ID_CUBEBOY) ? "CUBEBOY GBC"
                 : (s_activeGameId == GAME_ID_DOOM)    ? "DOOM" : "TOMB RAIDER";
        case SCR_GAME_ROM_PICK:       return "SELECT ROM";
        case SCR_GAME_SAVES:          return "SAVES & BACKUPS";
        case SCR_GAME_CHEATS:         return (s_activeGameId == GAME_ID_CUBEBOY) ? "GAMESHARK" : "CHEATS";
        case SCR_SAAB_DIAG_HOME:
        case SCR_SAAB_DIAG_MODULE:
        case SCR_SAAB_DIAG_DTCS:
        case SCR_SAAB_DIAG_PIDS:
        case SCR_SAAB_DIAG_ACTUATORS:
        case SCR_SAAB_DIAG_CFG3B:
        case SCR_SAAB_DIAG_CFG3B_EDIT:
            return saabDiagUiTitle(scr);
        case SCR_TCM_MOD_MAIN:
            return tcmModUiTitle(scr);
        default:                      return "";
    }
}

void drawOemSculptedButton(StripCanvas& c, int x, int y, int w, int h, int r,
                           uint32_t faceCol, uint32_t borderCol, bool pressed, bool activeGlow) {
    c.fillRoundRect(x + 1, y + 2, w - 2, h - 1, r, COL_OEM_BOT_BEV);
    c.fillRoundRect(x, y, w, h - 1, r, pressed && !activeGlow ? COL_OEM_PRESS : faceCol);
    const int inset = (r > 2) ? r : 2;
    if (w > inset * 2) {
        c.drawFastHLine(x + inset, y + 1, w - inset * 2,
                        activeGlow ? g_ui.pal.bright : (pressed ? COL_OEM_BOT_BEV : COL_OEM_TOP_BEV));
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
    if (vehicleAlertModalActive() || (st.ptMode != PT_OFF)) return;

    ErrUiState errSt{};
    char errToastTxt[56] = "";
    getErrorUiState(nowMs, errSt, errToastTxt, sizeof(errToastTxt));
    if (!errSt.toastActive) return;

    const int toastY = UI_ERR_TOAST_Y;
    const int toastH = UI_ERR_TOAST_H;
    if (!c.intersectsY(toastY, toastH)) return;

    c.setTextSize(1.0f, 1.0f);
    const uint32_t bdCol = errSt.badgeRed ? COL_RED : COL_AMBER;
    const uint32_t bgCol = errSt.badgeRed ? 0x3C0B0BUL : 0x3D2605UL;
    c.fillRoundRect(4, toastY + 1, ICM_LCD_WIDTH - 8, toastH - 2, 5, bgCol);
    c.drawRoundRect(4, toastY + 1, ICM_LCD_WIDTH - 8, toastH - 2, 5, bdCol);
    const lgfx::IFont* tf = (c.textWidth(errToastTxt, &g_font24) <= (ICM_LCD_WIDTH - 48))
                                ? static_cast<const lgfx::IFont*>(&g_font24)
                                : static_cast<const lgfx::IFont*>(&fonts::Font2);
    c.setClipRect(10, toastY + 1, ICM_LCD_WIDTH - 40, toastH - 2);
    c.setTextDatum(ML_DATUM);
    c.setTextColor(COL_WHITE);
    c.drawString(errToastTxt, 12, toastY + toastH / 2, tf);
    c.clearClipRect();
    c.setTextDatum(MR_DATUM);
    c.setTextColor(bdCol);
    c.drawString("X", ICM_LCD_WIDTH - 12, toastY + toastH / 2, &g_font24);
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
    const bool useF   = (g_ux.tempUnitF != 0U);
    const int  cltF   = valid ? cToF(st.coolantC) : 0;
    const int  dispV  = valid ? (useF ? cltF : static_cast<int>(st.coolantC)) : 0;
    const int  warnC  = static_cast<int>(lroundf((static_cast<float>(COOLANT_WARN_F) - 32.0f) * (5.0f / 9.0f)));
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

    char subC[36];
    if (valid) {
        if (useF) snprintf(subC, sizeof(subC), "%d C  |  WARN %dF", static_cast<int>(st.coolantC), COOLANT_WARN_F);
        else      snprintf(subC, sizeof(subC), "%d F  |  WARN %dC", cltF, warnC);
    } else {
        if (useF) snprintf(subC, sizeof(subC), "WARN %d F", COOLANT_WARN_F);
        else      snprintf(subC, sizeof(subC), "WARN %d C", warnC);
    }
    c.setTextColor(p.bright);
    c.drawString(subC, x + 12, y + 39, &fonts::Font2);

    char fBuf[16];
    if (valid) snprintf(fBuf, sizeof(fBuf), "%d", dispV);
    else       snprintf(fBuf, sizeof(fBuf), "--");
    c.setTextDatum(MR_DATUM);
    c.setTextColor(col);
    c.drawString(fBuf, x + w - 38, y + 30, &g_font46);
    c.setTextColor(p.dim);
    c.drawString(useF ? "\xC2\xB0" "F" : "\xC2\xB0" "C", x + w - 10, y + 35, &g_font24);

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

    const bool useTempF = (g_ux.tempUnitF != 0U);
    const bool cltOk    = st.coolantC > -60;
    const int  cltVal   = cltOk ? (useTempF ? cToF(st.coolantC) : st.coolantC) : 0;
    if (cltOk) snprintf(vStr, sizeof(vStr), "%d%c", cltVal, useTempF ? 'F' : 'C');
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
        const int iatDisp = useTempF ? cToF(st.iatC) : st.iatC;
        const int iatF    = cToF(st.iatC);
        snprintf(vStr, sizeof(vStr), "%d%c", iatDisp, useTempF ? 'F' : 'C');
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

    const bool gaugesVis = isHomeGaugesVisible();
    if (gaugesVis && c.intersectsY(HOME_GAUGE_Y, HOME_GAUGE_H)) {
        const int gx = 8;
        const int gw = ICM_LCD_WIDTH - 16;
        switch (resolveActiveHomeGaugeId()) {
            case 0U: drawGaugeCardBoost(c, st, gx, HOME_GAUGE_Y, gw, HOME_GAUGE_H);   break;
            case 1U: drawGaugeCardRpm(c, st, gx, HOME_GAUGE_Y, gw, HOME_GAUGE_H);     break;
            case 2U: drawGaugeCardVoltage(c, st, gx, HOME_GAUGE_Y, gw, HOME_GAUGE_H); break;
            case 3U: drawGaugeCardCoolant(c, st, gx, HOME_GAUGE_Y, gw, HOME_GAUGE_H); break;
            case 4U: drawGaugeCardFuel(c, st, gx, HOME_GAUGE_Y, gw, HOME_GAUGE_H);    break;
            case 5U: drawGaugeCardCel(c, st, gx, HOME_GAUGE_Y, gw, HOME_GAUGE_H);     break;
            default: drawGaugeCardTrionic(c, st, gx, HOME_GAUGE_Y, gw, HOME_GAUGE_H); break;
        }
    }

    const int menuTopY = effectiveHomeListY();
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
        c.fillRoundRect(cx, yTop, cardW, cardH, 6, uiBlendRgb(0x10151BUL, p.panel, 96U));
        c.drawRoundRect(cx, yTop, cardW, cardH, 6, uiFrameBorderCol(p, g_ux.borderStyle, false));

        c.setTextDatum(MC_DATUM);
        c.setTextColor(uiSubtleTextCol(p));
        c.drawString(kCols[col], cx + cardW / 2, yTop + 9, &fonts::Font0);

        uiDrawSaabCaretBtn(c, cx + 6, yTop + plusY, cardW - 12, plusH, -1, 0, true, false, false, p, 5);

        c.fillRoundRect(cx + 4, yTop + valY, cardW - 8, valH, 4, uiRecessedWellCol(p));
        c.drawRoundRect(cx + 4, yTop + valY, cardW - 8, valH, 4, p.dim);
        c.setTextDatum(MC_DATUM);
        c.setTextColor(p.bright);
        const lgfx::IFont* vf = (c.textWidth(valTxt[col], &g_font30) <= (cardW - 14))
                                    ? static_cast<const lgfx::IFont*>(&g_font30)
                                    : static_cast<const lgfx::IFont*>(&g_font24);
        c.drawString(valTxt[col], cx + cardW / 2, yTop + valY + valH / 2, vf);

        uiDrawSaabCaretBtn(c, cx + 6, yTop + minY, cardW - 12, minH, +1, 0, true, false, false, p, 5);
    }

    const int by = dtActionY();
    const int bh = 36;
    uiDrawIcmActionBtn(c, 12, by, 196, bh, g_ui.clock24h ? "FORMAT: 24H" : "FORMAT: 12H", nullptr,
                       UI_ACT_STYLE_NEUTRAL, false, p, &g_font24, &fonts::Font0, 6);
    uiDrawIcmActionBtn(c, 220, by, 248, bh, "SAVE TO RTC & BCM", nullptr,
                       UI_ACT_STYLE_PRIMARY, true, p, &g_font24, &fonts::Font0, 6);
}

// Unified submenu header (every screen except SCR_HOME / Main Menu, which is never touched):
// panel bar + bottom rule + top-left sculpted "< BACK" touch button + left-aligned font24 title.
constexpr int HDR_BACK_X = 4;
constexpr int HDR_BACK_W = 74;
constexpr int HDR_TITLE_X = HDR_BACK_X + HDR_BACK_W + 10; // 88

int subHeaderTopY(ScreenId scr, const VehicleStateSnapshot& st) {
    (void)scr;
    (void)st;
    return UI_CONTENT_TOP; // Strictly >= UI_TOP (15 px hardware bezel margin)
}

bool hitSubHeaderBack(ScreenId scr, const VehicleStateSnapshot& st, int16_t x, int16_t y) {
    if (scr == SCR_HOME || isHeaderlessShellScreen(scr)) return false;
    const int subY = subHeaderTopY(scr, st);
    const int subH = subHeaderHeight(scr);
    return x <= (HDR_BACK_X + HDR_BACK_W + 8) && y >= subY && y <= (subY + subH + 6);
}

// Shared chrome (defined with the modal / hub helpers further below)
uint32_t uiBorderColor();
void     uiDrawFrame(StripCanvas& c, int x, int y, int w, int h, int r);
void     drawLinkBadge(StripCanvas& c, int x, int y, int w, int h, bool isPbus, uint8_t state);

// Standalone shell header geometry (identical for SD FLASHER and SAAB DIAG)
constexpr int HDR_BADGE_W   = 74;
constexpr int HDR_BADGE_I_X = ICM_LCD_WIDTH - 6 - HDR_BADGE_W;              // 400
constexpr int HDR_BADGE_P_X = HDR_BADGE_I_X - 4 - HDR_BADGE_W;              // 322
constexpr int HDR_SET_W     = 84;
constexpr int HDR_SET_X     = HDR_BADGE_P_X - 6 - HDR_SET_W;                // 232

bool shellRootExit(ScreenId scr) {
    (void)scr;
    return (g_ui.shellApp != UI_SHELL_NONE) && (g_ui.depth <= 1U);
}

bool headerHasSettingsBtn(ScreenId scr) {
    return (g_ui.shellApp == UI_SHELL_FLASHER) && (scr == SCR_FLASHER_BROWSER || scr == SCR_FLASHER_DETAIL);
}

bool headerHasLinkBadges(ScreenId scr) {
    return (g_ui.shellApp != UI_SHELL_NONE) ||
           scr == SCR_SYS_HW_STATUS ||
           scr == SCR_SYS_BUS_MODE ||
           scr == SCR_EXTRA_ICM2_OBUS;
}

bool hitSubHeaderSettings(ScreenId scr, const VehicleStateSnapshot& st, int16_t x, int16_t y) {
    if (!headerHasSettingsBtn(scr) || isHeaderlessShellScreen(scr)) return false;
    const int subY = subHeaderTopY(scr, st);
    const int subH = subHeaderHeight(scr);
    return x >= (HDR_SET_X - 4) && x <= (HDR_SET_X + HDR_SET_W + 2) && y >= subY && y <= (subY + subH + 6);
}

void drawSubHeader(StripCanvas& c, ScreenId scr, const VehicleStateSnapshot& st) {
    const UiThemePalette& p = g_ui.pal;
    const int subY = subHeaderTopY(scr, st);
    const int subH = subHeaderHeight(scr);
    if (!c.intersectsY(subY, subH)) return;
    c.setTextSize(1.0f, 1.0f);

    const bool isExit     = shellRootExit(scr);
    const bool backLocked = flasherUiBackLocked(scr) || tcmModUiBackLocked(scr);
    const int  pillY      = subY + (subH - 21) / 2;

    // Title right boundary so text never collides with right-hand bus / mode pills
    int titleRight = ICM_LCD_WIDTH - 8;
    if (headerHasSettingsBtn(scr))                        titleRight = HDR_SET_X - 6;
    else if (headerHasLinkBadges(scr))                    titleRight = HDR_BADGE_P_X - 6;
    else if (scr == SCR_EXTRA_THEME)                      titleRight = ICM_LCD_WIDTH - 160;
    else if (scr == SCR_DASH_CTRL || scr == SCR_WIN_CTRL) titleRight = ICM_LCD_WIDTH - 162;
    else if (scr == SCR_QSCAN_DTC ||
             scr == SCR_SPECIAL_LOGGING ||
             scr == SCR_CAN_LOGGER_FILTER ||
             scr == SCR_SPECIAL_PASSTHROUGH ||
             scr == SCR_USB_SD_DRIVE ||
             scr == SCR_SECURITY_ACCESS ||
             scr == SCR_SECURITY_RESTORE ||
             scr == SCR_TH_SID_CUSTOM ||
             scr == SCR_SYS_ACC_START)                    titleRight = ICM_LCD_WIDTH - 102;

    uiDrawIcmHeaderBar(c, subY, subH, ICM_LCD_WIDTH,
                       HDR_BACK_X, HDR_BACK_W,
                       isExit ? "EXIT" : "< BACK", isExit,
                       HDR_TITLE_X, titleRight, screenTitle(scr),
                       p, g_ux.borderStyle, &g_font24);

    if (backLocked) {
        // Dim the < BACK pill while flash erase / write is locked
        uiDrawIcmPillBadge(c, HDR_BACK_X, subY + 2, HDR_BACK_W, subH - 5,
                           "< BACK", uiRecessedWellCol(p), p.dim, p.dim, &fonts::Font2, 5);
    }

    if (headerHasLinkBadges(scr)) {
        // Honest desk / car link states (LIVE / NO BUS / QUIET|SLEEP / NO ACK / ERR / NO C6)
        drawLinkBadge(c, HDR_BADGE_P_X, pillY, HDR_BADGE_W, 21, true, icmS3BusLinkState(ICM_BUS_PBUS));
        drawLinkBadge(c, HDR_BADGE_I_X, pillY, HDR_BADGE_W, 21, false, icmS3BusLinkState(ICM_BUS_IBUS));
        if (headerHasSettingsBtn(scr)) {
            const bool locked = flasherEngine().isRunning();
            uiDrawIcmActionBtn(c, HDR_SET_X, subY + 2, HDR_SET_W, subH - 5,
                               "SETTINGS", nullptr,
                               locked ? UI_ACT_STYLE_DISABLED : UI_ACT_STYLE_NEUTRAL, false,
                               p, &fonts::Font2, &fonts::Font0, 5);
        }
    } else if (scr == SCR_EXTRA_THEME) {
        const bool unsaved = !themesEqual(g_ui.liveTheme, g_ui.savedTheme);
        char hexBuf[20];
        snprintf(hexBuf, sizeof(hexBuf), "#%06lX", static_cast<unsigned long>(p.primary));
        c.setTextDatum(MR_DATUM);
        c.setTextColor(p.bright);
        c.drawString(hexBuf, ICM_LCD_WIDTH - 84, subY + subH / 2, &fonts::Font2);

        uiDrawIcmPillBadge(c, ICM_LCD_WIDTH - 78, pillY, 70, 21,
                           unsaved ? "UNSAVED" : "SAVED",
                           unsaved ? COL_AMBER : p.card,
                           unsaved ? COL_AMBER : p.line,
                           unsaved ? COL_BLACK : p.primary,
                           &fonts::Font2, 4);
    } else if (scr == SCR_DASH_CTRL || scr == SCR_WIN_CTRL) {
        const bool hlOn = (st.statusBits & ICM_TEL_HEADLIGHTS_ON) != 0U;
        drawLinkBadge(c, ICM_LCD_WIDTH - 156, pillY, 82, 21, false, icmS3BusLinkState(ICM_BUS_IBUS));
        uiDrawIcmPillBadge(c, ICM_LCD_WIDTH - 68, pillY, 60, 21,
                           hlOn ? "HL ON" : "HL OFF",
                           hlOn ? COL_CYAN : COL_SLATE_BG,
                           hlOn ? COL_CYAN : COL_SLATE_BD,
                           hlOn ? COL_BLACK : COL_SLATE_TX,
                           &fonts::Font2, 4);
    } else if (scr == SCR_QSCAN_DTC) {
        char dtcBadge[20];
        uint32_t bg = p.card;
        uint32_t bd = p.line;
        uint32_t fg = p.primary;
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
        uiDrawIcmPillBadge(c, ICM_LCD_WIDTH - 96, pillY, 88, 21, dtcBadge, bg, bd, fg, &fonts::Font2, 4);
    } else if (scr == SCR_SPECIAL_LOGGING) {
        const bool hasAlert = (st.sdAlert != SD_ALERT_NONE) || (!st.sdReady);
        const char* badgeTxt = "STANDBY";
        uint32_t bg = p.card, bd = p.line, fg = uiSubtleTextCol(p);
        if (hasAlert) {
            badgeTxt = "SD FAULT";
            bg = 0x3C0B0BUL; bd = COL_RED; fg = COL_WHITE;
        } else if (st.loggingMode == LOG_IBUS) {
            badgeTxt = "REC I-BUS";
            bg = 0x0A2A16UL; bd = COL_EMERALD; fg = COL_EMERALD;
        } else if (st.loggingMode == LOG_PBUS) {
            badgeTxt = "REC P-BUS";
            bg = 0x0A2A16UL; bd = COL_EMERALD; fg = COL_EMERALD;
        } else if (st.loggingMode == LOG_BOTH) {
            badgeTxt = "REC P+I";
            bg = 0x0A2A16UL; bd = COL_EMERALD; fg = COL_EMERALD;
        }
        uiDrawIcmPillBadge(c, ICM_LCD_WIDTH - 96, pillY, 88, 21, badgeTxt, bg, bd, fg, &fonts::Font2, 4);
    } else if (scr == SCR_SPECIAL_PASSTHROUGH) {
        const bool active = (st.ptMode != PT_OFF);
        const char* badgeTxt = !active ? (s_ptSessionView ? "STOPPED" : "STANDBY")
                             : (st.ptChannelOpen ? "SLCAN LIVE" : "WAIT 'O'");
        const uint32_t bg = !active ? (s_ptSessionView ? 0x2A1C06UL : p.card)
                          : (st.ptChannelOpen ? 0x0A2A16UL : 0x2A1C06UL);
        const uint32_t bd = !active ? (s_ptSessionView ? COL_AMBER : p.line)
                          : (st.ptChannelOpen ? COL_EMERALD : COL_AMBER);
        const uint32_t fg = !active ? (s_ptSessionView ? COL_AMBER : uiSubtleTextCol(p))
                          : (st.ptChannelOpen ? COL_EMERALD : COL_AMBER);
        uiDrawIcmPillBadge(c, ICM_LCD_WIDTH - 96, pillY, 88, 21, badgeTxt, bg, bd, fg, &fonts::Font2, 4);
    } else if (scr == SCR_USB_SD_DRIVE) {
        UsbSdAppSnapshot uSnap{};
        usbSdAppGetSnapshot(millis(), uSnap);
        const char* badgeTxt = "NO SD";
        uint32_t bg = 0x3C0B0BUL, bd = COL_RED, fg = COL_WHITE;
        if (!uSnap.active) {
            if (uSnap.localSdOk) { badgeTxt = "SD LOCAL"; bg = 0x0A2A16UL; bd = COL_EMERALD; fg = COL_EMERALD; }
        } else if (uSnap.state == USB_SD_STATE_MOUNTED_TO_PC) {
            badgeTxt = "MSC LIVE"; bg = 0x08242EUL; bd = COL_CYAN; fg = COL_CYAN;
        } else if (uSnap.state == USB_SD_STATE_EJECTED_BY_PC) {
            badgeTxt = "EJECTED"; bg = 0x2A1C06UL; bd = COL_AMBER; fg = COL_AMBER;
        }
        uiDrawIcmPillBadge(c, ICM_LCD_WIDTH - 96, pillY, 88, 21, badgeTxt, bg, bd, fg, &fonts::Font2, 4);
    } else if (scr == SCR_CAN_LOGGER_FILTER) {
        char fb[20];
        canLogFilterFormatBadge(fb, sizeof(fb));
        const bool custom = (canLogFilterGetMode() == CAN_FILT_MODE_WHITELIST) ||
                            (canLogFilterGetBusScope() != CAN_FILT_BUS_BOTH);
        uiDrawIcmPillBadge(c, ICM_LCD_WIDTH - 96, pillY, 88, 21, fb,
                           custom ? 0x0A2A16UL : p.card,
                           custom ? COL_EMERALD : p.line,
                           custom ? COL_EMERALD : uiSubtleTextCol(p), &fonts::Font2, 4);
    } else if (scr == SCR_SECURITY_RESTORE) {
        char bb[20];
        snprintf(bb, sizeof(bb), "%u SAVED", static_cast<unsigned>(s_sasBackupCount));
        uiDrawIcmPillBadge(c, ICM_LCD_WIDTH - 96, pillY, 88, 21, bb,
                           p.card, p.line, p.primary, &fonts::Font2, 4);
    } else if (scr == SCR_SECURITY_ACCESS) {
        const char* badgeTxt = "NO SAS";
        uint32_t bg = 0x2A1C06UL, bd = COL_AMBER, fg = COL_AMBER;
        if (s_sasUiInfo.status == SasCardStatus::NO_BIN) {
            badgeTxt = "NO BIN"; bg = 0x3C0B0BUL; bd = COL_RED; fg = COL_WHITE;
        } else if (s_secVaultStatus.cardAuthorized && s_secVaultStatus.vaultReady) {
            badgeTxt = "VAULT RDY"; bg = 0x0A2A16UL; bd = COL_EMERALD; fg = COL_EMERALD;
        } else if (s_secVaultStatus.cardAuthorized) {
            badgeTxt = "AUTH OK"; bg = 0x0A2A16UL; bd = COL_EMERALD; fg = COL_EMERALD;
        }
        uiDrawIcmPillBadge(c, ICM_LCD_WIDTH - 96, pillY, 88, 21, badgeTxt, bg, bd, fg, &fonts::Font2, 4);
    } else if (scr == SCR_TH_SID_CUSTOM) {
        const bool locked = (g_ui.uiSidPage == SID_PAGE_CUSTOM);
        uiDrawIcmPillBadge(c, ICM_LCD_WIDTH - 96, pillY, 88, 21,
                           locked ? "CUSTOM ON" : "PREVIEW",
                           locked ? 0x0A2A16UL : 0x2A1C06UL,
                           locked ? COL_EMERALD : COL_AMBER,
                           locked ? COL_EMERALD : COL_AMBER,
                           &fonts::Font2, 4);
    } else if (scr == SCR_SYS_ACC_START) {
        AccLiveStatusSnapshot accSnap{};
        accAutoGetLiveStatus(accSnap);
        const bool blocked = accSnap.busBlocked;
        const char* bTxt = blocked ? "BUS BUSY" : (accSnap.accOnline ? "ACC LIVE" : "WAIT ACC");
        const uint32_t bg = blocked ? 0x2A1C06UL : (accSnap.accOnline ? 0x0A2A16UL : p.card);
        const uint32_t bd = blocked ? COL_AMBER  : (accSnap.accOnline ? COL_EMERALD : p.line);
        const uint32_t fg = blocked ? COL_AMBER  : (accSnap.accOnline ? COL_EMERALD : uiSubtleTextCol(p));
        uiDrawIcmPillBadge(c, ICM_LCD_WIDTH - 96, pillY, 88, 21, bTxt, bg, bd, fg, &fonts::Font2, 4);
    }
}

// ---- Stepper row geometry ([-10][-1] value [+1][+10], right-aligned in the list row) ----------
constexpr int STEP_PILL_W = 38;
constexpr int STEP_VAL_W  = 72;
constexpr int STEP_GAP    = 5;

constexpr int ACC_UNITS_PILL_X = 356;
constexpr int ACC_UNITS_PILL_W = 116;

void mainGaugesRowGeometry(int& xUp, int& xDn, int& xTog) {
    const int listW = ICM_LCD_WIDTH - SCROLLBAR_W - 14;
    xTog = 8 + listW - 6 - 68;
    xDn  = xTog - 5 - 38;
    xUp  = xDn  - 5 - 38;
}

void accChoiceStepperGeometry(int rowIdx, int& valW, int& xm, int& xv, int& xp) {
    valW = (rowIdx == 5 || rowIdx == 8 || rowIdx == 9 || rowIdx == 13) ? 104 : 86;
    const int r = 8 + (ICM_LCD_WIDTH - SCROLLBAR_W - 14) - 6;
    xp = r - 36;
    xv = xp - 5 - valW;
    xm = xv - 5 - 36;
}

void drawAccStartStatusRibbon(StripCanvas& c, const VehicleStateSnapshot& st) {
    if (!c.intersectsY(ACC_AUTO_RIBBON_Y, ACC_AUTO_RIBBON_H)) return;
    const UiThemePalette& p = g_ui.pal;
    AccLiveStatusSnapshot accSnap{};
    accAutoGetLiveStatus(accSnap);

    const bool useF = (g_ux.tempUnitF != 0U);
    char cltBuf[24];
    if (st.coolantC > -60) {
        const int val = useF ? cToF(st.coolantC) : static_cast<int>(st.coolantC);
        snprintf(cltBuf, sizeof(cltBuf), "CLT %d\xC2\xB0%c", val, useF ? 'F' : 'C');
    } else {
        snprintf(cltBuf, sizeof(cltBuf), "CLT --\xC2\xB0%c", useF ? 'F' : 'C');
    }

    char ambBuf[24];
    if (st.ambientC > -60) {
        const int val = useF ? cToF(st.ambientC) : static_cast<int>(st.ambientC);
        snprintf(ambBuf, sizeof(ambBuf), "AMB %d\xC2\xB0%c", val, useF ? 'F' : 'C');
    } else {
        snprintf(ambBuf, sizeof(ambBuf), "AMB --\xC2\xB0%c", useF ? 'F' : 'C');
    }

    const char* stTxt = accRunStateBadgeText(accSnap);
    const uint32_t matteWell = uiBlendRgb(0x10161CUL, p.panel, 84U);
    const uint32_t matteRim  = uiBlendRgb(0x2D3843UL, p.line, 128U);
    uint32_t stBg = matteWell;
    uint32_t stBd = matteRim;
    uint32_t stFg = p.primary;
    if (accSnap.runState == ACC_RUN_DISABLED) {
        stBg = uiRecessedWellCol(p); stBd = 0x242C34UL; stFg = uiSubtleTextCol(p);
    } else if (accSnap.busBlocked) {
        stBg = 0x1E1609UL; stBd = 0xC88A16UL; stFg = COL_AMBER;
    } else if (accSnap.runState == ACC_RUN_WARMUP_DONE || accSnap.runState == ACC_RUN_ARMED) {
        stBg = uiBlendRgb(0x0E1614UL, p.card, 120U); stBd = p.primary; stFg = p.bright;
    } else if (accSnap.runState == ACC_RUN_STAGE1_DONE ||
               accSnap.runState == ACC_RUN_APPLY_STG1  ||
               accSnap.runState == ACC_RUN_APPLY_STG2  ||
               accSnap.runState == ACC_RUN_TEST_APPLY  ||
               accSnap.runState == ACC_RUN_SETTLE_WAIT) {
        stBg = 0x0C1920UL; stBd = 0x367F96UL; stFg = COL_CYAN;
    }

    const int py = ACC_AUTO_RIBBON_Y + 1;
    const int ph = ACC_AUTO_RIBBON_H - 2;
    uiDrawIcmPillBadge(c, 8,   py, 102, ph, cltBuf, matteWell, matteRim, p.primary, &g_font24, 4);
    uiDrawIcmPillBadge(c, 114, py, 102, ph, ambBuf, matteWell, matteRim, p.primary, &g_font24, 4);
    uiDrawIcmPillBadge(c, 220, py, 132, ph, stTxt,  stBg,      stBd,     stFg,      &fonts::Font2, 4);
    uiDrawIcmActionBtn(c, ACC_UNITS_PILL_X, py, ACC_UNITS_PILL_W, ph,
                       useF ? "UNITS  \xC2\xB0" "F" : "UNITS  \xC2\xB0" "C", nullptr,
                       UI_ACT_STYLE_ACCENT, false, p, &g_font24, &fonts::Font0, 4);
}

void drawOverTempStatusRibbon(StripCanvas& c, const VehicleStateSnapshot& st) {
    if (!c.intersectsY(OVERTEMP_RIBBON_Y, OVERTEMP_RIBBON_H)) return;
    const UiThemePalette& p = g_ui.pal;
    const bool useF         = (g_ux.tempUnitF != 0U);
    const uint32_t matteWell= uiBlendRgb(0x10161CUL, p.panel, 84U);
    const uint32_t matteRim = uiBlendRgb(0x2D3843UL, p.line, 128U);

    char cltBuf[20], atfBuf[20], oilBuf[20], scrBuf[20];
    bool cltWarn = false, atfWarn = false;
    if (st.coolantC > -60) {
        const int fVal = cToF(st.coolantC);
        cltWarn = (g_engAlert.coolantOn != 0U) && (fVal >= static_cast<int>(g_engAlert.coolantLimitF));
        const int dVal = useF ? fVal : static_cast<int>(st.coolantC);
        snprintf(cltBuf, sizeof(cltBuf), "CLT %d\xC2\xB0%c", dVal, useF ? 'F' : 'C');
    } else {
        snprintf(cltBuf, sizeof(cltBuf), "CLT --\xC2\xB0%c", useF ? 'F' : 'C');
    }

    if (st.atfC > -60) {
        const int fVal = cToF(st.atfC);
        atfWarn = (g_engAlert.atfOn != 0U) && (fVal >= static_cast<int>(g_engAlert.atfLimitF));
        const int dVal = useF ? fVal : static_cast<int>(st.atfC);
        snprintf(atfBuf, sizeof(atfBuf), "ATF %d\xC2\xB0%c", dVal, useF ? 'F' : 'C');
    } else {
        snprintf(atfBuf, sizeof(atfBuf), "ATF --\xC2\xB0%c", useF ? 'F' : 'C');
    }

    const bool engRun = (st.rpm > 400U);
    const bool oilLow = engRun && ((st.telltaleBits & ICM_TT_OIL) != 0U);
    if (oilLow)      strcpy(oilBuf, "OIL LOW");
    else if (engRun) strcpy(oilBuf, "OIL OK");
    else             strcpy(oilBuf, "OIL --");

    const int dieDisp = useF ? static_cast<int>(lroundf(g_ui.dieTempC * 1.8f + 32.0f))
                             : static_cast<int>(lroundf(g_ui.dieTempC));
    snprintf(scrBuf, sizeof(scrBuf), "SCR %d\xC2\xB0%c", dieDisp, useF ? 'F' : 'C');

    const int py = OVERTEMP_RIBBON_Y + 1;
    const int ph = OVERTEMP_RIBBON_H - 2;
    constexpr int pw = 113;
    constexpr int gap = 4;
    uiDrawIcmPillBadge(c, 8 + 0 * (pw + gap), py, pw, ph, cltBuf,
                       cltWarn ? 0x3A0608UL : matteWell,
                       cltWarn ? 0xFF2A2AUL : matteRim,
                       cltWarn ? 0xFF4D4DUL : p.bright, &fonts::Font2, 4);
    uiDrawIcmPillBadge(c, 8 + 1 * (pw + gap), py, pw, ph, atfBuf,
                       atfWarn ? 0x381A04UL : matteWell,
                       atfWarn ? 0xFF8C1AUL : matteRim,
                       atfWarn ? 0xFFA640UL : p.bright, &fonts::Font2, 4);
    uiDrawIcmPillBadge(c, 8 + 2 * (pw + gap), py, pw, ph, oilBuf,
                       oilLow ? 0x3A0608UL : (engRun ? 0x092416UL : matteWell),
                       oilLow ? 0xFF2A2AUL : (engRun ? COL_EMERALD : matteRim),
                       oilLow ? 0xFF4D4DUL : (engRun ? COL_EMERALD : uiSubtleTextCol(p)), &fonts::Font2, 4);
    uiDrawIcmPillBadge(c, 8 + 3 * (pw + gap), py, pw, ph, scrBuf,
                       g_ui.thermalDim ? 0x381A04UL : matteWell,
                       g_ui.thermalDim ? 0xFF8C1AUL : matteRim,
                       g_ui.thermalDim ? 0xFFA640UL : p.primary, &fonts::Font2, 4);
}

void drawSaabMatteCardBase(StripCanvas& c, int x, int y, int w, int h,
                           const UiThemePalette& p, bool activePress, uint32_t accentOverride = 0U) {
    const uint32_t hairline = uiBlendRgb(0x2D3843UL, p.line, 110U);
    const uint32_t barCol   = (accentOverride != 0U) ? accentOverride : p.primary;
    const uint32_t fillCol  = activePress ? uiBlendRgb(0x1B2631UL, barCol, 52U)
                                          : uiBlendRgb(0x0E141AUL, p.panel, 76U);
    const uint32_t rimCol   = activePress ? barCol : hairline;
    c.fillRoundRect(x, y, w, h, 5, fillCol);
    c.drawRoundRect(x, y, w, h, 5, rimCol);
    if ((activePress || accentOverride != 0U) && h > 10) {
        c.fillRoundRect(x + 2, y + 5, 3, h - 10, 1, barCol);
    }
}

void modernStepperGeometry(int& xm, int& xv, int& xp) {
    const int r = 8 + (ICM_LCD_WIDTH - SCROLLBAR_W - 14) - 8;
    xp = r - STEP_PILL_W;
    xv = xp - STEP_GAP - STEP_VAL_W;
    xm = xv - STEP_GAP - STEP_PILL_W;
}

int stepperDeltaAt(int16_t x) {
    int xm = 0, xv = 0, xp = 0;
    modernStepperGeometry(xm, xv, xp);
    if (x >= (xm - 2) && x <= (xm + STEP_PILL_W + 2)) return -5;
    if (x >= (xp - 2) && x <= (xp + STEP_PILL_W + 2)) return +5;
    return 0;
}

void sidWarnLimitGeometry(int& xTog, int& xm, int& xv, int& xp) {
    const int r = 8 + (ICM_LCD_WIDTH - SCROLLBAR_W - 14) - 6;
    xp   = r - 36;
    xv   = xp - 5 - 80;
    xm   = xv - 5 - 36;
    xTog = xm - 6 - 62;
}

void customSidSlotGeometry(int& xm, int& xv, int& xp) {
    const int r = 8 + (ICM_LCD_WIDTH - SCROLLBAR_W - 14) - 8;
    xp = r - 34;
    xv = xp - 4 - 114;
    xm = xv - 4 - 34;
}

void blinkersStepperGeometry(int rowIdx, int& valW, int& xm, int& xv, int& xp) {
    valW = (rowIdx == 1) ? 132 : 104;
    const int r = 8 + (ICM_LCD_WIDTH - SCROLLBAR_W - 14) - 6;
    xp = r - 36;
    xv = xp - 4 - valW;
    xm = xv - 4 - 36;
}

void drawSidPreviewBanner(StripCanvas& c, const VehicleStateSnapshot& st, uint8_t pageId) {
    if (!c.intersectsY(SID_CUST_BANNER_Y, SID_CUST_BANNER_H)) return;
    const UiThemePalette& p = g_ui.pal;
    const int bx = 8;
    const int bw = ICM_LCD_WIDTH - 16;

    uiDrawIcmRecessedPanel(c, bx, SID_CUST_BANNER_Y, bw, SID_CUST_BANNER_H, p, nullptr, p.line, 7);

    CustomSidConfig csid{};
    customSidGetConfig(csid);
    const bool useImpDist = (g_ux.speedUnitKmh == 0U);
    const bool useTempF   = (g_ux.tempUnitF != 0U);
    sidRenderPagePreviewFb(pageId, csid, st, useImpDist, useTempF, g_ui.clock24h, s_csidPreviewFb,
                           g_ui.sidSpeedWarnMph, g_ui.sidSpeedWarnEnabled);

    // Centered 1:1 384x64 Saab SID dot-matrix viewport
    const int px0 = (ICM_LCD_WIDTH - static_cast<int>(SID_PANEL_GREEN_W)) / 2; // 48
    const int py0 = SID_CUST_BANNER_Y + (SID_CUST_BANNER_H - static_cast<int>(SID_PANEL_GREEN_H)) / 2; // 51

    // Subtle recessed SID glass well + unlit 64x64 orange alert window separator
    c.fillRect(px0 - 4, py0 - 2, SID_PANEL_GREEN_W + 8, SID_PANEL_GREEN_H + 4, 0x030805UL);
    c.drawRect(px0 - 5, py0 - 3, SID_PANEL_GREEN_W + 10, SID_PANEL_GREEN_H + 6, p.dim);
    c.drawRect(px0 + 72, py0, 64, 64, 0x1A1308UL);

    const uint32_t dotOnCol = uiBlendRgb(p.primary, 0x48FF80UL, 96U);
    for (int ry = 0; ry < static_cast<int>(SID_PANEL_GREEN_H); ++ry) {
        const int sy = py0 + ry;
        if (!c.intersectsY(sy, 1)) continue;
        const uint8_t* rowPtr = &s_csidPreviewFb[static_cast<size_t>(ry) * SID_PANEL_GREEN_STRIDE];
        int runStart = -1;
        for (int rx = 0; rx < static_cast<int>(SID_PANEL_GREEN_W); ++rx) {
            const bool lit = (rowPtr[rx >> 3] & (0x80U >> (rx & 7))) != 0U;
            if (lit) {
                if (runStart < 0) runStart = rx;
            } else if (runStart >= 0) {
                c.drawFastHLine(px0 + runStart, sy, rx - runStart, dotOnCol);
                runStart = -1;
            }
        }
        if (runStart >= 0) {
            c.drawFastHLine(px0 + runStart, sy, static_cast<int>(SID_PANEL_GREEN_W) - runStart, dotOnCol);
        }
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

            const bool sel   = (i == f.selectedIdx);
            const uint8_t kd = rows[i].kind;
            const int midY   = ry + rowH / 2;

            if (scr == SCR_FLASHER_BROWSER) {
                const bool activePress = (g_ui.listPressedRow == i);
                if (i == 0) {
                    const bool warnVal = (strstr(rows[0].value, "NO SD") != nullptr) ||
                                         (strstr(rows[0].value, "SKIP") != nullptr);
                    uiDrawIcmCardRow(c, listX, ry + 2, listW, rowH - 4,
                                     p, g_ux.borderStyle, sel,
                                     "REFRESH SD PACKAGES",
                                     "/FLASHER/ · manifest.json + .bin",
                                     &g_font24, &fonts::Font2,
                                     rows[0].value,
                                     warnVal ? 0x2A1C06UL : uiRecessedWellCol(p),
                                     warnVal ? COL_AMBER : p.primary,
                                     warnVal ? COL_AMBER : p.primary,
                                     false, warnVal ? COL_AMBER : p.primary,
                                     menuTopY, menuBotY, activePress, &g_font24);
                } else {
                    const FlashManifest* fm = flasherPkgManager().get(static_cast<size_t>(i - 1));
                    char subBuf[76];
                    char pillBuf[20];
                    uint32_t pillFill = uiRecessedWellCol(p);
                    uint32_t pillEdge = p.line;
                    uint32_t pillTxt  = p.primary;
                    if (fm) {
                        const uint8_t busId = flasherBusIdFromName(fm->transport.bus);
                        FlashLiveIdent liveId{};
                        const bool hasLive = flasherEngine().getCachedIdent(
                            busId, static_cast<uint16_t>(fm->transport.txId), liveId);
                        if (fm->segCount > 1U) {
                            snprintf(subBuf, sizeof(subBuf), "P/N %s · %u SEGS · TX 0x%03lX%s",
                                     fm->partNumber[0] ? fm->partNumber : "--",
                                     static_cast<unsigned>(fm->segCount),
                                     static_cast<unsigned long>(fm->transport.txId),
                                     fm->hasLoader ? " +LDR" : "");
                        } else {
                            snprintf(subBuf, sizeof(subBuf), "P/N %s · v%s · TX 0x%03lX%s",
                                     fm->partNumber[0] ? fm->partNumber : "--",
                                     fm->version[0] ? fm->version : "-",
                                     static_cast<unsigned long>(fm->transport.txId),
                                     fm->previewOnly ? " · BACKUP" : (fm->hasLoader ? " +LDR" : ""));
                        }
                        if (fm->previewOnly || !fm->programSupported) {
                            snprintf(pillBuf, sizeof(pillBuf), "PREVIEW");
                            pillFill = 0x2A1C06UL;
                            pillEdge = COL_AMBER;
                            pillTxt  = COL_AMBER;
                        } else if (hasLive && (liveId.hasEndModelPn || liveId.hasCalPn)) {
                            const char* b = flasherPackageBadge(*fm, liveId.hasEndModelPn, liveId.endModelPn,
                                                                liveId.hasCalPn, liveId.calPn);
                            if (strncmp(b, "UP TO DATE", 10) == 0) {
                                snprintf(pillBuf, sizeof(pillBuf), "UP TO DATE");
                                pillEdge = p.primary;
                                pillTxt  = p.bright;
                            } else if (strncmp(b, "UPDATE", 6) == 0) {
                                snprintf(pillBuf, sizeof(pillBuf), "UPDATE");
                                pillEdge = p.primary;
                                pillTxt  = p.primary;
                            } else if (strncmp(b, "CUSTOM", 6) == 0) {
                                snprintf(pillBuf, sizeof(pillBuf), "PATCH");
                                pillFill = 0x2A1C06UL;
                                pillEdge = COL_AMBER;
                                pillTxt  = COL_AMBER;
                            } else {
                                snprintf(pillBuf, sizeof(pillBuf), "MISMATCH");
                                pillFill = 0x2C0A0CUL;
                                pillEdge = COL_RED;
                                pillTxt  = COL_RED;
                            }
                        } else {
                            snprintf(pillBuf, sizeof(pillBuf), "%.4s·%.4s",
                                     fm->module[0] ? fm->module : "ECU",
                                     fm->transport.bus);
                        }
                    } else {
                        strncpy(subBuf, rows[i].value, sizeof(subBuf) - 1U);
                        subBuf[sizeof(subBuf) - 1U] = '\0';
                        snprintf(pillBuf, sizeof(pillBuf), "PKG");
                    }
                    const lgfx::IFont* pkgTf = (c.textWidth(rows[i].label, &g_font30) <= 290)
                                                   ? static_cast<const lgfx::IFont*>(&g_font30)
                                                   : static_cast<const lgfx::IFont*>(&g_font24);
                    uiDrawIcmCardRow(c, listX, ry + 2, listW, rowH - 4,
                                     p, g_ux.borderStyle, sel,
                                     rows[i].label, subBuf,
                                     pkgTf, &fonts::Font2,
                                     pillBuf, pillFill, pillEdge, pillTxt,
                                     true, 0U, menuTopY, menuBotY, activePress);
                }
                c.setClipRect(listX, menuTopY, listW, visH);
                continue;
            }

            if (scr == SCR_TH_MAIN_GAUGES) {
                const bool activePress = (g_ui.listPressedRow == i);
                const int cardY = ry + 2;
                const int cardH = rowH - 4;
                int xUp = 0, xDn = 0, xTog = 0;
                mainGaugesRowGeometry(xUp, xDn, xTog);
                const int pillY = cardY + (cardH - 30) / 2;

                drawSaabMatteCardBase(c, listX, cardY, listW, cardH, p, activePress);

                if (i == 0) {
                    const bool masterOn = (g_mainGauges.showGauges != 0U);
                    const int textX    = listX + (activePress ? 13 : 11);
                    const int textMaxW = xTog - 10 - textX;
                    const int cy0      = max(menuTopY, cardY);
                    const int cy1      = min(menuBotY, cardY + cardH);
                    if (textMaxW > 16 && cy1 > cy0) {
                        c.setClipRect(textX, cy0, textMaxW, cy1 - cy0);
                        c.setTextDatum(ML_DATUM);
                        c.setTextColor(activePress ? p.bright : p.primary);
                        c.drawString("Show Main Gauges", textX, midY, &g_font30);
                        c.setClipRect(listX, menuTopY, listW, visH);
                    }
                    uiDrawSaabOnOffSwitch(c, xTog, pillY, 68, 30, masterOn, false, p, &g_font24, 5);
                } else if (i >= 1 && i <= static_cast<int>(HOME_GAUGE_CARD_COUNT)) {
                    const uint8_t slot = static_cast<uint8_t>(i - 1);
                    const uint8_t gid  = g_mainGauges.slotOrder[slot] % HOME_GAUGE_CARD_COUNT;
                    const bool    isOn = (g_mainGauges.enabledMask & (1U << gid)) != 0U;

                    const int slotX = listX + (activePress ? 13 : 11);
                    const int slotW = 26;
                    const int slotH = 26;
                    const int slotY = cardY + (cardH - slotH) / 2;
                    char slotNum[8];
                    snprintf(slotNum, sizeof(slotNum), "%u", static_cast<unsigned>(slot + 1U));
                    uiDrawIcmPillBadge(c, slotX, slotY, slotW, slotH, slotNum,
                                       uiRecessedWellCol(p),
                                       isOn ? p.line : 0x242C34UL,
                                       isOn ? p.primary : uiSubtleTextCol(p),
                                       &g_font24, 4);

                    const int textX    = slotX + slotW + 9;
                    const int textMaxW = xUp - 8 - textX;
                    const int cy0      = max(menuTopY, cardY);
                    const int cy1      = min(menuBotY, cardY + cardH);
                    if (textMaxW > 16 && cy1 > cy0) {
                        c.setClipRect(textX, cy0, textMaxW, cy1 - cy0);
                        c.setTextDatum(ML_DATUM);
                        c.setTextColor(activePress ? p.bright : (isOn ? p.primary : uiSubtleTextCol(p)));
                        const lgfx::IFont* gf = (c.textWidth(homeGaugeName(gid), &g_font30) <= textMaxW)
                                                    ? static_cast<const lgfx::IFont*>(&g_font30)
                                                    : static_cast<const lgfx::IFont*>(&g_font24);
                        c.drawString(homeGaugeName(gid), textX, midY, gf);
                        c.setClipRect(listX, menuTopY, listW, visH);
                    }

                    const bool canUp = (slot > 0U);
                    const bool canDn = (slot + 1U < HOME_GAUGE_CARD_COUNT);
                    uiDrawSaabCaretBtn(c, xUp, pillY, 38, 30, -1, 0, canUp, false, false, p, 5);
                    uiDrawSaabCaretBtn(c, xDn, pillY, 38, 30, +1, 0, canDn, false, false, p, 5);
                    uiDrawSaabOnOffSwitch(c, xTog, pillY, 68, 30, isOn, false, p, &g_font24, 5);
                } else {
                    const int btnW  = 84;
                    const int btnX  = listX + listW - 8 - btnW;
                    const int textX = listX + (activePress ? 13 : 11);
                    const int cy0   = max(menuTopY, cardY);
                    const int cy1   = min(menuBotY, cardY + cardH);
                    if ((btnX - 8 - textX) > 16 && cy1 > cy0) {
                        c.setClipRect(textX, cy0, btnX - 8 - textX, cy1 - cy0);
                        c.setTextDatum(ML_DATUM);
                        c.setTextColor(activePress ? p.bright : p.primary);
                        c.drawString("Reset Default Order", textX, midY, &g_font30);
                        c.setClipRect(listX, menuTopY, listW, visH);
                    }
                    uiDrawIcmActionBtn(c, btnX, pillY, btnW, 30, "RESET", nullptr,
                                       UI_ACT_STYLE_ACCENT, activePress, p, &g_font24, &fonts::Font0, 5);
                }
                c.setClipRect(listX, menuTopY, listW, visH);
                continue;
            }

            if (scr == SCR_FLASHER_SETTINGS) {
                static const char* const kFlSetSub[4] = {
                    "Require live ECU P/N match before write",
                    "Simulate flash session ($A5/$34 skipped)",
                    "Record session transcript to /FLASHER/logs/",
                    "Minimum vehicle supply threshold to arm"
                };
                const char* subTxt = (i >= 0 && i < 4) ? kFlSetSub[i] : "";
                const bool isOn    = (strcmp(rows[i].value, "ON") == 0);
                const bool isOff   = (strcmp(rows[i].value, "OFF") == 0);
                const lgfx::IFont* tf = (c.textWidth(rows[i].label, &g_font30) <= 320)
                                            ? static_cast<const lgfx::IFont*>(&g_font30)
                                            : static_cast<const lgfx::IFont*>(&g_font24);
                uiDrawIcmCardRow(c, listX, ry + 2, listW, rowH - 4,
                                 p, g_ux.borderStyle, false,
                                 rows[i].label, subTxt,
                                 tf, &fonts::Font2,
                                 rows[i].value,
                                 0U, 0U, (isOn || isOff) ? 0U : COL_AMBER,
                                 false, 0U, menuTopY, menuBotY,
                                 (g_ui.listPressedRow == i), &g_font24);
                c.setClipRect(listX, menuTopY, listW, visH);
                continue;
            }

            if (scr == SCR_SYS_ACC_START) {
                AccAutoConfig acc{};
                AccLiveStatusSnapshot accSnap{};
                accAutoGetConfig(acc);
                accAutoGetLiveStatus(accSnap);
                const bool activePress = (g_ui.listPressedRow == i);
                const int cardY = ry + 2;
                const int cardH = rowH - 4;

                if (isAccStartStepperRow(i)) {
                    int valW = 86, xm = 0, xv = 0, xp = 0;
                    accChoiceStepperGeometry(i, valW, xm, xv, xp);
                    const int pillY = cardY + (cardH - 30) / 2;
                    const bool isKeep    = (strcmp(rows[i].value, "KEEP") == 0);
                    const bool syncedDim = (i == 3 && acc.zoneSyncBoth != 0U);

                    drawSaabMatteCardBase(c, listX, cardY, listW, cardH, p, activePress);

                    const int textX    = listX + (activePress ? 13 : 11);
                    const int textMaxW = xm - 8 - textX;
                    const int cy0      = max(menuTopY, cardY);
                    const int cy1      = min(menuBotY, cardY + cardH);
                    if (textMaxW > 16 && cy1 > cy0) {
                        c.setClipRect(textX, cy0, textMaxW, cy1 - cy0);
                        c.setTextDatum(ML_DATUM);
                        c.setTextColor(activePress ? p.bright : (syncedDim ? uiSubtleTextCol(p) : p.primary));
                        const lgfx::IFont* lf = (c.textWidth(rows[i].label, &g_font30) <= textMaxW)
                                                    ? static_cast<const lgfx::IFont*>(&g_font30)
                                                    : static_cast<const lgfx::IFont*>(&g_font24);
                        c.drawString(rows[i].label, textX, midY, lf);
                        c.setClipRect(listX, menuTopY, listW, visH);
                    }

                    const bool holdM = g_ui.stepperHolding && g_ui.stepperHoldScr == SCR_SYS_ACC_START &&
                                       g_ui.stepperHoldRow == i && g_ui.stepperHoldDir < 0;
                    const bool holdP = g_ui.stepperHolding && g_ui.stepperHoldScr == SCR_SYS_ACC_START &&
                                       g_ui.stepperHoldRow == i && g_ui.stepperHoldDir > 0;
                    const bool arrowGlyphs = (i == 5 || i == 8 || i == 9 || i == 13);
                    if (arrowGlyphs) {
                        uiDrawSaabCaretBtn(c, xm, pillY, 36, 30, 0, -1, true, holdM, false, p, 5);
                    } else {
                        uiDrawIcmActionBtn(c, xm, pillY, 36, 30, "-", nullptr,
                                           holdM ? UI_ACT_STYLE_PRIMARY : UI_ACT_STYLE_NEUTRAL, holdM,
                                           p, &g_font24, &fonts::Font0, 5);
                    }
                    const bool isTempPill = (i == 2 || i == 3 || i == 11) && !isKeep;
                    const lgfx::IFont* vf = (isTempPill || c.textWidth(rows[i].value, &g_font24) <= (valW - 10))
                                                ? static_cast<const lgfx::IFont*>(&g_font24)
                                                : static_cast<const lgfx::IFont*>(&fonts::Font2);
                    uiDrawIcmPillBadge(c, xv, pillY, valW, 30,
                                       rows[i].value,
                                       uiRecessedWellCol(p),
                                       isKeep ? 0x28323CUL : p.line,
                                       isKeep ? uiSubtleTextCol(p) : (isTempPill ? COL_AMBER : p.bright),
                                       vf, 5);
                    if (arrowGlyphs) {
                        uiDrawSaabCaretBtn(c, xp, pillY, 36, 30, 0, +1, true, holdP, false, p, 5);
                    } else {
                        uiDrawIcmActionBtn(c, xp, pillY, 36, 30, "+", nullptr,
                                           holdP ? UI_ACT_STYLE_PRIMARY : UI_ACT_STYLE_NEUTRAL, holdP,
                                           p, &g_font24, &fonts::Font0, 5);
                    }
                } else if (i == 15) {
                    const bool blocked = accSnap.busBlocked;
                    const bool sending = (accSnap.runState == ACC_RUN_TEST_APPLY);
                    drawSaabMatteCardBase(c, listX, cardY, listW, cardH, p, activePress);
                    const int btnW  = 104;
                    const int btnX  = listX + listW - 8 - btnW;
                    const int pillY = cardY + (cardH - 30) / 2;
                    const int textX = listX + (activePress ? 13 : 11);
                    c.setTextDatum(ML_DATUM);
                    c.setTextColor(activePress ? p.bright : p.primary);
                    c.drawString(rows[i].label, textX, midY, &g_font30);
                    uiDrawIcmActionBtn(c, btnX, pillY, btnW, 30, rows[i].value, nullptr,
                                       blocked ? UI_ACT_STYLE_WARN : (sending ? UI_ACT_STYLE_PRIMARY : UI_ACT_STYLE_ACCENT),
                                       sending || activePress, p, &g_font24, &fonts::Font0, 5);
                } else {
                    const char* badgeTxt = (rows[i].value[0] != '\0') ? rows[i].value : nullptr;
                    const int availW = listW - 110;
                    const lgfx::IFont* lf = (c.textWidth(rows[i].label, &g_font30) <= availW)
                                                ? static_cast<const lgfx::IFont*>(&g_font30)
                                                : static_cast<const lgfx::IFont*>(&g_font24);
                    uiDrawIcmCardRow(c, listX, cardY, listW, cardH,
                                     p, g_ux.borderStyle, false,
                                     rows[i].label, nullptr,
                                     lf, &g_font24,
                                     badgeTxt, 0U, 0U, 0U,
                                     false, 0U, menuTopY, menuBotY,
                                     activePress, &g_font24);
                }
                c.setClipRect(listX, menuTopY, listW, visH);
                continue;
            }

            if (scr == SCR_TH_SID) {
                const bool isCustom    = (g_ui.uiSidPage == SID_PAGE_CUSTOM);
                const int  warnLimIdx  = isCustom ? 2 : 1;
                const int  cardY       = ry + 2;
                const int  cardH       = rowH - 4;
                const bool activePress = (g_ui.listPressedRow == i);

                if (i == warnLimIdx) {
                    const bool warnOn = g_ui.sidSpeedWarnEnabled && (g_ux.sidWarnMode != 0U);
                    int xTog = 0, xm = 0, xv = 0, xp = 0;
                    sidWarnLimitGeometry(xTog, xm, xv, xp);
                    const int pillY = cardY + (cardH - 30) / 2;

                    drawSaabMatteCardBase(c, listX, cardY, listW, cardH, p, activePress);

                    const int textX    = listX + (activePress ? 13 : 11);
                    const int textMaxW = xTog - 8 - textX;
                    const int cy0      = max(menuTopY, cardY);
                    const int cy1      = min(menuBotY, cardY + cardH);
                    if (textMaxW > 16 && cy1 > cy0) {
                        c.setClipRect(textX, cy0, textMaxW, cy1 - cy0);
                        c.setTextDatum(ML_DATUM);
                        c.setTextColor(activePress ? p.bright : p.primary);
                        c.drawString("Warn Limit", textX, midY, &g_font24);
                        c.setClipRect(listX, menuTopY, listW, visH);
                    }

                    uiDrawSaabOnOffSwitch(c, xTog, pillY, 62, 30, warnOn, false, p, &g_font24, 5);

                    const bool holdM = g_ui.stepperHolding && g_ui.stepperHoldScr == SCR_TH_SID &&
                                       g_ui.stepperHoldRow == i && g_ui.stepperHoldDir < 0;
                    const bool holdP = g_ui.stepperHolding && g_ui.stepperHoldScr == SCR_TH_SID &&
                                       g_ui.stepperHoldRow == i && g_ui.stepperHoldDir > 0;
                    uiDrawIcmActionBtn(c, xm, pillY, 36, 30, "-", nullptr,
                                       holdM ? UI_ACT_STYLE_PRIMARY : UI_ACT_STYLE_NEUTRAL, holdM,
                                       p, &g_font24, &fonts::Font0, 5);
                    uiDrawIcmPillBadge(c, xv, pillY, 80, 30,
                                       rows[i].value,
                                       uiRecessedWellCol(p),
                                       warnOn ? p.line : 0x28323CUL,
                                       warnOn ? COL_AMBER : uiSubtleTextCol(p),
                                       &g_font24, 5);
                    uiDrawIcmActionBtn(c, xp, pillY, 36, 30, "+", nullptr,
                                       holdP ? UI_ACT_STYLE_PRIMARY : UI_ACT_STYLE_NEUTRAL, holdP,
                                       p, &g_font24, &fonts::Font0, 5);
                    c.setClipRect(listX, menuTopY, listW, visH);
                    continue;
                }
            }

            if (scr == SCR_TH_SID_CUSTOM) {
                CustomSidConfig csid{};
                customSidGetConfig(csid);
                const bool activePress = (g_ui.listPressedRow == i);
                const int cardY = ry + 2;
                const int cardH = rowH - 4;
                if (i >= 1 && i <= static_cast<int>(CSID_SLOT_COUNT)) {
                    const uint8_t s = static_cast<uint8_t>(i - 1);
                    const bool hasTok = (csid.slots[s] != 0U);
                    int xm = 0, xv = 0, xp = 0;
                    customSidSlotGeometry(xm, xv, xp);
                    const int pillY = cardY + (cardH - 30) / 2;

                    drawSaabMatteCardBase(c, listX, cardY, listW, cardH, p, activePress);

                    const int textX    = listX + (activePress ? 13 : 11);
                    const int textMaxW = xm - 8 - textX;
                    const int cy0      = max(menuTopY, cardY);
                    const int cy1      = min(menuBotY, cardY + cardH);
                    if (textMaxW > 16 && cy1 > cy0) {
                        c.setClipRect(textX, cy0, textMaxW, cy1 - cy0);
                        c.setTextDatum(ML_DATUM);
                        c.setTextColor(activePress ? p.bright : p.primary);
                        const lgfx::IFont* lf = (c.textWidth(rows[i].label, &g_font30) <= textMaxW)
                                                    ? static_cast<const lgfx::IFont*>(&g_font30)
                                                    : static_cast<const lgfx::IFont*>(&g_font24);
                        c.drawString(rows[i].label, textX, midY, lf);
                        c.setClipRect(listX, menuTopY, listW, visH);
                    }

                    const bool holdM = g_ui.stepperHolding && g_ui.stepperHoldScr == SCR_TH_SID_CUSTOM &&
                                       g_ui.stepperHoldRow == i && g_ui.stepperHoldDir < 0;
                    const bool holdP = g_ui.stepperHolding && g_ui.stepperHoldScr == SCR_TH_SID_CUSTOM &&
                                       g_ui.stepperHoldRow == i && g_ui.stepperHoldDir > 0;
                    uiDrawSaabCaretBtn(c, xm, pillY, 34, 30, 0, -1, true, holdM, false, p, 5);
                    const lgfx::IFont* sf = (c.textWidth(rows[i].value, &g_font24) <= 104)
                                                ? static_cast<const lgfx::IFont*>(&g_font24)
                                                : static_cast<const lgfx::IFont*>(&fonts::Font2);
                    uiDrawIcmPillBadge(c, xv, pillY, 114, 30,
                                       rows[i].value,
                                       uiRecessedWellCol(p),
                                       hasTok ? p.line : 0x28323CUL,
                                       hasTok ? COL_AMBER : uiSubtleTextCol(p),
                                       sf, 5);
                    uiDrawSaabCaretBtn(c, xp, pillY, 34, 30, 0, +1, true, holdP, false, p, 5);
                    c.setClipRect(listX, menuTopY, listW, visH);
                    continue;
                } else if (i == 7 || i == 8) {
                    int xm = 0, xv = 0, xp = 0;
                    modernStepperGeometry(xm, xv, xp);
                    const int pillY = cardY + (cardH - 30) / 2;

                    drawSaabMatteCardBase(c, listX, cardY, listW, cardH, p, activePress);

                    const int textX    = listX + (activePress ? 13 : 11);
                    const int textMaxW = xm - 8 - textX;
                    const int cy0      = max(menuTopY, cardY);
                    const int cy1      = min(menuBotY, cardY + cardH);
                    if (textMaxW > 16 && cy1 > cy0) {
                        c.setClipRect(textX, cy0, textMaxW, cy1 - cy0);
                        c.setTextDatum(ML_DATUM);
                        c.setTextColor(activePress ? p.bright : p.primary);
                        const lgfx::IFont* lf = (c.textWidth(rows[i].label, &g_font30) <= textMaxW)
                                                    ? static_cast<const lgfx::IFont*>(&g_font30)
                                                    : static_cast<const lgfx::IFont*>(&g_font24);
                        c.drawString(rows[i].label, textX, midY, lf);
                        c.setClipRect(listX, menuTopY, listW, visH);
                    }

                    const bool holdM = g_ui.stepperHolding && g_ui.stepperHoldScr == SCR_TH_SID_CUSTOM &&
                                       g_ui.stepperHoldRow == i && g_ui.stepperHoldDir < 0;
                    const bool holdP = g_ui.stepperHolding && g_ui.stepperHoldScr == SCR_TH_SID_CUSTOM &&
                                       g_ui.stepperHoldRow == i && g_ui.stepperHoldDir > 0;
                    uiDrawSaabCaretBtn(c, xm, pillY, STEP_PILL_W, 30, 0, -1, true, holdM, false, p, 5);
                    uiDrawIcmPillBadge(c, xv, pillY, STEP_VAL_W, 30,
                                       rows[i].value,
                                       uiRecessedWellCol(p),
                                       p.line,
                                       COL_AMBER, &g_font24, 5);
                    uiDrawSaabCaretBtn(c, xp, pillY, STEP_PILL_W, 30, 0, +1, true, holdP, false, p, 5);
                    c.setClipRect(listX, menuTopY, listW, visH);
                    continue;
                }
            }

            if (scr == SCR_SECURITY_RESTORE) {
                const bool activePress = (g_ui.listPressedRow == i);
                const int  cardY       = ry + 2;
                const int  cardH       = rowH - 4;
                if (i == 0) {
                    drawSaabMatteCardBase(c, listX, cardY, listW, cardH, p, activePress);
                    const int btnW = 78;
                    const int btnX = listX + listW - 8 - btnW;
                    const int btnY = cardY + (cardH - 30) / 2;
                    uiDrawIcmActionBtn(c, btnX, btnY, btnW, 30, "SAVE", nullptr,
                                       UI_ACT_STYLE_ACCENT, activePress, p, &g_font24, &fonts::Font0, 5);
                    const int textX    = listX + (activePress ? 13 : 11);
                    const int textMaxW = btnX - 8 - textX;
                    const int cy0      = max(menuTopY, cardY);
                    const int cy1      = min(menuBotY, cardY + cardH);
                    if (textMaxW > 16 && cy1 > cy0) {
                        c.setClipRect(textX, cy0, textMaxW, cy1 - cy0);
                        c.setTextDatum(ML_DATUM);
                        c.setTextColor(activePress ? p.bright : p.primary);
                        const lgfx::IFont* tf = (c.textWidth(rows[0].label, &g_font30) <= textMaxW)
                                                    ? static_cast<const lgfx::IFont*>(&g_font30)
                                                    : static_cast<const lgfx::IFont*>(&g_font24);
                        c.drawString(rows[0].label, textX, cardY + 16, tf);
                        c.setTextColor(uiSubtleTextCol(p));
                        c.drawString("Save active authorized SAS to /SECURITY/BACKUPS", textX, cardY + 39, &fonts::Font2);
                    }
                } else if (s_sasBackupCount == 0U || s_sasBackups == nullptr || static_cast<size_t>(i - 1) >= s_sasBackupCount) {
                    uiDrawIcmCardRow(c, listX, cardY, listW, cardH,
                                     p, g_ux.borderStyle, false,
                                     rows[i].label, rows[i].value,
                                     &g_font30, &g_font24,
                                     nullptr, 0U, 0U, 0U,
                                     false, 0U, menuTopY, menuBotY, false);
                } else {
                    const SasBackupEntry& b = s_sasBackups[i - 1];
                    char subLine[56];
                    if (b.modelYear != 0U && b.dateStr[0] != '\0') {
                        snprintf(subLine, sizeof(subLine), "MY%u  ·  %s", static_cast<unsigned>(b.modelYear), b.dateStr);
                    } else if (b.modelYear != 0U) {
                        snprintf(subLine, sizeof(subLine), "MY%u  ·  %s", static_cast<unsigned>(b.modelYear), b.fileName);
                    } else if (b.dateStr[0] != '\0') {
                        snprintf(subLine, sizeof(subLine), "%s", b.dateStr);
                    } else {
                        snprintf(subLine, sizeof(subLine), "%s", b.fileName);
                    }
                    const bool authOk = (b.status == SasCardStatus::POST_AUTH && b.seedsSolved > 0U && b.seedsPending == 0U);
                    const bool preOk  = (!authOk && !b.hollowNoSeeds && b.seedsTotal > 0U);
                    const uint32_t pFill = authOk ? 0x0A2A16UL : (preOk ? 0x2A1C06UL : 0x2C0A0CUL);
                    const uint32_t pEdge = authOk ? COL_EMERALD : (preOk ? COL_AMBER : COL_RED);
                    const uint32_t pFg   = authOk ? COL_EMERALD : (preOk ? COL_AMBER : COL_RED);
                    const lgfx::IFont* vinTf = (c.textWidth(rows[i].label, &g_font30) <= 320)
                                                   ? static_cast<const lgfx::IFont*>(&g_font30)
                                                   : static_cast<const lgfx::IFont*>(&g_font24);
                    const lgfx::IFont* subTf = (c.textWidth(subLine, &g_font24) <= 320)
                                                   ? static_cast<const lgfx::IFont*>(&g_font24)
                                                   : static_cast<const lgfx::IFont*>(&fonts::Font2);
                    uiDrawIcmCardRow(c, listX, cardY, listW, cardH,
                                     p, g_ux.borderStyle, false,
                                     rows[i].label, subLine,
                                     vinTf, subTf,
                                     rows[i].value, pFill, pEdge, pFg,
                                     false, authOk ? 0U : pEdge,
                                     menuTopY, menuBotY, activePress, &g_font24);
                }
                c.setClipRect(listX, menuTopY, listW, visH);
                continue;
            }

            if (scr == SCR_BLINKERS_APP && s_blinkersTab == 0U && (i == 0 || i == 1)) {
                const bool activePress  = (g_ui.listPressedRow == i);
                const int  cardY        = ry + 2;
                const int  cardH        = rowH - 4;
                const uint32_t hairline = uiBlendRgb(0x2D3843UL, p.line, 110U);
                drawSaabMatteCardBase(c, listX, cardY, listW, cardH, p, activePress);

                int valW = 104, xm = 0, xv = 0, xp = 0;
                blinkersStepperGeometry(i, valW, xm, xv, xp);
                const int pillY = cardY + (cardH - 30) / 2;
                const int textX = listX + (activePress ? 13 : 11);
                const int textMaxW = xm - 8 - textX;
                const int cy0 = max(menuTopY, cardY);
                const int cy1 = min(menuBotY, cardY + cardH);
                if (textMaxW > 16 && cy1 > cy0) {
                    c.setClipRect(textX, cy0, textMaxW, cy1 - cy0);
                    c.setTextDatum(ML_DATUM);
                    c.setTextColor(activePress ? p.bright : p.primary);
                    const lgfx::IFont* lf = (c.textWidth(rows[i].label, &g_font30) <= textMaxW)
                                                ? static_cast<const lgfx::IFont*>(&g_font30)
                                                : static_cast<const lgfx::IFont*>(&g_font24);
                    c.drawString(rows[i].label, textX, midY, lf);
                    c.setClipRect(listX, menuTopY, listW, visH);
                }

                const bool holdM = g_ui.stepperHolding && g_ui.stepperHoldScr == SCR_BLINKERS_APP &&
                                   g_ui.stepperHoldRow == i && g_ui.stepperHoldDir < 0;
                const bool holdP = g_ui.stepperHolding && g_ui.stepperHoldScr == SCR_BLINKERS_APP &&
                                   g_ui.stepperHoldRow == i && g_ui.stepperHoldDir > 0;
                uiDrawIcmActionBtn(c, xm, pillY, 36, 30, "-", nullptr,
                                   holdM ? UI_ACT_STYLE_PRIMARY : UI_ACT_STYLE_NEUTRAL, holdM,
                                   p, &g_font24, &fonts::Font0, 5);
                const bool isOffVal = (i == 0 && g_ux.blinkCount == 0U);
                const lgfx::IFont* vf = (c.textWidth(rows[i].value, &g_font24) <= (valW - 10))
                                            ? static_cast<const lgfx::IFont*>(&g_font24)
                                            : static_cast<const lgfx::IFont*>(&fonts::Font2);
                uiDrawIcmPillBadge(c, xv, pillY, valW, 30,
                                   rows[i].value,
                                   uiRecessedWellCol(p),
                                   isOffVal ? hairline : uiBlendRgb(hairline, p.primary, 110U),
                                   isOffVal ? uiSubtleTextCol(p) : p.bright,
                                   vf, 5);
                uiDrawIcmActionBtn(c, xp, pillY, 36, 30, "+", nullptr,
                                   holdP ? UI_ACT_STYLE_PRIMARY : UI_ACT_STYLE_NEUTRAL, holdP,
                                   p, &g_font24, &fonts::Font0, 5);
                c.setClipRect(listX, menuTopY, listW, visH);
                continue;
            }

            if (isCustomAppMatteListScreen(scr)) {
                const bool activePress = (g_ui.listPressedRow == i) && (kd != ROW_INFO);
                const int  cardY       = ry + 2;
                const int  cardH       = rowH - 4;
                if (kd == ROW_STEPPER) {
                    drawSaabMatteCardBase(c, listX, cardY, listW, cardH, p, activePress);
                    int xm = 0, xv = 0, xp = 0;
                    modernStepperGeometry(xm, xv, xp);
                    const int pillY = cardY + (cardH - 30) / 2;
                    const int textX = listX + (activePress ? 13 : 11);
                    const int lblMaxW = xm - 8 - textX;
                    const int y0 = max(menuTopY, cardY);
                    const int y1 = min(menuBotY, cardY + cardH);
                    if (lblMaxW > 16 && y1 > y0) {
                        c.setClipRect(textX, y0, lblMaxW, y1 - y0);
                        c.setTextDatum(ML_DATUM);
                        c.setTextColor(activePress ? p.bright : p.primary);
                        const lgfx::IFont* lf = (c.textWidth(rows[i].label, &g_font30) <= lblMaxW)
                                                    ? static_cast<const lgfx::IFont*>(&g_font30)
                                                    : static_cast<const lgfx::IFont*>(&g_font24);
                        c.drawString(rows[i].label, textX, midY, lf);
                        c.setClipRect(listX, menuTopY, listW, visH);
                    }
                    const bool holdM = g_ui.stepperHolding && g_ui.stepperHoldScr == scr &&
                                       g_ui.stepperHoldRow == i && g_ui.stepperHoldDir < 0;
                    const bool holdP = g_ui.stepperHolding && g_ui.stepperHoldScr == scr &&
                                       g_ui.stepperHoldRow == i && g_ui.stepperHoldDir > 0;
                    uiDrawIcmActionBtn(c, xm, pillY, STEP_PILL_W, 30, "-", nullptr,
                                       holdM ? UI_ACT_STYLE_PRIMARY : UI_ACT_STYLE_NEUTRAL, holdM,
                                       p, &g_font24, &fonts::Font0, 5);
                    uiDrawIcmPillBadge(c, xv, pillY, STEP_VAL_W, 30,
                                       rows[i].value,
                                       uiRecessedWellCol(p),
                                       p.line,
                                       COL_AMBER, &g_font24, 5);
                    uiDrawIcmActionBtn(c, xp, pillY, STEP_PILL_W, 30, "+", nullptr,
                                       holdP ? UI_ACT_STYLE_PRIMARY : UI_ACT_STYLE_NEUTRAL, holdP,
                                       p, &g_font24, &fonts::Font0, 5);
                } else if (kd == ROW_SWATCH) {
                    const bool isAct = (strcmp(rows[i].value, "ACTIVE") == 0);
                    drawSaabMatteCardBase(c, listX, cardY, listW, cardH, p, activePress, isAct ? rows[i].swatch : 0U);
                    const int swX = listX + ((activePress || isAct) ? 13 : 11);
                    const int swY = cardY + (cardH - 26) / 2;
                    c.fillRoundRect(swX, swY, 26, 26, 4, rows[i].swatch);
                    c.drawRoundRect(swX, swY, 26, 26, 4, isAct ? COL_WHITE : p.line);
                    int rightEdge = listX + listW - 8;
                    if (isAct) {
                        uiDrawIcmPillBadge(c, rightEdge - 74, cardY + (cardH - 26) / 2, 74, 26, "ACTIVE",
                                           0x0A2A16UL, COL_EMERALD, COL_EMERALD, &fonts::Font2, 4);
                        rightEdge -= 82;
                    }
                    const int textX = swX + 36;
                    const int textMaxW = rightEdge - textX;
                    const int cy0 = max(menuTopY, cardY);
                    const int cy1 = min(menuBotY, cardY + cardH);
                    if (textMaxW > 16 && cy1 > cy0) {
                        c.setClipRect(textX, cy0, textMaxW, cy1 - cy0);
                        c.setTextDatum(ML_DATUM);
                        c.setTextColor((activePress || isAct) ? p.bright : p.primary);
                        const lgfx::IFont* lf = (c.textWidth(rows[i].label, &g_font30) <= textMaxW)
                                                    ? static_cast<const lgfx::IFont*>(&g_font30)
                                                    : static_cast<const lgfx::IFont*>(&g_font24);
                        c.drawString(rows[i].label, textX, midY, lf);
                    }
                } else if (kd == ROW_ACTION) {
                    drawSaabMatteCardBase(c, listX, cardY, listW, cardH, p, activePress);
                    int rightReserve = 10;
                    if (rows[i].value[0] != '\0') {
                        const int btnW = max(76, c.textWidth(rows[i].value, &g_font24) + 22);
                        const int btnX = listX + listW - 8 - btnW;
                        const int btnY = cardY + (cardH - 30) / 2;
                        UiActionStyle stBtn = UI_ACT_STYLE_ACCENT;
                        if (strcmp(rows[i].value, "WIPE") == 0 || strcmp(rows[i].value, "DELETE") == 0 ||
                            strcmp(rows[i].value, "CLEAR") == 0 || strcmp(rows[i].value, "STOP") == 0) {
                            stBtn = UI_ACT_STYLE_DANGER;
                        } else if (strcmp(rows[i].value, "SOLVE") == 0 || strcmp(rows[i].value, "PLAY") == 0 ||
                                   strcmp(rows[i].value, "BACKUP") == 0) {
                            stBtn = UI_ACT_STYLE_SUCCESS;
                        } else if (strcmp(rows[i].value, "TEST") == 0 || strcmp(rows[i].value, "RESTORE") == 0) {
                            stBtn = UI_ACT_STYLE_WARN;
                        } else if (strcmp(rows[i].value, "NONE") == 0 || strcmp(rows[i].value, "NO SAVE") == 0) {
                            stBtn = UI_ACT_STYLE_DISABLED;
                        }
                        uiDrawIcmActionBtn(c, btnX, btnY, btnW, 30, rows[i].value, nullptr,
                                           stBtn, activePress, p, &g_font24, &fonts::Font0, 5);
                        rightReserve = btnW + 16;
                    }
                    const int textX    = listX + (activePress ? 13 : 11);
                    const int textMaxW = (listX + listW - rightReserve) - textX;
                    const int cy0      = max(menuTopY, cardY);
                    const int cy1      = min(menuBotY, cardY + cardH);
                    if (textMaxW > 16 && cy1 > cy0) {
                        c.setClipRect(textX, cy0, textMaxW, cy1 - cy0);
                        c.setTextDatum(ML_DATUM);
                        c.setTextColor(activePress ? p.bright : p.primary);
                        const lgfx::IFont* lf = (c.textWidth(rows[i].label, &g_font30) <= textMaxW)
                                                    ? static_cast<const lgfx::IFont*>(&g_font30)
                                                    : static_cast<const lgfx::IFont*>(&g_font24);
                        c.drawString(rows[i].label, textX, midY, lf);
                    }
                } else {
                    const char* badgeTxt = (rows[i].value[0] != '\0') ? rows[i].value : nullptr;
                    uint32_t bFill = 0U, bEdge = 0U, bFg = 0U;
                    if (badgeTxt) {
                        if (strcmp(badgeTxt, "VAULT") == 0 || strcmp(badgeTxt, "LIVE") == 0 ||
                            strcmp(badgeTxt, "REC") == 0 || strcmp(badgeTxt, "ACTIVE") == 0 ||
                            strcmp(badgeTxt, "SAVED") == 0 || strcmp(badgeTxt, "SELECTED") == 0 ||
                            strcmp(badgeTxt, "ONLINE") == 0 || strcmp(badgeTxt, "MARRIED") == 0 ||
                            strcmp(badgeTxt, "FAKE MARRIED") == 0) {
                            bFill = 0x0A2A16UL; bEdge = COL_EMERALD; bFg = COL_EMERALD;
                        } else if (strcmp(badgeTxt, "PASSIVE") == 0) {
                            bFill = 0x0C1920UL; bEdge = 0x367F96UL; bFg = 0x7CCCE4UL;
                        } else if (strstr(badgeTxt, "VIRGIN") != nullptr || strcmp(badgeTxt, "NO SAVE") == 0 ||
                                   strcmp(badgeTxt, "N/A") == 0) {
                            bFill = 0x2A1C06UL; bEdge = COL_AMBER; bFg = COL_AMBER;
                        } else if (strcmp(badgeTxt, "OFFLINE") == 0 || strcmp(badgeTxt, "NO LINK") == 0) {
                            bFill = 0x3C0B0BUL; bEdge = COL_RED; bFg = COL_WHITE;
                        }
                    }
                    const int estRight = (rows[i].hasSubmenu ? 22 : 0) +
                                         (badgeTxt ? ((strcmp(badgeTxt, "ON") == 0 || strcmp(badgeTxt, "OFF") == 0) ? 78 : 114) : 0);
                    const int availW   = listW - 24 - estRight;
                    const lgfx::IFont* tf = (c.textWidth(rows[i].label, &g_font30) <= availW)
                                                ? static_cast<const lgfx::IFont*>(&g_font30)
                                                : static_cast<const lgfx::IFont*>(&g_font24);
                    uiDrawIcmCardRow(c, listX, cardY, listW, cardH,
                                     p, g_ux.borderStyle, false,
                                     rows[i].label, nullptr,
                                     tf, &g_font24,
                                     badgeTxt, bFill, bEdge, bFg,
                                     rows[i].hasSubmenu, 0U,
                                     menuTopY, menuBotY, activePress, &g_font24);
                }
                c.setClipRect(listX, menuTopY, listW, visH);
                continue;
            }

            if (kd == ROW_STEPPER) {
                // OEM ICM2 Main-Menu row with matte Saab [ - ] [ VALUE ] [ + ] keycaps
                const int cardY = ry + 2;
                const int cardH = rowH - 4;
                int xm = 0, xv = 0, xp = 0;
                modernStepperGeometry(xm, xv, xp);
                const int pillY = cardY + (cardH - 28) / 2;

                if (sel) {
                    c.fillRoundRect(listX, cardY, listW, cardH, 4, p.primary);
                    uiDrawSaabCaretH(c, listX + 13, midY, +1, 6, p.onPrimary, false);
                } else {
                    c.drawFastHLine(listX + 4, ry + rowH - 1, listW - 8, p.dim);
                }

                const int textX   = listX + (sel ? 28 : 10);
                const int lblMaxW = xm - 8 - textX;
                const int y0      = max(menuTopY, cardY);
                const int y1      = min(menuBotY, cardY + cardH);
                if (lblMaxW > 16 && y1 > y0) {
                    c.setClipRect(textX, y0, lblMaxW, y1 - y0);
                    c.setTextDatum(ML_DATUM);
                    c.setTextColor(sel ? p.onPrimary : p.primary);
                    const lgfx::IFont* lf = (c.textWidth(rows[i].label, &g_font30) <= lblMaxW)
                                                ? static_cast<const lgfx::IFont*>(&g_font30)
                                                : static_cast<const lgfx::IFont*>(&g_font24);
                    c.drawString(rows[i].label, textX, midY, lf);
                    c.setClipRect(listX, menuTopY, listW, visH);
                }

                const bool holdM = g_ui.stepperHolding && g_ui.stepperHoldScr == scr &&
                                   g_ui.stepperHoldRow == i && g_ui.stepperHoldDir < 0;
                const bool holdP = g_ui.stepperHolding && g_ui.stepperHoldScr == scr &&
                                   g_ui.stepperHoldRow == i && g_ui.stepperHoldDir > 0;
                uiDrawIcmActionBtn(c, xm, pillY, STEP_PILL_W, 28, "-", nullptr,
                                   holdM ? UI_ACT_STYLE_PRIMARY : UI_ACT_STYLE_NEUTRAL, holdM,
                                   p, &g_font24, &fonts::Font0, 5);
                uiDrawIcmPillBadge(c, xv, pillY, STEP_VAL_W, 28,
                                   rows[i].value,
                                   sel ? 0x0E1318UL : uiRecessedWellCol(p),
                                   sel ? 0x050709UL : p.line,
                                   COL_AMBER, &g_font24, 5);
                uiDrawIcmActionBtn(c, xp, pillY, STEP_PILL_W, 28, "+", nullptr,
                                   holdP ? UI_ACT_STYLE_PRIMARY : UI_ACT_STYLE_NEUTRAL, holdP,
                                   p, &g_font24, &fonts::Font0, 5);
                continue;
            }

            if (kd == ROW_ACTION) {
                const int cardY = ry + 2;
                const int cardH = rowH - 4;
                if (sel) {
                    c.fillRoundRect(listX, cardY, listW, cardH, 4, p.primary);
                    uiDrawSaabCaretH(c, listX + 13, midY, +1, 6, p.onPrimary, false);
                } else {
                    c.drawFastHLine(listX + 4, ry + rowH - 1, listW - 8, p.dim);
                }
                int rightReserve = 10;
                if (rows[i].value[0] != '\0') {
                    const int btnW = max(72, c.textWidth(rows[i].value, &g_font24) + 22);
                    const int btnX = listX + listW - 6 - btnW;
                    const int btnY = cardY + (cardH - 28) / 2;
                    uiDrawIcmActionBtn(c, btnX, btnY, btnW, 28, rows[i].value, nullptr,
                                       UI_ACT_STYLE_ACCENT, false, p, &g_font24, &fonts::Font0, 5);
                    rightReserve = btnW + 14;
                }
                const int textX   = listX + (sel ? 28 : 10);
                const int lblMaxW = (listX + listW - rightReserve) - textX;
                const int y0      = max(menuTopY, cardY);
                const int y1      = min(menuBotY, cardY + cardH);
                if (lblMaxW > 16 && y1 > y0) {
                    c.setClipRect(textX, y0, lblMaxW, y1 - y0);
                    c.setTextDatum(ML_DATUM);
                    c.setTextColor(sel ? p.onPrimary : p.primary);
                    c.drawString(rows[i].label, textX, midY, &g_font30);
                    c.setClipRect(listX, menuTopY, listW, visH);
                }
                continue;
            }

            // ---- Pure OEM Saab ICM2 Main-Menu Row Style (mirrors drawHomeScreen 1:1) ----
            if (sel && kd != ROW_INFO) {
                c.fillRoundRect(listX, ry + 2, listW, rowH - 4, 5, p.primary);
            } else {
                if (sel) c.drawRoundRect(listX, ry + 2, listW, rowH - 4, 5, p.line);
                c.drawFastHLine(listX + 4, ry + rowH - 1, listW - 8, p.dim);
            }
            const bool hiSel  = sel && kd != ROW_INFO;
            const uint32_t fg = hiSel ? p.onPrimary
                                      : ((kd == ROW_INFO) ? uiSubtleTextCol(p) : (rows[i].placeholder ? p.bright : p.primary));
            int rightReserve  = 10;
            if (rows[i].hasSubmenu) {
                c.setTextDatum(MR_DATUM);
                c.setTextColor(fg);
                c.drawString(">", listX + listW - 8, midY, &g_font30);
                rightReserve = 30;
            }
            const bool valIsOn  = !rows[i].hasSubmenu && (kd != ROW_INFO) && (strcmp(rows[i].value, "ON") == 0);
            const bool valIsOff = !rows[i].hasSubmenu && (kd != ROW_INFO) && (strcmp(rows[i].value, "OFF") == 0);
            if (valIsOn || valIsOff) {
                const int swW = 66;
                const int swH = min(28, rowH - 10);
                const int swX = listX + listW - 6 - swW;
                const int swY = ry + (rowH - swH) / 2;
                uiDrawSaabOnOffSwitch(c, swX, swY, swW, swH, valIsOn, hiSel, p, &g_font24, 5);
                rightReserve = swW + 14;
            } else if (rows[i].value[0] != '\0') {
                c.setTextDatum(MR_DATUM);
                c.setTextColor(hiSel ? p.onPrimary : ((kd == ROW_INFO) ? p.bright : COL_AMBER));
                c.drawString(rows[i].value, listX + listW - rightReserve, midY, &g_font24);
                rightReserve += c.textWidth(rows[i].value, &g_font24) + 10;
            }

            c.setTextDatum(ML_DATUM);
            c.setTextColor(fg);
            int lblX = listX + (hiSel ? 30 : 10);
            if (hiSel) {
                c.drawString(">", listX + 8, midY, &g_font30);
            }
            if (kd == ROW_SWATCH) {
                // Colour preset swatch chip
                c.fillRoundRect(lblX, ry + 9, 26, rowH - 18, 4, rows[i].swatch);
                c.drawRoundRect(lblX, ry + 9, 26, rowH - 18, 4, hiSel ? p.onPrimary : p.line);
                lblX += 34;
            }
            const int lblMaxW   = (listX + listW - rightReserve) - lblX;
            const int rowClipY0 = max(menuTopY, ry);
            const int rowClipY1 = min(menuBotY, ry + rowH);
            if (lblMaxW > 16 && rowClipY1 > rowClipY0) {
                c.setClipRect(lblX, rowClipY0, lblMaxW, rowClipY1 - rowClipY0);
                c.drawString(rows[i].label, lblX, midY, (kd == ROW_INFO) ? &g_font24 : &g_font30);
                c.setClipRect(listX, menuTopY, listW, visH);
            }
        }

        c.clearClipRect();
    }

    // Shared ICM2 recessed scroll indicator (identical on every list screen)
    const int sbX    = ICM_LCD_WIDTH - SCROLLBAR_W - 4;
    const int sbVisH = effectiveBodyBot(scr, false) - menuTopY;
    const int totalH = listTotalHeight(scr, count);
    uiDrawIcmScrollbar(c, sbX, menuTopY, sbVisH, totalH, f.scrollPx, SCROLLBAR_W, p);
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

    // 3. Bottom Live Preview + [ STOCK SAAB ] + [ SAVE TO NVS ] (top-left < BACK handles nav)
    if (c.intersectsY(actY, actH)) {
        c.fillRoundRect(10, actY, 138, actH, 5, p.card);
        c.drawRoundRect(10, actY, 138, actH, 5, p.line);
        c.setTextDatum(TL_DATUM);
        c.setTextColor(p.primary);
        c.drawString("LIVE THEME", 16, actY + 5, &fonts::Font2);
        c.fillRoundRect(16, actY + 22, 126, actH - 27, 4, p.primary);
        c.setTextDatum(MC_DATUM);
        c.setTextColor(p.onPrimary);
        c.drawString("PREVIEW", 79, actY + 22 + (actH - 27) / 2, &fonts::Font2);

        const bool unsaved = !themesEqual(g_ui.liveTheme, g_ui.savedTheme);
        uiDrawIcmActionBtn(c, 158, actY, 148, actH, "STOCK SAAB", nullptr,
                           UI_ACT_STYLE_NEUTRAL, false, p, &g_font24, &fonts::Font2, 6);
        uiDrawIcmActionBtn(c, 316, actY, 154, actH, "SAVE THEME", nullptr,
                           UI_ACT_STYLE_PRIMARY, unsaved, p, &g_font24, &fonts::Font2, 6);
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
        if (c.intersectsY(rStart.y, rStart.h)) {
            const bool pushOn        = dashPushStartEnabled();
            const bool engineRunning = (st.rpm >= PUSH_START_RPM_CUTOFF);
            const bool crankingNow   = pushOn && !engineRunning &&
                                       (g_ui.dashStartCommitted || ((st.crankStatus & ICM_CRANK_ST_ACTIVE) != 0U) || dashCanCtrlIsCranking());
            const bool armHeld       = pushOn && !engineRunning && g_ui.dashStartTouchDown && !crankingNow;
            const bool inCooldown    = pushOn && !engineRunning && !crankingNow &&
                                       (((st.crankStatus & ICM_CRANK_ST_COOLDOWN) != 0U) ||
                                        (g_ui.launchCooldownUntilMs != 0U && static_cast<int32_t>(nowMs - g_ui.launchCooldownUntilMs) < 0));
            const bool sel           = (selIdx == 11);
            const uint32_t bg = (!pushOn || engineRunning) ? COL_OEM_CHARCOAL
                              : (crankingNow ? COL_BOOST_RED
                              : (inCooldown ? COL_SLATE_BG
                              : (armHeld ? 0x6A1212UL : 0x3A0B0BUL)));
            const uint32_t bd = !pushOn ? (sel ? p.primary : p.dim)
                              : (engineRunning ? p.dim
                              : (crankingNow ? COL_WHITE
                              : (inCooldown ? COL_AMBER
                              : (sel ? COL_WHITE : COL_RED))));
            const uint32_t fg = (!pushOn || engineRunning) ? p.dim : (inCooldown ? COL_AMBER : COL_WHITE);

            drawOemSculptedButton(c, rStart.x, rStart.y, rStart.w, rStart.h, 10, bg, bd,
                                  crankingNow || armHeld, crankingNow);
            c.setTextDatum(MC_DATUM);
            c.setTextColor(fg);
            if (!pushOn) {
                c.drawString("START", rStart.x + rStart.w / 2, rStart.y + 28, &g_font30);
                c.setTextColor(p.dim);
                c.drawString("ENABLE IN SETTINGS", rStart.x + rStart.w / 2, rStart.y + 56, &fonts::Font2);
            } else if (engineRunning) {
                char rpmBuf[28];
                snprintf(rpmBuf, sizeof(rpmBuf), "%u RPM", static_cast<unsigned>(st.rpm));
                c.drawString("RUNNING", rStart.x + rStart.w / 2, rStart.y + 26, &g_font30);
                c.setTextColor(p.dim);
                c.drawString(rpmBuf, rStart.x + rStart.w / 2, rStart.y + 54, &fonts::Font2);
            } else if (crankingNow) {
                c.drawString("CRANKING...", rStart.x + rStart.w / 2, rStart.y + 28, &g_font30);
                const uint32_t el = min<uint32_t>(PUSH_START_MAX_CRANK_MS, nowMs - g_ui.dashStartCommitMs);
                const int pw = static_cast<int>((static_cast<uint32_t>(rStart.w - 32) * el) / PUSH_START_MAX_CRANK_MS);
                c.fillRoundRect(rStart.x + 16, rStart.y + rStart.h - 16, rStart.w - 32, 6, 3, COL_OEM_WELL);
                if (pw > 2) {
                    c.fillRoundRect(rStart.x + 16, rStart.y + rStart.h - 16, pw, 6, 3, COL_WHITE);
                }
            } else if (inCooldown) {
                c.drawString("COOLDOWN", rStart.x + rStart.w / 2, rStart.y + 28, &g_font30);
                c.setTextColor(COL_WHITE);
                c.drawString("WAIT TO RE-CRANK", rStart.x + rStart.w / 2, rStart.y + 56, &fonts::Font2);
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

    const bool hasBack         = ((g_ui.depth > 1U) || (g_ui.shellApp != UI_SHELL_NONE)) &&
                                 !flasherUiBackLocked(scr) && !tcmModUiBackLocked(scr);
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
    const bool otActive    = s_alertRt.cltTripped || s_alertRt.atfTripped ||
                             s_alertRt.oilTripped || s_alertRt.lvlTripped;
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
        if (visMode == 2U) return; // Completely hidden after 5 s continuous LIVE
        uint32_t fg = COL_RED, bg = 0x2C0808UL;
        if (visMode == 1U)      { fg = COL_EMERALD; bg = 0x092412UL; }
        else if (visMode == 3U) { fg = COL_AMBER;   bg = COL_SLATE_BG; }
        else if (visMode == 4U) { fg = 0x6FD3EAUL;  bg = 0x0B2A33UL; }
        c.fillRoundRect(lx, pillY, 22, pillH, 4, bg);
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
        const bool useF = (g_ux.tempUnitF != 0U);
        uint32_t badgeBg = COL_BOOST_RED;
        if (s_alertRt.oilTripped) {
            snprintf(hotBadge, sizeof(hotBadge), "OIL LOW");
        } else if (s_alertRt.cltTripped) {
            const int v = useF ? static_cast<int>(g_ui.overTempLastCltF)
                               : static_cast<int>(lroundf((static_cast<float>(g_ui.overTempLastCltF) - 32.0f) * (5.0f / 9.0f)));
            snprintf(hotBadge, sizeof(hotBadge), "HOT %d%c", v, useF ? 'F' : 'C');
        } else if (s_alertRt.lvlTripped) {
            snprintf(hotBadge, sizeof(hotBadge), "LOW CLT");
        } else {
            badgeBg = 0xC8640AUL;
            const int v = useF ? static_cast<int>(g_ui.overTempLastIatF)
                               : static_cast<int>(lroundf((static_cast<float>(g_ui.overTempLastIatF) - 32.0f) * (5.0f / 9.0f)));
            snprintf(hotBadge, sizeof(hotBadge), "ATF %d%c", v, useF ? 'F' : 'C');
        }
        c.fillRoundRect(lx, pillY, 86, pillH, 4, badgeBg);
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

// Word-wrap helper for single-page Quick DTC fault descriptions
void qscanWrapDesc(StripCanvas& c, const char* text, const lgfx::IFont* font, int maxW,
                   char outLines[3][76], uint8_t& outCount) {
    outCount = 0U;
    if (!text || !text[0] || maxW <= 24) return;
    const char* p = text;
    char one[2] = { 0, 0 };
    while (*p && outCount < 3U) {
        while (*p == ' ') ++p;
        if (!*p) break;
        int w = 0;
        size_t fit = 0U, lastSp = 0U;
        while (p[fit] && fit < 71U) {
            one[0] = p[fit];
            const int cw = c.textWidth(one, font);
            if (w + cw > maxW) break;
            w += cw;
            if (p[fit] == ' ') lastSp = fit;
            ++fit;
        }
        size_t take = fit;
        if (p[fit] != '\0' && lastSp > 0U) take = lastSp;
        if (take == 0U) take = (fit > 0U) ? fit : 1U;
        memcpy(outLines[outCount], p, take);
        outLines[outCount][take] = '\0';
        p += take;
        outCount++;
        if (outCount == 3U && *p) {
            size_t n = strlen(outLines[2]);
            if (n > 68U) n = 68U;
            memcpy(outLines[2] + n, "...", 4U);
        }
    }
}

void qscanDtcSwipePage(int16_t deltaX) {
    if (g_ui.confirmKind != UI_CONFIRM_NONE) return;
    const size_t cnt = s_uiDtcCount;
    if (cnt == 0U) return;
    if (cnt == 1U) {
        showToast("1 / 1 DTC PAGE", 900UL);
        return;
    }
    const int c = static_cast<int>(cnt);
    int idx = constrain(curFrame().selectedIdx, 0, c - 1);
    if (deltaX < 0)      idx = (idx + 1) % c;
    else if (deltaX > 0) idx = (idx + c - 1) % c;
    else return;
    curFrame().selectedIdx = idx;
    g_displayHw.armPageTransition((deltaX < 0) ? -1 : +1,
                                  QSCAN_LIST_TOP + 25, UI_BODY_BOT,
                                  g_ux.transStyle, g_ui.pal.primary);
    markDirtyYRange(UI_CONTENT_TOP, ICM_LCD_HEIGHT);
}

// Quick DTC single-page layout constants (matches SD FLASHER detail card architecture)
constexpr int QSCAN_HDR_Y      = QSCAN_LIST_TOP;        // 45
constexpr int QSCAN_HDR_H      = 24;                    // 45..69
constexpr int QSCAN_CARD_X     = 8;
constexpr int QSCAN_CARD_Y     = QSCAN_HDR_Y + QSCAN_HDR_H + 3; // 72
constexpr int QSCAN_CARD_W     = ICM_LCD_WIDTH - 16;    // 464
constexpr int QSCAN_CARD_H     = QSCAN_LIST_BOT - QSCAN_CARD_Y; // 168 (72..240)
constexpr int QSCAN_WIS_BTN_X  = QSCAN_CARD_X + QSCAN_CARD_W - 166; // 306
constexpr int QSCAN_WIS_BTN_Y  = QSCAN_CARD_Y + QSCAN_CARD_H - 42;  // 198
constexpr int QSCAN_WIS_BTN_W  = 156;
constexpr int QSCAN_WIS_BTN_H  = 34;

void drawQscanDtcScreen(StripCanvas& c, const VehicleStateSnapshot& st) {
    const UiThemePalette& p = g_ui.pal;
    const StackFrame& f     = curFrame();
    const uint32_t nowMs    = millis();
    const size_t count      = s_uiDtcCount;
    c.setTextSize(1.0f, 1.0f);

    const int listTop  = QSCAN_LIST_TOP;
    const int listVisH = QSCAN_LIST_VIS_H;

    if (c.intersectsY(listTop, listVisH)) {
        c.setClipRect(0, listTop, ICM_LCD_WIDTH, listVisH);
        if (count == 0U) {
            const bool busy = st.dtcScanRunning || st.dtcClearRunning;
            const int panX  = 8;
            const int panY  = listTop + 8;
            const int panW  = ICM_LCD_WIDTH - 16;
            const int panH  = 172;
            uiDrawIcmRecessedPanel(c, panX, panY, panW, panH, p,
                                   "GMLAN / KWP2000 MULTI-ECU SCANNER",
                                   busy ? COL_AMBER : 0U, 8);

            drawLinkBadge(c, panX + panW - 158, panY + 6, 72, 18, true, icmS3BusLinkState(ICM_BUS_PBUS));
            drawLinkBadge(c, panX + panW - 80,  panY + 6, 72, 18, false, icmS3BusLinkState(ICM_BUS_IBUS));

            const int cx = panX + panW / 2;
            c.setTextDatum(MC_DATUM);
            c.setTextColor(busy ? COL_AMBER : p.primary);
            const char* headTxt = st.dtcScanRunning  ? "QUERYING 18 ECUs..."
                                : (st.dtcClearRunning ? "CLEARING ALL DTCs..."
                                                      : "NO DTCs STORED");
            c.drawString(headTxt, cx, panY + 62, &g_font30);

            const uint8_t sweepPh = static_cast<uint8_t>((nowMs / 10UL) & 0xFFUL);
            uiDrawIcmProgressBar(c, panX + 26, panY + 96, panW - 52, 11,
                                 busy ? 0U : 100U, busy, sweepPh, p,
                                 busy ? COL_AMBER : uiBlendRgb(p.panel, p.primary, 90U));

            const char* subTxt = st.dtcScanRunning  ? "SWEEPING P-BUS (500K) & I-BUS (33.3K) · O-BUS ALIVE"
                               : (st.dtcClearRunning ? "BROADCASTING GMLAN $04 / KWP2000 $14 CLEAR..."
                               : (st.dtcLastOpResult == 1U ? "Stop engine (RPM 0) to clear DTCs"
                                                           : "TAP SCAN BELOW TO QUERY POWERTRAIN & BODY ECUs"));
            c.setTextDatum(MC_DATUM);
            c.setTextColor((st.dtcLastOpResult == 1U && !busy) ? COL_AMBER : uiSubtleTextCol(p));
            c.drawString(subTxt, cx, panY + 136, &fonts::Font2);
        } else {
            const int pageIdx = constrain(f.selectedIdx, 0, static_cast<int>(count) - 1);
            const DtcEntry& e = s_uiDtcEntries[pageIdx];

            // 1. Overview Scan Header + Page Dots + [<] [ 1 / N ] [>]
            if (c.intersectsY(QSCAN_HDR_Y, QSCAN_HDR_H)) {
                uiDrawIcmRecessedPanel(c, 8, QSCAN_HDR_Y, ICM_LCD_WIDTH - 16, QSCAN_HDR_H, p, nullptr, 0U, 5);
                char ovTxt[36];
                if (st.dtcScanRunning) {
                    snprintf(ovTxt, sizeof(ovTxt), "RESCANNING ECUs...");
                } else if (st.dtcClearRunning) {
                    snprintf(ovTxt, sizeof(ovTxt), "CLEARING DTCs...");
                } else {
                    snprintf(ovTxt, sizeof(ovTxt), "%u STORED FAULT%s",
                             static_cast<unsigned>(count), (count == 1U) ? "" : "S");
                }
                c.setTextDatum(ML_DATUM);
                c.setTextColor((st.dtcScanRunning || st.dtcClearRunning) ? COL_AMBER : p.bright);
                c.drawString(ovTxt, 16, QSCAN_HDR_Y + QSCAN_HDR_H / 2, &g_font24);

                // Centered pagination dots (up to 9 visible dots)
                const int maxDots = (count > 9U) ? 9 : static_cast<int>(count);
                if (maxDots > 1) {
                    const int activeDot = (count > 9U)
                                              ? ((pageIdx * (maxDots - 1)) / static_cast<int>(count - 1U))
                                              : pageIdx;
                    const int totalDotsW = (maxDots - 1) * 10 + 12;
                    int dx = 238 - totalDotsW / 2;
                    const int dy = QSCAN_HDR_Y + QSCAN_HDR_H / 2;
                    for (int d = 0; d < maxDots; ++d) {
                        if (d == activeDot) {
                            c.fillRoundRect(dx, dy - 2, 12, 5, 2, p.primary);
                            dx += 16;
                        } else {
                            c.fillCircle(dx + 2, dy, 2, p.dim);
                            dx += 10;
                        }
                    }
                }

                // [<] [ 1 / N ] [>] pagination controls
                char pgBuf[20];
                snprintf(pgBuf, sizeof(pgBuf), "%d / %u", pageIdx + 1, static_cast<unsigned>(count));
                if (count > 1U) {
                    uiDrawIcmPillBadge(c, 336, QSCAN_HDR_Y + 2, 30, 20, "<",
                                       p.card, p.line, p.primary, &fonts::Font2, 4);
                }
                uiDrawIcmPillBadge(c, 370, QSCAN_HDR_Y + 2, 64, 20, pgBuf,
                                   p.card, p.primary, p.bright, &fonts::Font2, 4);
                if (count > 1U) {
                    uiDrawIcmPillBadge(c, 438, QSCAN_HDR_Y + 2, 30, 20, ">",
                                       p.card, p.line, p.primary, &fonts::Font2, 4);
                }
            }

            // 2. Single-DTC Full Detail Card (SD FLASHER elevated ICM2 card style)
            if (c.intersectsY(QSCAN_CARD_Y, QSCAN_CARD_H)) {
                const bool isMil     = (e.status & 0x80U) != 0U;
                const bool isActive  = (e.status & 0x09U) != 0U;
                const bool isHistory = (e.status & 0x20U) != 0U;
                const uint32_t sevCol = isMil ? COL_BOOST_RED : (isActive ? COL_AMBER : p.primary);
                const uint32_t cardFill = uiBlendRgb(0x10151BUL, p.panel, 96U);

                c.fillRoundRect(QSCAN_CARD_X, QSCAN_CARD_Y, QSCAN_CARD_W, QSCAN_CARD_H, 7, cardFill);
                c.drawFastHLine(QSCAN_CARD_X + 6, QSCAN_CARD_Y + 1, QSCAN_CARD_W - 12,
                                uiBlendRgb(cardFill, p.bright, 20U));
                uiDrawIcmFrame(c, QSCAN_CARD_X, QSCAN_CARD_Y, QSCAN_CARD_W, QSCAN_CARD_H, 7,
                               p, g_ux.borderStyle, false);
                c.fillRoundRect(QSCAN_CARD_X + 3, QSCAN_CARD_Y + 6, 4, QSCAN_CARD_H - 12, 2, sevCol);

                // Full DTC code (with symptom/failure-type byte)
                char fullCode[20];
                snprintf(fullCode, sizeof(fullCode), "%s-%02X",
                         e.code, static_cast<unsigned>(e.failure_type));
                c.setTextDatum(TL_DATUM);
                c.setTextColor(sevCol);
                c.drawString(fullCode, QSCAN_CARD_X + 14, QSCAN_CARD_Y + 6, &g_font30);

                const int codeEndW = c.textWidth(fullCode, &g_font30);
                char modBuf[24];
                snprintf(modBuf, sizeof(modBuf), "%s · %s",
                         e.ecu_tag[0] ? e.ecu_tag : "ECU",
                         (e.bus_id == ICM_BUS_IBUS) ? "I-BUS" : "P-BUS");
                const int modW = min(114, static_cast<int>(c.textWidth(modBuf, &fonts::Font2)) + 14);
                uiDrawIcmPillBadge(c, QSCAN_CARD_X + 22 + codeEndW, QSCAN_CARD_Y + 10, modW, 21, modBuf,
                                   uiRecessedWellCol(p), p.primary, p.bright, &fonts::Font2, 4);

                // Right-aligned status badges (MIL + ACTIVE / HISTORY)
                int badgeRight = QSCAN_CARD_X + QSCAN_CARD_W - 8;
                const char* stLbl = isActive ? "ACTIVE" : (isHistory ? "HISTORY" : e.stateStr);
                const uint32_t stBg = isActive ? 0x2A1C06UL : uiRecessedWellCol(p);
                const uint32_t stBd = isActive ? COL_AMBER  : p.line;
                const uint32_t stFg = isActive ? COL_AMBER  : p.bright;
                uiDrawIcmPillBadge(c, badgeRight - 76, QSCAN_CARD_Y + 10, 76, 21, stLbl,
                                   stBg, stBd, stFg, &fonts::Font2, 4);
                badgeRight -= 80;
                if (isMil) {
                    uiDrawIcmPillBadge(c, badgeRight - 46, QSCAN_CARD_Y + 10, 46, 21, "MIL",
                                       0x3C0B0BUL, COL_RED, COL_WHITE, &fonts::Font2, 4);
                } else if (isActive && isHistory) {
                    uiDrawIcmPillBadge(c, badgeRight - 48, QSCAN_CARD_Y + 10, 48, 21, "HIST",
                                       uiRecessedWellCol(p), p.line, uiSubtleTextCol(p), &fonts::Font2, 4);
                }

                // Recessed fault details & symptom well
                const int wellX = QSCAN_CARD_X + 12;
                const int wellY = QSCAN_CARD_Y + 38;
                const int wellW = QSCAN_CARD_W - 22;
                const int wellH = 82;
                uiDrawIcmRecessedPanel(c, wellX, wellY, wellW, wellH, p, nullptr, 0U, 5);

                char symLine[84];
                snprintf(symLine, sizeof(symLine), "SYMPTOM $%02X: %s",
                         static_cast<unsigned>(e.failure_type),
                         e.symptom[0] ? e.symptom : "General / Base Fault");
                c.setClipRect(wellX + 6, wellY + 2, wellW - 96, 17);
                c.setTextDatum(TL_DATUM);
                c.setTextColor(p.primary);
                c.drawString(symLine, wellX + 8, wellY + 3, &fonts::Font2);
                c.clearClipRect();

                char rawStBuf[24];
                snprintf(rawStBuf, sizeof(rawStBuf), "STAT $%02X", static_cast<unsigned>(e.status));
                c.setTextDatum(TR_DATUM);
                c.setTextColor(uiSubtleTextCol(p));
                c.drawString(rawStBuf, wellX + wellW - 8, wellY + 3, &fonts::Font2);
                c.drawFastHLine(wellX + 6, wellY + 21, wellW - 12, p.line);

                char wrapped[3][76]{};
                uint8_t nLines = 0U;
                qscanWrapDesc(c, e.desc[0] ? e.desc : "Manufacturer Diagnostic Trouble Code",
                              &fonts::Font2, wellW - 16, wrapped, nLines);
                c.setTextDatum(TL_DATUM);
                c.setTextColor(p.bright);
                for (uint8_t ln = 0U; ln < nLines; ++ln) {
                    c.drawString(wrapped[ln], wellX + 8, wellY + 25 + static_cast<int>(ln) * 18, &fonts::Font2);
                }

                // Bottom row inside DTC card: Swipe cue on left + prominent ICM2 SAABWIS button on right
                c.setTextDatum(ML_DATUM);
                c.setTextColor(uiSubtleTextCol(p));
                c.drawString((count > 1U) ? "< SWIPE CARD LEFT / RIGHT >" : "SINGLE STORED DTC PAGE",
                             QSCAN_CARD_X + 16, QSCAN_WIS_BTN_Y + QSCAN_WIS_BTN_H / 2, &fonts::Font2);

                uiDrawIcmActionBtn(c, QSCAN_WIS_BTN_X, QSCAN_WIS_BTN_Y, QSCAN_WIS_BTN_W, QSCAN_WIS_BTN_H,
                                   "SAABWIS", nullptr,
                                   UI_ACT_STYLE_ACCENT, true, p, &g_font24, &fonts::Font0, 6);
            }
        }
        c.clearClipRect();
    }

    if (c.intersectsY(QSCAN_BTN_Y, QSCAN_BTN_H + 2)) {
        const bool clrArmed = (g_ui.dtcClearArmUntilMs != 0U) && (static_cast<int32_t>(nowMs - g_ui.dtcClearArmUntilMs) < 0);
        uiDrawIcmActionBtn(c, QSCAN_SCAN_X, QSCAN_BTN_Y, QSCAN_BTN_W, QSCAN_BTN_H,
                           st.dtcScanRunning ? "SCANNING" : ((count > 0U) ? "RESCAN" : "SCAN"), nullptr,
                           st.dtcScanRunning ? UI_ACT_STYLE_WARN : UI_ACT_STYLE_PRIMARY,
                           st.dtcScanRunning, p, &g_font24, &fonts::Font0, 7);

        uiDrawIcmActionBtn(c, QSCAN_CLEAR_X, QSCAN_BTN_Y, QSCAN_BTN_W, QSCAN_BTN_H,
                           st.dtcClearRunning ? "CLEARING" : (clrArmed ? "CONFIRM" : "CLEAR DTCs"), nullptr,
                           UI_ACT_STYLE_DANGER, clrArmed || st.dtcClearRunning,
                           p, &g_font24, &fonts::Font0, 7);
    }
}

int logBtnHeight() {
    return isSwipeNavActive(SCR_SPECIAL_LOGGING, false) ? 58 : LOG_BTN_H;
}

int logFlushBtnY() {
    return isSwipeNavActive(SCR_SPECIAL_LOGGING, false) ? (effectiveBodyBot(SCR_SPECIAL_LOGGING, false) - 34) : LOG_FLUSH_Y;
}

// SECURITY ACCESS pinned Saab Matte authorization/vault banner + COMFORT & EXTRA BLINKERS 32 px tab bar
static const char* const kBlinkersTabLabels[2] = { "COMFORT", "EXTRA BLINKERS" };

void drawSecurityAccessBanner(StripCanvas& c, const VehicleStateSnapshot& st) {
    (void)st;
    if (!c.intersectsY(SAS_BANNER_Y, SAS_BANNER_H)) return;

    const UiThemePalette& p = g_ui.pal;
    c.setTextSize(1.0f, 1.0f);
    const int bx = 8;
    const int by = SAS_BANNER_Y;
    const int bw = ICM_LCD_WIDTH - 16;
    const int bh = SAS_BANNER_H;

    const uint32_t matteWell = uiBlendRgb(0x10161CUL, p.panel, 88U);
    const uint32_t hairline  = uiBlendRgb(0x2D3843UL, p.line, 110U);
    const bool noBin         = (s_sasUiInfo.status == SasCardStatus::NO_BIN);
    const bool authOk        = s_secVaultStatus.cardAuthorized;
    const bool vaultOk       = authOk && s_secVaultStatus.vaultReady;
    const uint32_t barCol    = vaultOk ? COL_EMERALD : (noBin ? COL_RED : COL_AMBER);

    c.fillRoundRect(bx, by, bw, bh, 5, matteWell);
    c.drawRoundRect(bx, by, bw, bh, 5, uiBlendRgb(hairline, barCol, 90U));
    c.fillRoundRect(bx + 3, by + 6, 3, bh - 12, 1, barCol);

    if (!authOk) {
        constexpr int kPillW = 86;
        const int pillX = bx + bw - kPillW - 8;
        uiDrawIcmPillBadge(c, pillX, by + 6, kPillW, 21,
                           noBin ? "NO BIN" : "NO SAS",
                           noBin ? 0x3C0B0BUL : 0x2A1C06UL,
                           barCol, barCol, &fonts::Font2, 4);

        c.setClipRect(bx + 13, by + 3, pillX - bx - 18, 28);
        c.setTextDatum(ML_DATUM);
        c.setTextColor(barCol);
        c.drawString("NO SECURITY ACCESS ON TECH2.BIN", bx + 14, by + 16, &g_font24);
        c.clearClipRect();

        c.drawFastHLine(bx + 13, by + 33, bw - 22, hairline);

        const char* g1 = "Authorize tech2.bin via TIS/GlobalTIS first,";
        const char* g2 = "or load a saved vehicle from Backups.";
        const int innerW = bw - 24;
        const lgfx::IFont* gf = (c.textWidth(g1, &g_font24) <= innerW)
                                    ? static_cast<const lgfx::IFont*>(&g_font24)
                                    : static_cast<const lgfx::IFont*>(&fonts::Font2);
        c.setTextDatum(ML_DATUM);
        c.setTextColor(p.bright);
        c.drawString(g1, bx + 14, by + 48, gf);
        c.setTextColor(uiSubtleTextCol(p));
        c.drawString(g2, bx + 14, by + 69, gf);
    } else {
        constexpr int kPillW = 108;
        const int pillX = bx + bw - kPillW - 8;
        uiDrawIcmPillBadge(c, pillX, by + 8, kPillW, 22,
                           vaultOk ? "VAULT READY" : "VAULT ERR",
                           vaultOk ? 0x0A2A16UL : 0x2A1C06UL,
                           barCol, barCol, &fonts::Font2, 4);

        const bool hasVaultVin = (s_secVaultStatus.activeVin[0] != '\0' && strcmp(s_secVaultStatus.activeVin, "NONE") != 0);
        const char* vinStr = hasVaultVin ? s_secVaultStatus.activeVin : s_sasUiInfo.vin;
        const int vinMaxW  = pillX - bx - 20;
        c.setClipRect(bx + 13, by + 3, vinMaxW, 34);
        c.setTextDatum(ML_DATUM);
        c.setTextColor(p.bright);
        const lgfx::IFont* vf = (c.textWidth(vinStr, &g_font30) <= vinMaxW)
                                    ? static_cast<const lgfx::IFont*>(&g_font30)
                                    : static_cast<const lgfx::IFont*>(&g_font24);
        c.drawString(vinStr, bx + 14, by + 20, vf);
        c.clearClipRect();

        c.drawFastHLine(bx + 13, by + 41, bw - 22, hairline);

        const unsigned nSolved = static_cast<unsigned>(s_secVaultStatus.solvedCount);
        const unsigned nTotal  = (s_sasUiInfo.seedsTotal >= s_secVaultStatus.solvedCount)
                                     ? static_cast<unsigned>(s_sasUiInfo.seedsTotal)
                                     : nSolved;
        char detBuf[64];
        if (s_secVaultStatus.modelYear != 0U) {
            snprintf(detBuf, sizeof(detBuf), "MY%u  ·  %u/%u KEYS  ·  %s/%s",
                     static_cast<unsigned>(s_secVaultStatus.modelYear),
                     nSolved, nTotal,
                     s_sasUiInfo.code1, s_sasUiInfo.code2);
        } else {
            snprintf(detBuf, sizeof(detBuf), "%u/%u KEYS  ·  PIN %s/%s",
                     nSolved, nTotal,
                     s_sasUiInfo.code1, s_sasUiInfo.code2);
        }
        const int detMaxW = bw - 122;
        c.setClipRect(bx + 13, by + 44, detMaxW, 36);
        c.setTextDatum(ML_DATUM);
        c.setTextColor(p.primary);
        const lgfx::IFont* df = (c.textWidth(detBuf, &g_font24) <= detMaxW)
                                    ? static_cast<const lgfx::IFont*>(&g_font24)
                                    : static_cast<const lgfx::IFont*>(&fonts::Font2);
        c.drawString(detBuf, bx + 14, by + 62, df);
        c.clearClipRect();

        c.setTextDatum(MR_DATUM);
        c.setTextColor(vaultOk ? COL_EMERALD : COL_AMBER);
        c.drawString("sec_vault.bin", bx + bw - 10, by + 62, &fonts::Font2);
    }
}

void drawBlinkersTabBar(StripCanvas& c) {
    if (!c.intersectsY(BLINKERS_TAB_Y, BLINKERS_TAB_H)) return;
    uiDrawMatteSegmentedTabs(c, 8, BLINKERS_TAB_Y, ICM_LCD_WIDTH - 16, BLINKERS_TAB_H,
                             kBlinkersTabLabels, 2, static_cast<int>(s_blinkersTab),
                             g_ui.pal, &g_font24);
}

void drawLoggingScreen(StripCanvas& c, const VehicleStateSnapshot& st) {
    const UiThemePalette& p = g_ui.pal;
    c.setTextSize(1.0f, 1.0f);

    const int cardY = LOG_CARD_Y - 2;   // 47
    const int cardH = LOG_CARD_H + 4;   // 54 (47..101, clears LOG_BTN_GY0=107)
    if (c.intersectsY(cardY, cardH)) {
        const bool hasAlert  = (st.sdAlert != SD_ALERT_NONE) || (!st.sdReady);
        const bool recording = (st.loggingMode != LOG_OFF);
        const uint32_t accent = hasAlert ? COL_BOOST_RED : (recording ? COL_EMERALD : p.dim);

        uiDrawIcmRecessedPanel(c, 8, cardY, ICM_LCD_WIDTH - 16, cardH, p, nullptr,
                               hasAlert ? COL_BOOST_RED : (recording ? p.primary : 0U), 7);
        c.fillRoundRect(11, cardY + 6, 4, cardH - 12, 2, accent);

        const char* alertTxt = "SD READY · CORE 0 PSRAM RING";
        char liveLine[56]    = "";
        CanLiveMonitorSnapshot liveSnap{};
        canLogFilterGetLiveSnapshot(liveSnap);
        if (!recording && st.sdReady && st.sdAlert == SD_ALERT_NONE && liveSnap.frameCount > 0U) {
            const CanLiveFrameEntry& lf = liveSnap.frames[0];
            char dHex[26] = "";
            size_t pos = 0U;
            for (uint8_t b = 0U; b < lf.dlc && b < 6U; ++b) {
                pos += static_cast<size_t>(snprintf(dHex + pos, sizeof(dHex) - pos,
                                                    "%s%02X", (b == 0U) ? "" : " ", lf.data[b]));
            }
            snprintf(liveLine, sizeof(liveLine), "LIVE %c 0x%03X [%u] %s%s",
                     (lf.bus_id == ICM_BUS_IBUS) ? 'I' : 'P',
                     static_cast<unsigned>(lf.can_id),
                     static_cast<unsigned>(lf.dlc),
                     dHex,
                     (lf.dlc > 6U) ? ".." : "");
            alertTxt = liveLine;
        }
        if (!st.sdReady || st.sdAlert == SD_ALERT_MISSING) alertTxt = "ALERT: SD CARD MISSING";
        else if (st.sdAlert == SD_ALERT_WRITE_FAIL)        alertTxt = "ALERT: SD WRITE FAILED";
        else if (st.sdAlert == SD_ALERT_FULL)              alertTxt = "ALERT: SD CARD FULL (<2 MB)";
        else if (st.sdAlert == SD_ALERT_DROPS)             alertTxt = "ALERT: RING / UART DROPS";
        else if (recording)                                alertTxt = st.sdActivePath;

        // Live P-Bus & I-Bus link pills inside top-right of logger telemetry panel
        drawLinkBadge(c, ICM_LCD_WIDTH - 156, cardY + 5, 70, 18, true, icmS3BusLinkState(ICM_BUS_PBUS));
        drawLinkBadge(c, ICM_LCD_WIDTH - 82,  cardY + 5, 70, 18, false, icmS3BusLinkState(ICM_BUS_IBUS));

        const int pathMaxW = (ICM_LCD_WIDTH - 162) - 20;
        c.setClipRect(20, cardY + 3, pathMaxW, 22);
        c.setTextDatum(ML_DATUM);
        c.setTextColor(hasAlert ? COL_BOOST_RED : (recording ? p.bright : p.primary));
        const lgfx::IFont* pf = (c.textWidth(alertTxt, &g_font24) <= pathMaxW)
                                    ? static_cast<const lgfx::IFont*>(&g_font24)
                                    : static_cast<const lgfx::IFont*>(&fonts::Font2);
        c.drawString(alertTxt, 20, cardY + 14, pf);
        c.clearClipRect();

        c.drawFastHLine(20, cardY + 28, ICM_LCD_WIDTH - 36, p.line);

        char ibuf[32], pbuf[32], dbuf[24];
        snprintf(ibuf, sizeof(ibuf), "I-BUS %lu (%luK)",
                 static_cast<unsigned long>(st.loggedIBus),
                 static_cast<unsigned long>(st.ibusBytes / 1024UL));
        snprintf(pbuf, sizeof(pbuf), "P-BUS %lu (%luK)",
                 static_cast<unsigned long>(st.loggedPBus),
                 static_cast<unsigned long>(st.pbusBytes / 1024UL));
        snprintf(dbuf, sizeof(dbuf), "DROPS %lu", static_cast<unsigned long>(st.sdDrops));

        const bool logI = (st.loggingMode == LOG_IBUS || st.loggingMode == LOG_BOTH);
        const bool logP = (st.loggingMode == LOG_PBUS || st.loggingMode == LOG_BOTH);
        c.setTextDatum(ML_DATUM);
        c.setTextColor(logI ? p.primary : uiSubtleTextCol(p));
        c.drawString(ibuf, 20, cardY + 41, &fonts::Font2);

        c.setTextDatum(MC_DATUM);
        c.setTextColor(logP ? p.primary : uiSubtleTextCol(p));
        c.drawString(pbuf, ICM_LCD_WIDTH / 2 + 12, cardY + 41, &fonts::Font2);

        c.setTextDatum(MR_DATUM);
        c.setTextColor(st.sdDrops > 0U ? COL_AMBER : uiSubtleTextCol(p));
        c.drawString(dbuf, ICM_LCD_WIDTH - 16, cardY + 41, &fonts::Font2);
    }

    struct LogBtn { SdLoggingMode m; const char* title; const char* sub; const char* idleTag; };
    static const LogBtn kLogBtns[4] = {
        { LOG_OFF,  "STANDBY",     "Capture halted",       "OFF" },
        { LOG_IBUS, "I-BUS 33.3K", "Body GMLAN SW-CAN",    "CSV" },
        { LOG_PBUS, "P-BUS 500K",  "Powertrain HS-CAN",    "CSV" },
        { LOG_BOTH, "DUAL P + I",  "High-rate dual stream","DUAL" }
    };

    // 2x2 SETTINGS-style ICM2 mode tiles (exact hitboxes preserved: bx=8/246, by=gy0+row*(bh+6), bw=226, bh=logBtnHeight())
    const int gy0 = LOG_BTN_GY0;
    const int bw  = 226;
    const int bh  = logBtnHeight();
    for (int i = 0; i < 4; i++) {
        const int col = i % 2;
        const int row = i / 2;
        const int bx  = 8 + col * (bw + 12);
        const int by  = gy0 + row * (bh + LOG_BTN_GAP);
        if (!c.intersectsY(by, bh)) continue;
        const bool act     = (st.loggingMode == kLogBtns[i].m);
        const bool isRec   = act && (i > 0);
        const char* tag    = isRec ? "REC" : (act ? "IDLE" : kLogBtns[i].idleTag);
        const uint32_t tBg = isRec ? 0x0A2A16UL : ((i == 3 && !act) ? 0x2A1C06UL : uiRecessedWellCol(p));
        const uint32_t tBd = isRec ? COL_EMERALD : ((i == 3 && !act) ? COL_AMBER : p.line);
        const uint32_t tFg = isRec ? COL_EMERALD : ((i == 3 && !act) ? COL_AMBER : uiSubtleTextCol(p));
        const uint32_t acc = isRec ? COL_EMERALD : ((i == 3) ? COL_AMBER : 0U);

        uiDrawIcmTileCard(c, bx, by, bw, bh, p, g_ux.borderStyle,
                          act, true, kLogBtns[i].title, kLogBtns[i].sub,
                          tag, tBg, tBd, tFg, &g_font24, &fonts::Font0, acc);
    }

    // Bottom FLUSH SD NOW button (x=8..234) + ID FILTER SETTINGS button (x=246..472)
    const int flY = logFlushBtnY();
    if (c.intersectsY(flY, 32)) {
        const bool rec = (st.loggingMode != LOG_OFF);
        uiDrawIcmActionBtn(c, 8, flY, 226, 31,
                           "FLUSH SD NOW", nullptr,
                           rec ? UI_ACT_STYLE_ACCENT : UI_ACT_STYLE_NEUTRAL, rec,
                           p, &g_font24, &fonts::Font0, 6);

        char filtSub[28];
        canLogFilterFormatBadge(filtSub, sizeof(filtSub));
        const bool customFilt = (canLogFilterGetMode() == CAN_FILT_MODE_WHITELIST) ||
                                (canLogFilterGetBusScope() != CAN_FILT_BUS_BOTH);
        char btnLbl[36];
        snprintf(btnLbl, sizeof(btnLbl), "ID FILTER (%s)", filtSub);
        const lgfx::IFont* ff = (c.textWidth(btnLbl, &g_font24) <= 212)
                                    ? static_cast<const lgfx::IFont*>(&g_font24)
                                    : static_cast<const lgfx::IFont*>(&fonts::Font2);
        uiDrawIcmActionBtn(c, 246, flY, 226, 31,
                           btnLbl, nullptr,
                           customFilt ? UI_ACT_STYLE_PRIMARY : UI_ACT_STYLE_ACCENT,
                           customFilt, p, ff, &fonts::Font0, 6);
    }
}

int ptIdleOptStep() {
    return isSwipeNavActive(SCR_SPECIAL_PASSTHROUGH, false) ? 64 : PT_OPT_STEP;
}

int ptIdleOptH() {
    return isSwipeNavActive(SCR_SPECIAL_PASSTHROUGH, false) ? 54 : PT_OPT_H;
}

// USB PASSTHROUGH session panel geometry (ACTIVE / STOPPED view)
constexpr int PT_STAT_Y = UI_SUB_BODY_TOP + 4;             // 47
constexpr int PT_STAT_H = 28;
constexpr int PT_CTR_Y  = PT_STAT_Y + PT_STAT_H + 6;       // 81
constexpr int PT_CTR_H  = 74;                              // 81..155
constexpr int PT_INFO_Y = PT_CTR_Y + PT_CTR_H + 15;        // 170
constexpr int PT_CTL_Y  = UI_BODY_BOT - 48;                // 194
constexpr int PT_CTL_H  = 44;                              // 194..238
constexpr int PT_CTL_W  = 226;
constexpr int PT_STOP_X = 8;
constexpr int PT_BUS_X  = ICM_LCD_WIDTH - 8 - PT_CTL_W;   // 246

void drawPassthroughScreen(StripCanvas& c, const VehicleStateSnapshot& st) {
    const UiThemePalette& p = g_ui.pal;
    c.setTextSize(1.0f, 1.0f);
    const bool active = (st.ptMode != PT_OFF);

    if (!active && !s_ptSessionView) {
        const int step = ptIdleOptStep();
        const int optH = ptIdleOptH();
        const int bodyTop = subBodyTopY(SCR_SPECIAL_PASSTHROUGH);
        if (c.intersectsY(bodyTop + 2, 18)) {
            c.setTextDatum(ML_DATUM);
            c.setTextColor(uiSubtleTextCol(p));
            c.drawString("LAWICEL SLCAN / qscan USB-C BRIDGE", 14, bodyTop + 11, &fonts::Font2);
            drawLinkBadge(c, ICM_LCD_WIDTH - 156, bodyTop + 2, 70, 18, true, icmS3BusLinkState(ICM_BUS_PBUS));
            drawLinkBadge(c, ICM_LCD_WIDTH - 82,  bodyTop + 2, 70, 18, false, icmS3BusLinkState(ICM_BUS_IBUS));
        }

        struct PtOpt { UsbPassthroughMode m; const char* title; const char* sub; const char* badge; };
        static const PtOpt kPts[3] = {
            { PT_PBUS, "P-BUS (500 kbps)", "TrionicCANFlasher · qscan · SavvyCAN", "500K HS" },
            { PT_IBUS, "I-BUS (33.3 kbps)", "Body SW-CAN · SavvyCAN · qscan",       "33.3K SW" },
            { PT_DUAL, "DUAL BRIDGE (P + I)", "Combined dual-channel SLCAN stream", "DUAL P+I" }
        };
        const int bodyBot = effectiveBodyBot(SCR_SPECIAL_PASSTHROUGH, false);
        for (int i = 0; i < 3; i++) {
            const int by = PT_OPT_Y0 + i * step;
            if (!c.intersectsY(by, optH)) continue;
            const bool lastPicked = (s_ptLastMode == kPts[i].m) || (s_ptLastMode == PT_OFF && i == 0);
            const lgfx::IFont* ptf = (c.textWidth(kPts[i].title, &g_font30) <= 300)
                                         ? static_cast<const lgfx::IFont*>(&g_font30)
                                         : static_cast<const lgfx::IFont*>(&g_font24);
            uiDrawIcmCardRow(c, 12, by, ICM_LCD_WIDTH - 24, optH,
                             p, g_ux.borderStyle, false,
                             kPts[i].title, kPts[i].sub,
                             ptf, &fonts::Font2,
                             kPts[i].badge,
                             lastPicked ? 0x0A2A16UL : uiRecessedWellCol(p),
                             lastPicked ? COL_EMERALD : p.line,
                             lastPicked ? COL_EMERALD : p.primary,
                             true, 0U, bodyTop, bodyBot);
        }
        c.clearClipRect();

        const int warnY = bodyBot - 22;
        if (c.intersectsY(warnY, 20)) {
            uiDrawIcmRecessedPanel(c, 12, warnY, ICM_LCD_WIDTH - 24, 19, p, nullptr, COL_AMBER, 5);
            c.setTextDatum(MC_DATUM);
            c.setTextColor(COL_AMBER);
            c.drawString("FLASH-SAFE: PAUSES SD LOGGER, SID TX & OBD POLLS", ICM_LCD_WIDTH / 2, warnY + 9, &fonts::Font2);
        }
        return;
    }

    const UsbPassthroughMode shownMode = active ? st.ptMode : s_ptLastMode;
    const char* busName = (shownMode == PT_PBUS) ? "P-BUS 500 kbps"
                        : ((shownMode == PT_IBUS) ? "I-BUS 33.3 kbps" : "DUAL P+I BRIDGE");

    // Row 1: Elevated ACTIVE / STOPPED card + recessed SLCAN channel state panel
    if (c.intersectsY(PT_STAT_Y, PT_STAT_H)) {
        const uint32_t bCol  = active ? COL_EMERALD : COL_AMBER;
        const uint32_t bFill = active ? 0x092412UL : 0x2A1E06UL;
        c.fillRoundRect(8, PT_STAT_Y, 150, PT_STAT_H, 6, bFill);
        c.drawRoundRect(8, PT_STAT_Y, 150, PT_STAT_H, 6, bCol);
        c.fillRoundRect(11, PT_STAT_Y + 5, 4, PT_STAT_H - 10, 2, bCol);
        c.setTextDatum(MC_DATUM);
        c.setTextColor(bCol);
        c.drawString(active ? "ACTIVE" : "STOPPED", 85, PT_STAT_Y + PT_STAT_H / 2, &g_font24);

        char chBuf[48];
        if (active) {
            snprintf(chBuf, sizeof(chBuf), "%s  ·  %s", busName, st.ptChannelOpen ? "SLCAN OPEN" : "WAIT HOST 'O'");
        } else {
            snprintf(chBuf, sizeof(chBuf), "%s  ·  FORWARDING HALTED", busName);
        }
        const uint32_t chBd = (active && st.ptChannelOpen) ? COL_EMERALD : 0U;
        uiDrawIcmRecessedPanel(c, 166, PT_STAT_Y, ICM_LCD_WIDTH - 174, PT_STAT_H, p, nullptr, chBd, 6);
        c.setTextDatum(MC_DATUM);
        c.setTextColor((active && st.ptChannelOpen) ? COL_EMERALD : p.bright);
        c.drawString(chBuf, 166 + (ICM_LCD_WIDTH - 174) / 2, PT_STAT_Y + PT_STAT_H / 2, &fonts::Font2);
    }

    // Row 2: Three recessed monospace telemetry counter panels (TX / RX / UART DROPS)
    if (c.intersectsY(PT_CTR_Y, PT_CTR_H)) {
        constexpr int cw = 148;
        auto drawCtr = [&](int cx, const char* lbl, uint32_t val, uint32_t valCol, bool errHighlight) {
            uiDrawIcmRecessedPanel(c, cx, PT_CTR_Y, cw, PT_CTR_H, p, nullptr,
                                   errHighlight ? COL_RED : 0U, 7);
            if (errHighlight) {
                c.fillRoundRect(cx + 3, PT_CTR_Y + 6, 3, PT_CTR_H - 12, 1, COL_RED);
            }
            c.setTextDatum(TC_DATUM);
            c.setTextColor(errHighlight ? COL_RED : uiSubtleTextCol(p));
            c.drawString(lbl, cx + cw / 2, PT_CTR_Y + 7, &fonts::Font2);
            c.drawFastHLine(cx + 10, PT_CTR_Y + 25, cw - 20, p.line);

            char vStr[16];
            snprintf(vStr, sizeof(vStr), "%lu", static_cast<unsigned long>(val));
            c.setTextDatum(MC_DATUM);
            c.setTextColor(errHighlight ? COL_RED : valCol);
            c.drawString(vStr, cx + cw / 2, PT_CTR_Y + 48, &g_font30);
        };
        drawCtr(8,   "HOST TX FRAMES", st.ptTxFrames, p.bright,  false);
        drawCtr(166, "BUS RX FRAMES",  st.ptRxFrames, p.primary, false);
        drawCtr(324, "UART DROPS",     st.uartDrops,  p.bright,  st.uartDrops > 0U);
    }

    if (c.intersectsY(PT_INFO_Y - 11, 22)) {
        const uint32_t infoCol = active ? COL_AMBER : COL_EMERALD;
        uiDrawIcmRecessedPanel(c, 8, PT_INFO_Y - 10, ICM_LCD_WIDTH - 16, 20, p, nullptr, infoCol, 5);
        c.setTextDatum(MC_DATUM);
        c.setTextColor(infoCol);
        c.drawString(active ? "FLASH-SAFE: SD OFF · SID PAUSED · OBD POLLS OFF"
                            : "BUFFERS FLUSHED · NORMAL 1 MBPS C6 UART FRAMING",
                     ICM_LCD_WIDTH / 2, PT_INFO_Y, &fonts::Font2);
    }

    // Row 3: Tactile STOP / START toggle + SELECT BUS (exact PT_STOP_X & PT_BUS_X hitboxes preserved)
    if (c.intersectsY(PT_CTL_Y, PT_CTL_H)) {
        uiDrawIcmActionBtn(c, PT_STOP_X, PT_CTL_Y, PT_CTL_W, PT_CTL_H,
                           active ? "STOP" : "START", nullptr,
                           active ? UI_ACT_STYLE_DANGER : UI_ACT_STYLE_SUCCESS, true,
                           p, &g_font30, &fonts::Font0, 7);

        uiDrawIcmActionBtn(c, PT_BUS_X, PT_CTL_Y, PT_CTL_W, PT_CTL_H,
                           "SELECT BUS", nullptr,
                           active ? UI_ACT_STYLE_DISABLED : UI_ACT_STYLE_NEUTRAL, false,
                           p, &g_font24, &fonts::Font0, 7);
    }
}

void drawVehicleAlertModal(StripCanvas& c, const VehicleStateSnapshot& st, uint32_t nowMs) {
    (void)st;
    const VehicleAlertKind kind = s_alertRt.activeModalKind;
    if (kind == VALERT_NONE) return;

    {
        const int dimY = (c.stripY() > UI_TOP) ? c.stripY() : UI_TOP;
        const int dimH = (c.stripY() + c.stripH()) - dimY;
        if (dimH > 0) c.fillRectAlpha(0, dimY, ICM_LCD_WIDTH, dimH, 144U, COL_BLACK);
    }
    if (!c.intersectsY(VALERT_MODAL_Y, VALERT_MODAL_H)) return;

    c.setTextSize(1.0f, 1.0f);
    const bool isCrit = vehicleAlertIsCritical(kind);
    const bool pulse  = ((nowMs / 260UL) & 1UL) == 0UL;
    const uint32_t bgFill  = isCrit ? 0x3A0608UL : 0x381A04UL;
    const uint32_t bdCol   = isCrit ? 0xFF2A2AUL : 0xFF8C1AUL;
    const uint32_t hdrFill = isCrit ? (pulse ? 0xCC141AUL : 0x7A0B0FUL)
                                    : (pulse ? 0xD86808UL : 0x7A3A05UL);
    const bool useF = (g_ux.tempUnitF != 0U);

    c.fillRoundRect(VALERT_MODAL_X, VALERT_MODAL_Y, VALERT_MODAL_W, VALERT_MODAL_H, 8, bgFill);
    c.drawRoundRect(VALERT_MODAL_X, VALERT_MODAL_Y, VALERT_MODAL_W, VALERT_MODAL_H, 8, bdCol);
    c.drawRoundRect(VALERT_MODAL_X + 1, VALERT_MODAL_Y + 1, VALERT_MODAL_W - 2, VALERT_MODAL_H - 2, 7, bdCol);

    // Pulsing high-visibility warning header banner
    const int hdrX = VALERT_MODAL_X + 6;
    const int hdrY = VALERT_MODAL_Y + 6;
    const int hdrW = VALERT_MODAL_W - 12;
    const int hdrH = 32;
    c.fillRoundRect(hdrX, hdrY, hdrW, hdrH, 5, hdrFill);
    c.drawRoundRect(hdrX, hdrY, hdrW, hdrH, 5, pulse ? COL_WHITE : bdCol);
    c.setTextDatum(MC_DATUM);
    c.setTextColor(COL_WHITE);
    c.drawString(isCrit ? "CRITICAL ENGINE WARNING" : "VEHICLE THERMAL CAUTION",
                 ICM_LCD_WIDTH / 2, hdrY + hdrH / 2, &g_font24);

    const char* titleTxt = "VEHICLE WARNING";
    char valTxt[36]      = "";
    char subTxt[48]      = "";
    const bool isTest    = (s_alertRt.testKind != VALERT_NONE);

    switch (kind) {
        case VALERT_OIL_PRESS:
            titleTxt = "LOW OIL PRESSURE";
            strcpy(valTxt, "STOP ENGINE NOW");
            strcpy(subTxt, isTest ? "TEST ALERT  ·  I-BUS 0x170 OIL" : "OIL PRESSURE LOW  ·  SWITCH OFF ENGINE");
            break;
        case VALERT_COOLANT_TEMP: {
            titleTxt = "ENGINE COOLANT HIGH";
            const int rawF = isTest ? static_cast<int>(s_alertRt.testTempF) : static_cast<int>(s_alertRt.liveCltF);
            const int limF = static_cast<int>(g_engAlert.coolantLimitF);
            snprintf(valTxt, sizeof(valTxt), "%d\xC2\xB0%c",
                     useF ? rawF : fToCRound(rawF), useF ? 'F' : 'C');
            snprintf(subTxt, sizeof(subTxt), "%sLIMIT %d\xC2\xB0%c  ·  MAKE A SAFE STOP",
                     isTest ? "TEST  ·  " : "",
                     useF ? limF : fToCRound(limF), useF ? 'F' : 'C');
            break;
        }
        case VALERT_COOLANT_LOW:
            titleTxt = "LOW COOLANT LEVEL";
            strcpy(valTxt, "CHECK COOLANT");
            strcpy(subTxt, "COOLANT LEVEL LOW  ·  REFILL WHEN COOL");
            break;
        case VALERT_ATF_TEMP: {
            titleTxt = "TRANS ATF HIGH";
            const int rawF = isTest ? static_cast<int>(s_alertRt.testTempF) : static_cast<int>(s_alertRt.liveAtfF);
            const int limF = static_cast<int>(g_engAlert.atfLimitF);
            snprintf(valTxt, sizeof(valTxt), "%d\xC2\xB0%c",
                     useF ? rawF : fToCRound(rawF), useF ? 'F' : 'C');
            snprintf(subTxt, sizeof(subTxt), "%sLIMIT %d\xC2\xB0%c  ·  REDUCE GEARBOX LOAD",
                     isTest ? "TEST  ·  " : "",
                     useF ? limF : fToCRound(limF), useF ? 'F' : 'C');
            break;
        }
        case VALERT_SCREEN_HEAT:
        default: {
            titleTxt = "SCREEN THERMAL GUARD";
            const int rawF = static_cast<int>(s_alertRt.liveDieF);
            snprintf(valTxt, sizeof(valTxt), "%d\xC2\xB0%c",
                     useF ? rawF : fToCRound(rawF), useF ? 'F' : 'C');
            strcpy(subTxt, "DISPLAY BACKLIGHT AUTO-DIMMING ACTIVE");
            break;
        }
    }

    c.setTextDatum(MC_DATUM);
    c.setTextColor(COL_WHITE);
    c.drawString(titleTxt, ICM_LCD_WIDTH / 2, VALERT_MODAL_Y + 66, &g_font30);

    const bool bigNumeric = (kind == VALERT_COOLANT_TEMP || kind == VALERT_ATF_TEMP || kind == VALERT_SCREEN_HEAT);
    c.setTextColor(isCrit ? 0xFF6666UL : 0xFFB84DUL);
    c.drawString(valTxt, ICM_LCD_WIDTH / 2, VALERT_MODAL_Y + (bigNumeric ? 118 : 114),
                 bigNumeric ? static_cast<const lgfx::IFont*>(&g_font46) : static_cast<const lgfx::IFont*>(&g_font30));

    c.setTextColor(0xE8EEF4UL);
    const lgfx::IFont* sf = (c.textWidth(subTxt, &g_font24) <= (VALERT_MODAL_W - 24))
                                ? static_cast<const lgfx::IFont*>(&g_font24)
                                : static_cast<const lgfx::IFont*>(&fonts::Font2);
    c.drawString(subTxt, ICM_LCD_WIDTH / 2, VALERT_MODAL_Y + 164, sf);

    // Large tactile [ ACKNOWLEDGE ] button required to dismiss
    const bool ackHi = s_alertRt.ackBtnPressed;
    const uint32_t btnFill = ackHi ? COL_WHITE : (isCrit ? 0x700B10UL : 0x6B3206UL);
    const uint32_t btnBd   = ackHi ? COL_WHITE : bdCol;
    const uint32_t btnFg   = ackHi ? COL_BLACK : COL_WHITE;
    c.fillRoundRect(VALERT_ACK_X, VALERT_ACK_Y, VALERT_ACK_W, VALERT_ACK_H, 6, btnFill);
    c.drawRoundRect(VALERT_ACK_X, VALERT_ACK_Y, VALERT_ACK_W, VALERT_ACK_H, 6, btnBd);
    c.drawRoundRect(VALERT_ACK_X + 1, VALERT_ACK_Y + 1, VALERT_ACK_W - 2, VALERT_ACK_H - 2, 5, btnBd);
    c.setTextDatum(MC_DATUM);
    c.setTextColor(btnFg);
    c.drawString("ACKNOWLEDGE", VALERT_ACK_X + VALERT_ACK_W / 2, VALERT_ACK_Y + VALERT_ACK_H / 2, &g_font30);
}

constexpr int GS_MODAL_X = 16;
constexpr int GS_MODAL_Y = 34;
constexpr int GS_MODAL_W = ICM_LCD_WIDTH - 32; // 448
constexpr int GS_MODAL_H = 252;                // 34..286

void drawGameHexKeypadModal(StripCanvas& c) {
    if (!gameHexModalOpen()) return;
    GameHubPsramWorkspace* ws = s_gameWs;
    const UiThemePalette& p = g_ui.pal;

    {
        const int dimY = (c.stripY() > UI_TOP) ? c.stripY() : UI_TOP;
        const int dimH = (c.stripY() + c.stripH()) - dimY;
        if (dimH > 0) c.fillRectAlpha(0, dimY, ICM_LCD_WIDTH, dimH, 150U, COL_BLACK);
    }
    if (!c.intersectsY(GS_MODAL_Y, GS_MODAL_H)) return;

    c.setTextSize(1.0f, 1.0f);
    const uint32_t matteBg  = uiBlendRgb(0x0E141AUL, p.panel, 96U);
    const uint32_t hairline = uiBlendRgb(0x2D3843UL, p.line, 128U);
    c.fillRoundRect(GS_MODAL_X, GS_MODAL_Y, GS_MODAL_W, GS_MODAL_H, 7, matteBg);
    c.drawRoundRect(GS_MODAL_X, GS_MODAL_Y, GS_MODAL_W, GS_MODAL_H, 7, p.primary);

    char hdr[36];
    snprintf(hdr, sizeof(hdr), "GAMESHARK SLOT %u  (01VVAAAA)", static_cast<unsigned>(ws->hexEditSlot + 1U));
    c.setTextDatum(ML_DATUM);
    c.setTextColor(p.primary);
    c.drawString(hdr, GS_MODAL_X + 12, GS_MODAL_Y + 18, &g_font24);

    // 8-char code entry well + live decoded WRAM preview
    const int boxY = GS_MODAL_Y + 36;
    uiDrawIcmRecessedPanel(c, GS_MODAL_X + 12, boxY, 210, 38, p, nullptr, p.primary, 5);
    char disp[16]{};
    for (uint8_t i = 0U; i < 8U; ++i) {
        disp[i] = (i < ws->hexEditLen) ? ws->hexEditBuf[i] : '_';
    }
    disp[8] = '\0';
    c.setTextDatum(MC_DATUM);
    c.setTextColor(p.bright);
    c.drawString(disp, GS_MODAL_X + 117, boxY + 19, &g_font30);

    uint16_t decAddr = 0U;
    uint8_t  decVal  = 0U;
    char hint[36];
    uint32_t hintCol = uiSubtleTextCol(p);
    if (ws->hexEditLen == 0U) {
        strcpy(hint, "EMPTY -> SAVE CLEARS SLOT");
        hintCol = COL_AMBER;
    } else if (ws->hexEditLen == 8U && gameValidateGameShark(ws->hexEditBuf, &decAddr, &decVal)) {
        snprintf(hint, sizeof(hint), "WRAM $%04X <= 0x%02X", static_cast<unsigned>(decAddr), static_cast<unsigned>(decVal));
        hintCol = COL_EMERALD;
    } else if (ws->hexEditLen == 8U) {
        strcpy(hint, "NEED 01 + WRAM $C000-$DFFF");
        hintCol = COL_RED;
    } else {
        strcpy(hint, "01=8B  VV=VAL  AAAA=LE ADDR");
    }
    c.setTextDatum(ML_DATUM);
    c.setTextColor(hintCol);
    c.drawString(hint, GS_MODAL_X + 230, boxY + 19, &fonts::Font2);

    // 2x8 Touch Hex Keycaps (0..7, 8..F)
    static const char kHex[16] = { '0','1','2','3','4','5','6','7','8','9','A','B','C','D','E','F' };
    const int kx0 = GS_MODAL_X + 12;
    const int ky0 = GS_MODAL_Y + 82;
    const int kw  = 50;
    const int kh  = 46;
    const int kgx = 4;
    const int kgy = 6;
    for (int i = 0; i < 16; ++i) {
        const int col = i % 8;
        const int row = i / 8;
        const int kx  = kx0 + col * (kw + kgx);
        const int ky  = ky0 + row * (kh + kgy);
        if (!c.intersectsY(ky, kh)) continue;
        const bool pr = (ws->hexPressedKey == i);
        char kl[2] = { kHex[i], '\0' };
        c.fillRoundRect(kx, ky, kw, kh, 5, pr ? uiBlendRgb(0x1B2631UL, p.primary, 72U) : uiRecessedWellCol(p));
        c.drawRoundRect(kx, ky, kw, kh, 5, pr ? p.primary : hairline);
        c.setTextDatum(MC_DATUM);
        c.setTextColor(pr ? p.bright : p.primary);
        c.drawString(kl, kx + kw / 2, ky + kh / 2, &g_font24);
    }

    // Bottom row: [ CANCEL ] | [ CLEAR / BKSP ] | [ SAVE ]
    const int ay = GS_MODAL_Y + GS_MODAL_H - 52;
    const int ah = 42;
    uiDrawIcmActionBtn(c, GS_MODAL_X + 12,  ay, 132, ah, "CANCEL", nullptr,
                       UI_ACT_STYLE_NEUTRAL, ws->hexPressedKey == 16, p, &g_font24, &fonts::Font0, 5);
    uiDrawIcmActionBtn(c, GS_MODAL_X + 154, ay, 132, ah, "BKSP", nullptr,
                       UI_ACT_STYLE_WARN, ws->hexPressedKey == 17, p, &g_font24, &fonts::Font0, 5);
    const bool saveReady = (ws->hexEditLen == 0U) || (ws->hexEditLen == 8U && gameValidateGameShark(ws->hexEditBuf));
    uiDrawIcmActionBtn(c, GS_MODAL_X + 296, ay, 140, ah, (ws->hexEditLen == 0U) ? "CLEAR SLOT" : "SAVE", nullptr,
                       saveReady ? UI_ACT_STYLE_SUCCESS : UI_ACT_STYLE_DISABLED,
                       saveReady, p, &g_font24, &fonts::Font0, 5);
}

void handleGameHexKeypadTap(int16_t x, int16_t y) {
    if (!gameHexModalOpen()) return;
    GameHubPsramWorkspace* ws = s_gameWs;
    ws->hexPressedKey = -1;

    static const char kHex[16] = { '0','1','2','3','4','5','6','7','8','9','A','B','C','D','E','F' };
    const int kx0 = GS_MODAL_X + 12;
    const int ky0 = GS_MODAL_Y + 82;
    const int kw  = 50;
    const int kh  = 46;
    const int kgx = 4;
    const int kgy = 6;
    for (int r = 0; r < 2; ++r) {
        const int ky = ky0 + r * (kh + kgy);
        if (y >= ky && y <= (ky + kh)) {
            for (int col = 0; col < 8; ++col) {
                const int kx = kx0 + col * (kw + kgx);
                if (x >= kx && x <= (kx + kw)) {
                    if (ws->hexEditLen < 8U) {
                        ws->hexEditBuf[ws->hexEditLen++] = kHex[r * 8 + col];
                        ws->hexEditBuf[ws->hexEditLen]   = '\0';
                    } else {
                        ws->hexEditBuf[0] = kHex[r * 8 + col];
                        ws->hexEditBuf[1] = '\0';
                        ws->hexEditLen    = 1U;
                    }
                    emitUiAudioTick(false);
                    markDirtyYRange(GS_MODAL_Y, GS_MODAL_Y + GS_MODAL_H);
                    return;
                }
            }
        }
    }

    const int ay = GS_MODAL_Y + GS_MODAL_H - 52;
    const int ah = 42;
    if (y >= (ay - 2) && y <= (ay + ah + 2)) {
        if (x >= (GS_MODAL_X + 12) && x <= (GS_MODAL_X + 144)) {
            gameCloseHexModal();
            return;
        }
        if (x >= (GS_MODAL_X + 154) && x <= (GS_MODAL_X + 286)) {
            if (ws->hexEditLen > 0U) {
                ws->hexEditLen--;
                ws->hexEditBuf[ws->hexEditLen] = '\0';
                emitUiAudioTick(false);
                markDirtyYRange(GS_MODAL_Y, GS_MODAL_Y + GS_MODAL_H);
            }
            return;
        }
        if (x >= (GS_MODAL_X + 296) && x <= (GS_MODAL_X + 436)) {
            const uint8_t sl = ws->hexEditSlot;
            if (ws->hexEditLen == 0U) {
                ws->gbCheats[sl].enabled = false;
                ws->gbCheats[sl].code[0] = '\0';
                (void)gameSaveCubeBoyCheatsSd();
                g_ui.rowsNeedCheck = true;
                gameCloseHexModal();
                showToast("SLOT CLEARED", 1200UL);
                return;
            }
            if (ws->hexEditLen == 8U && gameValidateGameShark(ws->hexEditBuf)) {
                memcpy(ws->gbCheats[sl].code, ws->hexEditBuf, 9U);
                ws->gbCheats[sl].enabled = true;
                const bool ok = gameSaveCubeBoyCheatsSd();
                g_ui.rowsNeedCheck = true;
                gameCloseHexModal();
                showToast(ok ? "GAMESHARK SAVED" : "SD WRITE FAILED", 1400UL);
                return;
            }
            showToast("INVALID 01VVAAAA ($C000-$DFFF)", 1700UL);
            return;
        }
    }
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
        c.drawString("CUTS >= 650 RPM | 5.0S MAX", ICM_LCD_WIDTH - 10, UI_BODY_BOT + UI_FOOT_H / 2, &fonts::Font2);
    }
}

uint32_t blendTo(uint32_t a, uint32_t b, uint8_t t255) {
    const uint32_t ar = (a >> 16) & 0xFFU, ag = (a >> 8) & 0xFFU, ab = a & 0xFFU;
    const uint32_t br = (b >> 16) & 0xFFU, bg = (b >> 8) & 0xFFU, bb = b & 0xFFU;
    return (((ar * (255U - t255) + br * t255) / 255U) << 16) | (((ag * (255U - t255) + bg * t255) / 255U) << 8) |
           ((ab * (255U - t255) + bb * t255) / 255U);
}

// =============================================================================
// SHARED CHROME: border accent, honest link badges, unified confirm modal
// =============================================================================
uint32_t uiBorderColor() {
    return (g_ux.borderStyle == 0U) ? g_ui.pal.line : g_ui.pal.primary;
}

void uiDrawFrame(StripCanvas& c, int x, int y, int w, int h, int r) {
    const uint32_t bc = uiBorderColor();
    c.drawRoundRect(x, y, w, h, r, bc);
    if (g_ux.borderStyle == 2U) {
        c.drawRoundRect(x + 1, y + 1, w - 2, h - 2, (r > 1) ? (r - 1) : r, bc);
    }
}

void drawLinkBadge(StripCanvas& c, int x, int y, int w, int h, bool isPbus, uint8_t state) {
    uiDrawIcmBusLinkPill(c, x, y, w, h, icm_bus_link_label(isPbus, state), state, g_ui.pal);
}

UiConfirmHit confirmHitTest(int16_t x, int16_t y) {
    if (y >= T2_MODAL_BTN_Y && y <= (T2_MODAL_BTN_Y + T2_MODAL_BTN_H)) {
        if (x >= T2_MODAL_CANCEL_X && x <= (T2_MODAL_CANCEL_X + T2_MODAL_BTN_W)) return UI_CHIT_CANCEL;
        if (x >= T2_MODAL_OK_X && x <= (T2_MODAL_OK_X + T2_MODAL_BTN_W))         return UI_CHIT_CONFIRM;
    }
    if (y >= (FOOT_BTN_Y - 2)) {   // physical-style footer [ < ] / [ > ] mirror CANCEL / CONFIRM
        if (x <= (FOOT_BACK_X + FOOT_BACK_W + 4)) return UI_CHIT_CANCEL;
        if (x >= (FOOT_NEXT_X - 4))               return UI_CHIT_CONFIRM;
    }
    return UI_CHIT_NONE;
}

// One modal for every launch / exit: unified SETTINGS-style ICM2 modal card + tactile action buttons.
void drawUnifiedConfirmModal(StripCanvas& c, uint32_t nowMs) {
    const UiThemePalette& p = g_ui.pal;
    if (c.intersectsY(UI_TOP, ICM_LCD_HEIGHT - UI_TOP)) {
        c.fillRect(0, UI_TOP, ICM_LCD_WIDTH, ICM_LCD_HEIGHT - UI_TOP, p.bg);
    }
    if (!c.intersectsY(T2_MODAL_Y, T2_MODAL_H)) return;

    c.setTextSize(1.0f, 1.0f);
    const char* q          = "Are you sure you want to launch?";
    const char* sub        = "Soft-reboot into standalone diagnostic mode";
    const char* okLbl      = "LAUNCH";
    UiActionStyle okStyle  = UI_ACT_STYLE_PRIMARY;

    switch (g_ui.confirmKind) {
        case UI_CONFIRM_EXIT:
            q       = "Are you sure you want to exit?";
            sub     = "Return to main ICM2 dashboard";
            okLbl   = "EXIT";
            okStyle = UI_ACT_STYLE_WARN;
            break;
        case UI_CONFIRM_WIS_DTC:
            q       = s_wisModalPrompt[0] ? s_wisModalPrompt : "OPEN SAABWIS FOR THIS DTC?";
            sub     = s_wisModalSub[0]    ? s_wisModalSub    : "Soft-reboot into SAABWIS Fault Trace";
            okLbl   = "YES";
            okStyle = UI_ACT_STYLE_ACCENT;
            break;
        case UI_CONFIRM_SAS_GRANT:
            q       = "Reload /SECURITY/sec_vault.bin?";
            sub     = "Checks external user vault on MicroSD";
            okLbl   = "GRANT";
            okStyle = UI_ACT_STYLE_SUCCESS;
            break;
        case UI_CONFIRM_SAS_VIRGIN:
            q       = "Clear /SECURITY/sec_vault.bin?";
            sub     = "Auto-saves backup in /SECURITY/BACKUPS/";
            okLbl   = "VIRGINIZE";
            okStyle = UI_ACT_STYLE_DANGER;
            break;
        case UI_CONFIRM_SAS_RESTORE:
            q       = s_sasRestorePendingVin[0] ? s_sasRestorePendingVin : "Load saved vehicle SAS to tech2.bin?";
            sub     = "Auto-saves rollback, writes tech2.bin & updates vault";
            okLbl   = "LOAD";
            okStyle = UI_ACT_STYLE_PRIMARY;
            break;
        case UI_CONFIRM_CAN_FILT_CLR:
            q       = "Clear all whitelisted CAN IDs?";
            sub     = "Resets P-Bus & I-Bus custom ID selections";
            okLbl   = "CLEAR";
            okStyle = UI_ACT_STYLE_DANGER;
            break;
        case UI_CONFIRM_LED_ENABLE:
            q       = "REBOOT INTO LED ENABLE?";
            sub     = "Front UEC & Rear REC LED bulb-check setup";
            okLbl   = "LAUNCH";
            okStyle = UI_ACT_STYLE_PRIMARY;
            break;
        case UI_CONFIRM_S3_USB:
            q       = "REBOOT S3 INTO USB DOWNLOAD MODE?";
            sub     = "Connect PC to flash - power-cycle to cancel";
            okLbl   = "REBOOT";
            okStyle = UI_ACT_STYLE_WARN;
            break;
        case UI_CONFIRM_S3_SD_UPD:
            q       = "FLASH S3 FIRMWARE FROM SD?";
            sub     = s_s3FwSdInfo[0] ? s_s3FwSdInfo : S3_FW_SD_IMAGE_PATH;
            okLbl   = "FLASH";
            okStyle = UI_ACT_STYLE_DANGER;
            break;
        case UI_CONFIRM_GAME_RESTORE:
            q       = "RESTORE SELECTED SAVE BACKUP?";
            sub     = (s_gameWs && s_gameWs->backupCount > 0)
                          ? s_gameWs->backups[s_gameWs->selectedBackupIdx].fileName
                          : "Overwrites active save file on MicroSD";
            okLbl   = "RESTORE";
            okStyle = UI_ACT_STYLE_WARN;
            break;
        case UI_CONFIRM_GAME_DEL_BAK:
            q       = "DELETE SELECTED SAVE BACKUP?";
            sub     = (s_gameWs && s_gameWs->backupCount > 0)
                          ? s_gameWs->backups[s_gameWs->selectedBackupIdx].fileName
                          : "Removes backup from /GAMES/BACKUPS";
            okLbl   = "DELETE";
            okStyle = UI_ACT_STYLE_DANGER;
            break;
        default:
            break;
    }

    const lgfx::IFont* qf = (c.textWidth(q, &g_font24) <= (T2_MODAL_W - 28))
                                ? static_cast<const lgfx::IFont*>(&g_font24)
                                : ((c.textWidth(q, &fonts::Font4) <= (T2_MODAL_W - 20))
                                       ? static_cast<const lgfx::IFont*>(&fonts::Font4)
                                       : static_cast<const lgfx::IFont*>(&fonts::FreeSansBold9pt7b));

    const bool clearHi  = isClearHighlightActive(nowMs);
    const bool selectHi = isSelectHighlightActive(nowMs);
    uiDrawIcmConfirmModal(c,
                          T2_MODAL_X, T2_MODAL_Y, T2_MODAL_W, T2_MODAL_H,
                          g_ui.confirmSubtitle, q, sub,
                          T2_MODAL_CANCEL_X, T2_MODAL_OK_X, T2_MODAL_BTN_Y, T2_MODAL_BTN_W, T2_MODAL_BTN_H,
                          "CANCEL", okLbl,
                          okStyle,
                          clearHi, selectHi,
                          0U, false,
                          p, g_ux.borderStyle,
                          &g_font30, qf, &g_font24);
}

// =============================================================================
// SETTINGS 4-TILE HUB (APPS / GAMES / THEME / SYSTEM)
// =============================================================================
UiRect hubTileRect(int i) {
    const int y0   = subBodyTopY(SCR_SETTINGS) + 8;
    const int bot  = effectiveBodyBot(SCR_SETTINGS, false) - 6;
    const int gap  = 10;
    const int w    = (ICM_LCD_WIDTH - 20 - gap) / 2;
    const int h    = (bot - y0 - gap) / 2;
    const int col  = i % 2;
    const int row  = i / 2;
    return UiRect{ 10 + col * (w + gap), y0 + row * (h + gap), w, h };
}

int hubHitTest(int16_t x, int16_t y) {
    for (int i = 0; i < 4; i++) {
        if (hubTileRect(i).contains(x, y)) return i;
    }
    return -1;
}

void drawHubIcon(StripCanvas& c, int i, int cx, int cy, uint32_t col) {
    switch (i) {
        case 0:   // APPS: 2x2 app grid
            for (int k = 0; k < 4; k++) {
                c.fillRoundRect(cx - 14 + (k % 2) * 16, cy - 14 + (k / 2) * 16, 12, 12, 3, col);
            }
            break;
        case 1:   // GAMES: gamepad
            c.drawRoundRect(cx - 18, cy - 10, 36, 20, 8, col);
            c.fillRect(cx - 12, cy - 1, 9, 3, col);
            c.fillRect(cx - 9, cy - 4, 3, 9, col);
            c.fillCircle(cx + 7, cy - 2, 2, col);
            c.fillCircle(cx + 12, cy + 3, 2, col);
            break;
        case 2:   // THEME: palette
            c.drawCircle(cx, cy, 15, col);
            c.fillCircle(cx - 6, cy - 6, 3, col);
            c.fillCircle(cx + 6, cy - 6, 3, col);
            c.fillCircle(cx - 8, cy + 4, 3, col);
            c.fillCircle(cx + 6, cy + 7, 4, g_ui.pal.bg);
            break;
        default:  // SYSTEM: gear
            c.drawCircle(cx, cy, 10, col);
            c.drawCircle(cx, cy, 4, col);
            for (int t = 0; t < 8; t++) {
                const float a = static_cast<float>(t) * 0.785398f;
                const int x0 = cx + static_cast<int>(lroundf(cosf(a) * 11.0f));
                const int y0 = cy + static_cast<int>(lroundf(sinf(a) * 11.0f));
                const int x1 = cx + static_cast<int>(lroundf(cosf(a) * 16.0f));
                const int y1 = cy + static_cast<int>(lroundf(sinf(a) * 16.0f));
                c.drawWideLine(x0, y0, x1, y1, 2.0f, col);
            }
            break;
    }
}

void drawSettingsHub(StripCanvas& c, const MenuRow* rows, int count) {
    const UiThemePalette& p = g_ui.pal;
    const uint32_t hairline = uiBlendRgb(0x2D3843UL, p.line, 110U);
    for (int i = 0; i < 4 && i < count; i++) {
        const UiRect r = hubTileRect(i);
        if (!c.intersectsY(r.y, r.h)) continue;
        // Press-only highlight: at idle all 4 tiles render uniformly in clean resting Saab Matte!
        const bool pressed = (i == static_cast<int>(g_ui.hubPressedTile));
        const uint32_t matteBg = pressed
                                     ? uiBlendRgb(0x1B2631UL, p.primary, 56U)
                                     : uiBlendRgb(0x10161CUL, p.panel, 92U);
        const uint32_t rimCol  = pressed ? p.primary : hairline;
        c.fillRoundRect(r.x, r.y, r.w, r.h, 5, matteBg);
        c.drawRoundRect(r.x, r.y, r.w, r.h, 5, rimCol);
        if (pressed) {
            c.fillRoundRect(r.x + 3, r.y + 7, 3, r.h - 14, 1, p.primary);
        } else {
            c.drawFastHLine(r.x + 6, r.y + 1, r.w - 12, uiBlendRgb(matteBg, p.bright, 14U));
        }
        drawHubIcon(c, i, r.x + 30, r.y + r.h / 2, pressed ? p.bright : p.primary);
        c.setTextDatum(ML_DATUM);
        c.setTextColor(pressed ? p.bright : p.primary);
        c.drawString(rows[i].label, r.x + 58, r.y + r.h / 2 - 12, &g_font30);
        const int subMaxW = r.w - 76;
        c.setClipRect(r.x + 58, r.y, subMaxW, r.h);
        c.setTextColor(pressed ? p.primary : uiSubtleTextCol(p));
        const lgfx::IFont* sf = (c.textWidth(rows[i].value, &g_font24) <= subMaxW)
                                    ? static_cast<const lgfx::IFont*>(&g_font24)
                                    : static_cast<const lgfx::IFont*>(&fonts::Font2);
        c.drawString(rows[i].value, r.x + 58, r.y + r.h / 2 + 15, sf);
        c.clearClipRect();
        uiDrawSaabCaretH(c, r.x + r.w - 13, r.y + r.h / 2, +1, 6, pressed ? p.primary : p.dim, false);
    }
}

// =============================================================================
// REVERSE SCREEN / NIGHT-PANEL MINIMAL VIEWS / LCD PIXEL TEST
// =============================================================================
void drawArcBand(StripCanvas& c, int cx, int cy, int rx, int ry, float thick, uint32_t col) {
    int px = 0, py = 0;
    for (int d = 200; d <= 340; d += 10) {
        const float a = static_cast<float>(d) * 0.0174533f;
        const int x = cx + static_cast<int>(lroundf(cosf(a) * static_cast<float>(rx)));
        const int y = cy + static_cast<int>(lroundf(sinf(a) * static_cast<float>(ry)));
        if (d != 200) c.drawWideLine(px, py, x, y, thick, col);
        px = x;
        py = y;
    }
}

void drawReverseOverlay(StripCanvas& c, const VehicleStateSnapshot& st) {
    const UiThemePalette& p = g_ui.pal;
    const bool useImp = (g_ui.unitModeIdx != 0U);
    char buf[24];
    const int W = ICM_LCD_WIDTH;
    if (g_ux.reverseMode == 3U) {   // High-Contrast Aux: pure white-on-black, max legibility
        c.fillRect(0, UI_TOP, W, ICM_LCD_HEIGHT - UI_TOP, COL_BLACK);
        c.drawRect(6, UI_TOP + 6, W - 12, ICM_LCD_HEIGHT - UI_TOP - 12, COL_WHITE);
        c.setTextDatum(MC_DATUM);
        c.setTextColor(COL_WHITE);
        c.drawString("R", 90, UI_TOP + 120, &g_font46);
        c.drawString("REVERSE", 300, UI_TOP + 70, &g_font30);
        snprintf(buf, sizeof(buf), "%.0f %s", useImp ? st.speedMph : static_cast<float>(st.speedKph10) * 0.1f, useImp ? "MPH" : "KM/H");
        c.drawString(buf, 300, UI_TOP + 130, &g_font46);
        if (st.rtcHour >= 0 && st.rtcMin >= 0) {
            snprintf(buf, sizeof(buf), "%02d:%02d", static_cast<int>(st.rtcHour), static_cast<int>(st.rtcMin));
            c.drawString(buf, 300, UI_TOP + 200, &g_font30);
        }
        return;
    }
    c.fillRect(0, UI_TOP, W, ICM_LCD_HEIGHT - UI_TOP, p.bg);
    c.setTextDatum(ML_DATUM);
    c.setTextColor(p.primary);
    c.drawString(g_ux.reverseMode == 1U ? "SPA REAR RADAR" : "REAR TELEMETRY", 14, UI_TOP + 20, &g_font24);
    c.fillRoundRect(W - 64, UI_TOP + 6, 52, 30, 6, p.primary);
    c.setTextDatum(MC_DATUM);
    c.setTextColor(p.onPrimary);
    c.drawString("R", W - 38, UI_TOP + 21, &g_font24);
    if (g_ux.reverseMode == 1U) {   // SPA Radar View (zones idle: no SPA distance telemetry on this bus)
        const int cx = W / 2;
        const int cy = ICM_LCD_HEIGHT - 26;
        drawArcBand(c, cx, cy, 214, 190, 5.0f, blendTo(COL_EMERALD, p.bg, 120U));
        drawArcBand(c, cx, cy, 160, 140, 5.0f, blendTo(COL_AMBER, p.bg, 120U));
        drawArcBand(c, cx, cy, 108, 92, 5.0f, blendTo(COL_RED, p.bg, 120U));
        c.fillRoundRect(cx - 64, cy - 30, 128, 50, 10, p.card);
        uiDrawFrame(c, cx - 64, cy - 30, 128, 50, 10);
        c.setTextColor(p.bright);
        c.drawString("REAR", cx, cy - 12, &fonts::Font2);
        c.setTextColor(p.dim);
        c.drawString("NO SPA DISTANCE DATA", cx, UI_TOP + 50, &fonts::Font2);
        return;
    }
    // Rear Telemetry & Volts
    struct Card { const char* lbl; char val[16]; };
    Card cards[3]{};
    cards[0].lbl = "BATTERY";
    if (st.batteryMv > 1000U) snprintf(cards[0].val, sizeof(cards[0].val), "%.1fV", static_cast<float>(st.batteryMv) / 1000.0f);
    else                      snprintf(cards[0].val, sizeof(cards[0].val), "--.-V");
    cards[1].lbl = "SPEED";
    snprintf(cards[1].val, sizeof(cards[1].val), "%.0f", useImp ? st.speedMph : static_cast<float>(st.speedKph10) * 0.1f);
    cards[2].lbl = "COOLANT";
    const bool useTempF = (g_ux.tempUnitF != 0U);
    if (st.coolantC > -60) snprintf(cards[2].val, sizeof(cards[2].val), "%d\xC2\xB0%c", useTempF ? cToF(st.coolantC) : st.coolantC, useTempF ? 'F' : 'C');
    else                   snprintf(cards[2].val, sizeof(cards[2].val), "--");
    const int cw = (W - 40) / 3;
    for (int i = 0; i < 3; i++) {
        const int x = 10 + i * (cw + 10);
        const int y = UI_TOP + 50;
        const int h = ICM_LCD_HEIGHT - y - 14;
        if (!c.intersectsY(y, h)) continue;
        c.fillRoundRect(x, y, cw, h, 10, p.card);
        uiDrawFrame(c, x, y, cw, h, 10);
        c.setTextDatum(MC_DATUM);
        c.setTextColor(p.dim);
        c.drawString(cards[i].lbl, x + cw / 2, y + 24, &fonts::Font2);
        c.setTextColor(p.bright);
        c.drawString(cards[i].val, x + cw / 2, y + h / 2 + 10, &g_font46);
    }
}

void drawNightMinimal(StripCanvas& c, const VehicleStateSnapshot& st, uint8_t mode) {
    const UiThemePalette& p = g_ui.pal;
    c.fillRect(0, UI_TOP, ICM_LCD_WIDTH, ICM_LCD_HEIGHT - UI_TOP, COL_BLACK);
    char buf[16];
    c.setTextDatum(MC_DATUM);
    const int cy = (UI_TOP + ICM_LCD_HEIGHT) / 2;
    if (mode == 2U) {   // Speed Readout Only
        const bool useImp = (g_ui.unitModeIdx != 0U);
        snprintf(buf, sizeof(buf), "%.0f", useImp ? st.speedMph : static_cast<float>(st.speedKph10) * 0.1f);
        c.setTextColor(p.primary);
        c.drawString(buf, ICM_LCD_WIDTH / 2, cy - 8, &g_font46);
        c.setTextColor(p.dim);
        c.drawString(useImp ? "MPH" : "KM/H", ICM_LCD_WIDTH / 2, cy + 40, &fonts::Font2);
    } else {            // Dim Clock Only
        if (st.rtcHour >= 0 && st.rtcMin >= 0) {
            int hh = st.rtcHour;
            if (!g_ui.clock24h) { hh %= 12; if (hh == 0) hh = 12; }
            snprintf(buf, sizeof(buf), "%d:%02d", hh, static_cast<int>(st.rtcMin));
        } else {
            snprintf(buf, sizeof(buf), "--:--");
        }
        c.setTextColor(p.dim);
        c.drawString(buf, ICM_LCD_WIDTH / 2, cy, &g_font46);
    }
}

void drawLcdTest(StripCanvas& c, uint8_t step) {
    const int W = ICM_LCD_WIDTH;
    const int top = UI_TOP;
    const int H = ICM_LCD_HEIGHT - top;
    uint32_t hintCol = COL_BLACK;
    switch (step) {
        case 1: c.fillRect(0, top, W, H, 0xFF0000UL); break;
        case 2: c.fillRect(0, top, W, H, 0x00FF00UL); break;
        case 3: c.fillRect(0, top, W, H, 0x0000FFUL); hintCol = COL_WHITE; break;
        case 4: c.fillRect(0, top, W, H, 0xFFFFFFUL); break;
        case 5: c.fillRect(0, top, W, H, 0x000000UL); hintCol = COL_WHITE; break;
        case 6:   // 16-step gray ramp
            for (int i = 0; i < 16; i++) {
                const uint32_t g = static_cast<uint32_t>(i * 17);
                c.fillRect(i * (W / 16), top, W / 16, H, (g << 16) | (g << 8) | g);
            }
            hintCol = COL_RED;
            break;
        case 7: { // SMPTE-style colour bars
            static const uint32_t kBars[8] = { 0xFFFFFFUL, 0xFFFF00UL, 0x00FFFFUL, 0x00FF00UL,
                                               0xFF00FFUL, 0xFF0000UL, 0x0000FFUL, 0x000000UL };
            for (int i = 0; i < 8; i++) c.fillRect(i * (W / 8), top, W / 8, H, kBars[i]);
            hintCol = COL_RED;
            break;
        }
        case 8: { // 2 px checkerboard (stuck / dead pixel test), drawn only for this strip's rows
            c.fillRect(0, top, W, H, COL_BLACK);
            const int y0 = max(static_cast<int>(c.stripY()), top);
            const int y1 = c.stripY() + c.stripH();
            for (int y = y0 - (y0 % 2); y < y1; y += 2) {
                for (int x = ((y / 2) % 2) * 2; x < W; x += 4) {
                    c.fillRect(x, y, 2, 2, COL_WHITE);
                }
            }
            hintCol = COL_RED;
            break;
        }
        default:  // 9: alignment grid + border
            c.fillRect(0, top, W, H, COL_BLACK);
            for (int x = 0; x < W; x += 40) c.drawFastVLine(x, top, H, 0x808080UL);
            for (int y = top; y < ICM_LCD_HEIGHT; y += 40) c.drawFastHLine(0, y, W, 0x808080UL);
            c.drawRect(0, top, W, H, COL_WHITE);
            hintCol = COL_WHITE;
            break;
    }
    char hint[32];
    snprintf(hint, sizeof(hint), "LCD TEST %u/%u  TAP: NEXT", static_cast<unsigned>(step), static_cast<unsigned>(LCD_TEST_STEPS));
    c.setTextDatum(BC_DATUM);
    c.setTextColor(hintCol);
    c.drawString(hint, W / 2, ICM_LCD_HEIGHT - 4, &fonts::Font2);
}

struct StripRenderCtx {
    const VehicleStateSnapshot* st;
    ScreenId                    scr;
    bool                        overTempBanner;
    bool                        launchOverlay;
    bool                        confirmModal;
    int                         rowCount;
    bool                        reverseView;
    uint8_t                     nightView;
    uint8_t                     lcdTestStep;
};

void renderStripCallback(LGFX_Sprite& sp, int16_t stripY, int16_t stripH, void* rawCtx) {
    const StripRenderCtx* rctx = static_cast<const StripRenderCtx*>(rawCtx);
    const VehicleStateSnapshot& st = *rctx->st;
    const ScreenId scr = rctx->scr;
    StripCanvas c(sp, stripY, stripH);

    if (rctx->lcdTestStep != 0U) {
        if (c.intersectsY(0, UI_TOP)) c.fillRect(0, 0, ICM_LCD_WIDTH, UI_TOP, COL_BLACK);
        if (c.intersectsY(UI_TOP, ICM_LCD_HEIGHT - UI_TOP)) drawLcdTest(c, rctx->lcdTestStep);
        return;
    }

    if (c.intersectsY(0, UI_TOP)) {
        c.fillRect(0, 0, ICM_LCD_WIDTH, UI_TOP, COL_BLACK);
    }

    if (!rctx->overTempBanner) {
        if (rctx->confirmModal) {
            if (c.intersectsY(UI_TOP, ICM_LCD_HEIGHT - UI_TOP)) {
                drawUnifiedConfirmModal(c, millis());
            }
            return;
        }

        if (flasherUiModalActive()) {
            flasherUiDrawConfirmModal(c, st, millis());
            return;
        }

        if (tcmModUiModalActive()) {
            tcmModUiDraw(c, scr, st, millis());
            return;
        }

        if (rctx->reverseView) {
            if (c.intersectsY(UI_TOP, ICM_LCD_HEIGHT - UI_TOP)) drawReverseOverlay(c, st);
            return;
        }

        if (rctx->nightView != 0U) {
            if (c.intersectsY(UI_TOP, ICM_LCD_HEIGHT - UI_TOP)) drawNightMinimal(c, st, rctx->nightView);
            return;
        }

        if (rctx->launchOverlay) {
            if (c.intersectsY(UI_MODAL_TOP, ICM_LCD_HEIGHT - UI_MODAL_TOP)) {
                c.fillRect(0, UI_MODAL_TOP + 32, ICM_LCD_WIDTH, UI_MODAL_H - 32, g_ui.pal.bg);
                drawPushStartScreen(c, st);
            }
            return;
        }
    }

    const bool ptOverride = (scr == SCR_SPECIAL_PASSTHROUGH && st.ptMode != PT_OFF);
    const bool headerless = (scr == SCR_HOME) || isHeaderlessShellScreen(scr);
    const int  hdrY       = subHeaderTopY(scr, st);
    const int  hdrH       = subHeaderHeight(scr);
    const int  bodyY      = headerless ? UI_CONTENT_TOP : (hdrY + hdrH);

    if (!headerless && c.intersectsY(hdrY, hdrH)) {
        drawSubHeader(c, scr, st);
    }
    if (c.intersectsY(bodyY, ICM_LCD_HEIGHT - bodyY)) {
        c.fillRect(0, bodyY, ICM_LCD_WIDTH, ICM_LCD_HEIGHT - bodyY, g_ui.pal.bg);
    }

    if (c.intersectsY(bodyY, ICM_LCD_HEIGHT - bodyY)) {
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
        } else if (scr == SCR_QSCAN_DTC) {
            drawQscanDtcScreen(c, st);
        } else if (scr == SCR_SPECIAL_LOGGING) {
            drawLoggingScreen(c, st);
        } else if (scr == SCR_SPECIAL_PASSTHROUGH) {
            drawPassthroughScreen(c, st);
        } else if (scr == SCR_CAN_LOGGER_FILTER) {
            drawCanLoggerFilterScreen(c, st);
        } else if (scr == SCR_FLASHER_DETAIL) {
            flasherUiDrawDetail(c, st);
        } else if (scr == SCR_FLASHER_PROGRESS) {
            flasherUiDrawProgress(c, st);
        } else if (saabDiagUiIsScreen(scr)) {
            saabDiagUiDraw(c, scr, st, millis());
        } else if (tcmModUiIsScreen(scr)) {
            tcmModUiDraw(c, scr, st, millis());
        } else if (scr == SCR_USB_SD_DRIVE) {
            UsbSdUiDrawArgs args{
                &c.rawSprite(),
                c.stripY(),
                c.stripH(),
                static_cast<int16_t>(subBodyTopY(SCR_USB_SD_DRIVE)),
                static_cast<int16_t>(UI_BODY_BOT),
                &g_ui.pal,
                &g_font24,
                &g_font30
            };
            usbSdAppDrawScreen(args, millis());
            c.resyncAfterDirectSpriteDraw();
        } else if (scr == SCR_SETTINGS) {
            drawSettingsHub(c, s_cachedRows, rctx->rowCount);
        } else {
            if (scr == SCR_TH_SID) {
                drawSidPreviewBanner(c, st, g_ui.uiSidPage);
            } else if (scr == SCR_TH_SID_CUSTOM) {
                drawSidPreviewBanner(c, st, SID_PAGE_CUSTOM);
            } else if (scr == SCR_SYS_ACC_START) {
                drawAccStartStatusRibbon(c, st);
            } else if (scr == SCR_SYS_OVERTEMP) {
                drawOverTempStatusRibbon(c, st);
            } else if (scr == SCR_SECURITY_ACCESS) {
                drawSecurityAccessBanner(c, st);
            } else if (scr == SCR_BLINKERS_APP) {
                drawBlinkersTabBar(c);
            }
            drawScrollableList(c, scr, s_cachedRows, rctx->rowCount);
            if (scr == SCR_FLASHER_BROWSER) {
                flasherUiDrawBrowserOverlay(c, rctx->rowCount);
            }
        }
    }

    if (!ptOverride && !rctx->overTempBanner && c.intersectsY(UI_TOP, UI_ERR_TOAST_H)) {
        drawTopErrorToastOverlay(c, st);
    }

    if (!isHeaderlessShellScreen(scr) && c.intersectsY(UI_BODY_BOT, UI_FOOT_H)) {
        drawFooterBar(c, scr, st);
    }

    if (!rctx->overTempBanner && !gameHexModalOpen() && isSwipeNavActive(scr, ptOverride)) {
        drawSwipeEdgeOverlays(c, scr, st, millis());
    }

    if (gameHexModalOpen() && !rctx->overTempBanner) {
        drawGameHexKeypadModal(c);
    }

    if (rctx->overTempBanner) {
        drawVehicleAlertModal(c, st, millis());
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
    bool     valid     = false;
    bool     gaugesVis = true;
    uint8_t  card      = 0xFFU;
    uint32_t hash      = 0U;
    uint32_t themeSeq  = 0U;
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

void (*s_shellExitHandler)() = nullptr;

// espTECH32 > FLASHER screens (UI fragment: shares this anonymous namespace;
// hooks are declared earlier via flasher/flasher_ui.h)
#include "flasher/flasher_ui.cpp"
// espTECH32 > SAAB DIAG screens (UI fragment: shares this anonymous namespace)
#include "saab_diag/saab_diag_ui.cpp"
// espTECH32 > TCM Mod screens (UI fragment: shares this anonymous namespace)
#include "tcm_mod/tcm_mod_ui.cpp"
// USB & CAN LOGGER > ID FILTER screen (UI fragment: shares this anonymous namespace)
#include "can_filter_ui.h"

bool isMenuScreen(ScreenId scr) {
    return scr != SCR_DASH_CTRL &&
           scr != SCR_WIN_CTRL &&
           scr != SCR_EXTRA_THEME &&
           scr != SCR_SET_DATETIME &&
           scr != SCR_QSCAN_DTC &&
           scr != SCR_SPECIAL_LOGGING &&
           scr != SCR_CAN_LOGGER_FILTER &&
           scr != SCR_SPECIAL_PASSTHROUGH &&
           scr != SCR_FLASHER_DETAIL &&
           scr != SCR_FLASHER_PROGRESS &&
           scr != SCR_USB_SD_DRIVE &&
           !saabDiagUiIsScreen(scr) &&
           !tcmModUiIsScreen(scr);   // SCR_SECURITY_ACCESS, SCR_SECURITY_RESTORE & SCR_BLINKERS_APP are scrollable menu lists
}

bool isLiveTelemetryMenu(ScreenId scr) {
    return scr == SCR_HOME || scr == SCR_TRIP || scr == SCR_OBUS_INFO ||
           scr == SCR_VEHICLE || scr == SCR_SET_SYSTEM || scr == SCR_CAT_APPS ||
           scr == SCR_CAT_SYSTEM || scr == SCR_SYS_BUS_MODE || scr == SCR_SYS_OVERTEMP ||
           scr == SCR_SYS_HW_STATUS || scr == SCR_SYS_ERR_TOAST || scr == SCR_TH_GAUGE_TEST ||
           scr == SCR_EXTRA_ICM2_OBUS || scr == SCR_APP_USB_CAN || scr == SCR_TH_SID ||
           scr == SCR_TH_SID_CUSTOM || scr == SCR_SYS_ACC_START;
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
    if (g_ui.forceFullRefresh) {
        g_ui.forceFullRefresh = false;
        s_cachedScreen        = static_cast<ScreenId>(0xFFU);
        markDirtyAll();
    }

    // 1. Auto-hiding fault-first P / I bus status tracking (honest link states)
    auto visForState = [&](uint8_t ls, uint32_t& onlineSince) -> uint8_t {
        if (ls == ICM_LINK_ST_LIVE) {
            if (onlineSince == 0U) onlineSince = (nowMs != 0U) ? nowMs : 1U;
            return ((nowMs - onlineSince) < 5000UL) ? 1U : 2U;   // green, then hidden
        }
        onlineSince = 0U;
        if (ls == ICM_LINK_ST_NO_BUS) return 3U;   // gray / amber (desk, unplugged)
        if (ls == ICM_LINK_ST_QUIET)  return 4U;   // dim cyan (quiet / sleeping)
        return 0U;                                 // red (NO ACK / ERR / NO C6)
    };
    g_ui.pbusVisMode = visForState(icmS3BusLinkState(ICM_BUS_PBUS), g_ui.pbusOnlineSinceMs);
    g_ui.ibusVisMode = visForState(icmS3BusLinkState(ICM_BUS_IBUS), g_ui.ibusOnlineSinceMs);

    const bool otActive    = s_alertRt.cltTripped || s_alertRt.atfTripped ||
                             s_alertRt.oilTripped || s_alertRt.lvlTripped;
    const bool toastActive = (nowMs < g_ui.toastUntilMs) && (g_ui.toast[0] != '\0');
    const int16_t otTempF  = s_alertRt.cltTripped ? g_ui.overTempLastCltF : g_ui.overTempLastIatF;
    ErrUiState errSt{};
    getErrorUiState(nowMs, errSt);
    const bool errToastShow = errSt.toastActive && !overTempBanner && (st.ptMode == PT_OFF);

    // 2. Top Error Toast Overlay diff (Strip 0 = 28 px)
    const bool clearHi  = isClearHighlightActive(nowMs);
    const bool selectHi = isSelectHighlightActive(nowMs);
    const bool tech2Modal = (g_ui.confirmKind != UI_CONFIRM_NONE);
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
    const bool hasBack  = ((g_ui.depth > 1U) || (g_ui.shellApp != UI_SHELL_NONE)) &&
                          !flasherUiBackLocked(scr) && !tcmModUiBackLocked(scr);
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
        h = fnvHash(h, static_cast<uint32_t>(g_ui.confirmKind));
        h = fnvHash(h, clearHi ? 1U : 0U);
        h = fnvHash(h, selectHi ? 1U : 0U);
        h = fnvHash(h, g_ui.themeSeq);
        if (h != s_prevTech2Hash) {
            s_prevTech2Hash = h;
            markDirtyAll();
        }
        return;
    }

    // Full-screen LCD test / reverse / night-panel minimal views (enter / leave + live content)
    {
        static uint8_t  s_prevViewSig  = 0xFFU;
        static uint32_t s_prevViewHash = 0U;
        const uint8_t viewSig = static_cast<uint8_t>((g_ui.lcdTestStep & 0x0FU) |
                                                     (g_ui.reverseViewActive ? 0x10U : 0U) |
                                                     ((g_ui.nightViewMode & 0x03U) << 5));
        if (viewSig != s_prevViewSig) {
            s_prevViewSig  = viewSig;
            s_prevViewHash = 0U;
            g_ui.rowsNeedCheck = true;
            s_cachedScreen = static_cast<ScreenId>(0xFFU);   // force a full body refresh when the view closes
            markDirtyAll();
        }
        if (viewSig != 0U) {
            uint32_t h = 2166136261UL;
            h = fnvHash(h, g_ui.themeSeq);
            if (g_ui.reverseViewActive) {
                h = fnvHash(h, st.batteryMv / 100U);
                h = fnvHash(h, st.speedKph10 / 10U);
                h = fnvHash(h, static_cast<uint32_t>(st.coolantC + 200));
                h = fnvHash(h, static_cast<uint32_t>(st.rtcMin + 2));
            } else if (g_ui.nightViewMode != 0U) {
                h = fnvHash(h, st.speedKph10 / 10U);
                h = fnvHash(h, static_cast<uint32_t>(st.rtcMin + 2));
                h = fnvHash(h, static_cast<uint32_t>(st.rtcHour + 2));
            }
            if (h != s_prevViewHash) {
                s_prevViewHash = h;
                markDirtyAll();
            }
            return;
        }
    }

    // 3. Overlay transitions & live diffs
    if (overTempBanner != s_prevOtBanner || g_ui.launchOverlayActive != s_prevLaunchOv) {
        s_prevOtBanner = overTempBanner;
        s_prevLaunchOv = g_ui.launchOverlayActive;
        g_ui.rowsNeedCheck = true;
        markDirtyAll();
    }

    if (overTempBanner) {
        static uint32_t s_prevAlertModalHash = 0U;
        uint32_t ah = 2166136261UL;
        ah = fnvHash(ah, static_cast<uint32_t>(s_alertRt.activeModalKind));
        ah = fnvHash(ah, static_cast<uint32_t>(nowMs / 260UL)); // pulsing warning header
        ah = fnvHash(ah, static_cast<uint32_t>(s_alertRt.liveCltF + 1000));
        ah = fnvHash(ah, static_cast<uint32_t>(s_alertRt.liveAtfF + 1000));
        ah = fnvHash(ah, static_cast<uint32_t>(s_alertRt.liveDieF + 1000));
        ah = fnvHash(ah, s_alertRt.ackBtnPressed ? 1U : 0U);
        ah = fnvHash(ah, g_ux.tempUnitF);
        if (ah != s_prevAlertModalHash) {
            s_prevAlertModalHash = ah;
            markDirtyYRange(VALERT_MODAL_Y, VALERT_MODAL_Y + VALERT_MODAL_H);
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

    // 4a. Unified SubHeader live bus/mode pill diffing (P/I link states, lock state, app mode pills)
    if (scr != SCR_HOME) {
        static uint32_t s_prevUnifiedSubHdrHash = 0U;
        uint32_t sh = 2166136261UL;
        sh = fnvHash(sh, static_cast<uint32_t>(scr));
        sh = fnvHash(sh, g_ui.themeSeq);
        sh = fnvHash(sh, g_ux.borderStyle);
        sh = fnvHash(sh, icmS3BusLinkState(ICM_BUS_PBUS));
        sh = fnvHash(sh, icmS3BusLinkState(ICM_BUS_IBUS));
        sh = fnvHash(sh, flasherUiBackLocked(scr) ? 1U : 0U);
        sh = fnvHash(sh, flasherEngine().isRunning() ? 1U : 0U);
        if (scr == SCR_SPECIAL_LOGGING) {
            sh = fnvHash(sh, static_cast<uint32_t>(st.loggingMode));
            sh = fnvHash(sh, static_cast<uint32_t>(st.sdAlert));
            sh = fnvHash(sh, st.sdReady ? 1U : 0U);
        } else if (scr == SCR_SPECIAL_PASSTHROUGH) {
            sh = fnvHash(sh, static_cast<uint32_t>(st.ptMode));
            sh = fnvHash(sh, st.ptChannelOpen ? 1U : 0U);
            sh = fnvHash(sh, s_ptSessionView ? 1U : 0U);
        } else if (scr == SCR_USB_SD_DRIVE) {
            UsbSdAppSnapshot uSnap{};
            usbSdAppGetSnapshot(nowMs, uSnap);
            sh = fnvHash(sh, uSnap.active ? 1U : 0U);
            sh = fnvHash(sh, static_cast<uint32_t>(uSnap.state));
            sh = fnvHash(sh, uSnap.localSdOk ? 1U : 0U);
        } else if (scr == SCR_SECURITY_ACCESS && s_sasUiValid) {
            sh = fnvHash(sh, static_cast<uint32_t>(s_sasUiInfo.status));
            sh = fnvHash(sh, s_secVaultStatus.cardAuthorized ? 1U : 0U);
            sh = fnvHash(sh, s_secVaultStatus.vaultReady ? 1U : 0U);
        } else if (scr == SCR_SECURITY_RESTORE) {
            sh = fnvHash(sh, static_cast<uint32_t>(s_sasBackupCount));
        } else if (scr == SCR_TH_SID_CUSTOM) {
            sh = fnvHash(sh, (g_ui.uiSidPage == SID_PAGE_CUSTOM) ? 1U : 0U);
        } else if (scr == SCR_SYS_ACC_START) {
            AccLiveStatusSnapshot accSnap{};
            accAutoGetLiveStatus(accSnap);
            sh = fnvHash(sh, accSnap.busBlocked ? 1U : 0U);
            sh = fnvHash(sh, accSnap.accOnline ? 1U : 0U);
        }
        if (sh != s_prevUnifiedSubHdrHash) {
            s_prevUnifiedSubHdrHash = sh;
            markDirtySubHeader();
        }
    }

    if (isMenuScreen(scr)) {
        bool pollRows = screenChanged || g_ui.rowsNeedCheck;
        if (!pollRows && isLiveTelemetryMenu(scr) && (nowMs - s_lastRowsPollMs) >= 50UL) {
            pollRows = true;
        } else if (!pollRows && (scr == SCR_SYS_INFO || scr == SCR_ERR_LOG) && (nowMs - s_lastRowsPollMs) >= 100UL) {
            pollRows = true;
        }

        const int maxR = (scr == SCR_HOME) ? 8 : kMaxMenuRows;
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
                        s_tempRows[i].placeholder != s_cachedRows[i].placeholder ||
                        s_tempRows[i].kind != s_cachedRows[i].kind ||
                        s_tempRows[i].swatch != s_cachedRows[i].swatch) {
                        s_cachedRows[i] = s_tempRows[i];
                        if (scr == SCR_SETTINGS) markDirtyBody();
                        else                     markRowDirty(scr, i, curScrollY);
                    }
                }
            }
        } else {
            clampScroll(scr, s_cachedRowCount);
        }

        const int curScrollY = static_cast<int>(lroundf(curFrame().scrollPx));
        static int8_t  s_prevHubPressedTile = -1;
        static int16_t s_prevListPressedRow = -1;
        if (g_ui.hubPressedTile != s_prevHubPressedTile) {
            s_prevHubPressedTile = g_ui.hubPressedTile;
            if (scr == SCR_SETTINGS) markDirtyBody();
        }
        if (g_ui.listPressedRow != s_prevListPressedRow) {
            if (scr != SCR_SETTINGS && isCustomAppMatteListScreen(scr)) {
                markRowDirty(scr, s_prevListPressedRow, curScrollY);
                markRowDirty(scr, g_ui.listPressedRow, curScrollY);
            }
            s_prevListPressedRow = g_ui.listPressedRow;
        }
        if (!screenChanged) {
            if (curScrollY != s_prevScrollY) {
                s_prevScrollY     = curScrollY;
                s_prevSelectedIdx = curFrame().selectedIdx;
                markDirtyList(scr);
            } else if (curFrame().selectedIdx != s_prevSelectedIdx) {
                if (scr != SCR_SETTINGS) {
                    markRowDirty(scr, s_prevSelectedIdx, curScrollY);
                    markRowDirty(scr, curFrame().selectedIdx, curScrollY);
                }
                s_prevSelectedIdx = curFrame().selectedIdx;
            }
        }

        if (scr == SCR_TH_SID || scr == SCR_TH_SID_CUSTOM) {
            static uint32_t s_lastCsidBannerMs = 0U;
            static uint32_t s_prevSidBannerHash = 0U;
            uint32_t bh = 2166136261UL;
            bh = fnvHash(bh, static_cast<uint32_t>(scr));
            bh = fnvHash(bh, (scr == SCR_TH_SID) ? g_ui.uiSidPage : SID_PAGE_CUSTOM);
            bh = fnvHash(bh, g_ux.tempUnitF);
            bh = fnvHash(bh, g_ux.speedUnitKmh);
            bh = fnvHash(bh, g_ui.clock24h ? 1U : 0U);
            bh = fnvHash(bh, g_ui.themeSeq);
            if (screenChanged || bh != s_prevSidBannerHash || (nowMs - s_lastCsidBannerMs) >= 220UL) {
                s_lastCsidBannerMs  = nowMs;
                s_prevSidBannerHash = bh;
                markDirtyYRange(SID_CUST_BANNER_Y, SID_CUST_LIST_TOP_Y);
            }
        } else if (scr == SCR_SYS_ACC_START) {
            static char s_prevAccRibStr[72] = "";
            AccLiveStatusSnapshot accSnap{};
            accAutoGetLiveStatus(accSnap);
            const bool useF = (g_ux.tempUnitF != 0U);
            const int cltV  = (st.coolantC > -60) ? (useF ? cToF(st.coolantC) : static_cast<int>(st.coolantC)) : -999;
            const int ambV  = (st.ambientC > -60) ? (useF ? cToF(st.ambientC) : static_cast<int>(st.ambientC)) : -999;
            char curAccStr[72];
            snprintf(curAccStr, sizeof(curAccStr), "%d|%d|%s|%u|%u|%lu",
                     cltV, ambV, accRunStateBadgeText(accSnap),
                     accSnap.busBlocked ? 1U : 0U, useF ? 1U : 0U,
                     static_cast<unsigned long>(g_ui.themeSeq));
            if (screenChanged || strcmp(curAccStr, s_prevAccRibStr) != 0) {
                strncpy(s_prevAccRibStr, curAccStr, sizeof(s_prevAccRibStr) - 1U);
                s_prevAccRibStr[sizeof(s_prevAccRibStr) - 1U] = '\0';
                markDirtyYRange(ACC_AUTO_RIBBON_Y, ACC_AUTO_LIST_TOP_Y);
            }
        } else if (scr == SCR_SECURITY_ACCESS) {
            static uint32_t s_prevSasBannerHash = 0U;
            uint32_t sh2 = 2166136261UL;
            sh2 = fnvHash(sh2, static_cast<uint32_t>(s_sasUiInfo.status));
            sh2 = fnvHash(sh2, s_secVaultStatus.cardAuthorized ? 1U : 0U);
            sh2 = fnvHash(sh2, s_secVaultStatus.vaultReady ? 1U : 0U);
            sh2 = fnvHashStr(sh2, s_secVaultStatus.activeVin);
            sh2 = fnvHash(sh2, g_ui.themeSeq);
            if (screenChanged || sh2 != s_prevSasBannerHash) {
                s_prevSasBannerHash = sh2;
                markDirtyYRange(SAS_BANNER_Y, SAS_LIST_TOP_Y);
            }
        } else if (scr == SCR_BLINKERS_APP) {
            static uint8_t s_prevBlinkTab = 0xFFU;
            if (screenChanged || s_blinkersTab != s_prevBlinkTab) {
                s_prevBlinkTab = s_blinkersTab;
                markDirtyYRange(BLINKERS_TAB_Y, BLINKERS_LIST_TOP_Y);
            }
        } else if (scr == SCR_SYS_OVERTEMP) {
            static uint32_t s_prevOtRibHash = 0U;
            uint32_t oh = 2166136261UL;
            oh = fnvHash(oh, static_cast<uint32_t>(st.coolantC + 200));
            oh = fnvHash(oh, static_cast<uint32_t>(st.atfC + 200));
            oh = fnvHash(oh, (st.rpm > 400U) ? 1U : 0U);
            oh = fnvHash(oh, (st.telltaleBits & ICM_TT_OIL) ? 1U : 0U);
            oh = fnvHash(oh, static_cast<uint32_t>(lroundf(g_ui.dieTempC * 2.0f)));
            oh = fnvHash(oh, g_ux.tempUnitF);
            oh = fnvHash(oh, g_engAlert.coolantLimitF);
            oh = fnvHash(oh, g_engAlert.atfLimitF);
            oh = fnvHash(oh, g_ui.themeSeq);
            if (screenChanged || oh != s_prevOtRibHash) {
                s_prevOtRibHash = oh;
                markDirtyYRange(OVERTEMP_RIBBON_Y, OVERTEMP_LIST_TOP_Y);
            }
        }

        if (scr == SCR_HOME) {
            const bool gaugesVis = isHomeGaugesVisible();
            if (!gaugesVis) {
                if (!s_homeSig.valid || s_homeSig.gaugesVis != false || s_homeSig.themeSeq != g_ui.themeSeq) {
                    s_homeSig.valid     = true;
                    s_homeSig.gaugesVis = false;
                    s_homeSig.card      = 0xFFU;
                    s_homeSig.hash      = 0U;
                    s_homeSig.themeSeq  = g_ui.themeSeq;
                    markDirtyYRange(UI_CONTENT_TOP, ICM_LCD_HEIGHT);
                }
                return;
            }
            const uint8_t card = resolveActiveHomeGaugeId();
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
                    h = fnvHash(h, g_ux.tempUnitF);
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
            const bool visFlipped = !s_homeSig.valid || !s_homeSig.gaugesVis;
            if (visFlipped || s_homeSig.card != card || s_homeSig.hash != h || s_homeSig.themeSeq != g_ui.themeSeq) {
                s_homeSig.valid     = true;
                s_homeSig.gaugesVis = true;
                s_homeSig.card      = card;
                s_homeSig.hash      = h;
                s_homeSig.themeSeq  = g_ui.themeSeq;
                if (visFlipped) {
                    markDirtyYRange(UI_CONTENT_TOP, ICM_LCD_HEIGHT);
                } else {
                    markDirtyYRange(HOME_GAUGE_Y, effectiveHomeListY());
                }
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
        const bool startCrank = g_ui.dashStartCommitted || ((st.crankStatus & ICM_CRANK_ST_ACTIVE) != 0U) || dashCanCtrlIsCranking();
        const uint32_t crankT = g_ui.dashStartCommitted
                                    ? (min<uint32_t>(PUSH_START_MAX_CRANK_MS, nowMs - g_ui.dashStartCommitMs) / 100UL)
                                    : 0xFFU;
        const bool startCd    = ((st.crankStatus & ICM_CRANK_ST_COOLDOWN) != 0U) ||
                                (g_ui.launchCooldownUntilMs != 0U && static_cast<int32_t>(nowMs - g_ui.launchCooldownUntilMs) < 0);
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
        dh = fnvHash(dh, (st.rpm >= PUSH_START_RPM_CUTOFF) ? st.rpm : 0U);
        dh = fnvHash(dh, dashPushStartEnabled() ? 1U : 0U);
        dh = fnvHash(dh, g_ui.dashStartTouchDown ? 1U : 0U);
        dh = fnvHash(dh, startCrank ? 1U : 0U);
        dh = fnvHash(dh, startCd ? 1U : 0U);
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

    if (scr == SCR_QSCAN_DTC) {
        if (screenChanged || g_ui.rowsNeedCheck || (nowMs - s_lastRowsPollMs) >= 60UL) {
            s_lastRowsPollMs   = nowMs;
            g_ui.rowsNeedCheck = false;
            dtcStoreSnapshot(s_uiDtcEntries, s_uiDtcCap, s_uiDtcCount);
            clampScroll(SCR_QSCAN_DTC, 0);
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
        const uint32_t hBar = (st.dtcScanRunning ? 1U : 0U) | (clrArmed ? 2U : 0U) |
                              (st.dtcClearRunning ? 4U : 0U) | (g_ui.themeSeq << 3);
        if (hBar != s_prevDtcBarHash) {
            s_prevDtcBarHash = hBar;
            markDirtyYRange(FOOT_BTN_Y - 2, ICM_LCD_HEIGHT);
        }
        static uint32_t s_prevDtcListSig = 0U;
        uint32_t dtcSig = 2166136261UL;
        dtcSig = fnvHash(dtcSig, static_cast<uint32_t>(s_uiDtcCount));
        dtcSig = fnvHash(dtcSig, static_cast<uint32_t>(curFrame().selectedIdx + 2));
        dtcSig = fnvHash(dtcSig, static_cast<uint32_t>(curScrollY + 10));
        dtcSig = fnvHash(dtcSig, st.dtcScanRunning ? 1U : 0U);
        dtcSig = fnvHash(dtcSig, st.dtcClearRunning ? 1U : 0U);
        dtcSig = fnvHash(dtcSig, st.dtcLastOpResult);
        dtcSig = fnvHash(dtcSig, icmS3BusLinkState(ICM_BUS_PBUS));
        dtcSig = fnvHash(dtcSig, icmS3BusLinkState(ICM_BUS_IBUS));
        if (s_uiDtcCount == 0U && (st.dtcScanRunning || st.dtcClearRunning)) {
            dtcSig = fnvHash(dtcSig, nowMs / 50UL);   // smooth indeterminate sweep animation
        }
        if (dtcSig != s_prevDtcListSig) {
            s_prevDtcListSig = dtcSig;
            s_prevDtcCount   = s_uiDtcCount;
            s_prevDtcSelIdx  = curFrame().selectedIdx;
            s_prevDtcScrollY = curScrollY;
            markDirtyYRange(QSCAN_LIST_TOP, QSCAN_LIST_BOT);
        }
        return;
    }

    if (scr == SCR_SPECIAL_LOGGING) {
        CanLiveMonitorSnapshot liveSnap{};
        canLogFilterGetLiveSnapshot(liveSnap);
        char filtTag[28];
        canLogFilterFormatBadge(filtTag, sizeof(filtTag));
        uint32_t hCard = 2166136261UL;
        hCard = fnvHash(hCard, st.sdReady ? 1U : 0U);
        hCard = fnvHash(hCard, static_cast<uint32_t>(st.sdAlert));
        hCard = fnvHash(hCard, static_cast<uint32_t>(st.loggingMode));
        hCard = fnvHash(hCard, st.loggedIBus);
        hCard = fnvHash(hCard, st.loggedPBus);
        hCard = fnvHash(hCard, st.ibusBytes / 1024UL);
        hCard = fnvHash(hCard, st.pbusBytes / 1024UL);
        hCard = fnvHash(hCard, st.sdDrops);
        hCard = fnvHash(hCard, icmS3BusLinkState(ICM_BUS_PBUS));
        hCard = fnvHash(hCard, icmS3BusLinkState(ICM_BUS_IBUS));
        hCard = fnvHashStr(hCard, st.sdActivePath);
        hCard = fnvHashStr(hCard, filtTag);
        if (liveSnap.frameCount > 0U && st.loggingMode == LOG_OFF) {
            hCard = fnvHash(hCard, liveSnap.frames[0].ts_ms / 80UL);
            hCard = fnvHash(hCard, liveSnap.frames[0].can_id);
        }
        if (hCard != s_prevLogCardHash) {
            s_prevLogCardHash = hCard;
            markDirtyYRange(LOG_CARD_Y - 3, LOG_CARD_Y + LOG_CARD_H + 5);
        }
        if (static_cast<uint8_t>(st.loggingMode) != s_prevLogMode) {
            s_prevLogMode = static_cast<uint8_t>(st.loggingMode);
            markDirtyYRange(LOG_BTN_GY0 - 2, effectiveBodyBot(SCR_SPECIAL_LOGGING, false));
        }
        return;
    }

    if (scr == SCR_CAN_LOGGER_FILTER) {
        const uint32_t hFilt = canFilterUiComputeHash(nowMs);
        if (hFilt != s_cfUi.bodyHash) {
            s_cfUi.bodyHash = hFilt;
            markDirtyYRange(UI_CONTENT_TOP, effectiveBodyBot(SCR_CAN_LOGGER_FILTER, false));
        }
        return;
    }

    if (scr == SCR_SPECIAL_PASSTHROUGH) {
        if (static_cast<uint8_t>(st.ptMode) != s_prevPtMode) {
            s_prevPtMode = static_cast<uint8_t>(st.ptMode);
            markDirtyAll();
            return;
        }
        uint32_t hCtr = 2166136261UL;
        hCtr = fnvHash(hCtr, icmS3BusLinkState(ICM_BUS_PBUS));
        hCtr = fnvHash(hCtr, icmS3BusLinkState(ICM_BUS_IBUS));
        if (st.ptMode != PT_OFF) {
            hCtr = fnvHash(hCtr, st.ptChannelOpen ? 1U : 0U);
            hCtr = fnvHash(hCtr, st.ptTxFrames);
            hCtr = fnvHash(hCtr, st.ptRxFrames);
            hCtr = fnvHash(hCtr, st.uartDrops);
        }
        if (hCtr != s_prevPtCtrHash) {
            s_prevPtCtrHash = hCtr;
            markDirtyYRange(UI_SUB_BODY_TOP, UI_BODY_BOT - 48);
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

    const bool overTempBanner = vehicleAlertModalActive();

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
    if (scr == SCR_QSCAN_DTC && !overTempBanner && !g_ui.launchOverlayActive && s_uiDtcCount == 0U) {
        dtcStoreSnapshot(s_uiDtcEntries, s_uiDtcCap, s_uiDtcCount);
    }

    StripRenderCtx rctx{
        &st,
        scr,
        overTempBanner,
        g_ui.launchOverlayActive,
        (g_ui.confirmKind != UI_CONFIRM_NONE),
        s_cachedRowCount,
        g_ui.reverseViewActive,
        g_ui.nightViewMode,
        g_ui.lcdTestStep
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
    const ScreenId scr      = curFrame().screen;
    const bool     gVis     = isHomeGaugesVisible();
    const uint8_t  card     = gVis ? resolveActiveHomeGaugeId() : 0xFFU;
    const bool     ptOrSafe = (st.ptMode != PT_OFF) || isFlashSafeActive() ||
                              flasherBusSessionActive() || saabDiagBusSessionActive();
    const bool     awake    = (!screenSleeping || overTempBanner) && !ptOrSafe;

    uint8_t flags = 0U;
    if (awake) {
        flags |= ICM_UIBUS_SCREEN_AWAKE;
        const bool homeNeedsPbus = (scr == SCR_HOME) && gVis && (card != 2U && card != 4U);
        const bool menuNeedsPbus = (scr == SCR_SYS_INFO || scr == SCR_VEHICLE || scr == SCR_TRIP ||
                                    scr == SCR_QSCAN_DTC || scr == SCR_DASH_CTRL);
        const bool pushOn        = (g_ui.specialFlags & ICM_SPEC_PUSH_START) != 0U;
        if (overTempBanner || g_ui.launchOverlayActive || homeNeedsPbus || menuNeedsPbus || pushOn || !st.ibusOk) {
            flags |= ICM_UIBUS_NEED_PBUS_SUMMARY;
        }
        if (scr == SCR_HOME && gVis && card == 6U &&
            ((g_ui.busTxFlags & ICM_BUSTX_T8_CARD7_POLL) != 0U) &&
            !overTempBanner && !g_ui.launchOverlayActive &&
            !st.dtcScanRunning && !st.dtcClearRunning) {
            flags |= ICM_UIBUS_POLL_T8_CARD7;
        }
    }
    if (scr == SCR_QSCAN_DTC) {
        flags |= ICM_UIBUS_OVR_QSCAN_SCR;
    }
    if ((g_ui.confirmKind != UI_CONFIRM_NONE)) {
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

const char* currentShellExitTitle() {
    if (g_ui.shellApp == UI_SHELL_FLASHER) return "MODULE FLASHER";
    if (g_ui.shellApp == UI_SHELL_TCM_MOD) return "TCM ADJUSTMENTS";
    return saabDiagUiShellHeaderTitle();
}

void handleTap(int16_t x, int16_t y, const VehicleStateSnapshot& st) {
    if (y < UI_TOP) return;
    const uint32_t nowMs = millis();

    // Global Engine, Oil & Thermal Alert Modal: requires tapping [ ACKNOWLEDGE ]
    if (vehicleAlertModalActive()) {
        if (hitVehicleAlertAckBtn(x, y)) {
            acknowledgeVehicleAlert();
        }
        return;
    }

    // CubeBoy GameShark Touch Hex Keypad Modal
    if (gameHexModalOpen()) {
        handleGameHexKeypadTap(x, y);
        return;
    }

    // Full-screen LCD colour / pixel test: any tap advances (last pattern returns to the menu)
    if (g_ui.lcdTestStep != 0U) {
        advanceLcdTest();
        return;
    }
    // Night-panel minimal view: a tap temporarily restores the full UI
    if (g_ui.nightViewMode != 0U) {
        g_ui.tempWakeUntilMs = (nowMs + ICM_SCREEN_WAKE_MS) | 1UL;
        return;
    }
    // Reverse screen: taps only end a PREVIEW (the live reverse view stays up while in reverse)
    if (g_ui.reverseViewActive) {
        if (!st.reverseActive) g_ui.reverseHoldUntilMs = 0U;
        return;
    }

    ErrUiState errSt{};
    getErrorUiState(nowMs, errSt);
    const int errToastY0 = UI_ERR_TOAST_Y;
    const int errToastY1 = UI_ERR_TOAST_BOT;
    if (errSt.toastActive && (st.ptMode == PT_OFF) && y >= errToastY0 && y < errToastY1) {
        dismissActiveErrorToast(nowMs);
        markDirtySidDock();
        return;
    }

    const ScreenId scr    = curFrame().screen;
    const bool ptOverride = (scr == SCR_SPECIAL_PASSTHROUGH && st.ptMode != PT_OFF);
    const bool swipeMode  = isSwipeNavActive(scr, ptOverride);

    // Unified top-left header BACK (all submenus) / EXIT (standalone app root); SCR_HOME has no header
    if (!flasherUiModalActive() && !tcmModUiModalActive() && (g_ui.confirmKind == UI_CONFIRM_NONE) && hitSubHeaderBack(scr, st, x, y)) {
        triggerClearHighlightFlash(nowMs);
        if (flasherUiBackLocked(scr) || tcmModUiBackLocked(scr) || (shellRootExit(scr) && (flasherEngine().isRunning() || tcmModFlashLocked()))) {
            showToast("FLASHING - EXIT LOCKED");
        } else if (shellRootExit(scr)) {
            openConfirm(UI_CONFIRM_EXIT, UI_ACT_EXIT_SHELL, currentShellExitTitle());
        } else if (scr == SCR_SPECIAL_PASSTHROUGH) {
            // BACK safely stops an active passthrough (flush + Flash-Safe off + normal UART framing)
            if (st.ptMode != PT_OFF) {
                sendPassthroughMode(PT_OFF);
                showToast("PASSTHROUGH STOPPED");
            }
            s_ptSessionView = false;
            popScreen();
        } else if (scr == SCR_USB_SD_DRIVE) {
            handleUsbSdExitAction(nowMs);   // 2-tap if the PC still has the volume mounted
        } else if (scr == SCR_SECURITY_ACCESS) {
            s_sasVirginArmUntilMs = 0U;
            popScreen();
        } else {
            popScreen();
        }
        return;
    }

    // SD FLASHER header SETTINGS button (uniform Flasher Settings page; locked mid-transfer)
    if (!flasherUiModalActive() && hitSubHeaderSettings(scr, st, x, y)) {
        triggerSelectHighlightFlash(nowMs);
        if (flasherEngine().isRunning()) {
            showToast("FLASHER BUSY");
        } else {
            pushScreen(SCR_FLASHER_SETTINGS);
        }
        return;
    }

    // Bottom [ < ] and [ > ] buttons checked FIRST in BUTTONS mode; headerless standalone apps own full y=15..319
    if (!swipeMode && !isHeaderlessShellScreen(scr) && y >= (FOOT_BTN_Y - 2)) {
        if (x <= (FOOT_BACK_X + FOOT_BACK_W + 4)) {
            triggerClearHighlightFlash(nowMs);
            if (ptOverride) {
                showToast("HOLD [6] OR TAP EXIT");
            } else if (scr == SCR_USB_SD_DRIVE) {
                handleUsbSdExitAction(nowMs);
            } else if (shellRootExit(scr)) {
                if (flasherEngine().isRunning() || tcmModFlashLocked()) {
                    showToast("FLASHING - EXIT LOCKED");
                } else {
                    openConfirm(UI_CONFIRM_EXIT, UI_ACT_EXIT_SHELL, currentShellExitTitle());
                }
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
            const bool otActive    = s_alertRt.cltTripped || s_alertRt.atfTripped ||
                                     s_alertRt.oilTripped || s_alertRt.lvlTripped;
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
        if (saabDiagUiIsScreen(scr) && !ptOverride) {
            saabDiagUiTap(scr, x, y, st);
            return;
        }
        if (tcmModUiIsScreen(scr) && !ptOverride) {
            tcmModUiTap(x, y, nowMs, st);
            return;
        }
        if (scr == SCR_QSCAN_DTC && !ptOverride && y >= QSCAN_BTN_Y && y <= (QSCAN_BTN_Y + QSCAN_BTN_H)) {
            if (x >= QSCAN_SCAN_X && x <= (QSCAN_SCAN_X + QSCAN_BTN_W)) {
                sendDiagCmd(ICM_DIAG_SCAN_ALL, 0x03U, 0x1AU);
                showToast("SCANNING 18 ECUs");
            } else if (x >= QSCAN_CLEAR_X && x <= (QSCAN_CLEAR_X + QSCAN_BTN_W)) {
                if (st.rpm != 0U) {
                    g_ui.dtcClearArmUntilMs = 0U;
                    showToast("Stop engine (RPM 0) to clear DTCs", 2600UL);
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
        const bool otActive    = s_alertRt.cltTripped || s_alertRt.atfTripped ||
                                 s_alertRt.oilTripped || s_alertRt.lvlTripped;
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

    if (saabDiagUiIsScreen(scr)) {
        saabDiagUiTap(scr, x, y, st);
        return;
    }

    if (tcmModUiIsScreen(scr)) {
        tcmModUiTap(x, y, nowMs, st);
        return;
    }

    if (scr == SCR_USB_SD_DRIVE) {
        if (usbSdAppHitExitButton(x, y, subBodyTopY(SCR_USB_SD_DRIVE), UI_BODY_BOT)) {
            triggerSelectHighlightFlash(nowMs);
            usbSdToggleEnableEject(nowMs);   // ENABLE / EJECT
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
            if (x >= 12 && x <= 208) {
                g_ui.clock24h = !g_ui.clock24h;
                sendSidAction(SID_ACT_SYNC_PREFS);
                commitSettingsNvsNow();
                showToast(g_ui.clock24h ? "CLOCK: 24H" : "CLOCK: 12H");
            } else if (x >= 220 && x <= 468) {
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
        // Bottom Stock / Save buttons (top-left < BACK handles back navigation)
        const int actY = themeActionY(SCR_EXTRA_THEME);
        const int actH = themeActionH(SCR_EXTRA_THEME);
        if (y >= actY && y <= (actY + actH)) {
            if (x >= 158 && x <= 306) {
                g_ui.liveTheme = makeStockSaabTheme();
                computeThemePalette(g_ui.liveTheme, g_ui.pal);
                g_ui.themeSeq++;
                markDirtyAll();
                showToast("STOCK PREVIEW");
            } else if (x >= 316 && x <= 470) {
                saveLiveThemeToNvs();
            }
        }
        return;
    }

    if (scr == SCR_DASH_CTRL || scr == SCR_WIN_CTRL) {
        // Actuated exclusively via fail-safe touch-down / move / release in taskUiRender
        return;
    }

    if (scr == SCR_QSCAN_DTC) {
        if (s_uiDtcCount > 0U) {
            const int pageIdx = constrain(curFrame().selectedIdx, 0, static_cast<int>(s_uiDtcCount) - 1);
            // Header [<] and [>] pagination buttons
            if (s_uiDtcCount > 1U && y >= QSCAN_HDR_Y && y <= (QSCAN_HDR_Y + QSCAN_HDR_H + 2)) {
                if (x >= 330 && x <= 368) {
                    qscanDtcSwipePage(+1);   // previous page (slide right)
                    return;
                }
                if (x >= 434 && x <= 472) {
                    qscanDtcSwipePage(-1);   // next page (slide left)
                    return;
                }
            }
            // Prominent SAABWIS button on active DTC card -> "ARE YOU SURE?" modal
            if (x >= (QSCAN_WIS_BTN_X - 4) && x <= (QSCAN_WIS_BTN_X + QSCAN_WIS_BTN_W + 4) &&
                y >= (QSCAN_WIS_BTN_Y - 4) && y <= (QSCAN_WIS_BTN_Y + QSCAN_WIS_BTN_H + 4)) {
                if (flasherEngine().isRunning() || flasherBusSessionActive() || saabDiagBusSessionActive() ||
                    usbSdAppIsActive() || st.dtcScanRunning || st.dtcClearRunning) {
                    showToast("BUSY - TRY AGAIN");
                } else {
                    qscanOpenSaabWisConfirm(s_uiDtcEntries[pageIdx], st);
                }
                return;
            }
        }
        return;
    }

    if (scr == SCR_CAN_LOGGER_FILTER) {
        tapCanLoggerFilterScreen(x, y, st);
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
                if (modes[i] == LOG_IBUS)      canLogFilterSetBusScope(CAN_FILT_BUS_IBUS_ONLY, true);
                else if (modes[i] == LOG_PBUS) canLogFilterSetBusScope(CAN_FILT_BUS_PBUS_ONLY, true);
                else if (modes[i] == LOG_BOTH) canLogFilterSetBusScope(CAN_FILT_BUS_BOTH, true);
                sendLoggingMode(modes[i]);
                static const char* const kMsgs[4] = { "LOG: OFF", "LOG: I-BUS", "LOG: P-BUS", "LOG: BOTH (HI LOAD)" };
                showToast(kMsgs[i]);
                markDirtyAll();
                return;
            }
        }
        const int flY = logFlushBtnY();
        if (y >= flY && y <= (flY + 34)) {
            if (x >= 8 && x <= 234) {
                UiOutboundCmd cmd{};
                cmd.type = UI_CMD_LOG_FLUSH;
                pushUiCommand(cmd);
                showToast("SD FLUSHED");
            } else if (x >= 246 && x <= 472) {
                pushScreen(SCR_CAN_LOGGER_FILTER);
            }
        }
        return;
    }

    if (scr == SCR_SECURITY_ACCESS && y >= SAS_BANNER_Y && y < SAS_LIST_TOP_Y) {
        refreshSasUiInfo();
        showToast(s_secVaultStatus.vaultReady ? "VAULT READY" : "NO SAS ON TECH2.BIN", 1400UL);
        markDirtyAll();
        return;
    }

    if (scr == SCR_BLINKERS_APP && y >= (BLINKERS_TAB_Y - 3) && y < BLINKERS_LIST_TOP_Y) {
        const int hitTab = uiHitTestMatteSegmentedTabs(8, BLINKERS_TAB_Y, ICM_LCD_WIDTH - 16, BLINKERS_TAB_H, 2, x, y);
        if (hitTab >= 0 && static_cast<uint8_t>(hitTab) != s_blinkersTab) {
            s_blinkersTab          = static_cast<uint8_t>(hitTab);
            curFrame().selectedIdx = 0;
            curFrame().scrollPx    = 0.0f;
            g_ui.scrollVel         = 0.0f;
            g_ui.rowsNeedCheck     = true;
            emitUiAudioTick(false);
            markDirtyBody();
        }
        return;
    }

    if (scr == SCR_SPECIAL_PASSTHROUGH) {
        const bool active = (st.ptMode != PT_OFF);
        if (!active && !s_ptSessionView) {
            const int step = ptIdleOptStep();
            const int optH = ptIdleOptH();
            const UsbPassthroughMode opts[3] = { PT_PBUS, PT_IBUS, PT_DUAL };
            for (int i = 0; i < 3; i++) {
                const int by = PT_OPT_Y0 + i * step;
                if (x >= 12 && x <= (ICM_LCD_WIDTH - 12) && y >= by && y <= (by + optH)) {
                    s_ptLastMode    = opts[i];
                    s_ptSessionView = true;
                    sendPassthroughMode(opts[i]);
                    syncTouchModeForCurrentScreen();
                    showToast("PASSTHROUGH STARTED");
                    markDirtyAll();
                    return;
                }
            }
        } else if (y >= PT_CTL_Y && y <= (PT_CTL_Y + PT_CTL_H)) {
            if (x >= PT_STOP_X && x <= (PT_STOP_X + PT_CTL_W)) {
                triggerSelectHighlightFlash(nowMs);
                if (active) {
                    // STOP: halt USB<->CAN forwarding; core 0 flushes SLCAN buffers, clears Flash-Safe
                    // and resumes the normal S3 <-> C6 UART framing (non-blocking UI command).
                    s_ptLastMode = st.ptMode;
                    sendPassthroughMode(PT_OFF);
                    showToast("PASSTHROUGH STOPPED");
                } else {
                    const UsbPassthroughMode m = (s_ptLastMode != PT_OFF) ? s_ptLastMode : PT_PBUS;
                    s_ptLastMode = m;
                    sendPassthroughMode(m);
                    showToast("PASSTHROUGH STARTED");
                }
                syncTouchModeForCurrentScreen();
                markDirtyAll();
            } else if (!active && x >= PT_BUS_X && x <= (PT_BUS_X + PT_CTL_W)) {
                s_ptSessionView = false;   // back to the P-BUS / I-BUS / DUAL picker
                markDirtyAll();
            }
        }
        return;
    }

    if (scr == SCR_HOME) {
        const int homeTopY = effectiveHomeListY();
        if (isHomeGaugesVisible() && y >= HOME_GAUGE_Y && y < homeTopY) {
            const uint8_t card = resolveActiveHomeGaugeId();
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
                markDirtyYRange(HOME_GAUGE_Y, homeTopY);
                showToast("T8 DELTAS RESET");
            }
            return;
        }
        if (y >= homeTopY) {
            const int listMaxX = 8 + (ICM_LCD_WIDTH - SCROLLBAR_W - 14);
            if (x < 8 || x > listMaxX) return;
            const int count  = buildMenuRows(SCR_HOME, st, s_uiTapRows, 8);
            const float relY = static_cast<float>(y - homeTopY) + curFrame().scrollPx;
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
    if (scr == SCR_SETTINGS) {
        const int tile = hubHitTest(x, y);
        if (tile >= 0) {
            curFrame().selectedIdx = tile;
            activateSelectedRow(st);
        }
        return;
    }
    if (scr == SCR_SYS_ACC_START && y >= (ACC_AUTO_RIBBON_Y - 3) && y < ACC_AUTO_LIST_TOP_Y) {
        if (x >= (ACC_UNITS_PILL_X - 6) && x <= (ACC_UNITS_PILL_X + ACC_UNITS_PILL_W + 6)) {
            triggerSelectHighlightFlash(nowMs);
            toggleGlobalTempUnit();
        }
        return;
    }
    if (y < topY || x < 8 || x > listMaxX) {
        return;
    }

    const int count  = buildMenuRows(scr, st, s_uiTapRows, kMaxMenuRows);
    const int rowH   = rowHeightForScreen(scr);
    const float relY = static_cast<float>(y - topY) + curFrame().scrollPx;
    if (count <= 0 || relY < 0.0f || relY >= static_cast<float>(count * rowH)) {
        return; // Ignore taps in empty bottom overscroll footer below last item
    }
    const int hitIdx = static_cast<int>(relY / static_cast<float>(rowH));
    if (hitIdx >= 0 && hitIdx < count) {
        curFrame().selectedIdx = hitIdx;
        ensureSelectionVisible(scr, count);
        if (scr == SCR_TH_MAIN_GAUGES && hitIdx >= 1 && hitIdx <= static_cast<int>(HOME_GAUGE_CARD_COUNT)) {
            int xUp = 0, xDn = 0, xTog = 0;
            mainGaugesRowGeometry(xUp, xDn, xTog);
            const uint8_t slot = static_cast<uint8_t>(hitIdx - 1);
            if (x >= (xUp - 2) && x <= (xUp + 40)) {
                if (slot > 0U) {
                    const uint8_t tmp = g_mainGauges.slotOrder[slot - 1U];
                    g_mainGauges.slotOrder[slot - 1U] = g_mainGauges.slotOrder[slot];
                    g_mainGauges.slotOrder[slot]      = tmp;
                    curFrame().selectedIdx = static_cast<int>(slot); // follow moved slot up
                    ensureSelectionVisible(scr, count);
                    saveMainGaugesNvs();
                    g_ui.rowsNeedCheck = true;
                    markDirtyList(scr);
                }
                return;
            }
            if (x >= (xDn - 2) && x <= (xDn + 40)) {
                if (slot + 1U < HOME_GAUGE_CARD_COUNT) {
                    const uint8_t tmp = g_mainGauges.slotOrder[slot + 1U];
                    g_mainGauges.slotOrder[slot + 1U] = g_mainGauges.slotOrder[slot];
                    g_mainGauges.slotOrder[slot]      = tmp;
                    curFrame().selectedIdx = static_cast<int>(slot + 2U); // follow moved slot down
                    ensureSelectionVisible(scr, count);
                    saveMainGaugesNvs();
                    g_ui.rowsNeedCheck = true;
                    markDirtyList(scr);
                }
                return;
            }
        }
        if (scr == SCR_BLINKERS_APP && s_blinkersTab == 0U && (hitIdx == 0 || hitIdx == 1)) {
            if (g_ui.stepperHoldFired) {
                g_ui.stepperHoldFired = false;
                return;
            }
            int valW = 104, xm = 0, xv = 0, xp = 0;
            blinkersStepperGeometry(hitIdx, valW, xm, xv, xp);
            if (x >= (xm - 3) && x <= (xm + 39)) {
                stepBlinkersComfortRow(hitIdx, -1);
                return;
            }
            if (x >= (xp - 3) && x <= (xp + 39)) {
                stepBlinkersComfortRow(hitIdx, +1);
                return;
            }
        }
        if (scr == SCR_SYS_ACC_START && isAccStartStepperRow(hitIdx)) {
            if (g_ui.stepperHoldFired) {
                g_ui.stepperHoldFired = false;
                return;
            }
            int valW = 80, xm = 0, xv = 0, xp = 0;
            accChoiceStepperGeometry(hitIdx, valW, xm, xv, xp);
            if (x >= (xm - 3) && x <= (xm + 39)) {
                stepAccStartRow(hitIdx, -1);
                return;
            }
            if (x >= (xp - 3) && x <= (xp + 39)) {
                stepAccStartRow(hitIdx, +1);
                return;
            }
        }
        if (scr == SCR_TH_SID) {
            const bool isCustom   = (g_ui.uiSidPage == SID_PAGE_CUSTOM);
            const int  warnLimIdx = isCustom ? 2 : 1;
            if (hitIdx == warnLimIdx) {
                if (g_ui.stepperHoldFired) {
                    g_ui.stepperHoldFired = false;
                    return;
                }
                int xTog = 0, xm = 0, xv = 0, xp = 0;
                sidWarnLimitGeometry(xTog, xm, xv, xp);
                if (x >= (xm - 3) && x <= (xm + 39)) {
                    stepSidSpeedWarnLimit(-1);
                    return;
                }
                if (x >= (xp - 3) && x <= (xp + 39)) {
                    stepSidSpeedWarnLimit(+1);
                    return;
                }
                toggleSidSpeedWarnMaster();
                return;
            }
        }
        if (scr == SCR_TH_SID_CUSTOM) {
            if (g_ui.stepperHoldFired) {
                g_ui.stepperHoldFired = false;
                return;
            }
            if (hitIdx >= 1 && hitIdx <= static_cast<int>(CSID_SLOT_COUNT)) {
                int xm = 0, xv = 0, xp = 0;
                customSidSlotGeometry(xm, xv, xp);
                const uint8_t s = static_cast<uint8_t>(hitIdx - 1);
                CustomSidConfig csid{};
                customSidGetConfig(csid);
                if (x >= (xm - 3) && x <= (xm + 37)) {
                    csid.slots[s] = static_cast<uint8_t>((csid.slots[s] + CSID_TOK_COUNT - 1U) % CSID_TOK_COUNT);
                    customSidSetConfig(csid, true);
                    g_ui.rowsNeedCheck = true;
                    markDirtyBody();
                    return;
                }
                if (x >= (xp - 3) && x <= (xp + 37)) {
                    csid.slots[s] = static_cast<uint8_t>((csid.slots[s] + 1U) % CSID_TOK_COUNT);
                    customSidSetConfig(csid, true);
                    g_ui.rowsNeedCheck = true;
                    markDirtyBody();
                    return;
                }
            } else if (hitIdx == 7 || hitIdx == 8) {
                const int d = stepperDeltaAt(x);
                if (d != 0) {
                    if (hitIdx == 7) {
                        s_csidTagCursor = static_cast<uint8_t>((s_csidTagCursor + ((d > 0) ? 1U : (CSID_TAG_MAX_LEN - 1U))) % CSID_TAG_MAX_LEN);
                    } else {
                        stepCustomSidTagChar((d > 0) ? +1 : -1);
                    }
                    g_ui.rowsNeedCheck = true;
                    markDirtyBody();
                    return;
                }
            }
        }
        if (scr == SCR_GAME_CHEATS && s_activeGameId == GAME_ID_CUBEBOY && hitIdx >= 0 && hitIdx < 8) {
            GameHubPsramWorkspace* ws = ensureGameWs();
            if (ws && ws->gbCheats[hitIdx].code[0] != '\0' && x < 370) {
                gameOpenHexModal(static_cast<uint8_t>(hitIdx));
                return;
            }
        }
        if (s_uiTapRows[hitIdx].kind == ROW_STEPPER) {
            if (g_ui.stepperHoldFired) {
                g_ui.stepperHoldFired = false;
                return;
            }
            const int delta = stepperDeltaAt(x);
            if (delta != 0) uxStepper(scr, hitIdx, delta);
            return;
        }
        if (s_uiTapRows[hitIdx].kind == ROW_INFO && scr != SCR_SYS_HW_STATUS) {
            return;
        }
        activateSelectedRow(st);
    }
}

// =============================================================================
// UX RUNTIME: backlight target, die-temp guard, ERR toast filter, tests, deferred actions
// =============================================================================
EXT_RAM_BSS_ATTR ErrLogEntry s_errFilterEntries[ICM_ERR_RING_CAPACITY];
volatile uint32_t s_uiAliveBeats    = 0U;
volatile uint8_t  s_uiAliveScr      = 0U;
volatile uint8_t  s_uiAliveTargetBl = 230U;
volatile uint8_t  s_uiAliveFlags    = 0U;   // bit0=bootRevealDone, bit1=standbySleeping, bit2=screenBlanked

// THEME > Auto-Dim & Night Panel + SYSTEM > Over-Temp Guard backlight policy (0..255)
uint8_t computeTargetBacklight(const VehicleStateSnapshot& rawSt, bool overTempNow) {
    const uint8_t floorLvl = max<uint8_t>(8U, uxPctToLevel(g_ux.nightFloorPct));
    const uint8_t ceilLvl  = max<uint8_t>(floorLvl, uxPctToLevel(g_ux.dayCeilPct));
    uint8_t t = static_cast<uint8_t>(constrain(static_cast<int>(g_ui.manualBrt), 35, 255));
    if (g_ui.shellApp == UI_SHELL_NONE) {
        if (g_ux.autoDimMode == 1U) {   // I-Bus 0x460 instrument dimmer sync (only when live I-Bus is active)
            if (rawSt.c2LinkOk && rawSt.ibusOk) {
                const bool hlOn = (rawSt.statusBits & ICM_TEL_HEADLIGHTS_ON) != 0U;
                if (hlOn || (rawSt.instBrt > 0U && rawSt.instBrt < 250U)) {
                    t = static_cast<uint8_t>(floorLvl + ((static_cast<uint32_t>(rawSt.instBrt) * (ceilLvl - floorLvl)) / 255UL));
                } else {
                    t = ceilLvl;
                }
            } else {
                t = static_cast<uint8_t>(constrain(static_cast<int>(t), static_cast<int>(floorLvl), static_cast<int>(ceilLvl)));
            }
        } else if (g_ux.autoDimMode == 2U) {   // Manual Fixed inside the floor / ceiling window
            t = static_cast<uint8_t>(constrain(static_cast<int>(t), static_cast<int>(floorLvl), static_cast<int>(ceilLvl)));
        }
        const bool effNight = (rawSt.c2LinkOk && rawSt.ibusOk)
                                  ? (rawSt.nightPanel || ((rawSt.statusBits & ICM_TEL_NIGHT_PANEL) != 0U))
                                  : g_ui.nightPanel;
        if (effNight && !overTempNow) {
            t = static_cast<uint8_t>(max<int>(static_cast<int>(floorLvl), static_cast<int>(t) / 2));
        }
        if (g_ui.nightViewMode != 0U) {
            t = floorLvl;   // Speed Readout / Dim Clock minimal views sit at the night floor
        }
        if (g_ui.reverseViewActive && g_ux.reverseMode == 3U) {
            t = 255U;       // High-Contrast Aux
        }
    }
    if (g_ui.thermalDim && t > 102U) {
        t = 102U;           // Over-Temp Guard: cap at 40 %
    }
    if (overTempNow && t < 180U) {
        t = 180U;
    }
    return (t < 8U) ? 8U : t;
}

void serviceUxRuntime(const VehicleStateSnapshot& rawSt, uint32_t nowMs) {
    // 1. ESP32-S3 die temperature + Over-Temp Guard (hysteresis 4 C dim / 2 C sleep)
    if (g_ui.lastDieTempMs == 0U || (nowMs - g_ui.lastDieTempMs) >= 1000UL) {
        g_ui.lastDieTempMs = nowMs | 1UL;
        const float t = temperatureRead();
        if (!isnan(t) && t > -40.0f && t < 150.0f) {
            g_ui.dieTempC = (g_ui.dieTempC == 0.0f) ? t : (g_ui.dieTempC * 0.7f + t * 0.3f);
        }
        const float thr     = static_cast<float>(uxThresholdC());
        const bool prevDim   = g_ui.thermalDim;
        const bool prevSleep = g_ui.thermalSleep;
        if (g_ux.otMode == 0U || g_ui.shellApp != UI_SHELL_NONE) {
            g_ui.thermalDim   = false;
            g_ui.thermalSleep = false;
        } else {
            if (!g_ui.thermalDim && g_ui.dieTempC >= thr)               g_ui.thermalDim = true;
            else if (g_ui.thermalDim && g_ui.dieTempC < (thr - 4.0f))   g_ui.thermalDim = false;
            if (g_ux.otMode == 2U) {
                if (!g_ui.thermalSleep && g_ui.dieTempC >= (thr + 6.0f))    g_ui.thermalSleep = true;
                else if (g_ui.thermalSleep && g_ui.dieTempC < (thr - 2.0f)) g_ui.thermalSleep = false;
            } else {
                g_ui.thermalSleep = false;
            }
        }
        if (g_ui.thermalDim && !prevDim && (g_ux.errSrcMask & UX_ERR_SRC_THERMAL) != 0U) {
            icm2_notify_error(ERR_SRC_DEBUG, 0x0DE7U, "S3 DIE TEMP HIGH", true);
        }
        if (g_ui.thermalDim != prevDim || g_ui.thermalSleep != prevSleep) {
            g_ui.rowsNeedCheck = true;
        }
    }

    // 2. SYSTEM > ERR Toast Alerts: filter (All / Critical / Muted), source mask, duration
    {
        ErrUiState es{};
        getErrorUiState(nowMs, es);
        if (es.toastActive) {
            if (es.toastSeq != g_ui.errSeenSeq) {
                g_ui.errSeenSeq   = es.toastSeq;
                g_ui.errShownAtMs = nowMs;
                size_t cnt = 0U;
                copyErrorLogSnapshot(s_errFilterEntries, ICM_ERR_RING_CAPACITY, cnt);
                const ErrLogEntry* newest = nullptr;
                for (size_t i = 0U; i < cnt; i++) {
                    if (!newest || s_errFilterEntries[i].tsMs >= newest->tsMs) newest = &s_errFilterEntries[i];
                }
                bool suppress = (g_ux.errFilter == 2U);
                if (newest) {
                    if (g_ux.errFilter == 1U && newest->severity == 0U) suppress = true;   // Critical Only
                    const uint8_t bit = (newest->src == ERR_SRC_SD_WRITE) ? UX_ERR_SRC_STORAGE
                                      : (newest->src == ERR_SRC_DEBUG)    ? UX_ERR_SRC_THERMAL
                                                                          : UX_ERR_SRC_CAN;
                    if ((g_ux.errSrcMask & bit) == 0U) suppress = true;
                }
                if (suppress) {
                    dismissActiveErrorToast(nowMs);   // stays in the ERR log, never toasts
                    markDirtySidDock();
                }
            } else if ((nowMs - g_ui.errShownAtMs) >= uxErrDurationMs()) {
                dismissActiveErrorToast(nowMs);
                markDirtySidDock();
            }
        }
    }

    // 3. THEME > Gauge Test: auto-cancel every test as soon as the vehicle moves
    if (rawSt.speedKph10 > 0U) {
        if (isGaugeTestMode()) {
            (void)toggleGaugeTestMode();
            g_ui.gaugeSingleSweep = false;
            showToast("TEST CANCELLED: MOVING", 1800UL);
        }
        if (g_ui.lcdTestStep != 0U) {
            g_ui.lcdTestStep = 0U;
            markDirtyAll();
        }
        if (g_ui.sidTestUntilMs != 0U) {
            g_ui.sidTestUntilMs = 0U;
            sendSidAction(SID_ACT_SET_PAGE, g_ui.uiSidPage);
        }
    }
    if (g_ui.lcdTestStep != 0U && static_cast<int32_t>(nowMs - g_ui.lcdTestNextMs) >= 0) {
        advanceLcdTest();
    }
    if (g_ui.sidTestUntilMs != 0U) {
        g_ui.sidBtnFlashUntilMs = nowMs + 1000UL;   // keep the snapshot from overriding the user page
        if (static_cast<int32_t>(nowMs - g_ui.sidTestUntilMs) >= 0) {
            g_ui.sidTestUntilMs = 0U;
            sendSidAction(SID_ACT_SET_PAGE, g_ui.uiSidPage);
            g_ui.rowsNeedCheck = true;
            showToast("SID TEST DONE");
        } else if (static_cast<int32_t>(nowMs - g_ui.sidTestNextMs) >= 0) {
            g_ui.sidTestNextMs = nowMs + 650UL;
            sendSidAction(SID_ACT_SET_PAGE, static_cast<uint8_t>(g_ui.sidTestPage % SID_PAGE_STD_COUNT));
            g_ui.sidTestPage++;
        }
    }

    // 4. THEME > SID Speed Warn: Visual + Chime (rising edge, then every 10 s while above)
    const bool over = (g_ui.shellApp == UI_SHELL_NONE) && (g_ux.sidWarnMode == 2U) &&
                      (rawSt.speedMph > static_cast<float>(uxSpeedLimitMph()));
    if (over && (!g_ui.prevOverLimit || (nowMs - g_ui.lastChimeMs) >= 10000UL)) {
        emitUiAudioTick(true);
        g_ui.lastChimeMs = nowMs;
    }
    g_ui.prevOverLimit = over;

    // 5. SYSTEM > Hardware & Bus Status: live ICM_MSG_BUS_DIAG poll while visible
    if (curFrame().screen == SCR_SYS_HW_STATUS && (nowMs - g_ui.lastBusDiagReqMs) >= 1000UL) {
        g_ui.lastBusDiagReqMs = nowMs;
        icmS3RequestBusDiagPoll();
    }

    // 6. Tactile hold-to-repeat steppers (380 ms initial hold -> 125 ms repeat cadence)
    if (g_ui.stepperHolding) {
        const ScreenId curS = curFrame().screen;
        if (curS != g_ui.stepperHoldScr || g_ui.touchDragging) {
            g_ui.stepperHolding    = false;
            g_ui.stepperHoldNextMs = 0U;
        } else if (g_ui.stepperHoldNextMs != 0U && static_cast<int32_t>(nowMs - g_ui.stepperHoldNextMs) >= 0) {
            g_ui.stepperHoldFired  = true;
            g_ui.stepperHoldNextMs = nowMs + 125UL;
            const int rIdx = static_cast<int>(g_ui.stepperHoldRow);
            const int dir  = (g_ui.stepperHoldDir >= 0) ? +1 : -1;
            if (curS == SCR_TH_SID) {
                stepSidSpeedWarnLimit(dir);
            } else if (curS == SCR_TH_AUTODIM) {
                uxStepper(SCR_TH_AUTODIM, rIdx, dir * 5);
            } else if (curS == SCR_TH_SID_CUSTOM) {
                if (rIdx >= 1 && rIdx <= static_cast<int>(CSID_SLOT_COUNT)) {
                    CustomSidConfig csid{};
                    customSidGetConfig(csid);
                    const uint8_t s = static_cast<uint8_t>(rIdx - 1);
                    csid.slots[s] = static_cast<uint8_t>((csid.slots[s] + ((dir > 0) ? 1U : (CSID_TOK_COUNT - 1U))) % CSID_TOK_COUNT);
                    customSidSetConfig(csid, true);
                } else if (rIdx == 7) {
                    s_csidTagCursor = static_cast<uint8_t>((s_csidTagCursor + ((dir > 0) ? 1U : (CSID_TAG_MAX_LEN - 1U))) % CSID_TAG_MAX_LEN);
                } else if (rIdx == 8) {
                    stepCustomSidTagChar(dir);
                }
                g_ui.rowsNeedCheck = true;
                markDirtyBody();
            } else if (curS == SCR_SYS_ACC_START && isAccStartStepperRow(rIdx)) {
                stepAccStartRow(rIdx, dir);
            } else if (curS == SCR_SYS_OVERTEMP && isOverTempStepperRow(rIdx)) {
                stepEngineAlertRow(rIdx, dir);
            } else if (curS == SCR_BLINKERS_APP && s_blinkersTab == 0U && (rIdx == 0 || rIdx == 1)) {
                stepBlinkersComfortRow(rIdx, dir);
            }
            emitUiAudioTick(false);
        }
    }
}

// Runs once the confirmation dialog is gone and a clean frame is in GRAM.
void executePendingAction(uint8_t targetBl) {
    const UiPendingAction act = g_ui.pendingAction;
    g_ui.pendingAction    = UI_ACT_NONE;
    g_ui.pendingFrameDone = false;
    icmHandoffPrepareVisual(g_ux.transStyle, (targetBl != 0U) ? targetBl : g_ui.manualBrt, g_ui.pal.primary);
    if (act != UI_ACT_NONE && act != UI_ACT_EXIT_SHELL && g_ui.shellApp == UI_SHELL_NONE) {
        icmHandoffPrepareReturnMenu(static_cast<uint16_t>(curFrame().screen),
                                    static_cast<int16_t>(lroundf(curFrame().scrollPx)),
                                    static_cast<int16_t>(curFrame().selectedIdx));
    }
    switch (act) {
        case UI_ACT_LAUNCH_SAAB_DIAG:    icmLaunchStandalone(ICM_BOOT_SAAB_DIAG); break;
        case UI_ACT_LAUNCH_MARRIAGE:     icmLaunchStandalone(ICM_BOOT_MARRIAGE); break;
        case UI_ACT_LAUNCH_KEYS:         icmLaunchStandalone(ICM_BOOT_KEYS); break;
        case UI_ACT_LAUNCH_FLASHER:      icmLaunchStandalone(ICM_BOOT_FLASHER); break;
        case UI_ACT_LAUNCH_WIS:          icmLaunchStandalone(ICM_BOOT_WIS); break;
        case UI_ACT_LAUNCH_WIS_TRACE:    icmLaunchStandalone(ICM_BOOT_WIS, s_wisJumpModel, s_wisJumpYear, s_wisTraceDoc); break;
        case UI_ACT_LAUNCH_GAME_LARA:    icmLaunchStandalone(ICM_BOOT_GAME_OPENLARA); break;
        case UI_ACT_LAUNCH_GAME_DOOM:    icmLaunchStandalone(ICM_BOOT_GAME_DOOM); break;
        case UI_ACT_LAUNCH_GAME_CUBEBOY: icmLaunchStandalone(ICM_BOOT_GAME_CUBEBOY); break;
        case UI_ACT_LAUNCH_LED_ENABLE:          icmLaunchStandalone(ICM_BOOT_LED_ENABLE); break;
        case UI_ACT_LAUNCH_TCM_MOD:      icmLaunchStandalone(ICM_BOOT_TCM_MOD); break;
        case UI_ACT_S3_USB_DL:           s3FwEnterUsbDownloadMode(g_ui.pal); break;   // never returns
        case UI_ACT_S3_SD_UPDATE:        s3FwRunSdUpdate(g_ui.pal); break;            // never returns
        case UI_ACT_LAUNCH_TECH2: {
            // Silent launch: transition -> GRAM 0x0000 -> PWM 0, then flush SD in darkness and reboot
            icmSilentBlackoutForReboot();
            UiOutboundCmd flushCmd{};
            flushCmd.type = UI_CMD_LOG_FLUSH;
            pushUiCommand(flushCmd);
            vTaskDelay(pdMS_TO_TICKS(600));
            requestTech2Reboot();
            break;
        }
        case UI_ACT_EXIT_SHELL:
            if (s_shellExitHandler) {
                s_shellExitHandler();   // app cleanup + Flash-Safe release + live 0x060 -> exit (no return)
            }
            icmExitStandaloneToIcm67();
            break;
        default:
            break;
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
    ensureVlwFontsLoaded();

    g_ui.depth    = 1U;
    g_ui.stack[0] = { SCR_HOME, 0, 0.0f };
    loadThemeNvs(g_ui.savedTheme);
    loadTouchThemeNvs(g_ui.navSwipeMode, g_ui.navTouchColorIdx);
    g_ui.liveTheme = g_ui.savedTheme;
    computeThemePalette(g_ui.liveTheme, g_ui.pal);
    g_ui.themeSeq++;

    const bool cfgOk = loadAllSettingsNvs();
    g_ui.manualBrt = static_cast<uint8_t>(constrain(static_cast<int>(g_ui.manualBrt), 35, 255));
    // Diagnostic-safe PASSIVE boot default: Icm2Emulator ALWAYS starts in PASSIVE (zero ICM2 identity or VNMF TX).
    g_ui.debugMode  = ICM_DBG_ON_PASSIVE;
    g_ui.busTxFlags = 0x00U;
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
    // THEME / SYSTEM UX settings (icm2_ux) + keep the legacy flags coherent with them
    loadUxSettingsNvs();
    loadEngineAlertsNvs();
    loadGameConfigNvs();
    loadMainGaugesNvs();
    customSidLoadNvs();
    accAutoLoadNvs();
    (void)resolveActiveHomeGaugeId();
    uxApplyToLegacy();
    // Cold-boot PASSIVE default: keep periodic ICM2 identity muted while honoring NVS-persisted
    // passive ESP / Traction button (default ON) and Blinkers master switches immediately at boot!
    g_ui.debugMode  = ICM_DBG_ON_PASSIVE;
    g_ui.busTxFlags = composeBusTxFlagsForMode(0x00U);
    g_ui.sidSpeedWarnMph = uxSpeedLimitMph();
    icmSaveTransitionStyleNvs(g_ux.transStyle);
    icmSaveTransitionAccentNvs(g_ui.pal.primary);
    g_displayHw.configureRevealVisual(g_ux.transStyle, g_ui.manualBrt, g_ui.pal.primary);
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

    const uint32_t bootNow  = (millis() != 0U) ? millis() : 1U;
    g_ui.lastUserActivityMs = bootNow;
    g_ui.standbyWakeUntilMs = (bootNow + ICM_STANDBY_WAKE_MS) | 1UL;
    g_ui.freeIntHeapBytes   = static_cast<uint32_t>(heap_caps_get_free_size(MALLOC_CAP_INTERNAL));
    g_ui.rowsNeedCheck      = true;
    g_ui.bootRevealDone     = false;   // PWM held at 0 until the first full frame is ready for Transition-ON
    if (g_ui.bootAsleep) {
        g_ui.standbySleeping    = true;
        g_ui.standbyWakeUntilMs = 0U;
        g_ui.lastUserActivityMs = 0U;
        g_ui.prevCarAwake       = false;
    }
    markDirtyAll();
    setTouchScreenBlanked(false);
    syncTouchModeForCurrentScreen();
    syncUiBusMode(s_uiSnap, millis(), false, false, true);
}

void icm2UiSetBootAsleep(bool asleep) {
    g_ui.bootAsleep = asleep;
}

void icm2UiRestoreReturnMenu(uint16_t screenRaw, int16_t scrollPx, int16_t selIdx) {
    if (g_ui.bootAsleep || g_ui.shellApp != UI_SHELL_NONE) {
        return;
    }
    // Validate ScreenId enum bounds and reject standalone-shell-only screens
    if (screenRaw > static_cast<uint16_t>(SCR_TCM_MOD_MAIN)) {
        g_ui.depth    = 1U;
        g_ui.stack[0] = { SCR_HOME, 0, 0.0f };
        syncTouchModeForCurrentScreen();
        markDirtyAll();
        return;
    }
    const ScreenId target = static_cast<ScreenId>(screenRaw);
    const bool isShellOnly =
        (target >= SCR_FLASHER_BROWSER && target <= SCR_FLASHER_SETTINGS) ||
        (target >= SCR_SAAB_DIAG_HOME  && target <= SCR_TCM_MOD_MAIN);
    if (isShellOnly) {
        g_ui.depth    = 1U;
        g_ui.stack[0] = { SCR_HOME, 0, 0.0f };
        syncTouchModeForCurrentScreen();
        markDirtyAll();
        return;
    }

    // Reconstruct clean parent navigation stack so < BACK traverses naturally back to SCR_HOME
    g_ui.depth = 0U;
    constexpr uint8_t kMaxUiStack = static_cast<uint8_t>(sizeof(g_ui.stack) / sizeof(g_ui.stack[0]));
    auto pushBranch = [&](ScreenId s, int sel, float sc) {
        if (g_ui.depth < kMaxUiStack) {
            g_ui.stack[g_ui.depth++] = { s, sel, sc };
        }
    };

    if (target == SCR_HOME) {
        pushBranch(SCR_HOME, static_cast<int>(selIdx), static_cast<float>(scrollPx));
    } else if (target == SCR_SETTINGS) {
        pushBranch(SCR_HOME, 4, 0.0f);
        pushBranch(SCR_SETTINGS, static_cast<int>(selIdx), static_cast<float>(scrollPx));
    } else if (target == SCR_CAT_APPS) {
        pushBranch(SCR_HOME, 4, 0.0f);
        pushBranch(SCR_SETTINGS, 0, 0.0f);
        pushBranch(SCR_CAT_APPS, static_cast<int>(selIdx), static_cast<float>(scrollPx));
    } else if (target == SCR_CAT_GAMES) {
        pushBranch(SCR_HOME, 4, 0.0f);
        pushBranch(SCR_SETTINGS, 1, 0.0f);
        pushBranch(SCR_CAT_GAMES, static_cast<int>(selIdx), static_cast<float>(scrollPx));
    } else if (target == SCR_CAT_THEME) {
        pushBranch(SCR_HOME, 4, 0.0f);
        pushBranch(SCR_SETTINGS, 2, 0.0f);
        pushBranch(SCR_CAT_THEME, static_cast<int>(selIdx), static_cast<float>(scrollPx));
    } else if (target == SCR_CAT_SYSTEM) {
        pushBranch(SCR_HOME, 4, 0.0f);
        pushBranch(SCR_SETTINGS, 3, 0.0f);
        pushBranch(SCR_CAT_SYSTEM, static_cast<int>(selIdx), static_cast<float>(scrollPx));
    } else if (target == SCR_QSCAN_DTC) {
        pushBranch(SCR_HOME, 4, 0.0f);
        pushBranch(SCR_SETTINGS, 0, 0.0f);
        pushBranch(SCR_CAT_APPS, findAppsMenuRowIndex(APP_ROW_QSCAN_DTC), 0.0f);
        pushBranch(SCR_QSCAN_DTC, static_cast<int>(selIdx), static_cast<float>(scrollPx));
    } else if (target == SCR_BLINKERS_APP) {
        pushBranch(SCR_HOME, 4, 0.0f);
        pushBranch(SCR_SETTINGS, 0, 0.0f);
        pushBranch(SCR_CAT_APPS, findAppsMenuRowIndex(APP_ROW_BLINKERS), 0.0f);
        pushBranch(SCR_BLINKERS_APP, static_cast<int>(selIdx), static_cast<float>(scrollPx));
    } else if (target == SCR_SYS_ACC_START) {
        pushBranch(SCR_HOME, 4, 0.0f);
        pushBranch(SCR_SETTINGS, 0, 0.0f);
        pushBranch(SCR_CAT_APPS, findAppsMenuRowIndex(APP_ROW_ACC_START), 0.0f);
        pushBranch(SCR_SYS_ACC_START, static_cast<int>(selIdx), static_cast<float>(scrollPx));
    } else if (target == SCR_GAME_DETAIL || target == SCR_GAME_ROM_PICK ||
               target == SCR_GAME_SAVES  || target == SCR_GAME_CHEATS) {
        onEnterHubSubScreen(SCR_GAME_DETAIL);
        if (target != SCR_GAME_DETAIL) onEnterHubSubScreen(target);
        pushBranch(SCR_HOME, 4, 0.0f);
        pushBranch(SCR_SETTINGS, 1, 0.0f);
        pushBranch(SCR_CAT_GAMES, static_cast<int>(s_activeGameId), 0.0f);
        if (target == SCR_GAME_DETAIL) {
            pushBranch(SCR_GAME_DETAIL, static_cast<int>(selIdx), static_cast<float>(scrollPx));
        } else {
            pushBranch(SCR_GAME_DETAIL, 0, 0.0f);
            pushBranch(target, static_cast<int>(selIdx), static_cast<float>(scrollPx));
        }
    } else if (target == SCR_DASH_CTRL || target == SCR_TRIP || target == SCR_SYS_INFO ||
               target == SCR_VEHICLE || target == SCR_SYS_VEHICLE) {
        const int homeIdx = (target == SCR_DASH_CTRL) ? 0
                          : (target == SCR_TRIP)      ? 1
                          : (target == SCR_SYS_INFO)  ? 2
                          : (target == SCR_VEHICLE)   ? 3 : 5;
        pushBranch(SCR_HOME, homeIdx, 0.0f);
        pushBranch(target, static_cast<int>(selIdx), static_cast<float>(scrollPx));
    } else {
        pushBranch(SCR_HOME, 4, 0.0f);
        pushBranch(SCR_SETTINGS, 0, 0.0f);
        pushBranch(target, static_cast<int>(selIdx), static_cast<float>(scrollPx));
    }

    // Clamp restored selection and scroll safely against the target screen's row count
    if (isMenuScreen(target)) {
        VehicleStateSnapshot snap{};
        readSnapshot(snap);
        const int maxR = (target == SCR_HOME) ? 8 : kMaxMenuRows;
        const int cnt  = buildMenuRows(target, snap, s_tempRows, maxR);
        if (cnt > 0) {
            curFrame().selectedIdx = constrain(curFrame().selectedIdx, 0, cnt - 1);
        } else {
            curFrame().selectedIdx = 0;
        }
        if (curFrame().scrollPx < 0.0f) curFrame().scrollPx = 0.0f;
        clampScroll(target, cnt);
    } else {
        if (curFrame().selectedIdx < 0) curFrame().selectedIdx = 0;
        if (curFrame().scrollPx < 0.0f) curFrame().scrollPx = 0.0f;
    }

    g_ui.scrollVel            = 0.0f;
    g_ui.menuAutoCenterActive = false;
    g_ui.menuScrollTarget     = curFrame().scrollPx;
    g_ui.shortListDragPx      = 0.0f;
    g_ui.rowsNeedCheck        = true;
    g_ui.forceFullRefresh     = true;
    syncTouchModeForCurrentScreen();
    markDirtyAll();
}

void icm2UiSetShellExitHandler(void (*handler)()) {
    s_shellExitHandler = handler;
}

const lgfx::IFont* icm2UiFont24() {
    ensureVlwFontsLoaded();
    return &g_font24;
}

const lgfx::IFont* icm2UiFont30() {
    ensureVlwFontsLoaded();
    return &g_font30;
}

const UiThemePalette& icm2UiActivePalette() {
    if (g_ui.pal.primary == 0U) {
        UiThemeConfig cfg{};
        loadThemeNvs(cfg);
        computeThemePalette(cfg, g_ui.pal);
    }
    return g_ui.pal;
}

void icm2UiMarkAllDirty() {
    g_ui.forceFullRefresh = true;
    markDirtyAll();
}

// Standalone SD FLASHER / SAAB DIAG shell: shared ICM67 chrome without any dashboard duties.
void initIcm2UiShell(uint8_t shellApp) {
    if (s_uiDtcEntries == s_uiDtcFallback) {
        void* p = heap_caps_calloc(MAX_DTC_ENTRIES, sizeof(DtcEntry), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        if (!p) p = heap_caps_calloc(MAX_DTC_ENTRIES, sizeof(DtcEntry), MALLOC_CAP_8BIT);
        if (p) {
            s_uiDtcEntries = static_cast<DtcEntry*>(p);
            s_uiDtcCap     = MAX_DTC_ENTRIES;
        }
    }
    ensureVlwFontsLoaded();

    loadThemeNvs(g_ui.savedTheme);
    loadTouchThemeNvs(g_ui.navSwipeMode, g_ui.navTouchColorIdx);
    g_ui.liveTheme = g_ui.savedTheme;
    computeThemePalette(g_ui.liveTheme, g_ui.pal);
    g_ui.themeSeq++;
    (void)loadAllSettingsNvs();   // brightness / units / clock (read-only here)
    g_ui.manualBrt = static_cast<uint8_t>(constrain(static_cast<int>(g_ui.manualBrt), 35, 255));
    loadUxSettingsNvs();
    loadEngineAlertsNvs();
    loadGameConfigNvs();
    loadMainGaugesNvs();
    g_displayHw.configureRevealVisual(g_ux.transStyle, g_ui.manualBrt, g_ui.pal.primary);
    g_ui.debugMode  = ICM_DBG_ON_PASSIVE;
    g_ui.busTxFlags = 0x00U;

    g_ui.shellApp = (shellApp == ICM2_SHELL_FLASHER) ? UI_SHELL_FLASHER
                  : ((shellApp == ICM2_SHELL_TCM_MOD) ? UI_SHELL_TCM_MOD : UI_SHELL_SAAB_DIAG);
    g_ui.depth    = 1U;
    if (g_ui.shellApp == UI_SHELL_FLASHER) {
        g_ui.stack[0] = { SCR_FLASHER_BROWSER, 0, 0.0f };
        fuiDoScan();
    } else if (g_ui.shellApp == UI_SHELL_TCM_MOD) {
        g_ui.stack[0] = { SCR_TCM_MOD_MAIN, 0, 0.0f };
        VehicleStateSnapshot snap{};
        readSnapshot(snap);
        tcmModUiStartRoot(snap);
    } else {
        g_ui.stack[0] = { SCR_SAAB_DIAG_HOME, 0, 0.0f };
        VehicleStateSnapshot snap{};
        readSnapshot(snap);
        (void)saabDiagUiStartRoot(snap);
    }
    const uint32_t bootNow  = (millis() != 0U) ? millis() : 1U;
    g_ui.lastUserActivityMs = bootNow;
    g_ui.uiWakeGraceUntilMs = (bootNow + 300UL) | 1UL;   // 300 ms startup touch bounce guard
    g_ui.standbySleeping    = false;
    g_ui.bootRevealDone     = false;
    g_ui.rowsNeedCheck      = true;
    markDirtyAll();
    setTouchScreenBlanked(false);
    armTouchWakeSwallow();                               // swallow any finger still held across reboot
    syncTouchModeForCurrentScreen();
}

void icm2UiGetAliveDiag(Icm2UiAliveDiag& out) {
    const uint8_t flg   = s_uiAliveFlags;
    out.beats           = s_uiAliveBeats;
    out.screen          = s_uiAliveScr;
    out.targetBl        = s_uiAliveTargetBl;
    out.liveBl          = g_displayHw.liveBacklightLevel();
    out.bootRevealDone  = (flg & 0x01U) != 0U;
    out.standbySleeping = (flg & 0x02U) != 0U;
    out.screenBlanked   = (flg & 0x04U) != 0U;
    out.panelSleeping   = g_displayHw.isPanelSleeping();
    out.spriteReady     = g_displayHw.spriteReady();
    out.revealPending   = g_displayHw.isRevealPending();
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
                    if (g_ui.gaugeSingleSweep) {
                        // THEME > Gauge Test > SINGLE SWEEP: exactly one full sweep cycle, then stop
                        g_ui.gaugeSingleSweep = false;
                        if (isGaugeTestMode()) (void)toggleGaugeTestMode();
                        g_ui.rowsNeedCheck = true;
                    }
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
        } else if (saabDiagBusSessionActive()) {
            minRenderPeriodUs = 50000ULL;
            targetFps         = 20U;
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

        // Ignition / 0x060 standby & bench idle backlight sleep state machine (never inside a standalone shell app)
        const bool carAwake = testMode || (g_ui.shellApp != UI_SHELL_NONE) ||
                              (rawSt.powerMode != ICM_PWR_SLEEP_OFF) || (rawSt.ign060Word != 0U);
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
                const bool pureBenchNoBus    = !g_ui.seenCarAwake && !rawSt.ibusOk && !rawSt.pbusOk &&
                                               (icmS3BusLinkState(ICM_BUS_IBUS) <= ICM_LINK_ST_NO_BUS) &&
                                               (icmS3BusLinkState(ICM_BUS_PBUS) <= ICM_LINK_ST_NO_BUS);
                if (!pureBenchNoBus && ((rawSt.powerFlags & ICM_PWR_FLG_SID_SLEEPING) != 0U || rawSt.sysSleeping)) {
                    g_ui.standbySleeping = true;
                    if (recentUserWake && g_ui.standbyWakeUntilMs == 0U) {
                        g_ui.standbyWakeUntilMs = (g_ui.lastUserActivityMs + ICM_STANDBY_WAKE_MS) | 1UL;
                    }
                } else {
                    const uint32_t noCarTimeoutMs = (rawSt.ibusOk || pureBenchNoBus) ? ICM_IDLE_SLEEP_MS : ICM_STANDBY_WAKE_MS;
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
            if (st.sidPage < SID_PAGE_TOTAL && st.sidPage != g_ui.uiSidPage) {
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
        if (g_ui.shellApp == UI_SHELL_NONE && rawSt.c2LinkOk && (!g_ui.prevC2LinkOk || !g_ui.pushedBootPrefsC2 || rawSt.c2BootSeq != g_ui.lastSyncedC2BootSeq)) {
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
        if (g_ui.shellApp == UI_SHELL_NONE && rawSt.c1LinkOk && (!g_ui.prevC1LinkOk || !g_ui.pushedBootPrefsC1 || rawSt.c1BootSeq != g_ui.lastSyncedC1BootSeq)) {
            g_ui.pushedBootPrefsC1   = true;
            g_ui.lastSyncedC1BootSeq = rawSt.c1BootSeq;
            sendSidAction(SID_ACT_SET_PAGE, g_ui.uiSidPage);
            sendSidAction(SID_ACT_SET_SPEED_WARN, g_ui.sidSpeedWarnMph);
            sendSidSpeedWarnEnable(g_ui.sidSpeedWarnEnabled);
            sendSidAction(SID_ACT_SYNC_PREFS);
            sendSpecialCfg();
        }
        if (g_ui.shellApp == UI_SHELL_NONE &&
            ((rawSt.c2LinkOk && !g_ui.prevC2LinkOk) ||
             (rawSt.c1LinkOk && !g_ui.prevC1LinkOk) ||
             (!g_ui.pushedBootSpecial && (rawSt.c2LinkOk || rawSt.c1LinkOk)))) {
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

        // PUSH START auto-display + hard S3-side safety interlocks (supported in all normal Bus Modes incl. PASSIVE)
        const bool pushEnabled  = (g_ui.shellApp == UI_SHELL_NONE) &&
                                  ((g_ui.specialFlags & ICM_SPEC_PUSH_START) != 0U);
        const bool flashSafe    = pushStartBusSessionBusy(curFrame().screen, rawSt);
        const bool keyOn        = pushStartKeyOn(rawSt);
        const bool hbFresh      = (rawSt.c2LastRxMs != 0U && icm_elapsed_ms(nowMs, rawSt.c2LastRxMs) <= 1800UL) &&
                                  (rawSt.c1LastRxMs != 0U && icm_elapsed_ms(nowMs, rawSt.c1LastRxMs) <= 1800UL);
        const bool crankLinksOk = rawSt.c2LinkOk && rawSt.c1LinkOk && rawSt.ibusOk && rawSt.pbusOk && hbFresh &&
                                  ((rawSt.crankStatus & ICM_CRANK_ST_SEEN_110) != 0U);
        const bool parkedOk     = pushStartStationary500ms(rawSt, nowMs) && pushStartGearParked(rawSt);
        if (!keyOn) {
            g_ui.launchDismissedKeyCycle = false;
        }
        if (g_ui.launchHolding) {
            if (!pushEnabled || flashSafe || !keyOn || !crankLinksOk || !parkedOk || g_ui.screenBlanked) {
                stopLaunchCrank(nowMs, false);
            } else if (rawSt.rpm >= PUSH_START_RPM_CUTOFF) {
                stopLaunchCrank(nowMs, true);
                showToast("STARTED >=650 RPM");
            } else if ((nowMs - g_ui.launchHoldStartMs) >= PUSH_START_MAX_CRANK_MS) {
                stopLaunchCrank(nowMs, true);
                showToast("5.0S CRANK LIMIT");
            } else if ((nowMs - g_ui.launchLastCmdMs) >= PUSH_START_CMD_PERIOD_MS) {
                g_ui.launchLastCmdMs = nowMs;
                sendCrankCmd(ICM_CRANK_HOLD);
            }
        }

        const bool hideByRpm = (rawSt.rpm >= PUSH_START_RPM_CUTOFF) || (!g_ui.launchHolding && rawSt.rpm > 0U);
        const bool wantLaunchOverlay = pushEnabled && !flashSafe && keyOn && crankLinksOk && parkedOk &&
                                       !hideByRpm && !g_ui.launchDismissedKeyCycle;
        if (wantLaunchOverlay != g_ui.launchOverlayActive) {
            if (!wantLaunchOverlay) {
                stopLaunchCrank(nowMs, false);
            }
            g_ui.launchOverlayActive = wantLaunchOverlay;
            syncTouchModeForCurrentScreen();
        }

        // Keep C6_2 / vehicle state synced to S3 NVS-persisted settings whenever ICM2 I-Bus TX is active
        if (g_ui.shellApp == UI_SHELL_NONE && rawSt.c2LinkOk &&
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

        // Engine, Oil & Thermal Warnings + smart re-arm hysteresis + immediate wake override
        serviceVehicleAlerts(rawSt, nowMs, testMode);
        const bool overTempNow = vehicleAlertModalActive();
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
                (g_ux.nightPanelScr != 0U)) {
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
                g_ui.standbySleeping    = false;
                g_ui.tempWakeUntilMs    = (nowMs + ICM_SCREEN_WAKE_MS) | 1UL;
                g_ui.standbyWakeUntilMs = (nowMs + ICM_STANDBY_WAKE_MS) | 1UL;
                g_ui.screenBlanked      = false;
                setTouchScreenBlanked(false);
                armTouchWakeSwallow();
                sendSidAction(SID_ACT_WAKE);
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
                (g_ux.nightPanelScr != 0U)) {
                g_ui.tempWakeUntilMs = (nowMs + ICM_SCREEN_WAKE_MS) | 1UL;
            }

            if (isTouchWakeLockoutActive() ||
                (g_ui.uiWakeGraceUntilMs != 0U &&
                 static_cast<int32_t>(nowMs - g_ui.uiWakeGraceUntilMs) < 0)) {
                continue;
            }

            // A confirmed launch / exit is in flight: ignore all input until the reboot
            if (g_ui.pendingAction != UI_ACT_NONE) {
                continue;
            }

            // Global Engine, Oil & Thermal Alert Modal owns touch/button input until [ ACKNOWLEDGE ]
            if (vehicleAlertModalActive()) {
                const bool inAck = hitVehicleAlertAckBtn(ev.x, ev.y);
                switch (ev.type) {
                    case NAV_ENTER:
                    case NAV_OPT_CLEAR:
                    case NAV_OPT_CLEAR_HOLD_3S:
                        acknowledgeVehicleAlert();
                        break;
                    case NAV_TOUCH_DOWN:
                        s_alertRt.ackBtnPressed = inAck;
                        markDirtyYRange(VALERT_ACK_Y - 2, VALERT_ACK_Y + VALERT_ACK_H + 2);
                        break;
                    case NAV_TOUCH_MOVE:
                        if (s_alertRt.ackBtnPressed != inAck) {
                            s_alertRt.ackBtnPressed = inAck;
                            markDirtyYRange(VALERT_ACK_Y - 2, VALERT_ACK_Y + VALERT_ACK_H + 2);
                        }
                        break;
                    case NAV_TOUCH_UP:
                        if (s_alertRt.ackBtnPressed) {
                            s_alertRt.ackBtnPressed = false;
                            markDirtyYRange(VALERT_ACK_Y - 2, VALERT_ACK_Y + VALERT_ACK_H + 2);
                        }
                        break;
                    case NAV_TAP:
                        s_alertRt.ackBtnPressed = false;
                        if (inAck) acknowledgeVehicleAlert();
                        break;
                    default:
                        break;
                }
                continue;
            }

            // CubeBoy GameShark Touch Hex Keypad Modal owns input while open
            if (gameHexModalOpen()) {
                if (ev.type == NAV_BACK || ev.type == NAV_BACK_LONG) {
                    gameCloseHexModal();
                } else if (ev.type == NAV_TAP) {
                    handleGameHexKeypadTap(ev.x, ev.y);
                }
                continue;
            }

            // Unified "Are you sure you want to launch / exit?" modal owns every nav event
            if (g_ui.confirmKind != UI_CONFIRM_NONE) {
                const UiConfirmHit hit = confirmHitTest(ev.x, ev.y);
                const bool inCancel = (hit == UI_CHIT_CANCEL);
                const bool inOk     = (hit == UI_CHIT_CONFIRM);
                switch (ev.type) {
                    case NAV_BACK:
                    case NAV_BACK_LONG:
                        triggerClearHighlightFlash(nowMs);
                        cancelConfirm();
                        break;
                    case NAV_ENTER:
                        triggerSelectHighlightFlash(nowMs);
                        acceptConfirm();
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
                            cancelConfirm();
                        } else if (inOk) {
                            triggerSelectHighlightFlash(nowMs);
                            acceptConfirm();
                        }
                        break;
                    default:
                        break;
                }
                continue;
            }

            // LCD colour / pixel test: BACK aborts, ENTER / tap advances
            if (g_ui.lcdTestStep != 0U) {
                if (ev.type == NAV_BACK || ev.type == NAV_BACK_LONG) {
                    g_ui.lcdTestStep = 0U;
                    markDirtyAll();
                } else if (ev.type == NAV_ENTER || ev.type == NAV_TAP) {
                    advanceLcdTest();
                }
                continue;
            }

            // Standalone shell root: BACK (physical / swipe) opens the EXIT confirmation
            if (shellRootExit(scr) && !flasherUiCapturesNav(scr) && !tcmModUiCapturesNav(scr) &&
                (ev.type == NAV_BACK || ev.type == NAV_BACK_LONG) &&
                !((ev.x != 0 || ev.y != 0) && g_ui.touchStartedInFooterNav)) {
                triggerClearHighlightFlash(nowMs);
                if (flasherEngine().isRunning() || tcmModFlashLocked()) {
                    showToast("FLASHING - EXIT LOCKED");
                } else {
                    openConfirm(UI_CONFIRM_EXIT, UI_ACT_EXIT_SHELL, currentShellExitTitle());
                }
                continue;
            }

            // espTECH32 > FLASHER / TCM Mod: confirmation modal / live locked flash own every nav event
            if (flasherUiCapturesNav(scr)) {
                flasherUiHandleNav(ev, nowMs, rawSt);
                continue;
            }
            if (tcmModUiCapturesNav(scr)) {
                tcmModUiHandleNav(ev, nowMs, rawSt);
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
                        } else if (inLaunchBtn && pushEnabled && !flashSafe && keyOn && crankLinksOk && parkedOk &&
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
                    const bool footerBtns         = !swNav && !isHeaderlessShellScreen(scr);
                    const bool inBottomBack       = footerBtns && (ev.y >= (FOOT_BTN_Y - 2)) && (ev.x <= (FOOT_BACK_X + FOOT_BACK_W + 4));
                    const bool inBottomNext       = footerBtns && (ev.y >= (FOOT_BTN_Y - 2)) && (ev.x >= (FOOT_NEXT_X - 4));
                    g_ui.touchStartedInFooterNav  = inBottomBack || inBottomNext;
                    ErrUiState errSt{};
                    getErrorUiState(nowMs, errSt);
                    const int errToastY0          = UI_ERR_TOAST_Y;
                    const int errToastY1          = UI_ERR_TOAST_BOT;
                    if (!overTempNow && !g_ui.launchOverlayActive && (st.ptMode == PT_OFF) &&
                        errSt.toastActive && ev.y >= errToastY0 && ev.y < errToastY1) {
                        // Active error toast overlays top strip: tap dismisses immediately and swallows tap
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
                    g_ui.stepperHolding    = false;
                    g_ui.stepperHoldFired  = false;
                    g_ui.stepperHoldNextMs = 0U;
                    if (tcmModUiIsScreen(scr)) {
                        tcmModUiTouchDown(ev.x, ev.y, nowMs, rawSt);
                    }
                    if (scr == SCR_SETTINGS && ev.y >= subBodyTopY(SCR_SETTINGS) && (swNav || ev.y < (FOOT_BTN_Y - 2))) {
                        g_ui.hubPressedTile = static_cast<int8_t>(hubHitTest(ev.x, ev.y));
                    } else if (isCustomAppMatteListScreen(scr) && ev.y >= listStartY(scr) && (swNav || ev.y < (FOOT_BTN_Y - 2))) {
                        const int listMaxX = 8 + (ICM_LCD_WIDTH - SCROLLBAR_W - 14);
                        if (ev.x >= 8 && ev.x <= listMaxX) {
                            const int rowH   = rowHeightForScreen(scr);
                            const float relY = static_cast<float>(ev.y - listStartY(scr)) + curFrame().scrollPx;
                            const int cnt    = (scr == s_cachedScreen) ? s_cachedRowCount
                                                                       : buildMenuRows(scr, rawSt, s_tempRows, kMaxMenuRows);
                            if (rowH > 0 && relY >= 0.0f && cnt > 0 && relY < static_cast<float>(cnt * rowH)) {
                                g_ui.listPressedRow = static_cast<int16_t>(relY / static_cast<float>(rowH));
                            }
                        }
                    }
                    if (isMenuScreen(scr) && ev.y >= listStartY(scr)) {
                        g_ui.menuAutoCenterActive = false;
                        if ((scr == SCR_TH_SID || scr == SCR_TH_AUTODIM || scr == SCR_TH_SID_CUSTOM ||
                             scr == SCR_SYS_ACC_START || scr == SCR_SYS_OVERTEMP ||
                             (scr == SCR_BLINKERS_APP && s_blinkersTab == 0U)) &&
                            (swNav || ev.y < (FOOT_PILL_Y - 2))) {
                            const int rowH = rowHeightForScreen(scr);
                            const float relY = static_cast<float>(ev.y - listStartY(scr)) + curFrame().scrollPx;
                            const int cnt = (scr == s_cachedScreen) ? s_cachedRowCount
                                                                    : buildMenuRows(scr, rawSt, s_tempRows, kMaxMenuRows);
                            if (rowH > 0 && relY >= 0.0f && cnt > 0 && relY < static_cast<float>(cnt * rowH)) {
                                const int hRow = static_cast<int>(relY / static_cast<float>(rowH));
                                int8_t holdDir = 0;
                                if (scr == SCR_TH_SID) {
                                    const int warnLimIdx = (g_ui.uiSidPage == SID_PAGE_CUSTOM) ? 2 : 1;
                                    if (hRow == warnLimIdx) {
                                        int xTog = 0, xm = 0, xv = 0, xp = 0;
                                        sidWarnLimitGeometry(xTog, xm, xv, xp);
                                        if (ev.x >= (xm - 3) && ev.x <= (xm + 39))      holdDir = -1;
                                        else if (ev.x >= (xp - 3) && ev.x <= (xp + 39)) holdDir = +1;
                                    }
                                } else if (scr == SCR_TH_AUTODIM) {
                                    if (hRow == 1 || hRow == 2 || hRow == 6) {
                                        const int d = stepperDeltaAt(ev.x);
                                        if (d < 0) holdDir = -1;
                                        else if (d > 0) holdDir = +1;
                                    }
                                } else if (scr == SCR_TH_SID_CUSTOM) {
                                    if (hRow >= 1 && hRow <= static_cast<int>(CSID_SLOT_COUNT)) {
                                        int xm = 0, xv = 0, xp = 0;
                                        customSidSlotGeometry(xm, xv, xp);
                                        if (ev.x >= (xm - 3) && ev.x <= (xm + 37))      holdDir = -1;
                                        else if (ev.x >= (xp - 3) && ev.x <= (xp + 37)) holdDir = +1;
                                    } else if (hRow == 7 || hRow == 8) {
                                        const int d = stepperDeltaAt(ev.x);
                                        if (d < 0) holdDir = -1;
                                        else if (d > 0) holdDir = +1;
                                    }
                                } else if (scr == SCR_SYS_ACC_START && isAccStartStepperRow(hRow)) {
                                    int valW = 80, xm = 0, xv = 0, xp = 0;
                                    accChoiceStepperGeometry(hRow, valW, xm, xv, xp);
                                    if (ev.x >= (xm - 3) && ev.x <= (xm + 39))      holdDir = -1;
                                    else if (ev.x >= (xp - 3) && ev.x <= (xp + 39)) holdDir = +1;
                                } else if (scr == SCR_SYS_OVERTEMP && isOverTempStepperRow(hRow)) {
                                    const int d = stepperDeltaAt(ev.x);
                                    if (d < 0) holdDir = -1;
                                    else if (d > 0) holdDir = +1;
                                } else if (scr == SCR_BLINKERS_APP && s_blinkersTab == 0U && (hRow == 0 || hRow == 1)) {
                                    int valW = 104, xm = 0, xv = 0, xp = 0;
                                    blinkersStepperGeometry(hRow, valW, xm, xv, xp);
                                    if (ev.x >= (xm - 3) && ev.x <= (xm + 39))      holdDir = -1;
                                    else if (ev.x >= (xp - 3) && ev.x <= (xp + 39)) holdDir = +1;
                                }
                                if (holdDir != 0) {
                                    g_ui.stepperHolding    = true;
                                    g_ui.stepperHoldScr    = scr;
                                    g_ui.stepperHoldRow    = static_cast<int16_t>(hRow);
                                    g_ui.stepperHoldDir    = holdDir;
                                    g_ui.stepperHoldNextMs = nowMs + 380UL;
                                    g_ui.stepperHoldFired  = false;
                                    markRowDirty(scr, hRow, static_cast<int>(lroundf(curFrame().scrollPx)));
                                }
                            }
                        }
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
                                const bool busBusy    = pushStartBusSessionBusy(scr, rawSt);
                                const bool inCooldown = ((rawSt.crankStatus & ICM_CRANK_ST_COOLDOWN) != 0U) ||
                                                        (g_ui.launchCooldownUntilMs != 0U &&
                                                         static_cast<int32_t>(nowMs - g_ui.launchCooldownUntilMs) < 0);
                                if (!dashPushStartEnabled()) {
                                    showToast("ENABLE PUSH START IN SETTINGS", 2000UL);
                                } else if (busBusy) {
                                    showToast("BUS BUSY");
                                } else if (rawSt.rpm >= PUSH_START_RPM_CUTOFF) {
                                    showToast("ENGINE RUNNING");
                                } else if (rawSt.rpm != 0U) {
                                    showToast("RPM NOT ZERO");
                                } else if (!rawSt.c1LinkOk || !rawSt.c2LinkOk || !rawSt.pbusOk || !rawSt.ibusOk || !hbFresh) {
                                    icm2_notify_error(ERR_SRC_C6_LINK, CRANK_PBUS_CAN_ID, "C6_1 P-BUS OFFLINE", true);
                                    showToast("ERR: BUS OFFLINE", 2000UL);
                                    markDirtySidDock();
                                } else if (!keyOn) {
                                    showToast("TURN KEY TO ON");
                                } else if (!pushStartGearParked(rawSt)) {
                                    showToast("SHIFT TO PARK/NEUTRAL");
                                } else if (!pushStartStationary500ms(rawSt, nowMs)) {
                                    showToast("VEHICLE NOT PARKED");
                                } else if ((rawSt.crankStatus & ICM_CRANK_ST_SEEN_110) == 0U) {
                                    showToast("NO ECM 0x110 TELEM");
                                } else if (inCooldown) {
                                    showToast("STARTER COOLDOWN");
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
                                    if (g_ui.debugMode == ICM_DBG_ON_PASSIVE && g_ux.espBtnPassive == 0U) {
                                        g_ui.activeDashHold = DASH_HIT_NONE;
                                        showToast("ENABLE ESP BTN IN BUS MODE", 1800UL);
                                    } else {
                                        sendDashButton(ICM_BTN_ESP_OFF, ICM_BTN_ACT_PRESS, 0U);
                                        g_ui.espTxVisUntilMs = nowMs + 350UL;
                                    }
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
                    if (g_ui.hubPressedTile >= 0) {
                        if (scr != SCR_SETTINGS || hubHitTest(ev.x, ev.y) != static_cast<int>(g_ui.hubPressedTile)) {
                            g_ui.hubPressedTile = -1;
                        }
                    }
                    if (g_ui.listPressedRow >= 0) {
                        const int rowH   = rowHeightForScreen(scr);
                        const float relY = static_cast<float>(ev.y - listStartY(scr)) + curFrame().scrollPx;
                        const int hRow   = (rowH > 0 && relY >= 0.0f) ? static_cast<int>(relY / static_cast<float>(rowH)) : -1;
                        if (!isCustomAppMatteListScreen(scr) || ev.y < listStartY(scr) || hRow != static_cast<int>(g_ui.listPressedRow)) {
                            g_ui.listPressedRow = -1;
                        }
                    }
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
                    tcmModUiTouchUp(nowMs);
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
                    if (scr == SCR_HOME && isHomeGaugesVisible()) {
                        g_ui.lastCarouselSwipeMs = nowMs;
                        if (ev.deltaX < 0) {
                            stepHomeGaugeCarousel(+1);
                        } else if (ev.deltaX > 0) {
                            stepHomeGaugeCarousel(-1);
                        }
                        commitSettingsNvsNow();
                        markDirtyYRange(HOME_GAUGE_Y, effectiveHomeListY());
                    } else if (scr == SCR_FLASHER_DETAIL) {
                        g_ui.lastCarouselSwipeMs = nowMs;
                        flasherUiSwipeDetail(ev.deltaX);
                    } else if (scr == SCR_QSCAN_DTC) {
                        g_ui.lastCarouselSwipeMs = nowMs;
                        qscanDtcSwipePage(ev.deltaX);
                    }
                    break;

                case NAV_SCROLL_DELTA: {
                    if (g_ui.touchStartedInFooterNav || scr == SCR_QSCAN_DTC) break;
                    g_ui.rightNavHolding     = false;
                    g_ui.rightEdgeHolding    = false;
                    g_ui.rightEdgeClearFired = false;
                    g_ui.touchClearHeld      = false;
                    g_ui.touchSelectHeld     = false;
                    g_ui.menuAutoCenterActive = false;
                    releaseAllMomentaryControls(nowMs, false, nullptr);
                    g_ui.touchDragging     = true;
                    g_ui.scrollVel         = 0.0f;
                    const int prevScrollYi = static_cast<int>(lroundf(curFrame().scrollPx));
                    const int prevSelIdx   = curFrame().selectedIdx;
                    const int effCnt = (scr == SCR_DASH_CTRL || saabDiagUiIsScreen(scr) || tcmModUiIsScreen(scr)) ? 0
                                     : ((scr == s_cachedScreen) ? s_cachedRowCount : buildMenuRows(scr, st, s_tempRows, (scr == SCR_HOME) ? 8 : kMaxMenuRows));
                    curFrame().scrollPx += ev.deltaYf;
                    clampScroll(scr, effCnt);
                    const int newScrollYi = static_cast<int>(lroundf(curFrame().scrollPx));
                    if (tcmModUiIsScreen(scr)) {
                        const int tmCnt  = tcmModUiItemCount(scr);
                        const int tmRowH = tcmModUiRowHeight(scr);
                        if (tmCnt > 0 && tmRowH > 0) {
                            const int idx = static_cast<int>((curFrame().scrollPx + static_cast<float>(tmRowH / 2)) / static_cast<float>(tmRowH));
                            curFrame().selectedIdx = constrain(idx, 0, tmCnt - 1);
                            if (newScrollYi != prevScrollYi || curFrame().selectedIdx != prevSelIdx) {
                                markDirtyBody();
                            }
                        }
                    } else if (saabDiagUiIsScreen(scr) && scr != SCR_SAAB_DIAG_MODULE) {
                        const int sdCnt = saabDiagUiItemCount(scr);
                        const int sdRowH = saabDiagUiRowHeight(scr);
                        if (sdCnt > 0 && sdRowH > 0) {
                            const int idx = static_cast<int>((curFrame().scrollPx + static_cast<float>(sdRowH / 2)) / static_cast<float>(sdRowH));
                            curFrame().selectedIdx = constrain(idx, 0, sdCnt - 1);
                            if (newScrollYi != prevScrollYi || curFrame().selectedIdx != prevSelIdx) {
                                markDirtyYRange(saabDiagUiListTop(scr), ICM_LCD_HEIGHT);
                            }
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
        // espTECH32 > SAAB DIAG: live PID polling, 2-tap arm timers, dirty strips
        saabDiagUiTick(curFrame().screen, nowMs, rawSt);
        // espTECH32 > TCM Mod: stepper hold-to-repeat, 2s flash hold timer, telemetry dirty strips
        tcmModUiTick(curFrame().screen, nowMs, rawSt);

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
            const bool busSafeNow = !pushStartBusSessionBusy(curScrNow, rawSt) && !g_ui.screenBlanked;
            const bool linkAlive  = rawSt.c1LinkOk && rawSt.c2LinkOk && rawSt.pbusOk && rawSt.ibusOk && hbFresh &&
                                    ((rawSt.crankStatus & ICM_CRANK_ST_SEEN_110) != 0U);
            if (curScrNow != SCR_DASH_CTRL || !busSafeNow || !linkAlive || !keyOn || !parkedOk ||
                rawSt.rpm >= PUSH_START_RPM_CUTOFF || !dashPushStartEnabled()) {
                const bool hitRpm = (rawSt.rpm >= PUSH_START_RPM_CUTOFF);
                stopDashStartCrank();
                if (hitRpm && curScrNow == SCR_DASH_CTRL) {
                    g_ui.launchCooldownUntilMs = nowMs + PUSH_START_COOLDOWN_MS;
                    showToast("STARTED >=650 RPM");
                }
            } else if (!g_ui.dashStartCommitted && (nowMs - g_ui.dashStartDownMs) >= 75UL) {
                if (rawSt.rpm == 0U) {
                    g_ui.dashStartCommitted = true;
                    g_ui.dashStartCommitMs  = nowMs;
                    g_ui.dashStartLastCmdMs = nowMs;
                    sendCrankCmd(ICM_CRANK_HOLD);
                    markDirtyYRange(UI_SUB_BODY_TOP, ICM_LCD_HEIGHT);
                } else {
                    stopDashStartCrank();
                }
            } else if (g_ui.dashStartCommitted && (nowMs - g_ui.dashStartCommitMs) >= PUSH_START_MAX_CRANK_MS) {
                stopDashStartCrank();
                g_ui.dashStartTimedOut     = true;
                g_ui.launchCooldownUntilMs = nowMs + PUSH_START_COOLDOWN_MS;
                showToast("5.0S CRANK LIMIT", 2000UL);
            } else if (g_ui.dashStartCommitted && (nowMs - g_ui.dashStartLastCmdMs) >= PUSH_START_CMD_PERIOD_MS) {
                g_ui.dashStartLastCmdMs = nowMs;
                sendCrankCmd(ICM_CRANK_HOLD);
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
        const bool curDiagScroll = (saabDiagUiIsScreen(curScr) && curScr != SCR_SAAB_DIAG_MODULE) ||
                                   (tcmModUiIsScreen(curScr) && tcmModUiItemCount(curScr) > 0);
        if (!g_ui.touchDragging && (isMenuScreen(curScr) || curScr == SCR_DASH_CTRL || curDiagScroll)) {
            const int effCount = tcmModUiIsScreen(curScr) ? tcmModUiItemCount(curScr)
                               : (curDiagScroll ? saabDiagUiItemCount(curScr)
                               : ((curScr == SCR_DASH_CTRL) ? 0
                               : ((curScr == s_cachedScreen) ? s_cachedRowCount : buildMenuRows(curScr, st, s_tempRows, (curScr == SCR_HOME) ? 8 : kMaxMenuRows))));
            const int visH = tcmModUiIsScreen(curScr) ? tcmModUiListVisH(curScr)
                           : (curDiagScroll ? saabDiagUiListVisH(curScr)
                           : ((curScr == SCR_DASH_CTRL) ? (ICM_LCD_HEIGHT - UI_SUB_BODY_TOP) : listVisibleHeight(curScr)));
            const int rowH = tcmModUiIsScreen(curScr) ? tcmModUiRowHeight(curScr)
                           : (curDiagScroll ? saabDiagUiRowHeight(curScr) : rowHeightForScreen(curScr));
            const int totalH = (curScr == SCR_DASH_CTRL) ? effectiveDashTotalH()
                             : (curDiagScroll ? (effCount * rowH) : listTotalHeight(curScr, effCount));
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
                if (curDiagScroll) {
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
        const bool shellMode = (g_ui.shellApp != UI_SHELL_NONE);
        serviceUxRuntime(rawSt, nowMs);
        const bool overTempBanner = vehicleAlertModalActive();
        const bool standbyWakeAlive = (g_ui.standbyWakeUntilMs != 0U) &&
                                      (static_cast<int32_t>(nowMs - g_ui.standbyWakeUntilMs) < 0);
        const bool tech2ModalNow = (g_ui.confirmKind != UI_CONFIRM_NONE) || (g_ui.pendingAction != UI_ACT_NONE) ||
                                   (g_ui.lcdTestStep != 0U);
        const bool standbyBlank = !shellMode && !testMode && (g_ui.bootRevealDone || g_ui.bootAsleep) &&
                                  !overTempNow && !tech2ModalNow && (rawSt.ptMode == PT_OFF) &&
                                  !g_ui.launchHolding && !g_ui.dashStartCommitted &&
                                  !flasherUiKeepAwake() && !saabDiagUiKeepAwake(curFrame().screen) &&
                                  !tcmModUiKeepAwake(curFrame().screen) &&
                                  !usbSdAppIsActive() && g_ui.standbySleeping && !standbyWakeAlive;

        // THEME > Reverse Screen (with anti-flicker Exit Hold Delay)
        {
            static bool s_prevRevLive = false;
            const bool revLive = !shellMode && (g_ux.reverseMode != 0U) && rawSt.reverseActive;
            if (revLive) {
                g_ui.reverseHoldUntilMs = 0U;
            } else if (s_prevRevLive) {
                static const uint16_t kHoldMs[3] = { 0U, 2000U, 5000U };
                const uint16_t hold = kHoldMs[g_ux.reverseHold % 3U];
                g_ui.reverseHoldUntilMs = (hold != 0U) ? ((nowMs + hold) | 1UL) : 0U;
            }
            s_prevRevLive = revLive;
            const bool holdAlive = (g_ui.reverseHoldUntilMs != 0U) &&
                                   (static_cast<int32_t>(nowMs - g_ui.reverseHoldUntilMs) < 0);
            if (!holdAlive) g_ui.reverseHoldUntilMs = 0U;
            g_ui.reverseViewActive = !shellMode && (g_ux.reverseMode != 0U) && !tech2ModalNow && !overTempBanner &&
                                     (revLive || holdAlive);
        }

        // THEME > Auto-Dim & Night Panel: Night Panel Scr + Wake Rule; THEME > SID Speed Warn wake
        const bool overLimitNow = !shellMode && (g_ux.sidWarnMode != 0U) && (rawSt.speedMph > static_cast<float>(uxSpeedLimitMph()));
        bool wakeByRule = false;
        if (g_ux.nightWakeRule == 1U) {
            wakeByRule = overLimitNow;
        } else if (g_ux.nightWakeRule == 2U) {
            ErrUiState wakeErr{};
            getErrorUiState(nowMs, wakeErr);
            wakeByRule = wakeErr.toastActive || overTempNow;
        }
        if (g_ux.sidWarnMode == 3U && overLimitNow) {
            wakeByRule = true;   // Wake Night-Panel + Warn
        }
        const bool tempWakeAlive = (g_ui.tempWakeUntilMs != 0U) &&
                                   (static_cast<int32_t>(nowMs - g_ui.tempWakeUntilMs) < 0);
        const bool effNightNow = (rawSt.c2LinkOk && rawSt.ibusOk)
                                     ? (rawSt.nightPanel || ((rawSt.statusBits & ICM_TEL_NIGHT_PANEL) != 0U))
                                     : g_ui.nightPanel;
        const bool nightActive = !shellMode && !testMode && effNightNow && (g_ux.nightPanelScr != 0U) &&
                                 !tempWakeAlive && !wakeByRule && !overTempNow && !tech2ModalNow &&
                                 !g_ui.launchOverlayActive && !g_ui.dashStartCommitted && (rawSt.ptMode == PT_OFF) &&
                                 !flasherUiKeepAwake() && !saabDiagUiKeepAwake(curFrame().screen) &&
                                 !tcmModUiKeepAwake(curFrame().screen) &&
                                 !usbSdAppIsActive() && !g_ui.reverseViewActive;
        g_ui.nightViewMode = (nightActive && g_ux.nightPanelScr >= 2U) ? g_ux.nightPanelScr : 0U;
        const bool blankByNight   = nightActive && (g_ux.nightPanelScr == 1U);   // Full Panel Sleep
        const bool blankByThermal = !shellMode && g_ui.thermalSleep && !overTempNow && !tech2ModalNow && !tempWakeAlive;
        const bool guardBlank     = blankByNight || blankByThermal;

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

        if (!shellMode) {
            syncUiBusMode(rawSt, nowMs, overTempBanner, g_ui.screenBlanked || standbyBlank);
        }

        // ---- Display power: Comfort Shut-Off (normal mode only) / split wake / boot reveal -------
        bool wantDark = standbyBlank || guardBlank;
        if (wantDark) {
            if (!g_ui.lastWasStandbyBlank && !g_ui.lcdBackpressurePaused) {
                g_ui.wakeFinishPending    = false;
                g_ui.quickWakeSnapPending = false;
                g_ui.rampAfterRenderMs    = 0U;
                bool shutoffAborted       = false;
                if (!shellMode && g_ux.comfortOn != 0U && g_ui.bootRevealDone && !g_displayHw.isPanelSleeping()) {
                    // Comfort Shut-Off: live LEDC duty -> perceptual gamma-2.2 fade (+ THEME transition)
                    // -> GRAM 0x0000 -> PWM 0 (ST7796 SLPIN deferred 500 ms for instant-wake grace window).
                    // Returns false if user touched screen mid-transition.
                    if (!g_displayHw.comfortShutOff(g_ux.transStyle, uxComfortFadeMs(), g_ui.pal.primary, true)) {
                        shutoffAborted = true;
                    }
                } else {
                    g_displayHw.cancelReveal();
                    g_displayHw.fillBlackScreen();
                }

                if (shutoffAborted) {
                    const uint32_t cancelMs = millis();
                    wantDark                  = false;
                    g_ui.offTimestampMs       = 0U;
                    g_ui.lastWasStandbyBlank  = false;
                    g_ui.standbySleeping      = false;
                    g_ui.wakeOverride         = true;
                    g_ui.lastUserActivityMs   = cancelMs;
                    g_ui.tempWakeUntilMs      = (cancelMs + ICM_SCREEN_WAKE_MS) | 1UL;
                    g_ui.standbyWakeUntilMs   = (cancelMs + ICM_STANDBY_WAKE_MS) | 1UL;
                    g_ui.uiWakeGraceUntilMs   = (cancelMs + ICM_TOUCH_WAKE_GRACE_MS) | 1UL;
                    g_ui.screenBlanked        = false;
                    setTouchScreenBlanked(false);
                    armTouchWakeSwallow();
                    sendSidAction(SID_ACT_WAKE); // Cancel SID FADE_OUT back to active brightness too
                    const uint8_t restoreBl   = computeTargetBacklight(rawSt, overTempNow);
                    g_displayHw.setBacklight(overTempBanner ? 255U : restoreBl);
                    g_ui.forceFullRefresh     = true;
                    markDirtyAll();
                } else {
                    const uint32_t finMs     = millis();
                    g_ui.offTimestampMs      = (finMs != 0U) ? finMs : 1UL;
                    g_ui.lastWasStandbyBlank = true;
                    g_ui.topCropPushedOnce   = true;
                    g_ui.bootRevealDone      = true;   // a dark (key-OFF) boot never lights the panel
                    g_ui.dirtyMask           = 0U;
                }
            } else {
                if (g_ui.offTimestampMs == 0U || (millis() - g_ui.offTimestampMs) > 500UL) {
                    g_displayHw.enterPanelSleep();     // enter low-power DISPOFF + SLPIN once 500 ms grace expires
                }
                g_ui.dirtyMask = 0U;
            }
        }
        if (!wantDark) {
            if (g_ui.lastWasStandbyBlank || g_displayHw.isPanelSleeping()) {
                const uint32_t wakeNowMs = millis();
                const bool quickWake500  = (g_ui.offTimestampMs != 0U) &&
                                           ((wakeNowMs - g_ui.offTimestampMs) <= 500UL);
                g_ui.offTimestampMs = 0U;
                if (quickWake500) {
                    // <= 500 ms post-off grace window: bypass wake transitions completely & snap active screen on this frame
                    armTouchWakeSwallow();
                    sendSidAction(SID_ACT_WAKE);
                    if (g_displayHw.isPanelSleeping()) {
                        g_displayHw.beginPanelWake(true);
                        g_ui.wakeFinishPending    = true;
                        g_ui.quickWakeSnapPending = false;
                    } else {
                        g_ui.wakeFinishPending    = false;
                        g_ui.quickWakeSnapPending = true;
                    }
                } else {
                    // > 500 ms after turning off: run normal configured wake transition
                    if (!g_displayHw.isPanelSleeping()) {
                        g_displayHw.enterPanelSleep();
                    }
                    g_displayHw.beginPanelWake(false);
                    g_displayHw.configureRevealVisual(g_ux.transStyle, 0U, g_ui.pal.primary);
                    g_ui.wakeFinishPending    = true;
                    g_ui.quickWakeSnapPending = false;
                }
                g_ui.lastWasStandbyBlank = false;
                g_ui.forceFullRefresh    = true;
                markDirtyAll();
            }

            const uint8_t targetBl = computeTargetBacklight(rawSt, overTempNow);
            if (!g_ui.wakeFinishPending && !g_ui.quickWakeSnapPending && g_ui.rampAfterRenderMs == 0U) {
                if (overTempBanner && g_ui.bootRevealDone) {
                    g_displayHw.setBacklight(255U);
                } else {
                    g_displayHw.setBacklightTarget(targetBl);
                    g_displayHw.tickBacklight();
                }
            }

            // Compute minimal dirty-strip bitmask from actual changed UI/telemetry state
            updateUiDirtyState(st, nowMs, overTempBanner);

            // Render dirty strips if pacing allows (60 FPS / uncapped when LOG_OFF, immediate on quick-wake)
            const uint64_t renderCheckUs = static_cast<uint64_t>(esp_timer_get_time());
            const bool urgentWakeFrame   = g_ui.quickWakeSnapPending || g_ui.wakeFinishPending;
            if (g_ui.dirtyMask != 0U &&
                !g_ui.lcdBackpressurePaused &&
                !uiIsBusyLockActive() &&
                (urgentWakeFrame || lastRenderStartUs == 0ULL || (renderCheckUs - lastRenderStartUs) >= minRenderPeriodUs)) {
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

                    // ---- Post-frame hooks: the frame is now completely in ST7796 GRAM -------------
                    if (g_ui.dirtyMask == 0U) {
                        if (!g_ui.bootRevealDone || g_displayHw.isRevealPending()) {
                            // Boot / return-from-app: PWM held at 0 since tft.init() -> 180 ms gamma ramp
                            g_ui.bootRevealDone = true;
                            g_displayHw.revealAfterFirstFrame(targetBl, 180U, false);
                        }
                        if (g_ui.quickWakeSnapPending) {
                            g_ui.quickWakeSnapPending = false;
                            g_displayHw.setBacklight(overTempBanner ? 255U : targetBl);
                        }
                        if (g_ui.wakeFinishPending && g_displayHw.isWakeFramePending()) {
                            g_ui.wakeFinishPending = false;
                            g_displayHw.finishPanelWake(targetBl, 250U);   // DISPON + 250 ms gamma ramp (or instant snap)
                        }
                        if (g_ui.rampAfterRenderMs != 0U) {
                            g_displayHw.startGammaRamp(0U, targetBl, g_ui.rampAfterRenderMs);
                            g_ui.rampAfterRenderMs = 0U;
                        }
                        if (g_ui.pendingAction != UI_ACT_NONE) {
                            g_ui.pendingFrameDone = true;   // dialog gone, clean frame in GRAM
                        }
                    }
                }
            }
            if (g_ui.wakeFinishPending && !g_displayHw.isWakeFramePending()) {
                g_ui.wakeFinishPending = false;   // panel was never asleep (e.g. PREVIEW without sleep)
            }
        }

        // Publish lock-free UI heartbeat / backlight / sleep state for [UI_ALIVE] USB CDC monitor
        s_uiAliveScr      = static_cast<uint8_t>(curFrame().screen);
        s_uiAliveTargetBl = computeTargetBacklight(rawSt, overTempNow);
        s_uiAliveFlags    = static_cast<uint8_t>((g_ui.bootRevealDone ? 0x01U : 0U) |
                                                 (g_ui.standbySleeping ? 0x02U : 0U) |
                                                 (g_ui.screenBlanked ? 0x04U : 0U));
        s_uiAliveBeats    = s_uiAliveBeats + 1U;

        // Confirmed launch / exit: silent transition -> GRAM black -> PWM 0 -> esp_restart()
        if (g_ui.pendingAction != UI_ACT_NONE && (g_ui.pendingFrameDone || wantDark)) {
            executePendingAction(computeTargetBacklight(rawSt, overTempNow));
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
                                (g_ui.pendingAction != UI_ACT_NONE) ||
                                g_ui.wakeFinishPending ||
                                g_ui.quickWakeSnapPending ||
                                (g_ui.lastWasStandbyBlank && !g_displayHw.isPanelSleeping()) ||
                                (g_ui.rampAfterRenderMs != 0U) ||
                                (g_ui.sidTestUntilMs != 0U) ||
                                g_ui.touchDragging ||
                                scrollGliding ||
                                g_ui.menuAutoCenterActive ||
                                boostAnimating ||
                                g_ui.dashStartTouchDown ||
                                g_ui.dashStartCommitted ||
                                g_ui.stepperHolding ||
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
