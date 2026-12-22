#include "ui_theme.h"
#include "display_hw.h"
#include "icm2_ui.h"
#include <Preferences.h>

namespace {

constexpr const char* kThemeNvsNs  = "icm2_theme";
constexpr uint8_t     kThemeNvsVer = 2U;

uint32_t packRgb24(uint8_t r, uint8_t g, uint8_t b) {
    return (static_cast<uint32_t>(r) << 16) |
           (static_cast<uint32_t>(g) << 8) |
           static_cast<uint32_t>(b);
}

uint8_t clampU8(uint8_t v, uint8_t lo, uint8_t hi) {
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

} // namespace

const ThemePresetInfo kThemePresets[THEME_PRESET_COUNT] = {
    { "SAAB GREEN",   "SAAB",   135U,  81U,  0U, 0x30FF60UL },
    { "SAAB AMBER",   "AMBER",   34U, 100U,  8U, 0xFFB000UL },
    { "AERO ICE",     "ICE",    196U,  88U, 12U, 0x22CCFFUL },
    { "NIGHT RED",    "RED",      2U,  92U, 10U, 0xFF3838UL },
    { "OLED WHITE",   "WHITE",  210U,   8U, 14U, 0xEAEFF5UL },
    { "SYNTH VIOLET", "VIOLET", 276U,  82U, 16U, 0xBB55FFUL }
};

UiThemeConfig makeStockSaabTheme() {
    UiThemeConfig cfg{};
    cfg.presetId  = 0;
    cfg.hueDeg    = kThemePresets[0].hueDeg;
    cfg.accentSat = kThemePresets[0].accentSat;
    cfg.bgLevel   = kThemePresets[0].bgLevel;
    return cfg;
}

UiThemeConfig makePresetTheme(uint8_t presetIdx) {
    if (presetIdx >= THEME_PRESET_COUNT) {
        return makeStockSaabTheme();
    }
    UiThemeConfig cfg{};
    cfg.presetId  = static_cast<int8_t>(presetIdx);
    cfg.hueDeg    = kThemePresets[presetIdx].hueDeg;
    cfg.accentSat = kThemePresets[presetIdx].accentSat;
    cfg.bgLevel   = kThemePresets[presetIdx].bgLevel;
    return cfg;
}

uint32_t hsvToRgb24(uint16_t hueDeg, uint8_t satPct, uint8_t valPct) {
    const uint16_t h = static_cast<uint16_t>(hueDeg % 360U);
    const uint8_t  s = clampU8(satPct, 0U, 100U);
    const uint8_t  v = clampU8(valPct, 0U, 100U);

    const uint32_t val255 = (static_cast<uint32_t>(v) * 255UL) / 100UL;
    if (s == 0U || v == 0U) {
        const uint8_t gray = static_cast<uint8_t>(val255);
        return packRgb24(gray, gray, gray);
    }

    const uint32_t region = h / 60U;
    const uint32_t rem    = h % 60U; // 0..59
    const uint32_t s255   = (static_cast<uint32_t>(s) * 255UL) / 100UL;

    const uint32_t p = (val255 * (255UL - s255)) / 255UL;
    const uint32_t q = (val255 * (255UL - ((s255 * rem) / 60UL))) / 255UL;
    const uint32_t t = (val255 * (255UL - ((s255 * (60UL - rem)) / 60UL))) / 255UL;

    uint8_t r = 0U, g = 0U, b = 0U;
    switch (region) {
        case 0: r = static_cast<uint8_t>(val255); g = static_cast<uint8_t>(t);      b = static_cast<uint8_t>(p);      break;
        case 1: r = static_cast<uint8_t>(q);      g = static_cast<uint8_t>(val255); b = static_cast<uint8_t>(p);      break;
        case 2: r = static_cast<uint8_t>(p);      g = static_cast<uint8_t>(val255); b = static_cast<uint8_t>(t);      break;
        case 3: r = static_cast<uint8_t>(p);      g = static_cast<uint8_t>(q);      b = static_cast<uint8_t>(val255); break;
        case 4: r = static_cast<uint8_t>(t);      g = static_cast<uint8_t>(p);      b = static_cast<uint8_t>(val255); break;
        default:r = static_cast<uint8_t>(val255); g = static_cast<uint8_t>(p);      b = static_cast<uint8_t>(q);      break;
    }
    return packRgb24(r, g, b);
}

void computeThemePalette(const UiThemeConfig& cfg, UiThemePalette& out) {
    if (cfg.presetId == 0) {
        // Exact authentic Saab 9-3 (2003-2006) ICM2 phosphor green constants
        out.bg        = 0x000000UL;
        out.panel     = 0x051408UL;
        out.card      = 0x081C0DUL;
        out.line      = 0x1A682DUL;
        out.dim       = 0x145E27UL;
        out.primary   = 0x30FF60UL;
        out.bright    = 0x7CFF9AUL;
        out.onPrimary = 0x000000UL;
        return;
    }

    const uint16_t hue   = static_cast<uint16_t>(cfg.hueDeg % 360U);
    const uint8_t  sat   = clampU8(cfg.accentSat, 0U, 100U);
    const uint8_t  bgLvl = clampU8(cfg.bgLevel, 0U, 100U);

    out.primary = hsvToRgb24(hue, sat, 100U);
    const uint8_t brightSat = (sat > 35U) ? static_cast<uint8_t>(sat - 35U) : 0U;
    out.bright  = hsvToRgb24(hue, brightSat, 100U);
    out.line    = hsvToRgb24(hue, sat, 48U);
    out.dim     = hsvToRgb24(hue, sat, 36U);

    const uint8_t bgSat    = static_cast<uint8_t>((static_cast<uint16_t>(sat) * 65U) / 100U);
    const uint8_t panelSat = static_cast<uint8_t>((static_cast<uint16_t>(sat) * 70U) / 100U);
    const uint8_t bgVal    = static_cast<uint8_t>((static_cast<uint16_t>(bgLvl) * 22U) / 100U);
    const uint8_t panelVal = static_cast<uint8_t>(min<uint16_t>(30U, static_cast<uint16_t>(8U + (static_cast<uint16_t>(bgLvl) * 20U) / 100U)));
    const uint8_t cardVal  = static_cast<uint8_t>(min<uint16_t>(36U, static_cast<uint16_t>(12U + (static_cast<uint16_t>(bgLvl) * 22U) / 100U)));

    out.bg    = (bgLvl == 0U) ? 0x000000UL : hsvToRgb24(hue, bgSat, bgVal);
    out.panel = hsvToRgb24(hue, panelSat, panelVal);
    out.card  = hsvToRgb24(hue, panelSat, cardVal);

    const uint32_t r = (out.primary >> 16) & 0xFFUL;
    const uint32_t g = (out.primary >> 8) & 0xFFUL;
    const uint32_t b = out.primary & 0xFFUL;
    const uint32_t luma = (r * 299UL + g * 587UL + b * 114UL) / 1000UL;
    out.onPrimary = (luma > 130UL) ? 0x000000UL : 0xFFFFFFUL;
}

bool loadThemeNvs(UiThemeConfig& out) {
    out = makeStockSaabTheme();
    Preferences prefs;
    if (!prefs.begin(kThemeNvsNs, true)) {
        return false;
    }
    const uint8_t ver = prefs.getUChar("ver", 0U);
    if (ver != 1U && ver != kThemeNvsVer) {
        prefs.end();
        return false;
    }

    const int8_t   preset = prefs.getChar("preset", 0);
    const uint16_t hue    = prefs.getUShort("hue", out.hueDeg);
    const uint8_t  sat    = prefs.getUChar("sat", out.accentSat);
    const uint8_t  bg     = prefs.getUChar("bg", out.bgLevel);
    prefs.end();

    if (preset < -1 || preset >= static_cast<int8_t>(THEME_PRESET_COUNT) ||
        hue >= 360U || sat > 100U || bg > 100U) {
        out = makeStockSaabTheme();
        return false;
    }

    out.presetId  = preset;
    out.hueDeg    = hue;
    out.accentSat = sat;
    out.bgLevel   = bg;
    return true;
}

bool saveThemeNvs(const UiThemeConfig& cfg) {
    Preferences prefs;
    if (!prefs.begin(kThemeNvsNs, false)) {
        return false;
    }
    prefs.putUChar("ver", kThemeNvsVer);
    prefs.putChar("preset", cfg.presetId);
    prefs.putUShort("hue", static_cast<uint16_t>(cfg.hueDeg % 360U));
    prefs.putUChar("sat", clampU8(cfg.accentSat, 0U, 100U));
    prefs.putUChar("bg", clampU8(cfg.bgLevel, 0U, 100U));
    prefs.end();
    return true;
}

bool themesEqual(const UiThemeConfig& a, const UiThemeConfig& b) {
    return a.presetId == b.presetId &&
           a.hueDeg == b.hueDeg &&
           a.accentSat == b.accentSat &&
           a.bgLevel == b.bgLevel;
}

const char* themeDisplayName(const UiThemeConfig& cfg) {
    if (cfg.presetId >= 0 && cfg.presetId < static_cast<int8_t>(THEME_PRESET_COUNT)) {
        return kThemePresets[cfg.presetId].name;
    }
    return "CUSTOM";
}

const char* navTouchColorName(uint8_t colorIdx) {
    static const char* const kNames[NAV_TOUCH_COLOR_COUNT] = {
        "CURRENT",
        "SAAB GREEN",
        "AMBER",
        "ICE BLUE",
        "RED",
        "WHITE",
        "CYAN",
        "VIOLET"
    };
    return kNames[(colorIdx < NAV_TOUCH_COLOR_COUNT) ? colorIdx : 0U];
}

NavAccentPalette resolveNavAccentPalette(uint8_t colorIdx, const UiThemePalette& activeThemePal) {
    switch (colorIdx) {
        case NAV_TCOL_SAAB_GREEN: return { 0x30FF60UL, 0x8AFFA5UL, 0x145E27UL, 0x000000UL };
        case NAV_TCOL_AMBER:      return { 0xFFB000UL, 0xFFD468UL, 0x664600UL, 0x000000UL };
        case NAV_TCOL_ICE_BLUE:   return { 0x22CCFFUL, 0x88E5FFUL, 0x0E5266UL, 0x000000UL };
        case NAV_TCOL_RED:        return { 0xFF3838UL, 0xFF8A8AUL, 0x661616UL, 0xFFFFFFUL };
        case NAV_TCOL_WHITE:      return { 0xEAEFF5UL, 0xFFFFFFUL, 0x58626EUL, 0x000000UL };
        case NAV_TCOL_CYAN:       return { 0x00F0FFUL, 0x90FAFFUL, 0x005E66UL, 0x000000UL };
        case NAV_TCOL_VIOLET:     return { 0xBB55FFUL, 0xDDA6FFUL, 0x4B2266UL, 0xFFFFFFUL };
        case NAV_TCOL_CURRENT:
        default:
            return {
                activeThemePal.primary,
                activeThemePal.bright,
                activeThemePal.dim,
                activeThemePal.onPrimary
            };
    }
}

bool loadTouchThemeNvs(bool& outSwipeMode, uint8_t& outTouchColorIdx) {
    outSwipeMode     = false;
    outTouchColorIdx = NAV_TCOL_CURRENT;
    Preferences prefs;
    if (!prefs.begin(kThemeNvsNs, true)) {
        return false;
    }
    const uint8_t sw  = prefs.getUChar("swipe", 0U);
    const uint8_t col = prefs.getUChar("tcolor", NAV_TCOL_CURRENT);
    prefs.end();

    outSwipeMode     = (sw != 0U);
    outTouchColorIdx = (col < NAV_TOUCH_COLOR_COUNT) ? col : static_cast<uint8_t>(NAV_TCOL_CURRENT);
    return true;
}

bool saveTouchThemeNvs(bool swipeMode, uint8_t touchColorIdx) {
    Preferences prefs;
    if (!prefs.begin(kThemeNvsNs, false)) {
        return false;
    }
    if (prefs.getUChar("ver", 0U) == 0U) {
        const UiThemeConfig def = makeStockSaabTheme();
        prefs.putUChar("ver", kThemeNvsVer);
        prefs.putChar("preset", def.presetId);
        prefs.putUShort("hue", def.hueDeg);
        prefs.putUChar("sat", def.accentSat);
        prefs.putUChar("bg", def.bgLevel);
    }
    prefs.putUChar("swipe", swipeMode ? 1U : 0U);
    prefs.putUChar("tcolor", (touchColorIdx < NAV_TOUCH_COLOR_COUNT) ? touchColorIdx : static_cast<uint8_t>(NAV_TCOL_CURRENT));
    prefs.end();
    return true;
}

uint32_t uiBlendRgb(uint32_t a, uint32_t b, uint8_t t255) {
    const uint32_t ar = (a >> 16) & 0xFFUL, ag = (a >> 8) & 0xFFUL, ab = a & 0xFFUL;
    const uint32_t br = (b >> 16) & 0xFFUL, bg = (b >> 8) & 0xFFUL, bb = b & 0xFFUL;
    const uint32_t inv = 255UL - static_cast<uint32_t>(t255);
    const uint32_t t   = static_cast<uint32_t>(t255);
    return (((ar * inv + br * t) / 255UL) << 16) |
           (((ag * inv + bg * t) / 255UL) << 8)  |
           ((ab * inv + bb * t) / 255UL);
}

uint32_t uiRecessedWellCol(const UiThemePalette& p) {
    return uiBlendRgb(0x070A0DUL, p.panel, 84U);
}

uint32_t uiElevatedCardCol(const UiThemePalette& p, bool selected) {
    return selected ? uiBlendRgb(0x141A20UL, p.primary, 32U) : uiBlendRgb(0x11161CUL, p.card, 92U);
}

uint32_t uiSubtleTextCol(const UiThemePalette& p) {
    return uiBlendRgb(0x7A8896UL, p.bright, 88U);
}

uint32_t uiFrameBorderCol(const UiThemePalette& p, uint8_t borderStyle, bool selected) {
    if (selected) return p.primary;
    return (borderStyle == 0U) ? uiBlendRgb(0x28323CUL, p.line, 128U) : uiBlendRgb(p.line, p.primary, 80U);
}

void uiResolveLinkBadgeColors(uint8_t linkState, const UiThemePalette& p,
                              uint32_t& outFill, uint32_t& outBorder, uint32_t& outText) {
    switch (linkState) {
        case 2U: // ICM_LINK_ST_LIVE (harmonized matte active theme accent)
            outFill   = uiBlendRgb(0x0C1317UL, p.card, 120U);
            outBorder = p.primary;
            outText   = p.bright;
            break;
        case 1U: // ICM_LINK_ST_NO_BUS (desk / unplugged matte slate)
            outFill   = 0x11161CUL;
            outBorder = 0x3D4956UL;
            outText   = 0x9AA8B6UL;
            break;
        case 3U: // ICM_LINK_ST_QUIET / SLEEP
            outFill   = 0x0C1920UL;
            outBorder = 0x367F96UL;
            outText   = 0x7CCCE4UL;
            break;
        default: // NO_C6 / NO_ACK / ERR (matte crimson)
            outFill   = 0x220B0CUL;
            outBorder = 0xCC3B3BUL;
            outText   = 0xF08A8AUL;
            break;
    }
}

void uiResolveActionBtnColors(UiActionStyle style, bool activeOrArmed, const UiThemePalette& p,
                              uint32_t& outFill, uint32_t& outBorder, uint32_t& outText, uint32_t& outSub) {
    const uint32_t hairline = uiBlendRgb(0x2D3843UL, p.line, 110U);
    switch (style) {
        case UI_ACT_STYLE_PRIMARY:
            outFill   = activeOrArmed
                            ? uiBlendRgb(0x1B2631UL, p.primary, 96U)
                            : uiBlendRgb(uiBlendRgb(0x131B23UL, p.card, 120U), p.primary, 38U);
            outBorder = p.primary;
            outText   = p.bright;
            outSub    = p.primary;
            break;

        case UI_ACT_STYLE_ACCENT:
            outFill   = activeOrArmed
                            ? uiBlendRgb(0x18222CUL, p.primary, 72U)
                            : uiBlendRgb(0x10161CUL, p.panel, 88U);
            outBorder = activeOrArmed ? p.primary : uiBlendRgb(hairline, p.primary, 118U);
            outText   = activeOrArmed ? p.bright : p.primary;
            outSub    = uiSubtleTextCol(p);
            break;

        case UI_ACT_STYLE_SUCCESS:
            outFill   = activeOrArmed ? 0x113620UL : 0x0C1E14UL;
            outBorder = activeOrArmed ? 0x34F078UL : 0x18B854UL;
            outText   = activeOrArmed ? 0xE8FFF0UL : 0x3CE078UL;
            outSub    = 0x24B85CUL;
            break;

        case UI_ACT_STYLE_WARN:
            outFill   = activeOrArmed ? 0x3A2808UL : 0x1B1408UL;
            outBorder = activeOrArmed ? 0xF5C756UL : 0xC88A16UL;
            outText   = activeOrArmed ? 0xFFF2D0UL : 0xE8B246UL;
            outSub    = 0xB07C18UL;
            break;

        case UI_ACT_STYLE_DANGER:
            outFill   = activeOrArmed ? 0x441214UL : 0x1D0B0CUL;
            outBorder = activeOrArmed ? 0xF07878UL : 0xC43838UL;
            outText   = activeOrArmed ? 0xFFF0F0UL : 0xEE7272UL;
            outSub    = 0xB04848UL;
            break;

        case UI_ACT_STYLE_DISABLED:
            outFill   = 0x0C1014UL;
            outBorder = 0x222A32UL;
            outText   = 0x4A5662UL;
            outSub    = 0x3C4650UL;
            break;

        case UI_ACT_STYLE_NEUTRAL:
        default:
            outFill   = activeOrArmed ? p.primary : uiBlendRgb(0x141A21UL, p.panel, 80U);
            outBorder = activeOrArmed ? p.bright : uiBlendRgb(0x323E4AUL, p.line, 110U);
            outText   = activeOrArmed ? p.onPrimary : p.bright;
            outSub    = activeOrArmed ? p.onPrimary : uiSubtleTextCol(p);
            break;
    }
}

namespace {

volatile bool s_uiBusyLockActive = false;
volatile bool s_uiBusyLockDirty  = false;

struct BusyModalDrawCtx {
    UiThemePalette pal;
    const char*    title;
    const char*    detail;
};

void drawBusyLockStripCb(LGFX_Sprite& sp, int16_t stripY, int16_t stripH, void* rawCtx) {
    const BusyModalDrawCtx* ctx = static_cast<const BusyModalDrawCtx*>(rawCtx);
    if (!ctx) return;

    UiStripSpriteAdapter c(sp, stripY, stripH, ICM_LCD_WIDTH);
    const int16_t uiTop = static_cast<int16_t>(TOP_CROP_PIXELS);
    if (stripY < uiTop) {
        const int16_t blkH = (stripY + stripH <= uiTop) ? stripH : static_cast<int16_t>(uiTop - stripY);
        c.fillRect(0, stripY, ICM_LCD_WIDTH, blkH, 0x000000UL);
    }
    if ((stripY + stripH) <= uiTop) return;

    const UiThemePalette& p = ctx->pal;
    const int visY0 = (stripY > uiTop) ? stripY : uiTop;
    const int visY1 = stripY + stripH;
    c.fillRect(0, visY0, ICM_LCD_WIDTH, visY1 - visY0, uiBlendRgb(0x05070AUL, p.bg, 72U));

    constexpr int mx = 40;
    constexpr int my = 96;
    constexpr int mw = 400;
    constexpr int mh = 136;
    if (!c.intersectsY(my, mh)) return;

    const uint32_t cardFill = uiBlendRgb(0x11171EUL, p.panel, 112U);
    const uint32_t rimCol   = p.primary;
    c.fillRoundRect(mx, my, mw, mh, 6, cardFill);
    c.drawFastHLine(mx + 6, my + 1, mw - 12, uiBlendRgb(cardFill, p.bright, 22U));
    c.drawRoundRect(mx, my, mw, mh, 6, rimCol);
    c.drawRoundRect(mx + 1, my + 1, mw - 2, mh - 2, 5, uiBlendRgb(p.line, p.primary, 136U));
    c.fillRoundRect(mx + 4, my + 10, 4, mh - 20, 2, p.primary);

    const lgfx::IFont* f30 = icm2UiFont30();
    const lgfx::IFont* f24 = icm2UiFont24();
    const lgfx::IFont* titleFont = f30 ? f30 : static_cast<const lgfx::IFont*>(&fonts::Font4);
    const lgfx::IFont* bodyFont  = f24 ? f24 : static_cast<const lgfx::IFont*>(&fonts::Font2);

    c.setTextDatum(MC_DATUM);
    c.setTextColor(p.primary);
    c.drawString((ctx->title && ctx->title[0] != '\0') ? ctx->title : "PLEASE WAIT...",
                 mx + mw / 2, my + 34, titleFont);
    c.drawFastHLine(mx + 18, my + 58, mw - 36, uiBlendRgb(0x2D3843UL, p.line, 128U));

    if (ctx->detail && ctx->detail[0] != '\0') {
        c.setClipRect(mx + 16, my + 64, mw - 32, 34);
        c.setTextDatum(MC_DATUM);
        c.setTextColor(p.bright);
        c.drawString(ctx->detail, mx + mw / 2, my + 80, bodyFont);
        c.clearClipRect();
    } else {
        c.setTextDatum(MC_DATUM);
        c.setTextColor(uiSubtleTextCol(p));
        c.drawString("SYNCHRONOUS I/O IN PROGRESS", mx + mw / 2, my + 80, bodyFont);
    }

    uiDrawIcmProgressBar(c, mx + 24, my + 106, mw - 48, 12, 100U, false, 0U, p, p.primary);
}

} // namespace

void uiDrawBusyLockModal(const char* title, const char* detail) {
    s_uiBusyLockActive = true;
    if (!g_displayHw.isInitialized() || !g_displayHw.spriteReady() || g_displayHw.isPanelSleeping()) {
        return;
    }
    // Skip visible push while cold-boot / transition-ON reveal is still holding backlight at 0
    if (g_displayHw.isRevealPending() || g_displayHw.liveBacklightLevel() == 0U) {
        return;
    }

    BusyModalDrawCtx ctx{};
    ctx.pal    = icm2UiActivePalette();
    ctx.title  = (title && title[0] != '\0') ? title : "PLEASE WAIT...";
    ctx.detail = detail;

    FrameRenderTimings timings{};
    const uint32_t mask = g_displayHw.dirtyMaskForYRange(TOP_CROP_PIXELS, ICM_LCD_HEIGHT);
    (void)g_displayHw.renderDirtyStrips(mask, drawBusyLockStripCb, &ctx, timings);
    {
        Spi2Guard guard(false);
        g_displayHw.rawTft().waitDMA();
    }
}

void uiReleaseBusyLockModal() {
    s_uiBusyLockActive = false;
    s_uiBusyLockDirty  = true;
    icm2UiMarkAllDirty();
}

bool uiIsBusyLockActive() {
    return s_uiBusyLockActive;
}

bool uiConsumeBusyLockDirty() {
    if (!s_uiBusyLockDirty) return false;
    s_uiBusyLockDirty = false;
    return true;
}
