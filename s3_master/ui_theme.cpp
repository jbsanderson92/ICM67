#include "ui_theme.h"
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
    outTouchColorIdx = (col < NAV_TOUCH_COLOR_COUNT) ? col : NAV_TCOL_CURRENT;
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
    prefs.putUChar("tcolor", (touchColorIdx < NAV_TOUCH_COLOR_COUNT) ? touchColorIdx : NAV_TCOL_CURRENT);
    prefs.end();
    return true;
}
