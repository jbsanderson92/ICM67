#ifndef S3_MASTER_UI_THEME_H
#define S3_MASTER_UI_THEME_H

#include <Arduino.h>
#include <stdint.h>

constexpr uint8_t THEME_PRESET_COUNT = 6U;

struct UiThemeConfig {
    int8_t   presetId;   // 0..5 = preset index, -1 = Custom
    uint16_t hueDeg;     // 0..359
    uint8_t  accentSat;  // 0..100
    uint8_t  bgLevel;    // 0..100
};

struct UiThemePalette {
    uint32_t bg;
    uint32_t panel;
    uint32_t card;
    uint32_t line;
    uint32_t dim;
    uint32_t primary;
    uint32_t bright;
    uint32_t onPrimary;
};

struct ThemePresetInfo {
    const char* name;
    const char* shortLabel;
    uint16_t    hueDeg;
    uint8_t     accentSat;
    uint8_t     bgLevel;
    uint32_t    swatchRgb;
};

extern const ThemePresetInfo kThemePresets[THEME_PRESET_COUNT];

UiThemeConfig makeStockSaabTheme();
UiThemeConfig makePresetTheme(uint8_t presetIdx);
uint32_t hsvToRgb24(uint16_t hueDeg, uint8_t satPct, uint8_t valPct);
void computeThemePalette(const UiThemeConfig& cfg, UiThemePalette& out);
bool loadThemeNvs(UiThemeConfig& out);
bool saveThemeNvs(const UiThemeConfig& cfg);
bool themesEqual(const UiThemeConfig& a, const UiThemeConfig& b);
const char* themeDisplayName(const UiThemeConfig& cfg);

#endif // S3_MASTER_UI_THEME_H
