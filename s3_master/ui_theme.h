#ifndef S3_MASTER_UI_THEME_H
#define S3_MASTER_UI_THEME_H

#include <Arduino.h>
#include <LovyanGFX.hpp>
#include <stdint.h>

constexpr uint8_t THEME_PRESET_COUNT = 6U;

enum NavTouchColorId : uint8_t {
    NAV_TCOL_CURRENT      = 0, // Dynamically inherits active THEME -> COLOR
    NAV_TCOL_SAAB_GREEN   = 1,
    NAV_TCOL_AMBER        = 2,
    NAV_TCOL_ICE_BLUE     = 3,
    NAV_TCOL_RED          = 4,
    NAV_TCOL_WHITE        = 5,
    NAV_TCOL_CYAN         = 6,
    NAV_TCOL_VIOLET       = 7,
    NAV_TOUCH_COLOR_COUNT = 8
};

enum UiActionStyle : uint8_t {
    UI_ACT_STYLE_PRIMARY  = 0, // Solid active theme primary fill, onPrimary text
    UI_ACT_STYLE_ACCENT   = 1, // Elevated dark primary-tinted fill, primary border & text
    UI_ACT_STYLE_NEUTRAL  = 2, // Elevated card fill, hairline border, bright text
    UI_ACT_STYLE_SUCCESS  = 3, // Emerald dark fill + emerald border/text (solid emerald when armed)
    UI_ACT_STYLE_WARN     = 4, // Amber dark fill + amber border/text (solid amber when armed)
    UI_ACT_STYLE_DANGER   = 5, // Crimson dark fill + red border/text (solid crimson when armed)
    UI_ACT_STYLE_DISABLED = 6  // Muted recessed fill + dim border/text
};

struct NavAccentPalette {
    uint32_t primary;
    uint32_t bright;
    uint32_t dim;
    uint32_t onPrimary;
};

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
const char* navTouchColorName(uint8_t colorIdx);
NavAccentPalette resolveNavAccentPalette(uint8_t colorIdx, const UiThemePalette& activeThemePal);
bool loadTouchThemeNvs(bool& outSwipeMode, uint8_t& outTouchColorIdx);
bool saveTouchThemeNvs(bool swipeMode, uint8_t touchColorIdx);

// =============================================================================
// SHARED SETTINGS-STYLE SAAB ICM2 UI PRIMITIVES (STRIP-SAFE, ZERO ALLOCATION)
// =============================================================================
uint32_t uiBlendRgb(uint32_t a, uint32_t b, uint8_t t255);
uint32_t uiRecessedWellCol(const UiThemePalette& p);
uint32_t uiElevatedCardCol(const UiThemePalette& p, bool selected);
uint32_t uiSubtleTextCol(const UiThemePalette& p);
uint32_t uiFrameBorderCol(const UiThemePalette& p, uint8_t borderStyle, bool selected = false);
void     uiResolveLinkBadgeColors(uint8_t linkState, const UiThemePalette& p,
                                  uint32_t& outFill, uint32_t& outBorder, uint32_t& outText);
void     uiResolveActionBtnColors(UiActionStyle style, bool activeOrArmed, const UiThemePalette& p,
                                  uint32_t& outFill, uint32_t& outBorder, uint32_t& outText, uint32_t& outSub);

// Synchronous "WORKING..." / "PLEASE WAIT..." Saab Matte modal screen lock for SD I/O,
// directory scans, CIM .gbf CRC patching, and heavy synchronous GMLAN transfers.
// Draws the modal once (respecting y >= 15 bezel margin), calls tft.waitDMA(), pauses
// periodic background UI redraws while active, and marks dirty once upon release.
void     uiDrawBusyLockModal(const char* title, const char* detail = nullptr);
void     uiReleaseBusyLockModal();
bool     uiIsBusyLockActive();
bool     uiConsumeBusyLockDirty();

struct UiBusyLockScope {
    UiBusyLockScope(const char* title, const char* detail = nullptr) {
        uiDrawBusyLockModal(title, detail);
    }
    ~UiBusyLockScope() {
        uiReleaseBusyLockModal();
    }
    UiBusyLockScope(const UiBusyLockScope&) = delete;
    UiBusyLockScope& operator=(const UiBusyLockScope&) = delete;
};

// Lightweight strip-coordinate adapter for modules rendering directly into an LGFX_Sprite strip
// (such as usb_sd_app.cpp), providing identical method signatures to icm2_ui.cpp's StripCanvas.
class UiStripSpriteAdapter {
public:
    UiStripSpriteAdapter(LGFX_Sprite& sp, int16_t stripY, int16_t stripH, int16_t lcdW = 480)
        : sp_(sp), stripY_(stripY), stripH_(stripH), lcdW_(lcdW),
          clipY0_(stripY), clipY1_(static_cast<int16_t>(stripY + stripH)) {
        sp_.setTextSize(1.0f, 1.0f);
        sp_.setClipRect(0, 0, lcdW_, stripH_);
    }

    bool intersectsY(int y, int h) const {
        return !clipEmpty_ && (h > 0) && ((y + h) > clipY0_) && (y < clipY1_);
    }
    void setTextSize(float sx, float sy) { sp_.setTextSize(sx, sy); }
    void setTextDatum(lgfx::textdatum_t d) { sp_.setTextDatum(d); }
    void setTextDatum(uint8_t d) { sp_.setTextDatum(static_cast<lgfx::textdatum_t>(d)); }
    void setTextColor(uint32_t fg) { sp_.setTextColor(fg); }

    void setClipRect(int x, int y, int w, int h) {
        int cy0 = (y > stripY_) ? y : stripY_;
        int cy1 = ((y + h) < (stripY_ + stripH_)) ? (y + h) : (stripY_ + stripH_);
        int cx0 = (x > 0) ? x : 0;
        int cx1 = ((x + w) < lcdW_) ? (x + w) : lcdW_;
        if (cy1 <= cy0 || cx1 <= cx0) {
            clipEmpty_ = true;
            clipY0_ = 0;
            clipY1_ = 0;
            return;
        }
        clipEmpty_ = false;
        clipY0_ = static_cast<int16_t>(cy0);
        clipY1_ = static_cast<int16_t>(cy1);
        sp_.setClipRect(cx0, cy0 - stripY_, cx1 - cx0, cy1 - cy0);
    }

    void clearClipRect() {
        clipEmpty_ = false;
        clipY0_ = stripY_;
        clipY1_ = static_cast<int16_t>(stripY_ + stripH_);
        sp_.setClipRect(0, 0, lcdW_, stripH_);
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
        const int pad  = static_cast<int>(r) + 3;
        const int minY = ((y0 < y1) ? y0 : y1) - pad;
        const int maxY = ((y0 > y1) ? y0 : y1) + pad;
        if (!intersectsY(minY, maxY - minY + 1)) return;
        sp_.drawWideLine(x0, y0 - stripY_, x1, y1 - stripY_, r, col);
    }
    void drawWedgeLine(int x0, int y0, int x1, int y1, float r0, float r1, uint32_t col) {
        const float mr = (r0 > r1) ? r0 : r1;
        const int pad  = static_cast<int>(mr) + 3;
        const int minY = ((y0 < y1) ? y0 : y1) - pad;
        const int maxY = ((y0 > y1) ? y0 : y1) + pad;
        if (!intersectsY(minY, maxY - minY + 1)) return;
        sp_.drawWedgeLine(x0, y0 - stripY_, x1, y1 - stripY_, r0, r1, col);
    }
    void fillTriangle(int x0, int y0, int x1, int y1, int x2, int y2, uint32_t col) {
        const int minY = (y0 < y1) ? ((y0 < y2) ? y0 : y2) : ((y1 < y2) ? y1 : y2);
        const int maxY = (y0 > y1) ? ((y0 > y2) ? y0 : y2) : ((y1 > y2) ? y1 : y2);
        if (!intersectsY(minY, maxY - minY + 1)) return;
        sp_.fillTriangle(x0, y0 - stripY_, x1, y1 - stripY_, x2, y2 - stripY_, col);
    }
    int16_t textWidth(const char* text, const lgfx::IFont* font = nullptr) {
        if (!text || text[0] == '\0') return 0;
        if (font) sp_.setFont(font);
        return static_cast<int16_t>(sp_.textWidth(text));
    }
    void drawString(const char* text, int x, int y, const lgfx::IFont* font = nullptr) {
        if (clipEmpty_ || !text || text[0] == '\0') return;
        if ((y + 52) <= clipY0_ || (y - 52) >= clipY1_) return;
        if (font) sp_.setFont(font);
        sp_.drawString(text, x, y - stripY_);
    }

private:
    LGFX_Sprite& sp_;
    int16_t      stripY_;
    int16_t      stripH_;
    int16_t      lcdW_;
    int16_t      clipY0_;
    int16_t      clipY1_;
    bool         clipEmpty_ = false;
};

// Saab OEM vector horizontal caret / double-chevron (dir < 0 = '<', dir > 0 = '>')
template <typename Canvas>
inline void uiDrawSaabCaretH(Canvas& c, int cx, int cy, int dir, int halfH, uint32_t col, bool doubleWing = true) {
    if (!c.intersectsY(cy - halfH - 3, halfH * 2 + 7)) return;
    const int s     = (dir < 0) ? -1 : 1;
    const int spanX = (halfH * 7) / 10 + 2;
    const int tipX  = cx + s * (doubleWing ? (spanX / 2 + 2) : (spanX / 2));
    const int tailX = tipX - s * spanX;
    c.drawWedgeLine(tipX, cy, tailX, cy - halfH, 1.95f, 1.10f, col);
    c.drawWedgeLine(tipX, cy, tailX, cy + halfH, 1.95f, 1.10f, col);
    if (doubleWing && halfH >= 5) {
        const int inHalfH = (halfH * 55) / 100;
        const int inTipX  = tipX - s * ((spanX * 55) / 100 + 2);
        const int inTailX = inTipX - s * ((spanX * 65) / 100);
        c.drawWedgeLine(inTipX, cy, inTailX, cy - inHalfH, 1.15f, 0.70f, col);
        c.drawWedgeLine(inTipX, cy, inTailX, cy + inHalfH, 1.15f, 0.70f, col);
    }
}

// Saab OEM vector vertical caret / double-chevron (dir < 0 = '^' UP, dir > 0 = 'v' DOWN)
template <typename Canvas>
inline void uiDrawSaabCaretV(Canvas& c, int cx, int cy, int dir, int halfW, uint32_t col, bool doubleWing = true) {
    const int spanY = (halfW * 7) / 10 + 2;
    if (!c.intersectsY(cy - spanY - 4, spanY * 2 + 9)) return;
    const int s     = (dir < 0) ? -1 : 1;
    const int tipY  = cy + s * (doubleWing ? (spanY / 2 + 1) : (spanY / 2));
    const int tailY = tipY - s * spanY;
    c.drawWedgeLine(cx, tipY, cx - halfW, tailY, 2.00f, 1.10f, col);
    c.drawWedgeLine(cx, tipY, cx + halfW, tailY, 2.00f, 1.10f, col);
    if (doubleWing && halfW >= 5) {
        const int inHalfW = (halfW * 52) / 100;
        const int inTipY  = tipY - s * ((spanY * 58) / 100 + 2);
        const int inTailY = inTipY - s * ((spanY * 65) / 100);
        c.drawWedgeLine(cx, inTipY, cx - inHalfW, inTailY, 1.15f, 0.70f, col);
        c.drawWedgeLine(cx, inTipY, cx + inHalfW, inTailY, 1.15f, 0.70f, col);
    }
}

// Tactile matte Saab instrument caret keycap (vertical '^'/'v' when dirV != 0, else horizontal '<'/'>')
template <typename Canvas>
inline void uiDrawSaabCaretBtn(Canvas& c, int x, int y, int w, int h,
                               int dirV, int dirH, bool enabled, bool activeOrHeld,
                               bool onSelectedRow, const UiThemePalette& p, int r = 5) {
    if (w <= 0 || !c.intersectsY(y, h)) return;
    const uint32_t matteFace = !enabled
                                   ? (onSelectedRow ? 0x0D1115UL : uiBlendRgb(0x0B0F13UL, p.panel, 64U))
                                   : (activeOrHeld ? p.primary : uiBlendRgb(0x131920UL, p.panel, 84U));
    const uint32_t bdCol     = !enabled
                                   ? (onSelectedRow ? 0x263038UL : p.dim)
                                   : (activeOrHeld ? p.bright : (onSelectedRow ? 0x06080AUL : uiBlendRgb(p.line, p.primary, 96U)));
    const uint32_t caretCol  = !enabled
                                   ? (onSelectedRow ? 0x3A4652UL : p.dim)
                                   : (activeOrHeld ? p.onPrimary : p.primary);

    c.fillRoundRect(x, y, w, h, r, matteFace);
    if (enabled && !activeOrHeld && w > 10 && h > 8) {
        c.drawFastHLine(x + 3, y + 1, w - 6, uiBlendRgb(matteFace, p.bright, 20U));
        c.drawFastHLine(x + 3, y + h - 2, w - 6, 0x06080AUL);
    }
    c.drawRoundRect(x, y, w, h, r, bdCol);
    if (onSelectedRow && enabled && !activeOrHeld && w > 6 && h > 6) {
        c.drawRoundRect(x + 1, y + 1, w - 2, h - 2, (r > 1) ? (r - 1) : 1, uiBlendRgb(p.line, p.primary, 110U));
    }

    const int cx = x + w / 2;
    const int cy = y + h / 2;
    if (dirV != 0) {
        const int hw = (w >= 34) ? 7 : 5;
        uiDrawSaabCaretV(c, cx, cy, dirV, hw, caretCol, true);
    } else {
        const int hh = (h >= 26) ? 6 : 5;
        uiDrawSaabCaretH(c, cx, cy, dirH, hh, caretCol, true);
    }
}

// Authentic Saab matte charcoal ON / OFF instrument rocker switch with illuminated left indicator lens
template <typename Canvas>
inline void uiDrawSaabOnOffSwitch(Canvas& c, int x, int y, int w, int h,
                                  bool isOn, bool onSelectedRow,
                                  const UiThemePalette& p,
                                  const lgfx::IFont* font = &fonts::Font2, int r = 5,
                                  const char* onLabel = "ON", const char* offLabel = "OFF") {
    if (w <= 0 || !c.intersectsY(y, h)) return;
    const uint32_t matteHousing = isOn
                                      ? uiBlendRgb(0x11171DUL, p.card, 128U)
                                      : uiBlendRgb(0x0C1014UL, p.panel, 72U);
    const uint32_t outerRim     = onSelectedRow
                                      ? 0x050709UL
                                      : (isOn ? p.primary : uiBlendRgb(0x2B3540UL, p.line, 110U));
    const uint32_t innerRim     = isOn ? p.primary : uiBlendRgb(0x242D36UL, p.dim, 96U);
    const uint32_t txtCol       = isOn ? p.bright : uiSubtleTextCol(p);

    c.fillRoundRect(x, y, w, h, r, matteHousing);
    if (w > 10 && h > 10) {
        c.drawFastHLine(x + 3, y + 1, w - 6, uiBlendRgb(matteHousing, p.bright, isOn ? 24U : 12U));
        c.drawFastHLine(x + 3, y + h - 2, w - 6, 0x050709UL);
    }
    c.drawRoundRect(x, y, w, h, r, outerRim);
    if (onSelectedRow && w > 6 && h > 6) {
        c.drawRoundRect(x + 1, y + 1, w - 2, h - 2, (r > 1) ? (r - 1) : 1, innerRim);
    }

    // Saab NIGHTPANEL-style vertical indicator jewel bar on left of rocker
    const int ledX = x + 6;
    const int ledY = y + 5;
    const int ledW = 5;
    const int ledH = (h > 12) ? (h - 10) : 4;
    if (isOn) {
        c.fillRoundRect(ledX, ledY, ledW, ledH, 2, p.primary);
        if (ledH > 6) {
            c.drawFastVLine(ledX + 2, ledY + 2, ledH - 4, p.bright);
        }
    } else {
        c.fillRoundRect(ledX, ledY, ledW, ledH, 2, 0x070A0DUL);
        c.drawRoundRect(ledX, ledY, ledW, ledH, 2, 0x26303AUL);
    }

    const int lblCx = x + 12 + (w - 14) / 2;
    c.setTextDatum(MC_DATUM);
    c.setTextColor(txtCol);
    c.drawString(isOn ? (onLabel ? onLabel : "ON") : (offLabel ? offLabel : "OFF"), lblCx, y + h / 2, font);
}

template <typename Canvas>
inline void uiDrawIcmChevronRight(Canvas& c, int cx, int cy, int halfH, uint32_t col) {
    uiDrawSaabCaretH(c, cx, cy, +1, halfH, col, false);
}

template <typename Canvas>
inline void uiDrawIcmFrame(Canvas& c, int x, int y, int w, int h, int r,
                           const UiThemePalette& p, uint8_t borderStyle = 1U,
                           bool selected = false, uint32_t borderOverride = 0U) {
    if (w <= 0 || !c.intersectsY(y, h)) return;
    const uint32_t bc = (borderOverride != 0U) ? borderOverride : uiFrameBorderCol(p, borderStyle, selected);
    c.drawRoundRect(x, y, w, h, r, bc);
    if (borderStyle == 2U && w > 4 && h > 4) {
        c.drawRoundRect(x + 1, y + 1, w - 2, h - 2, (r > 1) ? (r - 1) : r, bc);
    }
}

template <typename Canvas>
inline void uiDrawIcmPillBadge(Canvas& c, int x, int y, int w, int h,
                               const char* text, uint32_t fillCol, uint32_t borderCol, uint32_t textCol,
                               const lgfx::IFont* font = &fonts::Font2, int r = 4) {
    if (w <= 0 || !c.intersectsY(y, h)) return;
    c.fillRoundRect(x, y, w, h, r, fillCol);
    c.drawRoundRect(x, y, w, h, r, borderCol);
    if (text && text[0] != '\0') {
        c.setTextDatum(MC_DATUM);
        c.setTextColor(textCol);
        c.drawString(text, x + w / 2, y + h / 2, font);
    }
}

template <typename Canvas>
inline void uiDrawIcmBusLinkPill(Canvas& c, int x, int y, int w, int h,
                                 const char* label, uint8_t linkState, const UiThemePalette& p) {
    uint32_t fillCol = 0U, bdCol = 0U, txtCol = 0U;
    uiResolveLinkBadgeColors(linkState, p, fillCol, bdCol, txtCol);
    uiDrawIcmPillBadge(c, x, y, w, h, label, fillCol, bdCol, txtCol, &fonts::Font2, 4);
}

// Unified SETTINGS-style header bar with top-left tactile navigation pill ("EXIT" or "< BACK"),
// crisp bottom accent rule, and clipped title leaving space for right-hand bus/mode pills.
template <typename Canvas>
inline void uiDrawIcmHeaderBar(Canvas& c, int subY, int subH, int lcdW,
                               int navX, int navW, const char* navLabel, bool navIsExit,
                               int titleX, int titleRightX, const char* title,
                               const UiThemePalette& p, uint8_t borderStyle,
                               const lgfx::IFont* titleFont) {
    if (!c.intersectsY(subY, subH)) return;
    const uint32_t hdrBg   = uiBlendRgb(0x0B0F13UL, p.panel, 132U);
    const uint32_t ruleCol = uiFrameBorderCol(p, borderStyle, false);
    c.fillRect(0, subY, lcdW, subH, hdrBg);
    c.drawFastHLine(0, subY + subH - 1, lcdW, ruleCol);
    if (borderStyle == 2U && subH > 4) {
        c.drawFastHLine(0, subY + subH - 2, lcdW, ruleCol);
    }

    // Matte Saab top-left navigation button (exact hitbox x = navX..navX+navW, y = subY..subY+subH)
    const int btnY = subY + 2;
    const int btnH = subH - 5;
    const uint32_t navFill = navIsExit ? uiBlendRgb(0x161D23UL, p.primary, 32U)
                                       : uiBlendRgb(0x131920UL, p.panel, 84U);
    const uint32_t navBd   = navIsExit ? p.primary : uiBlendRgb(0x2E3944UL, p.line, 128U);
    c.fillRoundRect(navX, btnY, navW, btnH, 4, navFill);
    if (navW > 10) {
        c.drawFastHLine(navX + 3, btnY + 1, navW - 6, uiBlendRgb(navFill, p.bright, 18U));
    }
    c.drawRoundRect(navX, btnY, navW, btnH, 4, navBd);

    const uint32_t navFg = navIsExit ? p.primary : p.bright;
    const bool hasBackWord = (!navLabel || strstr(navLabel, "BACK") != nullptr);
    uiDrawSaabCaretH(c, navX + 12, btnY + btnH / 2, -1, 5, p.primary, true);
    c.setTextDatum(MC_DATUM);
    c.setTextColor(navFg);
    c.drawString(navIsExit ? "EXIT" : (hasBackWord ? "BACK" : navLabel),
                 navX + 10 + (navW - 10) / 2, btnY + btnH / 2, &fonts::Font2);

    if (title && title[0] != '\0' && titleRightX > (titleX + 12)) {
        c.setClipRect(titleX, subY, titleRightX - titleX, subH - 1);
        c.setTextDatum(ML_DATUM);
        c.setTextColor(p.primary);
        c.drawString(title, titleX, subY + subH / 2, titleFont);
        c.clearClipRect();
    }
}

// 2x2 hub / grid tile card in refined Saab Matte design language:
// - Unselected: recessed matte Saab charcoal surface with crisp 1 px hairline frame
// - Selected: dark-tinted matte card fill + 3 px left accent bar in p.primary (NO blinding solid neon fill)
template <typename Canvas>
inline void uiDrawIcmTileCard(Canvas& c, int x, int y, int w, int h,
                              const UiThemePalette& p, uint8_t borderStyle,
                              bool selected, bool enabled,
                              const char* title, const char* subtitle,
                              const char* badgeText, uint32_t badgeFill, uint32_t badgeBd, uint32_t badgeFg,
                              const lgfx::IFont* titleFont, const lgfx::IFont* subFont = &fonts::Font2,
                              uint32_t accentOverride = 0U) {
    (void)borderStyle;
    if (w <= 0 || !c.intersectsY(y, h)) return;
    const int r = 5;
    const uint32_t hairline = uiBlendRgb(0x2D3843UL, p.line, 110U);
    const uint32_t barCol   = (accentOverride != 0U) ? accentOverride : p.primary;
    const bool matteSel     = selected && enabled;
    const uint32_t fillCol  = !enabled ? uiRecessedWellCol(p)
                            : (matteSel ? uiBlendRgb(uiBlendRgb(0x141D26UL, p.card, 128U), barCol, 32U)
                                        : uiBlendRgb(0x0E141AUL, p.panel, 84U));
    const uint32_t bdCol    = !enabled ? p.dim
                            : (matteSel ? uiBlendRgb(hairline, barCol, 136U)
                                        : ((accentOverride != 0U) ? uiBlendRgb(hairline, accentOverride, 80U) : hairline));

    c.fillRoundRect(x, y, w, h, r, fillCol);
    c.drawRoundRect(x, y, w, h, r, bdCol);
    if (enabled && (matteSel || accentOverride != 0U) && h > 14) {
        c.fillRoundRect(x + 3, y + 6, 3, h - 12, 1, barCol);
    }

    int badgeLeftX = x + w - 8;
    if (badgeText && badgeText[0] != '\0') {
        int bw = c.textWidth(badgeText, &fonts::Font0) + 12;
        if (bw < 36) bw = 36;
        if (bw > (w / 2)) bw = w / 2;
        const int bh = 16;
        const int bx = x + w - bw - 7;
        const int by = y + 6;
        uiDrawIcmPillBadge(c, bx, by, bw, bh, badgeText, badgeFill, badgeBd, badgeFg, &fonts::Font0, 3);
        badgeLeftX = bx - 6;
    }

    const int tx = x + ((enabled && (matteSel || accentOverride != 0U)) ? 13 : 10);
    const int titleMaxW = (h >= 62 ? (x + w - 10) : badgeLeftX) - tx;
    if (title && title[0] != '\0' && titleMaxW > 12) {
        const int ty = (subtitle && subtitle[0] != '\0')
                           ? ((h >= 68) ? (y + h / 2 - 5) : (y + h / 2 - 10))
                           : (y + h / 2);
        c.setClipRect(tx, y + 2, titleMaxW, h - 4);
        c.setTextDatum(ML_DATUM);
        c.setTextColor(!enabled ? p.dim : (matteSel ? p.bright : p.primary));
        c.drawString(title, tx, ty, titleFont);
        c.clearClipRect();
    }
    if (subtitle && subtitle[0] != '\0' && (x + w - 10 - tx) > 12) {
        const int sy = (h >= 68) ? (y + h - 14) : (y + h / 2 + 12);
        c.setClipRect(tx, y + 2, (x + w - 10) - tx, h - 4);
        c.setTextDatum(ML_DATUM);
        c.setTextColor(!enabled ? p.dim : uiSubtleTextCol(p));
        c.drawString(subtitle, tx, sy, subFont);
        c.clearClipRect();
    }
}

template <typename Canvas>
inline void uiDrawIcmRecessedPanel(Canvas& c, int x, int y, int w, int h,
                                   const UiThemePalette& p, const char* sectionTag = nullptr,
                                   uint32_t borderOverride = 0U, int r = 7) {
    if (w <= 0 || !c.intersectsY(y, h)) return;
    const uint32_t well = uiRecessedWellCol(p);
    const uint32_t bd   = (borderOverride != 0U) ? borderOverride : p.line;
    c.fillRoundRect(x, y, w, h, r, well);
    if (w > 12) {
        c.drawFastHLine(x + 5, y + 1, w - 10, 0x000000UL);
    }
    c.drawRoundRect(x, y, w, h, r, bd);
    if (sectionTag && sectionTag[0] != '\0') {
        c.setTextDatum(TL_DATUM);
        c.setTextColor(uiSubtleTextCol(p));
        c.drawString(sectionTag, x + 10, y + 5, &fonts::Font0);
    }
}

template <typename Canvas>
inline void uiDrawIcmProgressBar(Canvas& c, int x, int y, int w, int h,
                                 uint8_t pct0to100, bool indeterminate, uint8_t sweepPhase0to255,
                                 const UiThemePalette& p, uint32_t fillOverride = 0U) {
    if (w <= 4 || !c.intersectsY(y, h)) return;
    const int r = (h >= 12) ? 5 : 3;
    const uint32_t trackCol = uiRecessedWellCol(p);
    const uint32_t barCol   = (fillOverride != 0U) ? fillOverride : p.primary;
    const uint32_t hiCol    = uiBlendRgb(barCol, p.bright, 80U);
    c.fillRoundRect(x, y, w, h, r, trackCol);
    c.drawRoundRect(x, y, w, h, r, p.line);

    const int innerW = w - 4;
    const int innerH = h - 4;
    if (innerW <= 2 || innerH <= 1) return;

    if (indeterminate) {
        const int segW = (innerW * 30) / 100;
        const int travel = innerW - segW;
        // Triangle wave 0..255 -> smooth back-and-forth sweep
        const int tri = (sweepPhase0to255 < 128U) ? (sweepPhase0to255 * 2) : ((255 - sweepPhase0to255) * 2);
        const int sx = x + 2 + ((travel > 0) ? ((travel * tri) / 254) : 0);
        c.fillRoundRect(sx, y + 2, (segW > 6) ? segW : 6, innerH, (r > 1) ? (r - 1) : 1, barCol);
        if (innerH >= 5 && segW > 8) {
            c.drawFastHLine(sx + 2, y + 3, segW - 4, hiCol);
        }
    } else if (pct0to100 > 0U) {
        const uint8_t clamped = (pct0to100 > 100U) ? 100U : pct0to100;
        int fw = (innerW * static_cast<int>(clamped)) / 100;
        if (fw < 4) fw = 4;
        if (fw > innerW) fw = innerW;
        c.fillRoundRect(x + 2, y + 2, fw, innerH, (r > 1) ? (r - 1) : 1, barCol);
        if (innerH >= 5 && fw > 8) {
            c.drawFastHLine(x + 4, y + 3, fw - 4, hiCol);
        }
    }
}

template <typename Canvas>
inline void uiDrawIcmActionBtn(Canvas& c, int x, int y, int w, int h,
                               const char* label, const char* subLabel,
                               UiActionStyle style, bool activeOrArmed,
                               const UiThemePalette& p,
                               const lgfx::IFont* mainFont,
                               const lgfx::IFont* subFont = &fonts::Font0,
                               int r = 5) {
    if (w <= 0 || !c.intersectsY(y, h)) return;
    const int rad = (r > 6) ? 5 : r;
    uint32_t fillCol = 0U, bdCol = 0U, txtCol = 0U, subCol = 0U;
    uiResolveActionBtnColors(style, activeOrArmed, p, fillCol, bdCol, txtCol, subCol);

    c.fillRoundRect(x, y, w, h, rad, fillCol);
    if (w > 12 && h > 10 && style != UI_ACT_STYLE_DISABLED) {
        const uint32_t topBev = uiBlendRgb(fillCol, p.bright, activeOrArmed ? 30U : 16U);
        c.drawFastHLine(x + 4, y + 1, w - 8, topBev);
    }
    c.drawRoundRect(x, y, w, h, rad, bdCol);

    c.setTextDatum(MC_DATUM);
    if (subLabel && subLabel[0] != '\0') {
        c.setTextColor(txtCol);
        c.drawString(label ? label : "", x + w / 2, y + h / 2 - 7, mainFont);
        c.setTextColor(subCol);
        c.drawString(subLabel, x + w / 2, y + h / 2 + 11, subFont);
    } else if (label && label[0] != '\0') {
        c.setTextColor(txtCol);
        c.drawString(label, x + w / 2, y + h / 2, mainFont);
    }
}

// Unified 32 px Saab Matte Segmented Tab Bar across all multi-page custom apps:
// - Recessed dark track (uiRecessedWellCol), 1 px hairline border, g_font24 tab labels
// - Active tab renders dark-tinted elevated matte pill + 2 px p.primary underline
template <typename Canvas>
inline void uiDrawMatteSegmentedTabs(Canvas& c, int x, int y, int w, int h,
                                     const char* const* labels, int tabCount, int activeTab,
                                     const UiThemePalette& p,
                                     const lgfx::IFont* tabFont) {
    if (w <= 8 || tabCount <= 0 || !c.intersectsY(y, h)) return;
    const uint32_t trackCol = uiBlendRgb(0x10161CUL, p.panel, 84U);
    const uint32_t rimCol   = uiBlendRgb(0x2D3843UL, p.line, 110U);
    c.fillRoundRect(x, y, w, h, 5, trackCol);
    c.drawRoundRect(x, y, w, h, 5, rimCol);

    const int innerX = x + 2;
    const int innerW = w - 4;
    const int pillY  = y + 2;
    const int pillH  = (h > 4) ? (h - 4) : h;
    for (int i = 0; i < tabCount; ++i) {
        const int tx0  = innerX + (i * innerW) / tabCount;
        const int tx1  = innerX + ((i + 1) * innerW) / tabCount;
        const int tw   = tx1 - tx0;
        const bool act = (i == activeTab);
        if (act) {
            const uint32_t actFill = uiBlendRgb(0x18222CUL, p.card, 132U);
            const uint32_t actRim  = uiBlendRgb(rimCol, p.primary, 110U);
            c.fillRoundRect(tx0, pillY, tw, pillH, 4, actFill);
            c.drawRoundRect(tx0, pillY, tw, pillH, 4, actRim);
            if (tw > 10 && pillH > 4) {
                c.fillRect(tx0 + 4, pillY + pillH - 3, tw - 8, 2, p.primary);
            }
        } else if (i > 0 && i != (activeTab + 1) && pillH > 8) {
            c.drawFastVLine(tx0, pillY + 4, pillH - 8, rimCol);
        }
        if (labels && labels[i] && labels[i][0] != '\0' && tw > 10) {
            c.setClipRect(tx0 + 2, pillY, tw - 4, pillH);
            c.setTextDatum(MC_DATUM);
            c.setTextColor(act ? p.bright : uiSubtleTextCol(p));
            c.drawString(labels[i], tx0 + tw / 2, pillY + (pillH - (act ? 1 : 0)) / 2, tabFont);
            c.clearClipRect();
        }
    }
}

inline int uiHitTestMatteSegmentedTabs(int x, int y, int w, int h, int tabCount, int16_t px, int16_t py) {
    if (tabCount <= 0 || w <= 4) return -1;
    if (px < x || px > (x + w) || py < (y - 3) || py > (y + h + 3)) return -1;
    int idx = ((static_cast<int>(px) - x) * tabCount) / w;
    if (idx < 0) idx = 0;
    if (idx >= tabCount) idx = tabCount - 1;
    return idx;
}

// Upscale Saab Matte custom-app card list row (50-52 px):
// - Unselected: recessed matte surface + 1 px hairline divider (uiBlendRgb(0x2D3843UL, p.line, 110U))
// - Selected: refined dark-tinted matte card fill + 3 px left accent bar in p.primary (NO blinding solid p.primary block!)
// - Actively pressed: slightly brighter matte press tint while finger is down
template <typename Canvas>
inline void uiDrawIcmCardRow(Canvas& c, int x, int y, int w, int h,
                             const UiThemePalette& p, uint8_t borderStyle, bool selected,
                             const char* title, const char* subtitle,
                             const lgfx::IFont* titleFont, const lgfx::IFont* subFont,
                             const char* badgeText = nullptr,
                             uint32_t badgeFill = 0U, uint32_t badgeBorder = 0U, uint32_t badgeFg = 0U,
                             bool showChevron = false, uint32_t accentOverride = 0U,
                             int clipTopY = 0, int clipBotY = 320,
                             bool activePress = false,
                             const lgfx::IFont* switchOrValFont = nullptr) {
    (void)borderStyle;
    if (w <= 0 || !c.intersectsY(y, h + 2)) return;

    const uint32_t hairline = uiBlendRgb(0x2D3843UL, p.line, 110U);
    const uint32_t baseFill = activePress
                                  ? uiBlendRgb(0x1B2631UL, p.primary, 52U)
                                  : (selected
                                         ? uiBlendRgb(uiBlendRgb(0x131B23UL, p.card, 118U), p.primary, 28U)
                                         : uiBlendRgb(0x0E141AUL, p.panel, 76U));
    const uint32_t rimCol   = activePress
                                  ? p.primary
                                  : (selected ? uiBlendRgb(hairline, p.primary, 115U) : hairline);

    c.fillRoundRect(x, y, w, h, 5, baseFill);
    c.drawRoundRect(x, y, w, h, 5, rimCol);
    const uint32_t barCol = (selected || activePress) ? ((accentOverride != 0U) ? accentOverride : p.primary)
                                                      : accentOverride;
    if (barCol != 0U && h > 10) {
        c.fillRoundRect(x + 2, y + 5, 3, h - 10, 1, barCol);
    }

    int rightEdge = x + w - 8;
    if (showChevron) {
        uiDrawSaabCaretH(c, x + w - 12, y + h / 2, +1, 6, (selected || activePress) ? p.primary : uiSubtleTextCol(p), false);
        rightEdge -= 18;
    }

    if (badgeText && badgeText[0] != '\0') {
        const bool isOnWord      = (strcmp(badgeText, "ON") == 0);
        const bool isOffWord     = (strcmp(badgeText, "OFF") == 0);
        const bool isLedWord     = (strcmp(badgeText, "LED") == 0);
        const bool isHalogenWord = (strcmp(badgeText, "HALOGEN") == 0);
        if ((isOnWord || isOffWord || isLedWord || isHalogenWord) && !showChevron) {
            const bool customBulb = (isLedWord || isHalogenWord);
            const int swW = customBulb ? 98 : 68;
            const int swH = (h >= 38) ? 30 : (h - 8);
            const int swX = rightEdge - swW;
            const int swY = y + (h - swH) / 2;
            const lgfx::IFont* swFont = switchOrValFont ? switchOrValFont : subFont;
            uiDrawSaabOnOffSwitch(c, swX, swY, swW, swH,
                                  customBulb ? isLedWord : isOnWord,
                                  false, p, swFont, 5,
                                  customBulb ? "LED" : "ON",
                                  customBulb ? "HALOGEN" : "OFF");
            rightEdge = swX - 8;
        } else {
            const lgfx::IFont* pillFont = (switchOrValFont && strlen(badgeText) <= 12U) ? switchOrValFont : &fonts::Font2;
            const int tw = c.textWidth(badgeText, pillFont);
            int bw = tw + 16;
            if (bw < 48) bw = 48;
            if (bw > (w / 2)) bw = w / 2;
            const int bh = (h >= 44) ? ((pillFont == &fonts::Font2) ? 23 : 28) : (h - 10);
            const int bx = rightEdge - bw;
            const int by = (subtitle && subtitle[0] != '\0' && h >= 56) ? (y + 6) : (y + (h - bh) / 2);
            const uint32_t bf  = (badgeFill != 0U) ? badgeFill
                                                   : (isOnWord ? 0x092416UL : uiBlendRgb(0x10161CUL, p.panel, 84U));
            const uint32_t bbd = (badgeBorder != 0U) ? badgeBorder : (isOnWord ? 0x22DD66UL : hairline);
            const uint32_t bfg = (badgeFg != 0U) ? badgeFg : (isOnWord ? 0x30FF70UL : p.bright);
            uiDrawIcmPillBadge(c, bx, by, bw, bh, badgeText, bf, bbd, bfg, pillFont, 4);
            rightEdge = bx - 8;
        }
    }

    const int textX    = x + ((barCol != 0U) ? 13 : 11);
    const int textMaxW = rightEdge - textX;
    const int cy0      = (y > clipTopY) ? y : clipTopY;
    const int cy1      = ((y + h) < clipBotY) ? (y + h) : clipBotY;
    if (textMaxW <= 12 || cy1 <= cy0) return;

    const uint32_t titleCol = (selected || activePress) ? p.bright : p.primary;
    const uint32_t subCol   = uiSubtleTextCol(p);

    if (subtitle && subtitle[0] != '\0') {
        const int titleY = (h >= 50) ? (y + h / 2 - 10) : (y + h / 2 - 8);
        const int subY   = (h >= 50) ? (y + h / 2 + 13) : (y + h / 2 + 11);
        c.setClipRect(textX, cy0, textMaxW, cy1 - cy0);
        c.setTextDatum(ML_DATUM);
        c.setTextColor(titleCol);
        if (title && title[0] != '\0') {
            c.drawString(title, textX, titleY, titleFont);
        }
        const int subMaxW = (h >= 56 && !showChevron) ? ((x + w - 10) - textX) : textMaxW;
        c.setClipRect(textX, cy0, subMaxW, cy1 - cy0);
        c.setTextColor(subCol);
        c.drawString(subtitle, textX, subY, subFont);
        c.setClipRect(0, clipTopY, 480, clipBotY - clipTopY);
    } else if (title && title[0] != '\0') {
        c.setClipRect(textX, cy0, textMaxW, cy1 - cy0);
        c.setTextDatum(ML_DATUM);
        c.setTextColor(titleCol);
        c.drawString(title, textX, y + h / 2, titleFont);
        c.setClipRect(0, clipTopY, 480, clipBotY - clipTopY);
    }
}

template <typename Canvas>
inline void uiDrawIcmScrollbar(Canvas& c, int sbX, int topY, int visH, int totalH,
                               float scrollPx, int sbW, const UiThemePalette& p) {
    if (visH <= 12 || !c.intersectsY(topY, visH)) return;
    // Exact OEM ICM2 Main Menu rectangular scrollbar track & thumb
    c.drawRect(sbX, topY + 2, sbW, visH - 4, p.dim);
    if (totalH > visH && totalH > 0) {
        const int trackH = visH - 8;
        int thumbH = (visH * trackH) / totalH;
        if (thumbH < 18) thumbH = 18;
        if (thumbH > trackH) thumbH = trackH;
        const int maxScroll = totalH - visH;
        float ratio = (maxScroll > 0) ? (scrollPx / static_cast<float>(maxScroll)) : 0.0f;
        if (ratio < 0.0f) ratio = 0.0f;
        if (ratio > 1.0f) ratio = 1.0f;
        const int thumbY = topY + 4 + static_cast<int>(ratio * static_cast<float>(trackH - thumbH));
        c.fillRoundRect(sbX + 2, thumbY, sbW - 4, thumbH, 2, p.primary);
    } else {
        c.fillRoundRect(sbX + 2, topY + 4, sbW - 4, visH - 8, 2, p.dim);
    }
}

template <typename Canvas>
inline void uiDrawIcmConfirmModal(Canvas& c,
                                  int modalX, int modalY, int modalW, int modalH,
                                  const char* title, const char* line1, const char* line2,
                                  int cancelX, int okX, int btnY, int btnW, int btnH,
                                  const char* cancelLbl, const char* okLbl,
                                  UiActionStyle okStyle, bool cancelHi, bool okHi,
                                  uint8_t holdPct0to100, bool showHoldBar,
                                  const UiThemePalette& p, uint8_t borderStyle,
                                  const lgfx::IFont* titleFont,
                                  const lgfx::IFont* bodyFont,
                                  const lgfx::IFont* btnFont) {
    if (!c.intersectsY(modalY, modalH)) return;
    const int cx = modalX + modalW / 2;
    const uint32_t matteModal = uiBlendRgb(0x10161CUL, p.panel, 104U);
    c.fillRoundRect(modalX, modalY, modalW, modalH, 6, matteModal);
    if (modalW > 16) {
        c.drawFastHLine(modalX + 6, modalY + 1, modalW - 12, uiBlendRgb(matteModal, p.bright, 18U));
    }
    const uint32_t modalRim = (okStyle == UI_ACT_STYLE_DANGER)
                                  ? 0xE04448UL
                                  : uiBlendRgb(uiBlendRgb(0x2D3843UL, p.line, 110U), p.primary, 128U);
    c.drawRoundRect(modalX, modalY, modalW, modalH, 6, modalRim);

    c.setTextDatum(MC_DATUM);
    c.setTextColor((okStyle == UI_ACT_STYLE_DANGER) ? 0xFF4444UL : p.primary);
    if (title && title[0] != '\0') {
        c.drawString(title, cx, modalY + 30, titleFont);
    }
    c.drawFastHLine(modalX + 18, modalY + 54, modalW - 36, p.line);

    if (line1 && line1[0] != '\0') {
        c.setTextColor(p.bright);
        c.drawString(line1, cx, modalY + ((line2 && line2[0] != '\0') ? 78 : 94), bodyFont);
    }
    if (line2 && line2[0] != '\0') {
        c.setTextColor(uiSubtleTextCol(p));
        c.drawString(line2, cx, modalY + 104, &fonts::Font2);
    }

    if (showHoldBar) {
        const int barY = btnY - 18;
        uiDrawIcmProgressBar(c, modalX + 18, barY, modalW - 36, 10, holdPct0to100, false, 0U, p,
                             (okStyle == UI_ACT_STYLE_DANGER) ? 0xFF3838UL : p.primary);
    }

    uiDrawIcmActionBtn(c, cancelX, btnY, btnW, btnH, cancelLbl, nullptr,
                       cancelHi ? UI_ACT_STYLE_PRIMARY : UI_ACT_STYLE_NEUTRAL, cancelHi,
                       p, btnFont);
    uiDrawIcmActionBtn(c, okX, btnY, btnW, btnH, okLbl, nullptr,
                       okStyle, okHi, p, btnFont);
}

#endif // S3_MASTER_UI_THEME_H
