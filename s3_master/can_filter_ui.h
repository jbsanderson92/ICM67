// =============================================================================
// can_filter_ui.h - USB & CAN LOGGER > ID FILTER touchscreen settings & live view
// -----------------------------------------------------------------------------
// UI FRAGMENT: #included by icm2_ui.cpp inside its anonymous namespace so it
// shares StripCanvas, VLW fonts, ICM2 SETTINGS widgets, and theme palette.
// =============================================================================
#ifndef S3_MASTER_CAN_FILTER_UI_FRAGMENT_H
#define S3_MASTER_CAN_FILTER_UI_FRAGMENT_H

struct CanFilterUiState {
    uint8_t  tab         = 0U;   // 0 = PRESETS, 1 = HEX KEYPAD, 2 = LIVE STREAM
    uint8_t  presetBus   = ICM_BUS_PBUS;
    uint8_t  keypadBus   = ICM_BUS_PBUS;
    char     hexBuf[4]   = "245";
    uint8_t  hexLen      = 3U;
    uint16_t chipPage    = 0U;
    uint32_t bodyHash    = 0U;
};

CanFilterUiState s_cfUi{};

constexpr int CF_TOP_Y       = UI_SUB_BODY_TOP + 3;   // 46 (under 28 px y=15..43 < BACK matte bar)
constexpr int CF_TOP_H       = 26;                    // 46..72
constexpr int CF_TAB_Y       = CF_TOP_Y + CF_TOP_H + 3; // 75
constexpr int CF_TAB_H       = 30;                    // 75..105 (Saab Matte segmented tab bar)
constexpr int CF_BODY_Y      = CF_TAB_Y + CF_TAB_H + 3; // 108
constexpr int CF_BODY_H      = 132;                   // 108..240 <= UI_BODY_BOT (242)

bool cfParseKeypadId(uint16_t& outId) {
    if (s_cfUi.hexLen == 0U || s_cfUi.hexBuf[0] == '\0') return false;
    char* endP = nullptr;
    const unsigned long v = strtoul(s_cfUi.hexBuf, &endP, 16);
    if (!endP || endP == s_cfUi.hexBuf || v > 0x7FFUL) return false;
    outId = static_cast<uint16_t>(v);
    return true;
}

struct CfChipItem {
    uint8_t  busId;
    uint16_t canId;
};

size_t cfCollectSelectedChips(const CanLogFilterConfig& cfg, CfChipItem* out, size_t maxItems) {
    size_t n = 0U;
    for (uint16_t id = 0U; id <= 0x7FFU && n < maxItems; ++id) {
        if (canLogFilterConfigHasId(cfg, ICM_BUS_PBUS, id)) {
            out[n++] = { ICM_BUS_PBUS, id };
        }
    }
    for (uint16_t id = 0U; id <= 0x7FFU && n < maxItems; ++id) {
        if (canLogFilterConfigHasId(cfg, ICM_BUS_IBUS, id)) {
            out[n++] = { ICM_BUS_IBUS, id };
        }
    }
    return n;
}

uint32_t canFilterUiComputeHash(uint32_t nowMs) {
    CanLogFilterConfig cfg{};
    canLogFilterGetConfig(cfg);
    uint32_t h = 2166136261UL;
    h = fnvHash(h, s_cfUi.tab);
    h = fnvHash(h, s_cfUi.presetBus);
    h = fnvHash(h, s_cfUi.keypadBus);
    h = fnvHash(h, s_cfUi.chipPage);
    h = fnvHashStr(h, s_cfUi.hexBuf);
    h = fnvHash(h, cfg.busScope);
    h = fnvHash(h, cfg.filterMode);
    h = fnvHash(h, cfg.applyToUsb ? 1U : 0U);
    for (size_t i = 0U; i < 64U; ++i) {
        h = fnvHash(h, cfg.pbusMask[i]);
        h = fnvHash(h, cfg.ibusMask[i]);
    }
    if (s_cfUi.tab == 2U) {
        CanLiveMonitorSnapshot live{};
        canLogFilterGetLiveSnapshot(live);
        h = fnvHash(h, live.matchedPbus);
        h = fnvHash(h, live.matchedIbus);
        h = fnvHash(h, live.filteredDrops);
        h = fnvHash(h, live.frameCount);
        if (live.frameCount > 0U) {
            h = fnvHash(h, live.frames[0].ts_ms);
            h = fnvHash(h, live.frames[0].can_id);
        }
        (void)nowMs;
    }
    h = fnvHash(h, g_ui.themeSeq);
    return h;
}

void drawCanLoggerFilterScreen(StripCanvas& c, const VehicleStateSnapshot& st) {
    (void)st;
    const UiThemePalette& p = g_ui.pal;
    CanLogFilterConfig cfg{};
    canLogFilterGetConfig(cfg);
    c.setTextSize(1.0f, 1.0f);

    // 1. Top Control Row: Bus Scope | Filter Mode | USB Stream Apply
    if (c.intersectsY(CF_TOP_Y, CF_TOP_H)) {
        const char* busTxt = (cfg.busScope == CAN_FILT_BUS_PBUS_ONLY) ? "BUS: P-BUS ONLY"
                           : (cfg.busScope == CAN_FILT_BUS_IBUS_ONLY) ? "BUS: I-BUS ONLY"
                                                                      : "BUS: BOTH P+I";
        const UiActionStyle busSt = (cfg.busScope == CAN_FILT_BUS_BOTH) ? UI_ACT_STYLE_NEUTRAL : UI_ACT_STYLE_ACCENT;
        uiDrawIcmActionBtn(c, 8, CF_TOP_Y, 150, CF_TOP_H, busTxt, nullptr,
                           busSt, cfg.busScope != CAN_FILT_BUS_BOTH, p, &fonts::Font2, &fonts::Font0, 5);

        const bool isWl = (cfg.filterMode == CAN_FILT_MODE_WHITELIST);
        const uint16_t totSel = static_cast<uint16_t>(
            canLogFilterConfigCountBus(cfg, ICM_BUS_PBUS) + canLogFilterConfigCountBus(cfg, ICM_BUS_IBUS));
        char modeTxt[32];
        if (isWl) {
            snprintf(modeTxt, sizeof(modeTxt), "SELECTED IDs (%u)", static_cast<unsigned>(totSel));
        } else {
            snprintf(modeTxt, sizeof(modeTxt), "MODE: LOG ALL TRAFFIC");
        }
        uiDrawIcmActionBtn(c, 163, CF_TOP_Y, 196, CF_TOP_H, modeTxt, nullptr,
                           isWl ? UI_ACT_STYLE_PRIMARY : UI_ACT_STYLE_NEUTRAL, isWl, p, &fonts::Font2, &fonts::Font0, 5);

        uiDrawIcmActionBtn(c, 364, CF_TOP_Y, 108, CF_TOP_H,
                           cfg.applyToUsb ? "USB: FILT ON" : "USB: ALL", nullptr,
                           cfg.applyToUsb ? UI_ACT_STYLE_ACCENT : UI_ACT_STYLE_NEUTRAL,
                           cfg.applyToUsb, p, &fonts::Font2, &fonts::Font0, 5);
    }

    // 2. Unified 32 px Saab Matte Segmented Tab Bar: PRESETS | HEX KEYPAD | LIVE STREAM
    if (c.intersectsY(CF_TAB_Y, CF_TAB_H)) {
        static const char* const kTabs[3] = { "PRESETS", "HEX KEYPAD", "LIVE STREAM" };
        uiDrawMatteSegmentedTabs(c, 8, CF_TAB_Y, ICM_LCD_WIDTH - 16, CF_TAB_H,
                                 kTabs, 3, static_cast<int>(s_cfUi.tab), p, &g_font24);
    }

    if (!c.intersectsY(CF_BODY_Y, CF_BODY_H)) return;

    // 3A. Tab 0: Saab 9-3 Quick-Toggle Presets (6 P-Bus + 6 I-Bus)
    if (s_cfUi.tab == 0U) {
        const int subY = CF_BODY_Y + 1;
        if (c.intersectsY(subY, 22)) {
            const uint16_t nP = canLogFilterConfigCountBus(cfg, ICM_BUS_PBUS);
            const uint16_t nI = canLogFilterConfigCountBus(cfg, ICM_BUS_IBUS);
            char pLbl[24], iLbl[24];
            snprintf(pLbl, sizeof(pLbl), "P-BUS PRESETS (%u)", static_cast<unsigned>(nP));
            snprintf(iLbl, sizeof(iLbl), "I-BUS PRESETS (%u)", static_cast<unsigned>(nI));

            const bool pSel = (s_cfUi.presetBus == ICM_BUS_PBUS);
            uiDrawIcmPillBadge(c, 8, subY, 146, 22, pLbl,
                               pSel ? 0x092416UL : uiRecessedWellCol(p),
                               pSel ? COL_EMERALD : p.line,
                               pSel ? COL_EMERALD : uiSubtleTextCol(p), &fonts::Font2, 4);
            uiDrawIcmPillBadge(c, 160, subY, 146, 22, iLbl,
                               !pSel ? 0x281B06UL : uiRecessedWellCol(p),
                               !pSel ? COL_AMBER : p.line,
                               !pSel ? COL_AMBER : uiSubtleTextCol(p), &fonts::Font2, 4);

            uiDrawIcmActionBtn(c, 376, subY, 96, 22, "CLEAR ALL", nullptr,
                               UI_ACT_STYLE_DANGER, false, p, &fonts::Font2, &fonts::Font0, 4);
        }

        const size_t totalPr = canLogFilterPresetCount();
        int slot = 0;
        for (size_t idx = 0U; idx < totalPr && slot < 6; ++idx) {
            const SaabCanPreset* pr = canLogFilterGetPreset(idx);
            if (!pr || pr->busId != s_cfUi.presetBus) continue;
            const int col = slot % 2;
            const int row = slot / 2;
            const int bx  = 8 + col * 236;
            const int by  = CF_BODY_Y + 25 + row * 34;
            const int bw  = 228;
            const int bh  = 32;
            slot++;
            if (!c.intersectsY(by, bh)) continue;

            const bool on = canLogFilterConfigPresetActive(cfg, idx);
            const uint32_t accCol = (pr->busId == ICM_BUS_PBUS) ? COL_EMERALD : COL_AMBER;
            const uint32_t bg     = on ? uiBlendRgb(uiBlendRgb(0x131B23UL, p.card, 118U), accCol, 28U)
                                       : uiBlendRgb(0x10161CUL, p.panel, 84U);
            const uint32_t bd     = on ? accCol : uiBlendRgb(0x2D3843UL, p.line, 110U);
            c.fillRoundRect(bx, by, bw, bh, 5, bg);
            c.drawRoundRect(bx, by, bw, bh, 5, bd);
            c.fillRoundRect(bx + 2, by + 5, 3, bh - 10, 1, on ? accCol : p.dim);

            c.setClipRect(bx + 9, by + 1, bw - 54, bh - 2);
            c.setTextDatum(ML_DATUM);
            c.setTextColor(on ? p.bright : p.primary);
            c.drawString(pr->label, bx + 9, by + bh / 2, &g_font24);
            c.clearClipRect();

            uiDrawIcmPillBadge(c, bx + bw - 42, by + 6, 36, 20,
                               on ? "ON" : "OFF",
                               on ? (pr->busId == ICM_BUS_PBUS ? 0x092412UL : 0x2A1C06UL) : uiRecessedWellCol(p),
                               on ? accCol : p.line,
                               on ? accCol : uiSubtleTextCol(p),
                               &fonts::Font2, 4);
        }
        return;
    }

    // 3B. Tab 1: Exact Custom Hex CAN ID Keypad + Active Whitelist Chips
    if (s_cfUi.tab == 1U) {
        const int inY = CF_BODY_Y + 1;
        uint16_t parsedId = 0U;
        const bool idValid = cfParseKeypadId(parsedId);
        const bool idActive = idValid && canLogFilterConfigHasId(cfg, s_cfUi.keypadBus, parsedId);

        if (c.intersectsY(inY, 28)) {
            const bool isP = (s_cfUi.keypadBus == ICM_BUS_PBUS);
            uiDrawIcmPillBadge(c, 8, inY, 78, 28,
                               isP ? "P-BUS" : "I-BUS",
                               isP ? 0x092416UL : 0x2A1C06UL,
                               isP ? COL_EMERALD : COL_AMBER,
                               isP ? COL_EMERALD : COL_AMBER,
                               &g_font24, 5);

            uiDrawIcmRecessedPanel(c, 90, inY, 106, 28, p, nullptr,
                                   idValid ? (idActive ? COL_EMERALD : p.primary) : COL_RED, 5);
            char hexDisp[16];
            snprintf(hexDisp, sizeof(hexDisp), "0x%s%s",
                     s_cfUi.hexLen ? s_cfUi.hexBuf : "---",
                     (s_cfUi.hexLen < 3U) ? "_" : "");
            c.setTextDatum(ML_DATUM);
            c.setTextColor(idValid ? p.bright : COL_AMBER);
            c.drawString(hexDisp, 98, inY + 14, &g_font24);
            if (idActive) {
                c.fillCircle(186, inY + 14, 4, COL_EMERALD);
            }

            uiDrawIcmActionBtn(c, 200, inY, 44, 28, "<-", nullptr,
                               UI_ACT_STYLE_NEUTRAL, false, p, &g_font24, &fonts::Font0, 5);
            uiDrawIcmActionBtn(c, 248, inY, 45, 28, "CLR", nullptr,
                               UI_ACT_STYLE_NEUTRAL, false, p, &fonts::Font2, &fonts::Font0, 5);
        }

        // 8x2 Hex Keypad (0..7, 8..F)
        static const char kHexKeys[16] = {
            '0','1','2','3','4','5','6','7',
            '8','9','A','B','C','D','E','F'
        };
        for (int r = 0; r < 2; ++r) {
            const int ky = CF_BODY_Y + 31 + r * 31;
            if (!c.intersectsY(ky, 29)) continue;
            for (int col = 0; col < 8; ++col) {
                const int kx = 8 + col * 36;
                char kl[2] = { kHexKeys[r * 8 + col], '\0' };
                const uint32_t face = uiBlendRgb(0x131920UL, p.panel, 96U);
                c.fillRoundRect(kx, ky, 33, 29, 5, face);
                c.drawFastHLine(kx + 4, ky + 1, 25, uiBlendRgb(face, p.bright, 22U));
                c.drawRoundRect(kx, ky, 33, 29, 5, p.line);
                c.setTextDatum(MC_DATUM);
                c.setTextColor(p.bright);
                c.drawString(kl, kx + 16, ky + 14, &g_font24);
            }
        }

        // Bottom Keypad Action Row: ADD ID | REMOVE | CLEAR ALL
        const int actY = CF_BODY_Y + 95;
        if (c.intersectsY(actY, 31)) {
            uiDrawIcmActionBtn(c, 8, actY, 91, 31, "ADD", nullptr,
                               idValid ? UI_ACT_STYLE_SUCCESS : UI_ACT_STYLE_DISABLED,
                               idValid && !idActive, p, &g_font24, &fonts::Font0, 5);
            uiDrawIcmActionBtn(c, 104, actY, 91, 31, "DEL", nullptr,
                               (idValid && idActive) ? UI_ACT_STYLE_WARN : UI_ACT_STYLE_NEUTRAL,
                               idValid && idActive, p, &g_font24, &fonts::Font0, 5);
            uiDrawIcmActionBtn(c, 200, actY, 93, 31, "CLR ALL", nullptr,
                               UI_ACT_STYLE_DANGER, false, p, &g_font24, &fonts::Font0, 5);
        }

        // Right Active Whitelist Panel (x=299..472, w=173, y=CF_BODY_Y+1, h=125)
        const int wx = 299, wy = CF_BODY_Y + 1, ww = 173, wh = 126;
        if (c.intersectsY(wy, wh)) {
            uiDrawIcmRecessedPanel(c, wx, wy, ww, wh, p, nullptr, 0U, 6);
            EXT_RAM_BSS_ATTR static CfChipItem s_chips[128];
            const size_t nChips = cfCollectSelectedChips(cfg, s_chips, 128U);
            const size_t totalPages = (nChips == 0U) ? 1U : ((nChips + 7U) / 8U);
            if (s_cfUi.chipPage >= totalPages) s_cfUi.chipPage = 0U;

            char hdrBuf[28];
            snprintf(hdrBuf, sizeof(hdrBuf), "ACTIVE IDs (%u)", static_cast<unsigned>(nChips));
            c.setTextDatum(ML_DATUM);
            c.setTextColor(p.primary);
            c.drawString(hdrBuf, wx + 7, wy + 11, &fonts::Font2);

            if (totalPages > 1U) {
                uiDrawIcmPillBadge(c, wx + ww - 52, wy + 3, 22, 17, "<", p.card, p.line, p.bright, &fonts::Font2, 3);
                uiDrawIcmPillBadge(c, wx + ww - 26, wy + 3, 22, 17, ">", p.card, p.line, p.bright, &fonts::Font2, 3);
            }
            c.drawFastHLine(wx + 6, wy + 22, ww - 12, p.line);

            if (nChips == 0U) {
                c.setTextDatum(MC_DATUM);
                c.setTextColor(uiSubtleTextCol(p));
                c.drawString("0 IDs SELECTED", wx + ww / 2, wy + 68, &fonts::Font2);
                c.drawString("ENTER HEX + ADD ID", wx + ww / 2, wy + 88, &fonts::Font0);
            } else {
                const size_t base = static_cast<size_t>(s_cfUi.chipPage) * 8U;
                for (size_t k = 0U; k < 8U && (base + k) < nChips; ++k) {
                    const CfChipItem& it = s_chips[base + k];
                    const int cc = static_cast<int>(k % 2U);
                    const int cr = static_cast<int>(k / 2U);
                    const int cx = wx + 6 + cc * 82;
                    const int cy = wy + 25 + cr * 24;
                    const bool isP = (it.busId == ICM_BUS_PBUS);
                    const bool sel = idValid && (s_cfUi.keypadBus == it.busId) && (parsedId == it.canId);
                    char cTxt[16];
                    snprintf(cTxt, sizeof(cTxt), "%c:%03X", isP ? 'P' : 'I', static_cast<unsigned>(it.canId));
                    uiDrawIcmPillBadge(c, cx, cy, 79, 21, cTxt,
                                       sel ? p.primary : (isP ? 0x082014UL : 0x241806UL),
                                       sel ? p.bright  : (isP ? COL_EMERALD : COL_AMBER),
                                       sel ? p.onPrimary : (isP ? COL_EMERALD : COL_AMBER),
                                       &fonts::Font2, 4);
                }
            }
        }
        return;
    }

    // 3C. Tab 2: Live Filtered Frame Stream Monitor
    {
        const int lx = 8, ly = CF_BODY_Y + 1, lw = ICM_LCD_WIDTH - 16, lh = 126;
        uiDrawIcmRecessedPanel(c, lx, ly, lw, lh, p, nullptr, 0U, 6);
        CanLiveMonitorSnapshot live{};
        canLogFilterGetLiveSnapshot(live);

        if (c.intersectsY(ly, 24)) {
            char statBuf[64];
            snprintf(statBuf, sizeof(statBuf), "PASS  P:%lu   I:%lu     FILTERED OUT:%lu",
                     static_cast<unsigned long>(live.matchedPbus),
                     static_cast<unsigned long>(live.matchedIbus),
                     static_cast<unsigned long>(live.filteredDrops));
            c.setTextDatum(ML_DATUM);
            c.setTextColor(p.primary);
            c.drawString(statBuf, lx + 10, ly + 12, &fonts::Font2);

            uiDrawIcmActionBtn(c, lx + lw - 72, ly + 3, 66, 19, "CLEAR", nullptr,
                               UI_ACT_STYLE_NEUTRAL, false, p, &fonts::Font2, &fonts::Font0, 4);
            c.drawFastHLine(lx + 8, ly + 24, lw - 16, p.line);
        }

        if (live.frameCount == 0U) {
            c.setTextDatum(MC_DATUM);
            c.setTextColor(uiSubtleTextCol(p));
            c.drawString("WAITING FOR MATCHING CAN TRAFFIC...", lx + lw / 2, ly + 72, &g_font24);
            char sub[64];
            canLogFilterFormatBadge(sub, sizeof(sub));
            c.drawString(sub, lx + lw / 2, ly + 100, &fonts::Font2);
        } else {
            const uint8_t rows = (live.frameCount > 6U) ? 6U : live.frameCount;
            for (uint8_t r = 0U; r < rows; ++r) {
                const int ry = ly + 27 + static_cast<int>(r) * 17;
                if (!c.intersectsY(ry, 17)) continue;
                const CanLiveFrameEntry& f = live.frames[r];
                const bool isP = (f.bus_id != ICM_BUS_IBUS);
                char dataHex[28] = "";
                size_t pos = 0U;
                for (uint8_t b = 0U; b < f.dlc && b < 8U; ++b) {
                    pos += static_cast<size_t>(snprintf(dataHex + pos, sizeof(dataHex) - pos,
                                                        "%s%02X", (b == 0U) ? "" : " ", f.data[b]));
                }
                char rowTxt[64];
                snprintf(rowTxt, sizeof(rowTxt), "%s  0x%03X  [%u]  %s",
                         isP ? "P-BUS" : "I-BUS",
                         static_cast<unsigned>(f.can_id),
                         static_cast<unsigned>(f.dlc),
                         dataHex);
                c.setTextDatum(TL_DATUM);
                c.setTextColor(isP ? COL_EMERALD : COL_AMBER);
                c.drawString(rowTxt, lx + 10, ry, &fonts::Font2);
            }
        }
    }
}

void tapCanLoggerFilterScreen(int16_t x, int16_t y, const VehicleStateSnapshot& st) {
    // 1. Top Control Row
    if (y >= CF_TOP_Y && y <= (CF_TOP_Y + CF_TOP_H)) {
        if (x >= 8 && x <= 158) {
            const uint8_t nextScope = static_cast<uint8_t>((canLogFilterGetBusScope() + 1U) % 3U);
            canLogFilterSetBusScope(nextScope, true);
            if (st.loggingMode != LOG_OFF) {
                const SdLoggingMode m = (nextScope == CAN_FILT_BUS_PBUS_ONLY) ? LOG_PBUS
                                      : (nextScope == CAN_FILT_BUS_IBUS_ONLY) ? LOG_IBUS
                                                                              : LOG_BOTH;
                sendLoggingMode(m);
            }
            showToast((nextScope == CAN_FILT_BUS_PBUS_ONLY) ? "FILTER: P-BUS ONLY"
                    : (nextScope == CAN_FILT_BUS_IBUS_ONLY) ? "FILTER: I-BUS ONLY"
                                                            : "FILTER: BOTH BUSES");
        } else if (x >= 163 && x <= 359) {
            const uint8_t nextMode = (canLogFilterGetMode() == CAN_FILT_MODE_ALL)
                                         ? CAN_FILT_MODE_WHITELIST
                                         : CAN_FILT_MODE_ALL;
            canLogFilterSetMode(nextMode, true);
            showToast((nextMode == CAN_FILT_MODE_WHITELIST) ? "SELECTED IDs ONLY" : "LOG ALL TRAFFIC");
        } else if (x >= 364 && x <= 472) {
            const bool nextUsb = !canLogFilterAppliesToUsb();
            canLogFilterSetApplyToUsb(nextUsb, true);
            showToast(nextUsb ? "USB STREAM: FILTERED" : "USB STREAM: UNFILTERED");
        }
        markDirtyAll();
        return;
    }

    // 2. Sub-Tabs
    const int hitTab = uiHitTestMatteSegmentedTabs(8, CF_TAB_Y, ICM_LCD_WIDTH - 16, CF_TAB_H, 3, x, y);
    if (hitTab >= 0) {
        s_cfUi.tab = static_cast<uint8_t>(hitTab);
        markDirtyBody();
        return;
    }

    if (y < CF_BODY_Y || y > (CF_BODY_Y + CF_BODY_H)) return;

    // 3A. Tab 0: Saab 9-3 Presets
    if (s_cfUi.tab == 0U) {
        const int subY = CF_BODY_Y + 1;
        if (y >= subY && y <= (subY + 23)) {
            if (x >= 8 && x <= 154) {
                s_cfUi.presetBus = ICM_BUS_PBUS;
                markDirtyBody();
            } else if (x >= 160 && x <= 306) {
                s_cfUi.presetBus = ICM_BUS_IBUS;
                markDirtyBody();
            } else if (x >= 376 && x <= 472) {
                if (canLogFilterTotalSelectedIds() == 0U) {
                    showToast("WHITELIST ALREADY EMPTY");
                } else {
                    openConfirm(UI_CONFIRM_CAN_FILT_CLR, UI_ACT_CAN_FILT_CLR, "CLEAR CAN WHITELIST");
                }
            }
            return;
        }

        const size_t totalPr = canLogFilterPresetCount();
        int slot = 0;
        for (size_t idx = 0U; idx < totalPr && slot < 6; ++idx) {
            const SaabCanPreset* pr = canLogFilterGetPreset(idx);
            if (!pr || pr->busId != s_cfUi.presetBus) continue;
            const int col = slot % 2;
            const int row = slot / 2;
            const int bx  = 8 + col * 236;
            const int by  = CF_BODY_Y + 25 + row * 34;
            slot++;
            if (x >= bx && x <= (bx + 228) && y >= by && y <= (by + 32)) {
                const bool nowOn = canLogFilterTogglePreset(idx, true);
                char msg[32];
                snprintf(msg, sizeof(msg), "%.18s: %s", pr->label, nowOn ? "ON" : "OFF");
                showToast(msg, 1200UL);
                markDirtyAll();
                return;
            }
        }
        return;
    }

    // 3B. Tab 1: Hex ID Keypad + Active Whitelist Chips
    if (s_cfUi.tab == 1U) {
        const int inY = CF_BODY_Y + 1;
        if (y >= inY && y <= (inY + 28) && x <= 295) {
            if (x >= 8 && x <= 86) {
                s_cfUi.keypadBus = (s_cfUi.keypadBus == ICM_BUS_PBUS) ? ICM_BUS_IBUS : ICM_BUS_PBUS;
                markDirtyBody();
            } else if (x >= 200 && x <= 244) {
                if (s_cfUi.hexLen > 0U) {
                    s_cfUi.hexLen--;
                    s_cfUi.hexBuf[s_cfUi.hexLen] = '\0';
                    markDirtyBody();
                }
            } else if (x >= 248 && x <= 293) {
                s_cfUi.hexLen    = 0U;
                s_cfUi.hexBuf[0] = '\0';
                markDirtyBody();
            }
            return;
        }

        // Hex digit keys 0..F
        static const char kHexKeys[16] = {
            '0','1','2','3','4','5','6','7',
            '8','9','A','B','C','D','E','F'
        };
        for (int r = 0; r < 2; ++r) {
            const int ky = CF_BODY_Y + 31 + r * 31;
            if (y >= ky && y <= (ky + 29) && x >= 8 && x <= 293) {
                const int col = (x - 8) / 36;
                if (col >= 0 && col < 8 && (x - 8 - col * 36) <= 33) {
                    const char ch = kHexKeys[r * 8 + col];
                    if (s_cfUi.hexLen >= 3U) {
                        // Start fresh 3-digit entry when full so typing a new ID is fast
                        s_cfUi.hexBuf[0] = ch;
                        s_cfUi.hexBuf[1] = '\0';
                        s_cfUi.hexLen    = 1U;
                    } else {
                        s_cfUi.hexBuf[s_cfUi.hexLen++] = ch;
                        s_cfUi.hexBuf[s_cfUi.hexLen]   = '\0';
                    }
                    uint16_t checkId = 0U;
                    if (s_cfUi.hexLen == 3U && !cfParseKeypadId(checkId)) {
                        // > 0x7FF (11-bit CAN max): clamp first nibble or warn
                        s_cfUi.hexLen--;
                        s_cfUi.hexBuf[s_cfUi.hexLen] = '\0';
                        showToast("11-BIT MAX IS 0x7FF", 1200UL);
                    }
                    markDirtyBody();
                }
                return;
            }
        }

        // ADD ID / REMOVE / CLEAR ALL
        const int actY = CF_BODY_Y + 95;
        if (y >= actY && y <= (actY + 32) && x <= 295) {
            uint16_t id = 0U;
            const bool ok = cfParseKeypadId(id);
            if (x >= 8 && x <= 99) {
                if (!ok) {
                    showToast("ENTER 0x000..0x7FF");
                } else {
                    canLogFilterAddId(s_cfUi.keypadBus, id, true);
                    char msg[32];
                    snprintf(msg, sizeof(msg), "ADDED %s 0x%03X",
                             (s_cfUi.keypadBus == ICM_BUS_PBUS) ? "P-BUS" : "I-BUS",
                             static_cast<unsigned>(id));
                    showToast(msg, 1300UL);
                    markDirtyAll();
                }
            } else if (x >= 104 && x <= 195) {
                if (!ok) {
                    showToast("SELECT ID TO REMOVE");
                } else {
                    canLogFilterRemoveId(s_cfUi.keypadBus, id, true);
                    char msg[32];
                    snprintf(msg, sizeof(msg), "REMOVED %s 0x%03X",
                             (s_cfUi.keypadBus == ICM_BUS_PBUS) ? "P-BUS" : "I-BUS",
                             static_cast<unsigned>(id));
                    showToast(msg, 1300UL);
                    markDirtyAll();
                }
            } else if (x >= 200 && x <= 293) {
                if (canLogFilterTotalSelectedIds() == 0U) {
                    showToast("WHITELIST ALREADY EMPTY");
                } else {
                    openConfirm(UI_CONFIRM_CAN_FILT_CLR, UI_ACT_CAN_FILT_CLR, "CLEAR CAN WHITELIST");
                }
            }
            return;
        }

        // Right Active Whitelist Chips
        const int wx = 299, wy = CF_BODY_Y + 1, ww = 173;
        if (x >= wx && x <= (wx + ww)) {
            CanLogFilterConfig cfg{};
            canLogFilterGetConfig(cfg);
            EXT_RAM_BSS_ATTR static CfChipItem s_chips[128];
            const size_t nChips = cfCollectSelectedChips(cfg, s_chips, 128U);
            const size_t totalPages = (nChips == 0U) ? 1U : ((nChips + 7U) / 8U);
            if (totalPages > 1U && y >= wy && y <= (wy + 22)) {
                if (x >= (wx + ww - 54) && x <= (wx + ww - 29)) {
                    s_cfUi.chipPage = static_cast<uint16_t>((s_cfUi.chipPage + totalPages - 1U) % totalPages);
                    markDirtyBody();
                } else if (x >= (wx + ww - 28)) {
                    s_cfUi.chipPage = static_cast<uint16_t>((s_cfUi.chipPage + 1U) % totalPages);
                    markDirtyBody();
                }
                return;
            }
            const size_t base = static_cast<size_t>(s_cfUi.chipPage) * 8U;
            for (size_t k = 0U; k < 8U && (base + k) < nChips; ++k) {
                const int cc = static_cast<int>(k % 2U);
                const int cr = static_cast<int>(k / 2U);
                const int cx = wx + 6 + cc * 82;
                const int cy = wy + 26 + cr * 26;
                if (x >= cx && x <= (cx + 79) && y >= cy && y <= (cy + 23)) {
                    const CfChipItem& it = s_chips[base + k];
                    s_cfUi.keypadBus = it.busId;
                    snprintf(s_cfUi.hexBuf, sizeof(s_cfUi.hexBuf), "%03X", static_cast<unsigned>(it.canId));
                    s_cfUi.hexLen = 3U;
                    markDirtyBody();
                    return;
                }
            }
        }
        return;
    }

    // 3C. Tab 2: Live Stream Monitor
    {
        const int lx = 8, ly = CF_BODY_Y + 1, lw = ICM_LCD_WIDTH - 16;
        if (x >= (lx + lw - 76) && x <= (lx + lw) && y >= ly && y <= (ly + 25)) {
            canLogFilterResetLiveCounters();
            showToast("LIVE MONITOR CLEARED", 1000UL);
            markDirtyBody();
        }
    }
}

#endif // S3_MASTER_CAN_FILTER_UI_FRAGMENT_H
