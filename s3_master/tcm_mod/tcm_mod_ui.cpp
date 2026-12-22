// =============================================================================
// tcm_mod_ui.cpp - Standalone TCM Mod 4-Tab 480x320 Touchscreen UI Fragment
// -----------------------------------------------------------------------------
// #included inside icm2_ui.cpp's anonymous namespace. All private helpers use
// the "tmui" prefix so there are zero symbol collisions.
// =============================================================================

enum TmuiTab : uint8_t {
    TMUI_TAB_QUICK  = 0,
    TMUI_TAB_CURVES = 1,
    TMUI_TAB_FILES  = 2,
    TMUI_TAB_ECU    = 3
};

struct TcmModUiState {
    uint8_t  tab             = TMUI_TAB_QUICK;
    bool     useMph          = true;
    bool     unitsSeeded     = false;

    // Tab 1: Quick Mod (top [ DEFAULT ] + 9 tuning rows + Allow >330 Nm + bottom [ DEFAULT ] = 12 rows)
    uint8_t  quickRowSel     = 0U;   // 0..11
    bool     defaultModalOpen= false;

    // Tab 2: 2D Curves & Point Inspector
    uint8_t  curveGroup      = TCM_CGRP_NORMAL; // 0=NORMAL, 1=SPORT, 2=TCC
    uint8_t  curveIdx        = 0U;   // 0..7 for shift, 0..5 for TCC (G3..5 Lk, G3..5 Un)
    uint8_t  pointIdx        = 8U;   // 0..16 active throttle breakpoint
    char     clampFeedback[28] = "CLAMPS OK";
    bool     clampTriggered  = false;

    // Tab 3: Files & Backups
    int      fileSelIdx      = 0;

    // Tab 4: ECU & Flash 2-step confirmation modal + 2-tap clear/reset arms
    uint32_t clearDtcArmMs   = 0UL;
    uint32_t resetAdaptArmMs = 0UL;
    bool     flashModalOpen  = false;
    bool     flashArmed      = false;
    uint32_t flashArmUntilMs = 0UL;
    bool     flashHolding    = false;
    uint32_t flashHoldStartMs= 0UL;

    // Hold-to-repeat state for Tab 1 & Tab 2 [-]/[+] steppers
    bool     holdActive      = false;
    uint8_t  holdKind        = 0U;   // 1 = Quick stepper, 2 = Curve point Y, 3 = Curve pt index
    uint8_t  holdRow         = 0U;
    int8_t   holdDir         = 0;
    uint32_t holdNextMs      = 0UL;
    bool     holdFired       = false;

    // Narrow dirty-tracking caches (never markDirtyAll on 20 Hz telemetry jitter)
    char     lastRibStr[96]  = "";
    uint32_t lastEcuCardHash = 0UL;
    char     titleBuf[36]    = "TCM ADJUSTMENTS";
};

TcmModUiState* s_tmuiPtr = nullptr;
TcmModUiState& tmui() {
    if (!s_tmuiPtr) {
        void* p = heap_caps_calloc(1U, sizeof(TcmModUiState), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        if (!p) p = heap_caps_calloc(1U, sizeof(TcmModUiState), MALLOC_CAP_8BIT);
        if (p) s_tmuiPtr = new (p) TcmModUiState();
    }
    static TcmModUiState* s_fb = nullptr;
    if (!s_tmuiPtr && !s_fb) s_fb = new TcmModUiState();
    return s_tmuiPtr ? *s_tmuiPtr : *s_fb;
}

// ---- Geometry Constants (480x320, UI_SUB_BODY_TOP=43 .. UI_BODY_BOT=242, Dock=244..290) ----
constexpr int TMUI_TAB_Y        = UI_SUB_BODY_TOP + 2; // 45
constexpr int TMUI_TAB_H        = 32;                  // 45..77 (Unified 32 px Saab Matte Segmented Tab Bar)
constexpr int TMUI_TAB_X0       = 6;
constexpr int TMUI_TAB_BAR_W    = ICM_LCD_WIDTH - 12;  // 468

constexpr int TMUI_SUBBAR_Y     = TMUI_TAB_Y + TMUI_TAB_H + 3; // 80 (used on CURVES & ECU tabs)
constexpr int TMUI_SUBBAR_H     = 26;                          // 80..106

constexpr int TMUI_QUICK_LIST_Y = TMUI_TAB_Y + TMUI_TAB_H + 3; // 80 (preset bar removed; full 161 px list!)
constexpr int TMUI_QUICK_VIS_H  = UI_BODY_BOT - TMUI_QUICK_LIST_Y - 1; // 161
constexpr int TMUI_QUICK_ROW_H  = 50;                                  // 50 px Saab Matte card rows
constexpr int TMUI_QUICK_ROWS   = 12; // [0]=DEFAULT, [1..9]=params, [10]=Allow >330 Nm, [11]=DEFAULT

constexpr int TMUI_FILES_CARD_Y = 80;
constexpr int TMUI_FILES_CARD_H = 52;  // 80..132
constexpr int TMUI_FILES_LIST_Y = 135;
constexpr int TMUI_FILES_VIS_H  = UI_BODY_BOT - TMUI_FILES_LIST_Y - 1; // 106
constexpr int TMUI_FILES_ROW_H  = 50;                                  // 50 px Saab Matte card rows

constexpr int TMUI_PLOT_X       = 8;
constexpr int TMUI_PLOT_Y       = 109;
constexpr int TMUI_PLOT_W       = ICM_LCD_WIDTH - 16; // 464
constexpr int TMUI_PLOT_H       = 104;                // 109..213
constexpr int TMUI_INSP_Y       = 215;
constexpr int TMUI_INSP_H       = 25;                 // 215..240

// Center footer dock between [<] (x=6..82) and [>] (x=398..474), above toast pills (y=296)
constexpr int TMUI_DOCK_X       = FOOT_BACK_X + FOOT_BACK_W + 8; // 90
constexpr int TMUI_DOCK_R       = FOOT_NEXT_X - 8;               // 390
constexpr int TMUI_DOCK_W       = TMUI_DOCK_R - TMUI_DOCK_X;     // 300
constexpr int TMUI_DOCK_Y       = FOOT_BTN_Y;                    // 244
constexpr int TMUI_DOCK_H       = (FOOT_BTN_H < 46) ? FOOT_BTN_H : 46;

constexpr uint32_t TMUI_FLASH_ARM_MS  = 8000UL;
constexpr uint32_t TMUI_FLASH_HOLD_MS = 2000UL;

bool tmuiHit(int16_t x, int16_t y, int rx, int ry, int rw, int rh) {
    return x >= rx && x <= (rx + rw) && y >= ry && y <= (ry + rh);
}

void tmuiDrawPillBtn(StripCanvas& c, int x, int y, int w, int h, const char* txt,
                     uint32_t fillCol, uint32_t bdCol, uint32_t fgCol,
                     const lgfx::IFont* font = &fonts::Font2, bool activeGlow = false) {
    if (w <= 0 || !c.intersectsY(y, h)) return;
    const UiThemePalette& p = g_ui.pal;
    const uint32_t hairline = uiBlendRgb(0x2D3843UL, p.line, 110U);
    const bool isLoudPrimary = (fillCol == p.primary);
    const uint32_t matteFill = isLoudPrimary
                                   ? uiBlendRgb(uiBlendRgb(0x162029UL, p.card, 128U), p.primary, 52U)
                                   : uiBlendRgb(0x10161CUL, fillCol, 156U);
    const uint32_t matteRim  = isLoudPrimary
                                   ? uiBlendRgb(hairline, p.primary, 168U)
                                   : uiBlendRgb(hairline, bdCol, activeGlow ? 160U : 112U);
    const uint32_t matteFg   = isLoudPrimary ? p.bright : fgCol;

    c.fillRoundRect(x, y, w, h, 5, matteFill);
    if (w > 12 && h > 10) {
        c.drawFastHLine(x + 4, y + 1, w - 8, uiBlendRgb(matteFill, p.bright, activeGlow ? 26U : 14U));
    }
    c.drawRoundRect(x, y, w, h, 5, matteRim);
    if ((activeGlow || isLoudPrimary) && w > 12 && h >= 22) {
        c.fillRect(x + 5, y + h - 3, w - 10, 2, isLoudPrimary ? p.primary : bdCol);
    }
    c.setTextDatum(MC_DATUM);
    c.setTextColor(matteFg);
    c.drawString(txt, x + w / 2, y + h / 2, font);
}

// ---- Screen Queries ----------------------------------------------------------
bool tcmModUiIsScreen(ScreenId scr) {
    return scr == SCR_TCM_MOD_MAIN;
}

bool tcmModUiModalActive() {
    return tmui().flashModalOpen || tmui().defaultModalOpen;
}

bool tcmModUiCapturesNav(ScreenId scr) {
    return (scr == SCR_TCM_MOD_MAIN) && (tmui().flashModalOpen || tmui().defaultModalOpen || tcmModFlashLocked());
}

bool tcmModUiBackLocked(ScreenId scr) {
    return (scr == SCR_TCM_MOD_MAIN) && tcmModFlashLocked();
}

bool tcmModUiKeepAwake(ScreenId scr) {
    return (scr == SCR_TCM_MOD_MAIN) && (tcmModJobRunning() || tmui().flashModalOpen);
}

const char* tcmModUiTitle(ScreenId scr) {
    (void)scr;
    return "TCM ADJUSTMENTS";
}

void tcmModUiStartRoot(const VehicleStateSnapshot& st) {
    TcmModUiState& u = tmui();
    if (!u.unitsSeeded) {
        u.useMph      = st.tempUnitF || (g_ui.unitModeIdx != 0U);
        u.unitsSeeded = true;
    }
    u.tab              = TMUI_TAB_QUICK;
    u.flashModalOpen   = false;
    u.defaultModalOpen = false;
    u.flashArmed       = false;
    u.flashHolding     = false;
    u.holdActive       = false;
    u.lastRibStr[0]    = '\0';
    u.lastEcuCardHash  = 0UL;
    (void)tcmModWs();
    (void)tcmModAutoLoadInitial();
    curFrame().selectedIdx = 0;
    curFrame().scrollPx    = 0.0f;
}

int tcmModUiItemCount(ScreenId scr) {
    if (scr != SCR_TCM_MOD_MAIN) return 0;
    const TcmModUiState& u = tmui();
    if (u.tab == TMUI_TAB_QUICK) return TMUI_QUICK_ROWS;
    if (u.tab == TMUI_TAB_FILES) {
        TcmModWorkspace* ws = tcmModWs();
        return (ws && ws->fileCount > 0U) ? static_cast<int>(ws->fileCount) : 1;
    }
    return 0;
}

int tcmModUiRowHeight(ScreenId scr) {
    if (scr != SCR_TCM_MOD_MAIN) return ROW_H;
    return (tmui().tab == TMUI_TAB_FILES) ? TMUI_FILES_ROW_H : TMUI_QUICK_ROW_H;
}

int tcmModUiListVisH(ScreenId scr) {
    if (scr != SCR_TCM_MOD_MAIN) return 120;
    return (tmui().tab == TMUI_TAB_FILES) ? TMUI_FILES_VIS_H : TMUI_QUICK_VIS_H;
}

// ---- Curve & Stepper Mutation Helpers ---------------------------------------
uint32_t tmuiCurrentCurveOffset(const TcmModWorkspace* ws, uint8_t grp, uint8_t cIdx) {
    if (!ws) return TCM_OFF_SHIFT_NORM_A;
    if (grp == TCM_CGRP_SPORT) {
        return TCM_OFF_SHIFT_SPORT_0 + static_cast<uint32_t>(cIdx % 8U) * TCM_CURVE_BYTES;
    }
    if (grp == TCM_CGRP_TCC) {
        const uint8_t sub = cIdx % 6U;
        const uint8_t rawIdx = (sub < 3U) ? static_cast<uint8_t>(2U + sub) : static_cast<uint8_t>(7U + (sub - 3U));
        return TCM_OFF_TCC_PRIMARY + static_cast<uint32_t>(rawIdx) * TCM_CURVE_BYTES;
    }
    return TCM_OFF_SHIFT_NORM_A + static_cast<uint32_t>(cIdx % 8U) * TCM_CURVE_BYTES;
}

const char* tmuiCurveShortName(uint8_t grp, uint8_t cIdx) {
    static const char* const kShiftNames[8] = {
        "1->2 UP", "2->3 UP", "3->4 UP", "4->5 UP",
        "5->4 DN", "4->3 DN", "3->2 DN", "2->1 DN"
    };
    static const char* const kTccNames[6] = {
        "G3 LOCK", "G4 LOCK", "G5 LOCK",
        "G3 UNLK", "G4 UNLK", "G5 UNLK"
    };
    if (grp == TCM_CGRP_TCC) return kTccNames[cIdx % 6U];
    return kShiftNames[cIdx % 8U];
}

uint8_t tmuiCurveSourceGear1To5(uint8_t grp, uint8_t cIdx) {
    if (grp == TCM_CGRP_TCC) {
        return static_cast<uint8_t>(3U + ((cIdx % 6U) % 3U)); // G3, G4, G5
    }
    const uint8_t k = cIdx % 8U;
    return (k < 4U) ? static_cast<uint8_t>(k + 1U) : static_cast<uint8_t>((7U - k) + 1U);
}

bool tmuiQuickRowIsStepper(uint8_t row) {
    return (row >= 1U && row <= 6U) || (row == 8U) || (row == 9U);
}

void tmuiRequestResetAllToDefault() {
    TcmModWorkspace* ws = tcmModWs();
    TcmModUiState& u = tmui();
    if (!ws || !ws->calLoaded) {
        showToast("LOAD A 64KB CAL FIRST");
        return;
    }
    if (tcmModIsModified()) {
        u.defaultModalOpen = true;
        markDirtyAll();
        return;
    }
    char msg[64] = "";
    (void)tcmModResetToDefaultInRam(msg, sizeof(msg));
    showToast("ALREADY AT STOCK DEFAULT", 1400UL);
    markDirtyBody();
}

void tmuiSnapQuickRowToDefault(uint8_t row) {
    TcmModWorkspace* ws = tcmModWs();
    if (!ws || !ws->calLoaded) {
        showToast("LOAD A 64KB CAL FIRST");
        return;
    }
    TcmModParams stk{};
    tcmInitStockParams(stk, ws->baseCal);
    const uint16_t maxTq = ws->allowOver330Nm ? 360U : 330U;
    if (stk.torqueCapLowNm > maxTq)  stk.torqueCapLowNm  = maxTq;
    if (stk.torqueCapHighNm > maxTq) stk.torqueCapHighNm = maxTq;

    TcmModParams next = ws->params;
    bool changed = false;
    switch (row) {
        case 1U: if (next.cruiseShiftPct != 0)              { next.cruiseShiftPct = 0; changed = true; } break;
        case 2U: if (next.sportShiftPct != 0)               { next.sportShiftPct = 0; changed = true; } break;
        case 3U: if (next.wotShiftRpm != 0U)                { next.wotShiftRpm = 0U; changed = true; } break;
        case 4U: if (next.torqueCapLowNm != stk.torqueCapLowNm)   { next.torqueCapLowNm = stk.torqueCapLowNm; changed = true; } break;
        case 5U: if (next.torqueCapHighNm != stk.torqueCapHighNm) { next.torqueCapHighNm = stk.torqueCapHighNm; changed = true; } break;
        case 6U: if (next.tccLockOffsetKph != 0)            { next.tccLockOffsetKph = 0; changed = true; } break;
        case 8U: if (next.sentronicFloorPct != 0)           { next.sentronicFloorPct = 0; changed = true; } break;
        case 9U: if (next.maxRpmCap != stk.maxRpmCap)       { next.maxRpmCap = stk.maxRpmCap; if (next.wotShiftRpm > next.maxRpmCap) next.wotShiftRpm = next.maxRpmCap; changed = true; } break;
        default: break;
    }
    if (!changed) {
        showToast("ROW ALREADY AT DEFAULT", 1100UL);
        return;
    }
    char msg[64] = "";
    (void)tcmModCommitEditedParams(next, nullptr, nullptr, msg, sizeof(msg));
    showToast("ROW RESET TO DEFAULT", 1200UL);
    markDirtyBody();
}

void tmuiStepQuickRow(uint8_t row, int dir) {
    TcmModWorkspace* ws = tcmModWs();
    if (!ws || !ws->calLoaded) {
        showToast("LOAD A 64KB CAL FIRST");
        return;
    }
    if (row == 0U || row == 11U) {
        tmuiRequestResetAllToDefault();
        return;
    }

    TcmModParams next = ws->params;
    const uint16_t maxTq = ws->allowOver330Nm ? 360U : 330U;
    bool changed = false;

    switch (row) {
        case 1U: { // Cruise Shift (0-50%): -15% .. +25%
            const int v = constrain(static_cast<int>(next.cruiseShiftPct) + dir, -15, 25);
            if (v != next.cruiseShiftPct) { next.cruiseShiftPct = static_cast<int8_t>(v); changed = true; }
            break;
        }
        case 2U: { // Sport Shift (0-60%): -10% .. +30%
            const int v = constrain(static_cast<int>(next.sportShiftPct) + dir, -10, 30);
            if (v != next.sportShiftPct) { next.sportShiftPct = static_cast<int8_t>(v); changed = true; }
            break;
        }
        case 3U: { // WOT Shift RPM (70-100%): STOCK (0) or 5800 .. 6400 RPM (50 RPM steps)
            int cur = static_cast<int>(next.wotShiftRpm);
            if (cur == 0) {
                cur = (dir > 0) ? 5950 : 5850;
            } else {
                cur += dir * 50;
                if (cur < 5800) cur = 0; // step below 5800 returns to STOCK WOT
                if (cur > 6400) cur = 6400;
            }
            if (static_cast<uint16_t>(cur) != next.wotShiftRpm) {
                next.wotShiftRpm = static_cast<uint16_t>(cur);
                if (next.wotShiftRpm > next.maxRpmCap) next.maxRpmCap = next.wotShiftRpm;
                changed = true;
            }
            break;
        }
        case 4U: { // 1st/2nd Torque Cap: 280 .. 330 Nm (or 360 Nm when Allow >330 Nm is ON)
            const int rawTarget = static_cast<int>(next.torqueCapLowNm) + dir * 10;
            if (!ws->allowOver330Nm && rawTarget > 330) {
                showToast("AW55 RATED 330 Nm (SEE BOTTOM TOGGLE)", 1600UL);
            }
            const int v = constrain(rawTarget, 280, static_cast<int>(maxTq));
            if (static_cast<uint16_t>(v) != next.torqueCapLowNm) {
                next.torqueCapLowNm = static_cast<uint16_t>(v);
                changed = true;
            }
            break;
        }
        case 5U: { // 3rd-5th Torque Cap: 300 .. 330 Nm (or 360 Nm when Allow >330 Nm is ON)
            const int rawTarget = static_cast<int>(next.torqueCapHighNm) + dir * 10;
            if (!ws->allowOver330Nm && rawTarget > 330) {
                showToast("AW55 RATED 330 Nm (SEE BOTTOM TOGGLE)", 1600UL);
            }
            const int v = constrain(rawTarget, 300, static_cast<int>(maxTq));
            if (static_cast<uint16_t>(v) != next.torqueCapHighNm) {
                next.torqueCapHighNm = static_cast<uint16_t>(v);
                changed = true;
            }
            break;
        }
        case 6U: { // TCC Lockup (3rd-5th): -15 .. +15 km/h
            const int v = constrain(static_cast<int>(next.tccLockOffsetKph) + dir, -15, 15);
            if (v != next.tccLockOffsetKph) { next.tccLockOffsetKph = static_cast<int8_t>(v); changed = true; }
            break;
        }
        case 7U: { // Sync Aux TCC toggle
            next.syncAuxTcc = !next.syncAuxTcc;
            changed = true;
            break;
        }
        case 8U: { // Sentronic Min Speed: Stock (0%) .. -25%
            const int v = constrain(static_cast<int>(next.sentronicFloorPct) + dir, -25, 0);
            if (v != next.sentronicFloorPct) { next.sentronicFloorPct = static_cast<int8_t>(v); changed = true; }
            break;
        }
        case 9U: { // Mechanical Redline Ceiling: 5800 .. 6400 RPM (50 RPM steps)
            const int v = constrain(static_cast<int>(next.maxRpmCap) + dir * 50, 5800, 6400);
            if (static_cast<uint16_t>(v) != next.maxRpmCap) {
                next.maxRpmCap = static_cast<uint16_t>(v);
                if (next.wotShiftRpm > next.maxRpmCap) next.wotShiftRpm = next.maxRpmCap;
                changed = true;
            }
            break;
        }
        case 10U: { // Allow >330 Nm (Max 360 Nm) advanced toggle for built AW55-50SN
            ws->allowOver330Nm = !ws->allowOver330Nm;
            if (!ws->allowOver330Nm) {
                if (next.torqueCapLowNm > 330U)  { next.torqueCapLowNm  = 330U; changed = true; }
                if (next.torqueCapHighNm > 330U) { next.torqueCapHighNm = 330U; changed = true; }
            }
            showToast(ws->allowOver330Nm ? "MAX TORQUE: 360 Nm (BUILT)" : "SAFE TORQUE CAP: 330 Nm", 1600UL);
            if (!changed) {
                markDirtyBody();
                return;
            }
            break;
        }
        default:
            break;
    }

    if (!changed) return;
    next.preset = TCM_PRESET_CUSTOM;

    char msg[64] = "";
    if (!tcmModCommitEditedParams(next, nullptr, nullptr, msg, sizeof(msg))) {
        showToast(msg[0] ? msg : "EDIT BLOCKED", 2000UL);
    }
    markDirtyBody();
}

void tmuiStepCurvePoint(int dir) {
    TcmModWorkspace* ws = tcmModWs();
    TcmModUiState& u = tmui();
    if (!ws || !ws->calLoaded) {
        showToast("LOAD A 64KB CAL FIRST");
        return;
    }

    const uint32_t cOff = tmuiCurrentCurveOffset(ws, u.curveGroup, u.curveIdx);
    TcmDecodedCurve before{};
    tcmDecodeCurve(ws->workCal, ws->baseCal, cOff, before);
    if (before.count == 0U) return;
    if (u.pointIdx >= before.count) u.pointIdx = static_cast<uint8_t>(before.count - 1U);

    if (before.isSentinel[u.pointIdx]) {
        strncpy(u.clampFeedback, "SENTINEL >=5200 LOCKED", sizeof(u.clampFeedback) - 1U);
        u.clampTriggered = true;
        showToast("DISABLED SENTINEL (>=5200) LOCKED", 1500UL);
        markDirtyBody();
        return;
    }

    const uint16_t oldY = before.yNout[u.pointIdx];
    // Step ~1.0 km/h (21 N_out) in KM/H mode or ~1.0 mph (33 N_out) in MPH mode
    const int16_t stepNout = static_cast<int16_t>(dir * (u.useMph ? 33 : 21));

    TcmPointOverrides nextOv = ws->overrides;
    int16_t* cell = nullptr;
    if (u.curveGroup == TCM_CGRP_SPORT) {
        cell = &nextOv.sportDelta[u.curveIdx % 8U][u.pointIdx];
    } else if (u.curveGroup == TCM_CGRP_TCC) {
        cell = &nextOv.tccDelta[u.curveIdx % 6U][u.pointIdx];
    } else {
        cell = &nextOv.normDelta[u.curveIdx % 8U][u.pointIdx];
    }

    const int16_t prevDelta = *cell;
    const int nextDelta = constrain(static_cast<int>(prevDelta) + static_cast<int>(stepNout), -2400, 2400);
    *cell = static_cast<int16_t>(nextDelta);

    TcmModParams nextP = ws->params;
    nextP.preset = TCM_PRESET_CUSTOM;
    const TcmRebuildStats prevStats = ws->stats;

    char msg[64] = "";
    if (!tcmModCommitEditedParams(nextP, &nextOv, nullptr, msg, sizeof(msg))) {
        showToast(msg[0] ? msg : "EDIT BLOCKED", 2000UL);
        markDirtyBody();
        return;
    }

    TcmDecodedCurve after{};
    tcmDecodeCurve(ws->workCal, ws->baseCal, cOff, after);
    const uint16_t newY = after.yNout[u.pointIdx];

    if (newY == oldY) {
        // Point hit a safety clamp ceiling/floor — revert delta windup and report exact active clamp!
        *cell = prevDelta;
        (void)tcmRebuildWorkCalibration(ws->baseCal, ws->workCal, ws->calInfo, ws->params, &nextOv, ws->stats);
        ws->overrides = nextOv;
        ws->calInfo.workCsum0 = ws->stats.newCsum0;
        u.clampTriggered = true;
        if (dir > 0) {
            const bool isDownOrUnlk = (u.curveGroup == TCM_CGRP_TCC) ? ((u.curveIdx % 6U) >= 3U) : ((u.curveIdx % 8U) >= 4U);
            strncpy(u.clampFeedback, isDownOrUnlk ? "CLAMP: HYSTERESIS" : "CLAMP: REDLINE CAP", sizeof(u.clampFeedback) - 1U);
        } else {
            const bool isHigherUp = (u.curveGroup != TCM_CGRP_TCC) && ((u.curveIdx % 8U) >= 1U && (u.curveIdx % 8U) <= 3U);
            strncpy(u.clampFeedback, isHigherUp ? "CLAMP: MONO / +3KPH" : "CLAMP: MONOTONIC", sizeof(u.clampFeedback) - 1U);
        }
    } else {
        const bool anyClampAdded =
            (ws->stats.redlineClamps    > prevStats.redlineClamps) ||
            (ws->stats.gearOrderClamps  > prevStats.gearOrderClamps) ||
            (ws->stats.hysteresisClamps > prevStats.hysteresisClamps) ||
            (ws->stats.monoClamps       > prevStats.monoClamps);
        u.clampTriggered = anyClampAdded;
        if (ws->stats.redlineClamps > prevStats.redlineClamps) {
            strncpy(u.clampFeedback, "CLAMP: REDLINE CAP", sizeof(u.clampFeedback) - 1U);
        } else if (ws->stats.gearOrderClamps > prevStats.gearOrderClamps) {
            strncpy(u.clampFeedback, "CLAMP: GEAR +3KPH", sizeof(u.clampFeedback) - 1U);
        } else if (ws->stats.hysteresisClamps > prevStats.hysteresisClamps) {
            strncpy(u.clampFeedback, "CLAMP: HYST SYNCED", sizeof(u.clampFeedback) - 1U);
        } else if (ws->stats.monoClamps > prevStats.monoClamps) {
            strncpy(u.clampFeedback, "CLAMP: MONO SYNCED", sizeof(u.clampFeedback) - 1U);
        } else {
            strncpy(u.clampFeedback, "CLAMPS OK", sizeof(u.clampFeedback) - 1U);
        }
    }
    markDirtyAll();
}

void tmuiSwitchTab(uint8_t nextTab) {
    TcmModUiState& u = tmui();
    nextTab &= 3U;
    if (u.tab == nextTab) return;
    u.tab              = nextTab;
    u.holdActive       = false;
    u.lastRibStr[0]    = '\0';
    u.lastEcuCardHash  = 0UL;
    curFrame().scrollPx = 0.0f;
    if (nextTab == TMUI_TAB_FILES) {
        TcmModWorkspace* ws = tcmModWs();
        if (ws && !ws->filesScanned) {
            tcmModScanFiles(); // Cache once on first entry; never poll SD on tab switches!
        }
        curFrame().selectedIdx = u.fileSelIdx;
    } else if (nextTab == TMUI_TAB_QUICK) {
        curFrame().selectedIdx = static_cast<int>(u.quickRowSel);
    } else {
        curFrame().selectedIdx = 0;
    }
    markDirtyAll();
}

void tcmModUiNextTab() {
    if (!tcmModFlashLocked() && !tcmModUiModalActive()) {
        tmuiSwitchTab(static_cast<uint8_t>((tmui().tab + 1U) & 3U));
    }
}

// ---- Touch Down / Up (Hold-to-Repeat & 2-Step Flash Hold) --------------------
void tcmModUiTouchDown(int16_t x, int16_t y, uint32_t nowMs, const VehicleStateSnapshot& st) {
    (void)st;
    TcmModUiState& u = tmui();
    u.holdActive = false;
    u.holdFired  = false;

    if (u.defaultModalOpen) {
        return;
    }
    if (u.flashModalOpen) {
        if (u.flashArmed && tmuiHit(x, y, T2_MODAL_OK_X, T2_MODAL_BTN_Y, T2_MODAL_BTN_W, T2_MODAL_BTN_H)) {
            u.flashHolding     = true;
            u.flashHoldStartMs = nowMs;
            markDirtyAll();
        }
        return;
    }

    if (u.tab == TMUI_TAB_QUICK && y >= TMUI_QUICK_LIST_Y && y < UI_BODY_BOT) {
        const float relY = static_cast<float>(y - TMUI_QUICK_LIST_Y) + curFrame().scrollPx;
        const int rIdx = static_cast<int>(relY / static_cast<float>(TMUI_QUICK_ROW_H));
        if (rIdx >= 0 && rIdx < TMUI_QUICK_ROWS && tmuiQuickRowIsStepper(static_cast<uint8_t>(rIdx))) {
            int8_t dir = 0;
            if (x >= 266 && x <= 312)      dir = -1;
            else if (x >= 416 && x <= 464) dir = +1;
            if (dir != 0) {
                u.quickRowSel    = static_cast<uint8_t>(rIdx);
                curFrame().selectedIdx = rIdx;
                u.holdActive     = true;
                u.holdKind       = 1U;
                u.holdRow        = static_cast<uint8_t>(rIdx);
                u.holdDir        = dir;
                u.holdNextMs     = nowMs + 360UL;
                u.holdFired      = false;
            }
        }
    } else if (u.tab == TMUI_TAB_CURVES && y >= (TMUI_DOCK_Y - 2) && y <= (TMUI_DOCK_Y + TMUI_DOCK_H + 2)) {
        int8_t dir = 0;
        uint8_t kind = 0U;
        if (tmuiHit(x, y, 90, TMUI_DOCK_Y, 64, TMUI_DOCK_H))       { kind = 3U; dir = -1; }
        else if (tmuiHit(x, y, 158, TMUI_DOCK_Y, 64, TMUI_DOCK_H)) { kind = 3U; dir = +1; }
        else if (tmuiHit(x, y, 230, TMUI_DOCK_Y, 76, TMUI_DOCK_H)) { kind = 2U; dir = -1; }
        else if (tmuiHit(x, y, 312, TMUI_DOCK_Y, 78, TMUI_DOCK_H)) { kind = 2U; dir = +1; }
        if (kind != 0U) {
            u.holdActive = true;
            u.holdKind   = kind;
            u.holdDir    = dir;
            u.holdNextMs = nowMs + 340UL;
            u.holdFired  = false;
        }
    }
}

void tcmModUiTouchUp(uint32_t nowMs) {
    (void)nowMs;
    TcmModUiState& u = tmui();
    u.holdActive = false;
    if (u.flashHolding) {
        u.flashHolding = false;
        markDirtyAll();
    }
}

// ---- Tap Routing -------------------------------------------------------------
void tcmModUiTap(int16_t x, int16_t y, uint32_t nowMs, const VehicleStateSnapshot& st) {
    (void)st;
    TcmModUiState& u = tmui();
    TcmModWorkspace* ws = tcmModWs();

    // If hold-to-repeat already fired steps during this press, swallow final tap
    if (u.holdFired) {
        u.holdFired  = false;
        u.holdActive = false;
        return;
    }
    u.holdActive = false;

    // 0A. Reset-to-Default Confirmation Modal
    if (u.defaultModalOpen) {
        if (tmuiHit(x, y, T2_MODAL_CANCEL_X, T2_MODAL_BTN_Y, T2_MODAL_BTN_W, T2_MODAL_BTN_H)) {
            u.defaultModalOpen = false;
            markDirtyAll();
            return;
        }
        if (tmuiHit(x, y, T2_MODAL_OK_X, T2_MODAL_BTN_Y, T2_MODAL_BTN_W, T2_MODAL_BTN_H)) {
            u.defaultModalOpen = false;
            char msg[64] = "";
            (void)tcmModResetToDefaultInRam(msg, sizeof(msg));
            showToast("RESET TO STOCK DEFAULT", 1600UL);
            markDirtyAll();
            return;
        }
        return;
    }

    // 0B. 2-Step Flash Confirmation Modal owns all taps while open
    if (u.flashModalOpen) {
        u.flashHolding = false;
        if (tmuiHit(x, y, T2_MODAL_CANCEL_X, T2_MODAL_BTN_Y, T2_MODAL_BTN_W, T2_MODAL_BTN_H)) {
            u.flashModalOpen = false;
            u.flashArmed     = false;
            showToast("FLASH CANCELLED");
            markDirtyAll();
            return;
        }
        if (!u.flashArmed && tmuiHit(x, y, T2_MODAL_OK_X, T2_MODAL_BTN_Y, T2_MODAL_BTN_W, T2_MODAL_BTN_H)) {
            u.flashArmed     = true;
            u.flashArmUntilMs= nowMs + TMUI_FLASH_ARM_MS;
            emitUiAudioTick(false);
            markDirtyAll();
            return;
        }
        return;
    }

    // 1. Top 4-Tab Bar (Unified 32 px Saab Matte Segmented Tab Bar)
    {
        const int hitTab = uiHitTestMatteSegmentedTabs(TMUI_TAB_X0, TMUI_TAB_Y, TMUI_TAB_BAR_W, TMUI_TAB_H, 4, x, y);
        if (hitTab >= 0) {
            if (tcmModFlashLocked()) {
                showToast("FLASHING TCM - TABS LOCKED");
                return;
            }
            triggerSelectHighlightFlash(nowMs);
            tmuiSwitchTab(static_cast<uint8_t>(hitTab));
            return;
        }
    }

    // 2. Tab-specific Body & Center Footer Dock
    if (u.tab == TMUI_TAB_QUICK) {
        // Quick Mod 50 px Saab Matte rows (y = 80..241): [0]=DEFAULT, [1..9]=params, [10]=Allow >330 Nm, [11]=DEFAULT
        if (y >= TMUI_QUICK_LIST_Y && y < UI_BODY_BOT) {
            const float relY = static_cast<float>(y - TMUI_QUICK_LIST_Y) + curFrame().scrollPx;
            const int rIdx = static_cast<int>(relY / static_cast<float>(TMUI_QUICK_ROW_H));
            if (rIdx >= 0 && rIdx < TMUI_QUICK_ROWS) {
                u.quickRowSel = static_cast<uint8_t>(rIdx);
                curFrame().selectedIdx = rIdx;
                if (rIdx == 0 || rIdx == 11) {
                    if (rIdx == 0 && x >= 376 && x <= 462) {
                        u.useMph = !u.useMph;
                        showToast(u.useMph ? "UNITS: MPH" : "UNITS: KM/H", 1000UL);
                        markDirtyBody();
                    } else if (x >= 6 && x <= 462) {
                        tmuiRequestResetAllToDefault();
                    }
                } else if (rIdx == 7 || rIdx == 10) {
                    if (x >= 8 && x <= 464) tmuiStepQuickRow(static_cast<uint8_t>(rIdx), +1);
                } else if (x >= 266 && x <= 310) {
                    tmuiStepQuickRow(static_cast<uint8_t>(rIdx), -1);
                } else if (x >= 311 && x <= 417) {
                    // Tapping a parameter's center value pill snaps that single row back to Default (0 / Stock)
                    tmuiSnapQuickRowToDefault(static_cast<uint8_t>(rIdx));
                } else if (x >= 418 && x <= 464) {
                    tmuiStepQuickRow(static_cast<uint8_t>(rIdx), +1);
                } else {
                    markDirtyBody();
                }
            }
            return;
        }

        // Center Footer Dock: [DOWN / TOP] (x=90..236) | [SAVE MOD] (x=244..390)
        if (y >= (TMUI_DOCK_Y - 2) && y <= (TMUI_DOCK_Y + TMUI_DOCK_H + 2)) {
            if (tmuiHit(x, y, 90, TMUI_DOCK_Y, 146, TMUI_DOCK_H)) {
                const float maxScr = max(0.0f, static_cast<float>(TMUI_QUICK_ROWS * TMUI_QUICK_ROW_H - TMUI_QUICK_VIS_H));
                const bool atBottom = (maxScr > 1.0f) && (curFrame().scrollPx >= (maxScr - 4.0f));
                curFrame().scrollPx = atBottom ? 0.0f : maxScr;
                curFrame().selectedIdx = atBottom ? 0 : (TMUI_QUICK_ROWS - 1);
                u.quickRowSel = static_cast<uint8_t>(curFrame().selectedIdx);
                markDirtyAll();
                return;
            }
            if (tmuiHit(x, y, 244, TMUI_DOCK_Y, 146, TMUI_DOCK_H)) {
                char msg[64] = "";
                const bool ok = tcmModSaveTunedCalibration(msg, sizeof(msg));
                showToast(msg[0] ? msg : (ok ? "SAVED TO /TCM_TUNES" : "SAVE FAILED"), 2000UL);
                markDirtyAll();
                return;
            }
        }
        return;
    }

    if (u.tab == TMUI_TAB_CURVES) {
        // Sub-bar: [NORMAL] [SPORT] [TCC 3-5] + [< CURVE >] + [MPH/KMH]
        if (y >= TMUI_SUBBAR_Y && y <= (TMUI_SUBBAR_Y + TMUI_SUBBAR_H)) {
            for (uint8_t g = 0U; g < 3U; g++) {
                const int gx = 6 + static_cast<int>(g) * 76;
                if (x >= gx && x <= (gx + 72)) {
                    u.curveGroup = g;
                    const uint8_t maxC = (g == TCM_CGRP_TCC) ? 6U : 8U;
                    if (u.curveIdx >= maxC) u.curveIdx = 0U;
                    strncpy(u.clampFeedback, "CLAMPS OK", sizeof(u.clampFeedback) - 1U);
                    u.clampTriggered = false;
                    markDirtyAll();
                    return;
                }
            }
            const uint8_t maxC = (u.curveGroup == TCM_CGRP_TCC) ? 6U : 8U;
            if (x >= 236 && x <= 272) {
                u.curveIdx = static_cast<uint8_t>((u.curveIdx + maxC - 1U) % maxC);
                markDirtyAll();
                return;
            }
            if (x >= 362 && x <= 398) {
                u.curveIdx = static_cast<uint8_t>((u.curveIdx + 1U) % maxC);
                markDirtyAll();
                return;
            }
            if (x >= 402 && x <= 474) {
                u.useMph = !u.useMph;
                markDirtyAll();
                return;
            }
            return;
        }

        // Tap inside 2D plot -> select nearest pedal breakpoint!
        if (ws && ws->calLoaded && tmuiHit(x, y, TMUI_PLOT_X, TMUI_PLOT_Y, TMUI_PLOT_W, TMUI_PLOT_H)) {
            const int plotInnerX = TMUI_PLOT_X + 30;
            const int plotInnerW = TMUI_PLOT_W - 38;
            const int pctTap = constrain(((x - plotInnerX) * 100) / max(1, plotInnerW), 0, 100);
            TcmDecodedCurve dc{};
            tcmDecodeCurve(ws->workCal, ws->baseCal, tmuiCurrentCurveOffset(ws, u.curveGroup, u.curveIdx), dc);
            if (dc.count > 0U) {
                uint8_t bestPt = 0U;
                int bestDist = 9999;
                for (uint8_t i = 0U; i < dc.count; i++) {
                    const int d = abs(static_cast<int>(dc.pedalPct[i]) - pctTap);
                    if (d < bestDist) {
                        bestDist = d;
                        bestPt   = i;
                    }
                }
                u.pointIdx = bestPt;
                markDirtyBody();
            }
            return;
        }

        // Center Footer Dock: [PT <] [PT >] [ - ] [ + ]
        if (y >= (TMUI_DOCK_Y - 2) && y <= (TMUI_DOCK_Y + TMUI_DOCK_H + 2)) {
            uint8_t ptCnt = 17U;
            if (ws && ws->calLoaded) {
                TcmDecodedCurve dc{};
                tcmDecodeCurve(ws->workCal, ws->baseCal, tmuiCurrentCurveOffset(ws, u.curveGroup, u.curveIdx), dc);
                if (dc.count > 0U) ptCnt = dc.count;
            }
            if (tmuiHit(x, y, 90, TMUI_DOCK_Y, 64, TMUI_DOCK_H)) {
                u.pointIdx = static_cast<uint8_t>((u.pointIdx + ptCnt - 1U) % ptCnt);
                markDirtyBody();
                return;
            }
            if (tmuiHit(x, y, 158, TMUI_DOCK_Y, 64, TMUI_DOCK_H)) {
                u.pointIdx = static_cast<uint8_t>((u.pointIdx + 1U) % ptCnt);
                markDirtyBody();
                return;
            }
            if (tmuiHit(x, y, 230, TMUI_DOCK_Y, 76, TMUI_DOCK_H)) {
                tmuiStepCurvePoint(-1);
                return;
            }
            if (tmuiHit(x, y, 312, TMUI_DOCK_Y, 78, TMUI_DOCK_H)) {
                tmuiStepCurvePoint(+1);
                return;
            }
        }
        return;
    }

    if (u.tab == TMUI_TAB_FILES) {
        // Tap Save Slot pill on top-right of Summary Card (x=348..470, y=98..124)
        if (ws && tmuiHit(x, y, 344, TMUI_FILES_CARD_Y + 24, 128, 28)) {
            ws->saveSlotIdx = static_cast<uint8_t>((ws->saveSlotIdx + 1U) % 10U); // 0=PRESET, 1..9=MOD1..MOD9
            markDirtyBody();
            return;
        }
        // Tap file list row
        if (ws && ws->fileCount > 0U && y >= TMUI_FILES_LIST_Y && y < UI_BODY_BOT) {
            const float relY = static_cast<float>(y - TMUI_FILES_LIST_Y) + curFrame().scrollPx;
            const int fIdx = static_cast<int>(relY / static_cast<float>(TMUI_FILES_ROW_H));
            if (fIdx >= 0 && fIdx < static_cast<int>(ws->fileCount)) {
                u.fileSelIdx = fIdx;
                curFrame().selectedIdx = fIdx;
                markDirtyBody();
            }
            return;
        }
        // Center Footer Dock: [LOAD] (90..184) | [SAVE MOD] (190..288) | [RESTORE STK] (294..390)
        if (y >= (TMUI_DOCK_Y - 2) && y <= (TMUI_DOCK_Y + TMUI_DOCK_H + 2)) {
            if (tmuiHit(x, y, 90, TMUI_DOCK_Y, 94, TMUI_DOCK_H)) {
                if (ws && ws->fileCount > 0U) {
                    const int idx = constrain(u.fileSelIdx, 0, static_cast<int>(ws->fileCount) - 1);
                    char msg[64] = "";
                    const bool ok = tcmModLoadFile(ws->files[idx].fullPath, msg, sizeof(msg));
                    showToast(msg[0] ? msg : (ok ? "CAL LOADED" : "LOAD FAILED"), 1800UL);
                    markDirtyAll();
                } else {
                    tcmModScanFiles();
                    showToast("RESCANNED /TCM_TUNES");
                    markDirtyAll();
                }
                return;
            }
            if (tmuiHit(x, y, 190, TMUI_DOCK_Y, 98, TMUI_DOCK_H)) {
                char msg[64] = "";
                const bool ok = tcmModSaveTunedCalibration(msg, sizeof(msg));
                showToast(msg[0] ? msg : (ok ? "MOD SAVED" : "SAVE FAILED"), 2000UL);
                markDirtyAll();
                return;
            }
            if (tmuiHit(x, y, 294, TMUI_DOCK_Y, 96, TMUI_DOCK_H)) {
                char msg[64] = "";
                const bool ok = tcmModRestoreStockBaseline(msg, sizeof(msg));
                showToast(msg[0] ? msg : (ok ? "STOCK RESTORED" : "RESTORE FAILED"), 1800UL);
                markDirtyAll();
                return;
            }
        }
        return;
    }

    if (u.tab == TMUI_TAB_ECU) {
        if (tcmModJobRunning()) {
            if (!tcmModFlashLocked() && tmuiHit(x, y, 90, TMUI_DOCK_Y, 300, TMUI_DOCK_H)) {
                tcmModRequestAbortJob();
                showToast("ABORTING READ/SCAN...");
            } else {
                showToast("TCM BUSY - WAIT FOR JOB");
            }
            return;
        }

        // Bench Harness Override toggle pill inside ECU card (x=356..470, y=108..134)
        if (tmuiHit(x, y, 354, 108, 118, 26)) {
            char msg[64] = "";
            (void)tcmModToggleBenchOverride(msg, sizeof(msg));
            showToast(msg, 1800UL);
            markDirtyAll();
            return;
        }

        // Row 1 buttons (y = 165..200): [READ IDs & BACKUP] | [RESET ADAPTATIONS]
        if (y >= 164 && y <= 201) {
            if (x >= 8 && x <= 236) {
                char err[64] = "";
                if (!tcmModStartEcuJob(TCM_JOB_READ_BACKUP, err, sizeof(err))) {
                    showToast(err, 2000UL);
                }
                markDirtyAll();
                return;
            }
            if (x >= 244 && x <= 472) {
                if (u.resetAdaptArmMs != 0UL && static_cast<int32_t>(nowMs - u.resetAdaptArmMs) < 0) {
                    u.resetAdaptArmMs = 0UL;
                    char err[64] = "";
                    if (!tcmModStartEcuJob(TCM_JOB_RESET_ADAPT, err, sizeof(err))) {
                        showToast(err, 2000UL);
                    }
                } else {
                    u.resetAdaptArmMs = nowMs + 3500UL;
                    showToast("TAP RESET ADAPT AGAIN TO CONFIRM", 2000UL);
                }
                markDirtyAll();
                return;
            }
        }

        // Row 2 buttons (y = 203..238): [READ DTCs] | [CLEAR DTCs] | [DRY-RUN VERIFY]
        if (y >= 202 && y <= 240) {
            if (x >= 8 && x <= 156) {
                char err[64] = "";
                if (!tcmModStartEcuJob(TCM_JOB_READ_DTCS, err, sizeof(err))) {
                    showToast(err, 2000UL);
                }
                markDirtyAll();
                return;
            }
            if (x >= 164 && x <= 312) {
                if (u.clearDtcArmMs != 0UL && static_cast<int32_t>(nowMs - u.clearDtcArmMs) < 0) {
                    u.clearDtcArmMs = 0UL;
                    char err[64] = "";
                    if (!tcmModStartEcuJob(TCM_JOB_CLEAR_DTCS, err, sizeof(err))) {
                        showToast(err, 2000UL);
                    }
                } else {
                    u.clearDtcArmMs = nowMs + 3500UL;
                    showToast("TAP CLEAR DTCs AGAIN TO CONFIRM", 2000UL);
                }
                markDirtyAll();
                return;
            }
            if (x >= 320 && x <= 472) {
                char err[64] = "";
                if (!tcmModStartEcuJob(TCM_JOB_DRY_RUN, err, sizeof(err))) {
                    showToast(err, 2000UL);
                }
                markDirtyAll();
                return;
            }
        }

        // Center Footer Dock: [FLASH 64KB CAL TO TCM] -> opens 2-step confirmation modal!
        if (tmuiHit(x, y, 90, TMUI_DOCK_Y, 300, TMUI_DOCK_H)) {
            TcmEcuLiveSnapshot es{};
            tcmModCopyEcuSnapshot(es);
            if (!ws || !ws->calLoaded || !ws->calInfo.validMagic) {
                showToast("LOAD A VALID 64KB CAL FIRST", 2000UL);
                return;
            }
            if (!es.identValid || strcmp(es.liveOsPn, "--") == 0) {
                showToast("RUN BACKUP LIVE TCM OR VERIFY FIRST", 2000UL);
                return;
            }
            if (strcmp(es.liveOsPn, ws->calInfo.osPn) != 0) {
                showToast("BLOCKED: ECU OS PN != CAL OS PN!", 2400UL);
                return;
            }
            if (tcmModIsModified()) {
                bool newBak = false;
                char bakMsg[64] = "";
                if (!tcmModGateBeforeEditOrFlash(&newBak, bakMsg, sizeof(bakMsg))) {
                    showToast("SD CARD AUTO-BACKUP FAILED - LOCKED", 2200UL);
                    markDirtyAll();
                    return;
                }
            }
            u.flashModalOpen  = true;
            u.flashArmed      = false;
            u.flashHolding    = false;
            u.flashArmUntilMs = 0UL;
            markDirtyAll();
            return;
        }
    }
}

void tcmModUiHandleNav(const NavEvent& ev, uint32_t nowMs, const VehicleStateSnapshot& st) {
    TcmModUiState& u = tmui();
    if (tcmModFlashLocked()) {
        if (ev.type == NAV_BACK || ev.type == NAV_TAP) {
            showToast("FLASHING TCM - DO NOT POWER OFF");
        }
        return;
    }
    if (u.defaultModalOpen) {
        if (ev.type == NAV_BACK || ev.type == NAV_BACK_LONG) {
            u.defaultModalOpen = false;
            markDirtyAll();
        } else if (ev.type == NAV_TAP) {
            tcmModUiTap(ev.x, ev.y, nowMs, st);
        }
        return;
    }
    if (u.flashModalOpen) {
        if (ev.type == NAV_BACK || ev.type == NAV_BACK_LONG) {
            u.flashModalOpen = false;
            u.flashArmed     = false;
            u.flashHolding   = false;
            markDirtyAll();
        } else if (ev.type == NAV_TOUCH_DOWN) {
            tcmModUiTouchDown(ev.x, ev.y, nowMs, st);
        } else if (ev.type == NAV_TOUCH_UP) {
            tcmModUiTouchUp(nowMs);
        } else if (ev.type == NAV_TAP) {
            tcmModUiTap(ev.x, ev.y, nowMs, st);
        }
    }
}

// ---- Periodic Tick (Hold-to-Repeat, 2s Hold-to-Flash, Dirty Tracking) --------
void tcmModUiTick(ScreenId scr, uint32_t nowMs, const VehicleStateSnapshot& st) {
    if (scr != SCR_TCM_MOD_MAIN) return;
    TcmModUiState& u = tmui();

    if (u.clearDtcArmMs != 0UL && static_cast<int32_t>(nowMs - u.clearDtcArmMs) >= 0) {
        u.clearDtcArmMs = 0UL;
        markDirtyBody();
    }
    if (u.resetAdaptArmMs != 0UL && static_cast<int32_t>(nowMs - u.resetAdaptArmMs) >= 0) {
        u.resetAdaptArmMs = 0UL;
        markDirtyBody();
    }

    // Stepper hold-to-repeat
    if (u.holdActive && static_cast<int32_t>(nowMs - u.holdNextMs) >= 0) {
        u.holdNextMs = nowMs + 115UL;
        u.holdFired  = true;
        if (u.holdKind == 1U) {
            tmuiStepQuickRow(u.holdRow, u.holdDir);
        } else if (u.holdKind == 2U) {
            tmuiStepCurvePoint(u.holdDir);
        } else if (u.holdKind == 3U) {
            TcmModWorkspace* ws = tcmModWs();
            uint8_t ptCnt = 17U;
            if (ws && ws->calLoaded) {
                TcmDecodedCurve dc{};
                tcmDecodeCurve(ws->workCal, ws->baseCal, tmuiCurrentCurveOffset(ws, u.curveGroup, u.curveIdx), dc);
                if (dc.count > 0U) ptCnt = dc.count;
            }
            u.pointIdx = static_cast<uint8_t>((u.pointIdx + ptCnt + (u.holdDir > 0 ? 1 : -1)) % ptCnt);
            markDirtyBody();
        }
    }

    // 2-step Flash confirmation hold timer (2.0 seconds)
    if (u.flashModalOpen) {
        if (u.flashArmed && !u.flashHolding && static_cast<int32_t>(nowMs - u.flashArmUntilMs) >= 0) {
            u.flashArmed = false;
            markDirtyAll();
        }
        if (u.flashArmed && u.flashHolding) {
            markDirtyAll(); // smooth hold progress fill
            if ((nowMs - u.flashHoldStartMs) >= TMUI_FLASH_HOLD_MS) {
                u.flashHolding   = false;
                u.flashArmed     = false;
                u.flashModalOpen = false;
                emitUiAudioTick(true);
                char err[64] = "";
                if (!tcmModStartEcuJob(TCM_JOB_FLASH_CAL, err, sizeof(err))) {
                    showToast(err, 2200UL);
                }
                markDirtyAll();
            }
        }
    }

    // Live ECU / Telemetry narrow dirty tracking (strcmp on formatted ribbon + narrow Y bands; NEVER markDirtyAll!)
    TcmEcuLiveSnapshot es{};
    tcmModCopyEcuSnapshot(es);
    if (u.flashModalOpen) {
        char modalRib[40];
        snprintf(modalRib, sizeof(modalRib), "%u|%u", static_cast<unsigned>(st.batteryMv / 10U), static_cast<unsigned>(es.seq));
        if (strcmp(modalRib, u.lastRibStr) != 0) {
            strncpy(u.lastRibStr, modalRib, sizeof(u.lastRibStr) - 1U);
            u.lastRibStr[sizeof(u.lastRibStr) - 1U] = '\0';
            markDirtyYRange(T2_MODAL_Y + 48, T2_MODAL_Y + 124);
        }
        return;
    }

    if (u.tab == TMUI_TAB_ECU) {
        char gearStr[8];
        tcmModFormatGearLabel(st.gearPrndm, gearStr, sizeof(gearStr));
        const int atfDisp = (st.atfC <= -90) ? -999 : (u.useMph ? ((st.atfC * 9) / 5 + 32) : static_cast<int>(st.atfC));
        char curRib[96];
        snprintf(curRib, sizeof(curRib), "%u|%u|%u|%d|%s|%u|%u",
                 st.c1LinkOk ? 1U : 0U, st.pbusOk ? 1U : 0U,
                 static_cast<unsigned>(st.rpm), atfDisp, gearStr,
                 static_cast<unsigned>(st.batteryMv / 10U),
                 es.benchHarnessOverride ? 1U : 0U);
        if (strcmp(curRib, u.lastRibStr) != 0) {
            strncpy(u.lastRibStr, curRib, sizeof(u.lastRibStr) - 1U);
            u.lastRibStr[sizeof(u.lastRibStr) - 1U] = '\0';
            markDirtyYRange(TMUI_SUBBAR_Y, TMUI_SUBBAR_Y + TMUI_SUBBAR_H + 2);
        }

        uint32_t eh = 2166136261UL;
        eh = fnvHash(eh, es.seq);
        eh = fnvHash(eh, es.progressPct);
        eh = fnvHash(eh, es.jobRunning ? 1U : 0U);
        eh = fnvHash(eh, es.flashLocked ? 1U : 0U);
        eh = fnvHash(eh, tcmModEcmVehicleTrafficSeen() ? 1U : 0U);
        if (eh != u.lastEcuCardHash) {
            u.lastEcuCardHash = eh;
            markDirtyYRange(108, ICM_LCD_HEIGHT);
        }
    }
}

// =============================================================================
// Drawing Helpers (480x320 StripCanvas - Unified Saab Matte Design Language)
// =============================================================================
void tmuiDrawTopTabs(StripCanvas& c, const TcmModUiState& u) {
    if (!c.intersectsY(TMUI_TAB_Y, TMUI_TAB_H + 2)) return;
    static const char* const kLabels[4] = { "QUICK", "CURVES", "FILES", "ECU" };
    uiDrawMatteSegmentedTabs(c, TMUI_TAB_X0, TMUI_TAB_Y, TMUI_TAB_BAR_W, TMUI_TAB_H,
                             kLabels, 4, static_cast<int>(u.tab & 3U), g_ui.pal, &g_font24);
}

void tmuiDrawQuickTab(StripCanvas& c, const TcmModUiState& u, const TcmModWorkspace* ws) {
    const UiThemePalette& p = g_ui.pal;
    const uint32_t hairline = uiBlendRgb(0x2D3843UL, p.line, 110U);
    const bool isMod        = tcmModIsModified();

    // Full-height 12-Row 50 px Saab Matte Tuning List (y = 80..241, zero preset pills!)
    if (c.intersectsY(TMUI_QUICK_LIST_Y, TMUI_QUICK_VIS_H)) {
        c.setClipRect(0, TMUI_QUICK_LIST_Y, ICM_LCD_WIDTH, TMUI_QUICK_VIS_H);
        const int scrollY = static_cast<int>(lroundf(curFrame().scrollPx));
        const int rowW    = ICM_LCD_WIDTH - SCROLLBAR_W - 10; // 458

        TcmModParams stk{};
        if (ws && ws->calLoaded) {
            tcmInitStockParams(stk, ws->baseCal);
        }

        for (int r = 0; r < TMUI_QUICK_ROWS; r++) {
            const int ry = TMUI_QUICK_LIST_Y + r * TMUI_QUICK_ROW_H - scrollY;
            if ((ry + TMUI_QUICK_ROW_H) <= TMUI_QUICK_LIST_Y || ry >= (TMUI_QUICK_LIST_Y + TMUI_QUICK_VIS_H)) continue;
            if (!c.intersectsY(ry, TMUI_QUICK_ROW_H)) continue;

            const bool sel = (r == static_cast<int>(u.quickRowSel));
            const int cardY = ry + 1;
            const int cardH = TMUI_QUICK_ROW_H - 3;

            // Top [ DEFAULT ] (row 0) and Bottom [ DEFAULT ] (row 11) matte action buttons
            if (r == 0 || r == 11) {
                const int defW = (r == 0) ? (rowW - 84) : rowW;
                uiDrawIcmActionBtn(c, 6, cardY, defW, cardH,
                                   isMod ? "DEFAULT  (RESET EDITS)" : "DEFAULT  (STOCK BASELINE)",
                                   nullptr,
                                   isMod ? UI_ACT_STYLE_WARN : UI_ACT_STYLE_NEUTRAL,
                                   sel && isMod, p, &g_font24, &fonts::Font0, 5);
                if (r == 0) {
                    tmuiDrawPillBtn(c, 6 + defW + 6, cardY, 78, cardH,
                                    u.useMph ? "MPH" : "KM/H",
                                    uiRecessedWellCol(p), COL_CYAN, COL_CYAN, &g_font24, false);
                }
                continue;
            }

            const uint32_t cardFill = sel
                                          ? uiBlendRgb(uiBlendRgb(0x131B23UL, p.card, 118U), p.primary, 28U)
                                          : uiBlendRgb(0x0E141AUL, p.panel, 76U);
            const uint32_t cardRim  = sel ? uiBlendRgb(hairline, p.primary, 115U) : hairline;
            c.fillRoundRect(6, cardY, rowW, cardH, 5, cardFill);
            c.drawRoundRect(6, cardY, rowW, cardH, 5, cardRim);
            if (sel) {
                c.fillRoundRect(8, cardY + 5, 3, cardH - 10, 1, p.primary);
            }

            const char* lbl = "";
            char val[24]    = "--";
            uint32_t valCol = p.bright;
            if (ws && ws->calLoaded) {
                const TcmModParams& mp = ws->params;
                switch (r) {
                    case 1:
                        lbl = "Cruise Shift";
                        snprintf(val, sizeof(val), "%+d%%", static_cast<int>(mp.cruiseShiftPct));
                        if (mp.cruiseShiftPct != 0) valCol = COL_CYAN;
                        break;
                    case 2:
                        lbl = "Sport Shift";
                        snprintf(val, sizeof(val), "%+d%%", static_cast<int>(mp.sportShiftPct));
                        if (mp.sportShiftPct != 0) valCol = COL_EMERALD;
                        break;
                    case 3:
                        lbl = "WOT Shift RPM";
                        if (mp.wotShiftRpm == 0U) {
                            snprintf(val, sizeof(val), "STOCK");
                        } else {
                            snprintf(val, sizeof(val), "%u RPM", static_cast<unsigned>(mp.wotShiftRpm));
                            valCol = COL_AMBER;
                        }
                        break;
                    case 4:
                        lbl = "1st/2nd Torque";
                        snprintf(val, sizeof(val), "%u Nm", static_cast<unsigned>(mp.torqueCapLowNm));
                        if (mp.torqueCapLowNm > 330U) valCol = COL_AMBER;
                        else if (mp.torqueCapLowNm != stk.torqueCapLowNm) valCol = COL_EMERALD;
                        break;
                    case 5:
                        lbl = "3rd-5th Torque";
                        snprintf(val, sizeof(val), "%u Nm", static_cast<unsigned>(mp.torqueCapHighNm));
                        if (mp.torqueCapHighNm > 330U) valCol = COL_AMBER;
                        else if (mp.torqueCapHighNm != stk.torqueCapHighNm) valCol = COL_EMERALD;
                        break;
                    case 6:
                        lbl = "TCC Lockup";
                        if (u.useMph) {
                            const float dMph = static_cast<float>(mp.tccLockOffsetKph) * 0.621371f;
                            snprintf(val, sizeof(val), "%+.1f MPH", dMph);
                        } else {
                            snprintf(val, sizeof(val), "%+d KPH", static_cast<int>(mp.tccLockOffsetKph));
                        }
                        if (mp.tccLockOffsetKph != 0) valCol = COL_CYAN;
                        break;
                    case 7:
                        lbl = "Sync Aux TCC";
                        break;
                    case 8:
                        lbl = "Sentronic Floor";
                        if (mp.sentronicFloorPct == 0) snprintf(val, sizeof(val), "STOCK");
                        else {
                            snprintf(val, sizeof(val), "%d%%", static_cast<int>(mp.sentronicFloorPct));
                            valCol = COL_CYAN;
                        }
                        break;
                    case 9:
                        lbl = "Redline Cap";
                        snprintf(val, sizeof(val), "%u RPM", static_cast<unsigned>(mp.maxRpmCap));
                        if (mp.maxRpmCap != stk.maxRpmCap) valCol = COL_AMBER;
                        break;
                    case 10:
                        lbl = "Allow >330 Nm (Max 360 Nm)";
                        break;
                }
            } else {
                lbl = "No Cal Loaded";
            }

            const bool isToggle = (r == 7 || r == 10);
            const int lblX = sel ? 18 : 16;
            const int lblMaxW = isToggle ? 364 : 246;
            const lgfx::IFont* lf = (c.textWidth(lbl, &g_font30) <= lblMaxW)
                                        ? static_cast<const lgfx::IFont*>(&g_font30)
                                        : ((c.textWidth(lbl, &g_font24) <= lblMaxW)
                                               ? static_cast<const lgfx::IFont*>(&g_font24)
                                               : static_cast<const lgfx::IFont*>(&fonts::Font2));
            c.setTextDatum(ML_DATUM);
            c.setTextColor((r == 10 && ws && ws->allowOver330Nm) ? COL_AMBER : (sel ? p.bright : p.primary));
            c.drawString(lbl, lblX, ry + TMUI_QUICK_ROW_H / 2, lf);

            if (isToggle) {
                const bool swOn = ws && ((r == 7) ? ws->params.syncAuxTcc : ws->allowOver330Nm);
                uiDrawSaabOnOffSwitch(c, 388, ry + (TMUI_QUICK_ROW_H - 30) / 2, 68, 30,
                                      swOn, false, p, &g_font24, 5);
            } else {
                // Sleek 36x30 matte [-] and [+] buttons flanking 106x30 center value pill (tap center pill -> Default!)
                const int ctrlY = ry + (TMUI_QUICK_ROW_H - 30) / 2;
                uiDrawIcmActionBtn(c, 272, ctrlY, 36, 30, "-", nullptr,
                                   UI_ACT_STYLE_NEUTRAL, false, p, &g_font24, &fonts::Font0, 5);
                const lgfx::IFont* vf = (c.textWidth(val, &g_font24) <= 98)
                                            ? static_cast<const lgfx::IFont*>(&g_font24)
                                            : static_cast<const lgfx::IFont*>(&fonts::Font2);
                uiDrawIcmPillBadge(c, 311, ctrlY, 106, 30, val,
                                   uiRecessedWellCol(p), hairline, valCol, vf, 5);
                uiDrawIcmActionBtn(c, 420, ctrlY, 36, 30, "+", nullptr,
                                   UI_ACT_STYLE_NEUTRAL, false, p, &g_font24, &fonts::Font0, 5);
            }
        }
        c.clearClipRect();

        uiDrawIcmScrollbar(c, ICM_LCD_WIDTH - SCROLLBAR_W - 2, TMUI_QUICK_LIST_Y,
                           TMUI_QUICK_VIS_H, TMUI_QUICK_ROWS * TMUI_QUICK_ROW_H,
                           curFrame().scrollPx, SCROLLBAR_W, p);
    }

    // Center Footer Dock (x = 90..390, y = 244..290)
    if (c.intersectsY(TMUI_DOCK_Y, TMUI_DOCK_H)) {
        const float maxScr = max(0.0f, static_cast<float>(TMUI_QUICK_ROWS * TMUI_QUICK_ROW_H - TMUI_QUICK_VIS_H));
        const bool atBottom = (maxScr > 1.0f) && (curFrame().scrollPx >= (maxScr - 4.0f));
        const char* leftTxt = atBottom ? "TOP" : "DOWN";
        const uint32_t leftBd = uiBlendRgb(0x2E3944UL, p.line, 128U);
        tmuiDrawPillBtn(c, 90, TMUI_DOCK_Y, 146, TMUI_DOCK_H, leftTxt,
                        uiRecessedWellCol(p), leftBd, p.bright, &g_font24, false);
        tmuiDrawPillBtn(c, 244, TMUI_DOCK_Y, 146, TMUI_DOCK_H, "SAVE",
                        isMod ? p.primary : uiRecessedWellCol(p),
                        isMod ? p.bright  : hairline,
                        isMod ? p.onPrimary : uiSubtleTextCol(p), &g_font24, isMod);
    }
}

void tmuiDrawCurvesTab(StripCanvas& c, const TcmModUiState& u, const TcmModWorkspace* ws) {
    const UiThemePalette& p = g_ui.pal;

    // 1. Sub-bar: [NORMAL] [SPORT] [TCC 3-5] | [<] CURVE [>] | [MPH/KMH]
    if (c.intersectsY(TMUI_SUBBAR_Y, TMUI_SUBBAR_H)) {
        static const char* const kGrp[3] = { "NORMAL", "SPORT", "TCC 3-5" };
        for (uint8_t g = 0U; g < 3U; g++) {
            const int gx = 6 + static_cast<int>(g) * 76;
            const bool act = (u.curveGroup == g);
            tmuiDrawPillBtn(c, gx, TMUI_SUBBAR_Y, 72, TMUI_SUBBAR_H, kGrp[g],
                            act ? uiBlendRgb(COL_OEM_CHARCOAL, p.primary, 95U) : COL_OEM_WELL,
                            act ? p.primary : p.line,
                            act ? p.bright  : COL_SLATE_TX, &fonts::Font2, act);
        }
        tmuiDrawPillBtn(c, 236, TMUI_SUBBAR_Y, 34, TMUI_SUBBAR_H, "<",
                        COL_OEM_CHARCOAL, p.primary, p.bright, &fonts::Font2, false);
        c.fillRoundRect(272, TMUI_SUBBAR_Y, 88, TMUI_SUBBAR_H, 4, COL_OEM_WELL);
        c.drawRoundRect(272, TMUI_SUBBAR_Y, 88, TMUI_SUBBAR_H, 4, p.primary);
        c.setTextDatum(MC_DATUM);
        c.setTextColor(p.bright);
        c.drawString(tmuiCurveShortName(u.curveGroup, u.curveIdx), 316, TMUI_SUBBAR_Y + TMUI_SUBBAR_H / 2, &fonts::Font2);
        tmuiDrawPillBtn(c, 362, TMUI_SUBBAR_Y, 34, TMUI_SUBBAR_H, ">",
                        COL_OEM_CHARCOAL, p.primary, p.bright, &fonts::Font2, false);
        tmuiDrawPillBtn(c, 402, TMUI_SUBBAR_Y, 72, TMUI_SUBBAR_H,
                        u.useMph ? "MPH" : "KM/H",
                        COL_OEM_CHARCOAL, COL_CYAN, COL_CYAN, &fonts::Font2, false);
    }

    // 2. 2D Shift / TCC Plot Canvas (x = 8..472, y = 99..213)
    const float maxSpd = u.useMph ? 140.0f : 220.0f;
    const int gx0 = TMUI_PLOT_X + 30; // 38
    const int gy0 = TMUI_PLOT_Y + 6;  // 105
    const int gw  = TMUI_PLOT_W - 38; // 426
    const int gh  = TMUI_PLOT_H - 18; // 96
    const int gy1 = gy0 + gh;         // 201

    if (c.intersectsY(TMUI_PLOT_Y, TMUI_PLOT_H)) {
        c.fillRoundRect(TMUI_PLOT_X, TMUI_PLOT_Y, TMUI_PLOT_W, TMUI_PLOT_H, 5, COL_OEM_WELL);
        c.drawRoundRect(TMUI_PLOT_X, TMUI_PLOT_Y, TMUI_PLOT_W, TMUI_PLOT_H, 5, p.line);

        // Gridlines: X = 0, 25, 50, 75, 100% pedal; Y = 0, 25%, 50%, 75%, 100% speed
        c.setTextColor(p.dim);
        for (int k = 0; k <= 4; k++) {
            const int vx = gx0 + (gw * k) / 4;
            c.drawFastVLine(vx, gy0, gh, (k == 0 || k == 4) ? p.line : 0x1A2430UL);
            char xLbl[8];
            snprintf(xLbl, sizeof(xLbl), "%d%%", k * 25);
            c.setTextDatum(TC_DATUM);
            c.drawString(xLbl, vx, gy1 + 2, &fonts::Font0);

            const int hy = gy1 - (gh * k) / 4;
            c.drawFastHLine(gx0, hy, gw, (k == 0 || k == 4) ? p.line : 0x1A2430UL);
            if (k > 0) {
                char yLbl[8];
                snprintf(yLbl, sizeof(yLbl), "%d", static_cast<int>(lroundf((maxSpd * static_cast<float>(k)) / 4.0f)));
                c.setTextDatum(MR_DATUM);
                c.drawString(yLbl, gx0 - 3, hy, &fonts::Font0);
            }
        }

        if (ws && ws->calLoaded) {
            auto mapPtX = [&](uint8_t pct) -> int {
                return gx0 + (gw * constrain(static_cast<int>(pct), 0, 100)) / 100;
            };
            auto mapPtY = [&](uint16_t nout) -> int {
                const float spd = u.useMph ? tcmNoutToMph(nout) : tcmNoutToKph(nout);
                const float norm = constrain(spd / maxSpd, 0.0f, 1.0f);
                return gy1 - static_cast<int>(lroundf(norm * static_cast<float>(gh)));
            };

            auto drawDashedSeg = [&](int x0, int y0, int x1, int y1, uint32_t col) {
                const int dx = x1 - x0;
                const int dy = y1 - y0;
                const int steps = max(1, max(abs(dx), abs(dy)) / 6);
                for (int s = 0; s < steps; s += 2) {
                    const int xa = x0 + (dx * s) / steps;
                    const int ya = y0 + (dy * s) / steps;
                    const int xb = x0 + (dx * min(steps, s + 1)) / steps;
                    const int yb = y0 + (dy * min(steps, s + 1)) / steps;
                    c.drawLine(xa, ya, xb, yb, col);
                }
            };

            static const uint32_t kBrightCols[4] = { COL_CYAN, COL_EMERALD, COL_AMBER, COL_WHITE };
            static const uint32_t kDimCols[4]    = { 0x1E627AUL, 0x186E3AUL, 0x7A5608UL, 0x5E6A78UL };

            const uint8_t nCurves = (u.curveGroup == TCM_CGRP_TCC) ? 6U : 8U;
            const uint32_t famBase = (u.curveGroup == TCM_CGRP_SPORT) ? TCM_OFF_SHIFT_SPORT_0
                                   : (u.curveGroup == TCM_CGRP_TCC)   ? TCM_OFF_TCC_PRIMARY
                                                                      : TCM_OFF_SHIFT_NORM_A;

            // Pass 1: non-selected curves; Pass 2: active selected curve on top with node markers
            for (uint8_t pass = 0U; pass < 2U; pass++) {
                for (uint8_t ci = 0U; ci < nCurves; ci++) {
                    const bool isSel = (ci == (u.curveIdx % nCurves));
                    if ((pass == 0U && isSel) || (pass == 1U && !isSel)) continue;

                    uint32_t cOff = 0UL;
                    bool isSolid = true;
                    uint8_t colSlot = 0U;
                    if (u.curveGroup == TCM_CGRP_TCC) {
                        isSolid = (ci < 3U);
                        colSlot = ci % 3U;
                        const uint8_t rawIdx = isSolid ? static_cast<uint8_t>(2U + ci) : static_cast<uint8_t>(7U + (ci - 3U));
                        cOff = famBase + static_cast<uint32_t>(rawIdx) * TCM_CURVE_BYTES;
                    } else {
                        isSolid = (ci < 4U);
                        colSlot = isSolid ? ci : static_cast<uint8_t>(7U - ci);
                        cOff = famBase + static_cast<uint32_t>(ci) * TCM_CURVE_BYTES;
                    }

                    const uint32_t lineCol = isSel ? p.bright : (isSolid ? kBrightCols[colSlot] : kDimCols[colSlot]);
                    TcmDecodedCurve dc{};
                    tcmDecodeCurve(ws->workCal, ws->baseCal, cOff, dc);

                    int prevX = -1, prevY = -1;
                    for (uint8_t pt = 0U; pt < dc.count; pt++) {
                        if (dc.isSentinel[pt]) {
                            prevX = -1;
                            continue;
                        }
                        const int px = mapPtX(dc.pedalPct[pt]);
                        const int py = mapPtY(dc.yNout[pt]);
                        if (prevX >= 0) {
                            if (isSolid || isSel) {
                                c.drawLine(prevX, prevY, px, py, lineCol);
                                if (isSel) c.drawLine(prevX, max(gy0, prevY - 1), px, max(gy0, py - 1), p.primary);
                            } else {
                                drawDashedSeg(prevX, prevY, px, py, lineCol);
                            }
                        }
                        if (isSel) {
                            const bool selPt = (pt == u.pointIdx);
                            c.fillCircle(px, py, selPt ? 4 : 2, selPt ? COL_AMBER : lineCol);
                            if (selPt) {
                                c.drawCircle(px, py, 6, COL_WHITE);
                            }
                        }
                        prevX = px;
                        prevY = py;
                    }
                }
            }
        }
    }

    // 3. Point-Inspector Bar (y = 215..240)
    if (c.intersectsY(TMUI_INSP_Y, TMUI_INSP_H)) {
        c.fillRoundRect(8, TMUI_INSP_Y, ICM_LCD_WIDTH - 16, TMUI_INSP_H, 4, p.panel);
        c.drawRoundRect(8, TMUI_INSP_Y, ICM_LCD_WIDTH - 16, TMUI_INSP_H, 4,
                        u.clampTriggered ? COL_AMBER : p.line);

        char infoTxt[64] = "LOAD A 64KB CALIBRATION TO INSPECT POINTS";
        if (ws && ws->calLoaded) {
            TcmDecodedCurve dc{};
            tcmDecodeCurve(ws->workCal, ws->baseCal, tmuiCurrentCurveOffset(ws, u.curveGroup, u.curveIdx), dc);
            if (dc.count > 0U) {
                const uint8_t pi = (u.pointIdx < dc.count) ? u.pointIdx : static_cast<uint8_t>(dc.count - 1U);
                if (dc.isSentinel[pi]) {
                    snprintf(infoTxt, sizeof(infoTxt), "PT %u/%u @ %u%%: SENTINEL (%u) LOCKED",
                             static_cast<unsigned>(pi + 1U), static_cast<unsigned>(dc.count),
                             static_cast<unsigned>(dc.pedalPct[pi]), static_cast<unsigned>(dc.yNout[pi]));
                } else {
                    const float spd = u.useMph ? tcmNoutToMph(dc.yNout[pi]) : tcmNoutToKph(dc.yNout[pi]);
                    const uint8_t srcGear = tmuiCurveSourceGear1To5(u.curveGroup, u.curveIdx);
                    const uint16_t rpm = tcmNoutToEngineRpm(dc.yNout[pi], srcGear, ws->calInfo.gearRatioX1000);
                    snprintf(infoTxt, sizeof(infoTxt), "P%u/%u %u%%: %.1f %s | %u RPM",
                             static_cast<unsigned>(pi + 1U), static_cast<unsigned>(dc.count),
                             static_cast<unsigned>(dc.pedalPct[pi]),
                             spd, u.useMph ? "MPH" : "KPH",
                             static_cast<unsigned>(rpm));
                }
            }
        }
        c.setTextDatum(ML_DATUM);
        c.setTextColor(p.bright);
        c.drawString(infoTxt, 14, TMUI_INSP_Y + TMUI_INSP_H / 2, &fonts::Font2);

        c.setTextDatum(MR_DATUM);
        c.setTextColor(u.clampTriggered ? COL_AMBER : COL_EMERALD);
        c.drawString(u.clampFeedback, ICM_LCD_WIDTH - 14, TMUI_INSP_Y + TMUI_INSP_H / 2, &fonts::Font0);
    }

    // 4. Center Footer Dock: [PT <] [PT >] [ - ] [ + ]
    if (c.intersectsY(TMUI_DOCK_Y, TMUI_DOCK_H)) {
        tmuiDrawPillBtn(c, 90,  TMUI_DOCK_Y, 64, TMUI_DOCK_H, "PT <", uiRecessedWellCol(p), p.line,    p.bright, &g_font24);
        tmuiDrawPillBtn(c, 158, TMUI_DOCK_Y, 64, TMUI_DOCK_H, "PT >", uiRecessedWellCol(p), p.line,    p.bright, &g_font24);
        tmuiDrawPillBtn(c, 230, TMUI_DOCK_Y, 76, TMUI_DOCK_H, "-",    uiRecessedWellCol(p), p.primary, p.bright, &g_font24);
        tmuiDrawPillBtn(c, 312, TMUI_DOCK_Y, 78, TMUI_DOCK_H, "+",    uiRecessedWellCol(p), p.primary, p.bright, &g_font24);
    }
}

void tmuiDrawFilesTab(StripCanvas& c, const TcmModUiState& u, const TcmModWorkspace* ws) {
    const UiThemePalette& p = g_ui.pal;
    const uint32_t hairline = uiBlendRgb(0x2D3843UL, p.line, 110U);

    // 1. Calibration & Auto-Backup Summary Card (y = 80..132)
    if (c.intersectsY(TMUI_FILES_CARD_Y, TMUI_FILES_CARD_H)) {
        const uint32_t cardBd = (!ws || !ws->calLoaded) ? COL_AMBER
                              : (ws->backupFailedLocked ? COL_RED
                              : (ws->calInfo.pnMismatchWarning ? COL_AMBER : p.primary));
        const uint32_t matteCard = uiBlendRgb(0x10161CUL, p.panel, 88U);
        c.fillRoundRect(8, TMUI_FILES_CARD_Y, ICM_LCD_WIDTH - 16, TMUI_FILES_CARD_H, 5, matteCard);
        c.drawRoundRect(8, TMUI_FILES_CARD_Y, ICM_LCD_WIDTH - 16, TMUI_FILES_CARD_H, 5, uiBlendRgb(hairline, cardBd, 112U));
        c.fillRoundRect(10, TMUI_FILES_CARD_Y + 5, 3, TMUI_FILES_CARD_H - 10, 1, cardBd);

        if (ws && ws->calLoaded) {
            char pnLine[56];
            snprintf(pnLine, sizeof(pnLine), "HW:%s  OS:%s  CAL:%s%s",
                     ws->calInfo.hwPn, ws->calInfo.osPn, ws->calInfo.calPn, ws->calInfo.alpha);
            c.setTextDatum(ML_DATUM);
            c.setTextColor(ws->calInfo.pnMismatchWarning ? COL_AMBER : p.bright);
            c.drawString(pnLine, 18, TMUI_FILES_CARD_Y + 14, &fonts::Font2);

            // 0xFFF4 Checksum badge on top-right
            char csTxt[24];
            snprintf(csTxt, sizeof(csTxt), "0x%08lX OK", static_cast<unsigned long>(ws->stats.newCsum0));
            uiDrawIcmPillBadge(c, 344, TMUI_FILES_CARD_Y + 5, 122, 18, csTxt,
                               0x0B2416UL, COL_EMERALD, COL_EMERALD, &fonts::Font0, 4);

            // Modified byte count + Auto-Backup status badge + Save Slot selector
            char modTxt[28];
            snprintf(modTxt, sizeof(modTxt), "MOD: %lu B", static_cast<unsigned long>(ws->stats.modifiedBytes));
            c.setTextDatum(ML_DATUM);
            c.setTextColor(ws->stats.modifiedBytes > 0UL ? COL_CYAN : COL_SLATE_TX);
            c.drawString(modTxt, 18, TMUI_FILES_CARD_Y + 38, &fonts::Font2);

            const char* bakLbl = ws->backupFailedLocked ? "BAK FAIL: LOCKED"
                               : (ws->sessionBackupVerified ? "BACKUP OK"
                               : (ws->goldenBackupVerified ? "GOLDEN OK" : "AUTO-BAK ARMED"));
            const uint32_t bakCol = ws->backupFailedLocked ? COL_RED
                                  : (ws->sessionBackupVerified || ws->goldenBackupVerified ? COL_EMERALD : COL_CYAN);
            uiDrawIcmPillBadge(c, 134, TMUI_FILES_CARD_Y + 28, 132, 19, bakLbl,
                               uiRecessedWellCol(p), bakCol, bakCol, &fonts::Font0, 4);

            char slotLbl[20];
            if (ws->saveSlotIdx == 0U) snprintf(slotLbl, sizeof(slotLbl), "SLOT: CUSTOM");
            else snprintf(slotLbl, sizeof(slotLbl), "SLOT: MOD%u", static_cast<unsigned>(ws->saveSlotIdx));
            tmuiDrawPillBtn(c, 344, TMUI_FILES_CARD_Y + 26, 122, 22, slotLbl,
                            uiRecessedWellCol(p), hairline, p.bright, &fonts::Font0, false);
        } else {
            c.setTextDatum(MC_DATUM);
            c.setTextColor(COL_AMBER);
            c.drawString(ws ? ws->statusBanner : "NO CALIBRATION LOADED", ICM_LCD_WIDTH / 2, TMUI_FILES_CARD_Y + 26, &g_font24);
        }
    }

    // 2. Scrollable 50 px Saab Matte File Catalog (/TCM_TUNES, /TCM_TUNES/BACKUPS, /FLASHER/TCM_*)
    if (c.intersectsY(TMUI_FILES_LIST_Y, TMUI_FILES_VIS_H)) {
        c.setClipRect(0, TMUI_FILES_LIST_Y, ICM_LCD_WIDTH, TMUI_FILES_VIS_H);
        const int scrollY = static_cast<int>(lroundf(curFrame().scrollPx));
        const int rowW    = ICM_LCD_WIDTH - SCROLLBAR_W - 10;

        if (!ws || ws->fileCount == 0U) {
            c.fillRoundRect(8, TMUI_FILES_LIST_Y + 4, ICM_LCD_WIDTH - 16, 48, 5, uiRecessedWellCol(p));
            c.drawRoundRect(8, TMUI_FILES_LIST_Y + 4, ICM_LCD_WIDTH - 16, 48, 5, hairline);
            c.setTextDatum(MC_DATUM);
            c.setTextColor(uiSubtleTextCol(p));
            c.drawString("No 64KB .bin/.gbf files in /TCM_TUNES (tap LOAD to rescan)", ICM_LCD_WIDTH / 2, TMUI_FILES_LIST_Y + 28, &fonts::Font2);
        } else {
            for (int i = 0; i < static_cast<int>(ws->fileCount); i++) {
                const int ry = TMUI_FILES_LIST_Y + i * TMUI_FILES_ROW_H - scrollY;
                if ((ry + TMUI_FILES_ROW_H) <= TMUI_FILES_LIST_Y || ry >= (TMUI_FILES_LIST_Y + TMUI_FILES_VIS_H)) continue;
                if (!c.intersectsY(ry, TMUI_FILES_ROW_H)) continue;

                const TcmFileCatalogEntry& fe = ws->files[i];
                const bool sel      = (i == u.fileSelIdx);
                const bool isLoaded = ws->calLoaded && (strcmp(ws->loadedPath, fe.fullPath) == 0);

                const char* tag = (fe.kind == TCM_FILE_BACKUP_DIR) ? (fe.isGbf ? "BAK GBF" : "BACKUP")
                                : (fe.kind == TCM_FILE_SPS_IMPORT) ? "SPS CAL"
                                : (fe.isStockProtected             ? (fe.isGbf ? "STK GBF" : "STOCK")
                                                                   : (fe.isGbf ? "MOD GBF" : "MOD BIN"));
                const uint32_t tagCol = (fe.kind == TCM_FILE_BACKUP_DIR) ? COL_AMBER
                                      : (fe.kind == TCM_FILE_SPS_IMPORT) ? COL_VIOLET
                                      : (fe.isStockProtected             ? COL_EMERALD : COL_CYAN);
                const lgfx::IFont* tf = (c.textWidth(fe.displayName, &g_font30) <= 320)
                                            ? static_cast<const lgfx::IFont*>(&g_font30)
                                            : ((c.textWidth(fe.displayName, &g_font24) <= 332)
                                                   ? static_cast<const lgfx::IFont*>(&g_font24)
                                                   : static_cast<const lgfx::IFont*>(&fonts::Font2));
                uiDrawIcmCardRow(c, 6, ry + 1, rowW, TMUI_FILES_ROW_H - 3, p, g_ux.borderStyle, sel,
                                 fe.displayName, isLoaded ? "ACTIVE LOADED CALIBRATION" : nullptr,
                                 tf, &fonts::Font2,
                                 tag, uiRecessedWellCol(p), tagCol, tagCol,
                                 false, isLoaded ? COL_EMERALD : 0U,
                                 TMUI_FILES_LIST_Y, TMUI_FILES_LIST_Y + TMUI_FILES_VIS_H,
                                 false, &fonts::Font2);
            }
        }
        c.clearClipRect();

        if (ws && ws->fileCount > 0U) {
            uiDrawIcmScrollbar(c, ICM_LCD_WIDTH - SCROLLBAR_W - 2, TMUI_FILES_LIST_Y,
                               TMUI_FILES_VIS_H, static_cast<int>(ws->fileCount) * TMUI_FILES_ROW_H,
                               curFrame().scrollPx, SCROLLBAR_W, p);
        }
    }

    // 3. Center Footer Dock: [LOAD] | [SAVE MOD] | [RESTORE]
    if (c.intersectsY(TMUI_DOCK_Y, TMUI_DOCK_H)) {
        tmuiDrawPillBtn(c, 90,  TMUI_DOCK_Y, 94, TMUI_DOCK_H, "LOAD",    uiRecessedWellCol(p), p.primary, p.bright,    &g_font24);
        tmuiDrawPillBtn(c, 190, TMUI_DOCK_Y, 98, TMUI_DOCK_H, "SAVE",    p.primary,            p.bright,  p.onPrimary, &g_font24, true);
        tmuiDrawPillBtn(c, 294, TMUI_DOCK_Y, 96, TMUI_DOCK_H, "RESTORE", uiRecessedWellCol(p), COL_AMBER, COL_AMBER,   &g_font24);
    }
}

void tmuiDrawEcuTab(StripCanvas& c, const TcmModUiState& u, const TcmModWorkspace* ws,
                    const VehicleStateSnapshot& st, uint32_t nowMs) {
    const UiThemePalette& p = g_ui.pal;
    TcmEcuLiveSnapshot es{};
    tcmModCopyEcuSnapshot(es);

    // 1. Live P-Bus Telemetry Ribbon (y = 73..97): C6_1 P-BUS, RPM, ATF TEMP (0x518), GEAR (0x320), BATT V
    if (c.intersectsY(TMUI_SUBBAR_Y, TMUI_SUBBAR_H)) {
        c.fillRoundRect(8, TMUI_SUBBAR_Y, ICM_LCD_WIDTH - 16, TMUI_SUBBAR_H, 4, COL_OEM_WELL);
        c.drawRoundRect(8, TMUI_SUBBAR_Y, ICM_LCD_WIDTH - 16, TMUI_SUBBAR_H, 4, st.c1LinkOk ? p.line : COL_RED);

        char gearStr[8];
        tcmModFormatGearLabel(st.gearPrndm, gearStr, sizeof(gearStr));
        char atfStr[16];
        if (st.atfC <= -90) {
            snprintf(atfStr, sizeof(atfStr), "ATF:--");
        } else if (u.useMph) {
            snprintf(atfStr, sizeof(atfStr), "ATF:%dF", (st.atfC * 9) / 5 + 32);
        } else {
            snprintf(atfStr, sizeof(atfStr), "ATF:%dC", static_cast<int>(st.atfC));
        }

        char vbatStr[16];
        uint32_t vCol = COL_EMERALD;
        if (st.batteryMv == 0U) {
            snprintf(vbatStr, sizeof(vbatStr), es.benchHarnessOverride ? "BENCH OVR" : "VBAT:--");
            vCol = es.benchHarnessOverride ? COL_AMBER : COL_SLATE_TX;
        } else {
            snprintf(vbatStr, sizeof(vbatStr), "%u.%02uV",
                     static_cast<unsigned>(st.batteryMv / 1000U),
                     static_cast<unsigned>((st.batteryMv % 1000U) / 10U));
            if (st.batteryMv < 12200U) vCol = COL_RED;
        }

        c.setTextDatum(ML_DATUM);
        c.setTextColor(st.c1LinkOk ? (st.pbusOk ? COL_EMERALD : COL_CYAN) : COL_RED);
        c.drawString(st.c1LinkOk ? (st.pbusOk ? "C6_1 PBUS:LIVE" : "C6_1:IDLE") : "C6_1:OFFLINE", 14, TMUI_SUBBAR_Y + 12, &fonts::Font2);

        char midRib[44];
        snprintf(midRib, sizeof(midRib), "RPM:%u  %s  G:%s",
                 static_cast<unsigned>(st.rpm), atfStr, gearStr);
        c.setTextColor(st.rpm > 0U ? COL_AMBER : p.bright);
        c.drawString(midRib, 148, TMUI_SUBBAR_Y + 12, &fonts::Font2);

        c.setTextDatum(MR_DATUM);
        c.setTextColor(vCol);
        c.drawString(vbatStr, ICM_LCD_WIDTH - 14, TMUI_SUBBAR_Y + 12, &fonts::Font2);
    }

    // 2. ECU Identity, Progress & Bench Override Card (y = 108..162)
    if (c.intersectsY(108, 54)) {
        const uint32_t hairline = uiBlendRgb(0x2D3843UL, p.line, 110U);
        const uint32_t bdCol    = es.jobRunning ? COL_CYAN : (es.dryRunPassed ? COL_EMERALD : hairline);
        c.fillRoundRect(8, 108, ICM_LCD_WIDTH - 16, 54, 5, uiBlendRgb(0x10161CUL, p.panel, 88U));
        c.drawRoundRect(8, 108, ICM_LCD_WIDTH - 16, 54, 5, bdCol);

        char idLine[56];
        if (es.detectedTxId != 0U) {
            snprintf(idLine, sizeof(idLine), "0x%03X OS:%s CAL:%s DTC:%u",
                     es.detectedTxId, es.liveOsPn, es.liveCalPn, static_cast<unsigned>(es.dtcCount));
        } else {
            snprintf(idLine, sizeof(idLine), "TCM: AUTO 7E1/7E2 · CAL OS:%s",
                     (ws && ws->calLoaded) ? ws->calInfo.osPn : "--");
        }
        c.setTextDatum(ML_DATUM);
        c.setTextColor(p.bright);
        c.drawString(idLine, 14, 120, &fonts::Font2);

        // Bench Harness Override pill (STRICTLY disabled when 0x110 / 0x7E8 vehicle ECM traffic is seen)
        const bool ecmPresent = es.ecmTrafficDetected || tcmModEcmVehicleTrafficSeen();
        const char* bLbl = ecmPresent ? "IN-CAR (NO OVR)"
                         : (es.benchHarnessOverride ? "BENCH OVR: ON" : "BENCH OVR: OFF");
        const uint32_t bCol = ecmPresent ? p.dim : (es.benchHarnessOverride ? COL_AMBER : COL_SLATE_TX);
        tmuiDrawPillBtn(c, 358, 110, 108, 20, bLbl, uiRecessedWellCol(p), bCol, bCol, &fonts::Font0, es.benchHarnessOverride);

        // Status / Progress bar
        if (es.jobRunning) {
            c.fillRoundRect(14, 132, 452, 9, 3, uiRecessedWellCol(p));
            const int fw = (450 * constrain(static_cast<int>(es.progressPct), 0, 100)) / 100;
            if (fw > 2) c.fillRoundRect(15, 133, fw, 7, 2, es.flashLocked ? COL_AMBER : COL_CYAN);
            c.setTextDatum(ML_DATUM);
            c.setTextColor(es.flashLocked ? COL_AMBER : COL_CYAN);
            c.drawString(es.statusLine1, 14, 151, &fonts::Font2);
        } else {
            c.setTextDatum(ML_DATUM);
            c.setTextColor(es.lastJob != TCM_JOB_NONE ? (es.lastJobOk ? COL_EMERALD : COL_AMBER) : COL_SLATE_TX);
            c.drawString(es.statusLine1, 14, 137, &fonts::Font2);
            if (es.statusLine2[0]) {
                c.setTextColor(p.dim);
                c.drawString(es.statusLine2, 14, 152, &fonts::Font0);
            }
        }
    }

    // 3. Diagnostic & Dry-Run Touch Action Grid (y = 165..238)
    if (c.intersectsY(165, 74)) {
        const bool busy = es.jobRunning;
        const bool adaptArmed = (u.resetAdaptArmMs != 0UL) && (static_cast<int32_t>(nowMs - u.resetAdaptArmMs) < 0);
        const bool clrArmed   = (u.clearDtcArmMs != 0UL)   && (static_cast<int32_t>(nowMs - u.clearDtcArmMs) < 0);

        tmuiDrawPillBtn(c, 8, 165, 228, 35, "BACKUP LIVE TCM",
                        uiRecessedWellCol(p), busy ? p.dim : COL_CYAN, busy ? p.dim : p.bright, &g_font24);
        tmuiDrawPillBtn(c, 244, 165, 228, 35,
                        adaptArmed ? "CONFIRM RESET ($AE 08)" : "RESET ADAPTATIONS",
                        adaptArmed ? 0x2A1A04UL : uiRecessedWellCol(p),
                        busy ? p.dim : (adaptArmed ? COL_AMBER : p.primary),
                        busy ? p.dim : (adaptArmed ? COL_AMBER : p.bright),
                        adaptArmed ? static_cast<const lgfx::IFont*>(&fonts::Font2) : static_cast<const lgfx::IFont*>(&g_font24),
                        adaptArmed);

        tmuiDrawPillBtn(c, 8, 203, 148, 35, "READ DTCs",
                        uiRecessedWellCol(p), busy ? p.dim : p.line, busy ? p.dim : p.bright, &g_font24);
        tmuiDrawPillBtn(c, 164, 203, 148, 35,
                        clrArmed ? "CONFIRM CLEAR" : "CLEAR DTCs",
                        clrArmed ? 0x2A0C0CUL : uiRecessedWellCol(p),
                        busy ? p.dim : (clrArmed ? COL_RED : p.line),
                        busy ? p.dim : (clrArmed ? COL_RED : p.bright), &g_font24, clrArmed);
        tmuiDrawPillBtn(c, 320, 203, 152, 35, "VERIFY CAL",
                        uiRecessedWellCol(p), busy ? p.dim : COL_EMERALD, busy ? p.dim : COL_EMERALD, &g_font24);
    }

    // 4. Center Footer Dock: Primary 2-Step [FLASH 64KB CAL TO TCM]
    if (c.intersectsY(TMUI_DOCK_Y, TMUI_DOCK_H)) {
        if (es.jobRunning) {
            tmuiDrawPillBtn(c, 90, TMUI_DOCK_Y, 300, TMUI_DOCK_H,
                            es.flashLocked ? "FLASHING 0x070000 - LOCKED" : "ABORT READ / SCAN",
                            es.flashLocked ? 0x2A1A04UL : 0x2A0C0CUL,
                            es.flashLocked ? COL_AMBER : COL_RED,
                            es.flashLocked ? COL_AMBER : COL_WHITE, &g_font24, true);
        } else {
            const bool osMatches = ws && ws->calLoaded && es.identValid &&
                                   (strcmp(es.liveOsPn, ws->calInfo.osPn) == 0);
            const uint32_t flFill = osMatches ? 0x102618UL : uiRecessedWellCol(p);
            const uint32_t flBd   = osMatches ? COL_EMERALD : COL_AMBER;
            const uint32_t flFg   = osMatches ? COL_EMERALD : COL_AMBER;
            tmuiDrawPillBtn(c, 90, TMUI_DOCK_Y, 300, TMUI_DOCK_H,
                            osMatches ? "FLASH TO TCM" : "BACKUP / READ IDs FIRST",
                            flFill, flBd, flFg, &g_font24, osMatches);
        }
    }
}

void tmuiDrawFlashConfirmModal(StripCanvas& c, const TcmModUiState& u, const TcmModWorkspace* ws,
                               const VehicleStateSnapshot& st, uint32_t nowMs) {
    if (!c.intersectsY(0, ICM_LCD_HEIGHT)) return;
    const UiThemePalette& p = g_ui.pal;
    TcmEcuLiveSnapshot es{};
    tcmModCopyEcuSnapshot(es);

    c.fillRect(0, UI_TOP, ICM_LCD_WIDTH, ICM_LCD_HEIGHT - UI_TOP, p.bg);
    c.fillRoundRect(T2_MODAL_X, T2_MODAL_Y, T2_MODAL_W, T2_MODAL_H, 6, uiBlendRgb(0x10161CUL, p.panel, 104U));
    c.drawRoundRect(T2_MODAL_X, T2_MODAL_Y, T2_MODAL_W, T2_MODAL_H, 6, u.flashArmed ? COL_AMBER : p.primary);

    c.setTextDatum(MC_DATUM);
    c.setTextColor(COL_AMBER);
    c.drawString("FLASH 64KB CAL TO SH7055 TCM?", ICM_LCD_WIDTH / 2, T2_MODAL_Y + 22, &g_font24);

    char l1[64], l2[64], l3[64];
    snprintf(l1, sizeof(l1), "ECU 0x%03X OS:%s == CAL OS:%s (CAL %s%s)",
             es.detectedTxId, es.liveOsPn,
             ws ? ws->calInfo.osPn : "--",
             ws ? ws->calInfo.calPn : "--",
             ws ? ws->calInfo.alpha : "");
    snprintf(l2, sizeof(l2), "CSUM 0x%08lX VALID | %lu B MOD | SD BACKUP OK",
             static_cast<unsigned long>(ws ? ws->stats.newCsum0 : 0UL),
             static_cast<unsigned long>(ws ? ws->stats.modifiedBytes : 0UL));
    if (st.batteryMv > 0U) {
        snprintf(l3, sizeof(l3), "Partition 0x070000..0x07FFFF ONLY (OS untouched) | %u.%02uV",
                 static_cast<unsigned>(st.batteryMv / 1000U),
                 static_cast<unsigned>((st.batteryMv % 1000U) / 10U));
    } else {
        snprintf(l3, sizeof(l3), "Partition 0x070000..0x07FFFF ONLY | BENCH HARNESS MODE");
    }

    c.setTextColor(p.bright);
    c.drawString(l1, ICM_LCD_WIDTH / 2, T2_MODAL_Y + 58, &fonts::Font2);
    c.setTextColor(COL_EMERALD);
    c.drawString(l2, ICM_LCD_WIDTH / 2, T2_MODAL_Y + 84, &fonts::Font2);
    c.setTextColor(COL_SLATE_TX);
    c.drawString(l3, ICM_LCD_WIDTH / 2, T2_MODAL_Y + 110, &fonts::Font2);

    c.setTextColor(u.flashArmed ? COL_AMBER : COL_CYAN);
    c.drawString(u.flashArmed ? "STEP 2/2: PRESS & HOLD [HOLD 2S] TO FLASH"
                              : "STEP 1/2: TAP [ARM FLASH] TO ARM",
                 ICM_LCD_WIDTH / 2, T2_MODAL_Y + 136, &fonts::Font2);

    tmuiDrawPillBtn(c, T2_MODAL_CANCEL_X, T2_MODAL_BTN_Y, T2_MODAL_BTN_W, T2_MODAL_BTN_H,
                    "CANCEL", COL_OEM_CHARCOAL, p.line, p.bright, &g_font24, false);

    if (!u.flashArmed) {
        tmuiDrawPillBtn(c, T2_MODAL_OK_X, T2_MODAL_BTN_Y, T2_MODAL_BTN_W, T2_MODAL_BTN_H,
                        "ARM FLASH", 0x221706UL, COL_AMBER, COL_AMBER, &g_font24, true);
    } else {
        drawOemSculptedButton(c, T2_MODAL_OK_X, T2_MODAL_BTN_Y, T2_MODAL_BTN_W, T2_MODAL_BTN_H, 6,
                              0x221706UL, COL_AMBER, u.flashHolding, true);
        if (u.flashHolding) {
            const uint32_t elapsed = min<uint32_t>(TMUI_FLASH_HOLD_MS, nowMs - u.flashHoldStartMs);
            const int fw = static_cast<int>((static_cast<uint64_t>(T2_MODAL_BTN_W - 8) * elapsed) / TMUI_FLASH_HOLD_MS);
            if (fw > 2) {
                c.fillRoundRect(T2_MODAL_OK_X + 4, T2_MODAL_BTN_Y + 4, fw, T2_MODAL_BTN_H - 8, 4, COL_EMERALD);
            }
        }
        c.setTextDatum(MC_DATUM);
        c.setTextColor(u.flashHolding ? COL_BLACK : COL_WHITE);
        c.drawString("HOLD 2S FLASH", T2_MODAL_OK_X + T2_MODAL_BTN_W / 2,
                     T2_MODAL_BTN_Y + T2_MODAL_BTN_H / 2, &g_font24);
    }
}

void tmuiDrawDefaultConfirmModal(StripCanvas& c) {
    if (!c.intersectsY(UI_TOP, ICM_LCD_HEIGHT - UI_TOP)) return;
    const UiThemePalette& p = g_ui.pal;
    c.fillRect(0, UI_TOP, ICM_LCD_WIDTH, ICM_LCD_HEIGHT - UI_TOP, p.bg);
    uiDrawIcmConfirmModal(c,
                          T2_MODAL_X, T2_MODAL_Y, T2_MODAL_W, T2_MODAL_H,
                          "RESET TO DEFAULT?",
                          "Discard unsaved calibration edits?",
                          "Restores all parameters to loaded stock baseline",
                          T2_MODAL_CANCEL_X, T2_MODAL_OK_X, T2_MODAL_BTN_Y, T2_MODAL_BTN_W, T2_MODAL_BTN_H,
                          "CANCEL", "DEFAULT",
                          UI_ACT_STYLE_WARN, false, true,
                          0U, false, p, g_ux.borderStyle,
                          &g_font30, &g_font24, &g_font24);
}

void tcmModUiDraw(StripCanvas& c, ScreenId scr, const VehicleStateSnapshot& st, uint32_t nowMs) {
    if (scr != SCR_TCM_MOD_MAIN) return;
    const TcmModUiState& u = tmui();
    const TcmModWorkspace* ws = tcmModWs();

    if (u.defaultModalOpen) {
        tmuiDrawDefaultConfirmModal(c);
        return;
    }
    if (u.flashModalOpen) {
        tmuiDrawFlashConfirmModal(c, u, ws, st, nowMs);
        return;
    }

    tmuiDrawTopTabs(c, u);
    switch (u.tab) {
        case TMUI_TAB_QUICK:  tmuiDrawQuickTab(c, u, ws); break;
        case TMUI_TAB_CURVES: tmuiDrawCurvesTab(c, u, ws); break;
        case TMUI_TAB_FILES:  tmuiDrawFilesTab(c, u, ws); break;
        case TMUI_TAB_ECU:    tmuiDrawEcuTab(c, u, ws, st, nowMs); break;
        default: break;
    }
}
