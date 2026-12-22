// =============================================================================
// saab_diag_ui.cpp - espTECH32 > SAAB DIAG touchscreen UI fragment
// -----------------------------------------------------------------------------
// #included inside icm2_ui.cpp's anonymous namespace. All private symbols are
// prefixed "sdui" to prevent any collision inside icm2_ui.cpp.
// =============================================================================

struct SaabDiagUiCache {
    SaabDiagStatusView       status{};
    size_t                   modCount = 0U;
    SaabDiagModuleSummary    mods[SAAB_DIAG_MAX_MODULES]{};
    int                      modIndices[SAAB_DIAG_MAX_MODULES]{};
    SaabDiagActiveModuleView active{};
    SaabDiagSecurityView     sec{};
};

struct SaabDiagUiRuntime {
    SaabDiagUiCache* cache            = nullptr;
    uint32_t         syncedSeq        = 0U;
    uint8_t          syncedEra        = 0xFFU;
    uint32_t         lastUiHash       = 0U;
    uint32_t         lastPollMs       = 0U;
    bool             livePollPaused   = false;
    bool             identSubmenuMode = false;
    uint32_t         clearDtcArmUntil = 0U;
    uint32_t         write3BArmUntil  = 0U;
    uint8_t          selectedCfgIdx   = 0U;
    bool             cfgOptSynced     = false;
    int              syncedCfgIdx     = -1;
    uint32_t         bootGuardUntilMs = 0U;
    uint8_t          homeTab          = 0U;   // 0=DIAGNOSTICS, 1=SECURITY / MARRIAGE / KEYS
    uint8_t          secWizMode       = 0U;   // 0=none, 1=ModMarry, 2=Immo, 3=Keys, 4=Nvm/InCar, 5=BenchReman
    uint8_t          secModeAtDepth[8]{};
    uint8_t          secArmAction     = 0U;
    uint32_t         secArmUntil      = 0U;
    bool             secMaskDirty     = false;
    uint8_t          secEdit4A        = 0U;
    uint8_t          secEdit4B        = 0U;
    uint8_t          secEdit4C        = 0U;
    uint32_t         secVinSelMask    = 0U;
    bool             secPinDirty      = false;
    uint8_t          secPinBytes[4]   = {0};
    bool             secOptKeepScl    = false;
    bool             secOptKeepVin    = false;
    bool             secShowTechHex   = false;
    char             titleBuf[36]     = "espTECH32 > SAAB DIAG";
};

SaabDiagUiRuntime s_sdui{};

SaabDiagUiCache* sduiEnsureCache() {
    if (s_sdui.cache) return s_sdui.cache;
    void* p = heap_caps_calloc(1U, sizeof(SaabDiagUiCache), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!p) p = heap_caps_calloc(1U, sizeof(SaabDiagUiCache), MALLOC_CAP_8BIT);
    s_sdui.cache = static_cast<SaabDiagUiCache*>(p);
    return s_sdui.cache;
}

void sduiSyncCache(bool force = false) {
    SaabDiagUiCache* c = sduiEnsureCache();
    if (!c) return;
    const uint32_t seq = saabDiagStateSeq();
    if (!force && seq == s_sdui.syncedSeq) return;
    s_sdui.syncedSeq = seq;
    saabDiagCopyStatus(c->status);
    c->modCount = saabDiagCopyFilteredModules(
        c->status.selectedEraFilter, c->mods, SAAB_DIAG_MAX_MODULES, c->modIndices);
    (void)saabDiagCopyActiveModule(c->active);
    saabDiagCopySecurityView(c->sec);

    if (c->active.loaded &&
        c->active.cfgEdit.cfgIdx >= 0 &&
        c->active.cfgEdit.readValid &&
        (!s_sdui.cfgOptSynced || s_sdui.syncedCfgIdx != c->active.cfgEdit.cfgIdx)) {
        s_sdui.cfgOptSynced = true;
        s_sdui.syncedCfgIdx = c->active.cfgEdit.cfgIdx;
        if (curFrame().screen == SCR_SAAB_DIAG_CFG3B_EDIT &&
            c->active.cfgEdit.matchedOptIdx >= 0 &&
            c->active.cfgEdit.matchedOptIdx < static_cast<int>(c->active.cfgEdit.optionCount)) {
            curFrame().selectedIdx = c->active.cfgEdit.matchedOptIdx;
            const int visH = saabDiagUiListVisH(SCR_SAAB_DIAG_CFG3B_EDIT);
            const int rowH = saabDiagUiRowHeight(SCR_SAAB_DIAG_CFG3B_EDIT);
            const float want = static_cast<float>(curFrame().selectedIdx * rowH - visH / 3);
            const int totH = static_cast<int>(c->active.cfgEdit.optionCount) * rowH;
            const float maxScr = static_cast<float>((totH > visH) ? (totH - visH) : 0);
            curFrame().scrollPx = constrain(want, 0.0f, maxScr);
        }
    }
}

uint32_t sduiBusColor(SaabDiag::BusType bus) {
    switch (bus) {
        case SaabDiag::BusType::PBUS_500K:  return 0x76CBE0UL;
        case SaabDiag::BusType::IBUS_33K3:  return COL_AMBER;
        case SaabDiag::BusType::KLINE_PIN7:
        case SaabDiag::BusType::KLINE_PIN8: return 0xB89CE0UL;
        default:                            return COL_SLATE_TX;
    }
}

void sduiFormatHexBytes(const uint8_t* data, size_t len, size_t maxBytes, char* out, size_t cap) {
    if (!out || cap == 0U) return;
    out[0] = '\0';
    if (!data || len == 0U) {
        strncpy(out, "--", cap - 1U);
        out[cap - 1U] = '\0';
        return;
    }
    const size_t n = (len > maxBytes) ? maxBytes : len;
    size_t pos = 0U;
    for (size_t i = 0U; i < n && (pos + 4U) < cap; ++i) {
        pos += static_cast<size_t>(snprintf(out + pos, cap - pos, "%s%02X", (i > 0U) ? " " : "", data[i]));
    }
    if (len > maxBytes && (pos + 4U) < cap) {
        snprintf(out + pos, cap - pos, "..");
    }
}

// ---- Module Hub 2x2 Tile Grid Geometry (shared by draw & touch hit-test) ---
constexpr int SDUI_HUB_CARD_Y = UI_SUB_BODY_TOP + 3;  // 46
constexpr int SDUI_HUB_CARD_H = 60;                   // 46..106
constexpr int SDUI_HUB_GRID_Y = UI_SUB_BODY_TOP + 67; // 110
constexpr int SDUI_HUB_BTN_W  = 226;
constexpr int SDUI_HUB_BTN_H  = 60;
constexpr int SDUI_HUB_GAP_X  = 12;
constexpr int SDUI_HUB_GAP_Y  = 8;

// ---- Home Locked Vehicle VIN Top Card, Error Card & Bench Retry/Exit Geometry ---
constexpr int SDUI_HOME_TOP_Y   = UI_SUB_BODY_TOP + 3;  // 46 (pure 1:1 diagnostics; no security tab bar)
constexpr int SDUI_HOME_BTN_H   = 36;                   // 46..82
constexpr int SDUI_HOME_VIN_X   = 8;
constexpr int SDUI_HOME_VIN_W   = ICM_LCD_WIDTH - 16;   // 464 (full width; no manual era switcher)
constexpr int SDUI_ERR_CARD_Y   = UI_SUB_BODY_TOP + 70; // 113
constexpr int SDUI_ERR_CARD_H   = 118;                  // 113..231 (< UI_BODY_BOT 242)
constexpr int SDUI_CARD_BTN_Y   = SDUI_ERR_CARD_Y + 76; // 189..221
constexpr int SDUI_CARD_BTN_H   = 32;
constexpr int SDUI_CARD_BTN_W   = 204;
constexpr int SDUI_CARD_L_BTN_X = 28;
constexpr int SDUI_CARD_R_BTN_X = ICM_LCD_WIDTH - 28 - SDUI_CARD_BTN_W; // 248

bool sduiHitCardLeftBtn(int16_t x, int16_t y) {
    return x >= SDUI_CARD_L_BTN_X && x <= (SDUI_CARD_L_BTN_X + SDUI_CARD_BTN_W) &&
           y >= SDUI_CARD_BTN_Y   && y <= (SDUI_CARD_BTN_Y + SDUI_CARD_BTN_H);
}

bool sduiHitCardRightBtn(int16_t x, int16_t y) {
    return x >= SDUI_CARD_R_BTN_X && x <= (SDUI_CARD_R_BTN_X + SDUI_CARD_BTN_W) &&
           y >= SDUI_CARD_BTN_Y   && y <= (SDUI_CARD_BTN_Y + SDUI_CARD_BTN_H);
}

void sduiRequestExitShell() {
    openConfirm(UI_CONFIRM_EXIT, UI_ACT_EXIT_SHELL, saabDiagUiShellHeaderTitle());
}

// ---- Footer Action Button Geometry (sits cleanly between [<] and [>]) -------
constexpr int SDUI_FOOT_Y      = FOOT_BTN_Y;
constexpr int SDUI_FOOT_H      = (FOOT_BTN_H < 47) ? FOOT_BTN_H : 47;
constexpr int SDUI_FOOT_X0     = FOOT_BACK_X + FOOT_BACK_W + 10;
constexpr int SDUI_FOOT_GAP    = 8;
constexpr int SDUI_FOOT_FULL_W = (FOOT_NEXT_X - 10) - SDUI_FOOT_X0;
constexpr int SDUI_FOOT_W      = (SDUI_FOOT_FULL_W - SDUI_FOOT_GAP) / 2;
constexpr int SDUI_FOOT_X1     = SDUI_FOOT_X0 + SDUI_FOOT_W + SDUI_FOOT_GAP;

bool sduiHitFullFootBtn(int16_t x, int16_t y) {
    return y >= SDUI_FOOT_Y && y <= (SDUI_FOOT_Y + SDUI_FOOT_H) &&
           x >= SDUI_FOOT_X0 && x <= (SDUI_FOOT_X0 + SDUI_FOOT_FULL_W);
}

bool sduiHitLeftFootBtn(int16_t x, int16_t y) {
    return y >= SDUI_FOOT_Y && y <= (SDUI_FOOT_Y + SDUI_FOOT_H) &&
           x >= SDUI_FOOT_X0 && x <= (SDUI_FOOT_X0 + SDUI_FOOT_W);
}

bool sduiHitRightFootBtn(int16_t x, int16_t y) {
    return y >= SDUI_FOOT_Y && y <= (SDUI_FOOT_Y + SDUI_FOOT_H) &&
           x >= SDUI_FOOT_X1 && x <= (SDUI_FOOT_X1 + SDUI_FOOT_W);
}

// Headerless CIM Adjustment UI
const char* sduiSecTitle(ScreenId scr);
int      sduiSecListTop(ScreenId scr);
int      sduiSecRowHeight(ScreenId scr);
int      sduiSecItemCount(ScreenId scr, const SaabDiagUiCache* c);
void     sduiSecActivateSelected(ScreenId scr, const VehicleStateSnapshot& st);
bool     sduiSecHandleTap(ScreenId scr, int16_t x, int16_t y, const VehicleStateSnapshot& st);
void     sduiDrawSecSub(StripCanvas& c, ScreenId scr, const SaabDiagUiCache& d, const VehicleStateSnapshot& st, uint32_t nowMs);
void     sduiSecOnModeExit(uint8_t prevMode, uint8_t nextMode);
uint32_t sduiSecExtraUiHash();

// =============================================================================
// Public UI Fragment Queries & Lifecycle
// =============================================================================
bool saabDiagUiIsScreen(ScreenId scr) {
    return scr == SCR_SAAB_DIAG_HOME ||
           scr == SCR_SAAB_DIAG_MODULE ||
           scr == SCR_SAAB_DIAG_DTCS ||
           scr == SCR_SAAB_DIAG_PIDS ||
           scr == SCR_SAAB_DIAG_ACTUATORS ||
           scr == SCR_SAAB_DIAG_CFG3B ||
           scr == SCR_SAAB_DIAG_CFG3B_EDIT;
}

bool saabDiagUiKeepAwake(ScreenId scr) {
    return saabDiagUiIsScreen(scr) || saabDiagBusSessionActive();
}

const char* saabDiagUiTitle(ScreenId scr) {
    SaabDiagUiCache* c = s_sdui.cache;
    const char* code = (c && c->active.loaded && c->active.code[0]) ? c->active.code : "ECU";
    switch (scr) {
        case SCR_SAAB_DIAG_HOME:
            return "GUNK DIAGNOSTICS";
        case SCR_SAAB_DIAG_MODULE:
            snprintf(s_sdui.titleBuf, sizeof(s_sdui.titleBuf), "GUNK DIAG > %s", code);
            return s_sdui.titleBuf;
        case SCR_SAAB_DIAG_DTCS:
            snprintf(s_sdui.titleBuf, sizeof(s_sdui.titleBuf), "%s > TROUBLE CODES", code);
            return s_sdui.titleBuf;
        case SCR_SAAB_DIAG_PIDS:
            snprintf(s_sdui.titleBuf, sizeof(s_sdui.titleBuf),
                     s_sdui.identSubmenuMode ? "%s > IDENTIFICATION ($1A)" : "%s > LIVE DATA", code);
            return s_sdui.titleBuf;
        case SCR_SAAB_DIAG_ACTUATORS:
            snprintf(s_sdui.titleBuf, sizeof(s_sdui.titleBuf), "%s > ACTUATORS ($AE)", code);
            return s_sdui.titleBuf;
        case SCR_SAAB_DIAG_CFG3B:
            if (s_sdui.secWizMode != 0U) return sduiSecTitle(scr);
            snprintf(s_sdui.titleBuf, sizeof(s_sdui.titleBuf), "%s > CONFIGURATION ($3B)", code);
            return s_sdui.titleBuf;
        case SCR_SAAB_DIAG_CFG3B_EDIT:
            if (s_sdui.secWizMode != 0U) return sduiSecTitle(scr);
            snprintf(s_sdui.titleBuf, sizeof(s_sdui.titleBuf), "%s > EDIT $3B CONFIG", code);
            return s_sdui.titleBuf;
        default:
            return saabDiagUiShellHeaderTitle();
    }
}

[[maybe_unused]] void saabDiagUiEnter(const VehicleStateSnapshot& st) {
    if (flasherEngine().isRunning() || flasherBusSessionActive()) {
        showToast("FLASHER BUSY");
        return;
    }
    if (usbSdAppIsActive()) {
        showToast("CLOSE USB SD DRIVE FIRST");
        return;
    }
    if (st.ptMode != PT_OFF || isFlashSafeActive()) {
        showToast("STOP USB PASSTHROUGH FIRST");
        return;
    }
    if (!sduiEnsureCache()) {
        showToast("PSRAM ALLOC ERR");
        return;
    }
    (void)st;
    if (!saabDiagEnterSession(nullptr)) {
        showToast("DIAG INIT FAILED");
        return;
    }
    s_sdui.syncedSeq        = 0U;
    s_sdui.lastUiHash       = 0U;
    s_sdui.livePollPaused   = false;
    s_sdui.identSubmenuMode = false;
    s_sdui.clearDtcArmUntil = 0U;
    s_sdui.write3BArmUntil  = 0U;
    sduiSyncCache(true);
    pushScreen(SCR_SAAB_DIAG_HOME);
}

// Standalone shell root dispatcher: routes ICM_BOOT_SAAB_DIAG, ICM_BOOT_MARRIAGE, ICM_BOOT_KEYS,
// and ICM_BOOT_BENCH_REMAN into the single PSRAM-allocated SaabDiagWorkspace with zero flash duplication.
bool saabDiagUiStartRoot(const VehicleStateSnapshot& st) {
    const SaabDiagLaunchRole role = saabDiagUiGetLaunchRole();
    const uint32_t bootNow  = (millis() != 0U) ? millis() : 1U;
    s_sdui.bootGuardUntilMs = (bootNow + 320UL) | 1UL;
    s_sdui.syncedSeq        = 0U;
    s_sdui.lastUiHash       = 0U;
    s_sdui.livePollPaused   = false;
    s_sdui.identSubmenuMode = false;
    s_sdui.clearDtcArmUntil = 0U;
    s_sdui.write3BArmUntil  = 0U;
    s_sdui.homeTab          = 0U;
    s_sdui.secWizMode       = 0U;
    s_sdui.secArmAction     = 0U;
    s_sdui.secArmUntil      = 0U;
    s_sdui.secMaskDirty     = false;
    s_sdui.secVinSelMask    = 0U;
    s_sdui.secPinDirty      = false;
    s_sdui.secShowTechHex   = false;
    memset(s_sdui.secModeAtDepth, 0, sizeof(s_sdui.secModeAtDepth));
    if (!sduiEnsureCache()) {
        showToast("PSRAM ALLOC ERR");
        return false;
    }
    (void)st;
    if (!saabDiagEnterSession(nullptr, role == SAAB_ROLE_DIAG)) {
        showToast("DIAG INIT FAILED");
        return false;
    }
    if (role == SAAB_ROLE_MARRIAGE || role == SAAB_ROLE_KEYS) {
        // Consolidated headerless CIM Adjustment app (y = 15..319)
        s_sdui.secWizMode       = 6U;
        s_sdui.secModeAtDepth[0]= 6U;
        s_sdui.secModeAtDepth[1]= 6U;
        g_ui.stack[0]           = { SCR_SAAB_DIAG_CFG3B, 0, 0.0f };
    } else {
        g_ui.stack[0]           = { SCR_SAAB_DIAG_HOME, 0, 0.0f };
    }
    sduiSyncCache(true);
    return true;
}

void saabDiagUiOnLeaveScreen(ScreenId leaving) {
    s_sdui.clearDtcArmUntil = 0U;
    s_sdui.write3BArmUntil  = 0U;
    s_sdui.secArmAction     = 0U;
    s_sdui.secArmUntil      = 0U;
    s_sdui.lastUiHash       = 0U;
    if ((leaving == SCR_SAAB_DIAG_CFG3B || leaving == SCR_SAAB_DIAG_CFG3B_EDIT) && s_sdui.secWizMode != 0U) {
        // g_ui.depth has already been decremented by popScreen()
        const uint8_t prevMode = s_sdui.secWizMode;
        const uint8_t d = (g_ui.depth < 8U) ? g_ui.depth : 0U;
        if (s_sdui.secModeAtDepth[d] != 0U || leaving == SCR_SAAB_DIAG_CFG3B) {
            s_sdui.secWizMode = s_sdui.secModeAtDepth[d];
        }
        sduiSecOnModeExit(prevMode, s_sdui.secWizMode);
        if (s_sdui.secWizMode == 0U) {
            s_sdui.secMaskDirty = false;
            s_sdui.secPinDirty  = false;
        }
    } else if (leaving == SCR_SAAB_DIAG_PIDS) {
        s_sdui.identSubmenuMode = false;
    } else if (leaving == SCR_SAAB_DIAG_ACTUATORS) {
        // Guaranteed automatic $AE <cpid> 00 + $20 release on actuator screen exit
        saabDiagRequestReleaseActuator();
    } else if (leaving == SCR_SAAB_DIAG_MODULE) {
        s_sdui.identSubmenuMode = false;
        saabDiagRequestCloseModule();
    } else if (leaving == SCR_SAAB_DIAG_HOME) {
        s_sdui.homeTab      = 0U;
        s_sdui.secWizMode   = 0U;
        saabDiagExitSession();
    }
}

int saabDiagUiListTop(ScreenId scr) {
    if ((scr == SCR_SAAB_DIAG_CFG3B || scr == SCR_SAAB_DIAG_CFG3B_EDIT) && s_sdui.secWizMode != 0U) {
        return sduiSecListTop(scr);
    }
    switch (scr) {
        case SCR_SAAB_DIAG_HOME:       return UI_SUB_BODY_TOP + 62; // 105 (under VIN card + status strip)
        case SCR_SAAB_DIAG_DTCS:       return UI_SUB_BODY_TOP + 3;  // 46
        case SCR_SAAB_DIAG_PIDS:       return UI_SUB_BODY_TOP + 3;  // 46
        case SCR_SAAB_DIAG_ACTUATORS:  return UI_SUB_BODY_TOP + 30; // 73
        case SCR_SAAB_DIAG_CFG3B:      return UI_SUB_BODY_TOP + 3;  // 46
        case SCR_SAAB_DIAG_CFG3B_EDIT: return UI_SUB_BODY_TOP + 73; // 116
        default:                       return UI_SUB_BODY_TOP;
    }
}

int saabDiagUiListVisH(ScreenId scr) {
    const int top = saabDiagUiListTop(scr);
    const int bot = isHeaderlessShellScreen(scr) ? (ICM_LCD_HEIGHT - 2) : (UI_BODY_BOT - 2);
    return (bot > top) ? (bot - top) : 1;
}

int saabDiagUiRowHeight(ScreenId scr) {
    if ((scr == SCR_SAAB_DIAG_CFG3B || scr == SCR_SAAB_DIAG_CFG3B_EDIT) && s_sdui.secWizMode != 0U) {
        return sduiSecRowHeight(scr);
    }
    switch (scr) {
        case SCR_SAAB_DIAG_HOME:       return 52;
        case SCR_SAAB_DIAG_DTCS:       return 64;
        case SCR_SAAB_DIAG_PIDS:       return 50;
        case SCR_SAAB_DIAG_ACTUATORS:  return 52;
        case SCR_SAAB_DIAG_CFG3B:      return 52;
        case SCR_SAAB_DIAG_CFG3B_EDIT: return 50;
        default:                       return 50;
    }
}

int saabDiagUiItemCount(ScreenId scr) {
    SaabDiagUiCache* c = s_sdui.cache;
    if (!c) return 0;
    if ((scr == SCR_SAAB_DIAG_CFG3B || scr == SCR_SAAB_DIAG_CFG3B_EDIT) && s_sdui.secWizMode != 0U) {
        return sduiSecItemCount(scr, c);
    }
    switch (scr) {
        case SCR_SAAB_DIAG_HOME:       return static_cast<int>(c->modCount);
        case SCR_SAAB_DIAG_MODULE:     return 5; // 0..3 tiles + 4 = ECU Identification ($1A)
        case SCR_SAAB_DIAG_DTCS:       return static_cast<int>(c->active.dtcCount);
        case SCR_SAAB_DIAG_PIDS:       return s_sdui.identSubmenuMode ? 10 : static_cast<int>(c->active.pidCount);
        case SCR_SAAB_DIAG_ACTUATORS:  return static_cast<int>(c->active.actCount);
        case SCR_SAAB_DIAG_CFG3B:      return static_cast<int>(c->active.cfgCount);
        case SCR_SAAB_DIAG_CFG3B_EDIT: return static_cast<int>(c->active.cfgEdit.optionCount);
        default:                       return 0;
    }
}

void sduiEnsureRowVisible(ScreenId scr) {
    const int cnt = saabDiagUiItemCount(scr);
    StackFrame& f = curFrame();
    if (cnt <= 0 || scr == SCR_SAAB_DIAG_MODULE) {
        if (cnt <= 0) f.selectedIdx = 0;
        else f.selectedIdx = constrain(f.selectedIdx, 0, cnt - 1);
        f.scrollPx = 0.0f;
        return;
    }
    f.selectedIdx = constrain(f.selectedIdx, 0, cnt - 1);
    const int rowH = saabDiagUiRowHeight(scr);
    const int visH = saabDiagUiListVisH(scr);
    const float top = static_cast<float>(f.selectedIdx * rowH);
    const float bot = top + static_cast<float>(rowH);
    if (top < f.scrollPx) {
        f.scrollPx = top;
    } else if (bot > (f.scrollPx + static_cast<float>(visH))) {
        f.scrollPx = bot - static_cast<float>(visH);
    }
    const int totalH = cnt * rowH;
    const float maxScr = static_cast<float>((totalH > visH) ? (totalH - visH) : 0);
    f.scrollPx = constrain(f.scrollPx, 0.0f, maxScr);
}

void sduiOpenModuleSubScreen(int subIdx) {
    SaabDiagUiCache* c = s_sdui.cache;
    if (!c || !c->active.loaded) {
        showToast("WAIT FOR SHARD LOAD");
        return;
    }
    if (subIdx == 0) {
        s_sdui.clearDtcArmUntil = 0U;
        pushScreen(SCR_SAAB_DIAG_DTCS);
        saabDiagRequestReadDtcs();
    } else if (subIdx == 1) {
        if (c->active.pidCount == 0U) {
            showToast("NO LIVE DATA PIDS IN SHARD");
            return;
        }
        s_sdui.identSubmenuMode = false;
        s_sdui.livePollPaused   = false;
        s_sdui.lastPollMs       = 0U;
        pushScreen(SCR_SAAB_DIAG_PIDS);
        saabDiagRequestPollPids(0U, 6U);
    } else if (subIdx == 2) {
        if (c->active.actCount == 0U) {
            showToast("NO $AE ACTUATORS IN SHARD");
            return;
        }
        pushScreen(SCR_SAAB_DIAG_ACTUATORS);
    } else if (subIdx == 3) {
        if (c->active.cfgCount == 0U) {
            showToast("NO $3B CODING IN SHARD");
            return;
        }
        pushScreen(SCR_SAAB_DIAG_CFG3B);
    } else if (subIdx == 4) {
        s_sdui.identSubmenuMode = true;
        pushScreen(SCR_SAAB_DIAG_PIDS);
        if (!c->active.ident.identRead || (!c->active.ident.anyOk && !c->status.busy)) {
            saabDiagRequestReadIdent();
        }
    }
}

void sduiTriggerWriteOrPreview3B(const VehicleStateSnapshot& st) {
    SaabDiagUiCache* c = s_sdui.cache;
    if (!c || !c->active.loaded) return;
    const SaabDiagCfgEditView& ed = c->active.cfgEdit;
    if (ed.cfgIdx < 0 || ed.optionCount == 0U) return;
    const uint8_t optIdx = static_cast<uint8_t>(
        constrain(curFrame().selectedIdx, 0, static_cast<int>(ed.optionCount) - 1));
    const bool previewOnly = (!ed.verified) || ed.readOnlyPreview;
    const uint32_t nowMs   = millis();

    if (previewOnly) {
        saabDiagRequestWriteCfg3B(static_cast<uint8_t>(ed.cfgIdx), optIdx, true);
        showToast("COMPUTED RMW PREVIEW");
        return;
    }

    const bool busLive = (st.lastTelemMs != 0U) && ((nowMs - st.lastTelemMs) < 2500UL);
    if (busLive && st.speedKph10 > 0U) {
        showToast("PARK VEHICLE TO WRITE $3B");
        return;
    }

    if (s_sdui.write3BArmUntil != 0U && static_cast<int32_t>(nowMs - s_sdui.write3BArmUntil) < 0) {
        s_sdui.write3BArmUntil = 0U;
        saabDiagRequestWriteCfg3B(static_cast<uint8_t>(ed.cfgIdx), optIdx, false);
        showToast("WRITING $3B VARIANT...");
    } else {
        s_sdui.write3BArmUntil = nowMs + 3000UL;
        showToast("TAP WRITE AGAIN TO CONFIRM", 2800UL);
    }
    markDirtyFooter();
}

void saabDiagUiActivateSelected(ScreenId scr, const VehicleStateSnapshot& st) {
    sduiSyncCache();
    SaabDiagUiCache* c = s_sdui.cache;
    if (!c) return;
    StackFrame& f = curFrame();

    switch (scr) {
        case SCR_SAAB_DIAG_HOME:
            if (!c->status.manifestLoaded) {
                saabDiagRequestLoadManifest(nullptr);
                showToast("SCANNING /saab_diag/...");
            } else if (!c->status.vehicleDetected) {
                if (!c->status.busy) {
                    saabDiagRequestAutoDetectVin();
                    showToast("PROBING LIVE VIN...");
                }
            } else if (c->modCount > 0U) {
                const int idx = constrain(f.selectedIdx, 0, static_cast<int>(c->modCount) - 1);
                saabDiagRequestOpenModule(c->modIndices[idx]);
                pushScreen(SCR_SAAB_DIAG_MODULE);
            }
            break;

        case SCR_SAAB_DIAG_MODULE:
            sduiOpenModuleSubScreen(constrain(f.selectedIdx, 0, 4));
            break;

        case SCR_SAAB_DIAG_DTCS:
            saabDiagRequestReadDtcs();
            showToast("READING $A9 $81 DTCs...");
            break;

        case SCR_SAAB_DIAG_PIDS: {
            if (s_sdui.identSubmenuMode) {
                saabDiagRequestReadIdent();
                showToast("READING $1A IDENTIFICATION...");
                break;
            }
            const int rowH = saabDiagUiRowHeight(SCR_SAAB_DIAG_PIDS);
            const uint8_t first = static_cast<uint8_t>(max(0, static_cast<int>(f.scrollPx) / rowH));
            saabDiagRequestPollPids(first, 6U);
            showToast("REFRESHING PIDS...");
            break;
        }

        case SCR_SAAB_DIAG_ACTUATORS:
            if (c->active.actCount > 0U) {
                const uint8_t aIdx = static_cast<uint8_t>(
                    constrain(f.selectedIdx, 0, static_cast<int>(c->active.actCount) - 1));
                const bool isRunning = (c->active.activeActIdx == static_cast<int8_t>(aIdx));
                saabDiagRequestActuator(aIdx, !isRunning);
                showToast(isRunning ? "RELEASING $AE..." : "ACTIVATING $AE...");
            }
            break;

        case SCR_SAAB_DIAG_CFG3B:
            if (s_sdui.secWizMode != 0U) {
                sduiSecActivateSelected(scr, st);
                break;
            }
            if (c->active.cfgCount > 0U) {
                const uint8_t cIdx = static_cast<uint8_t>(
                    constrain(f.selectedIdx, 0, static_cast<int>(c->active.cfgCount) - 1));
                s_sdui.selectedCfgIdx  = cIdx;
                s_sdui.cfgOptSynced    = false;
                s_sdui.syncedCfgIdx    = -1;
                s_sdui.write3BArmUntil = 0U;
                saabDiagRequestReadCfg3B(cIdx);
                pushScreen(SCR_SAAB_DIAG_CFG3B_EDIT);
            }
            break;

        case SCR_SAAB_DIAG_CFG3B_EDIT:
            if (s_sdui.secWizMode != 0U) {
                sduiSecActivateSelected(scr, st);
                break;
            }
            sduiTriggerWriteOrPreview3B(st);
            break;

        default:
            break;
    }
}

void saabDiagUiTap(ScreenId scr, int16_t x, int16_t y, const VehicleStateSnapshot& st) {
    const uint32_t nowMs = millis();
    if (s_sdui.bootGuardUntilMs != 0U && static_cast<int32_t>(nowMs - s_sdui.bootGuardUntilMs) < 0) {
        return;   // 300+ ms startup guard prevents launch tap bounce from triggering EXIT
    }
    sduiSyncCache();
    SaabDiagUiCache* c = s_sdui.cache;
    if (!c) {
        if (sduiHitCardRightBtn(x, y)) {
            sduiRequestExitShell();
        }
        return;
    }

    if ((scr == SCR_SAAB_DIAG_CFG3B || scr == SCR_SAAB_DIAG_CFG3B_EDIT) && s_sdui.secWizMode != 0U) {
        (void)sduiSecHandleTap(scr, x, y, st);
        return;
    }

    // ---- 1. Footer Action Buttons (between [<] and [>]) ---------------------
    if (y >= (FOOT_BTN_Y - 2)) {
        if (scr == SCR_SAAB_DIAG_HOME) {
            if (sduiHitFullFootBtn(x, y) && !c->status.busy) {
                curFrame().selectedIdx = 0;
                curFrame().scrollPx    = 0.0f;
                if (!c->status.manifestLoaded) {
                    saabDiagRequestLoadManifest(nullptr);
                    showToast("RETRYING SD / MANIFEST...");
                } else {
                    saabDiagRequestAutoDetectVin();
                    showToast("SCANNING LIVE VIN & ECUs...");
                }
            }
            return;
        }
        if (scr == SCR_SAAB_DIAG_MODULE) {
            if (sduiHitFullFootBtn(x, y)) {
                curFrame().selectedIdx = 4;
                sduiOpenModuleSubScreen(4);
            }
            return;
        }
        if (scr == SCR_SAAB_DIAG_DTCS) {
            if (sduiHitLeftFootBtn(x, y)) {
                s_sdui.clearDtcArmUntil = 0U;
                saabDiagRequestReadDtcs();
                showToast("READING FAULT CODES...");
            } else if (sduiHitRightFootBtn(x, y)) {
                const bool busLive = (st.lastTelemMs != 0U) && ((nowMs - st.lastTelemMs) < 2500UL);
                if (busLive && st.rpm > 0U) {
                    showToast("STOP ENGINE TO CLEAR");
                } else if (s_sdui.clearDtcArmUntil != 0U &&
                           static_cast<int32_t>(nowMs - s_sdui.clearDtcArmUntil) < 0) {
                    s_sdui.clearDtcArmUntil = 0U;
                    saabDiagRequestClearDtcs();
                    showToast("CLEARING DTCs...");
                } else {
                    s_sdui.clearDtcArmUntil = nowMs + 2800UL;
                    showToast("TAP CLEAR AGAIN");
                }
                markDirtyFooter();
            }
            return;
        }
        if (scr == SCR_SAAB_DIAG_PIDS) {
            if (s_sdui.identSubmenuMode) {
                if (sduiHitLeftFootBtn(x, y)) {
                    saabDiagRequestReadIdent();
                    showToast("READING $1A IDENTIFICATION...");
                } else if (sduiHitRightFootBtn(x, y)) {
                    if (c->active.pidCount == 0U) {
                        showToast("NO LIVE DATA PIDS IN SHARD");
                    } else {
                        s_sdui.identSubmenuMode = false;
                        s_sdui.livePollPaused   = false;
                        s_sdui.lastPollMs       = 0U;
                        curFrame().selectedIdx  = 0;
                        curFrame().scrollPx     = 0.0f;
                        saabDiagRequestPollPids(0U, 6U);
                        markDirtyAll();
                    }
                }
                return;
            }
            if (sduiHitLeftFootBtn(x, y)) {
                s_sdui.livePollPaused = !s_sdui.livePollPaused;
                showToast(s_sdui.livePollPaused ? "LIVE POLL PAUSED" : "LIVE POLL ACTIVE");
                markDirtyFooter();
            } else if (sduiHitRightFootBtn(x, y)) {
                const int rowH = saabDiagUiRowHeight(SCR_SAAB_DIAG_PIDS);
                const uint8_t first = static_cast<uint8_t>(max(0, static_cast<int>(curFrame().scrollPx) / rowH));
                saabDiagRequestPollPids(first, 6U);
                showToast("REFRESHING PIDS...");
            }
            return;
        }
        if (scr == SCR_SAAB_DIAG_ACTUATORS) {
            if (c->active.actCount > 0U) {
                const uint8_t aIdx = static_cast<uint8_t>(
                    constrain(curFrame().selectedIdx, 0, static_cast<int>(c->active.actCount) - 1));
                if (sduiHitLeftFootBtn(x, y)) {
                    saabDiagRequestActuator(aIdx, true);
                    showToast("ACTIVATING $AE...");
                } else if (sduiHitRightFootBtn(x, y)) {
                    if (c->active.activeActIdx >= 0) {
                        saabDiagRequestReleaseActuator();
                    } else {
                        saabDiagRequestActuator(aIdx, false);
                    }
                    showToast("STOPPING $AE ($AE 00 + $20)...");
                }
            }
            return;
        }
        if (scr == SCR_SAAB_DIAG_CFG3B_EDIT) {
            if (sduiHitLeftFootBtn(x, y)) {
                s_sdui.write3BArmUntil = 0U;
                saabDiagRequestReadCfg3B(s_sdui.selectedCfgIdx);
                showToast("RE-READING DID ($1A)...");
            } else if (sduiHitRightFootBtn(x, y)) {
                sduiTriggerWriteOrPreview3B(st);
            }
            return;
        }
        return;
    }

    // ---- 2. Screen Body Hit Testing -----------------------------------------
    if (scr == SCR_SAAB_DIAG_HOME) {
        if (y >= SDUI_HOME_TOP_Y && y <= (SDUI_HOME_TOP_Y + SDUI_HOME_BTN_H + 2) &&
            x >= SDUI_HOME_VIN_X && x <= (SDUI_HOME_VIN_X + SDUI_HOME_VIN_W)) {
            if (!c->status.busy) {
                curFrame().selectedIdx = 0;
                curFrame().scrollPx    = 0.0f;
                if (!c->status.manifestLoaded) {
                    saabDiagRequestLoadManifest(nullptr);
                    showToast("RETRYING SD / MANIFEST...");
                } else {
                    saabDiagRequestAutoDetectVin();
                    showToast("SCANNING LIVE VIN & ECUs...");
                }
            }
            return;
        }
        if (!c->status.manifestLoaded) {
            if (!c->status.busy) {
                if (sduiHitCardLeftBtn(x, y)) {
                    saabDiagRequestLoadManifest(nullptr);
                    showToast("RETRYING SD / MANIFEST...");
                } else if (sduiHitCardRightBtn(x, y)) {
                    sduiRequestExitShell();
                }
            }
            return;
        }
        if (!c->status.vehicleDetected) {
            if (!c->status.busy) {
                if (sduiHitCardLeftBtn(x, y)) {
                    saabDiagRequestAutoDetectVin();
                    showToast("PROBING LIVE VIN...");
                } else if (sduiHitCardRightBtn(x, y)) {
                    sduiRequestExitShell();
                }
            }
            return;
        }
    }

    if (scr == SCR_SAAB_DIAG_MODULE) {
        if (!c->active.loaded && !c->status.busy && c->status.shardErr) {
            if (sduiHitCardLeftBtn(x, y)) {
                if (c->status.lastOpenModIdx >= 0) {
                    saabDiagRequestOpenModule(c->status.lastOpenModIdx);
                    showToast("RETRYING MODULE SHARD...");
                }
            } else if (sduiHitCardRightBtn(x, y)) {
                if (g_ui.depth > 1U) popScreen();
                else sduiRequestExitShell();
            }
            return;
        }
        // Tap on top ECU header card opens Identification ($1A) submenu
        if (x >= 8 && x <= (ICM_LCD_WIDTH - 8) &&
            y >= SDUI_HUB_CARD_Y && y <= (SDUI_HUB_CARD_Y + SDUI_HUB_CARD_H)) {
            curFrame().selectedIdx = 4;
            sduiOpenModuleSubScreen(4);
            return;
        }
        // 2x2 SETTINGS-style ICM2 workflow tiles (exact match to SDUI_HUB_*)
        for (int i = 0; i < 4; ++i) {
            const int col = i % 2;
            const int row = i / 2;
            const int bx  = 8 + col * (SDUI_HUB_BTN_W + SDUI_HUB_GAP_X);
            const int by  = SDUI_HUB_GRID_Y + row * (SDUI_HUB_BTN_H + SDUI_HUB_GAP_Y);
            if (x >= bx && x <= (bx + SDUI_HUB_BTN_W) && y >= by && y <= (by + SDUI_HUB_BTN_H)) {
                curFrame().selectedIdx = i;
                sduiOpenModuleSubScreen(i);
                return;
            }
        }
        return;
    }

    // Scrollable list row tap
    const int listTop = saabDiagUiListTop(scr);
    if (y < listTop || y >= (UI_BODY_BOT - 2)) return;
    const int cnt = saabDiagUiItemCount(scr);
    if (cnt <= 0) return;
    const int rowH = saabDiagUiRowHeight(scr);
    const float relY = static_cast<float>(y - listTop) + curFrame().scrollPx;
    if (relY < 0.0f) return;
    const int hit = static_cast<int>(relY / static_cast<float>(rowH));
    if (hit < 0 || hit >= cnt) return;

    const int prevSel = curFrame().selectedIdx;
    curFrame().selectedIdx = hit;
    sduiEnsureRowVisible(scr);

    if (scr == SCR_SAAB_DIAG_HOME || scr == SCR_SAAB_DIAG_CFG3B) {
        // Single tap opens module or $3B config item directly
        saabDiagUiActivateSelected(scr, st);
    } else if (scr == SCR_SAAB_DIAG_ACTUATORS && prevSel != hit && c->active.activeActIdx >= 0) {
        // Selecting a different actuator row releases any currently running actuator safely
        saabDiagRequestReleaseActuator();
    } else if (scr == SCR_SAAB_DIAG_CFG3B_EDIT && prevSel != hit) {
        s_sdui.write3BArmUntil = 0U;
    }
    markDirtyBody();
    markDirtyFooter();
}

void saabDiagUiTick(ScreenId scr, uint32_t nowMs, const VehicleStateSnapshot& st) {
    (void)st;
    if (!saabDiagUiIsScreen(scr)) return;
    sduiSyncCache();
    SaabDiagUiCache* c = s_sdui.cache;
    if (!c) return;

    if (s_sdui.clearDtcArmUntil != 0U && static_cast<int32_t>(nowMs - s_sdui.clearDtcArmUntil) >= 0) {
        s_sdui.clearDtcArmUntil = 0U;
        markDirtyFooter();
    }
    if (s_sdui.write3BArmUntil != 0U && static_cast<int32_t>(nowMs - s_sdui.write3BArmUntil) >= 0) {
        s_sdui.write3BArmUntil = 0U;
        markDirtyFooter();
    }

    // Continuous background polling of visible Live Data PIDs
    if (scr == SCR_SAAB_DIAG_PIDS && !s_sdui.identSubmenuMode && !s_sdui.livePollPaused &&
        c->active.loaded && c->active.pidCount > 0U && !c->status.busy &&
        (nowMs - s_sdui.lastPollMs) >= 450UL) {
        s_sdui.lastPollMs = nowMs;
        const int rowH = saabDiagUiRowHeight(SCR_SAAB_DIAG_PIDS);
        const uint8_t first = static_cast<uint8_t>(max(0, static_cast<int>(curFrame().scrollPx) / rowH));
        saabDiagRequestPollPids(first, 6U);
    }

    uint32_t h = 2166136261UL;
    h = fnvHash(h, static_cast<uint32_t>(scr));
    h = fnvHash(h, c->status.stateSeq);
    h = fnvHash(h, c->status.busy ? 1U : 0U);
    h = fnvHash(h, c->status.sdMounted ? 1U : 0U);
    h = fnvHash(h, c->status.manifestErr ? 1U : 0U);
    h = fnvHash(h, c->status.shardErr ? 1U : 0U);
    h = fnvHashStr(h, c->status.missingPath);
    if (c->status.busy) h = fnvHash(h, nowMs / 60UL); // smooth indeterminate sweep animation
    h = fnvHash(h, c->status.selectedEraFilter);
    h = fnvHash(h, static_cast<uint32_t>(curFrame().selectedIdx + 1));
    h = fnvHash(h, static_cast<uint32_t>(lroundf(curFrame().scrollPx)));
    h = fnvHash(h, s_sdui.livePollPaused ? 1U : 0U);
    h = fnvHash(h, s_sdui.identSubmenuMode ? 1U : 0U);
    h = fnvHash(h, (s_sdui.clearDtcArmUntil != 0U) ? 1U : 0U);
    h = fnvHash(h, (s_sdui.write3BArmUntil != 0U) ? 1U : 0U);
    h = fnvHash(h, s_sdui.homeTab);
    h = fnvHash(h, s_sdui.secWizMode);
    h = fnvHash(h, s_sdui.secArmAction);
    h = fnvHash(h, s_sdui.secVinSelMask);
    if (s_sdui.secArmUntil != 0U && static_cast<int32_t>(nowMs - s_sdui.secArmUntil) >= 0) {
        s_sdui.secArmAction = 0U;
        s_sdui.secArmUntil  = 0U;
        markDirtyFooter();
    }
    if (s_sdui.homeTab == 1U || s_sdui.secWizMode != 0U) {
        h = fnvHash(h, (s_sdui.secOptKeepScl ? 1U : 0U) |
                       (s_sdui.secOptKeepVin ? 2U : 0U) |
                       (s_sdui.secShowTechHex ? 4U : 0U));
        h = fnvHash(h, sduiSecExtraUiHash());
        h = fnvHash(h, s_sdui.secMaskDirty ? (0x1000000UL | (s_sdui.secEdit4A << 16) | (s_sdui.secEdit4B << 8) | s_sdui.secEdit4C) : 0U);
        h = fnvHash(h, s_sdui.secPinDirty ? (static_cast<uint32_t>(s_sdui.secPinBytes[0]) << 24 |
                                             static_cast<uint32_t>(s_sdui.secPinBytes[1]) << 16 |
                                             static_cast<uint32_t>(s_sdui.secPinBytes[2]) << 8  |
                                             s_sdui.secPinBytes[3]) : 0U);
    }
    h = fnvHash(h, g_ui.themeSeq);
    if (h != s_sdui.lastUiHash) {
        s_sdui.lastUiHash = h;
        if (!isHeaderlessShellScreen(scr)) {
            markDirtySubHeader();
            markDirtyYRange(UI_SUB_BODY_TOP, ICM_LCD_HEIGHT);
        } else {
            markDirtyYRange(UI_CONTENT_TOP, ICM_LCD_HEIGHT);
        }
    }
}

// =============================================================================
// StripCanvas Drawing Helpers (Modern OEM+ Saab ICM2 SETTINGS Design Language)
// =============================================================================
void sduiBusBadgeColors(SaabDiag::BusType bus, uint32_t& fillCol, uint32_t& bdCol, uint32_t& fgCol) {
    switch (bus) {
        case SaabDiag::BusType::PBUS_500K:
            fillCol = 0x0D1920UL; bdCol = 0x458EA3UL; fgCol = 0x8ED5E8UL;
            break;
        case SaabDiag::BusType::IBUS_33K3:
            fillCol = 0x1D1609UL; bdCol = 0xB88328UL; fgCol = 0xEBB85EUL;
            break;
        case SaabDiag::BusType::KLINE_PIN7:
        case SaabDiag::BusType::KLINE_PIN8:
            fillCol = 0x161120UL; bdCol = 0x7D62A3UL; fgCol = 0xC4ADE6UL;
            break;
        default:
            fillCol = 0x11161CUL; bdCol = COL_SLATE_BD; fgCol = COL_SLATE_TX;
            break;
    }
}

void sduiDrawFooterButtons(StripCanvas& c,
                           const char*   leftTxt,
                           UiActionStyle leftStyle,
                           bool          leftArmed,
                           const char*   rightTxt,
                           UiActionStyle rightStyle,
                           bool          rightArmed) {
    if (!c.intersectsY(SDUI_FOOT_Y - 1, SDUI_FOOT_H + 2)) return;
    const UiThemePalette& p = g_ui.pal;
    if (leftTxt && leftTxt[0]) {
        const lgfx::IFont* lf = (c.textWidth(leftTxt, &g_font24) <= (SDUI_FOOT_W - 12))
                                    ? static_cast<const lgfx::IFont*>(&g_font24)
                                    : static_cast<const lgfx::IFont*>(&fonts::Font2);
        uiDrawIcmActionBtn(c, SDUI_FOOT_X0, SDUI_FOOT_Y, SDUI_FOOT_W, SDUI_FOOT_H,
                           leftTxt, nullptr, leftStyle, leftArmed, p, lf);
    }
    if (rightTxt && rightTxt[0]) {
        const lgfx::IFont* rf = (c.textWidth(rightTxt, &g_font24) <= (SDUI_FOOT_W - 12))
                                    ? static_cast<const lgfx::IFont*>(&g_font24)
                                    : static_cast<const lgfx::IFont*>(&fonts::Font2);
        uiDrawIcmActionBtn(c, SDUI_FOOT_X1, SDUI_FOOT_Y, SDUI_FOOT_W, SDUI_FOOT_H,
                           rightTxt, nullptr, rightStyle, rightArmed, p, rf);
    }
}

void sduiDrawFullFooterButton(StripCanvas& c, const char* txt, UiActionStyle style, bool armed) {
    if (!c.intersectsY(SDUI_FOOT_Y - 1, SDUI_FOOT_H + 2) || !txt || !txt[0]) return;
    const UiThemePalette& p = g_ui.pal;
    const lgfx::IFont* f = (c.textWidth(txt, &g_font24) <= (SDUI_FOOT_FULL_W - 14))
                               ? static_cast<const lgfx::IFont*>(&g_font24)
                               : static_cast<const lgfx::IFont*>(&fonts::Font2);
    uiDrawIcmActionBtn(c, SDUI_FOOT_X0, SDUI_FOOT_Y, SDUI_FOOT_FULL_W, SDUI_FOOT_H,
                       txt, nullptr, style, armed, p, f);
}

void sduiDrawScrollbar(StripCanvas& c, int listTop, int visH, int totalH, float scrollPx) {
    uiDrawIcmScrollbar(c, ICM_LCD_WIDTH - SCROLLBAR_W - 4, listTop, visH, totalH, scrollPx, SCROLLBAR_W, g_ui.pal);
}

void sduiDrawHome(StripCanvas& c, const SaabDiagUiCache& d, uint32_t nowMs) {
    const UiThemePalette& p = g_ui.pal;
    const bool hasVehicle   = d.status.vehicleDetected && (d.status.detectedVin[0] != '\0');

    // 1. Matte Saab Full-Width Locked Vehicle Identity Card + Status Strip (pure 1:1 Tech 2 diagnostics)
    if (c.intersectsY(SDUI_HOME_TOP_Y, 58)) {
        const uint32_t matteCard = uiBlendRgb(0x10161CUL, p.panel, 88U);
        const uint32_t hairline  = uiBlendRgb(0x2D3843UL, p.line, 110U);
        const uint32_t bdCol     = d.status.busy ? COL_AMBER : (hasVehicle ? uiBlendRgb(hairline, p.primary, 115U) : hairline);
        c.fillRoundRect(SDUI_HOME_VIN_X, SDUI_HOME_TOP_Y, SDUI_HOME_VIN_W, SDUI_HOME_BTN_H, 5, matteCard);
        c.drawRoundRect(SDUI_HOME_VIN_X, SDUI_HOME_TOP_Y, SDUI_HOME_VIN_W, SDUI_HOME_BTN_H, 5, bdCol);
        c.fillRoundRect(SDUI_HOME_VIN_X + 3, SDUI_HOME_TOP_Y + 5, 3, SDUI_HOME_BTN_H - 10, 1,
                        d.status.busy ? COL_AMBER : (hasVehicle ? p.primary : p.dim));

        char profTag[28];
        if (hasVehicle) {
            snprintf(profTag, sizeof(profTag), "%u %s",
                     static_cast<unsigned>(d.status.detectedYear),
                     saabDiagEraShortLabel(static_cast<uint8_t>(d.status.detectedEra)));
        } else {
            snprintf(profTag, sizeof(profTag), "%s", d.status.busy ? "PROBING..." : "NO VEHICLE");
        }
        const int pillW = min(176, static_cast<int>(c.textWidth(profTag, &fonts::Font2)) + 16);
        const int pillX = SDUI_HOME_VIN_X + SDUI_HOME_VIN_W - pillW - 8;
        uiDrawIcmPillBadge(c, pillX, SDUI_HOME_TOP_Y + 7, pillW, 22,
                           profTag,
                           hasVehicle ? uiBlendRgb(0x0E141AUL, p.primary, 40U) : uiRecessedWellCol(p),
                           hasVehicle ? p.primary : (d.status.busy ? COL_AMBER : hairline),
                           hasVehicle ? p.primary : (d.status.busy ? COL_AMBER : uiSubtleTextCol(p)),
                           &fonts::Font2, 4);

        const char* vinTxt = hasVehicle ? d.status.detectedVin
                           : (d.status.busy ? "SCANNING VEHICLE BUSES..." : "NO VEHICLE DETECTED");
        const int vinMaxW  = pillX - (SDUI_HOME_VIN_X + 14) - 6;
        c.setClipRect(SDUI_HOME_VIN_X + 13, SDUI_HOME_TOP_Y + 2, vinMaxW, SDUI_HOME_BTN_H - 4);
        c.setTextDatum(ML_DATUM);
        c.setTextColor(d.status.busy ? COL_AMBER : (hasVehicle ? p.bright : p.primary));
        const lgfx::IFont* vf = (c.textWidth(vinTxt, &g_font24) <= vinMaxW)
                                    ? static_cast<const lgfx::IFont*>(&g_font24)
                                    : static_cast<const lgfx::IFont*>(&fonts::Font2);
        c.drawString(vinTxt, SDUI_HOME_VIN_X + 14, SDUI_HOME_TOP_Y + SDUI_HOME_BTN_H / 2, vf);
        c.clearClipRect();

        // Compact status & module count bar
        const int stY = SDUI_HOME_TOP_Y + SDUI_HOME_BTN_H + 3;
        c.setClipRect(10, stY, 376, 18);
        c.setTextDatum(ML_DATUM);
        c.setTextColor(d.status.busy ? COL_AMBER : uiSubtleTextCol(p));
        c.drawString(d.status.statusText, 10, stY + 9, &fonts::Font2);
        c.clearClipRect();

        char cntBuf[20];
        snprintf(cntBuf, sizeof(cntBuf), "%u ECU%s",
                 static_cast<unsigned>(d.modCount), d.modCount == 1U ? "" : "S");
        uiDrawIcmPillBadge(c, ICM_LCD_WIDTH - 78, stY, 70, 18, cntBuf,
                           uiRecessedWellCol(p), hairline,
                           hasVehicle ? p.primary : uiSubtleTextCol(p), &fonts::Font2, 4);
    }

    // 2. Equipped ECU List (or Missing-SD Error Card / Clean Bench "NO VEHICLE DETECTED" Card)
    const int listTop = saabDiagUiListTop(SCR_SAAB_DIAG_HOME);
    const int visH    = saabDiagUiListVisH(SCR_SAAB_DIAG_HOME);
    if (c.intersectsY(listTop, visH)) {
        if (!d.status.manifestLoaded) {
            const int ey = SDUI_ERR_CARD_Y;
            const int eh = SDUI_ERR_CARD_H;
            if (d.status.busy) {
                uiDrawIcmRecessedPanel(c, 10, ey, ICM_LCD_WIDTH - 20, eh, p, "SAAB DIAG SHARD DATABASE",
                                       COL_AMBER, 7);
                c.setTextDatum(MC_DATUM);
                c.setTextColor(COL_AMBER);
                c.drawString("LOADING /SAAB_DIAG/manifest.json...", ICM_LCD_WIDTH / 2, ey + 38, &g_font24);
                const uint8_t ph = static_cast<uint8_t>((nowMs / 8UL) & 0xFFU);
                uiDrawIcmProgressBar(c, 44, ey + 64, ICM_LCD_WIDTH - 88, 10, 0U, true, ph, p, COL_AMBER);
                c.setTextColor(uiSubtleTextCol(p));
                c.drawString(d.status.statusText, ICM_LCD_WIDTH / 2, ey + 90, &fonts::Font2);
            } else {
                const char* errHdr  = !d.status.sdMounted ? "SD CARD MOUNT ERROR" : "MISSING SD DATABASE FILE";
                const char* errMain = !d.status.sdMounted ? "SD CARD NOT MOUNTED" : "REQUIRED SD FILE MISSING";
                const char* missP   = d.status.missingPath[0] ? d.status.missingPath : "/SAAB_DIAG/manifest.json";
                uiDrawIcmRecessedPanel(c, 10, ey, ICM_LCD_WIDTH - 20, eh, p, errHdr, COL_RED, 7);
                c.setTextDatum(MC_DATUM);
                c.setTextColor(COL_RED);
                c.drawString(errMain, ICM_LCD_WIDTH / 2, ey + 34, &g_font24);
                c.setTextColor(p.bright);
                c.drawString(missP, ICM_LCD_WIDTH / 2, ey + 54, &fonts::Font2);
                uiDrawIcmActionBtn(c, SDUI_CARD_L_BTN_X, SDUI_CARD_BTN_Y, SDUI_CARD_BTN_W, SDUI_CARD_BTN_H,
                                   "RETRY", nullptr, UI_ACT_STYLE_SUCCESS, false, p, &g_font24, &fonts::Font0, 6);
                uiDrawIcmActionBtn(c, SDUI_CARD_R_BTN_X, SDUI_CARD_BTN_Y, SDUI_CARD_BTN_W, SDUI_CARD_BTN_H,
                                   "EXIT", nullptr, UI_ACT_STYLE_WARN, false, p, &g_font24, &fonts::Font0, 6);
            }
        } else if (!hasVehicle) {
            const int ey = SDUI_ERR_CARD_Y;
            const int eh = SDUI_ERR_CARD_H;
            uiDrawIcmRecessedPanel(c, 10, ey, ICM_LCD_WIDTH - 20, eh, p,
                                   "AUTOMATIC VEHICLE IDENTIFICATION",
                                   d.status.busy ? COL_AMBER : p.line, 7);
            drawLinkBadge(c, ICM_LCD_WIDTH - 166, ey + 5, 72, 17, true,  icmS3BusLinkState(ICM_BUS_PBUS));
            drawLinkBadge(c, ICM_LCD_WIDTH - 88,  ey + 5, 72, 17, false, icmS3BusLinkState(ICM_BUS_IBUS));

            c.setTextDatum(MC_DATUM);
            c.setTextColor(d.status.busy ? COL_AMBER : p.bright);
            c.drawString(d.status.busy ? "SCANNING VEHICLE BUSES..." : "NO VEHICLE DETECTED",
                         ICM_LCD_WIDTH / 2, ey + 34, &g_font24);

            if (d.status.busy) {
                const uint8_t ph = static_cast<uint8_t>((nowMs / 8UL) & 0xFFU);
                uiDrawIcmProgressBar(c, 44, ey + 58, ICM_LCD_WIDTH - 88, 10, 0U, true, ph, p, COL_AMBER);
                c.setTextColor(uiSubtleTextCol(p));
                c.drawString(d.status.statusText, ICM_LCD_WIDTH / 2, ey + 86, &fonts::Font2);
            } else {
                c.setTextColor(uiSubtleTextCol(p));
                c.drawString("Connect OBD-II & turn ignition ON, then tap Retry",
                             ICM_LCD_WIDTH / 2, ey + 54, &fonts::Font2);
                uiDrawIcmActionBtn(c, SDUI_CARD_L_BTN_X, SDUI_CARD_BTN_Y, SDUI_CARD_BTN_W, SDUI_CARD_BTN_H,
                                   "RETRY VIN SCAN", nullptr, UI_ACT_STYLE_SUCCESS, false, p, &g_font24, &fonts::Font0, 6);
                uiDrawIcmActionBtn(c, SDUI_CARD_R_BTN_X, SDUI_CARD_BTN_Y, SDUI_CARD_BTN_W, SDUI_CARD_BTN_H,
                                   "EXIT", nullptr, UI_ACT_STYLE_WARN, false, p, &g_font24, &fonts::Font0, 6);
            }
        } else {
            const int rowH    = saabDiagUiRowHeight(SCR_SAAB_DIAG_HOME);
            const int scrollY = static_cast<int>(lroundf(curFrame().scrollPx));
            const int selIdx  = curFrame().selectedIdx;
            const int rowW    = ICM_LCD_WIDTH - SCROLLBAR_W - 14;

            c.setClipRect(0, listTop, ICM_LCD_WIDTH, visH);
            for (int i = 0; i < static_cast<int>(d.modCount); ++i) {
                const int ry = listTop + i * rowH - scrollY;
                if ((ry + rowH) <= listTop || ry >= (listTop + visH)) continue;
                if (!c.intersectsY(ry, rowH)) continue;

                const SaabDiagModuleSummary& m = d.mods[i];
                const bool sel = (i == selIdx);
                uint32_t bFill = 0U, bBd = 0U, bFg = 0U;
                sduiBusBadgeColors(m.bus, bFill, bBd, bFg);

                char title[60];
                snprintf(title, sizeof(title), "%s  %s", m.code, m.name);
                char sub[64];
                snprintf(sub, sizeof(sub), "ONLINE · PID:%u   ACT:%u   $3B:%u",
                         static_cast<unsigned>(m.cntPids),
                         static_cast<unsigned>(m.cntActs),
                         static_cast<unsigned>(m.cntCfg3B));

                const lgfx::IFont* mtf = (c.textWidth(title, &g_font30) <= 326)
                                             ? static_cast<const lgfx::IFont*>(&g_font30)
                                             : static_cast<const lgfx::IFont*>(&g_font24);
                uiDrawIcmCardRow(c, 8, ry + 2, rowW, rowH - 4, p, g_ux.borderStyle, sel,
                                 title, sub, mtf, &fonts::Font2,
                                 saabDiagBusShortLabel(m.bus), bFill, bBd, bFg,
                                 true, 0U, listTop, listTop + visH);
            }
            c.clearClipRect();
            sduiDrawScrollbar(c, listTop, visH, static_cast<int>(d.modCount) * rowH, curFrame().scrollPx);
        }
    }

    const char* footLbl = !d.status.manifestLoaded
                              ? (d.status.busy ? "Loading Database..." : "Retry SD / Manifest")
                              : (d.status.busy ? "Scanning Vehicle..." : (hasVehicle ? "Rescan VIN & ECUs" : "Retry VIN Scan"));
    sduiDrawFullFooterButton(c,
                             footLbl,
                             hasVehicle ? UI_ACT_STYLE_ACCENT : UI_ACT_STYLE_SUCCESS,
                             d.status.busy);
}

void sduiDrawModuleHub(StripCanvas& c, const SaabDiagUiCache& d) {
    const UiThemePalette& p = g_ui.pal;
    const SaabDiagActiveModuleView& m = d.active;

    if (!m.loaded && !d.status.busy && d.status.shardErr) {
        if (c.intersectsY(SDUI_ERR_CARD_Y, SDUI_ERR_CARD_H)) {
            const int ey = SDUI_ERR_CARD_Y;
            const int eh = SDUI_ERR_CARD_H;
            const char* errHdr  = !d.status.sdMounted ? "SD CARD MOUNT ERROR" : "MISSING PROFILE SHARD";
            const char* errMain = !d.status.sdMounted ? "SD CARD NOT MOUNTED" : "MODULE SHARD NOT FOUND";
            const char* missP   = d.status.missingPath[0] ? d.status.missingPath : "/SAAB_DIAG/modules/*.json";
            uiDrawIcmRecessedPanel(c, 10, ey, ICM_LCD_WIDTH - 20, eh, p, errHdr, COL_RED, 7);
            c.setTextDatum(MC_DATUM);
            c.setTextColor(COL_RED);
            c.drawString(errMain, ICM_LCD_WIDTH / 2, ey + 38, &g_font24);
            c.setTextColor(p.bright);
            c.drawString(missP, ICM_LCD_WIDTH / 2, ey + 62, &fonts::Font2);
            uiDrawIcmActionBtn(c, SDUI_CARD_L_BTN_X, SDUI_CARD_BTN_Y, SDUI_CARD_BTN_W, SDUI_CARD_BTN_H,
                               "RETRY", nullptr, UI_ACT_STYLE_SUCCESS, false, p, &g_font24, &fonts::Font0, 6);
            uiDrawIcmActionBtn(c, SDUI_CARD_R_BTN_X, SDUI_CARD_BTN_Y, SDUI_CARD_BTN_W, SDUI_CARD_BTN_H,
                               "EXIT", nullptr, UI_ACT_STYLE_WARN, false, p, &g_font24, &fonts::Font0, 6);
        }
        return;
    }

    // 1. Matte Saab ICM2 ECU Session & Protocol Telemetry Header Panel
    if (c.intersectsY(SDUI_HUB_CARD_Y, SDUI_HUB_CARD_H + 2)) {
        const uint32_t bCol = sduiBusColor(m.bus);
        const uint32_t bdCol = d.status.busy ? COL_AMBER : (m.commOk ? p.primary : p.line);
        uiDrawIcmRecessedPanel(c, 8, SDUI_HUB_CARD_Y, ICM_LCD_WIDTH - 16, SDUI_HUB_CARD_H,
                               p, nullptr, bdCol, 6);
        c.fillRoundRect(11, SDUI_HUB_CARD_Y + 6, 4, SDUI_HUB_CARD_H - 12, 2,
                        m.commOk ? p.primary : p.dim);

        char hdr[60];
        if (m.loaded) {
            snprintf(hdr, sizeof(hdr), "%s  %s", m.code, m.name);
        } else {
            snprintf(hdr, sizeof(hdr), "LOADING MODULE SHARD...");
        }
        c.setClipRect(20, SDUI_HUB_CARD_Y + 2, 336, 24);
        c.setTextDatum(ML_DATUM);
        c.setTextColor(p.bright);
        c.drawString(hdr, 20, SDUI_HUB_CARD_Y + 13, &g_font24);
        c.clearClipRect();

        const char* badge = d.status.busy ? "BUSY" : (m.commOk ? "ECU ONLINE" : (m.loaded ? "READY" : "WAIT"));
        const uint32_t badgeFill = d.status.busy ? 0x221706UL
                                 : (m.commOk ? uiBlendRgb(0x0E141AUL, p.primary, 42U)
                                             : uiBlendRgb(0x0E1318UL, p.panel, 80U));
        const uint32_t badgeCol  = d.status.busy ? COL_AMBER  : (m.commOk ? p.primary : bCol);
        uiDrawIcmPillBadge(c, ICM_LCD_WIDTH - 110, SDUI_HUB_CARD_Y + 5, 96, 18,
                           badge, badgeFill, badgeCol, badgeCol, &fonts::Font0, 4);

        char busLine[72];
        if (m.proto == SaabDiag::ProtocolType::ISO14230_KWP2000) {
            snprintf(busLine, sizeof(busLine), "%s  |  ISO 14230 KWP2000 (10.4K)", saabDiagBusShortLabel(m.bus));
        } else if (m.bus == SaabDiag::BusType::IBUS_33K3 && m.wakeupId != 0U) {
            snprintf(busLine, sizeof(busLine), "%s 33.3K  |  TX:%03X  RX:%03X  UUDT:%03X  HV:%03X",
                     saabDiagBusShortLabel(m.bus),
                     static_cast<unsigned>(m.reqId),
                     static_cast<unsigned>(m.respId),
                     static_cast<unsigned>(m.uudtId),
                     static_cast<unsigned>(m.wakeupId));
        } else {
            snprintf(busLine, sizeof(busLine), "%s %luk  |  TX:0x%03X  RX:0x%03X  UUDT:0x%03X",
                     saabDiagBusShortLabel(m.bus),
                     static_cast<unsigned long>(m.baudRate / 1000UL),
                     static_cast<unsigned>(m.reqId),
                     static_cast<unsigned>(m.respId),
                     static_cast<unsigned>(m.uudtId));
        }
        c.setTextDatum(ML_DATUM);
        c.setTextColor(bCol);
        c.drawString(busLine, 20, SDUI_HUB_CARD_Y + 32, &fonts::Font2);

        c.setClipRect(20, SDUI_HUB_CARD_Y + 42, ICM_LCD_WIDTH - 36, 16);
        char idLine[88];
        if (!d.status.busy && m.ident.anyOk) {
            const char* bestPn = (strcmp(m.ident.swEndPnCB, "N/A") != 0 && strcmp(m.ident.swEndPnCB, "UNSET") != 0)
                                     ? m.ident.swEndPnCB
                                     : ((strcmp(m.ident.hwPnC1, "N/A") != 0) ? m.ident.hwPnC1 : m.ident.swPnC2);
            snprintf(idLine, sizeof(idLine), "VIN:%s  |  PN:%s %s  (TAP FOR $1A IDENT)",
                     m.ident.vin90, bestPn, m.ident.alphaCode);
            c.setTextColor(p.primary);
            c.drawString(idLine, 20, SDUI_HUB_CARD_Y + 49, &fonts::Font0);
        } else {
            c.setTextColor(d.status.busy ? COL_AMBER : uiSubtleTextCol(p));
            c.drawString(d.status.statusText, 20, SDUI_HUB_CARD_Y + 49, &fonts::Font0);
        }
        c.clearClipRect();
    }

    // 2. 2x2 Saab Matte Workflow Tile Grid (Pure 1:1 Tech 2 Diagnostics)
    const char* titles[4] = {
        "Trouble Codes",
        "Live Data",
        "Actuators",
        "Configuration"
    };
    const bool isKwp = (m.proto == SaabDiag::ProtocolType::ISO14230_KWP2000);
    const char* subs[4] = {
        isKwp ? "Read $18 / Clear $14" : "Read $A9 / Clear $04/$A4",
        "Stream $1A / $21 / $22",
        "Bi-Dir $AE/$30 + $3E Hold",
        "Read $1A -> $3B Variant RMW"
    };
    char badges[4][18];
    if (m.dtcScanned) {
        snprintf(badges[0], sizeof(badges[0]), "%u DTC", static_cast<unsigned>(m.dtcCount));
    } else {
        snprintf(badges[0], sizeof(badges[0]), "$A9 $81");
    }
    snprintf(badges[1], sizeof(badges[1]), "%u PID", static_cast<unsigned>(m.pidCount));
    if (m.activeActIdx >= 0) {
        snprintf(badges[2], sizeof(badges[2]), "ACTIVE");
    } else {
        snprintf(badges[2], sizeof(badges[2]), "%u CPID", static_cast<unsigned>(m.actCount));
    }
    snprintf(badges[3], sizeof(badges[3]), "%u OPT", static_cast<unsigned>(m.cfgCount));

    const bool enabled[4] = {
        m.loaded,
        m.loaded && (m.pidCount > 0U),
        m.loaded && (m.actCount > 0U),
        m.loaded && (m.cfgCount > 0U)
    };
    const bool faulted = (m.dtcScanned && m.dtcCount > 0U);
    const uint32_t matteBadge = uiBlendRgb(0x0E1318UL, p.panel, 80U);
    const uint32_t bFills[4] = {
        faulted ? 0x260A0CUL : (m.dtcScanned ? uiBlendRgb(0x0E141AUL, p.primary, 40U) : matteBadge),
        matteBadge,
        (m.activeActIdx >= 0) ? 0x221706UL : matteBadge,
        matteBadge
    };
    const uint32_t bCols[4] = {
        faulted ? COL_RED : p.primary,
        p.primary,
        (m.activeActIdx >= 0) ? COL_AMBER : p.primary,
        p.primary
    };

    for (int i = 0; i < 4; ++i) {
        const int col = i % 2;
        const int row = i / 2;
        const int bx  = 8 + col * (SDUI_HUB_BTN_W + SDUI_HUB_GAP_X);
        const int by  = SDUI_HUB_GRID_Y + row * (SDUI_HUB_BTN_H + SDUI_HUB_GAP_Y);
        if (!c.intersectsY(by, SDUI_HUB_BTN_H)) continue;

        const bool sel = (curFrame().selectedIdx == i);
        uiDrawIcmTileCard(c, bx, by, SDUI_HUB_BTN_W, SDUI_HUB_BTN_H,
                          p, g_ux.borderStyle, sel, enabled[i],
                          titles[i], subs[i],
                          badges[i], bFills[i], enabled[i] ? bCols[i] : p.dim, enabled[i] ? bCols[i] : p.dim,
                          &g_font24, &fonts::Font2,
                          (i == 0 && faulted) ? COL_RED : ((i == 2 && m.activeActIdx >= 0) ? COL_AMBER : 0U));
    }

    sduiDrawFullFooterButton(c,
                             "ECU Identification ($1A)",
                             (curFrame().selectedIdx == 4) ? UI_ACT_STYLE_SUCCESS : UI_ACT_STYLE_ACCENT,
                             curFrame().selectedIdx == 4 || d.status.busy);
}

void sduiDrawDtcs(StripCanvas& c, const SaabDiagUiCache& d, uint32_t nowMs) {
    const UiThemePalette& p = g_ui.pal;
    const SaabDiagActiveModuleView& m = d.active;
    const int listTop = saabDiagUiListTop(SCR_SAAB_DIAG_DTCS);
    const int visH    = saabDiagUiListVisH(SCR_SAAB_DIAG_DTCS);

    if (c.intersectsY(listTop, visH)) {
        if (m.dtcCount == 0U) {
            const int cy = listTop + 16;
            const int ch = 114;
            const uint32_t bd = d.status.busy ? COL_AMBER : (m.dtcScanned ? p.primary : p.line);
            uiDrawIcmRecessedPanel(c, 10, cy, ICM_LCD_WIDTH - 20, ch, p, "GMLAN $A9 $81 FAULT SCANNER", bd, 7);
            c.setTextDatum(MC_DATUM);
            c.setTextColor(d.status.busy ? COL_AMBER : (m.dtcScanned ? p.primary : p.bright));
            const char* headline = d.status.busy ? "QUERYING $A9 $81 UUDT..."
                                 : (m.dtcScanned ? "NO FAULT CODES STORED" : "TAP READ ($A9) TO SCAN ECU");
            c.drawString(headline, ICM_LCD_WIDTH / 2, cy + 46, &g_font24);
            if (d.status.busy) {
                const uint8_t ph = static_cast<uint8_t>((nowMs / 8UL) & 0xFFU);
                uiDrawIcmProgressBar(c, 48, cy + 72, ICM_LCD_WIDTH - 96, 10, 0U, true, ph, p, COL_AMBER);
            }
            c.setTextColor(uiSubtleTextCol(p));
            c.drawString(d.status.statusText, ICM_LCD_WIDTH / 2, cy + 96, &fonts::Font2);
        } else {
            const int rowH    = saabDiagUiRowHeight(SCR_SAAB_DIAG_DTCS);
            const int scrollY = static_cast<int>(lroundf(curFrame().scrollPx));
            const int selIdx  = curFrame().selectedIdx;
            const int rowW    = ICM_LCD_WIDTH - SCROLLBAR_W - 14;

            c.setClipRect(0, listTop, ICM_LCD_WIDTH, visH);
            for (int i = 0; i < static_cast<int>(m.dtcCount); ++i) {
                const int ry = listTop + i * rowH - scrollY;
                if ((ry + rowH) <= listTop || ry >= (listTop + visH)) continue;
                if (!c.intersectsY(ry, rowH)) continue;

                const SaabDiagDtcView& dtc = m.dtcs[i];
                const bool sel      = (i == selIdx);
                const bool isActive = (dtc.statusByte & 0x82U) != 0U;
                const uint32_t sevCol  = isActive ? COL_RED : COL_AMBER;
                const uint32_t sevFill = isActive ? 0x240A0CUL : 0x221706UL;
                const uint32_t hairline = uiBlendRgb(0x2D3843UL, p.line, 110U);
                const uint32_t cardFill = sel
                                              ? uiBlendRgb(uiBlendRgb(0x131B23UL, p.card, 118U), p.primary, 28U)
                                              : uiBlendRgb(0x0E141AUL, p.panel, 76U);
                const uint32_t rimCol   = sel ? uiBlendRgb(hairline, p.primary, 120U) : hairline;

                c.fillRoundRect(8, ry + 2, rowW, rowH - 4, 5, cardFill);
                c.drawRoundRect(8, ry + 2, rowW, rowH - 4, 5, rimCol);
                c.fillRoundRect(10, ry + 7, 3, rowH - 14, 1, sel ? p.primary : sevCol);

                const int textX = 20;
                char codeFull[20];
                snprintf(codeFull, sizeof(codeFull), "%s-%02X", dtc.code, static_cast<unsigned>(dtc.symptomByte));
                c.setTextDatum(ML_DATUM);
                c.setTextColor(sevCol);
                c.drawString(codeFull, textX, ry + 16, &g_font30);

                char stBuf[28];
                snprintf(stBuf, sizeof(stBuf), "%s 0x%02X", dtc.stateStr, static_cast<unsigned>(dtc.statusByte));
                const int pillW = min(136, static_cast<int>(c.textWidth(stBuf, &fonts::Font2)) + 14);
                uiDrawIcmPillBadge(c, 8 + rowW - pillW - 8, ry + 6, pillW, 20,
                                   stBuf, sevFill, sevCol,
                                   isActive ? 0xFF9898UL : 0xFFD060UL, &fonts::Font2, 4);

                const int cy0 = max(listTop, ry + 28);
                const int cy1 = min(listTop + visH, ry + rowH - 3);
                if (cy1 > cy0) {
                    c.setClipRect(textX, cy0, (8 + rowW - 8) - textX, cy1 - cy0);
                    c.setTextDatum(ML_DATUM);
                    c.setTextColor(p.bright);
                    c.drawString(dtc.desc[0] ? dtc.desc : "Saab Module Diagnostic Trouble Code", textX, ry + 38, &fonts::Font2);
                    c.setTextColor(uiSubtleTextCol(p));
                    c.drawString(dtc.symptomStr, textX, ry + 53, &fonts::Font0);
                    c.setClipRect(0, listTop, ICM_LCD_WIDTH, visH);
                }
            }
            c.clearClipRect();
            sduiDrawScrollbar(c, listTop, visH, static_cast<int>(m.dtcCount) * rowH, curFrame().scrollPx);
        }
    }

    const bool isKwp    = (m.proto == SaabDiag::ProtocolType::ISO14230_KWP2000);
    const bool clrArmed = (s_sdui.clearDtcArmUntil != 0U) &&
                          (static_cast<int32_t>(nowMs - s_sdui.clearDtcArmUntil) < 0);
    sduiDrawFooterButtons(c,
                          isKwp ? "Read ($18)" : "Read ($A9)", UI_ACT_STYLE_ACCENT, d.status.busy,
                          clrArmed ? (isKwp ? "Confirm $14" : "Confirm Clear")
                                   : (isKwp ? "Clear ($14)" : "Clear ($A4/$04)"),
                          UI_ACT_STYLE_DANGER, clrArmed);
}

void sduiDrawIdent1A(StripCanvas& c, const SaabDiagUiCache& d) {
    const UiThemePalette& p = g_ui.pal;
    const SaabDiagActiveModuleView& m = d.active;
    const SaabDiagIdentView& id = m.ident;
    const int listTop = saabDiagUiListTop(SCR_SAAB_DIAG_PIDS);
    const int visH    = saabDiagUiListVisH(SCR_SAAB_DIAG_PIDS);
    const int rowH    = saabDiagUiRowHeight(SCR_SAAB_DIAG_PIDS);
    const int scrollY = static_cast<int>(lroundf(curFrame().scrollPx));
    const int rowW    = ICM_LCD_WIDTH - SCROLLBAR_W - 14;

    char addrState[32];
    snprintf(addrState, sizeof(addrState), "%s / %s", id.ecuAddrB0, id.diagState9A);
    const char* labels[10] = {
        "VIN ($1A $90)",
        "System / Engine ($1A $97)",
        "Hardware Part No ($1A $C1)",
        "End-Model Part No ($1A $CB)",
        "Software Part No ($1A $C2)",
        "Base Model Part No ($1A $CC)",
        "Alpha Code ($1A $DB/$DC)",
        "Programming Date ($1A $99)",
        "Shop / Tester Serial ($1A $98)",
        "ECU Addr / State ($B0/$9A)"
    };
    const char* tags[10] = {
        "DID 0x90 · Chassis / Immobilizer VIN",
        "DID 0x97 · GMW3110 System Name",
        "DID 0xC1 · Saab Hardware Part Number",
        "DID 0xCB · Saab End-Model Part Number",
        "DID 0xC2 · Calibration / SW Module PN",
        "DID 0xCC · Saab Base Assembly PN",
        "DID 0xDB/0xDC · Calibration Alpha",
        "DID 0x99 · Last Flash / Config Date",
        "DID 0x98/0xB4 · Repair Shop / Trace ID",
        "DID 0xB0/0x9A · Physical Diagnostic Node"
    };
    const char* vals[10] = {
        id.vin90, id.systemName97, id.hwPnC1, id.swEndPnCB, id.swPnC2,
        id.basePnCC, id.alphaCode, id.progDate99, id.shopSerial98, addrState
    };

    if (c.intersectsY(listTop, visH)) {
        c.setClipRect(0, listTop, ICM_LCD_WIDTH, visH);
        for (int i = 0; i < 10; ++i) {
            const int ry = listTop + i * rowH - scrollY;
            if ((ry + rowH) <= listTop || ry >= (listTop + visH)) continue;
            if (!c.intersectsY(ry, rowH)) continue;

            const bool sel = (i == curFrame().selectedIdx);
            const int ch = rowH - 4;
            const int cy = ry + 2;
            const uint32_t hairline = uiBlendRgb(0x2D3843UL, p.line, 110U);
            const uint32_t cardFill = sel
                                          ? uiBlendRgb(uiBlendRgb(0x131B23UL, p.card, 118U), p.primary, 28U)
                                          : uiBlendRgb(0x0E141AUL, p.panel, 76U);
            c.fillRoundRect(8, cy, rowW, ch, 5, cardFill);
            c.drawRoundRect(8, cy, rowW, ch, 5, sel ? uiBlendRgb(hairline, p.primary, 115U) : hairline);
            if (sel) {
                c.fillRoundRect(10, cy + 5, 3, ch - 10, 1, p.primary);
            }

            const int wellW = 186;
            const int wellX = 8 + rowW - wellW - 6;
            const int wellY = cy + 6;
            const int wellH = ch - 12;
            const char* vStr = (vals[i] && vals[i][0]) ? vals[i] : "N/A";
            const bool hasVal = (strcmp(vStr, "N/A") != 0 && strcmp(vStr, "--") != 0);
            c.fillRoundRect(wellX, wellY, wellW, wellH, 4, uiRecessedWellCol(p));
            c.drawRoundRect(wellX, wellY, wellW, wellH, 4, hasVal ? hairline : p.dim);

            const int lblX = sel ? 20 : 18;
            const int lblMaxW = wellX - lblX - 6;
            const int cy0 = max(listTop, cy + 1);
            const int cy1 = min(listTop + visH, cy + ch - 1);
            if (cy1 > cy0 && lblMaxW > 16) {
                c.setClipRect(lblX, cy0, lblMaxW, cy1 - cy0);
                c.setTextDatum(ML_DATUM);
                c.setTextColor(sel ? p.bright : p.primary);
                const lgfx::IFont* lf = (c.textWidth(labels[i], &g_font24) <= lblMaxW)
                                            ? static_cast<const lgfx::IFont*>(&g_font24)
                                            : static_cast<const lgfx::IFont*>(&fonts::Font2);
                c.drawString(labels[i], lblX, cy + 15, lf);
                c.setTextColor(uiSubtleTextCol(p));
                c.drawString(tags[i], lblX, cy + 34, &fonts::Font0);

                const int wy0 = max(listTop, wellY + 1);
                const int wy1 = min(listTop + visH, wellY + wellH - 1);
                if (wy1 > wy0) {
                    c.setClipRect(wellX + 4, wy0, wellW - 8, wy1 - wy0);
                    c.setTextDatum(MR_DATUM);
                    c.setTextColor(hasVal ? p.bright : p.dim);
                    const lgfx::IFont* vf = (c.textWidth(vStr, &g_font24) <= (wellW - 10))
                                                ? static_cast<const lgfx::IFont*>(&g_font24)
                                                : static_cast<const lgfx::IFont*>(&fonts::Font2);
                    c.drawString(vStr, wellX + wellW - 6, wellY + wellH / 2, vf);
                }
                c.setClipRect(0, listTop, ICM_LCD_WIDTH, visH);
            }
        }
        c.clearClipRect();
        sduiDrawScrollbar(c, listTop, visH, 10 * rowH, curFrame().scrollPx);
    }

    sduiDrawFooterButtons(c,
                          "Refresh ($1A)", UI_ACT_STYLE_ACCENT, d.status.busy,
                          "Live Data >",
                          (m.pidCount > 0U) ? UI_ACT_STYLE_SUCCESS : UI_ACT_STYLE_NEUTRAL,
                          false);
}

void sduiDrawPids(StripCanvas& c, const SaabDiagUiCache& d) {
    if (s_sdui.identSubmenuMode) {
        sduiDrawIdent1A(c, d);
        return;
    }
    const UiThemePalette& p = g_ui.pal;
    const SaabDiagActiveModuleView& m = d.active;
    const int listTop = saabDiagUiListTop(SCR_SAAB_DIAG_PIDS);
    const int visH    = saabDiagUiListVisH(SCR_SAAB_DIAG_PIDS);
    const int rowH    = saabDiagUiRowHeight(SCR_SAAB_DIAG_PIDS);
    const int scrollY = static_cast<int>(lroundf(curFrame().scrollPx));
    const int rowW    = ICM_LCD_WIDTH - SCROLLBAR_W - 14;

    if (c.intersectsY(listTop, visH)) {
        c.setClipRect(0, listTop, ICM_LCD_WIDTH, visH);
        for (int i = 0; i < static_cast<int>(m.pidCount); ++i) {
            const int ry = listTop + i * rowH - scrollY;
            if ((ry + rowH) <= listTop || ry >= (listTop + visH)) continue;
            if (!c.intersectsY(ry, rowH)) continue;

            const SaabDiagPidView& pv = m.pids[i];
            const bool sel = (i == curFrame().selectedIdx);
            const int ch = rowH - 4;
            const int cy = ry + 2;
            const uint32_t hairline = uiBlendRgb(0x2D3843UL, p.line, 110U);
            const uint32_t cardFill = sel
                                          ? uiBlendRgb(uiBlendRgb(0x131B23UL, p.card, 118U), p.primary, 28U)
                                          : uiBlendRgb(0x0E141AUL, p.panel, 76U);
            c.fillRoundRect(8, cy, rowW, ch, 5, cardFill);
            c.drawRoundRect(8, cy, rowW, ch, 5, sel ? uiBlendRgb(hairline, p.primary, 115U) : hairline);
            if (sel) {
                c.fillRoundRect(10, cy + 5, 3, ch - 10, 1, p.primary);
            }

            // Matte Saab charcoal live telemetry readout well on right
            const int wellW = 160;
            const int wellX = 8 + rowW - wellW - 6;
            const int wellY = cy + 6;
            const int wellH = ch - 12;
            const uint32_t wellBg = uiRecessedWellCol(p);
            const uint32_t wellBd = (pv.hasValue && pv.ok) ? hairline : p.dim;
            c.fillRoundRect(wellX, wellY, wellW, wellH, 4, wellBg);
            c.drawRoundRect(wellX, wellY, wellW, wellH, 4, wellBd);

            char tag[16];
            if (pv.service == 0x22U) {
                snprintf(tag, sizeof(tag), "$22:%04X", static_cast<unsigned>(pv.didOrPid));
            } else {
                snprintf(tag, sizeof(tag), "$%02X:%02X",
                         static_cast<unsigned>(pv.service), static_cast<unsigned>(pv.didOrPid & 0xFFU));
            }

            const int lblX = sel ? 20 : 18;
            const int lblMaxW = wellX - lblX - 6;
            const int cy0 = max(listTop, cy + 1);
            const int cy1 = min(listTop + visH, cy + ch - 1);
            if (cy1 > cy0 && lblMaxW > 16) {
                c.setClipRect(lblX, cy0, lblMaxW, cy1 - cy0);
                c.setTextDatum(ML_DATUM);
                c.setTextColor(sel ? p.bright : p.primary);
                const lgfx::IFont* pf = (c.textWidth(pv.name, &g_font30) <= lblMaxW)
                                            ? static_cast<const lgfx::IFont*>(&g_font30)
                                            : static_cast<const lgfx::IFont*>(&g_font24);
                c.drawString(pv.name, lblX, cy + 16, pf);
                c.setTextColor(uiSubtleTextCol(p));
                c.drawString(tag, lblX, cy + 35, &fonts::Font0);

                // Value inside matte telemetry well
                const int wy0 = max(listTop, wellY + 1);
                const int wy1 = min(listTop + visH, wellY + wellH - 1);
                if (wy1 > wy0) {
                    c.setClipRect(wellX + 4, wy0, wellW - 8, wy1 - wy0);
                    c.setTextDatum(MR_DATUM);
                    c.setTextColor(!pv.hasValue ? p.dim : (pv.ok ? p.bright : COL_RED));
                    const lgfx::IFont* vf = (c.textWidth(pv.formatted, &g_font24) <= (wellW - 14))
                                                ? static_cast<const lgfx::IFont*>(&g_font24)
                                                : static_cast<const lgfx::IFont*>(&fonts::Font2);
                    c.drawString(pv.formatted, wellX + wellW - 7, wellY + wellH / 2, vf);
                }
                c.setClipRect(0, listTop, ICM_LCD_WIDTH, visH);
            }
        }
        c.clearClipRect();
        sduiDrawScrollbar(c, listTop, visH, static_cast<int>(m.pidCount) * rowH, curFrame().scrollPx);
    }

    sduiDrawFooterButtons(c,
                          s_sdui.livePollPaused ? "Poll: Paused" : "Poll: Live",
                          s_sdui.livePollPaused ? UI_ACT_STYLE_WARN : UI_ACT_STYLE_SUCCESS,
                          !s_sdui.livePollPaused,
                          "Refresh", UI_ACT_STYLE_ACCENT, d.status.busy);
}

void sduiDrawActuators(StripCanvas& c, const SaabDiagUiCache& d) {
    const UiThemePalette& p = g_ui.pal;
    const SaabDiagActiveModuleView& m = d.active;
    const int bannerY = UI_SUB_BODY_TOP + 2;

    if (c.intersectsY(bannerY, 26)) {
        const bool anyAct = (m.activeActIdx >= 0 && m.activeActIdx < static_cast<int8_t>(m.actCount));
        uiDrawIcmRecessedPanel(c, 8, bannerY, ICM_LCD_WIDTH - 16, 24, p, nullptr,
                               anyAct ? COL_AMBER : p.line, 5);
        char bTxt[68];
        if (anyAct) {
            snprintf(bTxt, sizeof(bTxt), "CPID 0x%02X ACTIVE  |  $3E KEEP-ALIVE RUNNING (AUTO-RELEASE ON EXIT)",
                     static_cast<unsigned>(m.acts[m.activeActIdx].cpid));
        } else {
            snprintf(bTxt, sizeof(bTxt), "%s",
                     d.status.statusText[0] ? d.status.statusText : "SELECT $AE CPID  |  AUTO-RELEASES ON BACK / EXIT");
        }
        c.setTextDatum(MC_DATUM);
        c.setTextColor(anyAct ? COL_AMBER : uiSubtleTextCol(p));
        c.drawString(bTxt, ICM_LCD_WIDTH / 2, bannerY + 12, &fonts::Font2);
    }

    const int listTop = saabDiagUiListTop(SCR_SAAB_DIAG_ACTUATORS);
    const int visH    = saabDiagUiListVisH(SCR_SAAB_DIAG_ACTUATORS);
    const int rowH    = saabDiagUiRowHeight(SCR_SAAB_DIAG_ACTUATORS);
    const int scrollY = static_cast<int>(lroundf(curFrame().scrollPx));
    const int rowW    = ICM_LCD_WIDTH - SCROLLBAR_W - 14;

    if (c.intersectsY(listTop, visH)) {
        c.setClipRect(0, listTop, ICM_LCD_WIDTH, visH);
        for (int i = 0; i < static_cast<int>(m.actCount); ++i) {
            const int ry = listTop + i * rowH - scrollY;
            if ((ry + rowH) <= listTop || ry >= (listTop + visH)) continue;
            if (!c.intersectsY(ry, rowH)) continue;

            const SaabDiagActuatorView& av = m.acts[i];
            const bool sel    = (i == curFrame().selectedIdx);
            const bool active = (m.activeActIdx == static_cast<int8_t>(i));

            char meta[64];
            snprintf(meta, sizeof(meta), "$%02X CPID 0x%02X  |  ON:%s  OFF:%s",
                     static_cast<unsigned>(av.service),
                     static_cast<unsigned>(av.cpid),
                     av.activateHex,
                     av.releaseHex);

            const lgfx::IFont* atf = (c.textWidth(av.name, &g_font30) <= 326)
                                         ? static_cast<const lgfx::IFont*>(&g_font30)
                                         : static_cast<const lgfx::IFont*>(&g_font24);
            uiDrawIcmCardRow(c, 8, ry + 2, rowW, rowH - 4, p, g_ux.borderStyle, sel,
                             av.name, meta, atf, &fonts::Font2,
                             active ? "ACTIVE" : (sel ? "READY" : nullptr),
                             active ? 0x221706UL : uiBlendRgb(0x0E1318UL, p.panel, 80U),
                             active ? COL_AMBER : p.primary,
                             active ? COL_AMBER : p.primary,
                             false, active ? COL_AMBER : 0U,
                             listTop, listTop + visH);
        }
        c.clearClipRect();
        sduiDrawScrollbar(c, listTop, visH, static_cast<int>(m.actCount) * rowH, curFrame().scrollPx);
    }

    const bool anyRunning = (m.activeActIdx >= 0);
    const bool selRunning = (m.activeActIdx >= 0 && m.activeActIdx == curFrame().selectedIdx);
    sduiDrawFooterButtons(c,
                          "Activate ($AE)", UI_ACT_STYLE_SUCCESS, selRunning,
                          "STOP ($AE 00)",
                          anyRunning ? UI_ACT_STYLE_DANGER : UI_ACT_STYLE_WARN,
                          anyRunning);
}

void sduiDrawCfg3BList(StripCanvas& c, const SaabDiagUiCache& d) {
    const UiThemePalette& p = g_ui.pal;
    const SaabDiagActiveModuleView& m = d.active;
    const int listTop = saabDiagUiListTop(SCR_SAAB_DIAG_CFG3B);
    const int visH    = saabDiagUiListVisH(SCR_SAAB_DIAG_CFG3B);
    const int rowH    = saabDiagUiRowHeight(SCR_SAAB_DIAG_CFG3B);
    const int scrollY = static_cast<int>(lroundf(curFrame().scrollPx));
    const int rowW    = ICM_LCD_WIDTH - SCROLLBAR_W - 14;

    if (c.intersectsY(listTop, visH)) {
        c.setClipRect(0, listTop, ICM_LCD_WIDTH, visH);
        for (int i = 0; i < static_cast<int>(m.cfgCount); ++i) {
            const int ry = listTop + i * rowH - scrollY;
            if ((ry + rowH) <= listTop || ry >= (listTop + visH)) continue;
            if (!c.intersectsY(ry, rowH)) continue;

            const SaabDiagCfgItemView& cv = m.cfgs[i];
            const bool sel      = (i == curFrame().selectedIdx);
            const bool canWrite = cv.verified && !cv.readOnlyPreview;

            char meta[64];
            snprintf(meta, sizeof(meta), "DID 0x%02X [B%u & 0x%02X]  |  %u OPT%s%s",
                     static_cast<unsigned>(cv.did),
                     static_cast<unsigned>(cv.byteIdx),
                     static_cast<unsigned>(cv.bitmask),
                     static_cast<unsigned>(cv.optionCount),
                     cv.optionCount == 1U ? "" : "S",
                     cv.requiresSec27 ? "  |  $27 AUTH" : "");

            const lgfx::IFont* ctf = (c.textWidth(cv.name, &g_font30) <= 316)
                                         ? static_cast<const lgfx::IFont*>(&g_font30)
                                         : static_cast<const lgfx::IFont*>(&g_font24);
            uiDrawIcmCardRow(c, 8, ry + 2, rowW, rowH - 4, p, g_ux.borderStyle, sel,
                             cv.name, meta, ctf, &fonts::Font2,
                             canWrite ? "VERIFIED" : "PREVIEW",
                             canWrite ? uiBlendRgb(0x0E141AUL, p.primary, 40U) : 0x221706UL,
                             canWrite ? p.primary : COL_AMBER,
                             canWrite ? p.primary : COL_AMBER,
                             true, 0U, listTop, listTop + visH);
        }
        c.clearClipRect();
        sduiDrawScrollbar(c, listTop, visH, static_cast<int>(m.cfgCount) * rowH, curFrame().scrollPx);
    }
}

void sduiDrawCfg3BEdit(StripCanvas& c, const SaabDiagUiCache& d, uint32_t nowMs) {
    const UiThemePalette& p = g_ui.pal;
    const SaabDiagActiveModuleView& m = d.active;
    const SaabDiagCfgEditView& ed = m.cfgEdit;
    const uint8_t cIdx = s_sdui.selectedCfgIdx;
    const SaabDiagCfgItemView* item = (cIdx < m.cfgCount) ? &m.cfgs[cIdx] : nullptr;
    const bool canWrite = item ? (item->verified && !item->readOnlyPreview) : false;

    // 1. Matte Saab ICM2 $1A DID / $3B RMW Telemetry Panel
    const int cardY = UI_SUB_BODY_TOP + 2;
    if (c.intersectsY(cardY, 69)) {
        const uint32_t bdCol = canWrite ? p.primary : COL_AMBER;
        uiDrawIcmRecessedPanel(c, 8, cardY, ICM_LCD_WIDTH - 16, 68, p, nullptr, bdCol, 6);
        c.fillRoundRect(11, cardY + 6, 4, 56, 2, bdCol);

        c.setClipRect(20, cardY + 2, 332, 22);
        c.setTextDatum(ML_DATUM);
        c.setTextColor(p.bright);
        c.drawString(item ? item->name : "VARIANT CODING", 20, cardY + 13, &g_font24);
        c.clearClipRect();

        uiDrawIcmPillBadge(c, ICM_LCD_WIDTH - 116, cardY + 5, 102, 18,
                           canWrite ? "VERIFIED $3B" : "PREVIEW ONLY",
                           canWrite ? uiBlendRgb(0x0E141AUL, p.primary, 40U) : 0x221706UL,
                           bdCol, bdCol, &fonts::Font0, 4);

        char curLine[88];
        if (!ed.readValid || d.status.busy) {
            snprintf(curLine, sizeof(curLine), "LIVE: %s", d.status.statusText);
        } else {
            snprintf(curLine, sizeof(curLine), "ECU NOW: %s", ed.currentLabel);
        }
        c.setClipRect(20, cardY + 24, ICM_LCD_WIDTH - 34, 20);
        c.setTextDatum(ML_DATUM);
        c.setTextColor(ed.readOk ? p.primary : COL_AMBER);
        c.drawString(curLine, 20, cardY + 34, &fonts::Font2);
        c.clearClipRect();

        char hexLine[88];
        if (ed.hasWriteResult && ed.writeResult.dataLen > ed.byteIdx) {
            snprintf(hexLine, sizeof(hexLine), "DID 0x%02X [B%u & 0x%02X]: 0x%02X -> 0x%02X (%s)",
                     static_cast<unsigned>(ed.did),
                     static_cast<unsigned>(ed.byteIdx),
                     static_cast<unsigned>(ed.bitmask),
                     static_cast<unsigned>(ed.writeResult.beforeBytes[ed.byteIdx]),
                     static_cast<unsigned>(ed.writeResult.afterBytes[ed.byteIdx]),
                     ed.writeResult.previewOnly ? "PREVIEW" : (ed.writeResult.ok ? "VERIFIED OK" : "ERR"));
        } else if (ed.readOk) {
            char rawHex[40];
            sduiFormatHexBytes(ed.rawBytes, ed.rawLen, 10U, rawHex, sizeof(rawHex));
            snprintf(hexLine, sizeof(hexLine), "DID 0x%02X RAW[%u]: %s",
                     static_cast<unsigned>(ed.did),
                     static_cast<unsigned>(ed.rawLen),
                     rawHex);
        } else {
            snprintf(hexLine, sizeof(hexLine), "%s", d.status.statusText);
        }
        c.setClipRect(20, cardY + 45, ICM_LCD_WIDTH - 34, 20);
        c.setTextDatum(ML_DATUM);
        c.setTextColor(uiSubtleTextCol(p));
        c.drawString(hexLine, 20, cardY + 55, &fonts::Font2);
        c.clearClipRect();
    }

    // 2. Options List (OEM Saab ICM2 flat matte rows + solid p.primary bar + &g_font24 labels)
    const int listTop = saabDiagUiListTop(SCR_SAAB_DIAG_CFG3B_EDIT);
    const int visH    = saabDiagUiListVisH(SCR_SAAB_DIAG_CFG3B_EDIT);
    const int rowH    = saabDiagUiRowHeight(SCR_SAAB_DIAG_CFG3B_EDIT);
    const int scrollY = static_cast<int>(lroundf(curFrame().scrollPx));
    const int rowW    = ICM_LCD_WIDTH - SCROLLBAR_W - 14;

    if (c.intersectsY(listTop, visH)) {
        c.setClipRect(0, listTop, ICM_LCD_WIDTH, visH);
        for (int i = 0; i < static_cast<int>(ed.optionCount); ++i) {
            const int ry = listTop + i * rowH - scrollY;
            if ((ry + rowH) <= listTop || ry >= (listTop + visH)) continue;
            if (!c.intersectsY(ry, rowH)) continue;

            const SaabDiagCfgOptionView& ov = ed.options[i];
            const bool sel   = (i == curFrame().selectedIdx);
            const bool isNow = ed.readOk && (ov.maskedVal == ed.currentMasked);

            char rTag[24];
            snprintf(rTag, sizeof(rTag), "%s%s", isNow ? "NOW " : "", ov.hexStr);
            const lgfx::IFont* otf = (c.textWidth(ov.key, &g_font30) <= 320)
                                         ? static_cast<const lgfx::IFont*>(&g_font30)
                                         : static_cast<const lgfx::IFont*>(&g_font24);
            uiDrawIcmCardRow(c, 8, ry + 2, rowW, rowH - 4, p, g_ux.borderStyle, sel,
                             ov.key, nullptr, otf, &fonts::Font2,
                             rTag,
                             isNow ? 0x221706UL : uiBlendRgb(0x0E1318UL, p.panel, 80U),
                             isNow ? COL_AMBER : p.line,
                             isNow ? COL_AMBER : (sel ? p.primary : uiSubtleTextCol(p)),
                             false, isNow ? COL_AMBER : 0U,
                             listTop, listTop + visH);
        }
        c.clearClipRect();
        sduiDrawScrollbar(c, listTop, visH, static_cast<int>(ed.optionCount) * rowH, curFrame().scrollPx);
    }

    const bool wrArmed = canWrite && (s_sdui.write3BArmUntil != 0U) &&
                         (static_cast<int32_t>(nowMs - s_sdui.write3BArmUntil) < 0);
    sduiDrawFooterButtons(c,
                          "Read ($1A)", UI_ACT_STYLE_ACCENT, d.status.busy,
                          canWrite ? (wrArmed ? "Confirm $3B" : "Write ($3B)") : "Preview RMW",
                          canWrite ? (wrArmed ? UI_ACT_STYLE_DANGER : UI_ACT_STYLE_SUCCESS) : UI_ACT_STYLE_WARN,
                          wrArmed);
}

void saabDiagUiDraw(StripCanvas& c, ScreenId scr, const VehicleStateSnapshot& st, uint32_t nowMs) {
    (void)st;
    SaabDiagUiCache* d = sduiEnsureCache();
    if (!d) {
        if (c.intersectsY(SDUI_ERR_CARD_Y, SDUI_ERR_CARD_H)) {
            const UiThemePalette& p = g_ui.pal;
            uiDrawIcmRecessedPanel(c, 10, SDUI_ERR_CARD_Y, ICM_LCD_WIDTH - 20, SDUI_ERR_CARD_H,
                                   p, "SAAB DIAG MEMORY ERROR", COL_RED, 7);
            c.setTextDatum(MC_DATUM);
            c.setTextColor(COL_RED);
            c.drawString("PSRAM CACHE ALLOC FAILED", ICM_LCD_WIDTH / 2, SDUI_ERR_CARD_Y + 46, &g_font24);
            uiDrawIcmActionBtn(c, SDUI_CARD_R_BTN_X, SDUI_CARD_BTN_Y, SDUI_CARD_BTN_W, SDUI_CARD_BTN_H,
                               "EXIT", nullptr, UI_ACT_STYLE_WARN, false, p, &g_font24, &fonts::Font0, 6);
        }
        return;
    }
    switch (scr) {
        case SCR_SAAB_DIAG_HOME:       sduiDrawHome(c, *d, nowMs); break;
        case SCR_SAAB_DIAG_MODULE:     sduiDrawModuleHub(c, *d); break;
        case SCR_SAAB_DIAG_DTCS:       sduiDrawDtcs(c, *d, nowMs); break;
        case SCR_SAAB_DIAG_PIDS:       sduiDrawPids(c, *d); break;
        case SCR_SAAB_DIAG_ACTUATORS:  sduiDrawActuators(c, *d); break;
        case SCR_SAAB_DIAG_CFG3B:
            if (s_sdui.secWizMode != 0U) sduiDrawSecSub(c, scr, *d, st, nowMs);
            else sduiDrawCfg3BList(c, *d);
            break;
        case SCR_SAAB_DIAG_CFG3B_EDIT:
            if (s_sdui.secWizMode != 0U) sduiDrawSecSub(c, scr, *d, st, nowMs);
            else sduiDrawCfg3BEdit(c, *d, nowMs);
            break;
        default:                       break;
    }
}

#include "saab_diag_security_ui_impl.h"
