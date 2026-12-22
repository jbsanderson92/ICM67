// =============================================================================
// flasher_ui.cpp - espTECH32 > FLASHER touchscreen screens (UI FRAGMENT)
// -----------------------------------------------------------------------------
// #included by icm2_ui.cpp inside its anonymous namespace (see flasher_ui.h).
// Uses: StripCanvas, g_ui (palette/stack), g_font24/30, fonts::Font2, COL_*,
// T2_MODAL_* geometry, drawOemSculptedButton(), pushScreen()/popScreen(),
// showToast(), markDirty*(), trigger*HighlightFlash(), curFrame(), MenuRow.
// All private helpers are prefixed "fui" to stay unique inside icm2_ui.cpp.
// =============================================================================

// ---- Tunables ------------------------------------------------------------------------
constexpr uint32_t kFuiArmWindowMs     = 8000UL;   // CONFIRM armed -> must start holding within 8 s
constexpr uint32_t kFuiHoldToStartMs   = 2000UL;   // press & hold CONFIRM for 2 s to start PROGRAM
constexpr uint32_t kFuiAbortArmMs      = 2500UL;   // second [<] within 2.5 s aborts a non-locked job
constexpr uint16_t kFuiMinSupplyMv     = 11500U;   // refuse to arm PROGRAM below this (if voltage known)
constexpr uint16_t kFuiOkSupplyMv      = 12200U;   // green at/above (manifest warnings ask 12.2 V+)
constexpr int      kFuiStatusLines     = 4;
constexpr int      kFuiLineChars       = 72;

struct FuiWrapCache {
    int     key   = -1;
    int     width = 0;
    uint8_t count = 0;
    char    lines[4][kFuiLineChars]{};
};

struct FlasherUiState {
    bool            scanned        = false;
    FlashScanStatus scanStatus     = FLASH_SCAN_NO_SD;
    int             pkgIdx         = -1;

    // PROGRAM / PATCH / 01_ECM CUSTOM PATCH WARNING confirmation modal
    bool            modalOpen            = false;
    FlashMode       modalMode            = FLASH_MODE_PROGRAM;
    bool            modalEcmDownloadOnly = false;
    bool            armed                = false;
    uint32_t        armUntilMs           = 0;
    bool            touchHolding         = false;
    bool            physHolding          = false;
    uint32_t        holdStartMs          = 0;
    uint32_t        modalHash            = 0;

    // Progress screen
    FlashProgressSnapshot snap{};
    uint32_t        lastSeq        = 0;
    FlashEngineState lastState     = FES_IDLE;
    char            lastStatus[sizeof(FlashProgressSnapshot::statusText)]{};
    char            lines[kFuiStatusLines][kFuiLineChars]{};
    uint8_t         lineCount      = 0;
    uint32_t        abortArmUntil  = 0;
    uint32_t        progHash       = 0;
    bool            prevLocked     = false;

    // Detail screen + silent live $1A auto-probe
    uint32_t        detailHash       = 0;
    uint32_t        detailSettleMs   = 0;
    bool            identProbing     = false;
    int             pendingActionIdx = -1;

    FuiWrapCache    descWrap{};
    FuiWrapCache    warnWrap{};
    FuiWrapCache    modalWarnWrap{};
};

FlasherUiState* s_fuiPtr = nullptr;
FlasherUiState& fuiState() {
    if (!s_fuiPtr) {
        void* p = heap_caps_malloc(sizeof(FlasherUiState), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        if (!p) p = heap_caps_malloc(sizeof(FlasherUiState), MALLOC_CAP_8BIT);
        if (p) s_fuiPtr = new (p) FlasherUiState();
    }
    static FlasherUiState* s_fuiFb = nullptr;
    if (!s_fuiPtr && !s_fuiFb) s_fuiFb = new FlasherUiState();
    return s_fuiPtr ? *s_fuiPtr : *s_fuiFb;
}
#define s_fui (fuiState())

// ---- Small helpers ---------------------------------------------------------------------------
const FlashManifest* fuiPkg() {
    return (s_fui.pkgIdx >= 0) ? flasherPkgManager().get(static_cast<size_t>(s_fui.pkgIdx)) : nullptr;
}

const char* fuiBaseName(const char* path) {
    if (!path || !*path) return "";
    const char* s = strrchr(path, '/');
    return s ? s + 1 : path;
}

void fuiCopy(char* dst, size_t cap, const char* src) {
    if (!dst || cap == 0U) return;
    strncpy(dst, src ? src : "", cap - 1U);
    dst[cap - 1U] = '\0';
}

bool fuiInRect(int16_t x, int16_t y, int rx, int ry, int rw, int rh) {
    return x >= rx && x <= (rx + rw) && y >= ry && y <= (ry + rh);
}

bool fuiInFooterBack(int16_t x, int16_t y) {
    return y >= (FOOT_BTN_Y - 2) && x <= (FOOT_BACK_X + FOOT_BACK_W + 4);
}

bool fuiInFooterNext(int16_t x, int16_t y) {
    return y >= (FOOT_BTN_Y - 2) && x >= (FOOT_NEXT_X - 4);
}

// Greedy word wrap using per-glyph widths (bitmap fonts: no kerning). Ellipsis on overflow.
void fuiWrap(StripCanvas& c, const char* text, const lgfx::IFont* font, int width, int maxLines,
             int key, FuiWrapCache& cache) {
    if (cache.key == key && cache.width == width) return;
    cache.key   = key;
    cache.width = width;
    cache.count = 0;
    if (!text) return;
    if (maxLines > 4) maxLines = 4;
    const char* p = text;
    char one[2] = {0, 0};
    while (*p && cache.count < maxLines) {
        while (*p == ' ') p++;
        if (!*p) break;
        int w = 0;
        size_t fit = 0, lastSpace = 0;
        while (p[fit] && fit < static_cast<size_t>(kFuiLineChars - 4)) {
            one[0] = p[fit];
            const int cw = c.textWidth(one, font);
            if (w + cw > width) break;
            w += cw;
            if (p[fit] == ' ') lastSpace = fit;
            fit++;
        }
        size_t take = fit;
        if (p[fit] != '\0' && lastSpace > 0) take = lastSpace;
        if (take == 0) take = (fit > 0) ? fit : 1;
        char* out = cache.lines[cache.count];
        memcpy(out, p, take);
        out[take] = '\0';
        p += take;
        cache.count++;
        if (cache.count == maxLines && *p) {
            // Last allowed line but text remains: trim and append "..."
            size_t n = strlen(out);
            while (n > 0) {
                char tmp[kFuiLineChars + 4];
                memcpy(tmp, out, n);
                memcpy(tmp + n, "...", 4);
                if (c.textWidth(tmp, font) <= width) {
                    memcpy(out, tmp, n + 4);
                    break;
                }
                n--;
            }
        }
    }
}

const lgfx::IFont* fuiFitFont(StripCanvas& c, const char* txt, int maxW) {
    return (c.textWidth(txt, &g_font24) <= maxW) ? static_cast<const lgfx::IFont*>(&g_font24)
                                                 : static_cast<const lgfx::IFont*>(&fonts::Font2);
}

const char* fuiStageName(const FlashProgressSnapshot& s) {
    switch (s.state) {
        case FES_IDLE:            return "STARTING";
        case FES_PRELOAD:         return "VERIFYING PSRAM";
        case FES_BUS_OPEN:
        case FES_IDENT:
        case FES_DISABLE_COMM:
        case FES_PROG_MODE:
        case FES_BITRATE:         return "PREP BUS";
        case FES_SECURITY:        return "AUTH";
        case FES_VERIFY_TARGET:   return "VERIFYING";
        case FES_LOADER_DOWNLOAD:
        case FES_LOADER_EXEC:     return "LOADER";
        case FES_APP_ERASE:       return "ERASING";
        case FES_APP_TRANSFER:    return "PROGRAMMING";
        case FES_FINALIZE:
        case FES_RESTORE:         return "FINALIZING";
        case FES_READ_MEMORY:     return (s.mode == FLASH_MODE_DOWNLOAD) ? "DOWNLOADING" : "READING";
        case FES_SAVE_DUMP:       return (s.mode == FLASH_MODE_DOWNLOAD) ? "SAVING DUMP" : "SAVING BACKUP";
        case FES_DONE:            return "COMPLETE";
        case FES_FAILED:          return "FAILED";
        case FES_ABORTED:         return "ABORTED";
        default:                  return "";
    }
}

const char* fuiModeLabel(FlashMode m) {
    switch (m) {
        case FLASH_MODE_READ_BACKUP: return "READ / BACKUP";
        case FLASH_MODE_DOWNLOAD:    return "DOWNLOAD FW";
        case FLASH_MODE_IDENT:       return "IDENT $1A";
        case FLASH_MODE_DRY_RUN:     return "VERIFY";
        case FLASH_MODE_PATCH:       return "LIVE PATCH";
        case FLASH_MODE_PROGRAM:     return "PROGRAM";
        default:                     return "?";
    }
}

uint32_t fuiModeColor(FlashMode m) {
    if (m == FLASH_MODE_PROGRAM) return COL_RED;
    if (m == FLASH_MODE_PATCH)   return COL_AMBER;
    return (m == FLASH_MODE_DRY_RUN) ? uiBlendRgb(g_ui.pal.primary, g_ui.pal.bright, 96U) : g_ui.pal.primary;
}

bool fuiStateLocked(const FlashProgressSnapshot& s) {
    return s.running && (s.state == FES_APP_ERASE || s.state == FES_APP_TRANSFER ||
                         s.state == FES_LOADER_DOWNLOAD || s.state == FES_LOADER_EXEC);
}

void fuiPushLine(const char* txt) {
    if (!txt || !*txt) return;
    if (s_fui.lineCount > 0 && strncmp(s_fui.lines[s_fui.lineCount - 1], txt, kFuiLineChars - 1) == 0) return;
    if (s_fui.lineCount == kFuiStatusLines) {
        for (int i = 1; i < kFuiStatusLines; i++) memcpy(s_fui.lines[i - 1], s_fui.lines[i], kFuiLineChars);
        s_fui.lineCount--;
    }
    strncpy(s_fui.lines[s_fui.lineCount], txt, kFuiLineChars - 1);
    s_fui.lines[s_fui.lineCount][kFuiLineChars - 1] = '\0';
    s_fui.lineCount++;
}

void fuiDoScan() {
    if (flasherEngine().isRunning()) {
        showToast("FLASHER BUSY");
        return;
    }
    flasherEngine().clearIdentCache();
    s_fui.identProbing     = false;
    s_fui.pendingActionIdx = -1;
    {
        UiBusyLockScope busyLock("SCANNING PACKAGES...", "Reading /FLASHER/ manifests from MicroSD");
        s_fui.scanStatus = flasherPkgManager().scan();
    }
    s_fui.scanned    = true;
    s_fui.pkgIdx     = -1;
    s_fui.descWrap.key = s_fui.warnWrap.key = s_fui.modalWarnWrap.key = -1;
    char msg[32];
    if (s_fui.scanStatus == FLASH_SCAN_NO_SD) {
        snprintf(msg, sizeof(msg), "SD CARD NOT MOUNTED");
    } else if (s_fui.scanStatus == FLASH_SCAN_NO_MEMORY) {
        snprintf(msg, sizeof(msg), "SCAN: OUT OF MEMORY");
    } else {
        snprintf(msg, sizeof(msg), "%u PACKAGE%s FOUND", static_cast<unsigned>(flasherPkgManager().count()),
                 flasherPkgManager().count() == 1U ? "" : "S");
    }
    showToast(msg);
    curFrame().selectedIdx = 0;
    curFrame().scrollPx    = 0.0f;
    g_ui.rowsNeedCheck     = true;
    markDirtyAll();
}

void fuiStartJob(FlashMode mode) {
    String err;
    const int8_t enfOvr = (g_ux.flEnforcePart != 0U) ? 1 : 0;
    if (!flasherEngine().start(mode, static_cast<size_t>(s_fui.pkgIdx), err, enfOvr)) {
        char msg[32];
        fuiCopy(msg, sizeof(msg), err.c_str());
        showToast(msg, 2500UL);
        return;
    }
    s_fui.lineCount     = 0;
    s_fui.lastSeq       = 0;
    s_fui.lastState     = FES_IDLE;
    s_fui.lastStatus[0] = '\0';
    s_fui.abortArmUntil = 0;
    s_fui.progHash      = 0;
    flasherEngine().getSnapshot(s_fui.snap);
    pushScreen(SCR_FLASHER_PROGRESS);
}

void fuiOpenModal(FlashMode mode, bool ecmDownloadOnly = false) {
    releaseAllMomentaryControls(millis(), false, nullptr);
    s_fui.modalOpen            = true;
    s_fui.modalMode            = mode;
    s_fui.modalEcmDownloadOnly = ecmDownloadOnly;
    s_fui.armed                = false;
    s_fui.armUntilMs           = 0;
    s_fui.touchHolding         = false;
    s_fui.physHolding          = false;
    s_fui.holdStartMs          = 0;
    s_fui.modalHash            = 0;
    g_ui.scrollVel             = 0.0f;
    syncTouchModeForCurrentScreen();
    markDirtyAll();
}

void fuiCloseModal() {
    s_fui.modalOpen            = false;
    s_fui.modalEcmDownloadOnly = false;
    s_fui.armed                = false;
    s_fui.touchHolding         = false;
    s_fui.physHolding          = false;
    syncTouchModeForCurrentScreen();
    markDirtyAll();
}

// =============================================================================
// Routing / queries
// =============================================================================
bool flasherUiIsFlasherScreen(ScreenId scr) {
    return scr == SCR_FLASHER_BROWSER || scr == SCR_FLASHER_DETAIL || scr == SCR_FLASHER_PROGRESS;
}

bool flasherUiCapturesNav(ScreenId scr) {
    return s_fui.modalOpen || scr == SCR_FLASHER_PROGRESS;
}

bool flasherUiModalActive() {
    return s_fui.modalOpen;
}

bool flasherUiBackLocked(ScreenId scr) {
    return scr == SCR_FLASHER_PROGRESS && fuiStateLocked(s_fui.snap);
}

bool flasherUiKeepAwake() {
    return s_fui.modalOpen || flasherEngine().isRunning();
}

const char* flasherUiTitle(ScreenId scr) {
    switch (scr) {
        case SCR_FLASHER_BROWSER:  return "MODULE FLASHER";
        case SCR_FLASHER_DETAIL:   return "MODULE FLASHER > PKG";
        case SCR_FLASHER_PROGRESS: return "MODULE FLASHER > RUN";
        default:                   return "MODULE FLASHER";
    }
}

// =============================================================================
// Browser (menu list)
// =============================================================================
[[maybe_unused]] void flasherUiEnterBrowser() {
    pushScreen(SCR_FLASHER_BROWSER);
    fuiDoScan();
}

int flasherUiBuildBrowserRows(MenuRow* rows, int maxRows) {
    int n = 0;
    FlashPackageManager& pm = flasherPkgManager();
    if (maxRows <= 0) return 0;
    MenuRow& r0 = rows[n++];
    fuiCopy(r0.label, sizeof(r0.label), "Refresh Packages");
    if (!s_fui.scanned) {
        snprintf(r0.value, sizeof(r0.value), "SCAN SD");
    } else if (s_fui.scanStatus == FLASH_SCAN_NO_SD) {
        snprintf(r0.value, sizeof(r0.value), "NO SD CARD");
    } else if (pm.skippedCount() > 0U) {
        const uint8_t nPkg  = static_cast<uint8_t>(pm.count() > 99U ? 99U : pm.count());
        const uint8_t nSkip = static_cast<uint8_t>(pm.skippedCount() > 99U ? 99U : pm.skippedCount());
        snprintf(r0.value, sizeof(r0.value), "%u PKG %u SKIP", static_cast<unsigned>(nPkg), static_cast<unsigned>(nSkip));
    } else {
        snprintf(r0.value, sizeof(r0.value), "%u PKG", static_cast<unsigned>(pm.count()));
    }
    r0.hasSubmenu  = false;
    r0.placeholder = true;
    for (size_t i = 0; i < pm.count() && n < maxRows; i++) {
        const FlashManifest* m = pm.get(i);
        MenuRow& r = rows[n++];
        fuiCopy(r.label, sizeof(r.label), m->title);
        snprintf(r.value, sizeof(r.value), "[%.4s|%.5s] v%.4s", m->module[0] ? m->module : "?", m->transport.bus,
                 m->version[0] ? m->version : "-");
        r.hasSubmenu  = true;
        r.placeholder = false;
    }
    return n;
}

void flasherUiActivateBrowserRow(int idx) {
    if (idx <= 0) {
        fuiDoScan();
        return;
    }
    const int pkg = idx - 1;
    if (pkg >= static_cast<int>(flasherPkgManager().count())) return;
    s_fui.pkgIdx           = pkg;
    s_fui.descWrap.key     = s_fui.warnWrap.key = s_fui.modalWarnWrap.key = -1;
    s_fui.detailHash       = 0;
    s_fui.detailSettleMs   = millis() + 220UL;
    s_fui.pendingActionIdx = -1;
    pushScreen(SCR_FLASHER_DETAIL);
}

void flasherUiDrawBrowserOverlay(StripCanvas& c, int rowCount) {
    if (rowCount > 1) return;   // packages listed
    const UiThemePalette& p = g_ui.pal;
    const int rowH = rowHeightForScreen(SCR_FLASHER_BROWSER);
    const int x    = 8;
    const int w    = ICM_LCD_WIDTH - SCROLLBAR_W - 14;
    const int y    = listStartY(SCR_FLASHER_BROWSER) + rowH + 6;
    const int h    = 98;
    if (!c.intersectsY(y, h)) return;

    const bool errState = s_fui.scanned && (s_fui.scanStatus == FLASH_SCAN_NO_SD || s_fui.scanStatus == FLASH_SCAN_NO_MEMORY);
    uiDrawIcmRecessedPanel(c, x, y, w, h, p, "/FLASHER/ PACKAGE REPOSITORY",
                           errState ? COL_AMBER : 0U, 8);
    c.setTextDatum(MC_DATUM);
    c.setTextColor(errState ? COL_AMBER : p.primary);
    c.drawString("NO PACKAGES IN /FLASHER/", x + w / 2, y + 44, &g_font24);

    c.setTextColor(uiSubtleTextCol(p));
    const char* sub = !s_fui.scanned ? "TAP REFRESH ABOVE TO SCAN SD CARD"
                    : (s_fui.scanStatus == FLASH_SCAN_NO_SD) ? "SD CARD MISSING OR NOT MOUNTED"
                    : (flasherPkgManager().skippedCount() > 0U) ? "INVALID manifest.json SKIPPED (CHECK SD PACKAGE)"
                    : "PLACE /FLASHER/<pkg>/manifest.json + .bin ON SD";
    c.drawString(sub, x + w / 2, y + 74, &fonts::Font2);
}

// =============================================================================
// Detail screen
// =============================================================================
struct FuiBtnRect {
    int x, y, w, h;
    bool contains(int16_t px, int16_t py) const {
        return px >= x && px <= (x + w) && py >= y && py <= (y + h);
    }
};

struct FuiDetailLayout {
    uint8_t    count;
    FuiBtnRect btn[4];   // 0=READ, 1=VERIFY, 2=PROGRAM (or 2=PATCH, 3=PROGRAM when patchSigCount > 0)
};

FuiDetailLayout fuiDetailLayout(const FlashManifest* m) {
    FuiDetailLayout L{};
    const bool hasPatch = (m && m->patchSigCount > 0U);
    const int dryH   = 36;
    const int dryY   = UI_BODY_BOT - dryH - 4;
    const int botY   = FOOT_BTN_Y;
    const int botH   = (FOOT_BTN_H < 47) ? FOOT_BTN_H : 47;
    const int botX0  = FOOT_BACK_X + FOOT_BACK_W + 10;
    const int botX1  = FOOT_NEXT_X - 10;
    const int botGap = 8;
    const int botW   = (botX1 - botX0 - botGap) / 2;

    L.btn[0] = { botX0, botY, botW, botH };                       // READ
    if (hasPatch) {
        const int topW = (ICM_LCD_WIDTH - 16 - 8) / 2;
        L.btn[1] = { 8, dryY, topW, dryH };                       // VERIFY
        L.btn[2] = { 8 + topW + 8, dryY, topW, dryH };            // PATCH
        L.btn[3] = { botX0 + botW + botGap, botY, botW, botH };   // PROGRAM
        L.count  = 4U;
    } else {
        L.btn[1] = { 8, dryY, ICM_LCD_WIDTH - 16, dryH };         // VERIFY / DRY RUN
        L.btn[2] = { botX0 + botW + botGap, botY, botW, botH };   // PROGRAM
        L.count  = 3U;
    }
    return L;
}

bool fuiCheckBridgeOnline(const FlashManifest* m, const VehicleStateSnapshot& st) {
    if (!m || isGaugeTestMode()) return true;
    const uint8_t busId = flasherBusIdFromName(m->transport.bus);
    const bool linkOk   = (busId == ICM_BUS_IBUS) ? st.c2LinkOk : st.c1LinkOk;
    if (!linkOk) {
        icm2_notify_error(ERR_SRC_C6_LINK, busId,
                          (busId == ICM_BUS_IBUS) ? "C6_2 I-BUS OFFLINE" : "C6_1 P-BUS OFFLINE", true);
        markDirtySidDock();
        markDirtyFooter();
        return false;
    }
    return true;
}

void flasherUiSwipeDetail(int16_t deltaX) {
    if (s_fui.modalOpen) return;
    const size_t cnt = flasherPkgManager().count();
    if (cnt == 0U) return;
    if (cnt == 1U) {
        showToast("1/1 PACKAGE", 900UL);
        return;
    }
    const int c = static_cast<int>(cnt);
    int idx = (s_fui.pkgIdx >= 0 && s_fui.pkgIdx < c) ? s_fui.pkgIdx : 0;
    if (deltaX < 0) {
        idx = (idx + 1) % c;
    } else if (deltaX > 0) {
        idx = (idx + c - 1) % c;
    } else {
        return;
    }
    s_fui.pkgIdx           = idx;
    s_fui.descWrap.key     = -1;
    s_fui.warnWrap.key     = -1;
    s_fui.modalWarnWrap.key = -1;
    s_fui.detailHash       = 0;
    s_fui.detailSettleMs   = millis() + 250UL;
    s_fui.pendingActionIdx = -1;
    if (g_ui.depth >= 2U && g_ui.stack[g_ui.depth - 2U].screen == SCR_FLASHER_BROWSER) {
        g_ui.stack[g_ui.depth - 2U].selectedIdx = idx + 1;
    }
    g_displayHw.armPageTransition((deltaX < 0) ? -1 : +1,
                                  UI_SUB_BODY_TOP, UI_BODY_BOT,
                                  g_ux.transStyle, g_ui.pal.primary);
    markDirtyYRange(UI_CONTENT_TOP, ICM_LCD_HEIGHT);
}

void flasherUiActivateDetail(int idx, const VehicleStateSnapshot& st) {
    const FlashManifest* m = fuiPkg();
    if (!m) { showToast("PACKAGE UNAVAILABLE"); return; }
    if (flasherEngine().isRunning()) {
        if (s_fui.identProbing) {
            s_fui.pendingActionIdx = idx;
            flasherEngine().requestAbort();
            return;
        }
        showToast("FLASHER BUSY");
        return;
    }
    const char* blockReason = nullptr;
    if (!icm2CheckFlasherLaunchAllowed(st, millis(), blockReason)) {
        showToast(blockReason ? blockReason : "PARK VEHICLE FIRST", 2500UL);
        return;
    }

    const bool hasPatch = (m->patchSigCount > 0U);
    const bool isEcm    = (strcasecmp(m->module, "ECM") == 0);
    const bool writeJob = (hasPatch && (idx == 2 || idx == 3)) || (!hasPatch && idx == 2);

    if (writeJob) {
        const uint8_t busId = flasherBusIdFromName(m->transport.bus);
        FlashLiveIdent liveId{};
        const bool hasLive = flasherEngine().getCachedIdent(
            busId, static_cast<uint16_t>(m->transport.txId), liveId);
        if (flasherHwMismatch(*m, hasLive && liveId.hasEndModelPn, liveId.endModelPn)) {
            showToast("HW MISMATCH — FLASH REFUSED", 2500UL);
            return;
        }
        if (m->previewOnly || !m->programSupported) {
            if (isEcm) {
                fuiOpenModal(FLASH_MODE_DOWNLOAD, true);
            } else {
                showToast("PREVIEW ONLY — FLASH LOCKED", 2400UL);
            }
            return;
        }
    }

    if (!fuiCheckBridgeOnline(m, st)) return;

    if (writeJob) {
        // SD FLASHER > SETTINGS gates (UI layer; the engine back-end is untouched)
        const uint16_t gateMv = uxFlasherMinMv();
        if (gateMv != 0U && st.batteryMv > 0U && st.batteryMv < gateMv) {
            char msg[32];
            snprintf(msg, sizeof(msg), "BATTERY < %.1f V GATE", static_cast<float>(gateMv) / 1000.0f);
            showToast(msg, 2500UL);
            return;
        }
        if (g_ux.flDryRun != 0U) {
            showToast("DRY-RUN MODE: VERIFY ONLY", 2000UL);
            fuiStartJob(FLASH_MODE_DRY_RUN);
            return;
        }
    }
    if (idx == 0) {
        fuiStartJob(FLASH_MODE_DOWNLOAD);
    } else if (idx == 1) {
        fuiStartJob(FLASH_MODE_DRY_RUN);
    } else if (hasPatch && idx == 2) {
        fuiOpenModal(FLASH_MODE_PATCH, false);
    } else if ((!hasPatch && idx == 2) || (hasPatch && idx == 3)) {
        fuiOpenModal(FLASH_MODE_PROGRAM, false);
    }
}

void flasherUiTapDetail(int16_t x, int16_t y, const VehicleStateSnapshot& st) {
    const FuiDetailLayout L = fuiDetailLayout(fuiPkg());
    for (int i = 0; i < static_cast<int>(L.count); i++) {
        if (L.btn[i].contains(x, y)) {
            curFrame().selectedIdx = i;
            markDirtyYRange(L.btn[i].y - 2, L.btn[i].y + L.btn[i].h + 2);
            flasherUiActivateDetail(i, st);
            return;
        }
    }
}

void flasherUiDrawDetail(StripCanvas& c, const VehicleStateSnapshot& st) {
    (void)st;
    const UiThemePalette& p = g_ui.pal;
    const FlashManifest* m  = fuiPkg();
    const FuiDetailLayout L = fuiDetailLayout(m);
    c.setTextSize(1.0f, 1.0f);

    if (!m) {
        uiDrawIcmRecessedPanel(c, 10, UI_SUB_BODY_TOP + 24, ICM_LCD_WIDTH - 20, 84, p, "PACKAGE STATUS", COL_AMBER, 8);
        c.setTextDatum(MC_DATUM);
        c.setTextColor(COL_AMBER);
        c.drawString("PACKAGE UNAVAILABLE", ICM_LCD_WIDTH / 2, UI_SUB_BODY_TOP + 58, &g_font24);
        c.setTextColor(uiSubtleTextCol(p));
        c.drawString("TAP < BACK AND REFRESH SD PACKAGES", ICM_LCD_WIDTH / 2, UI_SUB_BODY_TOP + 86, &fonts::Font2);
        return;
    }

    // Elevated ICM2 package summary card with left phosphor bar & recessed protocol + live $1A well
    const uint8_t busId = flasherBusIdFromName(m->transport.bus);
    FlashLiveIdent liveId{};
    const bool hasLive = flasherEngine().getCachedIdent(busId, static_cast<uint16_t>(m->transport.txId), liveId);
    const char* badgeStr = (s_fui.identProbing && flasherEngine().isRunning())
                               ? "PROBING $1A..."
                               : flasherPackageBadge(*m,
                                                     hasLive && liveId.hasEndModelPn, liveId.endModelPn,
                                                     hasLive && liveId.hasCalPn, liveId.calPn);
    const bool hwBad   = flasherHwMismatch(*m, hasLive && liveId.hasEndModelPn, liveId.endModelPn);
    const bool isEcm   = (strcasecmp(m->module, "ECM") == 0);

    const int cardX = 8;
    const int cardY = UI_SUB_BODY_TOP + 2;   // 45
    const int cardW = ICM_LCD_WIDTH - 16;    // 464
    const int cardH = 80;                    // 45..125
    if (c.intersectsY(cardY, cardH)) {
        const uint32_t cardFill = uiBlendRgb(0x10161CUL, p.panel, 88U);
        const uint32_t hairline = uiBlendRgb(0x2D3843UL, p.line, 110U);
        const uint32_t barCol   = (m->previewOnly || hwBad) ? COL_AMBER : p.primary;
        c.fillRoundRect(cardX, cardY, cardW, cardH, 5, cardFill);
        c.drawRoundRect(cardX, cardY, cardW, cardH, 5, uiBlendRgb(hairline, barCol, 88U));
        c.fillRoundRect(cardX + 3, cardY + 6, 3, cardH - 12, 1, barCol);

        const size_t totalPkgs = flasherPkgManager().count();
        int rightEdge = cardX + cardW - 8;
        if (totalPkgs > 0U) {
            char pgBuf[28];
            snprintf(pgBuf, sizeof(pgBuf), "%d/%u", s_fui.pkgIdx + 1, static_cast<unsigned>(totalPkgs));
            const int pgW = 48;
            uiDrawIcmPillBadge(c, rightEdge - pgW, cardY + 6, pgW, 20, pgBuf,
                               uiRecessedWellCol(p), hairline, p.primary, &fonts::Font2, 4);
            rightEdge -= (pgW + 5);
        }

        char modPill[20];
        snprintf(modPill, sizeof(modPill), "%.4s · %.5s",
                 m->module[0] ? m->module : "ECU", m->transport.bus);
        const int mpW = min(98, static_cast<int>(c.textWidth(modPill, &fonts::Font2)) + 14);
        uiDrawIcmPillBadge(c, rightEdge - mpW, cardY + 6, mpW, 20, modPill,
                           uiRecessedWellCol(p), uiBlendRgb(hairline, p.primary, 110U), p.bright, &fonts::Font2, 4);
        rightEdge -= (mpW + 8);

        const int titleX = cardX + 13;
        const int titleW = rightEdge - titleX;
        if (titleW > 16) {
            c.setClipRect(titleX, cardY + 2, titleW, 28);
            c.setTextDatum(ML_DATUM);
            c.setTextColor(p.bright);
            const lgfx::IFont* tf = (c.textWidth(m->title, &g_font30) <= titleW)
                                        ? static_cast<const lgfx::IFont*>(&g_font30)
                                        : static_cast<const lgfx::IFont*>(&g_font24);
            c.drawString(m->title, titleX, cardY + 16, tf);
            c.clearClipRect();
        }

        // Recessed monospace P/N + CAN transport + live $1A badge telemetry bar
        const int wellX = cardX + 10;
        const int wellY = cardY + 30;
        const int wellW = cardW - 18;
        const int wellH = 45;
        c.fillRoundRect(wellX, wellY, wellW, wellH, 4, uiRecessedWellCol(p));
        c.drawRoundRect(wellX, wellY, wellW, wellH, 4, hairline);

        char buf[108];
        const uint32_t flashKb = (flasherManifestFlashBytes(*m) + 512UL) / 1024UL;
        if (m->previewOnly) {
            snprintf(buf, sizeof(buf), "P/N %s   v%s   RAW/BACKUP ONLY%s",
                     m->partNumber[0] ? m->partNumber : "--",
                     m->version[0] ? m->version : "-",
                     isEcm ? " (1MB $23)" : "");
        } else if (m->segCount > 1U) {
            snprintf(buf, sizeof(buf), "P/N %s   %u SEGS (%lu KB)%s",
                     m->partNumber[0] ? m->partNumber : "--",
                     static_cast<unsigned>(m->segCount),
                     static_cast<unsigned long>(flashKb),
                     m->hasLoader ? "   +LOADER" : "");
        } else {
            snprintf(buf, sizeof(buf), "P/N %s   v%s   %lu KB%s%s",
                     m->partNumber[0] ? m->partNumber : "--",
                     m->version[0] ? m->version : "-",
                     static_cast<unsigned long>(flashKb),
                     m->hasLoader ? " +LDR" : "",
                     (m->patchSigCount > 0U) ? " +PATCH" : "");
        }
        c.setClipRect(wellX + 6, wellY + 1, wellW - 12, 14);
        c.setTextDatum(TL_DATUM);
        c.setTextColor(p.bright);
        c.drawString(buf, wellX + 7, wellY + 1, &fonts::Font2);
        c.clearClipRect();

        char rateStr[16];
        if (busId == ICM_BUS_IBUS) {
            snprintf(rateStr, sizeof(rateStr), "%.1f kbps", static_cast<float>(m->transport.bitrate) / 1000.0f);
        } else {
            snprintf(rateStr, sizeof(rateStr), "%lu kbps", static_cast<unsigned long>(m->transport.bitrate / 1000UL));
        }
        if (m->security.hasSecAlgo) {
            snprintf(buf, sizeof(buf), "%s %s  TX 0x%03lX  RX 0x%03lX  $27 0x%04X",
                     m->transport.bus, rateStr,
                     static_cast<unsigned long>(m->transport.txId),
                     static_cast<unsigned long>(m->transport.rxId),
                     static_cast<unsigned>(m->security.secAlgo));
        } else {
            snprintf(buf, sizeof(buf), "%s %s   TX 0x%03lX   RX 0x%03lX",
                     m->transport.bus, rateStr,
                     static_cast<unsigned long>(m->transport.txId),
                     static_cast<unsigned long>(m->transport.rxId));
        }
        c.setClipRect(wellX + 6, wellY + 15, wellW - 12, 14);
        c.setTextDatum(TL_DATUM);
        c.setTextColor(p.primary);
        c.drawString(buf, wellX + 7, wellY + 15, &fonts::Font2);
        c.clearClipRect();

        // Line 3: Live $1A Hardware / Calibration PNs + status badge
        if (s_fui.identProbing && flasherEngine().isRunning()) {
            snprintf(buf, sizeof(buf), "$1A LIVE: PROBING...");
        } else if (hasLive && liveId.hasEndModelPn && liveId.hasCalPn) {
            snprintf(buf, sizeof(buf), "$1A HW %lu · CAL %lu",
                     static_cast<unsigned long>(liveId.endModelPn),
                     static_cast<unsigned long>(liveId.calPn));
        } else if (hasLive && (liveId.hasEndModelPn || liveId.hasCalPn)) {
            snprintf(buf, sizeof(buf), "$1A PN %lu",
                     static_cast<unsigned long>(liveId.hasCalPn ? liveId.calPn : liveId.endModelPn));
        } else if (hasLive && liveId.responded) {
            snprintf(buf, sizeof(buf), "$1A ECU ONLINE");
        } else {
            snprintf(buf, sizeof(buf), "$1A LIVE: --");
        }
        uint32_t bCol = uiSubtleTextCol(p);
        if (strncmp(badgeStr, "UPDATE", 6) == 0)      bCol = p.primary;
        else if (strncmp(badgeStr, "UP TO", 5) == 0)  bCol = p.bright;
        else if (strncmp(badgeStr, "CUSTOM", 6) == 0) bCol = COL_AMBER;
        else if (strncmp(badgeStr, "PREVIEW", 7) == 0) bCol = hwBad ? COL_RED : COL_AMBER;
        else if (strncmp(badgeStr, "PROBING", 7) == 0) bCol = COL_AMBER;

        const int badgeW = c.textWidth(badgeStr, &fonts::Font2) + 8;
        const int liveMaxW = max(24, wellW - 16 - badgeW);
        c.setClipRect(wellX + 6, wellY + 29, liveMaxW, 14);
        c.setTextDatum(TL_DATUM);
        c.setTextColor(hasLive && liveId.responded ? p.bright : uiSubtleTextCol(p));
        c.drawString(buf, wellX + 7, wellY + 29, &fonts::Font2);
        c.clearClipRect();

        c.setClipRect(wellX + wellW - badgeW - 4, wellY + 29, badgeW + 2, 14);
        c.setTextDatum(TR_DATUM);
        c.setTextColor(bCol);
        c.drawString(badgeStr, wellX + wellW - 6, wellY + 29, &fonts::Font2);
        c.clearClipRect();
    }

    const int x0 = 12;
    const int w  = ICM_LCD_WIDTH - 24;
    const int descTopY = cardY + cardH + 3;   // 126

    // Notice / Warning card (bottom-anchored above VERIFY / PATCH row)
    const char* warnTxt = m->notice[0] != '\0' ? m->notice : m->warning;
    const bool hasWarn  = warnTxt[0] != '\0';
    int warnY = L.btn[1].y - 3;
    if (hasWarn) {
        fuiWrap(c, warnTxt, &fonts::Font2, w - 38, 2, s_fui.pkgIdx, s_fui.warnWrap);
        const int wh = 8 + static_cast<int>(s_fui.warnWrap.count) * 15;
        warnY = L.btn[1].y - 4 - wh;
        if (c.intersectsY(warnY, wh)) {
            const uint32_t wEdge = (m->notice[0] != '\0') ? COL_AMBER : COL_AMBER;
            c.fillRoundRect(8, warnY, ICM_LCD_WIDTH - 16, wh, 6, 0x221604UL);
            c.drawRoundRect(8, warnY, ICM_LCD_WIDTH - 16, wh, 6, wEdge);
            c.fillRoundRect(11, warnY + 4, 3, wh - 8, 1, wEdge);
            c.setTextDatum(MC_DATUM);
            c.setTextColor(wEdge);
            c.drawString("!", 23, warnY + wh / 2, &g_font24);
            c.setTextDatum(TL_DATUM);
            for (uint8_t i = 0; i < s_fui.warnWrap.count; i++) {
                c.drawString(s_fui.warnWrap.lines[i], 36, warnY + 4 + i * 15, &fonts::Font2);
            }
        }
    }

    // Wrapped description in remaining body area
    if (m->description[0] != '\0') {
        const int avail = warnY - 2 - descTopY;
        const int lines = avail / 15;
        if (lines > 0) {
            const int maxL = (lines > 4) ? 4 : lines;
            fuiWrap(c, m->description, &fonts::Font2, w, maxL, s_fui.pkgIdx * 8 + maxL, s_fui.descWrap);
            c.setTextDatum(TL_DATUM);
            c.setTextColor(uiSubtleTextCol(p));
            for (uint8_t i = 0; i < s_fui.descWrap.count; i++) {
                c.drawString(s_fui.descWrap.lines[i], x0, descTopY + i * 15, &fonts::Font2);
            }
        }
    }

    // Action buttons: VERIFY (+ optional PATCH) above UI_BODY_BOT, DOWNLOAD & PROGRAM in bottom band
    // Exact touch rects preserved via fuiDetailLayout(m)
    static const char* const kLbl3[3] = {"Download", "Verify", "Program"};
    static const char* const kLbl4[4] = {"Download", "Verify", "Patch", "Program"};
    const bool hasPatch = (L.count == 4U);
    const char* const* kLbl = hasPatch ? kLbl4 : kLbl3;
    const int sel = curFrame().selectedIdx;
    for (int i = 0; i < static_cast<int>(L.count); i++) {
        const FuiBtnRect& b = L.btn[i];
        if (!c.intersectsY(b.y, b.h + 2)) continue;
        const bool isProg   = (i == static_cast<int>(L.count) - 1);
        const bool isPatch  = (hasPatch && i == 2);
        const bool progLock = isProg && ((m->previewOnly || !m->programSupported) && !isEcm);
        const bool disabled = hwBad ? (isProg || isPatch) : progLock;
        const bool isSel    = (i == sel);

        UiActionStyle style = UI_ACT_STYLE_ACCENT;
        if (disabled) {
            style = UI_ACT_STYLE_DISABLED;
        } else if (isProg && isEcm && m->previewOnly) {
            style = UI_ACT_STYLE_WARN;
        } else if (isProg) {
            style = UI_ACT_STYLE_DANGER;
        } else if (isPatch) {
            style = UI_ACT_STYLE_WARN;
        } else if (isSel) {
            style = UI_ACT_STYLE_PRIMARY;
        }
        uiDrawIcmActionBtn(c, b.x, b.y, b.w, b.h, kLbl[i], nullptr,
                           style, isSel && !disabled, p,
                           fuiFitFont(c, kLbl[i], b.w - 12), &fonts::Font0, 7);
    }
}

// =============================================================================
// PROGRAM / PATCH confirmation modal
// =============================================================================
void fuiTryArm(const VehicleStateSnapshot& st, uint32_t nowMs) {
    const char* blockReason = nullptr;
    if (!icm2CheckFlasherLaunchAllowed(st, nowMs, blockReason)) {
        showToast(blockReason ? blockReason : "PARK VEHICLE FIRST", 2500UL);
        return;
    }
    if (st.batteryMv > 0U && st.batteryMv < kFuiMinSupplyMv) {
        showToast("SUPPLY TOO LOW TO PROGRAM", 2500UL);
        return;
    }
    s_fui.armed      = true;
    s_fui.armUntilMs = nowMs + kFuiArmWindowMs;
    showToast("ARMED: HOLD CONFIRM 2s");
}

void fuiConfirmStart() {
    const FlashMode mode = s_fui.modalMode;
    fuiCloseModal();
    fuiStartJob(mode);
}

void flasherUiDrawConfirmModal(StripCanvas& c, const VehicleStateSnapshot& st, uint32_t nowMs) {
    const UiThemePalette& p = g_ui.pal;
    const FlashManifest* m  = fuiPkg();
    if (c.intersectsY(UI_TOP, ICM_LCD_HEIGHT - UI_TOP)) {
        c.fillRect(0, UI_TOP, ICM_LCD_WIDTH, ICM_LCD_HEIGHT - UI_TOP, p.bg);
    }
    if (!c.intersectsY(T2_MODAL_Y, T2_MODAL_H)) return;
    const int mx = T2_MODAL_X, my = T2_MODAL_Y, mw = T2_MODAL_W, mh = T2_MODAL_H;
    const uint32_t modalAccent = s_fui.armed ? COL_RED : COL_AMBER;
    const uint32_t matteModal  = uiBlendRgb(0x10161CUL, p.panel, 104U);
    const uint32_t hairline    = uiBlendRgb(0x2D3843UL, p.line, 110U);

    c.fillRoundRect(mx, my, mw, mh, 6, matteModal);
    c.drawFastHLine(mx + 6, my + 1, mw - 12, uiBlendRgb(matteModal, p.bright, 18U));
    c.drawRoundRect(mx, my, mw, mh, 6, uiBlendRgb(hairline, modalAccent, 160U));
    c.setTextSize(1.0f, 1.0f);

    c.setTextDatum(MC_DATUM);
    c.setTextColor(modalAccent);
    const bool isEcmModal = m && (strcasecmp(m->module, "ECM") == 0);
    const char* modalHdr = isEcmModal ? "CUSTOM PATCH WARNING"
                                      : (s_fui.modalMode == FLASH_MODE_PATCH ? "PATCH LIVE ECU?" : "PROGRAM ECU?");
    c.drawString(modalHdr, mx + mw / 2, my + 23, fuiFitFont(c, modalHdr, mw - 28) == &g_font24 ? &g_font24 : &g_font30);
    c.drawFastHLine(mx + 18, my + 43, mw - 36, p.line);

    char buf[144];
    if (m) {
        snprintf(buf, sizeof(buf), "%s  (%s)", m->title, m->partNumber[0] ? m->partNumber : m->id);
        c.setClipRect(mx + 12, my + 46, mw - 24, 18);
        c.setTextColor(p.bright);
        c.drawString(buf, mx + mw / 2, my + 55, &fonts::Font2);
        c.clearClipRect();

        const char* warn = m->notice[0] ? m->notice
                                        : (m->warning[0] ? m->warning : "Module will be erased and reprogrammed.");
        fuiWrap(c, warn, &fonts::Font2, mw - 36, 2,
                s_fui.pkgIdx + (s_fui.modalEcmDownloadOnly ? 2000 : 1000), s_fui.modalWarnWrap);
        c.setTextColor(COL_AMBER);
        for (uint8_t i = 0; i < s_fui.modalWarnWrap.count; i++) {
            c.drawString(s_fui.modalWarnWrap.lines[i], mx + mw / 2, my + 74 + i * 15, &fonts::Font2);
        }
    }

    // Recessed supply-voltage telemetry pill
    const int py = my + 102;
    uint32_t vCol = p.dim;
    if (st.batteryMv > 0U) {
        snprintf(buf, sizeof(buf), "SUPPLY %.1f V%s", static_cast<float>(st.batteryMv) / 1000.0f,
                 st.batteryMv >= kFuiOkSupplyMv ? "  (OK)" : (st.batteryMv >= kFuiMinSupplyMv ? "  (LOW)" : "  (TOO LOW)"));
        vCol = (st.batteryMv >= kFuiOkSupplyMv) ? p.primary : ((st.batteryMv >= kFuiMinSupplyMv) ? COL_AMBER : COL_RED);
    } else {
        snprintf(buf, sizeof(buf), "SUPPLY --.- V (UNREPORTED)");
    }
    uiDrawIcmPillBadge(c, mx + mw / 2 - 126, py, 252, 22, buf,
                       uiRecessedWellCol(p), vCol, vCol, &fonts::Font2, 5);

    // Step 1 / Step 2 guidance + hold progress bar
    const bool holding = !s_fui.modalEcmDownloadOnly && s_fui.armed && (s_fui.touchHolding || s_fui.physHolding);
    if (s_fui.modalEcmDownloadOnly) {
        snprintf(buf, sizeof(buf), "ENCRYPTED SPS .GBF LOCKED — BACK UP LIVE 1MB T8 FLASH");
    } else if (!s_fui.armed) {
        snprintf(buf, sizeof(buf), "STEP 1: TAP CONFIRM TO ARM");
    } else if (holding) {
        snprintf(buf, sizeof(buf), "HOLDING — KEEP PRESSED TO START...");
    } else {
        const uint32_t rem = (s_fui.armUntilMs > nowMs) ? (s_fui.armUntilMs - nowMs + 999UL) / 1000UL : 0UL;
        snprintf(buf, sizeof(buf), "STEP 2: HOLD CONFIRM 2s TO START (%lus)", static_cast<unsigned long>(rem));
    }
    c.setTextDatum(MC_DATUM);
    c.setTextColor((s_fui.armed || s_fui.modalEcmDownloadOnly) ? p.bright : uiSubtleTextCol(p));
    c.drawString(buf, mx + mw / 2, my + (holding ? 133 : 140), &fonts::Font2);

    if (holding) {
        const uint32_t el = nowMs - s_fui.holdStartMs;
        const uint8_t pct = static_cast<uint8_t>((min<uint32_t>(el, kFuiHoldToStartMs) * 100UL) / kFuiHoldToStartMs);
        uiDrawIcmProgressBar(c, mx + 22, my + 144, mw - 44, 9, pct, false, 0U, p, COL_RED);
    }

    // Tactile ICM2 modal buttons (exact T2_MODAL_CANCEL_X / T2_MODAL_OK_X hitboxes preserved)
    const bool clearHi = isClearHighlightActive(nowMs);
    uiDrawIcmActionBtn(c, T2_MODAL_CANCEL_X, T2_MODAL_BTN_Y, T2_MODAL_BTN_W, T2_MODAL_BTN_H,
                       "CANCEL", nullptr,
                       clearHi ? UI_ACT_STYLE_PRIMARY : UI_ACT_STYLE_NEUTRAL, clearHi,
                       p, &g_font24, &fonts::Font0, 8);

    const char* okLabel = s_fui.modalEcmDownloadOnly ? "DOWNLOAD 1MB"
                                                     : (s_fui.armed ? "HOLD TO START" : "CONFIRM");
    const UiActionStyle okStyle = s_fui.modalEcmDownloadOnly
                                      ? UI_ACT_STYLE_PRIMARY
                                      : (s_fui.armed ? UI_ACT_STYLE_DANGER : UI_ACT_STYLE_WARN);
    uiDrawIcmActionBtn(c, T2_MODAL_OK_X, T2_MODAL_BTN_Y, T2_MODAL_BTN_W, T2_MODAL_BTN_H,
                       okLabel, nullptr, okStyle, holding,
                       p, fuiFitFont(c, okLabel, T2_MODAL_BTN_W - 12), &fonts::Font0, 8);
}

// =============================================================================
// Progress screen
// =============================================================================
void flasherUiDrawProgress(StripCanvas& c, const VehicleStateSnapshot& st) {
    (void)st;
    const UiThemePalette& p = g_ui.pal;
    const FlashProgressSnapshot& s = s_fui.snap;
    const uint32_t nowMs = millis();
    c.setTextSize(1.0f, 1.0f);
    char buf[176];

    // Row 1: mode pill + package id + recessed elapsed timer badge
    const int r1 = UI_SUB_BODY_TOP + 3;   // 46
    if (c.intersectsY(r1, 22)) {
        const uint32_t mc = fuiModeColor(s.mode);
        uiDrawIcmPillBadge(c, 8, r1, 118, 20, fuiModeLabel(s.mode),
                           uiRecessedWellCol(p), mc, mc, &fonts::Font2, 4);

        c.setClipRect(132, r1, 266, 20);
        c.setTextDatum(ML_DATUM);
        c.setTextColor(p.bright);
        c.drawString(s.pkgId, 134, r1 + 10, &fonts::Font2);
        c.clearClipRect();

        const uint32_t sec = s.elapsedMs / 1000UL;
        snprintf(buf, sizeof(buf), "%02lu:%02lu",
                 static_cast<unsigned long>(sec / 60UL), static_cast<unsigned long>(sec % 60UL));
        uiDrawIcmPillBadge(c, ICM_LCD_WIDTH - 72, r1, 64, 20, buf,
                           uiRecessedWellCol(p), p.line, p.primary, &fonts::Font2, 4);
    }

    if (!s.finished) {
        // Stage + percent
        const int r2 = r1 + 24;   // 70
        if (c.intersectsY(r2, 30)) {
            c.setTextDatum(ML_DATUM);
            c.setTextColor(s.state == FES_APP_ERASE ? COL_AMBER : p.primary);
            c.drawString(fuiStageName(s), 10, r2 + 15, &g_font30);
            snprintf(buf, sizeof(buf), "%u%%", static_cast<unsigned>(s.percent));
            c.setTextDatum(MR_DATUM);
            c.setTextColor(p.bright);
            c.drawString(buf, ICM_LCD_WIDTH - 10, r2 + 15, &g_font30);
        }

        // Sleek ICM2 progress / indeterminate erase bar
        const int by = r2 + 32, bx = 8, bw = ICM_LCD_WIDTH - 16, bh = 16;   // y=102..118
        const bool eraseSweep = (s.state == FES_APP_ERASE && s.bytesDone == 0U);
        const uint8_t sweepPh = static_cast<uint8_t>((nowMs / 12UL) & 0xFFUL);
        uiDrawIcmProgressBar(c, bx, by, bw, bh, s.percent, eraseSweep, sweepPh, p,
                             eraseSweep ? COL_AMBER : p.primary);

        // KB counter + lock / abort / NRC pill
        const int r3 = by + bh + 5;   // 123
        if (c.intersectsY(r3 - 1, 20)) {
            snprintf(buf, sizeof(buf), "%.1f / %.1f KB",
                     static_cast<float>(s.bytesDone) / 1024.0f,
                     static_cast<float>(s.bytesTotal) / 1024.0f);
            c.setTextDatum(ML_DATUM);
            c.setTextColor(p.bright);
            c.drawString(buf, 10, r3 + 8, &fonts::Font2);

            if (fuiStateLocked(s)) {
                uiDrawIcmPillBadge(c, ICM_LCD_WIDTH - 178, r3 - 1, 170, 18, "DO NOT POWER OFF",
                                   0x4C0A0AUL, COL_RED, COL_WHITE, &fonts::Font2, 4);
            } else if (s_fui.abortArmUntil != 0U && static_cast<int32_t>(nowMs - s_fui.abortArmUntil) < 0) {
                uiDrawIcmPillBadge(c, ICM_LCD_WIDTH - 188, r3 - 1, 180, 18, "TAP < AGAIN TO ABORT",
                                   0x2B1D05UL, COL_AMBER, COL_AMBER, &fonts::Font2, 4);
            } else if (s.lastNrc != 0U) {
                snprintf(buf, sizeof(buf), "LAST NRC 0x%02X", static_cast<unsigned>(s.lastNrc));
                c.setTextDatum(MR_DATUM);
                c.setTextColor(uiSubtleTextCol(p));
                c.drawString(buf, ICM_LCD_WIDTH - 10, r3 + 8, &fonts::Font2);
            }
        }

        // Recessed live console log panel
        const int logY = r3 + 21;   // 144
        const int logH = UI_BODY_BOT - 3 - logY;   // 95
        if (logH > 20 && c.intersectsY(logY, logH)) {
            uiDrawIcmRecessedPanel(c, 8, logY, ICM_LCD_WIDTH - 16, logH, p, nullptr, 0U, 6);
            const int innerTop = logY + 5;
            const int maxLines = (logH - 10) / 17;
            const int first    = (s_fui.lineCount > maxLines) ? (s_fui.lineCount - maxLines) : 0;
            for (int i = first, k = 0; i < s_fui.lineCount; i++, k++) {
                const int ly = innerTop + k * 17;
                if (!c.intersectsY(ly, 17)) continue;
                c.setClipRect(16, ly, ICM_LCD_WIDTH - 32, 17);
                c.setTextDatum(TL_DATUM);
                c.setTextColor(i == s_fui.lineCount - 1 ? p.bright : uiSubtleTextCol(p));
                c.drawString(s_fui.lines[i], 16, ly, &fonts::Font2);
                c.clearClipRect();
            }
        }
        return;
    }

    // ---- Finished: matte Saab status banner + recessed summary card + tactile DONE button ----
    const int bY = r1 + 24, bH = 38;   // 70..108
    if (c.intersectsY(bY, bH)) {
        uint32_t accent = p.primary;
        uint32_t fill   = uiBlendRgb(0x0E141AUL, p.primary, 42U);
        if (s.success) {
            const char* okBanner = (s.mode == FLASH_MODE_DRY_RUN)   ? "VERIFY OK — READY"
                                 : (s.mode == FLASH_MODE_DOWNLOAD)  ? "DOWNLOAD COMPLETE"
                                 : (s.mode == FLASH_MODE_READ_BACKUP) ? "BACKUP COMPLETE"
                                                                      : "FLASH COMPLETE";
            snprintf(buf, sizeof(buf), "%s", okBanner);
        } else if (s.state == FES_ABORTED) {
            accent = COL_AMBER;
            fill   = 0x221706UL;
            snprintf(buf, sizeof(buf), "SESSION ABORTED");
        } else {
            accent = COL_RED;
            fill   = 0x280A0CUL;
            if (s.lastNrc) snprintf(buf, sizeof(buf), "FAILED (NRC 0x%02X)", static_cast<unsigned>(s.lastNrc));
            else           snprintf(buf, sizeof(buf), "SESSION FAILED");
        }
        c.fillRoundRect(8, bY, ICM_LCD_WIDTH - 16, bH, 6, fill);
        c.drawRoundRect(8, bY, ICM_LCD_WIDTH - 16, bH, 6, accent);
        c.fillRoundRect(11, bY + 5, 4, bH - 10, 2, accent);
        c.setTextDatum(MC_DATUM);
        c.setTextColor(s.success ? p.primary : (s.state == FES_ABORTED ? COL_AMBER : COL_WHITE));
        c.drawString(buf, ICM_LCD_WIDTH / 2, bY + bH / 2, &g_font30);
    }

    const int dW = 200, dH = 36, dX = (ICM_LCD_WIDTH - dW) / 2, dY = UI_BODY_BOT - dH - 4;   // dY=202
    const int sumY = bY + bH + 5;   // 113
    const int sumH = dY - 5 - sumY; // 84
    if (sumH > 20 && c.intersectsY(sumY, sumH)) {
        uiDrawIcmRecessedPanel(c, 8, sumY, ICM_LCD_WIDTH - 16, sumH, p, nullptr, 0U, 6);
        int ly = sumY + 6;
        auto line = [&](const char* txt, uint32_t col) {
            if (txt && *txt && (ly + 16) <= (sumY + sumH - 2) && c.intersectsY(ly, 16)) {
                c.setClipRect(16, ly, ICM_LCD_WIDTH - 32, 16);
                c.setTextDatum(TL_DATUM);
                c.setTextColor(col);
                c.drawString(txt, 16, ly, &fonts::Font2);
                c.clearClipRect();
            }
            ly += 18;
        };
        line(s.statusText, p.bright);
        if (s.ecuMayBeInBoot) {
            line("ECU MAY BE IN BOOTLOADER — RE-RUN PROGRAM, KEEP POWER ON", COL_AMBER);
        } else if (s.mode == FLASH_MODE_DRY_RUN && s.success) {
            line("DRY-RUN VERIFIED ($A5 / $34 ERASE & WRITE NOT SENT)", uiSubtleTextCol(p));
        }
        if ((s.mode == FLASH_MODE_READ_BACKUP || s.mode == FLASH_MODE_DOWNLOAD) && s.success && s.outputPath[0]) {
            snprintf(buf, sizeof(buf), "FILE: %s", s.outputPath);
            line(buf, p.primary);
        }
        if (s.logPath[0]) {
            snprintf(buf, sizeof(buf), "LOG: %s", fuiBaseName(s.logPath));
            line(buf, uiSubtleTextCol(p));
        } else {
            line("LOG: (not written — check SD card)", COL_AMBER);
        }
    }

    // Tactile DONE button (exact dX, dY, dW, dH hitbox preserved)
    uiDrawIcmActionBtn(c, dX, dY, dW, dH, "DONE", nullptr,
                       UI_ACT_STYLE_PRIMARY, false, p, &g_font24, &fonts::Font0, 7);
}

// =============================================================================
// Input routing (modal + progress screen capture every NavEvent)
// =============================================================================
void fuiProgressBack(uint32_t nowMs) {
    const FlashProgressSnapshot& s = s_fui.snap;
    if (s.finished || !flasherEngine().isRunning()) {
        popScreen();
        return;
    }
    if (fuiStateLocked(s)) {
        showToast("LOCKED: DO NOT INTERRUPT", 2000UL);
        return;
    }
    if (s_fui.abortArmUntil != 0U && static_cast<int32_t>(nowMs - s_fui.abortArmUntil) < 0) {
        s_fui.abortArmUntil = 0;
        flasherEngine().requestAbort();
        showToast("ABORTING...");
    } else {
        s_fui.abortArmUntil = nowMs + kFuiAbortArmMs;
        showToast("TAP < AGAIN TO ABORT");
    }
    markDirtyBody();
}

void flasherUiHandleNav(const NavEvent& ev, uint32_t nowMs, const VehicleStateSnapshot& st) {
    if (s_fui.modalOpen) {
        const bool inCancel = fuiInRect(ev.x, ev.y, T2_MODAL_CANCEL_X, T2_MODAL_BTN_Y, T2_MODAL_BTN_W, T2_MODAL_BTN_H) ||
                              fuiInFooterBack(ev.x, ev.y);
        const bool inOk     = fuiInRect(ev.x, ev.y, T2_MODAL_OK_X, T2_MODAL_BTN_Y, T2_MODAL_BTN_W, T2_MODAL_BTN_H) ||
                              fuiInFooterNext(ev.x, ev.y);
        switch (ev.type) {
            case NAV_BACK:
                triggerClearHighlightFlash(nowMs);
                fuiCloseModal();
                break;
            case NAV_ENTER:   // physical right button: arms; holding it (polled in tick) starts
                triggerSelectHighlightFlash(nowMs);
                if (s_fui.modalEcmDownloadOnly) {
                    if (fuiCheckBridgeOnline(fuiPkg(), st)) fuiConfirmStart();
                } else if (!s_fui.armed) {
                    fuiTryArm(st, nowMs);
                }
                break;
            case NAV_TOUCH_DOWN:
                if (inCancel) triggerClearHighlightFlash(nowMs);
                if (inOk && !s_fui.modalEcmDownloadOnly && s_fui.armed) {
                    s_fui.touchHolding = true;
                    s_fui.holdStartMs  = nowMs;
                }
                break;
            case NAV_TOUCH_MOVE:
                if (!inOk) s_fui.touchHolding = false;
                break;
            case NAV_TOUCH_UP:
                s_fui.touchHolding = false;
                break;
            case NAV_TAP:
                if (inCancel) {
                    triggerClearHighlightFlash(nowMs);
                    fuiCloseModal();
                } else if (inOk && s_fui.modalEcmDownloadOnly) {
                    triggerSelectHighlightFlash(nowMs);
                    if (fuiCheckBridgeOnline(fuiPkg(), st)) fuiConfirmStart();
                } else if (inOk && !s_fui.armed) {
                    triggerSelectHighlightFlash(nowMs);
                    fuiTryArm(st, nowMs);
                }
                break;
            default:
                break;
        }
        return;
    }

    // Progress screen
    const FlashProgressSnapshot& s = s_fui.snap;
    const int dW = 200, dH = 36, dX = (ICM_LCD_WIDTH - dW) / 2, dY = UI_BODY_BOT - dH - 4;
    switch (ev.type) {
        case NAV_BACK:
            triggerClearHighlightFlash(nowMs);
            fuiProgressBack(nowMs);
            break;
        case NAV_ENTER:
            triggerSelectHighlightFlash(nowMs);
            if (s.finished) popScreen();
            break;
        case NAV_TOUCH_DOWN:
            if (fuiInFooterBack(ev.x, ev.y) || hitSubHeaderBack(SCR_FLASHER_PROGRESS, st, ev.x, ev.y)) {
                triggerClearHighlightFlash(nowMs);
            }
            if (fuiInFooterNext(ev.x, ev.y)) triggerSelectHighlightFlash(nowMs);
            break;
        case NAV_TAP:
            if (fuiInFooterBack(ev.x, ev.y) || hitSubHeaderBack(SCR_FLASHER_PROGRESS, st, ev.x, ev.y)) {
                triggerClearHighlightFlash(nowMs);
                fuiProgressBack(nowMs);
            } else if (s.finished && (fuiInRect(ev.x, ev.y, dX, dY, dW, dH) || fuiInFooterNext(ev.x, ev.y))) {
                triggerSelectHighlightFlash(nowMs);
                popScreen();
            }
            break;
        default:
            break;   // scroll / swipe / SID shortcuts ignored while a job owns the screen
    }
}

// =============================================================================
// Per-loop tick: hold-to-confirm, engine polling, dirty marking
// =============================================================================
void flasherUiTick(uint32_t nowMs, const VehicleStateSnapshot& st) {
    const ScreenId scr = curFrame().screen;
    if (s_fui.identProbing && (g_ui.shellApp != UI_SHELL_FLASHER || scr != SCR_FLASHER_DETAIL || s_fui.modalOpen)) {
        if (flasherEngine().isRunning()) flasherEngine().requestAbort();
        s_fui.identProbing     = false;
        s_fui.pendingActionIdx = -1;
    }
    if (!s_fui.modalOpen && !flasherUiIsFlasherScreen(scr) && !flasherEngine().isRunning()) return;   // idle: zero cost

    if (s_fui.modalOpen) {
        if (curFrame().screen != SCR_FLASHER_DETAIL) {
            fuiCloseModal();
        } else {
            // Physical right button hold counts as the step-2 hold once armed.
            const bool physNow = s_fui.armed && isPhysRightButtonHeld();
            if (physNow && !s_fui.physHolding) {
                s_fui.physHolding = true;
                if (!s_fui.touchHolding) s_fui.holdStartMs = nowMs;
            } else if (!physNow) {
                s_fui.physHolding = false;
            }
            const bool holding = s_fui.armed && (s_fui.touchHolding || s_fui.physHolding);
            if (holding && (nowMs - s_fui.holdStartMs) >= kFuiHoldToStartMs) {
                fuiConfirmStart();
                return;
            }
            if (s_fui.armed && !holding && static_cast<int32_t>(nowMs - s_fui.armUntilMs) >= 0) {
                s_fui.armed = false;
                showToast("CONFIRM DISARMED");
            }
            uint32_t h = 2166136261UL;
            h = fnvHash(h, s_fui.armed ? 1U : 0U);
            h = fnvHash(h, holding ? (1U + (nowMs - s_fui.holdStartMs) / 50UL) : 0U);
            h = fnvHash(h, s_fui.armed && !holding ? (s_fui.armUntilMs - nowMs) / 1000UL : 0U);
            h = fnvHash(h, st.batteryMv / 100U);
            h = fnvHash(h, isClearHighlightActive(nowMs) ? 1U : 0U);
            h = fnvHash(h, g_ui.themeSeq);
            if (h != s_fui.modalHash) {
                s_fui.modalHash = h;
                markDirtyYRange(T2_MODAL_Y - 2, T2_MODAL_Y + T2_MODAL_H + 2);
            }
        }
    }

    // Engine snapshot -> progress model (polled every UI loop; seq makes it cheap)
    if (scr == SCR_FLASHER_PROGRESS || flasherEngine().isRunning()) {
        FlashProgressSnapshot cur;
        flasherEngine().getSnapshot(cur);
        if (cur.seq != s_fui.lastSeq) {
            s_fui.lastSeq = cur.seq;
            if (cur.state != s_fui.lastState) {
                s_fui.lastState = cur.state;
                char t[kFuiLineChars];
                snprintf(t, sizeof(t), "> %s", cur.stageLabel);
                fuiPushLine(t);
            }
            if (strcmp(cur.statusText, s_fui.lastStatus) != 0) {
                memcpy(s_fui.lastStatus, cur.statusText, sizeof(s_fui.lastStatus));
                fuiPushLine(cur.statusText);
            }
        }
        s_fui.snap = cur;
        // SD FLASHER > SETTINGS > Save Session Log to SD = OFF: drop the finished session log
        static uint32_t s_lastLogCleanSeq = 0U;
        if (cur.finished && g_ux.flSaveLog == 0U && cur.logPath[0] != '\0' && cur.seq != s_lastLogCleanSeq) {
            s_lastLogCleanSeq = cur.seq;
            Spi2Guard guard(true);
            if (SD.exists(cur.logPath)) SD.remove(cur.logPath);
        }
    }

    if (scr == SCR_FLASHER_PROGRESS) {
        const FlashProgressSnapshot& s = s_fui.snap;
        const bool locked = fuiStateLocked(s);
        if (locked != s_fui.prevLocked) {
            s_fui.prevLocked = locked;
            markDirtyFooter();   // [<] greys out while locked
        }
        if (s_fui.abortArmUntil != 0U && static_cast<int32_t>(nowMs - s_fui.abortArmUntil) >= 0) {
            s_fui.abortArmUntil = 0;
        }
        uint32_t h = 2166136261UL;
        h = fnvHash(h, s.seq);
        h = fnvHash(h, s.elapsedMs / 1000UL);
        h = fnvHash(h, s.finished ? 1U : 0U);
        h = fnvHash(h, s_fui.abortArmUntil != 0U ? 1U : 0U);
        h = fnvHash(h, g_ui.themeSeq);
        if (s.state == FES_APP_ERASE && s.bytesDone == 0U) h = fnvHash(h, nowMs / 50UL);   // sweep animation
        if (h != s_fui.progHash) {
            s_fui.progHash = h;
            markDirtyYRange(UI_SUB_BODY_TOP, UI_BODY_BOT);
        }
    } else if (scr == SCR_FLASHER_DETAIL && !s_fui.modalOpen) {
        if (s_fui.identProbing && !flasherEngine().isRunning()) {
            s_fui.identProbing = false;
            g_ui.rowsNeedCheck = true;
            if (s_fui.pendingActionIdx >= 0) {
                const int act = s_fui.pendingActionIdx;
                s_fui.pendingActionIdx = -1;
                flasherUiActivateDetail(act, st);
                return;
            }
        }
        const FlashManifest* dm = fuiPkg();
        uint8_t  busId = 0U;
        uint16_t txId  = 0U;
        FlashLiveIdent liveId{};
        bool hasLive = false;
        if (dm) {
            busId   = flasherBusIdFromName(dm->transport.bus);
            txId    = static_cast<uint16_t>(dm->transport.txId);
            hasLive = flasherEngine().getCachedIdent(busId, txId, liveId);
            const bool linkOk = (busId == ICM_BUS_IBUS) ? st.c2LinkOk : st.c1LinkOk;
            const char* blockReason = nullptr;
            if (g_ui.shellApp == UI_SHELL_FLASHER && !hasLive && !s_fui.identProbing && !flasherEngine().isRunning() &&
                !flasherBusSessionActive() && linkOk &&
                static_cast<int32_t>(nowMs - s_fui.detailSettleMs) >= 0 &&
                icm2CheckFlasherLaunchAllowed(st, nowMs, blockReason)) {
                String probeErr;
                if (flasherEngine().start(FLASH_MODE_IDENT, static_cast<size_t>(s_fui.pkgIdx), probeErr)) {
                    s_fui.identProbing = true;
                }
            }
        }
        uint32_t h = 2166136261UL;
        h = fnvHash(h, static_cast<uint32_t>(s_fui.pkgIdx + 1));
        h = fnvHash(h, static_cast<uint32_t>(curFrame().selectedIdx + 1));
        h = fnvHash(h, g_ui.themeSeq);
        h = fnvHash(h, s_fui.identProbing ? 1U : 0U);
        h = fnvHash(h, hasLive ? (liveId.updatedMs ^ liveId.endModelPn ^ liveId.calPn) : 0U);
        if (h != s_fui.detailHash) {
            s_fui.detailHash = h;
            markDirtyYRange(UI_SUB_BODY_TOP, ICM_LCD_HEIGHT);
        }
    }
}

#undef s_fui
