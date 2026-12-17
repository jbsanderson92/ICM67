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

    // PROGRAM confirmation modal
    bool            modalOpen      = false;
    bool            armed          = false;
    uint32_t        armUntilMs     = 0;
    bool            touchHolding   = false;
    bool            physHolding    = false;
    uint32_t        holdStartMs    = 0;
    uint32_t        modalHash      = 0;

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

    // Detail screen
    uint32_t        detailHash     = 0;

    FuiWrapCache    descWrap{};
    FuiWrapCache    warnWrap{};
    FuiWrapCache    modalWarnWrap{};
};

FlasherUiState s_fui{};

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
        case FES_LOADER_DOWNLOAD:
        case FES_LOADER_EXEC:     return "LOADER";
        case FES_APP_ERASE:       return "ERASING";
        case FES_APP_TRANSFER:    return "PROGRAMMING";
        case FES_FINALIZE:
        case FES_RESTORE:         return "FINALIZING";
        case FES_READ_MEMORY:     return "READING";
        case FES_SAVE_DUMP:       return "SAVING BACKUP";
        case FES_DONE:            return "COMPLETE";
        case FES_FAILED:          return "FAILED";
        case FES_ABORTED:         return "ABORTED";
        default:                  return "";
    }
}

const char* fuiModeLabel(FlashMode m) {
    switch (m) {
        case FLASH_MODE_READ_BACKUP: return "READ / BACKUP";
        case FLASH_MODE_DRY_RUN:     return "DRY RUN";
        case FLASH_MODE_PROGRAM:     return "PROGRAM";
        default:                     return "?";
    }
}

uint32_t fuiModeColor(FlashMode m) {
    return (m == FLASH_MODE_PROGRAM) ? COL_RED : ((m == FLASH_MODE_DRY_RUN) ? COL_CYAN : COL_EMERALD);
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
    s_fui.scanStatus = flasherPkgManager().scan();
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
    if (!flasherEngine().start(mode, static_cast<size_t>(s_fui.pkgIdx), err)) {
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

void fuiOpenModal() {
    releaseAllMomentaryControls(millis(), false, nullptr);
    s_fui.modalOpen    = true;
    s_fui.armed        = false;
    s_fui.armUntilMs   = 0;
    s_fui.touchHolding = false;
    s_fui.physHolding  = false;
    s_fui.holdStartMs  = 0;
    s_fui.modalHash    = 0;
    g_ui.scrollVel     = 0.0f;
    syncTouchModeForCurrentScreen();
    markDirtyAll();
}

void fuiCloseModal() {
    s_fui.modalOpen    = false;
    s_fui.armed        = false;
    s_fui.touchHolding = false;
    s_fui.physHolding  = false;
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
        case SCR_FLASHER_BROWSER:  return "espTECH32 > FLASHER";
        case SCR_FLASHER_DETAIL:   return "FLASHER > PACKAGE";
        case SCR_FLASHER_PROGRESS: return "FLASHER > PROGRESS";
        default:                   return "FLASHER";
    }
}

// =============================================================================
// Browser (menu list)
// =============================================================================
void flasherUiEnterBrowser() {
    pushScreen(SCR_FLASHER_BROWSER);
    fuiDoScan();
}

int flasherUiBuildBrowserRows(MenuRow* rows, int maxRows) {
    int n = 0;
    FlashPackageManager& pm = flasherPkgManager();
    if (maxRows <= 0) return 0;
    MenuRow& r0 = rows[n++];
    fuiCopy(r0.label, sizeof(r0.label), "REFRESH");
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
    s_fui.pkgIdx     = pkg;
    s_fui.descWrap.key = s_fui.warnWrap.key = s_fui.modalWarnWrap.key = -1;
    s_fui.detailHash = 0;
    pushScreen(SCR_FLASHER_DETAIL);
}

void flasherUiDrawBrowserOverlay(StripCanvas& c, int rowCount) {
    if (rowCount > 1) return;   // packages listed
    const UiThemePalette& p = g_ui.pal;
    const int y = listStartY(SCR_FLASHER_BROWSER) + ROW_H + 8;
    const int h = 92;
    if (!c.intersectsY(y, h)) return;
    c.fillRoundRect(10, y, ICM_LCD_WIDTH - 34, h, 8, p.panel);
    c.drawRoundRect(10, y, ICM_LCD_WIDTH - 34, h, 8, p.line);
    c.setTextDatum(MC_DATUM);
    c.setTextColor(p.primary);
    c.drawString("No packages found in /FLASHER/", (ICM_LCD_WIDTH - 24) / 2 + 5, y + 30, &g_font24);
    c.setTextColor(p.dim);
    const char* sub = !s_fui.scanned ? "TAP REFRESH TO SCAN THE SD CARD"
                    : (s_fui.scanStatus == FLASH_SCAN_NO_SD) ? "SD CARD MISSING OR NOT MOUNTED"
                    : (flasherPkgManager().skippedCount() > 0U) ? "INVALID manifest.json SKIPPED (SEE CLI 'flasher scan')"
                    : "COPY /FLASHER/<pkg>/manifest.json + .bin FILES";
    c.drawString(sub, (ICM_LCD_WIDTH - 24) / 2 + 5, y + 64, &fonts::Font2);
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
    FuiBtnRect btn[3];   // 0=READ (bottom-left), 1=DRY RUN (full-width), 2=PROGRAM (bottom-right)
};

FuiDetailLayout fuiDetailLayout() {
    FuiDetailLayout L{};
    const int dryH   = 36;
    const int dryY   = UI_BODY_BOT - dryH - 4;
    const int botY   = FOOT_BTN_Y;
    const int botH   = (FOOT_BTN_H < 47) ? FOOT_BTN_H : 47;
    const int botX0  = FOOT_BACK_X + FOOT_BACK_W + 10;
    const int botX1  = FOOT_NEXT_X - 10;
    const int botGap = 8;
    const int botW   = (botX1 - botX0 - botGap) / 2;

    L.btn[0] = { botX0, botY, botW, botH };                       // READ
    L.btn[1] = { 8, dryY, ICM_LCD_WIDTH - 16, dryH };             // DRY RUN (full width)
    L.btn[2] = { botX0 + botW + botGap, botY, botW, botH };       // PROGRAM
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
    s_fui.pkgIdx         = idx;
    s_fui.descWrap.key   = -1;
    s_fui.warnWrap.key   = -1;
    s_fui.modalWarnWrap.key = -1;
    s_fui.detailHash     = 0;
    if (g_ui.depth >= 2U && g_ui.stack[g_ui.depth - 2U].screen == SCR_FLASHER_BROWSER) {
        g_ui.stack[g_ui.depth - 2U].selectedIdx = idx + 1;
    }
    markDirtyYRange(UI_CONTENT_TOP, ICM_LCD_HEIGHT);
}

void flasherUiActivateDetail(int idx, const VehicleStateSnapshot& st) {
    const FlashManifest* m = fuiPkg();
    if (!m) { showToast("PACKAGE UNAVAILABLE"); return; }
    if (flasherEngine().isRunning()) { showToast("FLASHER BUSY"); return; }
    if (idx == 0 && !m->protocol.hasBootloaderDump) {
        showToast("NO DUMP RANGE IN MANIFEST", 2200UL);
        return;
    }
    if (!fuiCheckBridgeOnline(m, st)) return;

    if (idx == 0) {
        fuiStartJob(FLASH_MODE_READ_BACKUP);
    } else if (idx == 1) {
        fuiStartJob(FLASH_MODE_DRY_RUN);
    } else if (idx == 2) {
        fuiOpenModal();
    }
}

void flasherUiTapDetail(int16_t x, int16_t y, const VehicleStateSnapshot& st) {
    const FuiDetailLayout L = fuiDetailLayout();
    for (int i = 0; i < 3; i++) {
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
    const FuiDetailLayout L = fuiDetailLayout();
    c.setTextSize(1.0f, 1.0f);
    const int x0 = 12;
    const int w  = ICM_LCD_WIDTH - 24;
    int y = UI_SUB_BODY_TOP + 4;

    if (!m) {
        c.setTextDatum(MC_DATUM);
        c.setTextColor(COL_AMBER);
        c.drawString("PACKAGE UNAVAILABLE - GO BACK & REFRESH", ICM_LCD_WIDTH / 2, UI_SUB_BODY_TOP + 60, &g_font24);
        return;
    }

    // Title + compact package index indicator (e.g. 1/2)
    const size_t totalPkgs = flasherPkgManager().count();
    const int badgeW = (totalPkgs > 0U) ? 54 : 0;
    const int titleW = (badgeW > 0) ? (w - badgeW - 8) : w;
    c.setClipRect(x0, y, titleW, 28);
    c.setTextDatum(TL_DATUM);
    c.setTextColor(p.bright);
    c.drawString(m->title, x0, y, &g_font24);
    c.clearClipRect();
    if (totalPkgs > 0U && c.intersectsY(y + 1, 22)) {
        char pgBuf[16];
        snprintf(pgBuf, sizeof(pgBuf), "%d/%u", s_fui.pkgIdx + 1, static_cast<unsigned>(totalPkgs));
        const int bx = ICM_LCD_WIDTH - 12 - badgeW;
        const int by = y + 2;
        c.fillRoundRect(bx, by, badgeW, 20, 4, p.card);
        c.drawRoundRect(bx, by, badgeW, 20, 4, p.line);
        c.setTextDatum(MC_DATUM);
        c.setTextColor(p.primary);
        c.drawString(pgBuf, bx + badgeW / 2, by + 10, &fonts::Font2);
    }
    y += 28;

    char buf[96];
    c.setTextDatum(TL_DATUM);
    snprintf(buf, sizeof(buf), "P/N %s   v%s   %s", m->partNumber[0] ? m->partNumber : "--",
             m->version[0] ? m->version : "-", m->module);
    c.setTextColor(p.bright);
    c.drawString(buf, x0, y, &fonts::Font2);
    y += 16;
    snprintf(buf, sizeof(buf), "%s %lu   TX 0x%03lX   RX 0x%03lX%s", m->transport.bus,
             static_cast<unsigned long>(m->transport.bitrate), static_cast<unsigned long>(m->transport.txId),
             static_cast<unsigned long>(m->transport.rxId), m->hasLoader ? "   +LOADER" : "");
    c.setTextColor(p.primary);
    c.drawString(buf, x0, y, &fonts::Font2);
    y += 18;

    // Warning box (bottom-anchored above full-width DRY RUN button)
    const bool hasWarn = m->warning[0] != '\0';
    int warnY = L.btn[1].y - 4;
    if (hasWarn) {
        fuiWrap(c, m->warning, &fonts::Font2, w - 40, 2, s_fui.pkgIdx, s_fui.warnWrap);
        const int wh = 6 + static_cast<int>(s_fui.warnWrap.count) * 15;
        warnY = L.btn[1].y - 4 - wh;
        if (c.intersectsY(warnY, wh)) {
            c.fillRoundRect(x0 - 4, warnY, w + 8, wh, 5, 0x2A1C00UL);
            c.drawRoundRect(x0 - 4, warnY, w + 8, wh, 5, COL_AMBER);
            c.setTextDatum(TL_DATUM);
            c.setTextColor(COL_AMBER);
            c.drawString("!", x0 + 6, warnY + 3, &g_font24);
            for (uint8_t i = 0; i < s_fui.warnWrap.count; i++) {
                c.drawString(s_fui.warnWrap.lines[i], x0 + 26, warnY + 4 + i * 15, &fonts::Font2);
            }
        }
    }

    // Wrapped description in the remaining space
    if (m->description[0] != '\0') {
        const int avail = warnY - 3 - y;
        const int lines = avail / 15;
        if (lines > 0) {
            fuiWrap(c, m->description, &fonts::Font2, w, lines > 4 ? 4 : lines, s_fui.pkgIdx * 8 + lines, s_fui.descWrap);
            c.setTextDatum(TL_DATUM);
            c.setTextColor(p.dim);
            for (uint8_t i = 0; i < s_fui.descWrap.count; i++) {
                c.drawString(s_fui.descWrap.lines[i], x0, y + i * 15, &fonts::Font2);
            }
        }
    }

    // Action buttons: DRY RUN full-width above UI_BODY_BOT, READ & PROGRAM in reclaimed bottom band
    static const char* const kLbl[3] = {"READ", "DRY RUN", "PROGRAM"};
    const int sel = curFrame().selectedIdx;
    for (int i = 0; i < 3; i++) {
        const FuiBtnRect& b = L.btn[i];
        if (!c.intersectsY(b.y, b.h + 2)) continue;
        const bool disabled = (i == 0 && !m->protocol.hasBootloaderDump);
        const bool isSel    = (i == sel);
        const uint32_t accent = (i == 2) ? COL_RED : (disabled ? p.dim : p.primary);
        drawOemSculptedButton(c, b.x, b.y, b.w, b.h, 6,
                              isSel ? p.card : COL_OEM_CHARCOAL,
                              isSel ? COL_WHITE : accent, false, isSel);
        c.setTextDatum(MC_DATUM);
        c.setTextColor(disabled ? p.dim : accent);
        c.drawString(kLbl[i], b.x + b.w / 2, b.y + b.h / 2,
                     fuiFitFont(c, kLbl[i], b.w - 10));
    }
}

// =============================================================================
// PROGRAM confirmation modal
// =============================================================================
void fuiTryArm(const VehicleStateSnapshot& st, uint32_t nowMs) {
    if (st.batteryMv > 0U && st.batteryMv < kFuiMinSupplyMv) {
        showToast("SUPPLY TOO LOW TO PROGRAM", 2500UL);
        return;
    }
    s_fui.armed      = true;
    s_fui.armUntilMs = nowMs + kFuiArmWindowMs;
    showToast("ARMED: HOLD CONFIRM 2s");
}

void fuiConfirmStart() {
    fuiCloseModal();
    fuiStartJob(FLASH_MODE_PROGRAM);
}

void flasherUiDrawConfirmModal(StripCanvas& c, const VehicleStateSnapshot& st, uint32_t nowMs) {
    const UiThemePalette& p = g_ui.pal;
    const FlashManifest* m  = fuiPkg();
    if (c.intersectsY(UI_TOP, ICM_LCD_HEIGHT - UI_TOP)) {
        c.fillRect(0, UI_TOP, ICM_LCD_WIDTH, ICM_LCD_HEIGHT - UI_TOP, COL_OEM_WELL);
    }
    if (!c.intersectsY(T2_MODAL_Y, T2_MODAL_H)) return;
    const int mx = T2_MODAL_X, my = T2_MODAL_Y, mw = T2_MODAL_W, mh = T2_MODAL_H;
    c.fillRoundRect(mx, my, mw, mh, 10, p.card);
    c.drawRoundRect(mx, my, mw, mh, 10, s_fui.armed ? COL_RED : COL_AMBER);
    c.drawRoundRect(mx + 2, my + 2, mw - 4, mh - 4, 8, p.line);
    c.setTextSize(1.0f, 1.0f);

    c.setTextDatum(MC_DATUM);
    c.setTextColor(s_fui.armed ? COL_RED : COL_AMBER);
    c.drawString("PROGRAM ECU?", mx + mw / 2, my + 22, &g_font30);
    c.drawFastHLine(mx + 16, my + 42, mw - 32, p.line);

    char buf[128];
    if (m) {
        snprintf(buf, sizeof(buf), "%s  (%s)", m->title, m->partNumber[0] ? m->partNumber : m->id);
        c.setClipRect(mx + 10, my + 46, mw - 20, 18);
        c.setTextColor(p.bright);
        c.drawString(buf, mx + mw / 2, my + 55, &fonts::Font2);
        c.clearClipRect();

        const char* warn = m->warning[0] ? m->warning : "Module will be erased and reprogrammed.";
        fuiWrap(c, warn, &fonts::Font2, mw - 32, 2, s_fui.pkgIdx + 1000, s_fui.modalWarnWrap);
        c.setTextColor(COL_AMBER);
        for (uint8_t i = 0; i < s_fui.modalWarnWrap.count; i++) {
            c.drawString(s_fui.modalWarnWrap.lines[i], mx + mw / 2, my + 76 + i * 15, &fonts::Font2);
        }
    }

    // Supply voltage pill (ICM67 telemetry: VehicleStateSnapshot::batteryMv)
    const int py = my + 104;
    uint32_t vCol = p.dim;
    if (st.batteryMv > 0U) {
        snprintf(buf, sizeof(buf), "SUPPLY %.1f V%s", static_cast<float>(st.batteryMv) / 1000.0f,
                 st.batteryMv >= kFuiOkSupplyMv ? "" : (st.batteryMv >= kFuiMinSupplyMv ? "  LOW" : "  TOO LOW"));
        vCol = (st.batteryMv >= kFuiOkSupplyMv) ? COL_EMERALD : ((st.batteryMv >= kFuiMinSupplyMv) ? COL_AMBER : COL_RED);
    } else {
        snprintf(buf, sizeof(buf), "SUPPLY --.- V (NOT REPORTED)");
    }
    c.fillRoundRect(mx + mw / 2 - 120, py, 240, 22, 5, COL_OEM_WELL);
    c.drawRoundRect(mx + mw / 2 - 120, py, 240, 22, 5, vCol);
    c.setTextColor(vCol);
    c.drawString(buf, mx + mw / 2, py + 11, &fonts::Font2);

    // Hint line
    const bool holding = s_fui.armed && (s_fui.touchHolding || s_fui.physHolding);
    if (!s_fui.armed) {
        snprintf(buf, sizeof(buf), "STEP 1: TAP CONFIRM TO ARM");
    } else if (holding) {
        snprintf(buf, sizeof(buf), "KEEP HOLDING...");
    } else {
        const uint32_t rem = (s_fui.armUntilMs > nowMs) ? (s_fui.armUntilMs - nowMs + 999UL) / 1000UL : 0UL;
        snprintf(buf, sizeof(buf), "STEP 2: HOLD CONFIRM 2s TO START (%lus)", static_cast<unsigned long>(rem));
    }
    c.setTextColor(s_fui.armed ? COL_WHITE : p.dim);
    c.drawString(buf, mx + mw / 2, my + 142, &fonts::Font2);

    // Buttons
    const bool clearHi = isClearHighlightActive(nowMs);
    drawOemSculptedButton(c, T2_MODAL_CANCEL_X, T2_MODAL_BTN_Y, T2_MODAL_BTN_W, T2_MODAL_BTN_H, 8,
                          clearHi ? p.primary : COL_OEM_CHARCOAL, clearHi ? COL_WHITE : p.line, clearHi, clearHi);
    c.setTextColor(clearHi ? p.onPrimary : p.bright);
    c.drawString("CANCEL", T2_MODAL_CANCEL_X + T2_MODAL_BTN_W / 2, T2_MODAL_BTN_Y + T2_MODAL_BTN_H / 2, &g_font24);

    const uint32_t okFace = s_fui.armed ? 0x3A0A0AUL : COL_OEM_CHARCOAL;
    drawOemSculptedButton(c, T2_MODAL_OK_X, T2_MODAL_BTN_Y, T2_MODAL_BTN_W, T2_MODAL_BTN_H, 8,
                          okFace, s_fui.armed ? COL_RED : COL_AMBER, holding, s_fui.armed);
    if (holding) {
        const uint32_t el   = nowMs - s_fui.holdStartMs;
        const int      fill = static_cast<int>((min<uint32_t>(el, kFuiHoldToStartMs) * static_cast<uint32_t>(T2_MODAL_BTN_W - 8)) /
                                               kFuiHoldToStartMs);
        if (fill > 2) c.fillRoundRect(T2_MODAL_OK_X + 4, T2_MODAL_BTN_Y + T2_MODAL_BTN_H - 10, fill, 6, 3, COL_RED);
    }
    c.setTextColor(s_fui.armed ? COL_WHITE : COL_AMBER);
    c.drawString(s_fui.armed ? "HOLD TO START" : "CONFIRM", T2_MODAL_OK_X + T2_MODAL_BTN_W / 2,
                 T2_MODAL_BTN_Y + T2_MODAL_BTN_H / 2 - (holding ? 4 : 0), &g_font24);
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

    // Row 1: mode pill + package id + elapsed
    const int r1 = UI_SUB_BODY_TOP + 3;
    if (c.intersectsY(r1, 22)) {
        const uint32_t mc = fuiModeColor(s.mode);
        c.fillRoundRect(8, r1, 118, 20, 4, COL_OEM_WELL);
        c.drawRoundRect(8, r1, 118, 20, 4, mc);
        c.setTextDatum(MC_DATUM);
        c.setTextColor(mc);
        c.drawString(fuiModeLabel(s.mode), 67, r1 + 10, &fonts::Font2);
        c.setClipRect(132, r1, 260, 20);
        c.setTextDatum(ML_DATUM);
        c.setTextColor(p.bright);
        c.drawString(s.pkgId, 134, r1 + 10, &fonts::Font2);
        c.clearClipRect();
        const uint32_t sec = s.elapsedMs / 1000UL;
        snprintf(buf, sizeof(buf), "%02lu:%02lu", static_cast<unsigned long>(sec / 60UL), static_cast<unsigned long>(sec % 60UL));
        c.setTextDatum(MR_DATUM);
        c.setTextColor(p.dim);
        c.drawString(buf, ICM_LCD_WIDTH - 10, r1 + 10, &fonts::Font2);
    }

    if (!s.finished) {
        // Stage + percent
        const int r2 = r1 + 26;
        if (c.intersectsY(r2, 30)) {
            c.setTextDatum(ML_DATUM);
            c.setTextColor(s.state == FES_APP_ERASE ? COL_AMBER : p.primary);
            c.drawString(fuiStageName(s), 10, r2 + 15, &g_font30);
            snprintf(buf, sizeof(buf), "%u%%", static_cast<unsigned>(s.percent));
            c.setTextDatum(MR_DATUM);
            c.setTextColor(p.bright);
            c.drawString(buf, ICM_LCD_WIDTH - 10, r2 + 15, &g_font30);
        }
        // Bar
        const int by = r2 + 34, bx = 10, bw = ICM_LCD_WIDTH - 20, bh = 16;
        if (c.intersectsY(by, bh)) {
            c.fillRoundRect(bx, by, bw, bh, 5, p.bg);
            c.drawRoundRect(bx, by, bw, bh, 5, p.line);
            if (s.state == FES_APP_ERASE && s.bytesDone == 0U) {
                // Indeterminate sweep while the ECU erases (0x7F 34 78 pending)
                const int seg = bw / 5;
                const int pos = static_cast<int>((nowMs / 25UL) % static_cast<uint32_t>(bw - seg - 4));
                c.fillRoundRect(bx + 2 + pos, by + 2, seg, bh - 4, 4, COL_AMBER);
            } else {
                const int fill = static_cast<int>((static_cast<uint32_t>(bw - 4) * s.percent) / 100U);
                if (fill > 2) c.fillRoundRect(bx + 2, by + 2, fill, bh - 4, 4, p.primary);
            }
        }
        // KB counter + lock / NRC badges
        const int r3 = by + bh + 4;
        if (c.intersectsY(r3, 18)) {
            snprintf(buf, sizeof(buf), "%.1f / %.1f KB", static_cast<float>(s.bytesDone) / 1024.0f,
                     static_cast<float>(s.bytesTotal) / 1024.0f);
            c.setTextDatum(TL_DATUM);
            c.setTextColor(p.bright);
            c.drawString(buf, 10, r3, &fonts::Font2);
            if (fuiStateLocked(s)) {
                c.fillRoundRect(ICM_LCD_WIDTH - 178, r3 - 1, 168, 17, 4, COL_BOOST_RED);
                c.setTextDatum(MC_DATUM);
                c.setTextColor(COL_WHITE);
                c.drawString("DO NOT POWER OFF", ICM_LCD_WIDTH - 94, r3 + 7, &fonts::Font2);
            } else if (s_fui.abortArmUntil != 0U && static_cast<int32_t>(nowMs - s_fui.abortArmUntil) < 0) {
                c.setTextDatum(TR_DATUM);
                c.setTextColor(COL_AMBER);
                c.drawString("TAP < AGAIN TO ABORT", ICM_LCD_WIDTH - 10, r3, &fonts::Font2);
            } else if (s.lastNrc != 0U) {
                snprintf(buf, sizeof(buf), "LAST NRC 0x%02X", static_cast<unsigned>(s.lastNrc));
                c.setTextDatum(TR_DATUM);
                c.setTextColor(p.dim);
                c.drawString(buf, ICM_LCD_WIDTH - 10, r3, &fonts::Font2);
            }
        }
        // Recent status lines
        const int r4 = r3 + 20;
        const int maxLines = (UI_BODY_BOT - 2 - r4) / 17;
        const int first = (s_fui.lineCount > maxLines) ? (s_fui.lineCount - maxLines) : 0;
        for (int i = first, k = 0; i < s_fui.lineCount; i++, k++) {
            const int ly = r4 + k * 17;
            if (!c.intersectsY(ly, 17)) continue;
            c.setClipRect(10, ly, ICM_LCD_WIDTH - 20, 17);
            c.setTextDatum(TL_DATUM);
            c.setTextColor(i == s_fui.lineCount - 1 ? p.bright : p.dim);
            c.drawString(s_fui.lines[i], 10, ly, &fonts::Font2);
            c.clearClipRect();
        }
        return;
    }

    // ---- Finished: banner + details + DONE ----
    const int bY = r1 + 26, bH = 42;
    if (c.intersectsY(bY, bH)) {
        uint32_t fill = COL_EMERALD, fg = COL_BLACK;
        if (s.success) {
            snprintf(buf, sizeof(buf), "%s", s.mode == FLASH_MODE_DRY_RUN ? "SUCCESS - READY" : "SUCCESS");
        } else if (s.state == FES_ABORTED) {
            fill = COL_AMBER;
            snprintf(buf, sizeof(buf), "ABORTED");
        } else {
            fill = COL_BOOST_RED;
            fg   = COL_WHITE;
            if (s.lastNrc) snprintf(buf, sizeof(buf), "FAILED (NRC 0x%02X)", static_cast<unsigned>(s.lastNrc));
            else           snprintf(buf, sizeof(buf), "FAILED");
        }
        c.fillRoundRect(8, bY, ICM_LCD_WIDTH - 16, bH, 7, fill);
        c.drawRoundRect(8, bY, ICM_LCD_WIDTH - 16, bH, 7, COL_WHITE);
        c.setTextDatum(MC_DATUM);
        c.setTextColor(fg);
        c.drawString(buf, ICM_LCD_WIDTH / 2, bY + bH / 2, &g_font30);
    }
    int ly = bY + bH + 4;
    auto line = [&](const char* txt, uint32_t col) {
        if (txt && *txt && c.intersectsY(ly, 16)) {
            c.setClipRect(10, ly, ICM_LCD_WIDTH - 20, 16);
            c.setTextDatum(TL_DATUM);
            c.setTextColor(col);
            c.drawString(txt, 10, ly, &fonts::Font2);
            c.clearClipRect();
        }
        ly += 16;
    };
    line(s.statusText, p.bright);
    if (s.ecuMayBeInBoot) {
        line("ECU MAY BE IN BOOTLOADER - RE-RUN PROGRAM, KEEP POWER ON", COL_AMBER);
    } else if (s.mode == FLASH_MODE_DRY_RUN && s.success) {
        line("NO ERASE / NO WRITE PERFORMED ($A5 / $34 NOT SENT)", p.dim);
    }
    if (s.mode == FLASH_MODE_READ_BACKUP && s.success && s.outputPath[0]) {
        snprintf(buf, sizeof(buf), "FILE: %s", s.outputPath);
        line(buf, COL_EMERALD);
    }
    if (s.logPath[0]) {
        snprintf(buf, sizeof(buf), "LOG: %s", fuiBaseName(s.logPath));
        line(buf, p.dim);
    } else {
        line("LOG: (not written - check SD card)", COL_AMBER);
    }

    const int dW = 200, dH = 36, dX = (ICM_LCD_WIDTH - dW) / 2, dY = UI_BODY_BOT - dH - 4;
    if (c.intersectsY(dY, dH + 2)) {
        drawOemSculptedButton(c, dX, dY, dW, dH, 7, p.primary, COL_WHITE, false, true);
        c.setTextDatum(MC_DATUM);
        c.setTextColor(p.onPrimary);
        c.drawString("DONE", dX + dW / 2, dY + dH / 2, &g_font24);
    }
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
                if (!s_fui.armed) fuiTryArm(st, nowMs);
                break;
            case NAV_TOUCH_DOWN:
                if (inCancel) triggerClearHighlightFlash(nowMs);
                if (inOk && s_fui.armed) {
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
            if (fuiInFooterBack(ev.x, ev.y)) triggerClearHighlightFlash(nowMs);
            if (fuiInFooterNext(ev.x, ev.y)) triggerSelectHighlightFlash(nowMs);
            break;
        case NAV_TAP:
            if (fuiInFooterBack(ev.x, ev.y)) {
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
                markDirtyAll();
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
        if (s.state == FES_APP_ERASE && s.bytesDone == 0U) h = fnvHash(h, nowMs / 100UL);   // sweep animation
        if (h != s_fui.progHash) {
            s_fui.progHash = h;
            markDirtyYRange(UI_SUB_BODY_TOP, UI_BODY_BOT);
        }
    } else if (scr == SCR_FLASHER_DETAIL && !s_fui.modalOpen) {
        uint32_t h = 2166136261UL;
        h = fnvHash(h, static_cast<uint32_t>(s_fui.pkgIdx + 1));
        h = fnvHash(h, static_cast<uint32_t>(curFrame().selectedIdx + 1));
        h = fnvHash(h, g_ui.themeSeq);
        if (h != s_fui.detailHash) {
            s_fui.detailHash = h;
            markDirtyYRange(UI_SUB_BODY_TOP, ICM_LCD_HEIGHT);
        }
    }
}
