// =============================================================================
// flasher_ui.h - espTECH32 > FLASHER touchscreen screens (Pass 3)
// -----------------------------------------------------------------------------
// UI FRAGMENT: this header and flasher_ui.cpp are textually #included by
// icm2_ui.cpp *inside its anonymous namespace* so the flasher screens reuse the
// exact ICM67 renderer: StripCanvas, VLW fonts (g_font24/30), theme palette
// (g_ui.pal), OEM sculpted buttons, toast/footer/dirty-strip machinery and the
// touch/physical-button NavEvent routing. They are NOT standalone translation
// units (flasher_bridge.cpp deliberately does not compile them).
//
// Back-end headers (flasher_pkg.h / flasher_engine.h ...) are included by
// icm2_ui.cpp at global scope BEFORE the anonymous namespace opens.
//
// Screens (appended to ScreenId so existing IDs stay stable):
//   SCR_FLASHER_BROWSER  : package list (menu list) + REFRESH row + empty state
//   SCR_FLASHER_DETAIL   : package detail + READ / BACKUP | DRY RUN | PROGRAM
//   SCR_FLASHER_PROGRESS : live engine progress, nav-locked while erasing/programming
//   (overlay)            : PROGRAM confirmation modal (tap CONFIRM to arm, then hold 2 s)
// =============================================================================
#ifndef S3_MASTER_FLASHER_UI_FRAGMENT_H
#define S3_MASTER_FLASHER_UI_FRAGMENT_H

struct MenuRow;   // defined later in icm2_ui.cpp (same anonymous namespace)

// ---- Routing / state queries ---------------------------------------------------
bool        flasherUiIsFlasherScreen(ScreenId scr);
bool        flasherUiCapturesNav(ScreenId scr);   // modal open or progress screen -> all NavEvents to flasher
bool        flasherUiModalActive();
bool        flasherUiBackLocked(ScreenId scr);    // ERASING / PROGRAMMING / LOADER in progress
bool        flasherUiKeepAwake();                 // keep backlight on, suppress PUSH START overlay
const char* flasherUiTitle(ScreenId scr);

// ---- Actions -------------------------------------------------------------------------
void flasherUiEnterBrowser();                                     // espTECH32 > FLASHER
int  flasherUiBuildBrowserRows(MenuRow* rows, int maxRows);
void flasherUiActivateBrowserRow(int idx);
void flasherUiActivateDetail(int idx, const VehicleStateSnapshot& st);
void flasherUiTapDetail(int16_t x, int16_t y, const VehicleStateSnapshot& st);
void flasherUiSwipeDetail(int16_t deltaX);
void flasherUiHandleNav(const NavEvent& ev, uint32_t nowMs, const VehicleStateSnapshot& st);
void flasherUiTick(uint32_t nowMs, const VehicleStateSnapshot& st);   // once per UI loop

// ---- Drawing (StripCanvas, called per dirty strip) --------------------------------------
void flasherUiDrawBrowserOverlay(StripCanvas& c, int rowCount);
void flasherUiDrawDetail(StripCanvas& c, const VehicleStateSnapshot& st);
void flasherUiDrawProgress(StripCanvas& c, const VehicleStateSnapshot& st);
void flasherUiDrawConfirmModal(StripCanvas& c, const VehicleStateSnapshot& st, uint32_t nowMs);

#endif // S3_MASTER_FLASHER_UI_FRAGMENT_H
