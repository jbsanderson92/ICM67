// =============================================================================
// tcm_mod_ui.h - Standalone TCM Mod (AW55-50SN / SH7055) 4-Tab UI Fragment
// -----------------------------------------------------------------------------
// Textually #included inside icm2_ui.cpp's anonymous namespace (same pattern as
// flasher_ui.h and saab_diag_ui.h) so TCM Mod shares StripCanvas, VLW fonts,
// active theme palette (g_ui.pal), OEM sculpted buttons, P/I bus link badges,
// and unified EXIT confirmation modal with zero duplication.
// =============================================================================
#ifndef S3_MASTER_TCM_MOD_UI_FRAGMENT_H
#define S3_MASTER_TCM_MOD_UI_FRAGMENT_H

bool        tcmModUiIsScreen(ScreenId scr);
bool        tcmModUiModalActive();
bool        tcmModUiCapturesNav(ScreenId scr);
bool        tcmModUiBackLocked(ScreenId scr);
bool        tcmModUiKeepAwake(ScreenId scr);
const char* tcmModUiTitle(ScreenId scr);

void        tcmModUiStartRoot(const VehicleStateSnapshot& st);
void        tcmModUiNextTab();
int         tcmModUiItemCount(ScreenId scr);
int         tcmModUiRowHeight(ScreenId scr);
int         tcmModUiListVisH(ScreenId scr);

void        tcmModUiHandleNav(const NavEvent& ev, uint32_t nowMs, const VehicleStateSnapshot& st);
void        tcmModUiTap(int16_t x, int16_t y, uint32_t nowMs, const VehicleStateSnapshot& st);
void        tcmModUiTouchDown(int16_t x, int16_t y, uint32_t nowMs, const VehicleStateSnapshot& st);
void        tcmModUiTouchUp(uint32_t nowMs);
void        tcmModUiTick(ScreenId scr, uint32_t nowMs, const VehicleStateSnapshot& st);
void        tcmModUiDraw(StripCanvas& c, ScreenId scr, const VehicleStateSnapshot& st, uint32_t nowMs);

#endif // S3_MASTER_TCM_MOD_UI_FRAGMENT_H
