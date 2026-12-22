// =============================================================================
// saab_diag_ui.h - espTECH32 > SAAB DIAG touchscreen UI fragment
// -----------------------------------------------------------------------------
// Textually #included by icm2_ui.cpp inside its anonymous namespace (same
// pattern as flasher/flasher_ui.h) so SAAB DIAG reuses StripCanvas, VLW fonts,
// active theme palette (g_ui.pal), sculpted OEM buttons, kinetic scroll, and
// toast/footer machinery with zero duplication.
// =============================================================================
#ifndef S3_MASTER_SAAB_DIAG_UI_FRAGMENT_H
#define S3_MASTER_SAAB_DIAG_UI_FRAGMENT_H

bool        saabDiagUiIsScreen(ScreenId scr);
bool        saabDiagUiKeepAwake(ScreenId scr);
const char* saabDiagUiTitle(ScreenId scr);

void saabDiagUiEnter(const VehicleStateSnapshot& st);
bool saabDiagUiStartRoot(const VehicleStateSnapshot& st);   // standalone shell root (no push)
void saabDiagUiOnLeaveScreen(ScreenId leaving);
int  saabDiagUiItemCount(ScreenId scr);
int  saabDiagUiRowHeight(ScreenId scr);
int  saabDiagUiListTop(ScreenId scr);
int  saabDiagUiListVisH(ScreenId scr);

void saabDiagUiActivateSelected(ScreenId scr, const VehicleStateSnapshot& st);
void saabDiagUiTap(ScreenId scr, int16_t x, int16_t y, const VehicleStateSnapshot& st);
void saabDiagUiTick(ScreenId scr, uint32_t nowMs, const VehicleStateSnapshot& st);
void saabDiagUiDraw(StripCanvas& c, ScreenId scr, const VehicleStateSnapshot& st, uint32_t nowMs);

#endif // S3_MASTER_SAAB_DIAG_UI_FRAGMENT_H
