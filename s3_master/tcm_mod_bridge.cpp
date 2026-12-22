// =============================================================================
// tcm_mod_bridge.cpp - Pulls s3_master/tcm_mod/*.cpp into Arduino root build
// -----------------------------------------------------------------------------
// Note: tcm_mod_ui.cpp is a UI fragment #included directly inside icm2_ui.cpp's
// anonymous namespace (same pattern as flasher_ui.cpp and saab_diag_ui.cpp).
// =============================================================================
#include "tcm_mod/tcm_aw55_codec.cpp"
#include "tcm_mod/tcm_mod_standalone.cpp"
