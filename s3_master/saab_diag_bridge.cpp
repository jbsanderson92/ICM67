// Arduino only compiles the sketch root and src/ - pull the saab_diag/ engine in here
// (saab_diag_ui.cpp is a UI fragment textually #included by icm2_ui.cpp).
#include "saab_diag/saab_diag_engine.cpp"
#include "saab_diag/saab_diag_standalone.cpp"   // BOOT_MODE_SAAB_DIAG standalone shell host
