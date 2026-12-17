// Arduino only compiles the sketch root and src/ - pull a standalone module in here.
// One bridge per module so each module's anonymous namespace stays private to its own TU.
#include "flasher/flasher_standalone.cpp"
