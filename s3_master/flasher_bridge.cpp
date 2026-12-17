// Arduino only compiles the sketch root and src/ - pull the flasher/ module in here
// (same pattern as common_bridge.cpp). Each module keeps its private helpers in its
// own (anonymous / named) namespace with unique names, since they share this TU.
#include "flasher/flasher_pkg.cpp"
#include "flasher/flasher_log.cpp"
#include "flasher/flasher_transport.cpp"
#include "flasher/flasher_security.cpp"
#include "flasher/flasher_engine.cpp"
