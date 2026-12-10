#ifndef C6_IBUS_RTC_CHIME_DRIVER_H
#define C6_IBUS_RTC_CHIME_DRIVER_H

#include <Arduino.h>
#include <stdint.h>

#include "../../user_config.h"
#include "../../shared_protocol.h"

// =============================================================================
// Optional O-Bus Chime / Turn-Signal Speaker Stub (Node 2 ESP32-C6)
//   Configured in user_config.h:
//     #define ENABLE_CHIME_SPEAKER 0   // Change to 1 when speaker/amp wired
//     // #define PIN_CHIME_OUT    7   // Uncomment to enable LEDC tone output
// =============================================================================
class ChimeDriver {
public:
    using ChimeEventFn = void (*)(const IcmChimePayload& evt, void* ctx);

    void begin(ChimeEventFn evtFn, void* ctx);
    void trigger(IcmChimeType type, uint16_t durationMs, uint8_t paramB1 = 0, uint8_t paramB2 = 0);
    void tick(uint32_t nowMs);

private:
    ChimeEventFn evtFn_        = nullptr;
    void*        ctx_          = nullptr;
    bool         toneActive_   = false;
    uint32_t     toneStopMs_   = 0;
};

#endif // C6_IBUS_RTC_CHIME_DRIVER_H
