#include "chime_driver.h"

void ChimeDriver::begin(ChimeEventFn evtFn, void* ctx) {
    evtFn_ = evtFn;
    ctx_   = ctx;
    toneActive_ = false;
    toneStopMs_ = 0;

#if ENABLE_CHIME_SPEAKER && defined(PIN_CHIME_OUT)
    pinMode(PIN_CHIME_OUT, OUTPUT);
    digitalWrite(PIN_CHIME_OUT, LOW);
#endif
}

void ChimeDriver::trigger(IcmChimeType type, uint16_t durationMs, uint8_t paramB1, uint8_t paramB2) {
    if (evtFn_) {
        IcmChimePayload evt{};
        evt.chime_type     = static_cast<uint8_t>(type);
        evt.on_duration_ms = durationMs;
        evt.param_b1       = paramB1;
        evt.param_b2       = paramB2;
        evtFn_(evt, ctx_);
    }

#if ENABLE_CHIME_SPEAKER && defined(PIN_CHIME_OUT)
    uint32_t freqHz = 0;
    uint16_t ms = durationMs;
    switch (type) {
        case ICM_CHIME_BLINK_CLICK:
            freqHz = 2200U;
            ms = 12U;
            break;
        case ICM_CHIME_DOOR_KEY:
            freqHz = 880U;
            if (ms == 0U) ms = 140U;
            break;
        case ICM_CHIME_SPA_BEEP:
            freqHz = 1480U;
            if (ms == 0U) ms = 90U;
            break;
        case ICM_CHIME_WARNING_DING:
            freqHz = 1046U;
            if (ms == 0U) ms = 180U;
            break;
        default:
            break;
    }
    if (freqHz > 0U) {
        tone(PIN_CHIME_OUT, freqHz);
        toneActive_ = true;
        toneStopMs_ = millis() + ms;
    } else {
        noTone(PIN_CHIME_OUT);
        toneActive_ = false;
    }
#else
    (void)durationMs;
#endif
}

void ChimeDriver::tick(uint32_t nowMs) {
#if ENABLE_CHIME_SPEAKER && defined(PIN_CHIME_OUT)
    if (toneActive_ && static_cast<int32_t>(nowMs - toneStopMs_) >= 0) {
        noTone(PIN_CHIME_OUT);
        digitalWrite(PIN_CHIME_OUT, LOW);
        toneActive_ = false;
    }
#else
    (void)nowMs;
#endif
}
