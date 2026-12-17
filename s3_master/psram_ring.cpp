#include "psram_ring.h"

SpscRingBuffer<CanLogRecord>  g_pbusRing;
SpscRingBuffer<CanLogRecord>  g_ibusRing;
SpscRingBuffer<DiagLogRecord> g_diagRing;

bool initPsramRings() {
    const bool hasPsram = psramFound();

    const size_t pbusPsramCap = PSRAM_PBUS_RING_BYTES / sizeof(CanLogRecord);
    const size_t ibusPsramCap = PSRAM_IBUS_RING_BYTES / sizeof(CanLogRecord);
    const size_t diagPsramCap = (128UL * 1024UL) / sizeof(DiagLogRecord);

    bool okP = g_pbusRing.init(pbusPsramCap, 512U, hasPsram);
    bool okI = g_ibusRing.init(ibusPsramCap, 256U, hasPsram);
    bool okD = g_diagRing.init(diagPsramCap, 64U,  hasPsram);
    return okP && okI && okD;
}

uint8_t getMaxLogRingFillPct() {
    const uint8_t p = g_pbusRing.fillPercent();
    const uint8_t i = g_ibusRing.fillPercent();
    const uint8_t d = g_diagRing.fillPercent();
    const uint8_t m = (p > i) ? p : i;
    return (d > m) ? d : m;
}
