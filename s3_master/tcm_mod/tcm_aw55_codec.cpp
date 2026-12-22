// =============================================================================
// tcm_aw55_codec.cpp - Aisin AW55-50SN / FA57 (Renesas SH7055) 64 KB Cal Codec
// =============================================================================
#include "tcm_aw55_codec.h"

#include <ctype.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

namespace {

constexpr uint16_t kDefaultGearRatiosX1000[5] = { 4657U, 3033U, 1982U, 1341U, 1018U };

constexpr uint32_t kSportFamilyOffsets[4] = {
    TCM_OFF_SHIFT_SPORT_0,
    TCM_OFF_SHIFT_SPORT_1,
    TCM_OFF_SHIFT_SPORT_2,
    TCM_OFF_SHIFT_SPORT_3
};

constexpr uint32_t kAuxShiftOffsets[TCM_AUX_SHIFT_COUNT] = {
    TCM_OFF_SHIFT_AUX_0,
    TCM_OFF_SHIFT_AUX_1,
    TCM_OFF_SHIFT_AUX_WINTER,
    TCM_OFF_SHIFT_AUX_GRADE,
    TCM_OFF_SHIFT_AUX_4,
    TCM_OFF_SHIFT_AUX_5
};

constexpr const char* kAuxShiftNames[TCM_AUX_SHIFT_COUNT] = {
    "AUX1 9284",
    "AUX2 9704",
    "WINTER 9944",
    "GRADE 9B84",
    "AUX5 AF5E",
    "AUX6 B19E"
};

constexpr uint32_t kAuxTccOffsets[TCM_AUX_TCC_COUNT] = {
    TCM_OFF_TCC_AUX_0,
    TCM_OFF_TCC_AUX_1,
    TCM_OFF_TCC_AUX_2,
    TCM_OFF_TCC_AUX_3,
    TCM_OFF_TCC_AUX_4,
    TCM_OFF_TCC_AUX_5
};

void setErr(char* buf, size_t cap, const char* msg) {
    if (!buf || cap == 0U) return;
    strncpy(buf, msg ? msg : "", cap - 1U);
    buf[cap - 1U] = '\0';
}

void extractTrimmedAscii(const uint8_t* src, size_t len, char* out, size_t outCap) {
    if (!out || outCap == 0U) return;
    size_t n = (len < (outCap - 1U)) ? len : (outCap - 1U);
    size_t w = 0U;
    for (size_t i = 0U; i < n; i++) {
        const uint8_t c = src[i];
        if (c == 0x00U || c == 0xFFU) break;
        out[w++] = (c >= 0x20U && c <= 0x7EU) ? static_cast<char>(c) : '?';
    }
    while (w > 0U && out[w - 1U] == ' ') w--;
    out[w] = '\0';
}

uint32_t parseDigitsPrefixU32(const char* s) {
    if (!s) return 0UL;
    while (*s == ' ') s++;
    uint32_t v = 0UL;
    bool any = false;
    while (*s >= '0' && *s <= '9') {
        any = true;
        v = v * 10UL + static_cast<uint32_t>(*s - '0');
        s++;
    }
    return any ? v : 0UL;
}

uint32_t sumBytesU32(const uint8_t* buf, size_t len) {
    uint32_t s = 0UL;
    for (size_t i = 0U; i < len; i++) s += buf[i];
    return s;
}

bool curveLooksValid(const uint8_t* cal64k, uint32_t off) {
    if ((off + TCM_CURVE_BYTES) > TCM_AW55_CAL_SIZE) return false;
    uint8_t count = 0U;
    uint16_t prevX = 0U;
    bool termFound = false;
    for (uint8_t i = 0U; i < 18U; i++) {
        const uint16_t x = tcmGetBe16(cal64k + off + static_cast<uint32_t>(i) * 4UL);
        const uint16_t y = tcmGetBe16(cal64k + off + static_cast<uint32_t>(i) * 4UL + 2UL);
        if (x >= 0xFF00U) {
            termFound = (y == 0xFFFFU || x == 0xFF00U || x == 0xFFFFU);
            break;
        }
        if (i == TCM_CURVE_MAX_PTS) return false;
        if (i > 0U && x < prevX) return false;
        if (y > 6000U) return false;
        prevX = x;
        count++;
    }
    return termFound && (count >= 4U);
}

int clampInt(int v, int lo, int hi) {
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

// Smoothly scales an active (non-sentinel) shift point by percentage in a low/mid pedal window,
// plus optional WOT RPM target in the 70-100% pedal window, plus manual per-point delta.
int computeTargetShiftY(uint16_t baseY, uint8_t pedalPct, int lowWindowPctMax,
                        int shiftScalePct, uint16_t wotRpmTarget,
                        uint8_t srcGearIdx0To3, bool isDownshift,
                        const uint16_t ratiosX1000[5], int16_t ptDelta) {
    float y = static_cast<float>(baseY);

    // 1. Cruise (0..50%) or Sport (0..60%) part-throttle percentage scaling,
    //    tapering smoothly to 0% across +15% pedal above lowWindowPctMax so there is never a step cliff.
    if (shiftScalePct != 0) {
        float w = 0.0f;
        if (static_cast<int>(pedalPct) <= lowWindowPctMax) {
            w = 1.0f;
        } else if (static_cast<int>(pedalPct) < (lowWindowPctMax + 16)) {
            w = static_cast<float>((lowWindowPctMax + 16) - static_cast<int>(pedalPct)) / 16.0f;
        }
        if (w > 0.0f) {
            const float factor = 1.0f + (static_cast<float>(shiftScalePct) * 0.01f * w);
            y *= factor;
        }
    }

    // 2. WOT Shift RPM (70..100% pedal): smoothly ramps gears 1->2, 2->3, 3->4 (srcGearIdx 0..2)
    //    toward wotRpmTarget at 100% pedal, and proportionally nudges 4->5 / matching kickdown downshifts.
    if (wotRpmTarget >= 5800U && pedalPct >= 66U) {
        const float wWot = (pedalPct >= 98U) ? 1.0f
                         : (static_cast<float>(static_cast<int>(pedalPct) - 66) / 32.0f);
        if (srcGearIdx0To3 <= 2U) {
            const uint16_t targetNoutFull = tcmEngineRpmToNout(wotRpmTarget, static_cast<uint8_t>(srcGearIdx0To3 + 1U), ratiosX1000);
            if (!isDownshift) {
                // Blend from current y at 66% pedal to targetNoutFull at 100% pedal
                const float leadFactor = 0.88f + 0.12f * wWot;
                const float desired = static_cast<float>(targetNoutFull) * leadFactor;
                y = y * (1.0f - wWot) + desired * wWot;
            } else {
                // Keep WOT kickdown proportional to stock WOT upshift delta without crowding upshift
                const uint16_t stockWotRefRpm = (srcGearIdx0To3 == 0U) ? 5470U : 5900U;
                const float ratioWot = static_cast<float>(wotRpmTarget) / static_cast<float>(stockWotRefRpm);
                if (ratioWot > 1.0f) {
                    y *= (1.0f + (ratioWot - 1.0f) * 0.65f * wWot);
                } else {
                    y *= (1.0f + (ratioWot - 1.0f) * 0.85f * wWot);
                }
            }
        } else {
            // 4->5 / 5->4: gentle proportional adjustment around 5900 RPM reference so 4th->5th stays highway-sane
            const float deltaPct = (static_cast<float>(static_cast<int>(wotRpmTarget) - 5900) / 5900.0f) * 0.5f * wWot;
            y *= (1.0f + deltaPct);
        }
    }

    int yi = static_cast<int>(lroundf(y)) + static_cast<int>(ptDelta);
    return clampInt(yi, 60, static_cast<int>(TCM_AW55_ACTIVE_Y_CAP));
}

void writeCurveYValues(uint8_t* workCal64k, uint32_t curveOff, const TcmDecodedCurve& dec) {
    for (uint8_t pt = 0U; pt < dec.count; pt++) {
        tcmPutBe16(workCal64k + curveOff + static_cast<uint32_t>(pt) * 4UL + 2UL, dec.yNout[pt]);
    }
}

void rebuildShiftFamily(const uint8_t* baseCal64k, uint8_t* workCal64k, uint32_t famOff,
                        int lowWindowPctMax, int shiftScalePct, uint16_t wotRpmTarget,
                        uint16_t effMaxRpmCap, const uint16_t ratiosX1000[5],
                        const int16_t (*optCurveDeltas)[TCM_CURVE_MAX_PTS],
                        TcmRebuildStats& stats) {
    // Check if this family has ANY edit requested; if completely untouched, keep exact OEM bytes!
    bool anyDelta = (shiftScalePct != 0) || (wotRpmTarget >= 5800U);
    if (!anyDelta && optCurveDeltas != nullptr) {
        for (uint8_t c = 0U; c < 8U && !anyDelta; c++) {
            for (uint8_t p = 0U; p < TCM_CURVE_MAX_PTS; p++) {
                if (optCurveDeltas[c][p] != 0) {
                    anyDelta = true;
                    break;
                }
            }
        }
    }
    if (!anyDelta) return;

    TcmDecodedCurve up[4]{};
    TcmDecodedCurve dn[4]{}; // dn[g] corresponds to gear pair g (0: 2->1 @ idx 7, 1: 3->2 @ idx 6, 2: 4->3 @ idx 5, 3: 5->4 @ idx 4)

    for (uint8_t g = 0U; g < 4U; g++) {
        tcmDecodeCurve(baseCal64k, baseCal64k, famOff + static_cast<uint32_t>(g) * TCM_CURVE_BYTES, up[g]);
        tcmDecodeCurve(baseCal64k, baseCal64k, famOff + static_cast<uint32_t>(7U - g) * TCM_CURVE_BYTES, dn[g]);

        for (uint8_t pt = 0U; pt < up[g].count; pt++) {
            if (up[g].isSentinel[pt]) continue; // NEVER touch disabled sentinels >= 5200
            const int16_t d = optCurveDeltas ? optCurveDeltas[g][pt] : 0;
            up[g].yNout[pt] = static_cast<uint16_t>(computeTargetShiftY(
                up[g].yNout[pt], up[g].pedalPct[pt], lowWindowPctMax, shiftScalePct,
                wotRpmTarget, g, false, ratiosX1000, d));
        }

        for (uint8_t pt = 0U; pt < dn[g].count; pt++) {
            if (dn[g].isSentinel[pt]) continue;
            const int16_t d = optCurveDeltas ? optCurveDeltas[7U - g][pt] : 0;
            dn[g].yNout[pt] = static_cast<uint16_t>(computeTargetShiftY(
                dn[g].yNout[pt], dn[g].pedalPct[pt], lowWindowPctMax, shiftScalePct,
                wotRpmTarget, g, true, ratiosX1000, d));
        }
    }

    // ---- Enforce Mandatory Safety Clamps 1, 2, 3 on Upshifts (g = 0..3) -----
    for (uint8_t g = 0U; g < 4U; g++) {
        const uint16_t redlineNout = tcmEngineRpmToNout(effMaxRpmCap, static_cast<uint8_t>(g + 1U), ratiosX1000);
        const uint16_t ceilNout = (redlineNout < TCM_AW55_ACTIVE_Y_CAP) ? redlineNout : TCM_AW55_ACTIVE_Y_CAP;

        // Clamp 1: Monotonicity left-to-right (Y[pt] >= Y[pt - 1])
        uint16_t prevActive = 0U;
        bool havePrev = false;
        for (uint8_t pt = 0U; pt < up[g].count; pt++) {
            if (up[g].isSentinel[pt]) continue;
            if (havePrev && up[g].yNout[pt] < prevActive) {
                up[g].yNout[pt] = prevActive;
                stats.monoClamps++;
            }
            // Clamp 2: Gear Ordering Upshift(g) >= Upshift(g - 1) + 62
            if (g > 0U && pt < up[g - 1U].count && !up[g - 1U].isSentinel[pt]) {
                const uint16_t minOrdered = static_cast<uint16_t>(up[g - 1U].yNout[pt] + TCM_AW55_MIN_GEAR_SEP);
                if (up[g].yNout[pt] < minOrdered) {
                    up[g].yNout[pt] = minOrdered;
                    stats.gearOrderClamps++;
                }
            }
            // Clamp 3: Mechanical Redline Ceiling
            if (up[g].yNout[pt] > ceilNout) {
                up[g].yNout[pt] = ceilNout;
                stats.redlineClamps++;
            }
            // Re-verify monotonicity after gear-order/ceiling
            if (havePrev && up[g].yNout[pt] < prevActive) {
                up[g].yNout[pt] = prevActive;
                stats.monoClamps++;
            }
            prevActive = up[g].yNout[pt];
            havePrev = true;
        }

        // Right-to-left pass if manual point edit lowered a right-hand point via override
        // (wait: left-to-right already raised right-hand points, unless user tapped [-] on pt:
        //  handled cleanly because left-to-right enforces Y[pt] >= Y[pt-1])
    }

    // ---- Enforce Mandatory Safety Clamp 1 & 4 on Downshifts (g = 0..3) ------
    for (uint8_t g = 0U; g < 4U; g++) {
        // Left-to-right monotonicity first
        uint16_t prevActive = 0U;
        bool havePrev = false;
        for (uint8_t pt = 0U; pt < dn[g].count; pt++) {
            if (dn[g].isSentinel[pt]) continue;
            if (havePrev && dn[g].yNout[pt] < prevActive) {
                dn[g].yNout[pt] = prevActive;
                stats.monoClamps++;
            }
            prevActive = dn[g].yNout[pt];
            havePrev = true;
        }

        // Clamp 4: Anti-Hunting Hysteresis Downshift(g) <= Upshift(g) - 62
        for (uint8_t pt = 0U; pt < dn[g].count; pt++) {
            if (dn[g].isSentinel[pt]) continue;
            if (pt < up[g].count && !up[g].isSentinel[pt]) {
                const uint16_t maxDn = (up[g].yNout[pt] > (TCM_AW55_MIN_SHIFT_HYST + 40U))
                                           ? static_cast<uint16_t>(up[g].yNout[pt] - TCM_AW55_MIN_SHIFT_HYST)
                                           : 40U;
                if (dn[g].yNout[pt] > maxDn) {
                    dn[g].yNout[pt] = maxDn;
                    stats.hysteresisClamps++;
                }
            }
        }

        // Right-to-left monotonicity preservation so hysteresis clamping never leaves Y[pt] > Y[pt+1]
        uint16_t nextActive = 0xFFFFU;
        for (int pt = static_cast<int>(dn[g].count) - 1; pt >= 0; pt--) {
            if (dn[g].isSentinel[pt]) continue;
            if (dn[g].yNout[pt] > nextActive) {
                dn[g].yNout[pt] = nextActive;
                stats.monoClamps++;
            }
            nextActive = dn[g].yNout[pt];
        }
    }

    for (uint8_t g = 0U; g < 4U; g++) {
        writeCurveYValues(workCal64k, famOff + static_cast<uint32_t>(g) * TCM_CURVE_BYTES, up[g]);
        writeCurveYValues(workCal64k, famOff + static_cast<uint32_t>(7U - g) * TCM_CURVE_BYTES, dn[g]);
    }
}

void rebuildTccFamily(const uint8_t* baseCal64k, uint8_t* workCal64k, uint32_t famOff,
                      int8_t tccOffsetKph, const int16_t (*optTccDeltas)[TCM_CURVE_MAX_PTS],
                      TcmRebuildStats& stats) {
    bool anyDelta = (tccOffsetKph != 0);
    if (!anyDelta && optTccDeltas != nullptr) {
        for (uint8_t c = 0U; c < 6U && !anyDelta; c++) {
            for (uint8_t p = 0U; p < TCM_CURVE_MAX_PTS; p++) {
                if (optTccDeltas[c][p] != 0) {
                    anyDelta = true;
                    break;
                }
            }
        }
    }
    if (!anyDelta) return;

    const int offsetNout = static_cast<int>(lroundf(static_cast<float>(tccOffsetKph) * TCM_AW55_NOUT_PER_KPH));

    // Gears 3..5 correspond to Lock indices 2..4 (+0x090..+0x120) and Unlock indices 7..9 (+0x1F8..+0x288)
    for (uint8_t gi = 0U; gi < 3U; gi++) {
        const uint8_t lkCurveIdx = static_cast<uint8_t>(2U + gi);
        const uint8_t unCurveIdx = static_cast<uint8_t>(7U + gi);
        const uint32_t lkOff = famOff + static_cast<uint32_t>(lkCurveIdx) * TCM_CURVE_BYTES;
        const uint32_t unOff = famOff + static_cast<uint32_t>(unCurveIdx) * TCM_CURVE_BYTES;

        TcmDecodedCurve lk{};
        TcmDecodedCurve un{};
        tcmDecodeCurve(baseCal64k, baseCal64k, lkOff, lk);
        tcmDecodeCurve(baseCal64k, baseCal64k, unOff, un);

        for (uint8_t pt = 0U; pt < lk.count; pt++) {
            if (lk.isSentinel[pt]) continue; // NEVER modify sentinel >= 5200
            const int16_t d = optTccDeltas ? optTccDeltas[gi][pt] : 0;
            const int v = static_cast<int>(lk.yNout[pt]) + offsetNout + static_cast<int>(d);
            lk.yNout[pt] = static_cast<uint16_t>(clampInt(v, 400, static_cast<int>(TCM_AW55_ACTIVE_Y_CAP)));
        }

        for (uint8_t pt = 0U; pt < un.count; pt++) {
            if (un.isSentinel[pt]) continue;
            const int16_t d = optTccDeltas ? optTccDeltas[3U + gi][pt] : 0;
            const int v = static_cast<int>(un.yNout[pt]) + offsetNout + static_cast<int>(d);
            un.yNout[pt] = static_cast<uint16_t>(clampInt(v, 350, static_cast<int>(TCM_AW55_ACTIVE_Y_CAP)));
        }

        // Clamp 1 on TCC Lock: Monotonicity across active (non-sentinel) points
        uint16_t prevLk = 0U;
        bool havePrevLk = false;
        for (uint8_t pt = 0U; pt < lk.count; pt++) {
            if (lk.isSentinel[pt]) continue;
            if (havePrevLk && lk.yNout[pt] < prevLk) {
                lk.yNout[pt] = prevLk;
                stats.monoClamps++;
            }
            prevLk = lk.yNout[pt];
            havePrevLk = true;
        }

        // Clamp 1 + Clamp 4 on TCC Unlock: Monotonicity & TCC_Unlock(g) <= TCC_Lock(g) - 42
        uint16_t prevUn = 0U;
        bool havePrevUn = false;
        for (uint8_t pt = 0U; pt < un.count; pt++) {
            if (un.isSentinel[pt]) continue;
            if (havePrevUn && un.yNout[pt] < prevUn) {
                un.yNout[pt] = prevUn;
                stats.monoClamps++;
            }
            prevUn = un.yNout[pt];
            havePrevUn = true;
        }

        for (uint8_t pt = 0U; pt < un.count; pt++) {
            if (un.isSentinel[pt]) continue;
            if (pt < lk.count && !lk.isSentinel[pt]) {
                const uint16_t maxUn = (lk.yNout[pt] > (TCM_AW55_MIN_TCC_HYST + 200U))
                                           ? static_cast<uint16_t>(lk.yNout[pt] - TCM_AW55_MIN_TCC_HYST)
                                           : 200U;
                if (un.yNout[pt] > maxUn) {
                    un.yNout[pt] = maxUn;
                    stats.hysteresisClamps++;
                }
            }
        }

        uint16_t nextUn = 0xFFFFU;
        for (int pt = static_cast<int>(un.count) - 1; pt >= 0; pt--) {
            if (un.isSentinel[pt]) continue;
            if (un.yNout[pt] > nextUn) {
                un.yNout[pt] = nextUn;
                stats.monoClamps++;
            }
            nextUn = un.yNout[pt];
        }

        writeCurveYValues(workCal64k, lkOff, lk);
        writeCurveYValues(workCal64k, unOff, un);
    }
}

} // namespace

// =============================================================================
// Public Implementation
// =============================================================================
uint16_t tcmGetBe16(const uint8_t* p) {
    return static_cast<uint16_t>((static_cast<uint16_t>(p[0]) << 8U) | p[1]);
}

uint32_t tcmGetBe32(const uint8_t* p) {
    return (static_cast<uint32_t>(p[0]) << 24U) |
           (static_cast<uint32_t>(p[1]) << 16U) |
           (static_cast<uint32_t>(p[2]) << 8U)  |
           static_cast<uint32_t>(p[3]);
}

void tcmPutBe16(uint8_t* p, uint16_t v) {
    p[0] = static_cast<uint8_t>((v >> 8U) & 0xFFU);
    p[1] = static_cast<uint8_t>(v & 0xFFU);
}

void tcmPutBe32(uint8_t* p, uint32_t v) {
    p[0] = static_cast<uint8_t>((v >> 24U) & 0xFFU);
    p[1] = static_cast<uint8_t>((v >> 16U) & 0xFFU);
    p[2] = static_cast<uint8_t>((v >> 8U) & 0xFFU);
    p[3] = static_cast<uint8_t>(v & 0xFFU);
}

float tcmNoutToKph(uint16_t nout) {
    return static_cast<float>(nout) / TCM_AW55_NOUT_PER_KPH;
}

float tcmNoutToMph(uint16_t nout) {
    return static_cast<float>(nout) / TCM_AW55_NOUT_PER_MPH;
}

uint16_t tcmKphToNout(float kph) {
    if (kph <= 0.0f) return 0U;
    const long v = lroundf(kph * TCM_AW55_NOUT_PER_KPH);
    return (v > 65535L) ? 65535U : static_cast<uint16_t>(v);
}

uint16_t tcmMphToNout(float mph) {
    if (mph <= 0.0f) return 0U;
    const long v = lroundf(mph * TCM_AW55_NOUT_PER_MPH);
    return (v > 65535L) ? 65535U : static_cast<uint16_t>(v);
}

uint16_t tcmNoutToEngineRpm(uint16_t nout, uint8_t gear1To5, const uint16_t ratiosX1000[5]) {
    const uint8_t idx = (gear1To5 >= 1U && gear1To5 <= 5U) ? static_cast<uint8_t>(gear1To5 - 1U) : 0U;
    const uint16_t r = ratiosX1000 ? ratiosX1000[idx] : kDefaultGearRatiosX1000[idx];
    const uint32_t rpm = (static_cast<uint32_t>(nout) * static_cast<uint32_t>(r)) / 1000UL;
    return (rpm > 65535UL) ? 65535U : static_cast<uint16_t>(rpm);
}

uint16_t tcmEngineRpmToNout(uint16_t rpm, uint8_t gear1To5, const uint16_t ratiosX1000[5]) {
    const uint8_t idx = (gear1To5 >= 1U && gear1To5 <= 5U) ? static_cast<uint8_t>(gear1To5 - 1U) : 0U;
    const uint16_t r = (ratiosX1000 && ratiosX1000[idx] > 0U) ? ratiosX1000[idx] : kDefaultGearRatiosX1000[idx];
    const uint32_t nout = (static_cast<uint32_t>(rpm) * 1000UL) / static_cast<uint32_t>(r);
    return (nout > 65535UL) ? 65535U : static_cast<uint16_t>(nout);
}

bool tcmValidateGbfHeader20(const uint8_t hdr20[20]) {
    if (!hdr20) return false;
    const uint16_t modId = tcmGetBe16(hdr20 + 2U);
    if (hdr20[4] != 0x21U) return false;
    if (modId == 0U || modId > 0x0010U) return false;
    if (hdr20[11] != 0x01U) return false;
    const uint32_t addr = tcmGetBe32(hdr20 + 12U);
    const uint32_t size = tcmGetBe32(hdr20 + 16U);
    return (addr == TCM_AW55_CAL_FLASH_ADDR) && (size == TCM_AW55_CAL_SIZE);
}

bool tcmInspectCal64k(const uint8_t* cal64k, TcmCalHeaderInfo& outInfo, const uint8_t* optGbfHdr20) {
    memset(&outInfo, 0, sizeof(outInfo));
    if (!cal64k) return false;

    outInfo.validMagic = (tcmGetBe32(cal64k + TCM_OFF_MAGIC) == TCM_AW55_MAGIC_BE);
    extractTrimmedAscii(cal64k + TCM_OFF_HW_PN_ASCII,  16U, outInfo.hwPn,  sizeof(outInfo.hwPn));
    extractTrimmedAscii(cal64k + TCM_OFF_OS_PN_ASCII,  16U, outInfo.osPn,  sizeof(outInfo.osPn));
    extractTrimmedAscii(cal64k + TCM_OFF_CAL_PN_ASCII, 16U, outInfo.calPn, sizeof(outInfo.calPn));
    extractTrimmedAscii(cal64k + TCM_OFF_CAL_ALPHA,     2U, outInfo.alpha, sizeof(outInfo.alpha));
    if (outInfo.alpha[0] == '\0') {
        outInfo.alpha[0] = 'A';
        outInfo.alpha[1] = 'A';
        outInfo.alpha[2] = '\0';
    }
    outInfo.endModelPn   = tcmGetBe32(cal64k + TCM_OFF_END_MODEL_U32);
    outInfo.calPnNumeric = parseDigitsPrefixU32(outInfo.calPn);
    if (outInfo.calPnNumeric == 0UL) outInfo.calPnNumeric = 55560820UL;

    // Gear ratios @ 0x15AC: [5115, 4657(G1), 3033(G2), 2301, 1982(G3), 1504, 1341(G4), 1018(G5)]
    const uint16_t r1 = tcmGetBe16(cal64k + TCM_OFF_GEAR_RATIOS + 2UL);
    const uint16_t r2 = tcmGetBe16(cal64k + TCM_OFF_GEAR_RATIOS + 4UL);
    const uint16_t r3 = tcmGetBe16(cal64k + TCM_OFF_GEAR_RATIOS + 8UL);
    const uint16_t r4 = tcmGetBe16(cal64k + TCM_OFF_GEAR_RATIOS + 12UL);
    const uint16_t r5 = tcmGetBe16(cal64k + TCM_OFF_GEAR_RATIOS + 14UL);
    if (r1 >= 4000U && r1 <= 5200U && r2 >= 2500U && r2 <= 3500U &&
        r3 >= 1700U && r3 <= 2300U && r4 >= 1100U && r4 <= 1600U && r5 >= 850U && r5 <= 1200U) {
        outInfo.gearRatioX1000[0] = r1;
        outInfo.gearRatioX1000[1] = r2;
        outInfo.gearRatioX1000[2] = r3;
        outInfo.gearRatioX1000[3] = r4;
        outInfo.gearRatioX1000[4] = r5;
    } else {
        memcpy(outInfo.gearRatioX1000, kDefaultGearRatiosX1000, sizeof(kDefaultGearRatiosX1000));
    }
    const uint16_t fd = tcmGetBe16(cal64k + TCM_OFF_FINAL_DRIVE);
    outInfo.finalDriveX1000 = (fd >= 2000U && fd <= 3500U) ? fd : 2440U;

    // Validate SH7055 tail checksum descriptor @ 0xFFE0
    const uint32_t cnt = tcmGetBe32(cal64k + TCM_OFF_CSUM_TABLE);
    if (cnt >= 1UL && cnt <= 2UL) {
        const uint32_t start0 = tcmGetBe32(cal64k + TCM_OFF_CSUM_TABLE + 4UL);
        const uint32_t end0   = tcmGetBe32(cal64k + TCM_OFF_CSUM_TABLE + 4UL + 4UL * cnt);
        if (start0 <= TCM_AW55_CAL_FLASH_ADDR && end0 == 0x0007FFFFUL) {
            outInfo.validTailTable = true;
            outInfo.csum0Off       = TCM_OFF_CSUM_TABLE + 4UL + 8UL * cnt; // 0xFFF4 when cnt==2
            outInfo.baseCsum0      = tcmGetBe32(cal64k + outInfo.csum0Off);
            outInfo.workCsum0      = outInfo.baseCsum0;
        }
    }
    if (!outInfo.validTailTable) {
        outInfo.csum0Off  = TCM_OFF_CSUM0_DEFAULT;
        outInfo.baseCsum0 = tcmGetBe32(cal64k + TCM_OFF_CSUM0_DEFAULT);
        outInfo.workCsum0 = outInfo.baseCsum0;
    }

    const bool exactPnMatch = (strcmp(outInfo.calPn, "55560820") == 0) &&
                              (strcmp(outInfo.osPn,  "55560822") == 0);
    outInfo.pnMismatchWarning = outInfo.validMagic && !exactPnMatch;

    // Structural sanity check on target tables so unknown PNs don't corrupt non-matching layouts
    const uint16_t tq1 = tcmGetBe16(cal64k + TCM_OFF_TORQUE_CAPS + 2UL);
    const uint16_t tq4 = tcmGetBe16(cal64k + TCM_OFF_TORQUE_CAPS + 8UL);
    outInfo.tablesRecognized = outInfo.validMagic && outInfo.validTailTable &&
                               (tq1 >= 1500U && tq1 <= 6000U) &&
                               (tq4 >= 1500U && tq4 <= 6000U) &&
                               curveLooksValid(cal64k, TCM_OFF_SHIFT_NORM_A) &&
                               curveLooksValid(cal64k, TCM_OFF_SHIFT_SPORT_0) &&
                               curveLooksValid(cal64k, TCM_OFF_TCC_PRIMARY + 2UL * TCM_CURVE_BYTES);

    if (optGbfHdr20 && tcmValidateGbfHeader20(optGbfHdr20)) {
        outInfo.hadGbfHeader = true;
        memcpy(outInfo.gbfHeader, optGbfHdr20, 20U);
    } else {
        outInfo.hadGbfHeader = false;
        // Synthesize canonical Module 03 GBF header (produces exact 0x5687 on stock 55560820AA!)
        const uint16_t synthCsum = static_cast<uint16_t>((0x0400UL - (sumBytesU32(cal64k, TCM_AW55_CAL_SIZE) & 0xFFFFUL)) & 0xFFFFUL);
        tcmPutBe16(outInfo.gbfHeader + 0U, synthCsum);
        tcmPutBe16(outInfo.gbfHeader + 2U, 0x0003U);
        outInfo.gbfHeader[4]  = 0x21U;
        tcmPutBe32(outInfo.gbfHeader + 5U, outInfo.calPnNumeric);
        outInfo.gbfHeader[9]  = static_cast<uint8_t>(outInfo.alpha[0] ? outInfo.alpha[0] : 'A');
        outInfo.gbfHeader[10] = static_cast<uint8_t>(outInfo.alpha[1] ? outInfo.alpha[1] : 'A');
        outInfo.gbfHeader[11] = 0x01U;
        tcmPutBe32(outInfo.gbfHeader + 12U, TCM_AW55_CAL_FLASH_ADDR);
        tcmPutBe32(outInfo.gbfHeader + 16U, TCM_AW55_CAL_SIZE);
    }
    return outInfo.validMagic;
}

bool tcmParseCalibrationImage(const uint8_t* rawBuf, size_t rawLen,
                              uint8_t* outCal64k, TcmCalHeaderInfo& outInfo,
                              char* errBuf, size_t errCap) {
    memset(&outInfo, 0, sizeof(outInfo));
    if (!rawBuf || !outCal64k) {
        setErr(errBuf, errCap, "NULL BUFFER");
        return false;
    }

    const uint8_t* calSrc = nullptr;
    const uint8_t* gbfHdr = nullptr;

    if (rawLen == TCM_AW55_CAL_SIZE) {
        calSrc = rawBuf;
    } else if (rawLen == TCM_AW55_GBF_TOTAL_SIZE) {
        if (!tcmValidateGbfHeader20(rawBuf)) {
            setErr(errBuf, errCap, "INVALID 20B GBF HEADER");
            return false;
        }
        gbfHdr = rawBuf;
        calSrc = rawBuf + TCM_AW55_GBF_HDR_LEN;
    } else {
        char tmp[48];
        snprintf(tmp, sizeof(tmp), "BAD SIZE %lu B (NEED 65536/65556)", static_cast<unsigned long>(rawLen));
        setErr(errBuf, errCap, tmp);
        return false;
    }

    if (tcmGetBe32(calSrc + TCM_OFF_MAGIC) != TCM_AW55_MAGIC_BE) {
        setErr(errBuf, errCap, "BAD MAGIC (NOT 0x12345678 AW55 CAL)");
        return false;
    }

    if (outCal64k != calSrc) {
        memcpy(outCal64k, calSrc, TCM_AW55_CAL_SIZE);
    }
    if (!tcmInspectCal64k(outCal64k, outInfo, gbfHdr)) {
        setErr(errBuf, errCap, "HEADER VALIDATION FAILED");
        return false;
    }
    if (!outInfo.validTailTable) {
        setErr(errBuf, errCap, "INVALID 0xFFE0 TAIL CSUM TABLE");
        return false;
    }
    setErr(errBuf, errCap, "OK");
    return true;
}

uint32_t recalcTcmCalChecksum(const uint8_t* baseCal64k, uint8_t* workCal64k) {
    if (!baseCal64k || !workCal64k) return 0UL;

    // Disassembled SH7055 routine @ 0x020B60..0x020B92 (55560822AA):
    //   Table @ 0x07FFE0 (cal offset 0xFFE0):
    //     count    = be32(0xFFE0)  (2 on 55560820AA)
    //     start[i] = be32(0xFFE4 + 4*i)
    //     end[i]   = be32(0xFFE4 + 4*count + 4*i)
    //     csum[i]  = be32(0xFFE4 + 8*count + 4*i)  (csum[0] @ 0xFFF4)
    //   For 4-byte aligned addr in [start[0]..end[0]-1], skipping
    //   0x07FFE0 <= addr <= 0x07FFE0 + 12*count (0xFFE0..0xFFF8 inclusive; 0xFFFC IS summed!),
    //   acc += (~word32_be) (mod 2^32).
    //   Delta identity: (~w_work) - (~w_base) == (w_base - w_work) (mod 2^32).
    uint32_t count = tcmGetBe32(baseCal64k + TCM_OFF_CSUM_TABLE);
    if (count < 1UL || count > 2UL) count = 2UL;

    const uint32_t skipLastOff = TCM_OFF_CSUM_TABLE + 12UL * count; // 0xFFF8 when count == 2
    const uint32_t csum0Off    = TCM_OFF_CSUM_TABLE + 4UL + 8UL * count; // 0xFFF4 when count == 2

    // Keep tail descriptor metadata (0xFFE0..skipLastOff) identical to base_cal before updating csum0
    memcpy(workCal64k + TCM_OFF_CSUM_TABLE, baseCal64k + TCM_OFF_CSUM_TABLE,
           (skipLastOff - TCM_OFF_CSUM_TABLE) + 4UL);

    uint32_t acc = tcmGetBe32(baseCal64k + csum0Off);
    for (uint32_t off = 0UL; off < TCM_AW55_CAL_SIZE; off += 4UL) {
        if (off >= TCM_OFF_CSUM_TABLE && off <= skipLastOff) {
            continue;
        }
        const uint32_t wBase = tcmGetBe32(baseCal64k + off);
        const uint32_t wWork = tcmGetBe32(workCal64k + off);
        acc += (wBase - wWork);
    }

    tcmPutBe32(workCal64k + csum0Off, acc);
    return acc;
}

void tcmBuildGbfHeader20(const TcmCalHeaderInfo& info,
                         const uint8_t* baseCal64k, const uint8_t* workCal64k,
                         uint8_t outHdr20[20]) {
    if (!outHdr20) return;
    memcpy(outHdr20, info.gbfHeader, 20U);
    if (!tcmValidateGbfHeader20(outHdr20)) {
        tcmPutBe16(outHdr20 + 0U, 0x5687U);
        tcmPutBe16(outHdr20 + 2U, 0x0003U);
        outHdr20[4]  = 0x21U;
        tcmPutBe32(outHdr20 + 5U, info.calPnNumeric ? info.calPnNumeric : 55560820UL);
        outHdr20[9]  = static_cast<uint8_t>(info.alpha[0] ? info.alpha[0] : 'A');
        outHdr20[10] = static_cast<uint8_t>(info.alpha[1] ? info.alpha[1] : 'A');
        outHdr20[11] = 0x01U;
        tcmPutBe32(outHdr20 + 12U, TCM_AW55_CAL_FLASH_ADDR);
        tcmPutBe32(outHdr20 + 16U, TCM_AW55_CAL_SIZE);
    }
    if (baseCal64k && workCal64k) {
        const uint16_t baseCs = tcmGetBe16(outHdr20 + 0U);
        const uint32_t sBase  = sumBytesU32(baseCal64k, TCM_AW55_CAL_SIZE);
        const uint32_t sWork  = sumBytesU32(workCal64k, TCM_AW55_CAL_SIZE);
        const uint16_t newCs  = static_cast<uint16_t>((static_cast<uint32_t>(baseCs) + (sBase - sWork)) & 0xFFFFUL);
        tcmPutBe16(outHdr20 + 0U, newCs);
    }
}

void tcmInitStockParams(TcmModParams& p, const uint8_t* baseCal64k) {
    memset(&p, 0, sizeof(p));
    p.preset            = TCM_PRESET_STOCK;
    p.cruiseShiftPct    = 0;
    p.sportShiftPct     = 0;
    p.wotShiftRpm       = 0U;    // 0 = unmodified stock WOT RPM points
    p.maxRpmCap         = 6200U; // default 6200 RPM mechanical redline cap
    p.tccLockOffsetKph  = 0;
    p.syncAuxTcc        = false;
    p.torqueCapLowNm    = 280U;
    p.torqueCapHighNm   = 300U;
    p.sentronicFloorPct = 0;
    p.auxShiftSyncMask  = 0U;
    p.selectedAuxIdx    = 0U;

    if (baseCal64k) {
        const uint16_t rawLo = tcmGetBe16(baseCal64k + TCM_OFF_TORQUE_CAPS + 2UL);
        const uint16_t rawHi = tcmGetBe16(baseCal64k + TCM_OFF_TORQUE_CAPS + 8UL);
        if (rawLo >= 1500U && rawLo <= 6000U) p.torqueCapLowNm  = static_cast<uint16_t>((rawLo + 5U) / 10U);
        if (rawHi >= 1500U && rawHi <= 6000U) p.torqueCapHighNm = static_cast<uint16_t>((rawHi + 5U) / 10U);
    }
}

void tcmApplyPresetParams(TcmModPreset preset, TcmModParams& p,
                          const uint8_t* baseCal64k,
                          TcmPointOverrides* optClearedOverrides) {
    const uint8_t savedAuxIdx  = p.selectedAuxIdx;
    const uint8_t savedAuxMask = p.auxShiftSyncMask;
    const bool    savedSyncTcc = p.syncAuxTcc;

    tcmInitStockParams(p, baseCal64k);
    p.selectedAuxIdx   = (savedAuxIdx < TCM_AUX_SHIFT_COUNT) ? savedAuxIdx : 0U;
    p.auxShiftSyncMask = savedAuxMask;
    p.syncAuxTcc       = savedSyncTcc;
    if (optClearedOverrides) {
        memset(optClearedOverrides, 0, sizeof(TcmPointOverrides));
    }

    p.preset = preset;
    switch (preset) {
        case TCM_PRESET_STOCK:
            p.syncAuxTcc       = false;
            p.auxShiftSyncMask = 0U;
            break;

        case TCM_PRESET_OEM_PLUS:
            // Refined daily driver: +6% part-throttle cruise response, +12% Sport alertness,
            // 6100 RPM WOT upshift, -4 km/h cleaner 4th/5th highway lockup, 330/360 Nm caps, -10% Sentronic floor
            p.cruiseShiftPct    = 6;
            p.sportShiftPct     = 12;
            p.wotShiftRpm       = 6100U;
            p.maxRpmCap         = 6200U;
            p.tccLockOffsetKph  = -4;
            p.torqueCapLowNm    = 330U;
            p.torqueCapHighNm   = 360U;
            p.sentronicFloorPct = -10;
            break;

        case TCM_PRESET_SPORT_STG1:
            // Stage-1 B207R / Aero: +12% Cruise, +20% Sport, 6250 RPM WOT,
            // +5 km/h later TCC lockup, 370/410 Nm torque limiters, -20% Sentronic manual down/upshift freedom
            p.cruiseShiftPct    = 12;
            p.sportShiftPct     = 20;
            p.wotShiftRpm       = 6250U;
            p.maxRpmCap         = 6350U;
            p.tccLockOffsetKph  = 5;
            p.torqueCapLowNm    = 370U;
            p.torqueCapHighNm   = 410U;
            p.sentronicFloorPct = -20;
            break;

        case TCM_PRESET_CUSTOM:
        default:
            break;
    }
}

bool tcmParamsAreStock(const TcmModParams& p, const uint8_t* baseCal64k, const TcmPointOverrides* ov) {
    TcmModParams stk{};
    tcmInitStockParams(stk, baseCal64k);
    if (p.cruiseShiftPct != 0 || p.sportShiftPct != 0 || p.wotShiftRpm != 0U ||
        p.tccLockOffsetKph != 0 || p.sentronicFloorPct != 0 ||
        p.torqueCapLowNm != stk.torqueCapLowNm || p.torqueCapHighNm != stk.torqueCapHighNm) {
        return false;
    }
    if (ov) {
        const uint8_t* bytes = reinterpret_cast<const uint8_t*>(ov);
        for (size_t i = 0U; i < sizeof(TcmPointOverrides); i++) {
            if (bytes[i] != 0U) return false;
        }
    }
    return true;
}

uint32_t tcmAuxShiftFamilyOffset(uint8_t auxIdx) {
    return kAuxShiftOffsets[(auxIdx < TCM_AUX_SHIFT_COUNT) ? auxIdx : 0U];
}

const char* tcmAuxShiftFamilyName(uint8_t auxIdx) {
    return kAuxShiftNames[(auxIdx < TCM_AUX_SHIFT_COUNT) ? auxIdx : 0U];
}

uint32_t tcmAuxTccFamilyOffset(uint8_t auxIdx) {
    return kAuxTccOffsets[(auxIdx < TCM_AUX_TCC_COUNT) ? auxIdx : 0U];
}

void tcmDecodeCurve(const uint8_t* cal64k, const uint8_t* baseCal64k,
                    uint32_t curveOff, TcmDecodedCurve& out) {
    memset(&out, 0, sizeof(out));
    if (!cal64k || (curveOff + TCM_CURVE_BYTES) > TCM_AW55_CAL_SIZE) return;
    const uint8_t* refBase = baseCal64k ? baseCal64k : cal64k;

    uint16_t maxXHi = 0U;
    for (uint8_t i = 0U; i < TCM_CURVE_MAX_PTS; i++) {
        const uint32_t pOff = curveOff + static_cast<uint32_t>(i) * 4UL;
        const uint16_t x    = tcmGetBe16(cal64k + pOff);
        if (x >= 0xFF00U) break;
        const uint16_t y     = tcmGetBe16(cal64k + pOff + 2UL);
        const uint16_t baseY = tcmGetBe16(refBase + pOff + 2UL);

        out.xQ88[i]       = x;
        out.yNout[i]      = y;
        out.isSentinel[i] = (baseY >= TCM_AW55_SENTINEL_MIN);
        const uint16_t xHi = static_cast<uint16_t>(x >> 8U);
        if (xHi > maxXHi) maxXHi = xHi;
        out.count++;
    }

    // SH7055 0x04529A pedal axis scaling: 55560820AA curves use X_hi in 0..240 (pedal 0..1000 / 4),
    // while generic 0..100 curves have maxXHi <= 100.
    const bool scale240 = (maxXHi > 100U);
    for (uint8_t i = 0U; i < out.count; i++) {
        const uint32_t xHi = static_cast<uint32_t>(out.xQ88[i] >> 8U);
        uint32_t pct = scale240 ? ((xHi * 100UL + 120UL) / 240UL) : xHi;
        if (pct > 100UL) pct = 100UL;
        out.pedalPct[i] = static_cast<uint8_t>(pct);
    }
}

bool tcmRebuildWorkCalibration(const uint8_t* baseCal64k, uint8_t* workCal64k,
                               const TcmCalHeaderInfo& info,
                               const TcmModParams& params,
                               const TcmPointOverrides* optOverrides,
                               TcmRebuildStats& outStats) {
    memset(&outStats, 0, sizeof(outStats));
    if (!baseCal64k || !workCal64k) return false;

    // 1. Always copy base_cal -> work_cal fresh (zero cumulative rounding drift)
    memcpy(workCal64k, baseCal64k, TCM_AW55_CAL_SIZE);

    if (!info.tablesRecognized || tcmParamsAreStock(params, baseCal64k, optOverrides)) {
        outStats.newCsum0 = recalcTcmCalChecksum(baseCal64k, workCal64k);
        return info.validMagic;
    }

    uint16_t effMaxRpm = params.maxRpmCap;
    if (effMaxRpm < 5800U) effMaxRpm = 5800U;
    if (params.wotShiftRpm > effMaxRpm) effMaxRpm = params.wotShiftRpm;
    if (effMaxRpm > TCM_AW55_HARD_RPM_CEIL) effMaxRpm = TCM_AW55_HARD_RPM_CEIL;

    // 2. Per-Gear Torque Limiters @ 0x1ACA (8 x u16 BE in 0.1 Nm):
    //    Edit [1..3] (1st/2nd low-gear caps) and [4..6] (3rd-5th caps); keep [0] and [7] untouched!
    {
        TcmModParams stk{};
        tcmInitStockParams(stk, baseCal64k);
        if (params.torqueCapLowNm != stk.torqueCapLowNm) {
            const uint16_t rawLo = static_cast<uint16_t>(clampInt(static_cast<int>(params.torqueCapLowNm), 250, 450) * 10);
            for (uint8_t idx = 1U; idx <= 3U; idx++) {
                tcmPutBe16(workCal64k + TCM_OFF_TORQUE_CAPS + static_cast<uint32_t>(idx) * 2UL, rawLo);
            }
        }
        if (params.torqueCapHighNm != stk.torqueCapHighNm) {
            const uint16_t rawHi = static_cast<uint16_t>(clampInt(static_cast<int>(params.torqueCapHighNm), 280, 450) * 10);
            for (uint8_t idx = 4U; idx <= 6U; idx++) {
                tcmPutBe16(workCal64k + TCM_OFF_TORQUE_CAPS + static_cast<uint32_t>(idx) * 2UL, rawHi);
            }
        }
    }

    // 3. Normal Drive Shift Schedules: 0x94C4 + Alt Normal 0x9DC4 (Cruise 0-50% + WOT 70-100%)
    const int16_t (*normOv)[TCM_CURVE_MAX_PTS]  = optOverrides ? optOverrides->normDelta  : nullptr;
    const int16_t (*sportOv)[TCM_CURVE_MAX_PTS] = optOverrides ? optOverrides->sportDelta : nullptr;
    const int16_t (*tccOv)[TCM_CURVE_MAX_PTS]   = optOverrides ? optOverrides->tccDelta   : nullptr;

    rebuildShiftFamily(baseCal64k, workCal64k, TCM_OFF_SHIFT_NORM_A,
                       50, params.cruiseShiftPct, params.wotShiftRpm,
                       effMaxRpm, info.gearRatioX1000, normOv, outStats);
    rebuildShiftFamily(baseCal64k, workCal64k, TCM_OFF_SHIFT_NORM_B,
                       50, params.cruiseShiftPct, params.wotShiftRpm,
                       effMaxRpm, info.gearRatioX1000, normOv, outStats);

    // 4. Sport / Dynamic Shift Schedules: sync all 4 families (0xA004, 0xA244, 0xA484, 0xA6C4)
    for (uint8_t s = 0U; s < 4U; s++) {
        rebuildShiftFamily(baseCal64k, workCal64k, kSportFamilyOffsets[s],
                           60, params.sportShiftPct, params.wotShiftRpm,
                           effMaxRpm, info.gearRatioX1000, sportOv, outStats);
    }

    // 5. Optional Auxiliary Shift Families (untouched unless bit enabled in auxShiftSyncMask)
    for (uint8_t a = 0U; a < TCM_AUX_SHIFT_COUNT; a++) {
        if ((params.auxShiftSyncMask & static_cast<uint8_t>(1U << a)) != 0U) {
            rebuildShiftFamily(baseCal64k, workCal64k, kAuxShiftOffsets[a],
                               50, params.cruiseShiftPct, params.wotShiftRpm,
                               effMaxRpm, info.gearRatioX1000, nullptr, outStats);
        }
    }

    // 6. Primary Normal TCC (0x6534, gears 3..5) + optional Sync Aux TCC (0x6804..0x81E4)
    rebuildTccFamily(baseCal64k, workCal64k, TCM_OFF_TCC_PRIMARY,
                     params.tccLockOffsetKph, tccOv, outStats);
    if (params.syncAuxTcc && params.tccLockOffsetKph != 0) {
        for (uint8_t t = 0U; t < TCM_AUX_TCC_COUNT; t++) {
            rebuildTccFamily(baseCal64k, workCal64k, kAuxTccOffsets[t],
                             params.tccLockOffsetKph, nullptr, outStats);
        }
    }

    // 7. Sentronic (+/-) Manual Minimum Upshift Floors @ 0xC606 & 0xC60E (Stock .. -25%)
    if (params.sentronicFloorPct != 0) {
        const int pct = clampInt(static_cast<int>(params.sentronicFloorPct), -25, 0);
        const float factor = 1.0f + static_cast<float>(pct) * 0.01f;
        const uint32_t bases[2] = { TCM_OFF_SENTRONIC_A, TCM_OFF_SENTRONIC_B };
        for (uint8_t b = 0U; b < 2U; b++) {
            uint16_t prevVal = 60U;
            for (uint8_t g = 0U; g < 4U; g++) {
                const uint32_t off = bases[b] + static_cast<uint32_t>(g) * 2UL;
                const uint16_t stk = tcmGetBe16(baseCal64k + off);
                if (stk >= TCM_AW55_SENTINEL_MIN) continue;
                int nv = static_cast<int>(lroundf(static_cast<float>(stk) * factor));
                const int minAllowed = (g == 0U) ? 80 : (static_cast<int>(prevVal) + 40);
                nv = clampInt(nv, minAllowed, static_cast<int>(stk));
                tcmPutBe16(workCal64k + off, static_cast<uint16_t>(nv));
                prevVal = static_cast<uint16_t>(nv);
            }
        }
    }

    // 8. Recompute SH7055 tail checksum @ 0xFFF4 and count modified payload bytes
    outStats.newCsum0 = recalcTcmCalChecksum(baseCal64k, workCal64k);
    const uint32_t csumOff = info.csum0Off ? info.csum0Off : TCM_OFF_CSUM0_DEFAULT;
    uint32_t diffCnt = 0UL;
    for (uint32_t i = 0UL; i < TCM_AW55_CAL_SIZE; i++) {
        if (i >= csumOff && i < (csumOff + 4UL)) continue;
        if (workCal64k[i] != baseCal64k[i]) diffCnt++;
    }
    outStats.modifiedBytes = diffCnt;
    return true;
}

bool tcmVerifyFamilySafetyClamps(const uint8_t* baseCal64k, const uint8_t* workCal64k,
                                 uint16_t maxRpmCap, const uint16_t ratiosX1000[5],
                                 bool checkEditedFamiliesOnly,
                                 char* failMsg, size_t failCap) {
    if (!baseCal64k || !workCal64k) {
        setErr(failMsg, failCap, "NULL CAL BUFFER");
        return false;
    }
    const uint16_t* ratios = ratiosX1000 ? ratiosX1000 : kDefaultGearRatiosX1000;
    const uint16_t effCeilRpm = (maxRpmCap > TCM_AW55_HARD_RPM_CEIL) ? TCM_AW55_HARD_RPM_CEIL
                              : ((maxRpmCap < 5800U) ? 5800U : maxRpmCap);

    // 1. Sentinel preservation check across ALL 12 shift families + 7 TCC families
    const uint32_t shiftFams[12] = {
        TCM_OFF_SHIFT_NORM_A, TCM_OFF_SHIFT_NORM_B,
        TCM_OFF_SHIFT_SPORT_0, TCM_OFF_SHIFT_SPORT_1, TCM_OFF_SHIFT_SPORT_2, TCM_OFF_SHIFT_SPORT_3,
        TCM_OFF_SHIFT_AUX_0, TCM_OFF_SHIFT_AUX_1, TCM_OFF_SHIFT_AUX_WINTER,
        TCM_OFF_SHIFT_AUX_GRADE, TCM_OFF_SHIFT_AUX_4, TCM_OFF_SHIFT_AUX_5
    };
    for (uint8_t f = 0U; f < 12U; f++) {
        const uint32_t fOff = shiftFams[f];
        const bool edited = (memcmp(baseCal64k + fOff, workCal64k + fOff, TCM_SHIFT_FAM_BYTES) != 0);
        if (checkEditedFamiliesOnly && !edited) continue;

        TcmDecodedCurve up[4]{};
        TcmDecodedCurve dn[4]{};
        for (uint8_t g = 0U; g < 4U; g++) {
            tcmDecodeCurve(workCal64k, baseCal64k, fOff + static_cast<uint32_t>(g) * TCM_CURVE_BYTES, up[g]);
            tcmDecodeCurve(workCal64k, baseCal64k, fOff + static_cast<uint32_t>(7U - g) * TCM_CURVE_BYTES, dn[g]);
        }

        for (uint8_t g = 0U; g < 4U; g++) {
            const uint16_t ceilNout = tcmEngineRpmToNout(effCeilRpm, static_cast<uint8_t>(g + 1U), ratios);
            uint16_t prevUp = 0U;
            bool havePrevUp = false;
            for (uint8_t pt = 0U; pt < up[g].count; pt++) {
                const uint32_t pOff = fOff + static_cast<uint32_t>(g) * TCM_CURVE_BYTES + static_cast<uint32_t>(pt) * 4UL;
                if (tcmGetBe16(workCal64k + pOff) != tcmGetBe16(baseCal64k + pOff)) {
                    setErr(failMsg, failCap, "X_Q8_8 BREAKPOINT MUTATED");
                    return false;
                }
                if (up[g].isSentinel[pt]) {
                    if (up[g].yNout[pt] != tcmGetBe16(baseCal64k + pOff + 2UL)) {
                        setErr(failMsg, failCap, "SENTINEL >=5200 MUTATED");
                        return false;
                    }
                    continue;
                }
                if (havePrevUp && up[g].yNout[pt] < prevUp) {
                    setErr(failMsg, failCap, "UPSHIFT MONOTONICITY VIOLATION");
                    return false;
                }
                if (g > 0U && pt < up[g - 1U].count && !up[g - 1U].isSentinel[pt]) {
                    if (up[g].yNout[pt] < static_cast<uint16_t>(up[g - 1U].yNout[pt] + TCM_AW55_MIN_GEAR_SEP)) {
                        setErr(failMsg, failCap, "GEAR ORDERING (<3 KPH) VIOLATION");
                        return false;
                    }
                }
                if (up[g].yNout[pt] > ceilNout) {
                    setErr(failMsg, failCap, "REDLINE CEILING VIOLATION");
                    return false;
                }
                prevUp = up[g].yNout[pt];
                havePrevUp = true;
            }

            uint16_t prevDn = 0U;
            bool havePrevDn = false;
            for (uint8_t pt = 0U; pt < dn[g].count; pt++) {
                const uint32_t pOff = fOff + static_cast<uint32_t>(7U - g) * TCM_CURVE_BYTES + static_cast<uint32_t>(pt) * 4UL;
                if (dn[g].isSentinel[pt]) {
                    if (dn[g].yNout[pt] != tcmGetBe16(baseCal64k + pOff + 2UL)) {
                        setErr(failMsg, failCap, "DOWNSHIFT SENTINEL MUTATED");
                        return false;
                    }
                    continue;
                }
                if (havePrevDn && dn[g].yNout[pt] < prevDn) {
                    setErr(failMsg, failCap, "DOWNSHIFT MONOTONICITY VIOLATION");
                    return false;
                }
                if (pt < up[g].count && !up[g].isSentinel[pt]) {
                    if (static_cast<int>(dn[g].yNout[pt]) > (static_cast<int>(up[g].yNout[pt]) - static_cast<int>(TCM_AW55_MIN_SHIFT_HYST))) {
                        setErr(failMsg, failCap, "SHIFT HYSTERESIS (<3 KPH) VIOLATION");
                        return false;
                    }
                }
                prevDn = dn[g].yNout[pt];
                havePrevDn = true;
            }
        }
    }

    const uint32_t tccFams[7] = {
        TCM_OFF_TCC_PRIMARY,
        TCM_OFF_TCC_AUX_0, TCM_OFF_TCC_AUX_1, TCM_OFF_TCC_AUX_2,
        TCM_OFF_TCC_AUX_3, TCM_OFF_TCC_AUX_4, TCM_OFF_TCC_AUX_5
    };
    for (uint8_t f = 0U; f < 7U; f++) {
        const uint32_t fOff = tccFams[f];
        const bool edited = (memcmp(baseCal64k + fOff, workCal64k + fOff, TCM_TCC_FAM_BYTES) != 0);
        // Always check sentinel preservation on all 10 TCC curves even if unedited
        for (uint8_t c = 0U; c < 10U; c++) {
            TcmDecodedCurve dc{};
            tcmDecodeCurve(workCal64k, baseCal64k, fOff + static_cast<uint32_t>(c) * TCM_CURVE_BYTES, dc);
            for (uint8_t pt = 0U; pt < dc.count; pt++) {
                if (dc.isSentinel[pt]) {
                    const uint32_t pOff = fOff + static_cast<uint32_t>(c) * TCM_CURVE_BYTES + static_cast<uint32_t>(pt) * 4UL + 2UL;
                    if (dc.yNout[pt] != tcmGetBe16(baseCal64k + pOff)) {
                        setErr(failMsg, failCap, "TCC SENTINEL >=5200 MUTATED");
                        return false;
                    }
                }
            }
        }
        if (checkEditedFamiliesOnly && !edited) continue;

        for (uint8_t gi = 0U; gi < 3U; gi++) {
            TcmDecodedCurve lk{}, un{};
            tcmDecodeCurve(workCal64k, baseCal64k, fOff + static_cast<uint32_t>(2U + gi) * TCM_CURVE_BYTES, lk);
            tcmDecodeCurve(workCal64k, baseCal64k, fOff + static_cast<uint32_t>(7U + gi) * TCM_CURVE_BYTES, un);

            uint16_t prevLk = 0U;
            bool haveLk = false;
            for (uint8_t pt = 0U; pt < lk.count; pt++) {
                if (lk.isSentinel[pt]) continue;
                if (haveLk && lk.yNout[pt] < prevLk) {
                    setErr(failMsg, failCap, "TCC LOCK MONOTONICITY VIOLATION");
                    return false;
                }
                prevLk = lk.yNout[pt];
                haveLk = true;
            }

            uint16_t prevUn = 0U;
            bool haveUn = false;
            for (uint8_t pt = 0U; pt < un.count; pt++) {
                if (un.isSentinel[pt]) continue;
                if (haveUn && un.yNout[pt] < prevUn) {
                    setErr(failMsg, failCap, "TCC UNLOCK MONOTONICITY VIOLATION");
                    return false;
                }
                if (pt < lk.count && !lk.isSentinel[pt]) {
                    if (static_cast<int>(un.yNout[pt]) > (static_cast<int>(lk.yNout[pt]) - static_cast<int>(TCM_AW55_MIN_TCC_HYST))) {
                        setErr(failMsg, failCap, "TCC HYSTERESIS (<2 KPH) VIOLATION");
                        return false;
                    }
                }
                prevUn = un.yNout[pt];
                haveUn = true;
            }
        }
    }

    setErr(failMsg, failCap, "ALL SAFETY CLAMPS VERIFIED");
    return true;
}
