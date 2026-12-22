#include "acc_auto_mgr.h"
#include "../shared_protocol.h"
#include <Preferences.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

namespace {

constexpr uint32_t ACC_AUTO_NVS_MAGIC_V1   = 0x41433031UL; // 'AC01' legacy
constexpr uint32_t ACC_AUTO_NVS_MAGIC_V2   = 0x41433032UL; // 'AC02' legacy (pre-seat-heat)
constexpr uint32_t ACC_AUTO_NVS_MAGIC      = 0x41433033UL; // 'AC03' raw half-degree C + ROM-verified seat heat

struct __attribute__((packed)) AccAutoConfigLegacyV2 {
    uint32_t magic;
    uint8_t  masterEnable;
    uint8_t  zoneSyncBoth;
    uint8_t  driverTemp;
    uint8_t  passengerTemp;
    uint8_t  startFan;
    uint8_t  startAirflow;
    uint8_t  acMode;
    uint8_t  recircMode;
    uint8_t  warmupEnable;
    uint8_t  warmupHalfC;
    uint8_t  warmupFan;
    uint8_t  warmupAirflow;
    uint8_t  coldDefrostAssist;
    uint8_t  crc8;
};
constexpr uint32_t ACC_ARM_ZERO_RPM_MS     = 3000UL;       // RPM == 0 continuous >= 3000 ms to arm / reset latches
constexpr uint16_t ACC_START_RPM_THRESH    = 900U;         // RPM > 900 threshold
constexpr uint32_t ACC_START_RPM_HOLD_MS   = 500UL;        // RPM > 900 continuous >= 500 ms
constexpr uint32_t ACC_BOOT_SETTLE_MS      = 2000UL;       // 2.0 s ACC boot-settle delay
constexpr uint32_t ACC_STEP_PACE_MS        = 110UL;        // >= 100 ms clean normal-mode I-Bus step pacing
constexpr uint32_t ACC_NODE_ONLINE_MAX_MS  = 5500UL;       // ACC 0x575/0x400/0x545 freshness window
constexpr int      ACC_FREEZE_DEFROST_C    = 3;            // <= 3°C (<= 38°F) cold ambient defrost assist
constexpr int      ACC_FREEZE_DEFROST_F    = 38;           // <= 38°F cold ambient defrost assist

portMUX_TYPE          s_accMux = portMUX_INITIALIZER_UNLOCKED;
AccAutoConfig         s_accCfg{};
bool                  s_accInited = false;
AccLiveStatusSnapshot s_accLive{};
AccNormalIbusTxFn     s_txFn = nullptr;

// Core 0 state machine variables
uint32_t s_rpmZeroSinceMs   = 0U;
uint32_t s_rpmHighSinceMs   = 0U;
uint32_t s_settleStartMs    = 0U;
uint32_t s_lastStepTxMs     = 0U;
uint8_t  s_stepQueueIdx     = 0U;
uint8_t  s_stepQueueTotal   = 0U;
bool     s_armed            = false;
bool     s_testApplyReq     = false;
bool     s_applyingWarmup   = false;
bool     s_applyingHotMerge = false;
uint8_t  s_mirror310[8]     = { 0x20U, 0x20U, 0x00U, 0x42U, 0x40U, 0x00U, 0x00U, 0x00U };

int cToFInt(int c) {
    return (c * 9 + (c >= 0 ? 2 : -2)) / 5 + 32;
}

// OEM Saab 9-3 ACC (12758248CA) half-degree Celsius (30..54 => 15.0°C..27.0°C) <-> Fahrenheit (60°F..82°F)
// monotonic display table. Every integer 60..82°F is reachable; 20.0°C=68°F, 22.0°C=72°F, 15.5°C=60°F, 27.0°C=82°F.
static const uint8_t kAccHalfCToF[25] = {
    60U, // 30: 15.0°C (OEM min numeric °F = 60°F)
    60U, // 31: 15.5°C
    61U, // 32: 16.0°C
    62U, // 33: 16.5°C
    63U, // 34: 17.0°C
    64U, // 35: 17.5°C
    64U, // 36: 18.0°C
    65U, // 37: 18.5°C
    66U, // 38: 19.0°C
    67U, // 39: 19.5°C
    68U, // 40: 20.0°C
    69U, // 41: 20.5°C
    70U, // 42: 21.0°C
    71U, // 43: 21.5°C
    72U, // 44: 22.0°C (OEM 72°F / 22°C default)
    73U, // 45: 22.5°C
    74U, // 46: 23.0°C
    75U, // 47: 23.5°C
    76U, // 48: 24.0°C
    77U, // 49: 24.5°C
    78U, // 50: 25.0°C
    79U, // 51: 25.5°C
    80U, // 52: 26.0°C
    81U, // 53: 26.5°C
    82U  // 54: 27.0°C (OEM max numeric °F = 82°F)
};

// Canonical half-degree C step for each integer Fahrenheit setpoint 60°F..82°F (index = tempF - 60)
static const uint8_t kAccFToHalfC[23] = {
    31U, // 60°F -> 15.5°C
    32U, // 61°F -> 16.0°C
    33U, // 62°F -> 16.5°C
    34U, // 63°F -> 17.0°C
    36U, // 64°F -> 18.0°C
    37U, // 65°F -> 18.5°C
    38U, // 66°F -> 19.0°C
    39U, // 67°F -> 19.5°C
    40U, // 68°F -> 20.0°C
    41U, // 69°F -> 20.5°C
    42U, // 70°F -> 21.0°C
    43U, // 71°F -> 21.5°C
    44U, // 72°F -> 22.0°C
    45U, // 73°F -> 22.5°C
    46U, // 74°F -> 23.0°C
    47U, // 75°F -> 23.5°C
    48U, // 76°F -> 24.0°C
    49U, // 77°F -> 24.5°C
    50U, // 78°F -> 25.0°C
    51U, // 79°F -> 25.5°C
    52U, // 80°F -> 26.0°C
    53U, // 81°F -> 26.5°C
    54U  // 82°F -> 27.0°C
};

uint8_t sanitizeCabinRawTemp(uint8_t v) {
    if (v == ACC_TEMP_KEEP || v == ACC_TEMP_LO || v == ACC_TEMP_HI) return v;
    if (v >= ACC_TEMP_MIN_HALFC && v <= ACC_TEMP_MAX_HALFC) return v;
    // Migrate legacy V1 enum (2..13 = 60F..82F in 2F steps, 14 = HI) if encountered
    if (v >= 2U && v <= 13U) {
        const int tf = constrain(60 + static_cast<int>(v - 2U) * 2, 60, 82);
        return kAccFToHalfC[tf - 60];
    }
    if (v == 14U) return ACC_TEMP_HI;
    return ACC_TEMP_KEEP;
}

uint8_t fahrenheitToWarmupHalfC(int tf) {
    const int clampedF = constrain(tf, 120, 190);
    const int halfC    = static_cast<int>(lroundf((static_cast<float>(clampedF) - 32.0f) * (10.0f / 9.0f)));
    return static_cast<uint8_t>(constrain(halfC, static_cast<int>(ACC_WARMUP_MIN_HALFC), static_cast<int>(ACC_WARMUP_MAX_HALFC)));
}

// Maps raw ACC cabin temperature (0=KEEP, 1=LO, 30..54=15.0..27.0°C, 55=HI)
// to 0x310 Byte 6 [7:4] / Byte 7 [7:4] nibble (1..15)
uint8_t encodeTempNibble(uint8_t rawTemp) {
    if (rawTemp == ACC_TEMP_LO) return 0x01U;
    if (rawTemp == ACC_TEMP_HI) return 0x0FU;
    if (rawTemp >= ACC_TEMP_MIN_HALFC && rawTemp <= ACC_TEMP_MAX_HALFC) {
        // Map 30..54 (25 half-degree steps across 15.0..27.0°C) cleanly onto nibbles 2..14 (13 numeric nibbles, 1°C per nibble)
        const int nib = 2 + static_cast<int>((rawTemp - ACC_TEMP_MIN_HALFC + 1U) / 2U);
        return static_cast<uint8_t>(constrain(nib, 2, 14));
    }
    return 0x00U;
}

// Maps AccFanSetting (1..11) to 0x310 Byte 3 [4:2] (0 = AUTO, 1..7 = manual stepped blower target)
uint8_t encodeFan3Bit(uint8_t fanSetting) {
    if (fanSetting <= ACC_FAN_AUTO) return 0U; // AUTO
    const int pct = static_cast<int>(fanSetting - 1U) * 10; // 10..100
    const int scaled = (pct * 7 + 50) / 100;
    return static_cast<uint8_t>(constrain(scaled, 1, 7));
}

// Maps AccAirflowSetting to 0x310 Byte 3 [1:0] + Byte 4 [4:2] distribution encoding
void applyAirflowBits(uint8_t airSetting, uint8_t& b3, uint8_t& b4) {
    if (airSetting == ACC_AIR_KEEP) return;
    uint8_t dist2 = 0x02U; // AUTO factory default
    uint8_t sub3  = 0x00U;
    switch (airSetting) {
        case ACC_AIR_AUTO:       dist2 = 0x02U; sub3 = 0x00U; break;
        case ACC_AIR_DEFROST:    dist2 = 0x03U; sub3 = 0x01U; break;
        case ACC_AIR_DEF_FLOOR:  dist2 = 0x03U; sub3 = 0x02U; break;
        case ACC_AIR_FLOOR:      dist2 = 0x01U; sub3 = 0x03U; break;
        case ACC_AIR_VENT:       dist2 = 0x00U; sub3 = 0x04U; break;
        case ACC_AIR_VENT_FLOOR: dist2 = 0x01U; sub3 = 0x05U; break;
        default: break;
    }
    b3 = static_cast<uint8_t>((b3 & ~0x03U) | (dist2 & 0x03U));
    b4 = static_cast<uint8_t>((b4 & ~0x1CU) | ((sub3 & 0x07U) << 2));
}

} // namespace

const char* accTempSettingLabel(uint8_t rawHalfC, bool useFahrenheit, char* buf, size_t cap, bool utf8Degree) {
    if (!buf || cap == 0U) return "";
    const char* deg = utf8Degree ? "\xC2\xB0" : "";
    const uint8_t v = sanitizeCabinRawTemp(rawHalfC);
    if (v == ACC_TEMP_KEEP) {
        snprintf(buf, cap, "KEEP");
    } else if (v == ACC_TEMP_LO) {
        snprintf(buf, cap, "LO");
    } else if (v == ACC_TEMP_HI) {
        snprintf(buf, cap, "HI");
    } else if (v >= ACC_TEMP_MIN_HALFC && v <= ACC_TEMP_MAX_HALFC) {
        if (useFahrenheit) {
            const int tf = static_cast<int>(kAccHalfCToF[v - ACC_TEMP_MIN_HALFC]);
            snprintf(buf, cap, utf8Degree ? "%d%sF" : "%d F", tf, deg);
        } else {
            const int wholeC = static_cast<int>(v / 2U);
            const int frac5  = (v & 1U) ? 5 : 0;
            snprintf(buf, cap, utf8Degree ? "%d.%d%sC" : "%d.%d C", wholeC, frac5, deg);
        }
    } else {
        snprintf(buf, cap, "KEEP");
    }
    return buf;
}

int accWarmupDisplayValue(uint8_t warmupHalfC, bool useFahrenheit) {
    const int hc = constrain(static_cast<int>(warmupHalfC),
                             static_cast<int>(ACC_WARMUP_MIN_HALFC),
                             static_cast<int>(ACC_WARMUP_MAX_HALFC));
    if (useFahrenheit) {
        const int tf = static_cast<int>(lroundf(static_cast<float>(hc) * 0.9f + 32.0f));
        return constrain(tf, 120, 190);
    }
    const int tc = (hc + 1) / 2;
    return constrain(tc, 49, 88);
}

const char* accWarmupTempLabel(uint8_t warmupHalfC, bool useFahrenheit, char* buf, size_t cap, bool utf8Degree) {
    if (!buf || cap == 0U) return "";
    const int val = accWarmupDisplayValue(warmupHalfC, useFahrenheit);
    if (utf8Degree) {
        snprintf(buf, cap, "%d\xC2\xB0%c", val, useFahrenheit ? 'F' : 'C');
    } else {
        snprintf(buf, cap, "%d %c", val, useFahrenheit ? 'F' : 'C');
    }
    return buf;
}

const char* accColdDefrostLabel(uint8_t enabled, bool useFahrenheit, char* buf, size_t cap, bool utf8Degree) {
    if (!buf || cap == 0U) return "";
    if (enabled == 0U) {
        snprintf(buf, cap, "OFF");
    } else if (utf8Degree) {
        snprintf(buf, cap, useFahrenheit ? "<= 38\xC2\xB0" "F" : "<= 3\xC2\xB0" "C");
    } else {
        snprintf(buf, cap, useFahrenheit ? "<= 38F" : "<= 3C");
    }
    return buf;
}

const char* accSeatHeatLabel(uint8_t mode, bool isPassenger, bool useFahrenheit, char* buf, size_t cap, bool utf8Degree) {
    if (!buf || cap == 0U) return "";
    switch (mode % ACC_SEAT_HEAT_COUNT) {
        case ACC_SEAT_HEAT_KEEP:
            snprintf(buf, cap, "KEEP");
            break;
        case ACC_SEAT_HEAT_OFF:
            snprintf(buf, cap, "OFF");
            break;
        case ACC_SEAT_HEAT_AUTO:
            snprintf(buf, cap, isPassenger ? "SRS AUTO" : "OEM AUTO");
            break;
        case ACC_SEAT_HEAT_COLD_AUTO:
        default:
            if (isPassenger) {
                if (utf8Degree) {
                    snprintf(buf, cap, useFahrenheit ? "<=38\xC2\xB0" "F SRS" : "<=3\xC2\xB0" "C SRS");
                } else {
                    snprintf(buf, cap, useFahrenheit ? "<=38F SRS" : "<=3C SRS");
                }
            } else {
                if (utf8Degree) {
                    snprintf(buf, cap, useFahrenheit ? "<= 38\xC2\xB0" "F" : "<= 3\xC2\xB0" "C");
                } else {
                    snprintf(buf, cap, useFahrenheit ? "<= 38F" : "<= 3C");
                }
            }
            break;
    }
    return buf;
}

uint8_t accStepCabinTemp(uint8_t curRawHalfC, int dir, bool useFahrenheit) {
    const uint8_t cur = sanitizeCabinRawTemp(curRawHalfC);
    const int step    = (dir >= 0) ? +1 : -1;

    if (useFahrenheit) {
        // Discrete states in °F: 0=KEEP, 1=LO, 2..24 => 60°F..82°F (23 steps), 25=HI
        int idx = 0;
        if (cur == ACC_TEMP_KEEP) {
            idx = 0;
        } else if (cur == ACC_TEMP_LO) {
            idx = 1;
        } else if (cur == ACC_TEMP_HI) {
            idx = 25;
        } else {
            const int tf = static_cast<int>(kAccHalfCToF[cur - ACC_TEMP_MIN_HALFC]);
            idx = 2 + constrain(tf - 60, 0, 22);
        }
        idx = (idx + step + 26) % 26;
        if (idx == 0)  return ACC_TEMP_KEEP;
        if (idx == 1)  return ACC_TEMP_LO;
        if (idx == 25) return ACC_TEMP_HI;
        return kAccFToHalfC[idx - 2];
    }

    // Discrete states in °C: 0=KEEP, 1=LO, 2..26 => 15.0°C..27.0°C in exact 0.5°C steps, 27=HI
    int idx = 0;
    if (cur == ACC_TEMP_KEEP) {
        idx = 0;
    } else if (cur == ACC_TEMP_LO) {
        idx = 1;
    } else if (cur == ACC_TEMP_HI) {
        idx = 27;
    } else {
        idx = 2 + static_cast<int>(cur - ACC_TEMP_MIN_HALFC);
    }
    idx = (idx + step + 28) % 28;
    if (idx == 0)  return ACC_TEMP_KEEP;
    if (idx == 1)  return ACC_TEMP_LO;
    if (idx == 27) return ACC_TEMP_HI;
    return static_cast<uint8_t>(ACC_TEMP_MIN_HALFC + static_cast<uint8_t>(idx - 2));
}

uint8_t accStepWarmupTemp(uint8_t curWarmupHalfC, int dir, bool useFahrenheit) {
    const int step = (dir >= 0) ? +1 : -1;
    if (useFahrenheit) {
        // 120°F .. 190°F (default 160°F) in 5°F steps
        int curF = accWarmupDisplayValue(curWarmupHalfC, true);
        int snappedF = ((curF + 2) / 5) * 5;
        int nextF = constrain(snappedF + step * 5, 120, 190);
        return fahrenheitToWarmupHalfC(nextF);
    }
    // 49°C .. 88°C (default 71°C) in 1°C steps
    int curC  = accWarmupDisplayValue(curWarmupHalfC, false);
    int nextC = constrain(curC + step, 49, 88);
    return static_cast<uint8_t>(constrain(nextC * 2,
                                          static_cast<int>(ACC_WARMUP_MIN_HALFC),
                                          static_cast<int>(ACC_WARMUP_MAX_HALFC)));
}

const char* accFanSettingLabel(uint8_t v) {
    static const char* const kFan[ACC_FAN_COUNT] = {
        "KEEP", "AUTO", "10%", "20%", "30%", "40%", "50%", "60%", "70%", "80%", "90%", "100%"
    };
    return kFan[v % ACC_FAN_COUNT];
}

const char* accAirflowSettingLabel(uint8_t v) {
    static const char* const kAir[ACC_AIR_COUNT] = {
        "KEEP", "AUTO", "DEFROST", "DEF+FLOOR", "FLOOR", "VENT", "VENT+FLOOR"
    };
    return kAir[v % ACC_AIR_COUNT];
}

const char* accAcModeSettingLabel(uint8_t v) {
    static const char* const kAc[ACC_AC_COUNT] = {
        "KEEP", "AUTO / ON", "ECO OFF"
    };
    return kAc[v % ACC_AC_COUNT];
}

const char* accRecircSettingLabel(uint8_t v) {
    static const char* const kRec[ACC_REC_COUNT] = {
        "KEEP", "AUTO", "FRESH", "RECIRC"
    };
    return kRec[v % ACC_REC_COUNT];
}

const char* accRunStateBadgeText(const AccLiveStatusSnapshot& snap) {
    if (snap.runState == ACC_RUN_DISABLED) return "OFF";
    if (snap.busBlocked)                   return "BUS BUSY";
    switch (snap.runState) {
        case ACC_RUN_WAIT_ZERO:   return "WAIT 0 RPM";
        case ACC_RUN_ARMED:       return "ARMED";
        case ACC_RUN_SETTLE_WAIT: return "SETTLE 2S";
        case ACC_RUN_APPLY_STG1:  return "STAGE 1 TX";
        case ACC_RUN_STAGE1_DONE: return "STAGE 1";
        case ACC_RUN_APPLY_STG2:  return "WARMUP TX";
        case ACC_RUN_WARMUP_DONE: return "WARMUP DONE";
        case ACC_RUN_TEST_APPLY:  return "TEST TX";
        default:                  return "STANDBY";
    }
}

void accAutoSetDefaults(AccAutoConfig& cfg) {
    memset(&cfg, 0, sizeof(cfg));
    cfg.magic             = ACC_AUTO_NVS_MAGIC;
    cfg.masterEnable      = 0U;                  // Safe OFF default until enabled by user
    cfg.zoneSyncBoth      = 1U;                  // SYNC BOTH
    cfg.driverTemp        = ACC_TEMP_DEF_HALFC;  // 44 => 22.0°C / 72°F
    cfg.passengerTemp     = ACC_TEMP_DEF_HALFC;  // 44 => 22.0°C / 72°F
    cfg.startFan          = ACC_FAN_20;          // 20% anti-cold-blast winter start preset
    cfg.startAirflow      = ACC_AIR_DEF_FLOOR;
    cfg.acMode            = ACC_AC_KEEP;
    cfg.recircMode        = ACC_REC_KEEP;
    cfg.warmupEnable      = 1U;                  // Coolant Warmup Stage 2 ON when Master enabled
    cfg.warmupHalfC       = ACC_WARMUP_DEF_HALFC;// 142 => 71.0°C / 160°F
    cfg.warmupFan         = ACC_FAN_80;          // Default 80% fan
    cfg.warmupAirflow     = ACC_AIR_AUTO;        // Handoff to AUTO distribution once warm
    cfg.coldDefrostAssist = 0U;
    cfg.driverSeatHeat    = ACC_SEAT_HEAT_KEEP;  // Default KEEP (untouched)
    cfg.passengerSeatHeat = ACC_SEAT_HEAT_KEEP;
    cfg.crc8 = icm_crc8_j1850(reinterpret_cast<const uint8_t*>(&cfg), sizeof(cfg) - 1U);
}

void accAutoSanitize(AccAutoConfig& cfg) {
    cfg.magic             = ACC_AUTO_NVS_MAGIC;
    cfg.masterEnable      = (cfg.masterEnable != 0U) ? 1U : 0U;
    cfg.zoneSyncBoth      = (cfg.zoneSyncBoth != 0U) ? 1U : 0U;
    cfg.driverTemp        = sanitizeCabinRawTemp(cfg.driverTemp);
    cfg.passengerTemp     = sanitizeCabinRawTemp(cfg.passengerTemp);
    if (cfg.startFan >= ACC_FAN_COUNT)                  cfg.startFan = ACC_FAN_KEEP;
    if (cfg.startAirflow >= ACC_AIR_COUNT)              cfg.startAirflow = ACC_AIR_KEEP;
    if (cfg.acMode >= ACC_AC_COUNT)                     cfg.acMode = ACC_AC_KEEP;
    if (cfg.recircMode >= ACC_REC_COUNT)                cfg.recircMode = ACC_REC_KEEP;
    cfg.warmupEnable      = (cfg.warmupEnable != 0U) ? 1U : 0U;
    cfg.warmupHalfC       = static_cast<uint8_t>(constrain(static_cast<int>(cfg.warmupHalfC),
                                                           static_cast<int>(ACC_WARMUP_MIN_HALFC),
                                                           static_cast<int>(ACC_WARMUP_MAX_HALFC)));
    if (cfg.warmupFan >= ACC_FAN_COUNT)                 cfg.warmupFan = ACC_FAN_80;
    if (cfg.warmupAirflow >= ACC_AIR_COUNT)             cfg.warmupAirflow = ACC_AIR_AUTO;
    cfg.coldDefrostAssist = (cfg.coldDefrostAssist != 0U) ? 1U : 0U;
    if (cfg.driverSeatHeat >= ACC_SEAT_HEAT_COUNT)      cfg.driverSeatHeat = ACC_SEAT_HEAT_KEEP;
    if (cfg.passengerSeatHeat >= ACC_SEAT_HEAT_COUNT)   cfg.passengerSeatHeat = cfg.driverSeatHeat;
    // 12758248CA links 0x310 B4b6 across Driver + SRS-0x070-occupied Passenger; keep stored pair coherent.
    cfg.passengerSeatHeat = cfg.driverSeatHeat;
    cfg.crc8 = icm_crc8_j1850(reinterpret_cast<const uint8_t*>(&cfg), sizeof(cfg) - 1U);
}

void accAutoSaveNvs(const AccAutoConfig& cfg) {
    AccAutoConfig clean = cfg;
    accAutoSanitize(clean);
    Preferences p;
    if (p.begin("icm2_acc", false)) {
        p.putBytes("ac_v1", &clean, sizeof(clean));
        p.end();
    }
}

void accAutoLoadNvs() {
    AccAutoConfig loaded{};
    accAutoSetDefaults(loaded);
    bool migrated = false;
    Preferences p;
    if (p.begin("icm2_acc", true)) {
        uint8_t raw[32]{};
        const size_t n = p.getBytes("ac_v1", raw, sizeof(raw));
        p.end();
        if (n == sizeof(AccAutoConfig)) {
            AccAutoConfig tmp{};
            memcpy(&tmp, raw, sizeof(tmp));
            const uint8_t crc = icm_crc8_j1850(reinterpret_cast<const uint8_t*>(&tmp), sizeof(tmp) - 1U);
            if (crc == tmp.crc8 && tmp.magic == ACC_AUTO_NVS_MAGIC) {
                loaded = tmp;
                accAutoSanitize(loaded);
            }
        } else if (n == sizeof(AccAutoConfigLegacyV2) || n == 16U) {
            // Lossless migration from 'AC02' (18B packed struct, or any 16B legacy image) and 'AC01'
            AccAutoConfigLegacyV2 v2{};
            memcpy(&v2, raw, min(n, sizeof(v2)));
            const uint8_t crc = icm_crc8_j1850(raw, n - 1U);
            const uint8_t storedCrc = raw[n - 1U];
            if (crc == storedCrc && (v2.magic == ACC_AUTO_NVS_MAGIC_V2 || v2.magic == ACC_AUTO_NVS_MAGIC_V1)) {
                loaded.masterEnable      = v2.masterEnable;
                loaded.zoneSyncBoth      = v2.zoneSyncBoth;
                loaded.driverTemp        = (v2.magic == ACC_AUTO_NVS_MAGIC_V1)
                                               ? sanitizeCabinRawTemp(v2.driverTemp)
                                               : v2.driverTemp;
                loaded.passengerTemp     = (v2.magic == ACC_AUTO_NVS_MAGIC_V1)
                                               ? sanitizeCabinRawTemp(v2.passengerTemp)
                                               : v2.passengerTemp;
                loaded.startFan          = v2.startFan;
                loaded.startAirflow      = v2.startAirflow;
                loaded.acMode            = v2.acMode;
                loaded.recircMode        = v2.recircMode;
                loaded.warmupEnable      = v2.warmupEnable;
                loaded.warmupHalfC       = (v2.magic == ACC_AUTO_NVS_MAGIC_V1)
                                               ? fahrenheitToWarmupHalfC(static_cast<int>(v2.warmupHalfC))
                                               : v2.warmupHalfC;
                loaded.warmupFan         = v2.warmupFan;
                loaded.warmupAirflow     = v2.warmupAirflow;
                loaded.coldDefrostAssist = (n >= sizeof(AccAutoConfigLegacyV2)) ? v2.coldDefrostAssist : 0U;
                loaded.driverSeatHeat    = ACC_SEAT_HEAT_KEEP;
                loaded.passengerSeatHeat = ACC_SEAT_HEAT_KEEP;
                accAutoSanitize(loaded);
                migrated = true;
            }
        }
    }
    portENTER_CRITICAL(&s_accMux);
    s_accCfg    = loaded;
    s_accInited = true;
    portEXIT_CRITICAL(&s_accMux);
    if (migrated) {
        accAutoSaveNvs(loaded);
    }
}

void accAutoGetConfig(AccAutoConfig& out) {
    portENTER_CRITICAL(&s_accMux);
    if (!s_accInited) {
        accAutoSetDefaults(s_accCfg);
        s_accInited = true;
    }
    out = s_accCfg;
    portEXIT_CRITICAL(&s_accMux);
}

void accAutoSetConfig(const AccAutoConfig& cfg, bool saveToNvs) {
    AccAutoConfig clean = cfg;
    accAutoSanitize(clean);
    portENTER_CRITICAL(&s_accMux);
    s_accCfg    = clean;
    s_accInited = true;
    portEXIT_CRITICAL(&s_accMux);
    if (saveToNvs) {
        accAutoSaveNvs(clean);
    }
}

void accAutoGetLiveStatus(AccLiveStatusSnapshot& out) {
    portENTER_CRITICAL(&s_accMux);
    out = s_accLive;
    portEXIT_CRITICAL(&s_accMux);
}

void accAutoInit(AccNormalIbusTxFn txFn) {
    s_txFn = txFn;
    accAutoLoadNvs();
    portENTER_CRITICAL(&s_accMux);
    s_accLive = AccLiveStatusSnapshot{};
    portEXIT_CRITICAL(&s_accMux);
}

void accAutoOnCanFrame(uint8_t busId, uint16_t canId, uint8_t dlc, const uint8_t* data, uint32_t nowMs) {
    if (busId != ICM_BUS_IBUS || !data) return;

    if (canId == 0x310U && dlc >= 7U) {
        // Closed-loop mirror of current normal-mode 0x310 vehicle image so KEEP fields never clobber user state
        memcpy(s_mirror310, data, min<uint8_t>(dlc, 8U));
        return;
    }

    if (canId == 0x400U && dlc >= 1U) {
        portENTER_CRITICAL(&s_accMux);
        s_accLive.accOnline       = true;
        s_accLive.lastAccRxMs     = nowMs;
        s_accLive.acCompressorReq = (data[0] & 0x02U) != 0U;
        s_accLive.coolingFanReq   = (data[0] & 0x04U) != 0U;
        portEXIT_CRITICAL(&s_accMux);
    } else if (canId == 0x575U && dlc >= 1U) {
        portENTER_CRITICAL(&s_accMux);
        s_accLive.accOnline   = true;
        s_accLive.lastAccRxMs = nowMs;
        s_accLive.accMode575  = data[0];
        portEXIT_CRITICAL(&s_accMux);
    } else if (canId == 0x545U && dlc >= 1U) {
        portENTER_CRITICAL(&s_accMux);
        s_accLive.accOnline   = true;
        s_accLive.lastAccRxMs = nowMs;
        memset(s_accLive.raw545, 0, sizeof(s_accLive.raw545));
        memcpy(s_accLive.raw545, data, min<uint8_t>(dlc, 8U));
        portEXIT_CRITICAL(&s_accMux);
    }
}

void accAutoRequestTestApply() {
    portENTER_CRITICAL(&s_accMux);
    s_testApplyReq = true;
    portEXIT_CRITICAL(&s_accMux);
}

namespace {

// Executes one normal-mode 0x310 I-Bus climate/panel step (strictly ZERO 0x245 $AE / $3E diagnostic frames!)
bool emitAccStep(uint8_t stepIdx, const AccAutoConfig& cfg, const VehicleStateSnapshot& st,
                 bool isWarmupOnly, bool isHotRestartMerge, bool freezeDefrostNow, bool ambColdNow) {
    if (!s_txFn) return false;

    uint8_t f[8];
    memcpy(f, s_mirror310, 8U);

    // Encode global °F / °C preference into outbound 0x310 (openACC Byte 0 [5:4] & openICM2 Byte 1 bit 5)
    const bool useTempF = st.tempUnitF;
    f[0] = static_cast<uint8_t>((f[0] & ~0x30U) | (useTempF ? 0x20U : 0x10U));
    f[1] = static_cast<uint8_t>((f[1] & ~0x21U) | (useTempF ? 0x20U : 0x00U)); // bit 0 ESP never latched here
    f[6] = static_cast<uint8_t>((f[6] & 0xF0U) | (st.doorLockMask & 0x0FU));

    switch (stepIdx) {
        case 0U: {
            // Step 0: Zone Mode sync (12758248CA: $23B2 bit 5 / [1:0])
            if (!isWarmupOnly) {
                if (cfg.zoneSyncBoth != 0U) f[3] |= 0x20U;
                else                        f[3] &= static_cast<uint8_t>(~0x20U);
            }
            break;
        }

        case 1U: {
            // Step 1: Driver & Passenger Temp setpoints (12758248CA: $23B5[7:4] + openICM2 b7[7:4])
            if (!isWarmupOnly) {
                if (cfg.driverTemp != ACC_TEMP_KEEP) {
                    const uint8_t dNib = encodeTempNibble(cfg.driverTemp);
                    f[6] = static_cast<uint8_t>((f[6] & 0x0FU) | ((dNib & 0x0FU) << 4));
                }
                const uint8_t effPass = (cfg.zoneSyncBoth != 0U) ? cfg.driverTemp : cfg.passengerTemp;
                if (effPass != ACC_TEMP_KEEP) {
                    const uint8_t pNib = encodeTempNibble(effPass);
                    f[7] = static_cast<uint8_t>((f[7] & 0x0FU) | ((pNib & 0x0FU) << 4));
                }
            }
            break;
        }

        case 2U: {
            // Step 2: Blower Fan Speed & Airflow Distribution (freezeDefrostNow overrides startAirflow to DEFROST)
            const uint8_t fanPick = (isWarmupOnly || isHotRestartMerge) ? cfg.warmupFan : cfg.startFan;
            const uint8_t airPick = (isWarmupOnly || isHotRestartMerge)
                                        ? cfg.warmupAirflow
                                        : (freezeDefrostNow ? static_cast<uint8_t>(ACC_AIR_DEFROST) : cfg.startAirflow);
            if (fanPick != ACC_FAN_KEEP) {
                const uint8_t fan3 = encodeFan3Bit(fanPick);
                f[3] = static_cast<uint8_t>((f[3] & ~0x1CU) | ((fan3 & 0x07U) << 2));
            }
            applyAirflowBits(airPick, f[3], f[4]);
            break;
        }

        case 3U:
        default: {
            // Step 3: A/C Mode, Recirc & ROM-Verified 12758248CA Heated Seat Startup ($23B3 bit 6 = 0x310 Byte 4 bit 6):
            //   r04:0x04839E -> id 0x2B ($31DB -> $2DAB @ r04:0x04B328):
            //     0 = ACC OEM Automatic Heated Seats ON (Driver + SRS-0x070-occupied Passenger, auto warmup step-down)
            //     1 = Manual / OFF at startup
            //   NOTE: Stage 2 (isWarmupOnly) intentionally preserves f[4] bit 6 (never flips 0 -> 1, because
            //   r02:0x028A9F initializes $32C5/$32C7 = 2 when $31DB == 0, so flipping $2DAB -> 1 mid-drive
            //   would jump to Manual Level 2 at r04:0x04B37D; 12758248CA's own r00 engine steps down to 0!).
            if (!isWarmupOnly) {
                if (cfg.acMode == ACC_AC_AUTO_ON) {
                    f[3] = static_cast<uint8_t>((f[3] & ~0xC0U) | 0x40U);
                } else if (cfg.acMode == ACC_AC_ECO_OFF) {
                    f[3] = static_cast<uint8_t>((f[3] & ~0xC0U) | 0x80U);
                }
                if (cfg.recircMode == ACC_REC_AUTO) {
                    f[4] &= static_cast<uint8_t>(~0x20U);
                    f[5] &= static_cast<uint8_t>(~0x10U);
                } else if (cfg.recircMode == ACC_REC_FRESH) {
                    f[4] |= 0x20U;
                    f[5] &= static_cast<uint8_t>(~0x10U);
                } else if (cfg.recircMode == ACC_REC_RECIRC) {
                    f[4] |= 0x20U;
                    f[5] |= 0x10U;
                }

                const uint8_t shMode = cfg.driverSeatHeat % ACC_SEAT_HEAT_COUNT;
                if (shMode == ACC_SEAT_HEAT_OFF) {
                    f[4] |= 0x40U; // 1 = Manual / OFF at startup
                } else if (shMode == ACC_SEAT_HEAT_AUTO) {
                    f[4] &= static_cast<uint8_t>(~0x40U); // 0 = ACC OEM Automatic Heated Seats ON
                } else if (shMode == ACC_SEAT_HEAT_COLD_AUTO) {
                    if (ambColdNow) {
                        f[4] &= static_cast<uint8_t>(~0x40U); // <= 38°F / <= 3°C -> OEM Auto Seat Heat ON
                    } else {
                        f[4] |= 0x40U; // Above freeze threshold -> Seat Heat OFF
                    }
                }
            }
            break;
        }
    }

    memcpy(s_mirror310, f, 8U);
    return s_txFn(0x310U, 8U, f);
}

} // namespace

void accAutoTick(const VehicleStateSnapshot& st, bool busIsPassive, bool busBusyOrSleeping, uint32_t nowMs) {
    AccAutoConfig cfg{};
    accAutoGetConfig(cfg);

    const bool commMuted28 = ((st.powerFlags & ICM_PWR_FLG_COMM_MUTED_28) != 0U);
    const bool txBlocked   = busBusyOrSleeping || commMuted28;

    bool testReq = false;
    bool accFresh = false;
    portENTER_CRITICAL(&s_accMux);
    testReq = s_testApplyReq;
    s_testApplyReq = false;
    if (s_accLive.lastAccRxMs != 0U && (nowMs - s_accLive.lastAccRxMs) <= ACC_NODE_ONLINE_MAX_MS) {
        accFresh = true;
    } else {
        s_accLive.accOnline = false;
    }
    s_accLive.busPassive = busIsPassive;
    s_accLive.busBlocked = txBlocked;
    portEXIT_CRITICAL(&s_accMux);

    (void)accFresh;

    const bool cltValid    = (st.coolantC > -60);
    const int  cltHalfC    = cltValid ? (static_cast<int>(st.coolantC) * 2) : -198;
    const bool ambValid    = (st.ambientC > -60);
    const int  ambF        = ambValid ? cToFInt(st.ambientC) : 99;
    const bool ambColdNow  = ambValid && (st.tempUnitF ? (ambF <= ACC_FREEZE_DEFROST_F)
                                                       : (static_cast<int>(st.ambientC) <= ACC_FREEZE_DEFROST_C));
    const int  targetHalfC = static_cast<int>(cfg.warmupHalfC);

    // 1. Arming & Reset Gate: ONLY arm / reset latches after RPM == 0 continuously for >= 3000 ms
    if (st.rpm == 0U) {
        s_rpmHighSinceMs = 0U;
        if (s_rpmZeroSinceMs == 0U) {
            s_rpmZeroSinceMs = (nowMs != 0U) ? nowMs : 1UL;
        } else if ((nowMs - s_rpmZeroSinceMs) >= ACC_ARM_ZERO_RPM_MS) {
            if (!s_armed || s_accLive.stage1Done || s_accLive.stage2Done) {
                s_armed       = true;
                s_stepQueueTotal = 0U;
                portENTER_CRITICAL(&s_accMux);
                s_accLive.stage1Done          = false;
                s_accLive.stage2Done          = false;
                s_accLive.defrostAssistActive = false;
                s_accLive.seatHeatAutoActive  = false;
                portEXIT_CRITICAL(&s_accMux);
            }
        }
    } else {
        s_rpmZeroSinceMs = 0U;
    }

    // 2. Manual TEST APPLY NOW trigger (transmits one-shot normal-mode sequence even in cold-boot PASSIVE!)
    if (testReq && !txBlocked) {
        const bool hotNow = (cfg.warmupEnable != 0U) && cltValid && (cltHalfC >= targetHalfC);
        s_applyingWarmup   = false;
        s_applyingHotMerge = hotNow;
        s_stepQueueIdx     = 0U;
        s_stepQueueTotal   = 4U;
        s_lastStepTxMs     = 0U;
        portENTER_CRITICAL(&s_accMux);
        s_accLive.runState = ACC_RUN_TEST_APPLY;
        portEXIT_CRITICAL(&s_accMux);
    }

    // 3. Paced Normal-Mode I-Bus Step Executor (>= 110 ms between steps; allowed in PASSIVE, blocked on diag/flash/sleep/$28)
    if (s_stepQueueTotal > 0U) {
        if (txBlocked) {
            // Immediately abort TX queue if diagnostic/flash/sleep/$28 starts
            s_stepQueueTotal = 0U;
        } else if (s_lastStepTxMs == 0U || (nowMs - s_lastStepTxMs) >= ACC_STEP_PACE_MS) {
            const bool freezeAssist = (cfg.coldDefrostAssist != 0U) && ambColdNow;
            const bool seatAutoNow  = (cfg.driverSeatHeat == ACC_SEAT_HEAT_AUTO) ||
                                      ((cfg.driverSeatHeat == ACC_SEAT_HEAT_COLD_AUTO) && ambColdNow);
            (void)emitAccStep(s_stepQueueIdx, cfg, st, s_applyingWarmup, s_applyingHotMerge, freezeAssist, ambColdNow);
            s_lastStepTxMs = (nowMs != 0U) ? nowMs : 1UL;
            s_stepQueueIdx++;
            portENTER_CRITICAL(&s_accMux);
            s_accLive.txStepCount++;
            if (!s_applyingWarmup) {
                s_accLive.seatHeatAutoActive = seatAutoNow;
            }
            if (freezeAssist && !s_applyingWarmup && !s_applyingHotMerge) {
                s_accLive.defrostAssistActive = true;
            } else if (s_applyingWarmup) {
                s_accLive.defrostAssistActive = false;
            }
            portEXIT_CRITICAL(&s_accMux);

            if (s_stepQueueIdx >= s_stepQueueTotal) {
                s_stepQueueTotal = 0U;
                portENTER_CRITICAL(&s_accMux);
                if (s_accLive.runState != ACC_RUN_TEST_APPLY) {
                    if (s_applyingWarmup || s_applyingHotMerge) {
                        s_accLive.stage1Done = true;
                        s_accLive.stage2Done = true;
                        s_accLive.runState   = ACC_RUN_WARMUP_DONE;
                    } else {
                        s_accLive.stage1Done = true;
                        s_accLive.runState   = (cfg.warmupEnable != 0U) ? ACC_RUN_STAGE1_DONE : ACC_RUN_WARMUP_DONE;
                    }
                }
                portEXIT_CRITICAL(&s_accMux);
            }
            return;
        } else {
            return;
        }
    }

    // 4. Master Enable Gate
    if (cfg.masterEnable == 0U) {
        s_settleStartMs = 0U;
        portENTER_CRITICAL(&s_accMux);
        s_accLive.runState = ACC_RUN_DISABLED;
        portEXIT_CRITICAL(&s_accMux);
        return;
    }

    // 5. Stage 1 (Engine Start) & Stage 2 (Coolant Warmup) State Machine
    AccAutoRunState nextRunState = s_accLive.runState;
    if (!s_accLive.stage1Done) {
        if (!s_armed) {
            s_settleStartMs = 0U;
            nextRunState    = ACC_RUN_WAIT_ZERO;
        } else if (s_settleStartMs != 0U) {
            // In 2.0 s ACC boot-settle window
            if (st.rpm == 0U) {
                s_settleStartMs = 0U; // Engine stalled before 2.0 s settle finished
                nextRunState    = ACC_RUN_ARMED;
            } else if ((nowMs - s_settleStartMs) >= ACC_BOOT_SETTLE_MS) {
                s_settleStartMs = 0U;
                if (!txBlocked) {
                    const bool hotRestart = (cfg.warmupEnable != 0U) && cltValid &&
                                            (cltHalfC >= targetHalfC);
                    s_applyingWarmup   = false;
                    s_applyingHotMerge = hotRestart;
                    s_stepQueueIdx     = 0U;
                    s_stepQueueTotal   = 4U;
                    s_lastStepTxMs     = 0U;
                    nextRunState       = ACC_RUN_APPLY_STG1;
                } else {
                    // Latch without TX if bus is busy with diag/flash/sleep/$28 so ending diag mid-drive doesn't surprise-blast fan
                    portENTER_CRITICAL(&s_accMux);
                    s_accLive.stage1Done = true;
                    if (cfg.warmupEnable == 0U || (cltValid && cltHalfC >= targetHalfC)) {
                        s_accLive.stage2Done = true;
                    }
                    portEXIT_CRITICAL(&s_accMux);
                    nextRunState = s_accLive.stage2Done ? ACC_RUN_WARMUP_DONE : ACC_RUN_STAGE1_DONE;
                }
            } else {
                nextRunState = ACC_RUN_SETTLE_WAIT;
            }
        } else {
            // Armed: wait for RPM > 900 continuously for >= 500 ms
            if (st.rpm > ACC_START_RPM_THRESH) {
                if (s_rpmHighSinceMs == 0U) {
                    s_rpmHighSinceMs = (nowMs != 0U) ? nowMs : 1UL;
                } else if ((nowMs - s_rpmHighSinceMs) >= ACC_START_RPM_HOLD_MS) {
                    s_settleStartMs = (nowMs != 0U) ? nowMs : 1UL;
                    nextRunState    = ACC_RUN_SETTLE_WAIT;
                } else {
                    nextRunState = ACC_RUN_ARMED;
                }
            } else {
                s_rpmHighSinceMs = 0U;
                nextRunState     = ACC_RUN_ARMED;
            }
        }
    } else if (!s_accLive.stage2Done) {
        if (cfg.warmupEnable == 0U) {
            portENTER_CRITICAL(&s_accMux);
            s_accLive.stage2Done = true;
            portEXIT_CRITICAL(&s_accMux);
            nextRunState = ACC_RUN_WARMUP_DONE;
        } else if (st.rpm > 400U && cltValid && cltHalfC >= targetHalfC) {
            if (!txBlocked) {
                s_applyingWarmup   = true;
                s_applyingHotMerge = false;
                s_stepQueueIdx     = 2U; // Steps 2 & 3: Warmup Fan + Warmup Airflow
                s_stepQueueTotal   = 4U;
                s_lastStepTxMs     = 0U;
                nextRunState       = ACC_RUN_APPLY_STG2;
            } else {
                portENTER_CRITICAL(&s_accMux);
                s_accLive.stage2Done = true;
                portEXIT_CRITICAL(&s_accMux);
                nextRunState = ACC_RUN_WARMUP_DONE;
            }
        } else {
            nextRunState = ACC_RUN_STAGE1_DONE;
        }
    } else {
        nextRunState = ACC_RUN_WARMUP_DONE;
    }

    portENTER_CRITICAL(&s_accMux);
    s_accLive.runState = nextRunState;
    portEXIT_CRITICAL(&s_accMux);
}
