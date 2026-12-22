#ifndef S3_MASTER_ACC_AUTO_MGR_H
#define S3_MASTER_ACC_AUTO_MGR_H

#include <Arduino.h>
#include <stdint.h>
#include "shared_state.h"

// =============================================================================
// openACC (12758248 CA) & openICM2 Normal-Mode 33.33 kbps I-Bus Climate Manager
// STRICT OEM RULE: NEVER uses GMLAN $AE DeviceControl or $3E diagnostic mode
// (which locks physical ACC knobs). Uses paced one-shot normal-mode I-Bus 0x310
// panel/climate customization frames (>= 110 ms apart, allowed even when Bus Mode
// cold-boots into ICM_DBG_ON_PASSIVE without starting periodic 3000 ms broadcasts)
// + closed-loop reading of ACC live status broadcasts (0x400, 0x545, 0x575).
// =============================================================================

// Raw openACC cabin temperature storage (zero cumulative °F <-> °C rounding drift):
//   0        = KEEP (leave current physical ACC cabin setpoint untouched)
//   1        = LO
//   30 .. 54 = 15.0°C .. 27.0°C in exact 0.5°C ACC steps (halfC = tempC * 2; 44 = 22.0°C / 72°F)
//   55       = HI
enum AccTempRawStep : uint8_t {
    ACC_TEMP_KEEP          = 0U,
    ACC_TEMP_LO            = 1U,
    ACC_TEMP_MIN_HALFC     = 30U, // 15.0°C (60°F min numeric on Saab 9-3 ACC)
    ACC_TEMP_DEF_HALFC     = 44U, // 22.0°C (72°F OEM default)
    ACC_TEMP_MAX_HALFC     = 54U, // 27.0°C (82°F max numeric on Saab 9-3 ACC)
    ACC_TEMP_HI            = 55U
};

// Stage 2 Coolant Warmup Trigger Temp stored in exact half-degrees Celsius:
//   98 .. 176 = 49.0°C .. 88.0°C (120°F .. 190°F), default 142 = 71.0°C (160°F)
constexpr uint8_t ACC_WARMUP_MIN_HALFC = 98U;  // 49.0°C / 120°F
constexpr uint8_t ACC_WARMUP_DEF_HALFC = 142U; // 71.0°C / 160°F
constexpr uint8_t ACC_WARMUP_MAX_HALFC = 176U; // 88.0°C / 190°F

enum AccFanSetting : uint8_t {
    ACC_FAN_KEEP = 0,
    ACC_FAN_AUTO = 1,
    // 2..11 = 10% .. 100% in 10% steps (pct = (v - 1) * 10)
    ACC_FAN_10   = 2,
    ACC_FAN_20   = 3,
    ACC_FAN_80   = 9,
    ACC_FAN_100  = 11,
    ACC_FAN_COUNT = 12
};

enum AccAirflowSetting : uint8_t {
    ACC_AIR_KEEP       = 0,
    ACC_AIR_AUTO       = 1,
    ACC_AIR_DEFROST    = 2,
    ACC_AIR_DEF_FLOOR  = 3,
    ACC_AIR_FLOOR      = 4,
    ACC_AIR_VENT       = 5,
    ACC_AIR_VENT_FLOOR = 6,
    ACC_AIR_COUNT      = 7
};

enum AccAcModeSetting : uint8_t {
    ACC_AC_KEEP    = 0,
    ACC_AC_AUTO_ON = 1,
    ACC_AC_ECO_OFF = 2,
    ACC_AC_COUNT   = 3
};

enum AccRecircSetting : uint8_t {
    ACC_REC_KEEP   = 0,
    ACC_REC_AUTO   = 1,
    ACC_REC_FRESH  = 2,
    ACC_REC_RECIRC = 3,
    ACC_REC_COUNT  = 4
};

// ROM-verified 12758248CA normal-mode Heated Seat Startup control via 0x310 Byte 4 ($23B3) bit 6 (0x40):
//   r04:0x04839E -> id 0x2B ($31DB -> $2DAB @ r04:0x04B2A0 / 0x04B328):
//     bit 6 == 0 => ACC OEM Automatic Heated Seat Engine ON (r00:0x009D1F..0x00A3CA: computes 1..3 bars
//                   from cabin/ambient/coolant curves, heats Driver + SRS-0x070-occupied Passenger via
//                   r00:0x00B8EF, regulates 39/46/56°C, auto steps down & shuts off, physical buttons 100% live).
//     bit 6 == 1 => Manual / OFF at startup ($7DDC factory default = 0x01; physical buttons 100% live).
enum AccSeatHeatSetting : uint8_t {
    ACC_SEAT_HEAT_KEEP      = 0, // Leave 0x310 Byte 4 bit 6 untouched in vehicle mirror
    ACC_SEAT_HEAT_OFF       = 1, // Force 0x310 Byte 4 bit 6 = 1 (Manual / OFF at startup)
    ACC_SEAT_HEAT_AUTO      = 2, // Force 0x310 Byte 4 bit 6 = 0 (ACC OEM Auto; Passenger gated by SRS 0x070)
    ACC_SEAT_HEAT_COLD_AUTO = 3, // S3 cold-ambient gate: 0 (AUTO) when <= 38°F / <= 3°C, else 1 (OFF)
    ACC_SEAT_HEAT_COUNT     = 4
};

enum AccAutoRunState : uint8_t {
    ACC_RUN_DISABLED    = 0, // Master Enable = OFF
    ACC_RUN_WAIT_ZERO   = 1, // Waiting for RPM == 0 >= 3000 ms to arm
    ACC_RUN_ARMED       = 2, // Armed (RPM == 0 held >= 3000 ms)
    ACC_RUN_SETTLE_WAIT = 3, // RPM > 900 held >= 500 ms -> waiting 2.0 s ACC boot settle
    ACC_RUN_APPLY_STG1  = 4, // Pacing Stage 1 normal-mode I-Bus steps (~110 ms apart)
    ACC_RUN_STAGE1_DONE = 5, // Stage 1 latched; awaiting Coolant Warmup (or complete)
    ACC_RUN_APPLY_STG2  = 6, // Pacing Stage 2 Warmup normal-mode I-Bus steps (~110 ms apart)
    ACC_RUN_WARMUP_DONE = 7, // Stage 2 latched (or hot restart target applied)
    ACC_RUN_TEST_APPLY  = 8  // Manual TEST APPLY NOW sequence in progress
};

struct __attribute__((packed)) AccAutoConfig {
    uint32_t magic;             // 'AC03' = 0x41433033UL (losslessly migrated from 'AC02' & 'AC01')
    uint8_t  masterEnable;      // 0 = OFF (default), 1 = ON
    uint8_t  zoneSyncBoth;      // 1 = SYNC BOTH (default), 0 = DUAL SPLIT
    uint8_t  driverTemp;        // AccTempRawStep: 0=KEEP, 1=LO, 30..54=15.0..27.0°C (0.5°C), 55=HI
    uint8_t  passengerTemp;     // AccTempRawStep
    uint8_t  startFan;          // AccFanSetting (e.g. ACC_FAN_20 = 20% anti-cold-blast)
    uint8_t  startAirflow;      // AccAirflowSetting
    uint8_t  acMode;            // AccAcModeSetting
    uint8_t  recircMode;        // AccRecircSetting
    uint8_t  warmupEnable;      // 0 = OFF, 1 = ON
    uint8_t  warmupHalfC;       // 98..176 half-deg C (49..88°C / 120..190°F, default 142 = 71°C / 160°F)
    uint8_t  warmupFan;         // AccFanSetting (default ACC_FAN_80 = 80%)
    uint8_t  warmupAirflow;     // AccAirflowSetting
    uint8_t  coldDefrostAssist; // 0 = OFF, 1 = <= 38°F / <= 3°C auto defrost until warmup handoff
    uint8_t  driverSeatHeat;    // AccSeatHeatSetting (0=KEEP default, 1=OFF, 2=OEM AUTO, 3=<=38°F/<=3°C AUTO)
    uint8_t  passengerSeatHeat; // AccSeatHeatSetting (linked to 0x310 B4b6 + SRS 0x070 occupancy on 12758248CA)
    uint8_t  crc8;
};

struct AccLiveStatusSnapshot {
    AccAutoRunState runState            = ACC_RUN_DISABLED;
    bool            busPassive          = true;
    bool            busBlocked          = false; // True when flasher/diag/sleep/passthrough/$28 blocks TX
    bool            accOnline           = false; // 0x575 / 0x400 / 0x545 heard recently on I-Bus
    bool            acCompressorReq     = false; // 0x400 b0[1]
    bool            coolingFanReq       = false; // 0x400 b0[2]
    bool            stage1Done          = false;
    bool            stage2Done          = false;
    bool            defrostAssistActive = false;
    bool            seatHeatAutoActive  = false;
    uint8_t         accMode575          = 0U;    // 0x575 b0
    uint8_t         raw545[8]{};                 // Latest 0x545 climate stream
    uint32_t        lastAccRxMs         = 0U;
    uint32_t        txStepCount         = 0U;
};

// Label formatters & unit-aware steppers for UI (zero rounding drift across °F <-> °C toggles)
const char* accTempSettingLabel(uint8_t rawHalfC, bool useFahrenheit, char* buf, size_t cap, bool utf8Degree = false);
const char* accWarmupTempLabel(uint8_t warmupHalfC, bool useFahrenheit, char* buf, size_t cap, bool utf8Degree = false);
const char* accColdDefrostLabel(uint8_t enabled, bool useFahrenheit, char* buf, size_t cap, bool utf8Degree = false);
const char* accSeatHeatLabel(uint8_t mode, bool isPassenger, bool useFahrenheit, char* buf, size_t cap, bool utf8Degree = false);
uint8_t     accStepCabinTemp(uint8_t curRawHalfC, int dir, bool useFahrenheit);
uint8_t     accStepWarmupTemp(uint8_t curWarmupHalfC, int dir, bool useFahrenheit);
int         accWarmupDisplayValue(uint8_t warmupHalfC, bool useFahrenheit);
const char* accFanSettingLabel(uint8_t v);
const char* accAirflowSettingLabel(uint8_t v);
const char* accAcModeSettingLabel(uint8_t v);
const char* accRecircSettingLabel(uint8_t v);
const char* accRunStateBadgeText(const AccLiveStatusSnapshot& snap);

// Thread-safe Config & NVS API (Core 0 & Core 1 safe)
void accAutoSetDefaults(AccAutoConfig& cfg);
void accAutoSanitize(AccAutoConfig& cfg);
void accAutoLoadNvs();
void accAutoSaveNvs(const AccAutoConfig& cfg);
void accAutoGetConfig(AccAutoConfig& out);
void accAutoSetConfig(const AccAutoConfig& cfg, bool saveToNvs = true);
void accAutoGetLiveStatus(AccLiveStatusSnapshot& out);

// Core 0 runtime hooks
using AccNormalIbusTxFn = bool (*)(uint16_t canId, uint8_t dlc, const uint8_t* data);
void accAutoInit(AccNormalIbusTxFn txFn);
void accAutoOnCanFrame(uint8_t busId, uint16_t canId, uint8_t dlc, const uint8_t* data, uint32_t nowMs);
void accAutoRequestTestApply();
void accAutoTick(const VehicleStateSnapshot& st, bool busIsPassive, bool busBusyOrSleeping, uint32_t nowMs);

#endif // S3_MASTER_ACC_AUTO_MGR_H
