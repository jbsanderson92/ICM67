// =============================================================================
// tcm_aw55_codec.h - Aisin AW55-50SN / FA57 (Renesas SH7055) 64 KB Cal Codec
// -----------------------------------------------------------------------------
// Verified against Saab 9-3 02_TCM SPS ROMs:
//   - OS  (Module 01 @ 0x010000, 384 KB): 55560822AA (SH-2 Big-Endian)
//   - Cal (Module 03 @ 0x070000,  64 KB): 55560820AA (magic 0x12345678)
//
// Zero static DRAM buffers: operates purely on caller-owned PSRAM 64 KB slices.
// Always recomputes work_cal fresh from immutable base_cal (zero rounding drift),
// preserves all disabled sentinels (base Y_raw >= 5200), enforces all 4 mandatory
// safety clamps, and updates the SH7055 tail checksum at 0xFFF4 (0x07FFF4) using
// the exact disassembled 0x020B60 delta algorithm (~word32_be sum).
// =============================================================================
#ifndef S3_MASTER_TCM_AW55_CODEC_H
#define S3_MASTER_TCM_AW55_CODEC_H

#include <stddef.h>
#include <stdint.h>

// ---- Partition & Container Constants ----------------------------------------
static constexpr uint32_t TCM_AW55_CAL_FLASH_ADDR   = 0x00070000UL;
static constexpr uint32_t TCM_AW55_CAL_SIZE         = 0x00010000UL; // 65,536 B
static constexpr uint32_t TCM_AW55_GBF_HDR_LEN      = 0x00000014UL; // 20 B
static constexpr uint32_t TCM_AW55_GBF_HDR_WIRE_ADDR= 0x0006FFECUL; // 0x070000 - 0x14
static constexpr uint32_t TCM_AW55_GBF_TOTAL_SIZE   = TCM_AW55_CAL_SIZE + TCM_AW55_GBF_HDR_LEN; // 65,556 B
static constexpr uint32_t TCM_AW55_MAGIC_BE         = 0x12345678UL;

// Disabled curve sentinel threshold (5256 = 0x1488, 5300 = 0x14B4 -> never shift/lock)
static constexpr uint16_t TCM_AW55_SENTINEL_MIN     = 5200U;
static constexpr uint16_t TCM_AW55_ACTIVE_Y_CAP     = 5150U;

// Safety clamp separations in Output Shaft RPM (N_out):
//   20.6186 raw = 1.0 km/h  |  33.1820 raw = 1.0 mph
static constexpr float    TCM_AW55_NOUT_PER_KPH     = 20.6186f;
static constexpr float    TCM_AW55_NOUT_PER_MPH     = 33.1820f;
static constexpr uint16_t TCM_AW55_MIN_GEAR_SEP     = 62U;   // >= 3.0 km/h upshift gear separation
static constexpr uint16_t TCM_AW55_MIN_SHIFT_HYST   = 62U;   // >= 3.0 km/h upshift-downshift hysteresis
static constexpr uint16_t TCM_AW55_MIN_TCC_HYST     = 42U;   // >= 2.0 km/h TCC lock-unlock hysteresis
static constexpr uint16_t TCM_AW55_HARD_RPM_CEIL    = 6500U; // absolute mechanical redline ceiling

// Verified 55560820AA offsets (relative to 0x070000)
static constexpr uint32_t TCM_OFF_MAGIC             = 0x0000UL;
static constexpr uint32_t TCM_OFF_HW_PN_ASCII       = 0x003CUL; // 16B space-padded ("55353878")
static constexpr uint32_t TCM_OFF_OS_PN_ASCII       = 0x004CUL; // 16B space-padded ("55560822")
static constexpr uint32_t TCM_OFF_CAL_PN_ASCII      = 0x005CUL; // 16B space-padded ("55560820")
static constexpr uint32_t TCM_OFF_END_MODEL_U32     = 0x006CUL; // 4B BE u32 (55560819)
static constexpr uint32_t TCM_OFF_CAL_ALPHA         = 0x0076UL; // 2B ASCII ("AA")

static constexpr uint32_t TCM_OFF_GEAR_RATIOS       = 0x15ACUL; // [R/init, G1, G2, G2a, G3, G3a, G4, G5]
static constexpr uint32_t TCM_OFF_FINAL_DRIVE       = 0x15C0UL; // u16 BE x1000 (2440 = 2.440)
static constexpr uint32_t TCM_OFF_TORQUE_CAPS       = 0x1ACAUL; // 8 x u16 BE (0.1 Nm)

// 8-curve shift schedule families (8 x 0x48 = 0x240 B each):
//   +0x000: 1->2, +0x048: 2->3, +0x090: 3->4, +0x0D8: 4->5,
//   +0x120: 5->4, +0x168: 4->3, +0x1B0: 3->2, +0x1F8: 2->1
static constexpr uint32_t TCM_CURVE_BYTES           = 0x0048UL; // 72 B = 17*(u16 X, u16 Y) + (0xFF00,0xFFFF)
static constexpr uint8_t  TCM_CURVE_MAX_PTS         = 17U;
static constexpr uint32_t TCM_SHIFT_FAM_BYTES       = 8UL * TCM_CURVE_BYTES;  // 0x240
static constexpr uint32_t TCM_TCC_FAM_BYTES         = 10UL * TCM_CURVE_BYTES; // 0x2D0

static constexpr uint32_t TCM_OFF_SHIFT_NORM_A      = 0x94C4UL; // Normal Drive primary
static constexpr uint32_t TCM_OFF_SHIFT_NORM_B      = 0x9DC4UL; // Normal Drive alt
static constexpr uint32_t TCM_OFF_SHIFT_SPORT_0     = 0xA004UL; // Sport / Dynamic 0
static constexpr uint32_t TCM_OFF_SHIFT_SPORT_1     = 0xA244UL; // Sport / Dynamic 1
static constexpr uint32_t TCM_OFF_SHIFT_SPORT_2     = 0xA484UL; // Sport / Dynamic 2
static constexpr uint32_t TCM_OFF_SHIFT_SPORT_3     = 0xA6C4UL; // Sport / Dynamic 3

// Optional auxiliary shift families (untouched unless selected in Advanced Aux Mask)
static constexpr uint8_t  TCM_AUX_SHIFT_COUNT       = 6U;
static constexpr uint32_t TCM_OFF_SHIFT_AUX_0       = 0x9284UL;
static constexpr uint32_t TCM_OFF_SHIFT_AUX_1       = 0x9704UL;
static constexpr uint32_t TCM_OFF_SHIFT_AUX_WINTER  = 0x9944UL;
static constexpr uint32_t TCM_OFF_SHIFT_AUX_GRADE   = 0x9B84UL;
static constexpr uint32_t TCM_OFF_SHIFT_AUX_4       = 0xAF5EUL;
static constexpr uint32_t TCM_OFF_SHIFT_AUX_5       = 0xB19EUL;

// 10-curve TCC lock/unlock families (10 x 0x48 = 0x2D0 B each):
//   +0x000..+0x120: G1..G5 Lock  |  +0x168..+0x288: G1..G5 Unlock
static constexpr uint32_t TCM_OFF_TCC_PRIMARY       = 0x6534UL;
static constexpr uint8_t  TCM_AUX_TCC_COUNT         = 6U;
static constexpr uint32_t TCM_OFF_TCC_AUX_0         = 0x6804UL;
static constexpr uint32_t TCM_OFF_TCC_AUX_1         = 0x76A4UL;
static constexpr uint32_t TCM_OFF_TCC_AUX_2         = 0x7974UL;
static constexpr uint32_t TCM_OFF_TCC_AUX_3         = 0x7C44UL;
static constexpr uint32_t TCM_OFF_TCC_AUX_4         = 0x7F14UL;
static constexpr uint32_t TCM_OFF_TCC_AUX_5         = 0x81E4UL;

// Sentronic (+/-) manual minimum upshift floors (4 x u16 BE each: 1->2, 2->3, 3->4, 4->5)
static constexpr uint32_t TCM_OFF_SENTRONIC_A       = 0xC606UL; // stock [265, 605, 685, 1159]
static constexpr uint32_t TCM_OFF_SENTRONIC_B       = 0xC60EUL; // stock [165, 390, 550, 969]

// SH7055 tail checksum descriptor block (0x07FFE0..0x07FFFF)
static constexpr uint32_t TCM_OFF_CSUM_TABLE        = 0xFFE0UL;
static constexpr uint32_t TCM_OFF_CSUM0_DEFAULT     = 0xFFF4UL; // when count == 2

// ---- Enums & Lightweight POD Descriptors ------------------------------------
enum TcmModPreset : uint8_t {
    TCM_PRESET_STOCK      = 0,
    TCM_PRESET_OEM_PLUS   = 1,
    TCM_PRESET_SPORT_STG1 = 2,
    TCM_PRESET_CUSTOM     = 3
};

enum TcmCurveGroup : uint8_t {
    TCM_CGRP_NORMAL = 0,   // Normal shift family (0x94C4 + 0x9DC4)
    TCM_CGRP_SPORT  = 1,   // Sport shift family  (0xA004..0xA6C4)
    TCM_CGRP_TCC    = 2,   // Primary TCC 3rd-5th (0x6534)
    TCM_CGRP_AUX    = 3    // Selected Advanced Aux shift family
};

struct TcmCalHeaderInfo {
    bool     validMagic;          // 0x0000 == 0x12345678
    bool     validTailTable;      // 0xFFE0 count in 1..2 and region0 covers 0x070000..0x07FFFF
    bool     tablesRecognized;    // 55560820AA table structure sanity-checked
    bool     pnMismatchWarning;   // valid magic, but Cal PN != 55560820 or OS PN != 55560822
    bool     hadGbfHeader;        // loaded from 65,556 B .gbf container
    uint8_t  gbfHeader[20];       // preserved or synthesized 20-byte Module 03 GBF header
    char     hwPn[17];            // trimmed ASCII @ 0x003C ("55353878")
    char     osPn[17];            // trimmed ASCII @ 0x004C ("55560822")
    char     calPn[17];           // trimmed ASCII @ 0x005C ("55560820")
    char     alpha[3];            // ASCII @ 0x0076 ("AA")
    uint32_t endModelPn;          // BE u32 @ 0x006C (55560819)
    uint32_t calPnNumeric;        // parsed numeric Cal PN (55560820)
    uint16_t gearRatioX1000[5];   // forward gears 1..5 x1000 [4657, 3033, 1982, 1341, 1018]
    uint16_t finalDriveX1000;     // 2440
    uint32_t baseCsum0;           // BE u32 @ csum0Off in base_cal
    uint32_t workCsum0;           // BE u32 @ csum0Off in work_cal
    uint32_t csum0Off;            // 0xFFF4 when count == 2
};

// Per-point fine offsets (in N_out raw counts, applied before the 4 mandatory safety clamps)
// Covers Normal (8 curves), Sport (8 curves), and TCC G3..G5 Lock/Unlock (6 curves: G3..5 Lk, G3..5 Un)
struct TcmPointOverrides {
    int16_t normDelta[8][TCM_CURVE_MAX_PTS];
    int16_t sportDelta[8][TCM_CURVE_MAX_PTS];
    int16_t tccDelta[6][TCM_CURVE_MAX_PTS]; // [0..2]=G3..G5 Lock, [3..5]=G3..G5 Unlock
};

struct TcmModParams {
    TcmModPreset preset;
    int8_t       cruiseShiftPct;     // -15 .. +25 (%) on Normal 0-50% pedal (0x94C4 + 0x9DC4)
    int8_t       sportShiftPct;      // -10 .. +30 (%) on Sport  0-60% pedal (0xA004..0xA6C4)
    uint16_t     wotShiftRpm;        // 0 = Stock WOT curve, or 5800 .. 6400 RPM (50 RPM steps)
    uint16_t     maxRpmCap;          // 5800 .. 6400 RPM (default 6200, hard ceiling 6500)
    int8_t       tccLockOffsetKph;   // -15 .. +15 km/h on 3rd-5th TCC Lock & Unlock
    bool         syncAuxTcc;         // apply TCC offset to 0x6804, 0x76A4..0x81E4 too
    uint16_t     torqueCapLowNm;     // 280 .. 400 Nm (10 Nm steps -> 0x1ACA[1..3] in 0.1 Nm)
    uint16_t     torqueCapHighNm;    // 300 .. 420 Nm (10 Nm steps -> 0x1ACA[4..6] in 0.1 Nm)
    int8_t       sentronicFloorPct;  // -25 .. 0 (%) on 0xC606 & 0xC60E
    uint8_t      auxShiftSyncMask;   // bitmask (0..63) of optional aux families synced with Cruise %
    uint8_t      selectedAuxIdx;     // 0..5 active aux family for viewing in Advanced selector
};

struct TcmDecodedCurve {
    uint8_t  count;                           // active points (0..17)
    uint16_t xQ88[TCM_CURVE_MAX_PTS];         // raw BE X_q8_8 (< 0xFF00)
    uint8_t  pedalPct[TCM_CURVE_MAX_PTS];     // normalized 0..100% pedal position
    uint16_t yNout[TCM_CURVE_MAX_PTS];        // raw BE Y_nout (Output Shaft RPM)
    bool     isSentinel[TCM_CURVE_MAX_PTS];   // true if base_cal Y_nout >= 5200 (locked/untouched)
};

struct TcmRebuildStats {
    uint32_t modifiedBytes;      // total bytes in work_cal != base_cal (excluding 0xFFF4 csum0)
    uint16_t monoClamps;         // monotonicity clamp activations
    uint16_t gearOrderClamps;    // upshift gear separation (+62) clamp activations
    uint16_t redlineClamps;      // mechanical redline ceiling clamp activations
    uint16_t hysteresisClamps;   // downshift (-62) & TCC (-42) hysteresis clamp activations
    uint32_t newCsum0;           // updated SH7055 tail csum0 @ 0xFFF4
};

// ---- Big-Endian & Physical Unit Helpers -------------------------------------
uint16_t tcmGetBe16(const uint8_t* p);
uint32_t tcmGetBe32(const uint8_t* p);
void     tcmPutBe16(uint8_t* p, uint16_t v);
void     tcmPutBe32(uint8_t* p, uint32_t v);

float    tcmNoutToKph(uint16_t nout);
float    tcmNoutToMph(uint16_t nout);
uint16_t tcmKphToNout(float kph);
uint16_t tcmMphToNout(float mph);
uint16_t tcmNoutToEngineRpm(uint16_t nout, uint8_t gear1To5, const uint16_t ratiosX1000[5] = nullptr);
uint16_t tcmEngineRpmToNout(uint16_t rpm, uint8_t gear1To5, const uint16_t ratiosX1000[5] = nullptr);

// ---- Header Parsing, GBF Framing & SH7055 Checksum --------------------------
// Parses a 65,536 B raw .bin or 65,556 B .gbf buffer into outCal64k (65,536 B) + info.
bool     tcmParseCalibrationImage(const uint8_t* rawBuf, size_t rawLen,
                                  uint8_t* outCal64k, TcmCalHeaderInfo& outInfo,
                                  char* errBuf = nullptr, size_t errCap = 0U);

// Inspects an already-extracted 65,536 B calibration buffer in-place.
bool     tcmInspectCal64k(const uint8_t* cal64k, TcmCalHeaderInfo& outInfo,
                          const uint8_t* optGbfHdr20 = nullptr);

// Proven SH7055 0x020B60 delta checksum calculator (no 384 KB OS needed in RAM):
// Updates workCal64k's csum0 (0xFFF4) from baseCal64k's csum0 using modular u32 delta of ~w.
uint32_t recalcTcmCalChecksum(const uint8_t* baseCal64k, uint8_t* workCal64k);

// Builds an updated 20-byte Module 03 GBF header for workCal64k (preserving OEM 0x5687 on stock).
void     tcmBuildGbfHeader20(const TcmCalHeaderInfo& info,
                             const uint8_t* baseCal64k, const uint8_t* workCal64k,
                             uint8_t outHdr20[20]);

// Validates a 20-byte GBF header structurally (sps_packager / flasher_pkg compatible).
bool     tcmValidateGbfHeader20(const uint8_t hdr20[20]);

// ---- Presets, Curve Decoding & Full Drift-Free Rebuild ----------------------
void     tcmInitStockParams(TcmModParams& p, const uint8_t* baseCal64k = nullptr);
void     tcmApplyPresetParams(TcmModPreset preset, TcmModParams& p,
                              const uint8_t* baseCal64k = nullptr,
                              TcmPointOverrides* optClearedOverrides = nullptr);
bool     tcmParamsAreStock(const TcmModParams& p, const uint8_t* baseCal64k,
                           const TcmPointOverrides* ov = nullptr);

uint32_t tcmAuxShiftFamilyOffset(uint8_t auxIdx);
const char* tcmAuxShiftFamilyName(uint8_t auxIdx);
uint32_t tcmAuxTccFamilyOffset(uint8_t auxIdx);

void     tcmDecodeCurve(const uint8_t* cal64k, const uint8_t* baseCal64k,
                        uint32_t curveOff, TcmDecodedCurve& out);

// Recomputes workCal64k completely fresh from baseCal64k + params + optOverrides,
// enforces all 4 safety clamps, and updates csum0 via recalcTcmCalChecksum().
bool     tcmRebuildWorkCalibration(const uint8_t* baseCal64k, uint8_t* workCal64k,
                                   const TcmCalHeaderInfo& info,
                                   const TcmModParams& params,
                                   const TcmPointOverrides* optOverrides,
                                   TcmRebuildStats& outStats);

// Verifies all 4 mandatory safety clamps on an arbitrary shift family / TCC family in cal64k
// (returns true if every active point satisfies all clamps; used for dry-run & self-test).
bool     tcmVerifyFamilySafetyClamps(const uint8_t* baseCal64k, const uint8_t* workCal64k,
                                     uint16_t maxRpmCap, const uint16_t ratiosX1000[5],
                                     bool checkEditedFamiliesOnly,
                                     char* failMsg = nullptr, size_t failCap = 0U);

#endif // S3_MASTER_TCM_AW55_CODEC_H
