#ifndef S3_MASTER_CAN_LOG_FILTER_H
#define S3_MASTER_CAN_LOG_FILTER_H

#include <stddef.h>
#include <stdint.h>
#include "../shared_protocol.h"
#ifdef ARDUINO
#include "psram_ring.h"
#elif !defined(S3_MASTER_PSRAM_RING_H)
struct CanLogRecord {
    uint32_t ts_ms;
    uint16_t can_id;
    uint8_t  bus_id;
    uint8_t  dlc;
    uint8_t  flags;
    uint8_t  pad[3];
    uint8_t  data[8];
    uint32_t reserved;
};
#endif

enum CanFilterBusScope : uint8_t {
    CAN_FILT_BUS_BOTH      = 0,
    CAN_FILT_BUS_PBUS_ONLY = 1,
    CAN_FILT_BUS_IBUS_ONLY = 2
};

enum CanFilterMode : uint8_t {
    CAN_FILT_MODE_ALL       = 0,   // LOG ALL TRAFFIC
    CAN_FILT_MODE_WHITELIST = 1    // SELECTED IDs ONLY
};

struct CanLogFilterConfig {
    uint8_t  busScope;        // CanFilterBusScope
    uint8_t  filterMode;      // CanFilterMode
    bool     applyToUsb;      // Apply active filter to USB serial / SLCAN RX stream
    uint32_t pbusMask[64];    // 2048-bit whitelist for 11-bit P-Bus CAN IDs (0x000..0x7FF)
    uint32_t ibusMask[64];    // 2048-bit whitelist for 11-bit I-Bus CAN IDs (0x000..0x7FF)
};

struct SaabCanPreset {
    const char* label;        // e.g. "ECM 7E0/7E8/5E8"
    const char* detail;       // e.g. "Trionic 8 USDT + UUDT"
    uint8_t     busId;        // ICM_BUS_PBUS or ICM_BUS_IBUS
    uint8_t     idCount;
    uint16_t    ids[6];
};

struct CanLiveFrameEntry {
    uint32_t ts_ms;
    uint16_t can_id;
    uint8_t  bus_id;
    uint8_t  dlc;
    uint8_t  flags;
    uint8_t  data[8];
};

struct CanLiveMonitorSnapshot {
    uint32_t          matchedPbus;
    uint32_t          matchedIbus;
    uint32_t          filteredDrops;
    uint8_t           frameCount;     // 0..CAN_FILT_LIVE_CAP (newest first at index 0)
    CanLiveFrameEntry frames[8];
};

static constexpr size_t   CAN_FILT_LIVE_CAP = 8U;
static constexpr const char* CAN_FILTER_DIR_PATH  = "/CAN_LOGGER";
static constexpr const char* CAN_FILTER_JSON_PATH = "/CAN_LOGGER/filter_cfg.json";

// Pure config helpers (usable on both ESP32-S3 and host verification tests)
void     canLogFilterInitDefaults(CanLogFilterConfig& cfg);
bool     canLogFilterConfigAllows(const CanLogFilterConfig& cfg, uint8_t busId, uint16_t canId);
bool     canLogFilterConfigHasId(const CanLogFilterConfig& cfg, uint8_t busId, uint16_t canId);
void     canLogFilterConfigSetId(CanLogFilterConfig& cfg, uint8_t busId, uint16_t canId, bool enabled);
void     canLogFilterConfigClearBus(CanLogFilterConfig& cfg, uint8_t busId);
void     canLogFilterConfigClearAll(CanLogFilterConfig& cfg);
uint16_t canLogFilterConfigCountBus(const CanLogFilterConfig& cfg, uint8_t busId);
size_t   canLogFilterConfigListIds(const CanLogFilterConfig& cfg, uint8_t busId, uint16_t* outIds, size_t maxIds);

// Built-in Saab 9-3 quick-toggle module/frame presets
size_t               canLogFilterPresetCount();
const SaabCanPreset* canLogFilterGetPreset(size_t idx);
bool                 canLogFilterConfigPresetActive(const CanLogFilterConfig& cfg, size_t presetIdx);
void                 canLogFilterConfigSetPreset(CanLogFilterConfig& cfg, size_t presetIdx, bool enabled);

// JSON persistence helpers (/CAN_LOGGER/filter_cfg.json)
size_t canLogFilterSerializeJson(const CanLogFilterConfig& cfg, char* out, size_t cap);
bool   canLogFilterParseJson(const char* json, CanLogFilterConfig& outCfg);

// Global runtime state (lock-free O(1) hot-path check for Core 0 CAN router, SD logger, and USB stream)
void     canLogFilterInit();
bool     canLogFilterAllows(uint8_t busId, uint16_t canId);
bool     canLogFilterAppliesToUsb();
void     canLogFilterGetConfig(CanLogFilterConfig& out);
void     canLogFilterSetConfig(const CanLogFilterConfig& cfg, bool saveToSd = false);

uint8_t  canLogFilterGetBusScope();
void     canLogFilterSetBusScope(uint8_t scope, bool saveToSd = true);
uint8_t  canLogFilterGetMode();
void     canLogFilterSetMode(uint8_t mode, bool saveToSd = true);
void     canLogFilterSetApplyToUsb(bool apply, bool saveToSd = true);

bool     canLogFilterHasId(uint8_t busId, uint16_t canId);
void     canLogFilterAddId(uint8_t busId, uint16_t canId, bool saveToSd = true);
void     canLogFilterRemoveId(uint8_t busId, uint16_t canId, bool saveToSd = true);
bool     canLogFilterToggleId(uint8_t busId, uint16_t canId, bool saveToSd = true);
void     canLogFilterClearAllIds(bool saveToSd = true);
bool     canLogFilterIsPresetActive(size_t presetIdx);
bool     canLogFilterTogglePreset(size_t presetIdx, bool saveToSd = true);
uint16_t canLogFilterTotalSelectedIds();
void     canLogFilterFormatBadge(char* out, size_t cap);

// SD card load / save (/CAN_LOGGER/filter_cfg.json)
bool     canLogFilterLoadFromSd();
bool     canLogFilterSaveToSd();

// Live screen display monitor ring & C6 stream demand when viewing CAN LOGGER / ID FILTER
void     canLogFilterTapLiveFrame(const CanLogRecord& rec);
void     canLogFilterGetLiveSnapshot(CanLiveMonitorSnapshot& out);
void     canLogFilterResetLiveCounters();
void     canLogFilterSetUiLiveActive(bool active);
bool     canLogFilterLiveStreamWanted(uint8_t busId);

#endif // S3_MASTER_CAN_LOG_FILTER_H
