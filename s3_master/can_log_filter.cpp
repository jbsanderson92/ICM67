#include "can_log_filter.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#ifdef ARDUINO
#include <Arduino.h>
#include <SD.h>
#include <esp_heap_caps.h>
#include "sd_logger.h"
#include "shared_state.h"
#endif

namespace {

static const SaabCanPreset kSaabCanPresets[] = {
    { "ECM  7E0/7E8/5E8",      "P-BUS · Trionic 8 Diag + UUDT",   ICM_BUS_PBUS, 3U, { 0x7E0, 0x7E8, 0x5E8, 0, 0, 0 } },
    { "CIM  245/645/545",      "P-BUS · Steering Column Module",  ICM_BUS_PBUS, 3U, { 0x245, 0x645, 0x545, 0, 0, 0 } },
    { "BCM  242/642/542",      "P-BUS · Body Control Diag",       ICM_BUS_PBUS, 3U, { 0x242, 0x642, 0x542, 0, 0, 0 } },
    { "ESP  243/643/543",      "P-BUS · ABS / TCS / ESP Diag",    ICM_BUS_PBUS, 3U, { 0x243, 0x643, 0x543, 0, 0, 0 } },
    { "TCM  7E1/7E9/5E9",      "P-BUS · Auto Trans Diag + UUDT",  ICM_BUS_PBUS, 3U, { 0x7E1, 0x7E9, 0x5E9, 0, 0, 0 } },
    { "ENG  110/140/280/301",  "P-BUS · RPM, Immo, Torque, Spd",  ICM_BUS_PBUS, 4U, { 0x110, 0x140, 0x280, 0x301, 0, 0 } },
    { "CIM  241/641/541",      "I-BUS · Column Module SW-CAN",    ICM_BUS_IBUS, 3U, { 0x241, 0x641, 0x541, 0, 0, 0 } },
    { "BCM  242/642/542",      "I-BUS · Body Control SW-CAN",     ICM_BUS_IBUS, 3U, { 0x242, 0x642, 0x542, 0, 0, 0 } },
    { "ICM  247/647/547",      "I-BUS · Infotainment / SID",      ICM_BUS_IBUS, 3U, { 0x247, 0x647, 0x547, 0, 0, 0 } },
    { "MIU  246/646/546",      "I-BUS · Main Instrument Cluster", ICM_BUS_IBUS, 3U, { 0x246, 0x646, 0x546, 0, 0, 0 } },
    { "VIN  690/700",          "I-BUS · Vehicle ID Broadcast",    ICM_BUS_IBUS, 2U, { 0x690, 0x700, 0, 0, 0, 0 } },
    { "BODY 040/060/310/460",  "I-BUS · Ign, Switches, Dimmer",   ICM_BUS_IBUS, 4U, { 0x040, 0x060, 0x310, 0x460, 0, 0 } }
};

constexpr size_t kPresetCount = sizeof(kSaabCanPresets) / sizeof(kSaabCanPresets[0]);

CanLogFilterConfig g_cfg{};
bool               g_inited       = false;
volatile bool      g_uiLiveActive = false;

CanLiveFrameEntry  g_liveRing[CAN_FILT_LIVE_CAP]{};
uint8_t            g_liveHead     = 0U;   // index where next entry will be written
uint8_t            g_liveCount    = 0U;
volatile uint32_t  g_matchedPbus  = 0U;
volatile uint32_t  g_matchedIbus  = 0U;
volatile uint32_t  g_droppedCnt   = 0U;

#ifdef ARDUINO
portMUX_TYPE       g_filtMux = portMUX_INITIALIZER_UNLOCKED;
#define FILT_ENTER_CRIT() portENTER_CRITICAL(&g_filtMux)
#define FILT_EXIT_CRIT()  portEXIT_CRITICAL(&g_filtMux)
#else
#define FILT_ENTER_CRIT() do {} while (0)
#define FILT_EXIT_CRIT()  do {} while (0)
#endif

void ensureInited() {
    if (!g_inited) {
        canLogFilterInitDefaults(g_cfg);
        g_inited = true;
    }
}

uint16_t popcount32(uint32_t x) {
    uint16_t c = 0U;
    while (x != 0U) {
        x &= (x - 1U);
        c++;
    }
    return c;
}

const char* skipWs(const char* p) {
    while (p && (*p == ' ' || *p == '\t' || *p == '\r' || *p == '\n')) ++p;
    return p;
}

const char* findJsonKey(const char* json, const char* key) {
    if (!json || !key) return nullptr;
    char pat[40];
    snprintf(pat, sizeof(pat), "\"%s\"", key);
    const char* p = strstr(json, pat);
    if (!p) return nullptr;
    p += strlen(pat);
    p = skipWs(p);
    if (!p || *p != ':') return nullptr;
    return skipWs(p + 1);
}

void parseJsonIdArray(const char* arrStart, CanLogFilterConfig& cfg, uint8_t busId) {
    if (!arrStart || *arrStart != '[') return;
    const char* p = arrStart + 1;
    while (*p && *p != ']') {
        p = skipWs(p);
        if (!*p || *p == ']') break;
        if (*p == ',') {
            ++p;
            continue;
        }
        bool quoted = (*p == '"');
        if (quoted) ++p;
        int base = 10;
        if ((p[0] == '0' && (p[1] == 'x' || p[1] == 'X')) || quoted) {
            // Hex string ("0x245" or "245") when quoted, or 0x prefix unquoted
            if (p[0] == '0' && (p[1] == 'x' || p[1] == 'X')) p += 2;
            base = 16;
        }
        char* endPtr = nullptr;
        const unsigned long val = strtoul(p, &endPtr, base);
        if (endPtr && endPtr != p && val <= 0x7FFUL) {
            canLogFilterConfigSetId(cfg, busId, static_cast<uint16_t>(val), true);
            p = endPtr;
        } else {
            ++p;
        }
        if (quoted) {
            while (*p && *p != '"' && *p != ']') ++p;
            if (*p == '"') ++p;
        }
    }
}

} // namespace

void canLogFilterInitDefaults(CanLogFilterConfig& cfg) {
    memset(&cfg, 0, sizeof(cfg));
    cfg.busScope   = CAN_FILT_BUS_BOTH;
    cfg.filterMode = CAN_FILT_MODE_ALL;
    cfg.applyToUsb = true;
}

bool canLogFilterConfigHasId(const CanLogFilterConfig& cfg, uint8_t busId, uint16_t canId) {
    if (canId > 0x7FFU) return false;
    const uint32_t* mask = (busId == ICM_BUS_IBUS) ? cfg.ibusMask : cfg.pbusMask;
    return (mask[canId >> 5U] & (1UL << (canId & 31U))) != 0U;
}

void canLogFilterConfigSetId(CanLogFilterConfig& cfg, uint8_t busId, uint16_t canId, bool enabled) {
    if (canId > 0x7FFU) return;
    uint32_t* mask = (busId == ICM_BUS_IBUS) ? cfg.ibusMask : cfg.pbusMask;
    const uint32_t bit = (1UL << (canId & 31U));
    if (enabled) mask[canId >> 5U] |= bit;
    else         mask[canId >> 5U] &= ~bit;
}

void canLogFilterConfigClearBus(CanLogFilterConfig& cfg, uint8_t busId) {
    if (busId == ICM_BUS_IBUS) memset(cfg.ibusMask, 0, sizeof(cfg.ibusMask));
    else                       memset(cfg.pbusMask, 0, sizeof(cfg.pbusMask));
}

void canLogFilterConfigClearAll(CanLogFilterConfig& cfg) {
    memset(cfg.pbusMask, 0, sizeof(cfg.pbusMask));
    memset(cfg.ibusMask, 0, sizeof(cfg.ibusMask));
}

uint16_t canLogFilterConfigCountBus(const CanLogFilterConfig& cfg, uint8_t busId) {
    const uint32_t* mask = (busId == ICM_BUS_IBUS) ? cfg.ibusMask : cfg.pbusMask;
    uint16_t total = 0U;
    for (size_t i = 0U; i < 64U; ++i) {
        total = static_cast<uint16_t>(total + popcount32(mask[i]));
    }
    return total;
}

size_t canLogFilterConfigListIds(const CanLogFilterConfig& cfg, uint8_t busId, uint16_t* outIds, size_t maxIds) {
    if (!outIds || maxIds == 0U) return 0U;
    const uint32_t* mask = (busId == ICM_BUS_IBUS) ? cfg.ibusMask : cfg.pbusMask;
    size_t n = 0U;
    for (uint16_t wordIdx = 0U; wordIdx < 64U && n < maxIds; ++wordIdx) {
        uint32_t w = mask[wordIdx];
        if (w == 0U) continue;
        for (uint8_t b = 0U; b < 32U && n < maxIds; ++b) {
            if ((w & (1UL << b)) != 0U) {
                outIds[n++] = static_cast<uint16_t>((wordIdx << 5U) | b);
            }
        }
    }
    return n;
}

bool canLogFilterConfigAllows(const CanLogFilterConfig& cfg, uint8_t busId, uint16_t canId) {
    if (cfg.busScope == CAN_FILT_BUS_PBUS_ONLY && busId != ICM_BUS_PBUS) return false;
    if (cfg.busScope == CAN_FILT_BUS_IBUS_ONLY && busId != ICM_BUS_IBUS) return false;
    if (cfg.filterMode == CAN_FILT_MODE_ALL) return true;
    return canLogFilterConfigHasId(cfg, busId, canId);
}

size_t canLogFilterPresetCount() {
    return kPresetCount;
}

const SaabCanPreset* canLogFilterGetPreset(size_t idx) {
    if (idx >= kPresetCount) return nullptr;
    return &kSaabCanPresets[idx];
}

bool canLogFilterConfigPresetActive(const CanLogFilterConfig& cfg, size_t presetIdx) {
    if (presetIdx >= kPresetCount) return false;
    const SaabCanPreset& pr = kSaabCanPresets[presetIdx];
    if (pr.idCount == 0U) return false;
    for (uint8_t i = 0U; i < pr.idCount; ++i) {
        if (!canLogFilterConfigHasId(cfg, pr.busId, pr.ids[i])) return false;
    }
    return true;
}

void canLogFilterConfigSetPreset(CanLogFilterConfig& cfg, size_t presetIdx, bool enabled) {
    if (presetIdx >= kPresetCount) return;
    const SaabCanPreset& pr = kSaabCanPresets[presetIdx];
    for (uint8_t i = 0U; i < pr.idCount; ++i) {
        canLogFilterConfigSetId(cfg, pr.busId, pr.ids[i], enabled);
    }
}

size_t canLogFilterSerializeJson(const CanLogFilterConfig& cfg, char* out, size_t cap) {
    if (!out || cap < 64U) return 0U;
    const char* scopeStr = "BOTH";
    if (cfg.busScope == CAN_FILT_BUS_PBUS_ONLY)      scopeStr = "PBUS_ONLY";
    else if (cfg.busScope == CAN_FILT_BUS_IBUS_ONLY) scopeStr = "IBUS_ONLY";

    const char* modeStr = (cfg.filterMode == CAN_FILT_MODE_WHITELIST) ? "WHITELIST" : "ALL";

    size_t pos = 0U;
    auto appendFmt = [&](const char* txt) {
        if (!txt || pos + 1U >= cap) return;
        const size_t len = strlen(txt);
        const size_t cpy = (pos + len < cap) ? len : (cap - 1U - pos);
        memcpy(out + pos, txt, cpy);
        pos += cpy;
        out[pos] = '\0';
    };

    char hdr[160];
    snprintf(hdr, sizeof(hdr),
             "{\n"
             "  \"bus_scope\": \"%s\",\n"
             "  \"filter_mode\": \"%s\",\n"
             "  \"apply_usb\": %s,\n"
             "  \"pbus_ids\": [",
             scopeStr, modeStr, cfg.applyToUsb ? "true" : "false");
    appendFmt(hdr);

    bool first = true;
    for (uint16_t id = 0U; id <= 0x7FFU; ++id) {
        if (canLogFilterConfigHasId(cfg, ICM_BUS_PBUS, id)) {
            char tok[16];
            snprintf(tok, sizeof(tok), "%s\"0x%03X\"", first ? "" : ", ", static_cast<unsigned>(id));
            appendFmt(tok);
            first = false;
        }
    }

    appendFmt("],\n  \"ibus_ids\": [");
    first = true;
    for (uint16_t id = 0U; id <= 0x7FFU; ++id) {
        if (canLogFilterConfigHasId(cfg, ICM_BUS_IBUS, id)) {
            char tok[16];
            snprintf(tok, sizeof(tok), "%s\"0x%03X\"", first ? "" : ", ", static_cast<unsigned>(id));
            appendFmt(tok);
            first = false;
        }
    }
    appendFmt("]\n}\n");
    return pos;
}

bool canLogFilterParseJson(const char* json, CanLogFilterConfig& outCfg) {
    if (!json || !strchr(json, '{')) return false;
    CanLogFilterConfig tmp{};
    canLogFilterInitDefaults(tmp);

    if (const char* v = findJsonKey(json, "bus_scope")) {
        if (strncmp(v, "\"PBUS", 5) == 0 || *v == '1')      tmp.busScope = CAN_FILT_BUS_PBUS_ONLY;
        else if (strncmp(v, "\"IBUS", 5) == 0 || *v == '2') tmp.busScope = CAN_FILT_BUS_IBUS_ONLY;
        else                                                tmp.busScope = CAN_FILT_BUS_BOTH;
    }
    if (const char* v = findJsonKey(json, "filter_mode")) {
        if (strncmp(v, "\"WHITE", 6) == 0 || strncmp(v, "\"SELECT", 7) == 0 || *v == '1') {
            tmp.filterMode = CAN_FILT_MODE_WHITELIST;
        } else {
            tmp.filterMode = CAN_FILT_MODE_ALL;
        }
    }
    if (const char* v = findJsonKey(json, "apply_usb")) {
        if (strncmp(v, "false", 5) == 0 || *v == '0') tmp.applyToUsb = false;
        else                                          tmp.applyToUsb = true;
    }
    if (const char* v = findJsonKey(json, "pbus_ids")) {
        parseJsonIdArray(v, tmp, ICM_BUS_PBUS);
    }
    if (const char* v = findJsonKey(json, "ibus_ids")) {
        parseJsonIdArray(v, tmp, ICM_BUS_IBUS);
    }

    outCfg = tmp;
    return true;
}

void canLogFilterInit() {
    FILT_ENTER_CRIT();
    ensureInited();
    FILT_EXIT_CRIT();
}

bool canLogFilterAllows(uint8_t busId, uint16_t canId) {
    if (!g_inited) return true;
    const uint8_t scope = g_cfg.busScope;
    if (scope == CAN_FILT_BUS_PBUS_ONLY && busId != ICM_BUS_PBUS) return false;
    if (scope == CAN_FILT_BUS_IBUS_ONLY && busId != ICM_BUS_IBUS) return false;
    if (g_cfg.filterMode == CAN_FILT_MODE_ALL) return true;
    if (canId > 0x7FFU) return false;
    const uint32_t word = (busId == ICM_BUS_IBUS) ? g_cfg.ibusMask[canId >> 5U] : g_cfg.pbusMask[canId >> 5U];
    return (word & (1UL << (canId & 31U))) != 0U;
}

bool canLogFilterAppliesToUsb() {
    return g_inited ? g_cfg.applyToUsb : true;
}

void canLogFilterGetConfig(CanLogFilterConfig& out) {
    FILT_ENTER_CRIT();
    ensureInited();
    out = g_cfg;
    FILT_EXIT_CRIT();
}

void canLogFilterSetConfig(const CanLogFilterConfig& cfg, bool saveToSd) {
    FILT_ENTER_CRIT();
    g_cfg            = cfg;
    g_cfg.busScope   = (cfg.busScope <= CAN_FILT_BUS_IBUS_ONLY) ? cfg.busScope : CAN_FILT_BUS_BOTH;
    g_cfg.filterMode = (cfg.filterMode == CAN_FILT_MODE_WHITELIST) ? CAN_FILT_MODE_WHITELIST : CAN_FILT_MODE_ALL;
    g_inited         = true;
    FILT_EXIT_CRIT();
    if (saveToSd) {
        (void)canLogFilterSaveToSd();
    }
}

uint8_t canLogFilterGetBusScope() {
    ensureInited();
    return g_cfg.busScope;
}

void canLogFilterSetBusScope(uint8_t scope, bool saveToSd) {
    FILT_ENTER_CRIT();
    ensureInited();
    g_cfg.busScope = (scope <= CAN_FILT_BUS_IBUS_ONLY) ? scope : CAN_FILT_BUS_BOTH;
    FILT_EXIT_CRIT();
    if (saveToSd) (void)canLogFilterSaveToSd();
}

uint8_t canLogFilterGetMode() {
    ensureInited();
    return g_cfg.filterMode;
}

void canLogFilterSetMode(uint8_t mode, bool saveToSd) {
    FILT_ENTER_CRIT();
    ensureInited();
    g_cfg.filterMode = (mode == CAN_FILT_MODE_WHITELIST) ? CAN_FILT_MODE_WHITELIST : CAN_FILT_MODE_ALL;
    FILT_EXIT_CRIT();
    if (saveToSd) (void)canLogFilterSaveToSd();
}

void canLogFilterSetApplyToUsb(bool apply, bool saveToSd) {
    FILT_ENTER_CRIT();
    ensureInited();
    g_cfg.applyToUsb = apply;
    FILT_EXIT_CRIT();
    if (saveToSd) (void)canLogFilterSaveToSd();
}

bool canLogFilterHasId(uint8_t busId, uint16_t canId) {
    FILT_ENTER_CRIT();
    ensureInited();
    const bool has = canLogFilterConfigHasId(g_cfg, busId, canId);
    FILT_EXIT_CRIT();
    return has;
}

void canLogFilterAddId(uint8_t busId, uint16_t canId, bool saveToSd) {
    if (canId > 0x7FFU) return;
    FILT_ENTER_CRIT();
    ensureInited();
    canLogFilterConfigSetId(g_cfg, busId, canId, true);
    g_cfg.filterMode = CAN_FILT_MODE_WHITELIST;
    FILT_EXIT_CRIT();
    if (saveToSd) (void)canLogFilterSaveToSd();
}

void canLogFilterRemoveId(uint8_t busId, uint16_t canId, bool saveToSd) {
    if (canId > 0x7FFU) return;
    FILT_ENTER_CRIT();
    ensureInited();
    canLogFilterConfigSetId(g_cfg, busId, canId, false);
    FILT_EXIT_CRIT();
    if (saveToSd) (void)canLogFilterSaveToSd();
}

bool canLogFilterToggleId(uint8_t busId, uint16_t canId, bool saveToSd) {
    if (canId > 0x7FFU) return false;
    bool nowOn = false;
    FILT_ENTER_CRIT();
    ensureInited();
    nowOn = !canLogFilterConfigHasId(g_cfg, busId, canId);
    canLogFilterConfigSetId(g_cfg, busId, canId, nowOn);
    if (nowOn) g_cfg.filterMode = CAN_FILT_MODE_WHITELIST;
    FILT_EXIT_CRIT();
    if (saveToSd) (void)canLogFilterSaveToSd();
    return nowOn;
}

void canLogFilterClearAllIds(bool saveToSd) {
    FILT_ENTER_CRIT();
    ensureInited();
    canLogFilterConfigClearAll(g_cfg);
    FILT_EXIT_CRIT();
    if (saveToSd) (void)canLogFilterSaveToSd();
}

bool canLogFilterIsPresetActive(size_t presetIdx) {
    FILT_ENTER_CRIT();
    ensureInited();
    const bool act = canLogFilterConfigPresetActive(g_cfg, presetIdx);
    FILT_EXIT_CRIT();
    return act;
}

bool canLogFilterTogglePreset(size_t presetIdx, bool saveToSd) {
    bool nowOn = false;
    FILT_ENTER_CRIT();
    ensureInited();
    nowOn = !canLogFilterConfigPresetActive(g_cfg, presetIdx);
    canLogFilterConfigSetPreset(g_cfg, presetIdx, nowOn);
    if (nowOn) g_cfg.filterMode = CAN_FILT_MODE_WHITELIST;
    FILT_EXIT_CRIT();
    if (saveToSd) (void)canLogFilterSaveToSd();
    return nowOn;
}

uint16_t canLogFilterTotalSelectedIds() {
    FILT_ENTER_CRIT();
    ensureInited();
    const uint16_t cnt = static_cast<uint16_t>(
        canLogFilterConfigCountBus(g_cfg, ICM_BUS_PBUS) +
        canLogFilterConfigCountBus(g_cfg, ICM_BUS_IBUS));
    FILT_EXIT_CRIT();
    return cnt;
}

void canLogFilterFormatBadge(char* out, size_t cap) {
    if (!out || cap == 0U) return;
    CanLogFilterConfig snap{};
    canLogFilterGetConfig(snap);
    const char* busTag = "P+I";
    if (snap.busScope == CAN_FILT_BUS_PBUS_ONLY)      busTag = "P";
    else if (snap.busScope == CAN_FILT_BUS_IBUS_ONLY) busTag = "I";

    if (snap.filterMode == CAN_FILT_MODE_ALL) {
        snprintf(out, cap, "%s · ALL IDs", busTag);
    } else {
        const uint16_t nP = canLogFilterConfigCountBus(snap, ICM_BUS_PBUS);
        const uint16_t nI = canLogFilterConfigCountBus(snap, ICM_BUS_IBUS);
        const uint16_t tot = static_cast<uint16_t>(nP + nI);
        snprintf(out, cap, "%s · %u ID%s", busTag, static_cast<unsigned>(tot), (tot == 1U) ? "" : "s");
    }
}

bool canLogFilterLoadFromSd() {
    ensureInited();
#ifdef ARDUINO
    if (isSdHeldByUsbMsc()) return false;
    if (!sdEnsureMounted()) return false;

    static constexpr size_t kJsonCap = 16384U;
    struct PsBuf {
        char* p;
        explicit PsBuf(size_t n) {
            p = static_cast<char*>(heap_caps_malloc(n, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
            if (!p) p = static_cast<char*>(heap_caps_malloc(n, MALLOC_CAP_8BIT));
        }
        ~PsBuf() { if (p) heap_caps_free(p); }
    } jb(kJsonCap);
    if (!jb.p) return false;

    size_t nRead = 0U;
    {
        Spi2Guard guard(true);
        if (!SD.exists(CAN_FILTER_JSON_PATH)) return false;
        File f = SD.open(CAN_FILTER_JSON_PATH, FILE_READ);
        if (!f) return false;
        const size_t fsz = f.size();
        if (fsz == 0U || fsz >= kJsonCap) {
            f.close();
            return false;
        }
        nRead = f.read(reinterpret_cast<uint8_t*>(jb.p), fsz);
        f.close();
    }
    if (nRead == 0U) return false;
    jb.p[nRead] = '\0';

    CanLogFilterConfig parsed{};
    if (!canLogFilterParseJson(jb.p, parsed)) return false;
    canLogFilterSetConfig(parsed, false);
    return true;
#else
    return false;
#endif
}

bool canLogFilterSaveToSd() {
    ensureInited();
#ifdef ARDUINO
    if (isSdHeldByUsbMsc()) return false;
    if (!sdEnsureMounted()) return false;

    CanLogFilterConfig snap{};
    canLogFilterGetConfig(snap);

    static constexpr size_t kJsonCap = 16384U;
    char* jsonOut = static_cast<char*>(heap_caps_malloc(kJsonCap, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    if (!jsonOut) jsonOut = static_cast<char*>(heap_caps_malloc(kJsonCap, MALLOC_CAP_8BIT));
    if (!jsonOut) return false;

    const size_t len = canLogFilterSerializeJson(snap, jsonOut, kJsonCap);
    if (len == 0U) {
        heap_caps_free(jsonOut);
        return false;
    }

    Spi2Guard guard(true);
    if (!SD.exists(CAN_FILTER_DIR_PATH)) {
        SD.mkdir(CAN_FILTER_DIR_PATH);
    }
    File f = SD.open(CAN_FILTER_JSON_PATH, FILE_WRITE);
    if (!f) {
        heap_caps_free(jsonOut);
        return false;
    }
    const size_t w = f.write(reinterpret_cast<const uint8_t*>(jsonOut), len);
    f.flush();
    f.close();
    heap_caps_free(jsonOut);
    return (w == len);
#else
    return false;
#endif
}

void canLogFilterTapLiveFrame(const CanLogRecord& rec) {
    if ((rec.flags & ICM_CAN_FLAG_SYNTH_TEST) != 0U) return;
    if (!canLogFilterAllows(rec.bus_id, rec.can_id)) {
        FILT_ENTER_CRIT();
        g_droppedCnt = g_droppedCnt + 1U;
        FILT_EXIT_CRIT();
        return;
    }

    FILT_ENTER_CRIT();
    if (rec.bus_id == ICM_BUS_IBUS) g_matchedIbus = g_matchedIbus + 1U;
    else                            g_matchedPbus = g_matchedPbus + 1U;

    CanLiveFrameEntry& slot = g_liveRing[g_liveHead];
    slot.ts_ms  = rec.ts_ms;
    slot.can_id = rec.can_id;
    slot.bus_id = rec.bus_id;
    slot.dlc    = (rec.dlc > 8U) ? 8U : rec.dlc;
    slot.flags  = rec.flags;
    memcpy(slot.data, rec.data, 8U);

    g_liveHead = static_cast<uint8_t>((g_liveHead + 1U) % CAN_FILT_LIVE_CAP);
    if (g_liveCount < CAN_FILT_LIVE_CAP) {
        g_liveCount++;
    }
    FILT_EXIT_CRIT();
}

void canLogFilterGetLiveSnapshot(CanLiveMonitorSnapshot& out) {
    memset(&out, 0, sizeof(out));
    FILT_ENTER_CRIT();
    out.matchedPbus   = g_matchedPbus;
    out.matchedIbus   = g_matchedIbus;
    out.filteredDrops = g_droppedCnt;
    out.frameCount    = g_liveCount;
    for (uint8_t i = 0U; i < g_liveCount; ++i) {
        const uint8_t idx = static_cast<uint8_t>((g_liveHead + CAN_FILT_LIVE_CAP - 1U - i) % CAN_FILT_LIVE_CAP);
        out.frames[i] = g_liveRing[idx];
    }
    FILT_EXIT_CRIT();
}

void canLogFilterResetLiveCounters() {
    FILT_ENTER_CRIT();
    g_matchedPbus = 0U;
    g_matchedIbus = 0U;
    g_droppedCnt  = 0U;
    g_liveHead    = 0U;
    g_liveCount   = 0U;
    FILT_EXIT_CRIT();
}

void canLogFilterSetUiLiveActive(bool active) {
    g_uiLiveActive = active;
}

bool canLogFilterLiveStreamWanted(uint8_t busId) {
    if (!g_uiLiveActive) return false;
    const uint8_t scope = canLogFilterGetBusScope();
    if (busId == ICM_BUS_PBUS) return (scope == CAN_FILT_BUS_BOTH || scope == CAN_FILT_BUS_PBUS_ONLY);
    if (busId == ICM_BUS_IBUS) return (scope == CAN_FILT_BUS_BOTH || scope == CAN_FILT_BUS_IBUS_ONLY);
    return false;
}
