#include "sid_renderer.h"
#include "dtc_decoder.h"
#include "user_sd_config.h"
#include "flasher/flasher_engine.h"
#include "flasher/flasher_transport.h"
#include "../shared_protocol.h"
#include <Preferences.h>
#include <esp_heap_caps.h>
#include <ctype.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

namespace {

int cToF(int c) {
    return (c * 9 + (c >= 0 ? 2 : -2)) / 5 + 32;
}

// Logical HPD subregion slot assignments (0..11 -> sub_id_lo = 0xD0..0xDB)
enum SidSlotIndex : uint8_t {
    SLOT_CLK_HH     = 0,  // x=0,   y=29, w=28, fnt=0x14
    SLOT_CLK_COLON  = 1,  // x=28,  y=29, w=4,  fnt=0x04
    SLOT_CLK_MM     = 2,  // x=32,  y=29, w=28, fnt=0x04
    SLOT_CLK_AMPM   = 3,  // x=47,  y=52, w=13, fnt=0x00
    SLOT_MINI_TEMP  = 4,  // x=72,  y=48, w=64, fnt=0x01
    SLOT_TRIP_LBL   = 5,  // x=142, y=5..7
    SLOT_TRIP_VAL   = 6,  // x=205..264
    SLOT_TRIP_UNIT  = 7,  // x=254..316
    SLOT_TRIP_EXTRA = 8,  // '+' queue / extra field
    SLOT_AUDIO_SRC  = 9,  // Middle row left  (x=142, y=28)
    SLOT_AUDIO_INFO = 10, // Middle row right (x=226, y=28)
    SLOT_RDS_FLAGS  = 11  // Bottom row (x=142, y=50, fnt=0x00 -> 50+11=61 <= 63)
};

constexpr uint32_t SID_SLEEP_TURTLE_MS   = 3000UL;
constexpr uint32_t SID_SLEEP_HOLDOFF_MS  = 1500UL;
constexpr uint32_t SID_NOKEY_WAKE_MS     = 15000UL;
constexpr uint32_t SID_POST_WAKE_SETTLE  = 300UL;   // > C6 HPD_WAKE_SETTLE_MS (200) + UART latency
constexpr uint32_t SID_SPEED_CLEAR_MS    = 300UL;
constexpr uint32_t SID_SPEED_TRIP_MS     = 500UL;   // speed >= limit must hold continuously before tripping
constexpr uint32_t SID_IBUS_ASLEEP_MS    = 3000UL;  // I-Bus must be silent this long for a "fresh wake"
constexpr uint32_t SID_QSCAN_CYCLE_MS    = 7000UL;
constexpr uint32_t SID_TECH2_RATE_MS     = 5000UL;
constexpr uint32_t SID_CUSTOM_REFRESH_MS = 220UL;   // Native ~200-250 ms SID HPD refresh rate for CUSTOM mode
constexpr uint32_t CSID_NVS_MAGIC        = 0x43533031UL; // 'CS01'

portMUX_TYPE    s_csidMux = portMUX_INITIALIZER_UNLOCKED;
CustomSidConfig s_csidCfg{};
uint32_t        s_csidGen = 1U;
bool            s_csidInited = false;

bool isSafeCustomSidTagChar(char ch) {
    return (ch >= 'A' && ch <= 'Z') ||
           (ch >= '0' && ch <= '9') ||
           ch == '-' || ch == ':' || ch == '/' || ch == ' ';
}

} // namespace

const char* customSidTokenName(uint8_t tok) {
    static const char* const kNames[CSID_TOK_COUNT] = {
        "NONE (BLANK)",
        "BOOST",
        "COOLANT",
        "RPM",
        "VOLTAGE",
        "SPEED",
        "MPG",
        "FUEL %",
        "IAT / AMBIENT",
        "CEL / DTC CNT",
        "TRIONIC",
        "CUSTOM TEXT"
    };
    return kNames[tok % CSID_TOK_COUNT];
}

void customSidSetDefaults(CustomSidConfig& cfg) {
    memset(&cfg, 0, sizeof(cfg));
    cfg.magic         = CSID_NVS_MAGIC;
    cfg.slots[0]      = CSID_TOK_BOOST;
    cfg.slots[1]      = CSID_TOK_COOLANT;
    cfg.slots[2]      = CSID_TOK_VOLTAGE;
    cfg.slots[3]      = CSID_TOK_RPM;
    cfg.slots[4]      = CSID_TOK_IAT_AMB;
    cfg.slots[5]      = CSID_TOK_SPEED;
    cfg.labeledFormat = 1U; // LABELED default ("BST+12.4", "CLT 188F", "BAT 14.2")
    memcpy(cfg.customTag, "SAAB 9-3", CSID_TAG_MAX_LEN);
    cfg.customTag[CSID_TAG_MAX_LEN] = '\0';
    cfg.crc8 = icm_crc8_j1850(reinterpret_cast<const uint8_t*>(&cfg), sizeof(cfg) - 1U);
}

void customSidSanitize(CustomSidConfig& cfg) {
    cfg.magic = CSID_NVS_MAGIC;
    for (uint8_t i = 0U; i < CSID_SLOT_COUNT; ++i) {
        if (cfg.slots[i] >= CSID_TOK_COUNT) {
            cfg.slots[i] = CSID_TOK_NONE;
        }
    }
    cfg.labeledFormat = (cfg.labeledFormat != 0U) ? 1U : 0U;
    bool hitNull = false;
    for (uint8_t i = 0U; i < CSID_TAG_MAX_LEN; ++i) {
        char ch = cfg.customTag[i];
        if (ch == '\0') hitNull = true;
        if (hitNull) {
            cfg.customTag[i] = ' ';
        } else {
            if (ch >= 'a' && ch <= 'z') ch = static_cast<char>(ch - 'a' + 'A');
            if (!isSafeCustomSidTagChar(ch)) ch = ' ';
            cfg.customTag[i] = ch;
        }
    }
    cfg.customTag[CSID_TAG_MAX_LEN] = '\0';
    cfg.crc8 = icm_crc8_j1850(reinterpret_cast<const uint8_t*>(&cfg), sizeof(cfg) - 1U);
}

void customSidSaveNvs(const CustomSidConfig& cfg) {
    CustomSidConfig clean = cfg;
    customSidSanitize(clean);
    Preferences p;
    if (p.begin("icm2_csid", false)) {
        p.putBytes("cs_v1", &clean, sizeof(clean));
        p.end();
    }
}

void customSidLoadNvs() {
    CustomSidConfig loaded{};
    customSidSetDefaults(loaded);
    Preferences p;
    if (p.begin("icm2_csid", true)) {
        CustomSidConfig tmp{};
        const size_t n = p.getBytes("cs_v1", &tmp, sizeof(tmp));
        p.end();
        if (n == sizeof(tmp) && tmp.magic == CSID_NVS_MAGIC) {
            const uint8_t crc = icm_crc8_j1850(reinterpret_cast<const uint8_t*>(&tmp), sizeof(tmp) - 1U);
            if (crc == tmp.crc8) {
                loaded = tmp;
                customSidSanitize(loaded);
            }
        }
    }
    portENTER_CRITICAL(&s_csidMux);
    s_csidCfg    = loaded;
    s_csidInited = true;
    s_csidGen++;
    portEXIT_CRITICAL(&s_csidMux);
}

void customSidGetConfig(CustomSidConfig& out, uint32_t* outGen) {
    portENTER_CRITICAL(&s_csidMux);
    if (!s_csidInited) {
        customSidSetDefaults(s_csidCfg);
        s_csidInited = true;
    }
    out = s_csidCfg;
    if (outGen) *outGen = s_csidGen;
    portEXIT_CRITICAL(&s_csidMux);
}

void customSidSetConfig(const CustomSidConfig& cfg, bool saveToNvs) {
    CustomSidConfig clean = cfg;
    customSidSanitize(clean);
    portENTER_CRITICAL(&s_csidMux);
    s_csidCfg    = clean;
    s_csidInited = true;
    s_csidGen++;
    portEXIT_CRITICAL(&s_csidMux);
    if (saveToNvs) {
        customSidSaveNvs(clean);
    }
}

bool customSidFormatSlotSafe(uint8_t tok, bool labeled, const char* customTag,
                             const VehicleStateSnapshot& st, bool useImp,
                             char outFixed10[CSID_CELL_CHARS + 1U],
                             int8_t tempUnitFOverride) {
    const bool useTempF = (tempUnitFOverride >= 0) ? (tempUnitFOverride != 0) : st.tempUnitF;
    memset(outFixed10, ' ', CSID_CELL_CHARS);
    outFixed10[CSID_CELL_CHARS] = '\0';
    if (tok >= CSID_TOK_COUNT || tok == CSID_TOK_NONE) {
        return false;
    }

    char raw[20]{};
    switch (tok) {
        case CSID_TOK_BOOST:
            if (labeled) snprintf(raw, sizeof(raw), "BST%+5.1f", st.boostPsi);
            else         snprintf(raw, sizeof(raw), "%+.1fPSI", st.boostPsi);
            break;

        case CSID_TOK_COOLANT:
            if (st.coolantC > -60) {
                const int val = useTempF ? ((st.coolantC * 9 + (st.coolantC >= 0 ? 2 : -2)) / 5 + 32) : st.coolantC;
                const char u  = useTempF ? 'F' : 'C';
                if (labeled) snprintf(raw, sizeof(raw), "CLT %d%c", val, u);
                else         snprintf(raw, sizeof(raw), "%d%c", val, u);
            } else {
                snprintf(raw, sizeof(raw), labeled ? "CLT ---" : "---%c", useTempF ? 'F' : 'C');
            }
            break;

        case CSID_TOK_RPM:
            if (labeled) snprintf(raw, sizeof(raw), "RPM %u", static_cast<unsigned>(min<uint16_t>(9999U, st.rpm)));
            else         snprintf(raw, sizeof(raw), "%uRPM", static_cast<unsigned>(min<uint16_t>(9999U, st.rpm)));
            break;

        case CSID_TOK_VOLTAGE:
            if (st.batteryMv > 1000U) {
                const float v = static_cast<float>(st.batteryMv) * 0.001f;
                if (labeled) snprintf(raw, sizeof(raw), "BAT %.1f", v);
                else         snprintf(raw, sizeof(raw), "%.1fV", v);
            } else {
                snprintf(raw, sizeof(raw), labeled ? "BAT --.-" : "--.-V");
            }
            break;

        case CSID_TOK_SPEED: {
            const int spd = static_cast<int>(lroundf(useImp ? st.speedMph : (static_cast<float>(st.speedKph10) * 0.1f)));
            if (labeled) snprintf(raw, sizeof(raw), "SPD %d", constrain(spd, 0, 299));
            else         snprintf(raw, sizeof(raw), "%d%s", constrain(spd, 0, 299), useImp ? "MPH" : "KPH");
            break;
        }

        case CSID_TOK_MPG: {
            const float mpg = (st.avgMpg > 0.1f) ? st.avgMpg : st.instMpg;
            if (mpg > 0.1f) {
                const float val = useImp ? constrain(mpg, 0.0f, 99.9f)
                                         : constrain(235.214583f / mpg, 0.0f, 99.9f);
                if (labeled) snprintf(raw, sizeof(raw), "%s %.1f", useImp ? "MPG" : "L100", val);
                else         snprintf(raw, sizeof(raw), "%.1f%s", val, useImp ? "MPG" : "L");
            } else {
                snprintf(raw, sizeof(raw), labeled ? "MPG --.-" : "--.-MPG");
            }
            break;
        }

        case CSID_TOK_FUEL:
            if (st.remFuelPct >= 0) {
                const int pct = constrain(static_cast<int>(st.remFuelPct), 0, 100);
                if (labeled) snprintf(raw, sizeof(raw), "FUEL %d%%", pct);
                else         snprintf(raw, sizeof(raw), "%d%%FUEL", pct);
            } else {
                snprintf(raw, sizeof(raw), labeled ? "FUEL --%%" : "--%%");
            }
            break;

        case CSID_TOK_IAT_AMB: {
            const bool useIat = st.iatValid && (st.iatC > -60);
            const int16_t srcC = useIat ? st.iatC : st.ambientC;
            if (srcC > -60) {
                const int val = useTempF ? ((srcC * 9 + (srcC >= 0 ? 2 : -2)) / 5 + 32) : srcC;
                const char u  = useTempF ? 'F' : 'C';
                if (labeled) snprintf(raw, sizeof(raw), "%s %d%c", useIat ? "IAT" : "OUT", val, u);
                else         snprintf(raw, sizeof(raw), "%d%c %s", val, u, useIat ? "I" : "O");
            } else {
                snprintf(raw, sizeof(raw), labeled ? "OUT ---" : "---%c", useTempF ? 'F' : 'C');
            }
            break;
        }

        case CSID_TOK_CEL_DTC: {
            const bool mil = (st.telltaleBits & 0x01U) != 0U;
            if (labeled) snprintf(raw, sizeof(raw), "%s %u", mil ? "CEL" : "DTC", static_cast<unsigned>(st.dtcCount));
            else         snprintf(raw, sizeof(raw), "%u %s", static_cast<unsigned>(st.dtcCount), mil ? "CEL" : "DTC");
            break;
        }

        case CSID_TOK_TRIONIC:
            if ((st.t8LiveFlags & ICM_T8_LIVE_IGN_VALID) != 0U) {
                const float ign = static_cast<float>(st.t8IgnDegX10) * 0.1f;
                if (labeled) snprintf(raw, sizeof(raw), "IGN%+5.1f", ign);
                else         snprintf(raw, sizeof(raw), "%+.1fDEG", ign);
            } else {
                snprintf(raw, sizeof(raw), labeled ? "T8 --.-" : "T8 ---");
            }
            break;

        case CSID_TOK_CUSTOM_TEXT:
        default:
            if (customTag) {
                for (uint8_t i = 0U; i < CSID_TAG_MAX_LEN; ++i) {
                    char ch = customTag[i];
                    if (ch == '\0') break;
                    if (ch >= 'a' && ch <= 'z') ch = static_cast<char>(ch - 'a' + 'A');
                    if (!((ch >= 'A' && ch <= 'Z') || (ch >= '0' && ch <= '9') ||
                          ch == '-' || ch == ':' || ch == '/' || ch == ' ')) {
                        ch = ' ';
                    }
                    raw[i] = ch;
                }
            }
            break;
    }

    // Strict SID HPD hardware sanitizer:
    // - Fixed 9-byte space-padded field (zero embedded '\0' or control bytes, 0x20..0x7E strictly)
    // - Clamped to <= 76 px rendered width in SID_HPD_FONT_LABEL so cells never overlap on hardware
    uint8_t n = 0U;
    for (; n < CSID_CELL_CHARS && raw[n] != '\0'; ++n) {
        uint8_t b = static_cast<uint8_t>(raw[n]);
        if (b < 0x20U || b > 0x7EU) b = static_cast<uint8_t>(' ');
        outFixed10[n] = static_cast<char>(b);
    }
    while (n < CSID_CELL_CHARS) {
        outFixed10[n++] = ' ';
    }
    outFixed10[CSID_CELL_CHARS] = '\0';

    // Trim trailing non-space characters if proportional glyph width exceeds 76 px
    char probe[CSID_CELL_CHARS + 1U];
    memcpy(probe, outFixed10, sizeof(probe));
    for (int trim = static_cast<int>(CSID_CELL_CHARS) - 1; trim >= 0; --trim) {
        int end = trim + 1;
        while (end > 0 && probe[end - 1] == ' ') end--;
        probe[end] = '\0';
        if (sidFbMeasureText(SID_HPD_FONT_LABEL, probe) <= 76U) {
            break;
        }
        outFixed10[trim] = ' ';
        memcpy(probe, outFixed10, sizeof(probe));
    }
    return true;
}

static void sidDrawLeftClockToFb(const VehicleStateSnapshot& st, bool clock24h, uint8_t outGreenFb[SID_PANEL_GREEN_BYTES]) {
    char hhStr[6], mmStr[6];
    const int effHour = (st.rtcHour >= 0 && st.rtcMin >= 0) ? static_cast<int>(st.rtcHour) : 12;
    const int effMin  = (st.rtcHour >= 0 && st.rtcMin >= 0) ? static_cast<int>(st.rtcMin)  : 34;
    int h = effHour;
    if (!clock24h) {
        h %= 12;
        if (h == 0) h = 12;
        snprintf(hhStr, sizeof(hhStr), "%2d", h);
    } else {
        snprintf(hhStr, sizeof(hhStr), "%02d", h);
    }
    snprintf(mmStr, sizeof(mmStr), "%02d", effMin);

    sidFbDrawText(outGreenFb, SID_PANEL_GREEN_W, SID_PANEL_GREEN_H,
                  kSidSlotTimeHour.x, kSidSlotTimeHour.y, kSidSlotTimeHour.width,
                  kSidSlotTimeHour.font, 0x00U, hhStr);
    sidFbDrawText(outGreenFb, SID_PANEL_GREEN_W, SID_PANEL_GREEN_H,
                  kSidSlotTimeColon.x, kSidSlotTimeColon.y, kSidSlotTimeColon.width,
                  kSidSlotTimeColon.font, 0x00U, kSidSlotTimeColon.text);
    sidFbDrawText(outGreenFb, SID_PANEL_GREEN_W, SID_PANEL_GREEN_H,
                  kSidSlotTimeMin.x, kSidSlotTimeMin.y, kSidSlotTimeMin.width,
                  kSidSlotTimeMin.font, 0x00U, mmStr);
    if (!clock24h) {
        const SidTextSlotDef& ap = (effHour >= 12) ? kSidSlotTimePm : kSidSlotTimeAm;
        sidFbDrawText(outGreenFb, SID_PANEL_GREEN_W, SID_PANEL_GREEN_H,
                      ap.x, 52, ap.width, ap.font, 0x00U, ap.text);
    }
}

static void sidPopulateBenchSampleIfIdle(VehicleStateSnapshot& st) {
    const bool busSilent = !st.pbusOk && !st.ibusOk && (st.rpm == 0U) &&
                           (st.batteryMv <= 1000U) && (st.coolantC <= -60) && (st.ambientC <= -60);
    if (!busSilent) return;
    if (st.rtcHour < 0 || st.rtcMin < 0) {
        st.rtcHour  = 12;
        st.rtcMin   = 34;
        st.rtcYear  = 2026;
        st.rtcMonth = 12;
        st.rtcDay   = 18;
    }
    st.ambientC     = 20;      // 68°F / 20°C
    st.coolantC     = 88;      // 190°F / 88°C
    st.iatC         = 28;      // 82°F / 28°C
    st.iatValid     = true;
    st.batteryMv    = 14200U;  // 14.2V
    st.rpm          = 2450U;
    st.boostPsi     = 12.4f;
    st.speedMph     = 55.0f;
    st.speedKph10   = 885U;    // 88.5 km/h
    st.tripMiles    = 142.6f;
    st.rangeMiles   = 285.0f;
    st.avgMpg       = 26.4f;
    st.instMpg      = 28.2f;
    st.remFuelPct   = 68;
    st.t8LiveFlags  = ICM_T8_LIVE_IGN_VALID;
    st.t8IgnDegX10  = 165;
}

void customSidRenderPreviewFb(const CustomSidConfig& cfg,
                              const VehicleStateSnapshot& rawSt,
                              bool useImp, bool clock24h,
                              uint8_t outGreenFb[SID_PANEL_GREEN_BYTES],
                              int8_t tempUnitFOverride) {
    if (!outGreenFb) return;
    memset(outGreenFb, 0, SID_PANEL_GREEN_BYTES);

    VehicleStateSnapshot st = rawSt;
    if (tempUnitFOverride >= 0) {
        st.tempUnitF = (tempUnitFOverride != 0);
    }
    sidPopulateBenchSampleIfIdle(st);

    // 1. Left clock column (exact OEM pixel positions)
    sidDrawLeftClockToFb(st, clock24h, outGreenFb);

    // 2. Six fixed-column custom telemetry cells (x = 142, 222, 302; y = 9, 36; w = 78)
    static const uint16_t kColX[3] = { 142U, 222U, 302U };
    static const uint8_t  kRowY[2] = { 9U, 36U };
    const bool labeled = (cfg.labeledFormat != 0U);
    const int8_t effTempOvr = st.tempUnitF ? 1 : 0;
    for (uint8_t s = 0U; s < CSID_SLOT_COUNT; ++s) {
        char fixedCell[CSID_CELL_CHARS + 1U];
        if (customSidFormatSlotSafe(cfg.slots[s], labeled, cfg.customTag, st, useImp, fixedCell, effTempOvr)) {
            sidFbDrawText(outGreenFb, SID_PANEL_GREEN_W, SID_PANEL_GREEN_H,
                          kColX[s % 3U], kRowY[s / 3U], 78,
                          SID_HPD_FONT_LABEL, 0x00U, fixedCell);
        }
    }
}

namespace {
static uint8_t sidDayOfWeekCalc(uint16_t year, uint8_t month, uint8_t day) {
    static const int t[12] = { 0, 3, 2, 5, 0, 3, 5, 1, 4, 6, 2, 4 };
    int y = static_cast<int>(year);
    int m = static_cast<int>(month);
    int d = static_cast<int>(day);
    if (m < 1 || m > 12) m = 1;
    if (d < 1 || d > 31) d = 1;
    if (m < 3) y -= 1;
    return static_cast<uint8_t>((y + y / 4 - y / 100 + y / 400 + t[m - 1] + d) % 7);
}

// Shared standard-page SID formatter used identically by SidRenderer::rebuildScene() and live UI preview
template <typename EmitCellFn>
static void sidEmitStandardPageCells(uint8_t pageId, const VehicleStateSnapshot& st,
                                     bool useImpDist, bool useTempF, bool clock24h,
                                     float tripHours, uint8_t speedWarnMph, bool speedWarnEnabled,
                                     EmitCellFn emitCell) {
    switch (pageId) {
        case ICM_SID_PAGE_DTE: {
            char dteStr[16], iStr[16], aStr[16];
            if (st.rangeMiles >= 0.0f) {
                const float dte = useImpDist ? st.rangeMiles : (st.rangeMiles * 1.60934f);
                snprintf(dteStr, sizeof(dteStr), "DTE %.0f%s", dte, useImpDist ? "mi" : "km");
            } else {
                snprintf(dteStr, sizeof(dteStr), "DTE ---%s", useImpDist ? "mi" : "km");
            }
            if (st.rpm == 0U || st.speedMph < 1.5f) {
                snprintf(iStr, sizeof(iStr), useImpDist ? "I:0.0" : "I:0.0L");
            } else if (st.instMpg > 0.05f) {
                const float v = useImpDist ? constrain(st.instMpg, 0.0f, 99.9f)
                                           : constrain(235.214583f / st.instMpg, 0.0f, 99.9f);
                snprintf(iStr, sizeof(iStr), useImpDist ? "I:%.1f" : "I:%.1fL", v);
            } else {
                snprintf(iStr, sizeof(iStr), "I:--.-");
            }
            if (st.avgMpg > 0.1f) {
                const float v = useImpDist ? constrain(st.avgMpg, 0.0f, 99.9f)
                                           : constrain(235.214583f / st.avgMpg, 0.0f, 99.9f);
                snprintf(aStr, sizeof(aStr), useImpDist ? "A:%.1f" : "A:%.1fL", v);
            } else {
                snprintf(aStr, sizeof(aStr), "A:--.-");
            }
            emitCell(5U, 142U, 5U, 96U, SID_HPD_FONT_LABEL, dteStr);
            emitCell(6U, 242U, 5U, 68U, SID_HPD_FONT_LABEL, iStr);
            emitCell(7U, 314U, 5U, 68U, SID_HPD_FONT_LABEL, aStr);
            break;
        }

        case ICM_SID_PAGE_FUEL_AVG: {
            char v[16];
            const float mpg = (st.avgMpg > 0.1f) ? st.avgMpg : st.instMpg;
            if (mpg > 0.1f) {
                const float val = useImpDist ? mpg : (235.214583f / mpg);
                snprintf(v, sizeof(v), "%.1f", val);
            } else {
                snprintf(v, sizeof(v), "--.-");
            }
            emitCell(5U, 142U, 7U, 60U, SID_HPD_FONT_LABEL,   kSidStrLblFuelAvg);
            emitCell(6U, 205U, 4U, 45U, SID_HPD_FONT_VALUE_R, v);
            emitCell(7U, 254U, 7U, 58U, SID_HPD_FONT_LABEL,   useImpDist ? kSidStrUnitMpg : kSidStrUnitL100);
            break;
        }

        case ICM_SID_PAGE_AVG_SPEED: {
            char v[16];
            const float avgMph = (tripHours > 0.005f) ? (st.tripMiles / tripHours) : st.speedMph;
            const float val = useImpDist ? avgMph : (avgMph * 1.60934f);
            snprintf(v, sizeof(v), "%.0f", val);
            emitCell(5U, 142U, 7U, 60U, SID_HPD_FONT_LABEL,   kSidStrLblSpeedAvg);
            emitCell(6U, 205U, 4U, 45U, SID_HPD_FONT_VALUE_R, v);
            emitCell(7U, 254U, 7U, 58U, SID_HPD_FONT_LABEL,   useImpDist ? kSidStrUnitMph : kSidStrUnitKph);
            break;
        }

        case ICM_SID_PAGE_SPEED_WARN: {
            emitCell(5U, 142U, 7U, 60U, SID_HPD_FONT_LABEL, kSidStrLblSpeedW);
            if (!speedWarnEnabled) {
                emitCell(6U, 205U, 4U, 56U, SID_HPD_FONT_VALUE, "OFF");
            } else {
                char v[16];
                const float lim = useImpDist ? static_cast<float>(speedWarnMph)
                                             : (static_cast<float>(speedWarnMph) * 1.60934f);
                snprintf(v, sizeof(v), "%.0f", lim);
                emitCell(6U, 205U, 4U, 45U, SID_HPD_FONT_VALUE_R, v);
                emitCell(7U, 254U, 7U, 58U, SID_HPD_FONT_LABEL,   useImpDist ? kSidStrUnitMph : kSidStrUnitKph);
            }
            break;
        }

        case ICM_SID_PAGE_TRIP_DIST: {
            char v[16];
            const float dist = useImpDist ? st.tripMiles : (st.tripMiles * 1.60934f);
            snprintf(v, sizeof(v), "%.1f", dist);
            emitCell(5U, 142U, 7U, 60U, SID_HPD_FONT_LABEL,   kSidStrLblDist);
            emitCell(6U, 205U, 4U, 45U, SID_HPD_FONT_VALUE_R, v);
            emitCell(7U, 254U, 7U, 58U, SID_HPD_FONT_LABEL,   useImpDist ? kSidStrUnitMiles : kSidStrUnitKm);
            break;
        }

        case SID_PAGE_CLOCK_TEMP: {
            char tm[12], out[16];
            if (st.rtcHour >= 0 && st.rtcMin >= 0) {
                int hh = st.rtcHour;
                if (!clock24h) { hh %= 12; if (hh == 0) hh = 12; }
                snprintf(tm, sizeof(tm), "%d:%02d", hh, static_cast<int>(st.rtcMin));
            } else {
                snprintf(tm, sizeof(tm), "--:--");
            }
            if (st.ambientC > -60) {
                snprintf(out, sizeof(out), "OUT %d%s", useTempF ? cToF(st.ambientC) : st.ambientC,
                         useTempF ? kSidStrUnitDegF : kSidStrUnitDegC);
            } else {
                snprintf(out, sizeof(out), "OUT --");
            }
            emitCell(5U, 142U, 7U, 54U,  SID_HPD_FONT_LABEL, "TIME");
            emitCell(6U, 198U, 4U, 66U,  SID_HPD_FONT_VALUE, tm);
            emitCell(7U, 268U, 7U, 110U, SID_HPD_FONT_LABEL, out);
            break;
        }

        case SID_PAGE_BOOST_ENGINE: {
            char v[16], u[24];
            snprintf(v, sizeof(v), "%+.1f", st.boostPsi);
            snprintf(u, sizeof(u), "PSI %u RPM", static_cast<unsigned>(st.rpm));
            emitCell(5U, 142U, 7U, 60U,  SID_HPD_FONT_LABEL,   "BOOST");
            emitCell(6U, 205U, 4U, 56U,  SID_HPD_FONT_VALUE_R, v);
            emitCell(7U, 264U, 7U, 114U, SID_HPD_FONT_LABEL,   u);
            break;
        }

        case SID_PAGE_BATT_BUS: {
            char v[16], u[24];
            if (st.batteryMv > 1000U) snprintf(v, sizeof(v), "%.1f", static_cast<float>(st.batteryMv) / 1000.0f);
            else                      snprintf(v, sizeof(v), "--.-");
            snprintf(u, sizeof(u), "V  P:%s I:%s", (st.c1LinkOk && st.pbusOk) ? "LIVE" : "--",
                     (st.c2LinkOk && st.ibusOk) ? "LIVE" : "--");
            emitCell(5U, 142U, 7U, 60U,  SID_HPD_FONT_LABEL,   "BATT");
            emitCell(6U, 205U, 4U, 50U,  SID_HPD_FONT_VALUE_R, v);
            emitCell(7U, 258U, 7U, 120U, SID_HPD_FONT_LABEL,   u);
            break;
        }

        case SID_PAGE_SPEED_TRIP: {
            char v[16], u[24];
            const float spd  = useImpDist ? st.speedMph : (static_cast<float>(st.speedKph10) * 0.1f);
            const float dist = useImpDist ? st.tripMiles : (st.tripMiles * 1.60934f);
            snprintf(v, sizeof(v), "%.0f", spd);
            snprintf(u, sizeof(u), "%s T%.1f", useImpDist ? kSidStrUnitMph : kSidStrUnitKph, dist);
            emitCell(5U, 142U, 7U, 60U,  SID_HPD_FONT_LABEL,   "SPEED");
            emitCell(6U, 205U, 4U, 45U,  SID_HPD_FONT_VALUE_R, v);
            emitCell(7U, 254U, 7U, 124U, SID_HPD_FONT_LABEL,   u);
            break;
        }

        case ICM_SID_PAGE_DATE:
        default: {
            const uint8_t dow = sidDayOfWeekCalc(st.rtcYear, st.rtcMonth, st.rtcDay);
            const uint8_t monIdx = (st.rtcMonth >= 1U && st.rtcMonth <= 12U) ? static_cast<uint8_t>(st.rtcMonth - 1U) : 0U;
            char dm[20];
            snprintf(dm, sizeof(dm), "%2u %s", static_cast<unsigned>(st.rtcDay), kSidMonths[monIdx]);
            emitCell(5U, 142U, 7U, 60U, SID_HPD_FONT_LABEL, kSidStrLblDate);
            emitCell(6U, 209U, 6U, 39U, SID_HPD_FONT_VALUE, kSidWeekdays[dow]);
            emitCell(7U, 255U, 6U, 64U, SID_HPD_FONT_VALUE, dm);
            break;
        }
    }

    // Middle row (y=28): CLT + Battery Voltage + Outside Temp (honoring useTempF)
    char cltCell[20], vbatOutCell[32], vbatPart[12], outPart[16];
    if (st.coolantC > -60) {
        snprintf(cltCell, sizeof(cltCell), "CLT %d%s",
                 useTempF ? cToF(st.coolantC) : st.coolantC,
                 useTempF ? kSidStrUnitDegF : kSidStrUnitDegC);
    } else {
        snprintf(cltCell, sizeof(cltCell), "CLT --%s", useTempF ? kSidStrUnitDegF : kSidStrUnitDegC);
    }
    if (st.batteryMv > 1000U) {
        snprintf(vbatPart, sizeof(vbatPart), "%.1fV", static_cast<float>(st.batteryMv) / 1000.0f);
    } else {
        snprintf(vbatPart, sizeof(vbatPart), "--.-V");
    }
    if (st.ambientC > -60) {
        snprintf(outPart, sizeof(outPart), "OUT %d%s",
                 useTempF ? cToF(st.ambientC) : st.ambientC,
                 useTempF ? kSidStrUnitDegF : kSidStrUnitDegC);
    } else {
        snprintf(outPart, sizeof(outPart), "OUT --%s", useTempF ? kSidStrUnitDegF : kSidStrUnitDegC);
    }
    snprintf(vbatOutCell, sizeof(vbatOutCell), "%s  %s", vbatPart, outPart);

    emitCell(9U,  142U, 28U,  82U, SID_HPD_FONT_LABEL, cltCell);
    emitCell(10U, 226U, 28U, 154U, SID_HPD_FONT_LABEL, vbatOutCell);

    // Bottom row (y=50, Font 0 h=11 -> 61 <= 63, zero clipping)
    char tripRow[32];
    const float tripDist = useImpDist ? st.tripMiles : (st.tripMiles * 1.60934f);
    snprintf(tripRow, sizeof(tripRow), "TRIP %.1f %s",
             tripDist, useImpDist ? "MI" : "KM");
    emitCell(11U, 142U, 50U, 238U, SID_HPD_FONT_SMALL, tripRow);
}
} // namespace

void sidRenderPagePreviewFb(uint8_t pageId,
                            const CustomSidConfig& cfg,
                            const VehicleStateSnapshot& rawSt,
                            bool useImpDist, bool useTempF, bool clock24h,
                            uint8_t outGreenFb[SID_PANEL_GREEN_BYTES],
                            uint8_t speedWarnMph,
                            bool speedWarnEnabled) {
    if (!outGreenFb) return;
    if (pageId == SID_PAGE_CUSTOM) {
        customSidRenderPreviewFb(cfg, rawSt, useImpDist, clock24h, outGreenFb, useTempF ? 1 : 0);
        return;
    }

    memset(outGreenFb, 0, SID_PANEL_GREEN_BYTES);
    VehicleStateSnapshot st = rawSt;
    st.tempUnitF = useTempF;
    sidPopulateBenchSampleIfIdle(st);

    sidDrawLeftClockToFb(st, clock24h, outGreenFb);
    sidEmitStandardPageCells(pageId, st, useImpDist, useTempF, clock24h, 0.0f,
                             speedWarnMph, speedWarnEnabled,
                             [&](uint8_t /*slot*/, uint16_t x, uint8_t y, uint8_t w, uint8_t font, const char* txt) {
                                 if (txt && txt[0] != '\0') {
                                     sidFbDrawText(outGreenFb, SID_PANEL_GREEN_W, SID_PANEL_GREEN_H,
                                                   static_cast<int>(x), static_cast<int>(y), static_cast<int>(w),
                                                   font, 0x00U, txt);
                                 }
                             });
}

namespace {

DtcEntry* s_sidDtcSnap = nullptr;

int centeredX64(uint8_t fontId, const char* txt) {
    const int pxW = static_cast<int>(sidFbMeasureText(fontId, txt));
    return (pxW >= static_cast<int>(SID_PANEL_ORANGE_W))
               ? 0
               : ((static_cast<int>(SID_PANEL_ORANGE_W) - pxW) / 2);
}

void toUpperCopy(const char* src, char* dst, size_t cap) {
    if (!dst || cap == 0U) return;
    size_t i = 0U;
    if (src) {
        while (src[i] && (i + 1U) < cap) {
            dst[i] = static_cast<char>(toupper(static_cast<unsigned char>(src[i])));
            i++;
        }
    }
    dst[i] = '\0';
}

} // namespace

void SidRenderer::init() {
    memset(greenFb_, 0, sizeof(greenFb_));
    memset(prevGreenFb_, 0xFF, sizeof(prevGreenFb_));
    memset(orangeFb_, 0, sizeof(orangeFb_));
    memset(prevOrangeFb_, 0xFF, sizeof(prevOrangeFb_));
    memset(cells_, 0, sizeof(cells_));
    memset(sentCells_, 0, sizeof(sentCells_));
    memset(faultActive_, 0, sizeof(faultActive_));
    memset(faultAcked_, 0, sizeof(faultAcked_));
    memset(warnQueue_, 0, sizeof(warnQueue_));

    activePage_            = SID_DEFAULT_PAGE % ICM_SID_PAGE_COUNT;
    customSidLoadNvs();
    speedWarnMph_          = SID_SPEED_WARN_MPH_DEF;
    speedWarnEnabled_      = (SID_SPEED_WARN_ENABLED_DEF != 0);
    layoutId_              = 1U;
    lastLayoutTag_         = 0xFFU;
    ctrlDirty_             = true;
    cellDirtyMask_         = 0x0FFFU;
    dirtyGreenMask_        = (1ULL << GREEN_TILES) - 1ULL;
    dirtyOrangeMask_       = 0xFFU;
    lastRenderMs_          = 0U;
    lastPktTxMs_           = 0U;
    lastCtrlTxMs_          = 0U;
    cltHot170_             = false;
    hotWarn390_            = false;
    oilLow170_             = false;
    airbagWarn090_         = false;
    engMalf091_            = false;
    limPerf091_            = false;
    battNoChg091_          = false;
    parkBrake300_          = false;
    espFault210_           = false;
    espFault2F0_           = false;
    keyNotAcc060_          = false;
    keyNotAcc480_          = false;
    localDoorMask490_      = 0U;

    pwrState_              = SID_PWR_ACTIVE;
    pwrStateStartMs_       = 0U;
    noKeyAwakeUntilMs_     = 0U;
    sleepHoldoffUntilMs_   = 0U;
    postWakeSettleAtMs_    = 0U;
    pendingForceReinit_    = false;
    prevKeyPresent_        = false;
    prevToolOverride_      = false;
    prevDoorsLocked_       = false;
    prevIbusOk_            = false;
    lastC2RxFramesSeen_    = 0U;
    lastIbusTrafficMs_     = 0U;
    ibusQuietWhileSleep_   = false;
    userWakePulseReq_      = false;
    uiQscanOpen_           = false;
    uiTech2Modal_          = false;
    uiFlasherOpen_         = false;
    ibusFlashFrozen_       = false;
    lastFlashState_        = 0xFFU;
    lastFlashPct5_         = 0xFFU;
    lastTech2SentTemp_     = -999;
    lastTech2TempTxMs_     = 0U;
    prevDtcActiveOp_       = false;
    qscanResultUntilMs_    = 0U;
    qscanPostStartMs_      = 0U;
    speedBelowWarnSinceMs_ = 0U;
    speedAboveWarnSinceMs_ = 0U;
    prevRenderedIconId_    = 0xFFU;
    prevRenderedDoorMask_  = 0xFFU;
    lastUserCfgGen_        = 0U;
}

void SidRenderer::invalidateAllSidState() {
    memset(prevGreenFb_, 0xFF, sizeof(prevGreenFb_));
    memset(prevOrangeFb_, 0xFF, sizeof(prevOrangeFb_));
    memset(sentCells_, 0, sizeof(sentCells_));
    layoutId_++;
    if (layoutId_ == 0U) layoutId_ = 1U;
    lastLayoutTag_ = 0xFFU;
    cellDirtyMask_ = 0x0FFFU;
    for (uint8_t i = 0; i < MAX_CELLS; i++) {
        if (cells_[i].active) {
            cellDirtyMask_ |= static_cast<uint16_t>(1U << i);
        }
    }
    dirtyGreenMask_  = (1ULL << GREEN_TILES) - 1ULL;
    dirtyOrangeMask_ = 0xFFU;
    ctrl_.frame_gen++;
    ctrlDirty_       = true;
    lastCtrlTxMs_    = 0U;
    lastPktTxMs_     = 0U;
}

void SidRenderer::setFault(uint8_t warnId, bool active) {
    if (warnId >= SID_CC_COUNT) return;
    if (active && !faultActive_[warnId]) {
        faultActive_[warnId] = true;
        faultAcked_[warnId]  = false;
    } else if (!active && faultActive_[warnId]) {
        faultActive_[warnId] = false;
        faultAcked_[warnId]  = false;
    }
}

void SidRenderer::clearAllFaultsOnSleep() {
    for (uint8_t i = 0; i < SID_CC_COUNT; i++) {
        faultActive_[i] = false;
        faultAcked_[i]  = false;
    }
    activeWarnCount_       = 0U;
    displayedWarnId_       = 0xFFU;
    ignWasOn_              = false;
    engineRunning_         = false;
    cltHot170_             = false;
    hotWarn390_            = false;
    oilLow170_             = false;
    airbagWarn090_         = false;
    engMalf091_            = false;
    limPerf091_            = false;
    battNoChg091_          = false;
    parkBrake300_          = false;
    espFault210_           = false;
    espFault2F0_           = false;
    keyNotAcc060_          = false;
    keyNotAcc480_          = false;
    localDoorMask490_      = 0U;
    startupCheckMs_        = 0U;
    speedWarnTripped_      = false;
    speedBelowWarnSinceMs_ = 0U;
    speedAboveWarnSinceMs_ = 0U;
    paused_                = false;
    overTempCoolant_       = false;
    overTempIat_           = false;
    uiOilPressAlert_       = false;
    uiCoolantLow_          = false;
    overTempAtf_           = false;
    transHot320_           = false;
    overTempCoolantF_      = 0;
    overTempIatF_          = 0;
    overTempAtfF_          = 0;
}

void SidRenderer::refreshGatedFaults(uint32_t nowMs) {
    const bool srsSettled = ignWasOn_ && (startupCheckMs_ > 0U) && (icm_elapsed_ms(nowMs, startupCheckMs_) >= 1200UL);
    setFault(CC_AIRBAG_MALFUNC,   srsSettled && airbagWarn090_);
    setFault(CC_PARKING_BRAKE,    ignWasOn_ && parkBrake300_);
    setFault(CC_ENGINE_MALFUNC,   engineRunning_ && engMalf091_);
    setFault(CC_LIMITED_PERF,     engineRunning_ && limPerf091_);
    setFault(CC_BATTERY_NO_CHG,   engineRunning_ && battNoChg091_);
    setFault(CC_OIL_PRESS_LOW,    uiOilPressAlert_ || (engineRunning_ && oilLow170_));
    setFault(CC_HOT_ENGINE,       overTempCoolant_ || overTempIat_ || cltHot170_ || (ignWasOn_ && hotWarn390_));
    setFault(CC_GEARBOX_HOT,      overTempAtf_ || transHot320_);
    if (uiCoolantLow_) {
        setFault(CC_COOLANT_LOW, true);
    }
    setFault(CC_ESP_FAILURE,      espFault2F0_ || (ignWasOn_ && espFault210_));
    setFault(CC_KEY_NOT_ACCEPTED, keyNotAcc060_ || keyNotAcc480_);
}

void SidRenderer::onCanRecord(const CanLogRecord& rec, uint32_t nowMs) {
    const uint8_t* d   = rec.data;
    const uint8_t  dlc = rec.dlc;

    if (rec.bus_id == ICM_BUS_PBUS) {
        switch (rec.can_id) {
            case 0x2F0U:
                if (dlc >= 3U) {
                    setFault(CC_TCS_FAILURE,   (d[0] & 0x02U) != 0U);
                    setFault(CC_BRAKE_MALFUNC, (d[1] & 0x20U) != 0U);
                    espFault2F0_ = (d[2] & 0x20U) != 0U;
                    refreshGatedFaults(nowMs);
                }
                break;

            case 0x320U:
                if (dlc >= 4U) {
                    transHot320_ = (d[3] & 0x01U) != 0U;
                    setFault(CC_GEARBOX_HOT, overTempAtf_ || transHot320_);
                }
                break;

            default:
                break;
        }
        return;
    }

    if (rec.bus_id != ICM_BUS_IBUS) return;

    switch (rec.can_id) {
        case 0x060U:
            if (dlc >= 2U) {
                const bool ignOn   = (d[0] != 0x00U || d[1] != 0x00U) && ((d[1] & 0xC0U) != 0U);
                const bool prevIgn = ignWasOn_;
                if (d[0] == 0x00U && d[1] == 0x00U) {
                    clearAllFaultsOnSleep();
                    break;
                }
                if (ignOn && !ignWasOn_) {
                    ignWasOn_       = true;
                    startupCheckMs_ = nowMs;
                    memset(faultAcked_, 0, sizeof(faultAcked_));
                } else if (!ignOn) {
                    ignWasOn_ = false;
                }
                keyNotAcc060_ = (d[1] & 0x10U) != 0U;
                if (ignWasOn_ != prevIgn || keyNotAcc060_ != faultActive_[CC_KEY_NOT_ACCEPTED]) {
                    refreshGatedFaults(nowMs);
                }
            }
            break;

        case 0x070U:
            if (dlc >= 1U) {
                setFault(CC_ABS_MALFUNC, ignWasOn_ && ((d[0] & 0xA0U) == 0xA0U));
            }
            break;

        case 0x090U:
            if (dlc >= 1U) {
                airbagWarn090_ = (d[0] & 0x40U) != 0U;
                refreshGatedFaults(nowMs);
            }
            break;

        case 0x091U:
            if (dlc >= 2U) {
                engMalf091_   = (((d[0] >> 2) & 0x03U) == 1U);
                limPerf091_   = (d[1] & 0x02U) != 0U;
                battNoChg091_ = (d[1] & 0x10U) != 0U;
                refreshGatedFaults(nowMs);
            }
            if (dlc >= 4U) {
                const uint8_t scl = static_cast<uint8_t>((d[3] >> 5) & 0x07U);
                setFault(CC_STEER_LOCKED,    scl == 1U);
                setFault(CC_STEER_LOCK_MALF, scl == 2U);
            }
            break;

        case 0x108U:
            if (dlc >= 1U) {
                engineRunning_ = (d[0] & 0x01U) != 0U;
                refreshGatedFaults(nowMs);
            }
            break;

        case 0x160U:
            if (dlc >= 1U) {
                setFault(CC_GEARBOX_MALFUNC, (d[0] & 0x11U) != 0U);
            }
            break;

        case 0x170U:
            if (dlc >= 2U) {
                const int16_t clt = static_cast<int16_t>(d[1]) - 40;
                cltHot170_ = (d[1] > 0U && d[1] < 240U) && (clt >= 118);
                oilLow170_ = (d[0] & 0x01U) != 0U;
                refreshGatedFaults(nowMs);
            }
            if (dlc >= 3U && d[2] == 0xFFU) {
                setFault(CC_TIME_FOR_SERVICE, false);
            }
            break;

        case 0x183U:
            if (dlc >= 1U) {
                const bool active = ((d[0] & 0xC0U) == 0x40U) && ((d[0] & 0x20U) != 0U);
                setFault(CC_SPA_MALFUNC, active && ((d[0] & 0x1CU) == 0x1CU));
            }
            break;

        case 0x210U:
            if (dlc >= 1U) {
                const uint8_t espInd = static_cast<uint8_t>((d[0] >> 5) & 0x03U);
                espFault210_ = (espInd == 2U);
                refreshGatedFaults(nowMs);
            }
            if (dlc >= 5U) {
                setFault(CC_BRAKE_FLUID_LOW, ignWasOn_ && ((d[4] & 0x02U) != 0U));
            }
            if (dlc >= 6U) {
                rhdMode_ = (d[5] & 0x80U) != 0U;
                setFault(CC_COOLANT_LOW, ignWasOn_ && ((d[5] & 0x40U) != 0U));
            }
            break;

        case 0x300U:
            if (dlc >= 2U) {
                parkBrake300_ = (d[1] & 0x08U) != 0U;
                refreshGatedFaults(nowMs);
            }
            if (dlc >= 4U) {
                setFault(CC_CHMSL_FAIL, (d[3] & 0x80U) != 0U);
            }
            break;

        case 0x370U:
            if (dlc >= 3U) {
                setFault(CC_LEFT_LOW_BEAM,  (d[2] & 0x80U) != 0U);
                setFault(CC_LEFT_HIGH_BEAM, (d[2] & 0x40U) != 0U);
                setFault(CC_REAR_FOG_FAIL,  (d[2] & 0x20U) != 0U);
                setFault(CC_LEFT_F_TURN,    (d[2] & 0x10U) != 0U);
                setFault(CC_RIGHT_F_TURN,   (d[2] & 0x08U) != 0U);
                setFault(CC_LEFT_BRAKE_LT,  (d[2] & 0x04U) != 0U);
                setFault(CC_LEFT_REAR_POS,  (d[2] & 0x02U) != 0U);
                setFault(CC_RIGHT_REAR_POS, (d[2] & 0x01U) != 0U);
            }
            break;

        case 0x380U:
            if (dlc >= 3U) {
                setFault(CC_REMOTE_BATT_LOW, (d[2] & 0x40U) != 0U);
            }
            break;

        case 0x390U:
            if (dlc >= 1U) {
                hotWarn390_ = (d[0] & 0x02U) != 0U;
                setFault(CC_WASHER_LOW, (d[0] & 0x01U) != 0U);
                refreshGatedFaults(nowMs);
            }
            break;

        case 0x440U:
            if (dlc >= 2U) {
                setFault(CC_TIME_FOR_SERVICE, (d[1] & 0x08U) != 0U);
            }
            break;

        case 0x480U:
            if (dlc >= 1U) {
                keyNotAcc480_ = (d[0] & 0x01U) != 0U;
                refreshGatedFaults(nowMs);
            }
            break;

        case 0x490U:
            if (dlc >= 2U) {
                uint8_t m = 0U;
                const bool drvOpen  = ((d[0] & 0x80U) == 0U) && (((d[1] >> 6) & 0x03U) == 2U);
                const bool passOpen = ((d[0] & 0x40U) == 0U) && (((d[1] >> 4) & 0x03U) == 2U);
                const bool rlOpen   = ((d[0] & 0x20U) == 0U) && (((d[1] >> 2) & 0x03U) == 2U);
                const bool rrOpen   = ((d[0] & 0x10U) == 0U) && ((d[1] & 0x03U) == 2U);
                const bool trkOpen  = ((d[0] & 0x08U) == 0U) && ((d[0] & 0x03U) == 2U);
                if (rhdMode_) {
                    if (passOpen) m |= 0x01U;
                    if (drvOpen)  m |= 0x02U;
                } else {
                    if (drvOpen)  m |= 0x01U;
                    if (passOpen) m |= 0x02U;
                }
                if (rlOpen)  m |= 0x04U;
                if (rrOpen)  m |= 0x08U;
                if (trkOpen) m |= 0x10U;
                localDoorMask490_ = m;
                setFault(CC_CLOSE_DOORS, ((localDoorMask490_ & 0x0FU) != 0U) && engineRunning_);
                setFault(CC_CLOSE_TRUNK, ((localDoorMask490_ & 0x10U) != 0U) && engineRunning_);
            }
            break;

        case 0x530U:
            if (dlc >= 7U) {
                setFault(CC_TPMS_SYS_FAIL, (d[6] & 0x80U) != 0U);
                const uint8_t fl = static_cast<uint8_t>((d[0] >> 4) & 0x07U);
                const uint8_t fr = static_cast<uint8_t>(d[0] & 0x07U);
                const uint8_t rl = static_cast<uint8_t>((d[1] >> 4) & 0x07U);
                const uint8_t rr = static_cast<uint8_t>(d[1] & 0x07U);
                setFault(CC_TPMS_LOW_FL, fl == 2U || fl == 3U);
                setFault(CC_TPMS_LOW_FR, fr == 2U || fr == 3U);
                setFault(CC_TPMS_LOW_RL, rl == 2U || rl == 3U);
                setFault(CC_TPMS_LOW_RR, rr == 2U || rr == 3U);
            }
            break;

        case 0x532U:
            if (dlc >= 1U) {
                setFault(CC_THEFT_PROT_FAIL, (d[0] & 0x10U) != 0U);
                setFault(CC_ALARM_TRIGGERED, (d[0] & 0x08U) != 0U);
            }
            break;

        default:
            break;
    }
}

void SidRenderer::setPage(uint8_t pageIdx) {
    activePage_       = static_cast<uint8_t>(pageIdx % SID_PAGE_TOTAL);
    userWakePulseReq_ = true;
}

void SidRenderer::nextPage() {
    if (activePage_ == SID_PAGE_CUSTOM) {
        // Exclusive CUSTOM lock: physical SID stays locked to CUSTOM screen
        userWakePulseReq_ = true;
        return;
    }
    activePage_       = static_cast<uint8_t>((activePage_ + 1U) % SID_PAGE_STD_COUNT);
    userWakePulseReq_ = true;
}

void SidRenderer::prevPage() {
    if (activePage_ == SID_PAGE_CUSTOM) {
        // Exclusive CUSTOM lock: physical SID stays locked to CUSTOM screen
        userWakePulseReq_ = true;
        return;
    }
    activePage_ = (activePage_ == 0U || activePage_ >= SID_PAGE_STD_COUNT)
                      ? static_cast<uint8_t>(SID_PAGE_STD_COUNT - 1U)
                      : static_cast<uint8_t>(activePage_ - 1U);
    userWakePulseReq_ = true;
}

void SidRenderer::setSpeedWarn(uint8_t mph) {
    if (mph < 20U) mph = 20U;
    if (mph > 150U) mph = 150U;
    speedWarnMph_     = mph;
    userWakePulseReq_ = true;
}

void SidRenderer::setSpeedWarnEnabled(bool enabled) {
    speedWarnEnabled_ = enabled;
    if (!speedWarnEnabled_) {
        speedWarnTripped_      = false;
        speedBelowWarnSinceMs_ = 0U;
    }
    userWakePulseReq_ = true;
}

void SidRenderer::toggleSpeedWarnEnabled() {
    setSpeedWarnEnabled(!speedWarnEnabled_);
}

void SidRenderer::adjustSpeedWarn(int8_t deltaMph) {
    int next = static_cast<int>(speedWarnMph_) + static_cast<int>(deltaMph);
    if (next < 20) next = 150;
    if (next > 150) next = 20;
    speedWarnMph_     = static_cast<uint8_t>(next);
    userWakePulseReq_ = true;
}

void SidRenderer::forceImmediateRefresh(VehicleStateSnapshot& st, IcmRouter* router, uint32_t nowMs) {
    userWakePulseReq_ = true;
    lastRenderMs_     = nowMs;
    lastPktTxMs_      = 0U;
    rebuildScene(st, nowMs);
    diffFramebuffers();
    if (st.c2LinkOk && st.c1LinkOk && !ibusFlashFrozen_) {
        serviceTx(router, nowMs);
    }

    st.sidPage             = activePage_;
    st.sidSpeedWarnMph     = speedWarnMph_;
    st.sidSpeedWarnEnabled = speedWarnEnabled_;
    st.sidWarnCount        = activeWarnCount_;
    st.sidIconId           = ctrl_.icon_id;
    formatSummary(st.sidSummary, sizeof(st.sidSummary));
}

void SidRenderer::onClearPressed(uint32_t nowMs) {
    (void)nowMs;
    userWakePulseReq_ = true;
    if (activeWarnCount_ > 0U && displayedWarnId_ < SID_CC_COUNT) {
        faultAcked_[displayedWarnId_] = true;
    } else if (speedWarnTripped_) {
        speedWarnTripped_      = false;
        speedBelowWarnSinceMs_ = 0U;
    }
}

void SidRenderer::onClearAllPressed(uint32_t nowMs) {
    (void)nowMs;
    userWakePulseReq_ = true;
    for (uint8_t i = 0U; i < SID_CC_COUNT; ++i) {
        if (faultActive_[i]) {
            faultAcked_[i] = true;
        }
    }
    speedWarnTripped_      = false;
    speedBelowWarnSinceMs_ = 0U;
    updateCheckQueue();
    ctrlDirty_   = true;
    lastPktTxMs_ = 0U;
}

void SidRenderer::onSelectPressed(uint32_t nowMs) {
    (void)nowMs;
    userWakePulseReq_ = true;
    if (activeWarnCount_ > 0U && displayedWarnId_ < SID_CC_COUNT) {
        faultAcked_[displayedWarnId_] = true;
    } else if (activePage_ == ICM_SID_PAGE_SPEED_WARN) {
        toggleSpeedWarnEnabled();
    }
    lastPktTxMs_ = 0U;
}

void SidRenderer::onWakeRequest(uint32_t nowMs) {
    (void)nowMs;
    userWakePulseReq_ = true;
    ctrlDirty_        = true;
    lastPktTxMs_      = 0U;
}

void SidRenderer::onTripReset(uint32_t nowMs) {
    tripHours_     = 0.0f;
    tripClearedMs_ = nowMs;
}

void SidRenderer::syncUiPrefs(uint8_t audioSrc, bool clock24h, bool nightPanel,
                              uint8_t manualBrt, uint8_t unitModeIdx, bool sidFade,
                              bool tempUnitF) {
    audioSrc_     = static_cast<uint8_t>(audioSrc % 4U);
    clock24h_     = clock24h;
    uiNightPanel_ = nightPanel;
    uiManualBrt_  = manualBrt;
    unitModeIdx_  = unitModeIdx;
    tempUnitF_    = tempUnitF;
    if (sidFadeEnabled_ != sidFade) {
        sidFadeEnabled_ = sidFade;
        ctrlDirty_      = true;
    }
}

void SidRenderer::setOverTempAlert(bool coolantHot, bool iatHot, int16_t coolantF, int16_t iatF) {
    uint8_t flg = 0U;
    if (coolantHot) flg |= SID_OT_FLG_COOLANT;
    if (iatHot)     flg |= SID_OT_FLG_IAT;
    setVehicleAlertFlags(flg, coolantF, iatF, overTempAtfF_);
}

void SidRenderer::setVehicleAlertFlags(uint8_t alertFlags, int16_t coolantF, int16_t iatF, int16_t atfF) {
    const bool nextClt = (alertFlags & SID_OT_FLG_COOLANT) != 0U;
    const bool nextIat = (alertFlags & SID_OT_FLG_IAT) != 0U;
    const bool nextOil = (alertFlags & SID_OT_FLG_OIL_PRESS) != 0U;
    const bool nextLvl = (alertFlags & SID_OT_FLG_COOLANT_LVL) != 0U;
    const bool nextAtf = (alertFlags & SID_OT_FLG_ATF) != 0U;

    const bool newHot = (nextClt && !overTempCoolant_) || (nextIat && !overTempIat_);
    const bool newOil = nextOil && !uiOilPressAlert_;
    const bool newLvl = nextLvl && !uiCoolantLow_;
    const bool newAtf = nextAtf && !overTempAtf_;
    const bool lostLvl = !nextLvl && uiCoolantLow_;

    overTempCoolant_  = nextClt;
    overTempIat_      = nextIat;
    uiOilPressAlert_  = nextOil;
    uiCoolantLow_     = nextLvl;
    overTempAtf_      = nextAtf;
    overTempCoolantF_ = coolantF;
    overTempIatF_     = iatF;
    overTempAtfF_     = atfF;

    if (lostLvl) {
        setFault(CC_COOLANT_LOW, false);
    }
    refreshGatedFaults(millis());
    if (newHot) faultAcked_[CC_HOT_ENGINE]    = false;
    if (newOil) faultAcked_[CC_OIL_PRESS_LOW] = false;
    if (newLvl) faultAcked_[CC_COOLANT_LOW]   = false;
    if (newAtf) faultAcked_[CC_GEARBOX_HOT]   = false;
    if (newHot || newOil || newLvl || newAtf) {
        updateCheckQueue();
        userWakePulseReq_ = true;
        ctrlDirty_        = true;
        lastPktTxMs_      = 0U;
    }
}

void SidRenderer::setUiOverrides(bool qscanOpen, bool tech2Modal, bool flasherOpen) {
    uiQscanOpen_   = qscanOpen;
    uiTech2Modal_  = tech2Modal;
    uiFlasherOpen_ = flasherOpen;
}

void SidRenderer::setPaused(bool paused) {
    if (paused_ == paused) return;
    paused_ = paused;
    if (paused_) {
        cellDirtyMask_   = 0U;
        dirtyGreenMask_  = 0ULL;
        dirtyOrangeMask_ = 0U;
    } else {
        invalidateAllSidState();
    }
}

void SidRenderer::onPeerReconnect() {
    prevPeerOnline_    = false;
    ctrlDirty_         = true;
    lastCtrlTxMs_      = 0U;
    lastCtrlAttemptMs_ = 0U;
    invalidateAllSidState();
}

void SidRenderer::restoreAfterStandalone(bool wasCarAwake, uint8_t powerMode, uint32_t nowMs) {
    (void)powerMode;   // live powerMode / ign060Word re-sync from C6 telemetry within ~100 ms
    seenCarAwake_     = true;    // never treat a soft return as a bench cold boot
    prevKeyPresent_   = false;   // no synthetic key-out edge before the first C6 power frame
    prevIbusOk_       = false;
    lastIbusTrafficMs_ = 0U;
    if (wasCarAwake) {
        // Car was awake: stay ACTIVE; the no-key window bridges the telemetry gap. A real
        // key-in clears it, a real key-out then runs the normal 3 s turtle shutdown.
        pwrState_          = SID_PWR_ACTIVE;
        pwrStateStartMs_   = nowMs;
        noKeyAwakeUntilMs_ = (nowMs + SID_NOKEY_WAKE_MS) | 1UL;
        ibusDownSinceMs_   = 0U;
        pendingForceReinit_ = true;
        postWakeSettleAtMs_ = (nowMs + SID_POST_WAKE_SETTLE) | 1UL;
        invalidateAllSidState();
    } else {
        // Car was asleep: stay SLEEPING (no wake pulse); key-in / door / fresh bus wake revive it.
        pwrState_           = SID_PWR_SLEEPING;
        pwrStateStartMs_    = nowMs;
        noKeyAwakeUntilMs_  = 0U;
        sleepHoldoffUntilMs_ = 0U;
        ibusDownSinceMs_    = nowMs | 1UL;
        ibusQuietWhileSleep_ = true;
    }
}

void SidRenderer::updateCheckQueue() {
    activeWarnCount_ = 0U;
    for (uint8_t prio = 0; prio <= 2U; prio++) {
        for (uint8_t i = 0; i < SID_CC_COUNT; i++) {
            if (faultActive_[i] && !faultAcked_[i] && kSidCheckWarns[i].priority == prio) {
                warnQueue_[activeWarnCount_++] = i;
            }
        }
    }
    displayedWarnId_ = (activeWarnCount_ > 0U) ? warnQueue_[0] : 0xFFU;
}

uint8_t SidRenderer::computeGreenBrt(const VehicleStateSnapshot& st) const {
    if (overTempCoolant_ || overTempIat_) {
        return SID_HPD_BRT_GREEN_MAX;
    }
    const uint16_t scaled = (static_cast<uint16_t>(st.instBrt) * static_cast<uint16_t>(uiManualBrt_)) / 255U;
    const bool night = st.c2LinkOk
        ? (st.nightPanel || ((st.statusBits & ICM_TEL_NIGHT_PANEL) != 0U))
        : uiNightPanel_;
    uint8_t eff = static_cast<uint8_t>(constrain(static_cast<int>(scaled), 24, 255));
    if (night && activeWarnCount_ == 0U) {
        eff = static_cast<uint8_t>(max(20, static_cast<int>(eff) / 2));
    }
    return static_cast<uint8_t>(map(eff, 20, 255, 0x18, SID_HPD_BRT_GREEN_MAX));
}

uint8_t SidRenderer::computeOrangeIdleBrt(uint8_t greenBrt) const {
    const uint8_t lo = 0x18U;
    const uint8_t hi = SID_HPD_BRT_ORANGE_MAX;
    const uint8_t clampedG = (greenBrt < lo) ? lo : ((greenBrt > SID_HPD_BRT_GREEN_MAX) ? SID_HPD_BRT_GREEN_MAX : greenBrt);
    return static_cast<uint8_t>(map(clampedG, 0x18, SID_HPD_BRT_GREEN_MAX, lo, hi));
}

uint8_t SidRenderer::dayOfWeek(uint16_t year, uint8_t month, uint8_t day) {
    static const int t[12] = { 0, 3, 2, 5, 0, 3, 5, 1, 4, 6, 2, 4 };
    int y = static_cast<int>(year);
    int m = static_cast<int>(month);
    int d = static_cast<int>(day);
    if (m < 1 || m > 12) m = 1;
    if (d < 1 || d > 31) d = 1;
    if (m < 3) y -= 1;
    return static_cast<uint8_t>((y + y / 4 - y / 100 + y / 400 + t[m - 1] + d) % 7);
}

void SidRenderer::setCell(uint8_t slot, uint16_t x, uint8_t y, uint8_t w,
                          uint8_t font, uint8_t style, const char* txt) {
    if (slot >= MAX_CELLS) return;
    LogicalCell& c = cells_[slot];
    c.active = (txt != nullptr && txt[0] != '\0');
    c.x      = x;
    c.y      = y;
    c.width  = w;
    c.font   = font;
    c.style  = style;
    if (txt) {
        strncpy(c.text, txt, sizeof(c.text) - 1U);
        c.text[sizeof(c.text) - 1U] = '\0';
    } else {
        c.text[0] = '\0';
    }
}

void SidRenderer::drawCellToFb(const LogicalCell& c) {
    if (!c.active || c.text[0] == '\0') return;
    sidFbDrawText(greenFb_, SID_PANEL_GREEN_W, SID_PANEL_GREEN_H,
                  static_cast<int>(c.x), static_cast<int>(c.y),
                  static_cast<int>(c.width), c.font, c.style, c.text);
}

void SidRenderer::renderClockLeft(const VehicleStateSnapshot& st) {
    char hhStr[8], mmStr[8];
    if (st.rtcHour >= 0 && st.rtcMin >= 0) {
        int h = st.rtcHour;
        if (!clock24h_) {
            h = h % 12;
            if (h == 0) h = 12;
            // Leading space locks colon ':' to exact pixel X=28 for single & double digit hours
            snprintf(hhStr, sizeof(hhStr), "%2d", h);
        } else {
            snprintf(hhStr, sizeof(hhStr), "%02d", h);
        }
        snprintf(mmStr, sizeof(mmStr), "%02d", static_cast<int>(st.rtcMin));
    } else {
        snprintf(hhStr, sizeof(hhStr), "--");
        snprintf(mmStr, sizeof(mmStr), "--");
    }
    setCell(SLOT_CLK_HH,    kSidSlotTimeHour.x,  kSidSlotTimeHour.y,  static_cast<uint8_t>(kSidSlotTimeHour.width),
            kSidSlotTimeHour.font, 0x00U, hhStr);
    setCell(SLOT_CLK_COLON, kSidSlotTimeColon.x, kSidSlotTimeColon.y, static_cast<uint8_t>(kSidSlotTimeColon.width),
            kSidSlotTimeColon.font, 0x00U, kSidSlotTimeColon.text);
    setCell(SLOT_CLK_MM,    kSidSlotTimeMin.x,   kSidSlotTimeMin.y,   static_cast<uint8_t>(kSidSlotTimeMin.width),
            kSidSlotTimeMin.font, 0x00U, mmStr);
    if (!clock24h_ && st.rtcHour >= 0) {
        const SidTextSlotDef& ap = (st.rtcHour >= 12) ? kSidSlotTimePm : kSidSlotTimeAm;
        setCell(SLOT_CLK_AMPM, ap.x, 52U, static_cast<uint8_t>(ap.width), ap.font, 0x00U, ap.text);
    }
}

void SidRenderer::renderOrangeDate(const VehicleStateSnapshot& st, const char* customFmt, bool useImp) {
    sidFbClear(orangeFb_, sizeof(orangeFb_));

    if (customFmt && customFmt[0] == '\0') {
        return;
    }

    if (!customFmt || strcmp(customFmt, "{DATE}") == 0) {
        if (st.rtcYear >= 2020U && st.rtcMonth >= 1U && st.rtcMonth <= 12U && st.rtcDay >= 1U && st.rtcDay <= 31U) {
            const uint8_t dow = dayOfWeek(st.rtcYear, st.rtcMonth, st.rtcDay);
            char wk[8], md[16], yr[8], monUp[8];
            toUpperCopy(kSidWeekdays[dow], wk, sizeof(wk));
            toUpperCopy(kSidMonths[st.rtcMonth - 1U], monUp, sizeof(monUp));
            snprintf(md, sizeof(md), "%s %u", monUp, static_cast<unsigned>(st.rtcDay));
            snprintf(yr, sizeof(yr), "%04u", static_cast<unsigned>(st.rtcYear));

            sidFbDrawText(orangeFb_, SID_PANEL_ORANGE_W, SID_PANEL_ORANGE_H,
                          centeredX64(SID_HPD_FONT_SMALL, wk), 5, 64, SID_HPD_FONT_SMALL, 0x00U, wk);
            sidFbDrawText(orangeFb_, SID_PANEL_ORANGE_W, SID_PANEL_ORANGE_H,
                          centeredX64(SID_HPD_FONT_LABEL, md), 23, 64, SID_HPD_FONT_LABEL, 0x00U, md);
            sidFbDrawText(orangeFb_, SID_PANEL_ORANGE_W, SID_PANEL_ORANGE_H,
                          centeredX64(SID_HPD_FONT_LABEL, yr), 44, 64, SID_HPD_FONT_LABEL, 0x00U, yr);
        } else {
            sidFbDrawText(orangeFb_, SID_PANEL_ORANGE_W, SID_PANEL_ORANGE_H,
                          centeredX64(SID_HPD_FONT_LABEL, "DATE"), 16, 64, SID_HPD_FONT_LABEL, 0x00U, "DATE");
            sidFbDrawText(orangeFb_, SID_PANEL_ORANGE_W, SID_PANEL_ORANGE_H,
                          centeredX64(SID_HPD_FONT_SMALL, "UNSET"), 38, 64, SID_HPD_FONT_SMALL, 0x00U, "UNSET");
        }
        return;
    }

    char line[40]{};
    userSdConfigFormatTokens(customFmt, st, useImp, clock24h_, line, sizeof(line));
    if (line[0] == '\0') return;

    // Split across up to 2 centered lines if wider than 60 px
    if (sidFbMeasureText(SID_HPD_FONT_LABEL, line) <= 62U) {
        sidFbDrawText(orangeFb_, SID_PANEL_ORANGE_W, SID_PANEL_ORANGE_H,
                      centeredX64(SID_HPD_FONT_LABEL, line), 24, 64, SID_HPD_FONT_LABEL, 0x00U, line);
    } else {
        char* sp = strchr(line, ' ');
        if (sp) {
            *sp = '\0';
            const char* l2 = sp + 1;
            while (*l2 == ' ') l2++;
            sidFbDrawText(orangeFb_, SID_PANEL_ORANGE_W, SID_PANEL_ORANGE_H,
                          centeredX64(SID_HPD_FONT_SMALL, line), 16, 64, SID_HPD_FONT_SMALL, 0x00U, line);
            if (*l2) {
                sidFbDrawText(orangeFb_, SID_PANEL_ORANGE_W, SID_PANEL_ORANGE_H,
                              centeredX64(SID_HPD_FONT_SMALL, l2), 36, 64, SID_HPD_FONT_SMALL, 0x00U, l2);
            }
        } else {
            sidFbDrawText(orangeFb_, SID_PANEL_ORANGE_W, SID_PANEL_ORANGE_H,
                          centeredX64(SID_HPD_FONT_SMALL, line), 26, 64, SID_HPD_FONT_SMALL, 0x00U, line);
        }
    }
}

void SidRenderer::updatePowerStateMachine(const VehicleStateSnapshot& st,
                                          uint8_t effDoorMask,
                                          bool toolOverride,
                                          uint32_t nowMs) {
    const bool keyPresent = (st.powerMode != ICM_PWR_SLEEP_OFF) || (st.ign060Word != 0U) || (st.rpm > 0U);
    if (keyPresent) {
        seenCarAwake_ = true;
    }
    const bool doorsLocked = st.c2LinkOk && ((st.dashFbFlags & ICM_DFB_DOORS_LOCKED) != 0U);
    const bool unlockEdge  = prevDoorsLocked_ && !doorsLocked;
    const bool lockEdge    = !prevDoorsLocked_ && doorsLocked;
    const bool ibusFrameEdge = st.c2LinkOk && (st.c2RxFrames != lastC2RxFramesSeen_);
    if (ibusFrameEdge) {
        lastC2RxFramesSeen_ = st.c2RxFrames;
        lastIbusTrafficMs_  = nowMs;
        ibusQuietWhileSleep_= false;
    } else if (pwrState_ == SID_PWR_SLEEPING || pwrState_ == SID_PWR_SLEEP_HOLDOFF) {
        if (!st.ibusOk || lastIbusTrafficMs_ == 0U || (nowMs - lastIbusTrafficMs_) >= 1200UL) {
            ibusQuietWhileSleep_ = true;
        }
    }

    const bool ibusRisingWake = (!prevIbusOk_ && st.ibusOk);
    // "Fresh" I-Bus wake = bus was genuinely asleep (silent >= 3 s) and traffic resumed. Trailing
    // lock/chime/NM frames during bus shutdown can no longer bounce a sleeping SID back awake.
    bool freshBusWake = false;
    if (!st.ibusOk) {
        if (ibusDownSinceMs_ == 0U) ibusDownSinceMs_ = nowMs | 1UL;
    } else {
        freshBusWake = ibusRisingWake && (ibusDownSinceMs_ != 0U) &&
                       ((nowMs - ibusDownSinceMs_) >= SID_IBUS_ASLEEP_MS);
        ibusDownSinceMs_ = 0U;
    }
    const bool doorOpenEdge = (effDoorMask & static_cast<uint8_t>(~prevEffDoorMask_)) != 0U;
    const bool userActionWake = userWakePulseReq_;
    userWakePulseReq_ = false;

    auto enterActive = [&](bool isKey) {
        const bool wasDeepSleeping = (pwrState_ == SID_PWR_SLEEPING) ||
                                     (pwrState_ == SID_PWR_SLEEP_HOLDOFF && (nowMs - pwrStateStartMs_) >= 340UL);
        const bool wasMidFadeOut   = (pwrState_ == SID_PWR_SLEEP_HOLDOFF && !wasDeepSleeping);
        pwrState_           = SID_PWR_ACTIVE;
        pwrStateStartMs_    = nowMs;
        sleepHoldoffUntilMs_= 0U;
        ibusQuietWhileSleep_= false;
        if (!isKey && !toolOverride) {
            noKeyAwakeUntilMs_ = (nowMs + SID_NOKEY_WAKE_MS) | 1UL;
        } else if (isKey) {
            noKeyAwakeUntilMs_ = 0U;
        }
        if (wasDeepSleeping) {
            pendingForceReinit_ = true;
            postWakeSettleAtMs_ = (nowMs + SID_POST_WAKE_SETTLE) | 1UL;
            invalidateAllSidState();
        } else if (wasMidFadeOut) {
            // Mid-FADE_OUT touch/wake cancel: C6_1 still has +5V & live SID objects; snap brightness immediately
            pendingForceReinit_ = false;
            ctrlDirty_          = true;
        }
    };

    const bool toolExitWhileKeyOff = prevToolOverride_ && !toolOverride && !keyPresent && (effDoorMask == 0U);
    switch (pwrState_) {
        case SID_PWR_ACTIVE:
            if (postWakeSettleAtMs_ != 0U && static_cast<int32_t>(nowMs - postWakeSettleAtMs_) >= 0) {
                postWakeSettleAtMs_ = 0U;
                invalidateAllSidState();
            }
            if (toolOverride || keyPresent) {
                if (toolOverride) noKeyAwakeUntilMs_ = (nowMs + SID_NOKEY_WAKE_MS) | 1UL;
                else              noKeyAwakeUntilMs_ = 0U;
            } else if (effDoorMask != 0U || unlockEdge || freshBusWake || userActionWake) {
                noKeyAwakeUntilMs_ = (nowMs + SID_NOKEY_WAKE_MS) | 1UL;
            } else {
                const bool keyOutTransition = prevKeyPresent_ && !keyPresent;
                const bool noKeyExpired = (noKeyAwakeUntilMs_ == 0U) ||
                                          (static_cast<int32_t>(nowMs - noKeyAwakeUntilMs_) >= 0);
                if (keyOutTransition || lockEdge || toolExitWhileKeyOff ||
                    (noKeyExpired && (seenCarAwake_ || noKeyAwakeUntilMs_ != 0U))) {
                    pwrState_          = SID_PWR_TURTLE_COUNTDOWN;
                    pwrStateStartMs_   = nowMs;
                    noKeyAwakeUntilMs_ = 0U;
                    ctrlDirty_         = true;
                } else if (!seenCarAwake_ && !st.ibusOk && !st.pbusOk) {
                    // Standalone bench boot with no car attached yet: keep active for 15s then sleep cleanly
                    if (noKeyAwakeUntilMs_ == 0U) {
                        noKeyAwakeUntilMs_ = (nowMs + SID_NOKEY_WAKE_MS) | 1UL;
                    }
                }
            }
            break;

        case SID_PWR_TURTLE_COUNTDOWN:
            if (toolOverride || keyPresent || effDoorMask != 0U || unlockEdge || userActionWake) {
                enterActive(keyPresent);
            } else if ((nowMs - pwrStateStartMs_) >= SID_SLEEP_TURTLE_MS) {
                pwrState_            = SID_PWR_SLEEP_HOLDOFF;
                pwrStateStartMs_     = nowMs;
                sleepHoldoffUntilMs_ = (nowMs + SID_SLEEP_HOLDOFF_MS) | 1UL;
                ibusQuietWhileSleep_ = false;
                ctrlDirty_           = true;
            }
            break;

        case SID_PWR_SLEEP_HOLDOFF:
            // 1.5 s holdoff: only key-in, a tool session or an explicit user action may wake the SID
            if (toolOverride || keyPresent || userActionWake) {
                enterActive(keyPresent);
            } else if (sleepHoldoffUntilMs_ != 0U && static_cast<int32_t>(nowMs - sleepHoldoffUntilMs_) >= 0) {
                pwrState_        = SID_PWR_SLEEPING;
                pwrStateStartMs_ = nowMs;
            }
            break;

        case SID_PWR_SLEEPING:
            if (toolOverride || keyPresent || userActionWake || doorOpenEdge || unlockEdge || freshBusWake) {
                enterActive(keyPresent);
            }
            break;
    }

    prevKeyPresent_   = keyPresent;
    prevToolOverride_ = toolOverride;
    prevDoorsLocked_  = doorsLocked;
    prevIbusOk_      = st.ibusOk;
    prevEffDoorMask_ = effDoorMask;
}

void SidRenderer::rebuildScene(const VehicleStateSnapshot& st, uint32_t nowMs) {
    sidFbClear(greenFb_, sizeof(greenFb_));
    for (uint8_t i = 0; i < MAX_CELLS; i++) {
        cells_[i].active  = false;
        cells_[i].text[0] = '\0';
    }

    const uint8_t effDoorMask = st.c2LinkOk ? st.doorMask : localDoorMask490_;

    // Query tool states for power-hold & priority stack
    FlashProgressSnapshot fSnap{};
    flasherEngine().getSnapshot(fSnap);
    const bool flashActive = fSnap.running || flasherBusSessionActive() ||
                             (uiFlasherOpen_ && fSnap.finished && (nowMs - (fSnap.startedMs + fSnap.elapsedMs)) < 2500UL);
    const bool isIBusFlash = (fSnap.busId == ICM_BUS_IBUS);

    const bool dtcOpNow = st.dtcScanRunning || st.dtcClearRunning;
    if (prevDtcActiveOp_ && !dtcOpNow) {
        qscanResultUntilMs_ = (nowMs + SID_QSCAN_CYCLE_MS) | 1UL;
        qscanPostStartMs_   = nowMs;
    }
    prevDtcActiveOp_ = dtcOpNow;
    if (qscanResultUntilMs_ != 0U && static_cast<int32_t>(nowMs - qscanResultUntilMs_) >= 0) {
        qscanResultUntilMs_ = 0U;
    }
    const bool qscanActive = dtcOpNow || uiQscanOpen_ || (qscanResultUntilMs_ != 0U);
    const bool tech2Active = uiTech2Modal_;

    const bool toolOverride = flashActive || tech2Active || qscanActive || overTempCoolant_ || overTempIat_;
    updatePowerStateMachine(st, effDoorMask, toolOverride, nowMs);

    const bool sleepingNow = (pwrState_ == SID_PWR_SLEEP_HOLDOFF || pwrState_ == SID_PWR_SLEEPING);
    const uint8_t forceReinitBit = pendingForceReinit_ ? static_cast<uint8_t>(ICM_SID_CTRL_FORCE_REINIT) : 0U;
    pendingForceReinit_ = false;

    if (sleepingNow) {
        sidFbClear(orangeFb_, sizeof(orangeFb_));
        prevRenderedIconId_   = SID_ICON_NONE;
        prevRenderedDoorMask_ = 0U;
        ctrl_.mode_flags     = static_cast<uint8_t>(ICM_SID_CTRL_SLEEP_OFF) |
                               (SID_HPD_USE_RAW_TILES ? static_cast<uint8_t>(ICM_SID_CTRL_RAW_TILE_MODE) : 0U);
        ctrl_.green_brt      = 0U;
        ctrl_.orange_brt     = 0U;
        ctrl_.icon_id        = SID_ICON_NONE;
        ctrl_.icon_style     = sidFadeEnabled_ ? ICM_SID_STYLE_TRANS_FADE : 0U;
        ctrl_.door_mask      = 0U;
        ctrl_.active_page    = activePage_;
        ctrl_.warn_queue_cnt = 0U;
        return;
    }

    // Track trip hours for Speed Avg
    if (lastSpeedCalcMs_ != 0U && st.speedMph > 1.5f) {
        const uint32_t dtMs = nowMs - lastSpeedCalcMs_;
        if (dtMs <= 2000UL) {
            tripHours_ += static_cast<float>(dtMs) / 3600000.0f;
        }
    }
    lastSpeedCalcMs_ = nowMs;

    // Speed Warning: speed >= limit must hold continuously for 500 ms to trip; clears after 300 ms below.
    // NEVER trips while disabled or with a 0 mph limit.
    if (!speedWarnEnabled_ || speedWarnMph_ == 0U) {
        speedWarnTripped_      = false;
        speedBelowWarnSinceMs_ = 0U;
        speedAboveWarnSinceMs_ = 0U;
    } else if (st.speedMph >= static_cast<float>(speedWarnMph_)) {
        speedBelowWarnSinceMs_ = 0U;
        if (!speedWarnTripped_) {
            if (speedAboveWarnSinceMs_ == 0U) {
                speedAboveWarnSinceMs_ = nowMs | 1UL;
            } else if ((nowMs - speedAboveWarnSinceMs_) >= SID_SPEED_TRIP_MS) {
                speedWarnTripped_ = true;
            }
        }
    } else {
        speedAboveWarnSinceMs_ = 0U;
        if (speedWarnTripped_) {
            if (speedBelowWarnSinceMs_ == 0U) {
                speedBelowWarnSinceMs_ = nowMs | 1UL;
            } else if ((nowMs - speedBelowWarnSinceMs_) >= SID_SPEED_CLEAR_MS) {
                speedWarnTripped_      = false;
                speedBelowWarnSinceMs_ = 0U;
            }
        }
    }

    // Check Control queue
    refreshGatedFaults(nowMs);
    setFault(CC_CLOSE_DOORS, (effDoorMask & 0x0FU) != 0U && (st.rpm > 0U || engineRunning_));
    setFault(CC_CLOSE_TRUNK, (effDoorMask & 0x10U) != 0U && (st.rpm > 0U || engineRunning_));
    updateCheckQueue();

    const bool night    = st.c2LinkOk
        ? (st.nightPanel || ((st.statusBits & ICM_TEL_NIGHT_PANEL) != 0U))
        : uiNightPanel_;
    const bool useImp   = (unitModeIdx_ != 0U);
    const bool useTempF = tempUnitF_;

    // Clock on left column (except during I-Bus static flash banner)
    if (!(flashActive && isIBusFlash)) {
        renderClockLeft(st);
    }

    uint8_t iconId    = SID_ICON_NONE;
    uint8_t iconStyle = 0U;
    uint8_t doorMask  = 0U;
    uint8_t layoutTag = 0U;
    bool    toolHold  = false;
    SidPage0UserConfig uCfg{};
    uint32_t uCfgGen = 0U;
    userSdConfigGetSidPage0(uCfg, &uCfgGen);

    // =========================================================================
    // PRIORITY 0: 3-SECOND KEY-OFF SHUTDOWN COUNTDOWN (NO ORANGE WARNING ICON)
    // =========================================================================
    if (pwrState_ == SID_PWR_TURTLE_COUNTDOWN) {
        layoutTag = 0x70U;
        const uint32_t el = nowMs - pwrStateStartMs_;
        const uint8_t remSec = (el >= SID_SLEEP_TURTLE_MS)
                                   ? 1U
                                   : static_cast<uint8_t>((SID_SLEEP_TURTLE_MS - el + 999UL) / 1000UL);
        char sbuf[24];
        snprintf(sbuf, sizeof(sbuf), "SLEEP %us", static_cast<unsigned>(remSec));
        setCell(SLOT_TRIP_LBL,  142U, 18U, 220U, SID_HPD_FONT_VALUE, 0x00U, sbuf);
        setCell(SLOT_RDS_FLAGS, 142U, 50U, 238U, SID_HPD_FONT_SMALL, 0x00U, "KEY OFF SHUTDOWN");
    }
    // =========================================================================
    // PRIORITY 1: FLASHER OVERRIDE (P-BUS LIVE 5% STEP / I-BUS STATIC FROZEN)
    // =========================================================================
    else if (flashActive) {
        layoutTag = isIBusFlash ? 0x90U : 0x91U;
        iconId    = SID_ICON_EXCLAMATION;
        iconStyle = 1U;
        toolHold  = true;
        if (isIBusFlash) {
            setCell(SLOT_TRIP_LBL,   142U,  5U, 238U, SID_HPD_FONT_LABEL, 0x00U, "FLASHER  I-BUS");
            setCell(SLOT_AUDIO_SRC,  142U, 28U, 238U, SID_HPD_FONT_VALUE, 0x00U, "DO NOT TURN OFF");
            setCell(SLOT_RDS_FLAGS,  142U, 50U, 238U, SID_HPD_FONT_SMALL, 0x00U, "SWCAN PROGRAMMING");
        } else {
            const uint8_t pct5 = static_cast<uint8_t>((fSnap.percent / 5U) * 5U);
            lastFlashState_ = static_cast<uint8_t>(fSnap.state);
            lastFlashPct5_  = pct5;
            char topL[32], midL[32];
            snprintf(topL, sizeof(topL), "FLASHER  P-BUS");
            if (fSnap.state == FES_DONE) {
                snprintf(midL, sizeof(midL), "DONE");
            } else if (fSnap.state == FES_FAILED || fSnap.state == FES_ABORTED) {
                snprintf(midL, sizeof(midL), "FAILED");
            } else if (fSnap.state == FES_APP_ERASE || fSnap.state == FES_APP_TRANSFER ||
                       fSnap.state == FES_LOADER_DOWNLOAD || fSnap.state == FES_READ_MEMORY) {
                const char* actStr = (fSnap.state == FES_APP_ERASE) ? "ERASING..."
                                   : (fSnap.state == FES_READ_MEMORY) ? "READ"
                                                                      : "FLASH";
                if (fSnap.state == FES_APP_ERASE) {
                    snprintf(midL, sizeof(midL), "ERASING...");
                } else {
                    snprintf(midL, sizeof(midL), "%s %u%%", actStr, static_cast<unsigned>(pct5));
                }
            } else {
                snprintf(midL, sizeof(midL), "%s", fSnap.stageLabel[0] ? fSnap.stageLabel : "WORKING...");
            }
            setCell(SLOT_TRIP_LBL,  142U,  5U, 238U, SID_HPD_FONT_LABEL, 0x00U, topL);
            setCell(SLOT_AUDIO_SRC, 142U, 28U, 238U, SID_HPD_FONT_VALUE, 0x00U, midL);
            setCell(SLOT_RDS_FLAGS, 142U, 50U, 238U, SID_HPD_FONT_SMALL, 0x00U,
                    fSnap.pkgId[0] ? fSnap.pkgId : "GMLAN FLASH");
        }
    }
    // =========================================================================
    // PRIORITY 2: TECH2 PRE-REBOOT MODAL OVERRIDE (OUT TEMP RATE LIMITED >= 5s)
    // =========================================================================
    else if (tech2Active) {
        layoutTag = 0x92U;
        toolHold  = true;
        const int16_t dispAmb = (st.ambientC > -60)
                                    ? static_cast<int16_t>(useTempF ? cToF(st.ambientC) : st.ambientC)
                                    : -999;
        if (lastTech2SentTemp_ == -999 ||
            (dispAmb != lastTech2SentTemp_ && (nowMs - lastTech2TempTxMs_) >= SID_TECH2_RATE_MS)) {
            lastTech2SentTemp_ = dispAmb;
            lastTech2TempTxMs_ = nowMs;
        }
        char outBuf[24];
        if (lastTech2SentTemp_ > -900) {
            snprintf(outBuf, sizeof(outBuf), "OUT %d%c%c",
                     static_cast<int>(lastTech2SentTemp_), '\xB0', useTempF ? 'F' : 'C');
        } else {
            snprintf(outBuf, sizeof(outBuf), "OUT --%c%c", '\xB0', useTempF ? 'F' : 'C');
        }
        setCell(SLOT_TRIP_LBL,  142U,  6U, 220U, SID_HPD_FONT_VALUE, 0x00U, "TECH2");
        setCell(SLOT_AUDIO_SRC, 142U, 34U, 220U, SID_HPD_FONT_LABEL, 0x00U, outBuf);
    }
    // =========================================================================
    // PRIORITY 3: Quick DTC SCANNER OVERRIDE (LIVE STATUS + 7s CODE CYCLING)
    // =========================================================================
    else if (qscanActive) {
        layoutTag = 0x93U;
        char topL[32], midL[32], botL[32];
        if (st.dtcScanRunning) {
            const uint32_t remMs = (st.dtcOpEndMs > nowMs) ? (st.dtcOpEndMs - nowMs) : 0UL;
            const uint8_t  remS  = static_cast<uint8_t>(min<uint32_t>(99UL, (remMs + 999UL) / 1000UL));
            snprintf(topL, sizeof(topL), "QSCAN SCANNING...");
            snprintf(midL, sizeof(midL), "P:%u I:%u ECUS  %us",
                     static_cast<unsigned>(st.dtcEcusHeardP),
                     static_cast<unsigned>(st.dtcEcusHeardI),
                     static_cast<unsigned>(remS));
            snprintf(botL, sizeof(botL), "QUERYING MODULES");
            setCell(SLOT_TRIP_LBL,  142U,  5U, 238U, SID_HPD_FONT_LABEL, 0x00U, topL);
            setCell(SLOT_AUDIO_SRC, 142U, 28U, 238U, SID_HPD_FONT_LABEL, 0x00U, midL);
            setCell(SLOT_RDS_FLAGS, 142U, 50U, 238U, SID_HPD_FONT_SMALL, 0x00U, botL);
        } else if (st.dtcClearRunning) {
            setCell(SLOT_TRIP_LBL,  142U,  5U, 238U, SID_HPD_FONT_LABEL, 0x00U, "QSCAN CLEARING...");
            setCell(SLOT_AUDIO_SRC, 142U, 28U, 238U, SID_HPD_FONT_LABEL, 0x00U, "RESETTING DTCS...");
            setCell(SLOT_RDS_FLAGS, 142U, 50U, 238U, SID_HPD_FONT_SMALL, 0x00U, "PLEASE WAIT");
        } else {
            if (!s_sidDtcSnap) {
                s_sidDtcSnap = static_cast<DtcEntry*>(
                    heap_caps_calloc(MAX_DTC_ENTRIES, sizeof(DtcEntry), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
                if (!s_sidDtcSnap) {
                    s_sidDtcSnap = static_cast<DtcEntry*>(
                        heap_caps_calloc(MAX_DTC_ENTRIES, sizeof(DtcEntry), MALLOC_CAP_8BIT));
                }
            }
            size_t cnt = 0U;
            if (s_sidDtcSnap) {
                dtcStoreSnapshot(s_sidDtcSnap, MAX_DTC_ENTRIES, cnt);
            }
            if (cnt == 0U) {
                if (qscanResultUntilMs_ != 0U) {
                    const uint32_t remMs = (qscanResultUntilMs_ > nowMs) ? (qscanResultUntilMs_ - nowMs) : 0UL;
                    const uint8_t remS   = static_cast<uint8_t>(min<uint32_t>(7UL, (remMs + 999UL) / 1000UL));
                    snprintf(topL, sizeof(topL), "QSCAN DTC      %us", static_cast<unsigned>(remS));
                } else {
                    snprintf(topL, sizeof(topL), "QSCAN DTC");
                }
                snprintf(midL, sizeof(midL), (st.dtcLastOpResult == 2U) ? "DTC: BUS OFFLINE" : "DTC: NO ERRORS");
                snprintf(botL, sizeof(botL), "ECUS P:%u I:%u",
                         static_cast<unsigned>(st.dtcEcusHeardP),
                         static_cast<unsigned>(st.dtcEcusHeardI));
                setCell(SLOT_TRIP_LBL,  142U,  5U, 238U, SID_HPD_FONT_LABEL, 0x00U, topL);
                setCell(SLOT_AUDIO_SRC, 142U, 28U, 238U, SID_HPD_FONT_VALUE, 0x00U, midL);
                setCell(SLOT_RDS_FLAGS, 142U, 50U, 238U, SID_HPD_FONT_SMALL, 0x00U, botL);
            } else {
                iconId    = SID_ICON_ENGINE;
                iconStyle = 1U;
                const uint32_t el = nowMs - qscanPostStartMs_;
                const size_t idx  = (el / SID_QSCAN_CYCLE_MS) % cnt;
                const uint32_t slotElapsed = el % SID_QSCAN_CYCLE_MS;
                const uint8_t cycSec = static_cast<uint8_t>((SID_QSCAN_CYCLE_MS - slotElapsed + 999UL) / 1000UL);
                const DtcEntry& e = s_sidDtcSnap[idx];

                if (cnt > 1U || qscanResultUntilMs_ != 0U) {
                    snprintf(topL, sizeof(topL), "DTC: %u FOUND   %us",
                             static_cast<unsigned>(cnt), static_cast<unsigned>(cycSec));
                } else {
                    snprintf(topL, sizeof(topL), "DTC: %u FOUND", static_cast<unsigned>(cnt));
                }
                snprintf(midL, sizeof(midL), "%s  [%u/%u]",
                         e.code[0] ? e.code : "P0000",
                         static_cast<unsigned>(idx + 1U),
                         static_cast<unsigned>(cnt));
                snprintf(botL, sizeof(botL), "%s (%s)",
                         e.ecu_tag[0] ? e.ecu_tag : "ECU",
                         (e.bus_id == ICM_BUS_IBUS) ? "I-BUS" : "P-BUS");

                setCell(SLOT_TRIP_LBL,  142U,  5U, 238U, SID_HPD_FONT_LABEL, 0x00U, topL);
                setCell(SLOT_AUDIO_SRC, 142U, 28U, 238U, SID_HPD_FONT_VALUE, 0x00U, midL);
                setCell(SLOT_RDS_FLAGS, 142U, 50U, 238U, SID_HPD_FONT_SMALL, 0x00U, botL);
            }
        }
    }
    // =========================================================================
    // PRIORITY 4: SID SPEED WARN OVERRIDE (TURTLE + SLOW! + SPD + RPM)
    // =========================================================================
    else if (speedWarnTripped_ && speedWarnEnabled_) {
        layoutTag = 0x94U;
        iconId    = SID_ICON_TURTLE;
        iconStyle = 1U;
        const float spd = useImp ? st.speedMph : (static_cast<float>(st.speedKph10) * 0.1f);
        char topL[32], midL[32], botL[32];
        snprintf(topL, sizeof(topL), "SLOW!  %u %s",
                 static_cast<unsigned>(lroundf(spd)),
                 useImp ? "MPH" : "KPH");
        snprintf(midL, sizeof(midL), "%u RPM", static_cast<unsigned>(st.rpm));
        snprintf(botL, sizeof(botL), "LIMIT %u %s",
                 static_cast<unsigned>(useImp ? speedWarnMph_ : lroundf(speedWarnMph_ * 1.60934f)),
                 useImp ? "MPH" : "KPH");
        setCell(SLOT_TRIP_LBL,  142U,  5U, 238U, SID_HPD_FONT_VALUE, 0x00U, topL);
        setCell(SLOT_AUDIO_SRC, 142U, 28U, 238U, SID_HPD_FONT_LABEL, 0x00U, midL);
        setCell(SLOT_RDS_FLAGS, 142U, 50U, 238U, SID_HPD_FONT_SMALL, 0x00U, botL);
    }
    // =========================================================================
    // PRIORITY 5: NORMAL CHECK CONTROL / SPLASH / SID PAGES (DEFAULT = PAGE 0)
    // =========================================================================
    else {
        if (displayedWarnId_ < SID_CC_COUNT) {
            const SidCheckWarnDef& w = kSidCheckWarns[displayedWarnId_];
            iconId    = w.iconId;
            iconStyle = (w.priority == 0U) ? 2U : 1U;
            if (iconId == SID_ICON_CAR || iconId == SID_ICON_BOOT) {
                doorMask = effDoorMask ? effDoorMask : 0x1FU;
            }
            layoutTag = static_cast<uint8_t>(0x80U + displayedWarnId_);
            if (displayedWarnId_ == CC_HOT_ENGINE && (overTempCoolant_ || overTempIat_)) {
                char hotLine[32];
                if (overTempCoolant_) {
                    const int dispVal = useTempF ? static_cast<int>(overTempCoolantF_)
                                                 : static_cast<int>(lroundf((static_cast<float>(overTempCoolantF_) - 32.0f) * (5.0f / 9.0f)));
                    snprintf(hotLine, sizeof(hotLine), "Hot engine %d%c!", dispVal, useTempF ? 'F' : 'C');
                } else {
                    const int dispVal = useTempF ? static_cast<int>(overTempIatF_)
                                                 : static_cast<int>(lroundf((static_cast<float>(overTempIatF_) - 32.0f) * (5.0f / 9.0f)));
                    snprintf(hotLine, sizeof(hotLine), "High IAT %d%c!", dispVal, useTempF ? 'F' : 'C');
                }
                setCell(SLOT_TRIP_LBL,  151U,  4U, 212U, SID_HPD_FONT_WARN, 0x00U, hotLine);
                setCell(SLOT_TRIP_VAL,  151U, 23U, 232U, SID_HPD_FONT_WARN, 0x00U, "Make a safe stop.");
                setCell(SLOT_TRIP_UNIT, 151U, 42U, 232U, SID_HPD_FONT_WARN, 0x00U, "Run engine on idle.");
            } else if (displayedWarnId_ == CC_GEARBOX_HOT && overTempAtf_) {
                char atfLine[32];
                const int dispVal = useTempF ? static_cast<int>(overTempAtfF_)
                                             : static_cast<int>(lroundf((static_cast<float>(overTempAtfF_) - 32.0f) * (5.0f / 9.0f)));
                snprintf(atfLine, sizeof(atfLine), "Trans ATF %d%c!", dispVal, useTempF ? 'F' : 'C');
                setCell(SLOT_TRIP_LBL,  151U,  4U, 212U, SID_HPD_FONT_WARN, 0x00U, atfLine);
                setCell(SLOT_TRIP_VAL,  151U, 23U, 232U, SID_HPD_FONT_WARN, 0x00U, "Gearbox temp high.");
                setCell(SLOT_TRIP_UNIT, 151U, 42U, 232U, SID_HPD_FONT_WARN, 0x00U, "Drive with care.");
            } else {
                if (w.lineCount >= 1U) {
                    setCell(SLOT_TRIP_LBL, w.lines[0].x, w.lines[0].y,
                            static_cast<uint8_t>(min<uint16_t>(w.lines[0].width, 232U)),
                            w.lines[0].font, 0x00U, w.lines[0].text);
                }
                if (w.lineCount >= 2U) {
                    setCell(SLOT_TRIP_VAL, w.lines[1].x, w.lines[1].y,
                            static_cast<uint8_t>(min<uint16_t>(w.lines[1].width, 232U)),
                            w.lines[1].font, 0x00U, w.lines[1].text);
                }
                if (w.lineCount >= 3U) {
                    setCell(SLOT_TRIP_UNIT, w.lines[2].x, w.lines[2].y,
                            static_cast<uint8_t>(min<uint16_t>(w.lines[2].width, 232U)),
                            w.lines[2].font, 0x00U, w.lines[2].text);
                }
            }
            if (activeWarnCount_ >= 2U) {
                setCell(SLOT_TRIP_EXTRA, 139U, 1U, 10U, SID_HPD_FONT_WARN, 0x00U, kSidStrWarnPlus);
            }
        } else {
            if (effDoorMask != 0U) {
                iconId    = SID_ICON_CAR;
                iconStyle = 1U;
                doorMask  = effDoorMask;
            }

            if (startupCheckMs_ != 0U && (nowMs - startupCheckMs_) < 2200UL) {
                layoutTag = 0x7EU;
                const bool okPhase = (nowMs - startupCheckMs_) >= 1100UL;
                setCell(SLOT_TRIP_LBL, 142U, 23U, 230U, SID_HPD_FONT_WARN, 0x00U,
                        okPhase ? kSidStrCheckOk : kSidStrChecking);
            } else if (tripClearedMs_ != 0U && (nowMs - tripClearedMs_) < 2000UL) {
                layoutTag = 0x7DU;
                setCell(SLOT_TRIP_LBL, 142U, 23U, 225U, SID_HPD_FONT_VALUE, 0x00U, kSidStrTripCleared);
            } else if (!night) {
                CustomSidConfig csid{};
                uint32_t csidGen = 0U;
                customSidGetConfig(csid, &csidGen);
                const bool useCustomSid    = (activePage_ == SID_PAGE_CUSTOM);
                const bool useUserCfgPage0 = (!useCustomSid) && (activePage_ == ICM_SID_PAGE_DTE) && uCfg.enabled;
                if (uCfgGen != lastUserCfgGen_ || csidGen != lastCustomSidGen_) {
                    lastUserCfgGen_   = uCfgGen;
                    lastCustomSidGen_ = csidGen;
                    lastLayoutTag_    = 0xFFU;
                }
                layoutTag = static_cast<uint8_t>(useCustomSid ? 0x3AU : (useUserCfgPage0 ? 0x30U : (0x10U + activePage_)));

                if (useCustomSid) {
                    // Exclusive CUSTOM SID screen: 6 fixed-column space-padded 9-char ASCII cells (0x20..0x7E only)
                    static const uint8_t  kSlotCells[CSID_SLOT_COUNT] = {
                        SLOT_TRIP_LBL, SLOT_TRIP_VAL, SLOT_TRIP_UNIT,
                        SLOT_AUDIO_SRC, SLOT_AUDIO_INFO, SLOT_RDS_FLAGS
                    };
                    static const uint16_t kColX[3] = { 142U, 222U, 302U };
                    static const uint8_t  kRowY[2] = { 9U, 36U };
                    const bool labeled = (csid.labeledFormat != 0U);
                    for (uint8_t s = 0U; s < CSID_SLOT_COUNT; ++s) {
                        char fixedCell[CSID_CELL_CHARS + 1U];
                        const bool hasTok = customSidFormatSlotSafe(csid.slots[s], labeled, csid.customTag,
                                                                    st, useImp, fixedCell, useTempF ? 1 : 0);
                        if (hasTok) {
                            setCell(kSlotCells[s], kColX[s % 3U], kRowY[s / 3U], 78U,
                                    SID_HPD_FONT_LABEL, 0x00U, fixedCell);
                        }
                    }
                } else if (useUserCfgPage0) {
                    char topBuf[48]{}, midBuf[48]{}, botBuf[48]{};
                    userSdConfigFormatTokens(uCfg.topFmt, st, useImp, clock24h_, topBuf, sizeof(topBuf));
                    userSdConfigFormatTokens(uCfg.midFmt, st, useImp, clock24h_, midBuf, sizeof(midBuf));
                    userSdConfigFormatTokens(uCfg.botFmt, st, useImp, clock24h_, botBuf, sizeof(botBuf));
                    if (topBuf[0]) setCell(SLOT_TRIP_LBL,  142U,  5U, 238U, SID_HPD_FONT_LABEL, 0x00U, topBuf);
                    if (midBuf[0]) setCell(SLOT_AUDIO_SRC, 142U, 28U, 238U, SID_HPD_FONT_LABEL, 0x00U, midBuf);
                    if (botBuf[0]) setCell(SLOT_RDS_FLAGS, 142U, 50U, 238U, SID_HPD_FONT_SMALL, 0x00U, botBuf);
                } else {
                    sidEmitStandardPageCells(activePage_, st, useImp, useTempF, clock24h_,
                                             tripHours_, speedWarnMph_, speedWarnEnabled_,
                                             [this](uint8_t slot, uint16_t x, uint8_t y, uint8_t w, uint8_t font, const char* txt) {
                                                 this->setCell(slot, x, y, w, font, 0x00U, txt);
                                             });
                    if (activePage_ == ICM_SID_PAGE_SPEED_WARN && speedWarnEnabled_ && speedWarnTripped_) {
                        setCell(SLOT_TRIP_EXTRA, kSidSlotSpeedWarnSt.x, kSidSlotSpeedWarnSt.y,
                                static_cast<uint8_t>(kSidSlotSpeedWarnSt.width),
                                kSidSlotSpeedWarnSt.font, SID_STYLE_BLINK, kSidSlotSpeedWarnSt.text);
                    }
                }
            }
        }
    }

    // =========================================================================
    // ORANGE 64x64 ATTENTION ZONE: STRICTLY OFF UNLESS REAL ORANGE ALERT ACTIVE
    // =========================================================================
    const bool hasOrangeAlert = (iconId != SID_ICON_NONE) || (doorMask != 0U);
    if (hasOrangeAlert) {
        sidBlitIcon64(orangeFb_, iconId, doorMask);
    } else {
        sidFbClear(orangeFb_, sizeof(orangeFb_));
    }
    prevRenderedIconId_   = iconId;
    prevRenderedDoorMask_ = doorMask;

    if (layoutTag != lastLayoutTag_) {
        lastLayoutTag_ = layoutTag;
        layoutId_++;
        if (layoutId_ == 0U) layoutId_ = 1U;
        memset(sentCells_, 0, sizeof(sentCells_));
        cellDirtyMask_ = 0U;
        for (uint8_t i = 0; i < MAX_CELLS; i++) {
            if (cells_[i].active) {
                cellDirtyMask_ |= static_cast<uint16_t>(1U << i);
            }
        }
        ctrl_.frame_gen++;
    }

    for (uint8_t i = 0; i < MAX_CELLS; i++) {
        drawCellToFb(cells_[i]);
    }

    const uint8_t greenBrt = computeGreenBrt(st);
    ctrl_.mode_flags = (night && activeWarnCount_ == 0U ? static_cast<uint8_t>(ICM_SID_CTRL_NIGHT_PANEL) : 0U) |
                       ((displayedWarnId_ < SID_CC_COUNT) ? static_cast<uint8_t>(ICM_SID_CTRL_CHECK_POPUP) : 0U) |
                       forceReinitBit |
                       (SID_HPD_USE_RAW_TILES ? static_cast<uint8_t>(ICM_SID_CTRL_RAW_TILE_MODE) : 0U) |
                       (clock24h_ ? static_cast<uint8_t>(ICM_SID_CTRL_CLOCK_24H) : 0U) |
                       (toolHold ? static_cast<uint8_t>(ICM_SID_CTRL_TOOL_HOLD) : 0U);
    ctrl_.green_brt      = greenBrt;
    ctrl_.orange_brt     = hasOrangeAlert ? SID_HPD_BRT_ORANGE_MAX : 0x00U;
    ctrl_.icon_id        = iconId;
    ctrl_.icon_style     = static_cast<uint8_t>((iconStyle & ICM_SID_STYLE_MASK) |
                                                (sidFadeEnabled_ ? ICM_SID_STYLE_TRANS_FADE : 0U));
    ctrl_.door_mask      = doorMask;
    ctrl_.active_page    = activePage_;
    ctrl_.warn_queue_cnt = activeWarnCount_;
}

void SidRenderer::diffFramebuffers() {
#if SID_HPD_USE_RAW_TILES
    for (uint8_t ty = 0; ty < GREEN_TILE_ROWS; ty++) {
        for (uint8_t tx = 0; tx < GREEN_TILE_COLS; tx++) {
            const uint8_t tIdx = static_cast<uint8_t>(ty * GREEN_TILE_COLS + tx);
            bool changed = false;
            for (uint8_t r = 0; r < 8U; r++) {
                const size_t off = (static_cast<size_t>(ty * 8U + r) * SID_PANEL_GREEN_STRIDE) + (static_cast<size_t>(tx) * 8U);
                if (memcmp(&greenFb_[off], &prevGreenFb_[off], 8U) != 0) {
                    changed = true;
                    break;
                }
            }
            if (changed) {
                dirtyGreenMask_ |= (1ULL << tIdx);
            }
        }
    }
#else
    dirtyGreenMask_ = 0ULL;
#endif

    if ((ctrl_.mode_flags & (ICM_SID_CTRL_RAW_TILE_MODE | ICM_SID_CTRL_ORANGE_RAW)) != 0U) {
        for (uint8_t ty = 0; ty < ORANGE_TILES; ty++) {
            const size_t off = static_cast<size_t>(ty) * 8U * SID_PANEL_ORANGE_STRIDE;
            if (memcmp(&orangeFb_[off], &prevOrangeFb_[off], 64U) != 0) {
                dirtyOrangeMask_ |= static_cast<uint8_t>(1U << ty);
            }
        }
    } else {
        dirtyOrangeMask_ = 0U;
    }

    for (uint8_t i = 0; i < MAX_CELLS; i++) {
        if (cells_[i].active != sentCells_[i].active ||
            cells_[i].x != sentCells_[i].x ||
            cells_[i].y != sentCells_[i].y ||
            cells_[i].width != sentCells_[i].width ||
            cells_[i].font != sentCells_[i].font ||
            cells_[i].style != sentCells_[i].style ||
            strcmp(cells_[i].text, sentCells_[i].text) != 0) {
            cellDirtyMask_ |= static_cast<uint16_t>(1U << i);
        }
    }

    if (memcmp(&ctrl_, &sentCtrl_, sizeof(ctrl_)) != 0) {
        ctrlDirty_ = true;
    }
}

void SidRenderer::serviceTx(IcmRouter* router, uint32_t nowMs) {
    if (!router) return;

    if ((ctrlDirty_ || (nowMs - lastCtrlTxMs_) >= 2000UL) &&
        (lastCtrlAttemptMs_ == 0U || (nowMs - lastCtrlAttemptMs_) >= 200UL)) {
        lastCtrlAttemptMs_ = nowMs;
        if (router->send(ICM_NODE_C6_PBUS_HPD, ICM_MSG_SID_CTRL, ICM_FLAG_HIGH_PRIO, &ctrl_, sizeof(ctrl_))) {
            sentCtrl_     = ctrl_;
            ctrlDirty_    = false;
            lastCtrlTxMs_ = nowMs;
        }
    }

    if ((nowMs - lastPktTxMs_) < 25UL) return;

    uint8_t sentBudget = 2U;

    if (cellDirtyMask_ != 0U && (ctrl_.mode_flags & ICM_SID_CTRL_SLEEP_OFF) == 0U) {
        for (uint8_t i = 0; i < MAX_CELLS && sentBudget > 0U; i++) {
            if ((cellDirtyMask_ & (1U << i)) == 0U) continue;
            const uint16_t remAfter = static_cast<uint16_t>(cellDirtyMask_ & ~(1U << i));
            IcmSidCellPayload p{};
            p.layout_id   = layoutId_;
            p.slot_idx    = i;
            p.x_pos       = cells_[i].x;
            p.y_pos       = cells_[i].y;
            p.width       = cells_[i].width;
            p.font        = cells_[i].font;
            p.style       = cells_[i].style;
            p.visible     = cells_[i].active ? SID_VIS_NORMAL : SID_VIS_HIDE;
            p.commit_draw = (remAfter == 0U || sentBudget == 1U) ? 1U : 0U;
            strncpy(p.text, cells_[i].text, sizeof(p.text) - 1U);

            if (router->send(ICM_NODE_C6_PBUS_HPD, ICM_MSG_SID_CELL, ICM_FLAG_NONE, &p, sizeof(p))) {
                sentCells_[i]  = cells_[i];
                cellDirtyMask_ = remAfter;
                sentBudget--;
                lastPktTxMs_ = nowMs;
            } else {
                lastPktTxMs_ = nowMs;
                break;
            }
        }
    }

    const bool allowOrangeRaw = (ctrl_.mode_flags & (ICM_SID_CTRL_RAW_TILE_MODE | ICM_SID_CTRL_ORANGE_RAW)) != 0U;
    const bool allowGreenRaw  = (ctrl_.mode_flags & ICM_SID_CTRL_RAW_TILE_MODE) != 0U;
    if ((ctrl_.mode_flags & ICM_SID_CTRL_SLEEP_OFF) == 0U) {
        while (sentBudget > 0U && ((allowGreenRaw && dirtyGreenMask_ != 0ULL) || (allowOrangeRaw && dirtyOrangeMask_ != 0U))) {
            IcmSidFbDirtyPayload pkt{};
            pkt.tile_count = 0U;
            pkt.flags      = 0U;

            if (allowOrangeRaw) {
                for (uint8_t ty = 0; ty < ORANGE_TILES && pkt.tile_count < ICM_SID_TILE_BATCH_MAX; ty++) {
                    if ((dirtyOrangeMask_ & (1U << ty)) == 0U) continue;
                    IcmSidTile64& t = pkt.tiles[pkt.tile_count++];
                    t.panel    = 0x02U;
                    t.tile_idx = ty;
                    const size_t off = static_cast<size_t>(ty) * 8U * SID_PANEL_ORANGE_STRIDE;
                    memcpy(t.bits, &orangeFb_[off], 64U);
                }
            }

            if (allowGreenRaw) {
                for (uint8_t tIdx = 0; tIdx < GREEN_TILES && pkt.tile_count < ICM_SID_TILE_BATCH_MAX; tIdx++) {
                    if ((dirtyGreenMask_ & (1ULL << tIdx)) == 0ULL) continue;
                    const uint8_t ty = static_cast<uint8_t>(tIdx / GREEN_TILE_COLS);
                    const uint8_t tx = static_cast<uint8_t>(tIdx % GREEN_TILE_COLS);
                    IcmSidTile64& t = pkt.tiles[pkt.tile_count++];
                    t.panel    = 0x01U;
                    t.tile_idx = tIdx;
                    for (uint8_t r = 0; r < 8U; r++) {
                        const size_t off = (static_cast<size_t>(ty * 8U + r) * SID_PANEL_GREEN_STRIDE) + (static_cast<size_t>(tx) * 8U);
                        memcpy(&t.bits[r * 8U], &greenFb_[off], 8U);
                    }
                }
            }

            if (pkt.tile_count == 0U) break;

            const uint8_t wireLen = static_cast<uint8_t>(2U + pkt.tile_count * sizeof(IcmSidTile64));
            if (router->send(ICM_NODE_C6_PBUS_HPD, ICM_MSG_SID_FB_DIRTY, ICM_FLAG_NONE, &pkt, wireLen)) {
                for (uint8_t k = 0; k < pkt.tile_count; k++) {
                    const IcmSidTile64& t = pkt.tiles[k];
                    if (t.panel == 0x02U && t.tile_idx < ORANGE_TILES) {
                        const size_t off = static_cast<size_t>(t.tile_idx) * 8U * SID_PANEL_ORANGE_STRIDE;
                        memcpy(&prevOrangeFb_[off], t.bits, 64U);
                        dirtyOrangeMask_ &= static_cast<uint8_t>(~(1U << t.tile_idx));
                    } else if (t.panel == 0x01U && t.tile_idx < GREEN_TILES) {
                        const uint8_t ty = static_cast<uint8_t>(t.tile_idx / GREEN_TILE_COLS);
                        const uint8_t tx = static_cast<uint8_t>(t.tile_idx % GREEN_TILE_COLS);
                        for (uint8_t r = 0; r < 8U; r++) {
                            const size_t off = (static_cast<size_t>(ty * 8U + r) * SID_PANEL_GREEN_STRIDE) + (static_cast<size_t>(tx) * 8U);
                            memcpy(&prevGreenFb_[off], &t.bits[r * 8U], 8U);
                        }
                        dirtyGreenMask_ &= ~(1ULL << t.tile_idx);
                    }
                }
                sentBudget--;
                lastPktTxMs_ = nowMs;
            } else {
                lastPktTxMs_ = nowMs;
                break;
            }
        }
    }
}

void SidRenderer::tick(VehicleStateSnapshot& st, IcmRouter* router, uint32_t nowMs) {
    if (paused_) {
        return;
    }

    // Strict FLASHER timing isolation on S3 <-> C6 UART:
    //  - I-Bus flash: push ONE static pre-bitrate frame, then hard-freeze all SID UART TX until session ends.
    //  - P-Bus flash: update SID ONLY on stage transitions and 5% progress increments.
    FlashProgressSnapshot fSnap{};
    flasherEngine().getSnapshot(fSnap);
    const bool flashActive = fSnap.running || flasherBusSessionActive();
    if (ibusFlashFrozen_) {
        if (!flashActive) {
            ibusFlashFrozen_ = false;
            lastFlashState_  = 0xFFU;
            lastFlashPct5_   = 0xFFU;
            invalidateAllSidState();
        } else {
            return;
        }
    } else if (flashActive && fSnap.busId == ICM_BUS_IBUS) {
        userWakePulseReq_ = true;
        rebuildScene(st, nowMs);
        diffFramebuffers();
        for (uint8_t pass = 0; pass < 8U && (ctrlDirty_ || cellDirtyMask_ != 0U || dirtyOrangeMask_ != 0U); pass++) {
            lastPktTxMs_ = 0U;
            serviceTx(router, nowMs);
        }
        if (router) router->serviceTx();
        ibusFlashFrozen_ = true;
        return;
    }

    if (fSnap.running && fSnap.busId != ICM_BUS_IBUS) {
        const uint8_t pct5 = static_cast<uint8_t>((fSnap.percent / 5U) * 5U);
        if (static_cast<uint8_t>(fSnap.state) == lastFlashState_ && pct5 == lastFlashPct5_) {
            if (!ctrlDirty_ && cellDirtyMask_ == 0U && dirtyOrangeMask_ == 0U && !pendingForceReinit_) {
                return;
            }
        } else {
            lastRenderMs_ = 0U; // stage or 5% boundary crossed: render immediately
        }
    } else if (!flashActive) {
        lastFlashState_ = 0xFFU;
        lastFlashPct5_  = 0xFFU;
    }

    const bool fastCountdown = (pwrState_ == SID_PWR_TURTLE_COUNTDOWN);
    const uint32_t renderPeriodMs = fastCountdown
                                        ? 100UL
                                        : ((activePage_ == SID_PAGE_CUSTOM) ? SID_CUSTOM_REFRESH_MS : 100UL);
    if ((nowMs - lastRenderMs_) >= renderPeriodMs || lastRenderMs_ == 0U) {
        lastRenderMs_ = nowMs;
        rebuildScene(st, nowMs);
        diffFramebuffers();
    }

    const bool peerOnline = st.c2LinkOk && st.c1LinkOk;
    if (!peerOnline) {
        prevPeerOnline_ = false;
    } else {
        if (!prevPeerOnline_) {
            prevPeerOnline_    = true;
            ctrlDirty_         = true;
            cellDirtyMask_     = 0x0FFFU;
            lastCtrlTxMs_      = 0U;
            lastCtrlAttemptMs_ = 0U;
        }
        serviceTx(router, nowMs);
    }

    st.sidPage             = activePage_;
    st.sidSpeedWarnMph     = speedWarnMph_;
    st.sidSpeedWarnEnabled = speedWarnEnabled_;
    st.sidWarnCount        = activeWarnCount_;
    st.sidIconId           = ctrl_.icon_id;
    formatSummary(st.sidSummary, sizeof(st.sidSummary));
}

void SidRenderer::formatSummary(char* out, size_t len) const {
    if (!out || len == 0U) return;
    static const char* const PAGE_NAMES[SID_PAGE_TOTAL] = {
        "D.T.E+MPG", "FUEL AVG", "AVG SPD", "SPD WARN", "DIST", "DATE",
        "CLOCK+TEMP", "BOOST+ENG", "BATT+BUS", "SPD+TRIP", "CUSTOM"
    };
    if (displayedWarnId_ < SID_CC_COUNT) {
        snprintf(out, len, "CC:%s", kSidCheckWarns[displayedWarnId_].lines[0].text);
    } else {
        snprintf(out, len, "%s", PAGE_NAMES[activePage_ % SID_PAGE_TOTAL]);
    }
}
