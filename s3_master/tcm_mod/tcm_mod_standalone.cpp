// =============================================================================
// tcm_mod/tcm_mod_standalone.cpp - Standalone TCM Mod Engine, Fail-Closed SD
//                                  Auto-Backup Gate & GMLAN P-Bus Cal Flasher
// =============================================================================
#include "tcm_mod_standalone.h"

#include <Arduino.h>
#include <SD.h>
#include <ctype.h>
#include <driver/uart.h>
#include <esp_attr.h>
#include <esp_heap_caps.h>
#include <stdio.h>
#include <string.h>
#include <time.h>

#include "../user_config.h"
#include "../shared_protocol.h"
#include "../common/icm_link.h"
#include "../shared_state.h"
#include "../user_sd_config.h"
#include "../boot_handoff.h"
#include "../games/game_boot.h"
#include "../icm2_coexist.h"
#include "../icm2_ui.h"
#include "../display_hw.h"
#include "../ui_theme.h"
#include "../err_notify.h"
#include "../dtc_decoder.h"
#include "../saab_diag/saab_diag_standalone.h"
#include "../flasher/flasher_pkg.h"
#include "../flasher/flasher_security.h"
#include "../flasher/flasher_transport.h"

namespace {

// ---- Small Static Control Pointers (all large buffers live in PSRAM s_ws) ----
TcmModWorkspace*      s_ws               = nullptr;
IcmRouter*            s_tcmRouter        = nullptr;
portMUX_TYPE          s_ecuMux           = portMUX_INITIALIZER_UNLOCKED;
TcmEcuLiveSnapshot*   s_ecuPtr           = nullptr; // PSRAM-allocated with s_ws

volatile uint32_t     s_c2LastMs         = 0UL;
volatile uint32_t     s_c1LastMs         = 0UL;
volatile uint32_t     s_lastIbusRxMs     = 0UL;
volatile bool         s_c2Seen           = false;
volatile bool         s_c1Seen           = false;
volatile bool         s_releaseSafe      = false;
volatile bool         s_uartQuiesce      = false;
volatile bool         s_ecmTrafficSeen   = false;
volatile uint32_t     s_lastEcmTrafficMs = 0UL;

// UUDT 0x5E9 / 0x5EA listener for $A9 81 DTC readout
volatile bool         s_uudtListenActive = false;
volatile uint16_t     s_uudtExpectId     = 0x5E9U;
volatile bool         s_uudtEndFrameSeen = false;
volatile uint8_t      s_uudtRawCnt       = 0U;
uint16_t              s_uudtDtcCode[TCM_MOD_MAX_DTCS]{};
uint8_t               s_uudtDtcStat[TCM_MOD_MAX_DTCS]{};

volatile bool         s_workerAbort      = false;
TaskHandle_t          s_workerTask       = nullptr;
IsoTpFlashTransport   s_tp;
uint16_t              s_backupCounter    = 0U;
bool                  s_sessionPreSaveWritten = false;

EXT_RAM_BSS_ATTR IcmCanLogBatchPayload s_tcmBatch;
VehicleStateSnapshot  s_tcmSnap{};

void copyStr(char* dst, size_t cap, const char* src) {
    if (!dst || cap == 0U) return;
    strncpy(dst, src ? src : "", cap - 1U);
    dst[cap - 1U] = '\0';
}

bool endsWithIgnoreCase(const char* s, const char* suffix) {
    if (!s || !suffix) return false;
    const size_t ls = strlen(s);
    const size_t lf = strlen(suffix);
    if (lf > ls) return false;
    return strcasecmp(s + (ls - lf), suffix) == 0;
}

bool containsStockTagIgnoreCase(const char* name) {
    if (!name) return false;
    char up[96];
    size_t i = 0U;
    for (; name[i] && i < (sizeof(up) - 1U); i++) {
        up[i] = static_cast<char>(toupper(static_cast<unsigned char>(name[i])));
    }
    up[i] = '\0';
    return (strstr(up, "_STOCK.") != nullptr) ||
           (strstr(up, "GOLDEN_STOCK") != nullptr);
}

void sanitizeToken(const char* src, char* dst, size_t cap) {
    if (!dst || cap == 0U) return;
    size_t w = 0U;
    if (src) {
        for (size_t i = 0U; src[i] && w < (cap - 1U); i++) {
            const unsigned char c = static_cast<unsigned char>(src[i]);
            if (isalnum(c) || c == '_' || c == '-') {
                dst[w++] = static_cast<char>(c);
            }
        }
    }
    if (w == 0U && cap > 3U) {
        memcpy(dst, "CAL", 4U);
        return;
    }
    dst[w] = '\0';
}

void extractStemFromPath(const char* path, char* outStem, size_t cap) {
    if (!outStem || cap == 0U) return;
    const char* base = path ? strrchr(path, '/') : nullptr;
    base = base ? (base + 1) : (path ? path : "TCM_CAL");
    char tmp[64];
    copyStr(tmp, sizeof(tmp), base);
    char* dot = strrchr(tmp, '.');
    if (dot) *dot = '\0';
    sanitizeToken(tmp, outStem, cap);
}

void formatRtcTimestamp(char* out, size_t cap) {
    VehicleStateSnapshot st{};
    readSnapshot(st);
    if (st.rtcStat >= 1U && st.rtcYear >= 2025U && st.rtcYear <= 2099U &&
        st.rtcMonth >= 1U && st.rtcMonth <= 12U && st.rtcDay >= 1U && st.rtcDay <= 31U &&
        st.rtcHour >= 0 && st.rtcHour <= 23 && st.rtcMin >= 0 && st.rtcMin <= 59) {
        const int sec = (st.rtcSec >= 0 && st.rtcSec <= 59) ? st.rtcSec : 0;
        snprintf(out, cap, "%04u%02u%02u_%02d%02d%02d",
                 static_cast<unsigned>(st.rtcYear),
                 static_cast<unsigned>(st.rtcMonth),
                 static_cast<unsigned>(st.rtcDay),
                 static_cast<int>(st.rtcHour),
                 static_cast<int>(st.rtcMin),
                 sec);
        return;
    }
    const time_t nowT = time(nullptr);
    if (nowT >= 1704067200) {
        struct tm tmv{};
        gmtime_r(&nowT, &tmv);
        if ((tmv.tm_year + 1900) >= 2024) {
            snprintf(out, cap, "%04d%02d%02d_%02d%02d%02d",
                     tmv.tm_year + 1900, tmv.tm_mon + 1, tmv.tm_mday,
                     tmv.tm_hour, tmv.tm_min, tmv.tm_sec);
            return;
        }
    }
    s_backupCounter++;
    snprintf(out, cap, "BOOT%03u_%06lu",
             static_cast<unsigned>(s_backupCounter),
             static_cast<unsigned long>((millis() / 1000UL) % 1000000UL));
}

bool ensureTcmDirsLocked() {
    if (!SD.exists(TCM_MOD_ROOT_DIR) && !SD.mkdir(TCM_MOD_ROOT_DIR)) {
        return false;
    }
    if (!SD.exists(TCM_MOD_BACKUP_DIR) && !SD.mkdir(TCM_MOD_BACKUP_DIR)) {
        return false;
    }
    return true;
}

// Writes `len` bytes to `path` and immediately re-opens & reads back byte-for-byte into `verifyScratch`.
// Caller does NOT hold Spi2Guard; this helper guards SPI2 per 4 KB chunk so LCD rendering stays smooth.
bool writeAndVerifySdFile(const char* path, const uint8_t* src, size_t len, uint8_t* verifyScratch) {
    if (!path || !src || !verifyScratch || len == 0U || !sa::sdReady()) return false;

    {
        Spi2Guard guard(true);
        if (!ensureTcmDirsLocked()) return false;
        if (SD.exists(path)) {
            SD.remove(path);
        }
    }

    File wf;
    {
        Spi2Guard guard(true);
        wf = SD.open(path, FILE_WRITE);
    }
    if (!wf) return false;

    constexpr size_t kChunk = 4096U;
    bool ok = true;
    for (size_t off = 0U; off < len && ok;) {
        const size_t take = ((len - off) > kChunk) ? kChunk : (len - off);
        size_t wr = 0U;
        {
            Spi2Guard guard(true);
            wr = wf.write(src + off, take);
        }
        if (wr != take) ok = false;
        off += take;
    }
    {
        Spi2Guard guard(true);
        wf.flush();
        wf.close();
    }
    if (!ok) {
        Spi2Guard guard(true);
        if (SD.exists(path)) SD.remove(path);
        return false;
    }

    // Read-back byte-for-byte verification
    File rf;
    size_t fsz = 0U;
    {
        Spi2Guard guard(true);
        rf = SD.open(path, FILE_READ);
        if (rf) fsz = rf.size();
    }
    if (!rf || fsz != len) {
        Spi2Guard guard(true);
        if (rf) rf.close();
        if (SD.exists(path)) SD.remove(path);
        return false;
    }

    for (size_t off = 0U; off < len && ok;) {
        const size_t take = ((len - off) > kChunk) ? kChunk : (len - off);
        size_t rd = 0U;
        {
            Spi2Guard guard(true);
            rd = rf.read(verifyScratch + off, take);
        }
        if (rd != take) ok = false;
        off += take;
    }
    {
        Spi2Guard guard(true);
        rf.close();
    }
    if (!ok || memcmp(src, verifyScratch, len) != 0) {
        Spi2Guard guard(true);
        if (SD.exists(path)) SD.remove(path);
        return false;
    }
    return true;
}

bool readSdFileToBuffer(const char* path, uint8_t* dst, size_t maxCap, size_t& outLen) {
    outLen = 0U;
    if (!path || !dst || !sa::sdReady()) return false;
    File rf;
    size_t fsz = 0U;
    {
        Spi2Guard guard(true);
        rf = SD.open(path, FILE_READ);
        if (rf) fsz = rf.size();
    }
    if (!rf) return false;
    if (fsz == 0U || fsz > maxCap) {
        Spi2Guard guard(true);
        rf.close();
        return false;
    }
    constexpr size_t kChunk = 4096U;
    bool ok = true;
    for (size_t off = 0U; off < fsz && ok;) {
        const size_t take = ((fsz - off) > kChunk) ? kChunk : (fsz - off);
        size_t rd = 0U;
        {
            Spi2Guard guard(true);
            rd = rf.read(dst + off, take);
        }
        if (rd != take) ok = false;
        off += take;
    }
    {
        Spi2Guard guard(true);
        rf.close();
    }
    if (!ok) return false;
    outLen = fsz;
    return true;
}

void ecuSetStatus(uint8_t pct, const char* stage, const char* line1, const char* line2 = nullptr) {
    if (!s_ecuPtr) return;
    portENTER_CRITICAL(&s_ecuMux);
    s_ecuPtr->progressPct = pct;
    if (stage) copyStr(s_ecuPtr->stageText, sizeof(s_ecuPtr->stageText), stage);
    if (line1) copyStr(s_ecuPtr->statusLine1, sizeof(s_ecuPtr->statusLine1), line1);
    if (line2) copyStr(s_ecuPtr->statusLine2, sizeof(s_ecuPtr->statusLine2), line2);
    s_ecuPtr->seq++;
    portEXIT_CRITICAL(&s_ecuMux);
}

void notePbusCanRecord(const CanLogRecord& rec, uint32_t nowMs) {
    if (rec.bus_id != ICM_BUS_PBUS || (rec.flags & ICM_CAN_FLAG_SELF_TX) != 0U) return;

    // Passive vehicle / ECM presence detection (0x110 T8 RPM or 0x7E8 T8 diagnostic reply)
    if (rec.can_id == 0x110U || rec.can_id == 0x7E8U) {
        s_ecmTrafficSeen   = true;
        s_lastEcmTrafficMs = (nowMs == 0UL) ? 1UL : nowMs;
        if (s_ecuPtr) {
            portENTER_CRITICAL(&s_ecuMux);
            s_ecuPtr->ecmTrafficDetected   = true;
            s_ecuPtr->benchHarnessOverride = false; // Auto-cancel bench override if ECM/vehicle appears!
            portEXIT_CRITICAL(&s_ecuMux);
        }
    }

    // UUDT $A9 81 DTC stream on 0x5E9 (0x7E9 - 0x200) or 0x5EA (0x7EA - 0x200)
    if (s_uudtListenActive && rec.can_id == s_uudtExpectId && rec.dlc >= 4U && rec.data[0] == 0x81U) {
        const uint16_t raw = static_cast<uint16_t>((static_cast<uint16_t>(rec.data[1]) << 8U) | rec.data[2]);
        const uint8_t  st  = rec.data[3];
        if (raw == 0x0000U) {
            s_uudtEndFrameSeen = true;
        } else if (s_uudtRawCnt < TCM_MOD_MAX_DTCS) {
            bool dup = false;
            for (uint8_t i = 0U; i < s_uudtRawCnt; i++) {
                if (s_uudtDtcCode[i] == raw) {
                    s_uudtDtcStat[i] |= st;
                    dup = true;
                    break;
                }
            }
            if (!dup) {
                s_uudtDtcCode[s_uudtRawCnt] = raw;
                s_uudtDtcStat[s_uudtRawCnt] = st;
                s_uudtRawCnt++;
            }
        }
    }
}

// ---- Core 0 COBS UART1 Packet Handler & Task --------------------------------
void tcmOnPacket(const IcmPacketHeader& hdr, const uint8_t* payload, void* ctx) {
    (void)ctx;
    const uint32_t now     = millis();
    const bool     relayed = (ICM_GET_FLAGS(hdr.ver_flags) & ICM_FLAG_RELAYED) != 0U;
    if (hdr.src_node == ICM_NODE_C6_IBUS_RTC) {
        s_c2LastMs = now;
        s_c2Seen   = true;
    } else if (hdr.src_node == ICM_NODE_C6_PBUS_HPD) {
        s_c1LastMs = now;
        s_c1Seen   = true;
        if (relayed) {
            s_c2LastMs = now;
            s_c2Seen   = true;
        }
    }

    switch (hdr.msg_type) {
        case ICM_MSG_HEARTBEAT:
            if (hdr.payload_len >= 5U) {
                IcmHeartbeatPayload hb{};
                memcpy(&hb, payload, min<size_t>(hdr.payload_len, sizeof(hb)));
                icmS3LinkOnHeartbeat(hdr.src_node, hb, hdr.payload_len, now);
                if (hdr.src_node == ICM_NODE_C6_IBUS_RTC) {
                    const bool ibusLive = (hdr.payload_len >= 6U && (hb.link_flags & ICM_HB_LINK_VALID) != 0U)
                                              ? ((hb.link_flags & ICM_HB_LINK_EXT_LIVE) != 0U)
                                              : ((hb.status_flags & ICM_HB_FLG_BUS_OK) != 0U);
                    s_tcmSnap.ibusOk = ibusLive;
                    if (ibusLive) s_lastIbusRxMs = (now == 0UL) ? 1UL : now;
                } else if (hdr.src_node == ICM_NODE_C6_PBUS_HPD) {
                    const bool pbusLive = (hdr.payload_len >= 6U && (hb.link_flags & ICM_HB_LINK_VALID) != 0U)
                                              ? ((hb.link_flags & ICM_HB_LINK_EXT_LIVE) != 0U)
                                              : ((hb.status_flags & ICM_HB_FLG_BUS_OK) != 0U);
                    if (pbusLive) s_tcmSnap.pbusOk = true;
                }
            }
            break;

        case ICM_MSG_BUS_DIAG:
            if (hdr.payload_len == sizeof(IcmBusDiagPayload)) {
                IcmBusDiagPayload bd{};
                memcpy(&bd, payload, sizeof(bd));
                if (hdr.src_node == ICM_NODE_C6_IBUS_RTC) { s_tcmSnap.c2BusDiag = bd; s_tcmSnap.c2BusDiagValid = true; }
                if (hdr.src_node == ICM_NODE_C6_PBUS_HPD) { s_tcmSnap.c1BusDiag = bd; s_tcmSnap.c1BusDiagValid = true; }
            }
            break;

        case ICM_MSG_CAN_TX_ACK:
            if (hdr.payload_len == sizeof(IcmCanTxAckPayload)) {
                IcmCanTxAckPayload ack{};
                memcpy(&ack, payload, sizeof(ack));
                flasherOnCanTxAck(ack);
            }
            break;

        case ICM_MSG_CAN_BITRATE:
            flasherOnBitrateReply(payload, hdr.payload_len);
            break;

        case ICM_MSG_CAN_LOG_BATCH:
            if (hdr.payload_len >= 6U) {
                memcpy(&s_tcmBatch, payload, hdr.payload_len > sizeof(s_tcmBatch) ? sizeof(s_tcmBatch) : hdr.payload_len);
                const uint8_t cnt = (s_tcmBatch.count > ICM_CAN_BATCH_MAX_RECORDS) ? ICM_CAN_BATCH_MAX_RECORDS : s_tcmBatch.count;
                for (uint8_t i = 0U; i < cnt; i++) {
                    CanLogRecord rec{};
                    rec.ts_ms  = s_tcmBatch.base_ts_ms + s_tcmBatch.records[i].dt_ms;
                    rec.can_id = ICM_UNPACK_CAN_ID(s_tcmBatch.records[i].id_dlc_flags);
                    rec.bus_id = s_tcmBatch.bus_id;
                    rec.dlc    = ICM_UNPACK_CAN_DLC(s_tcmBatch.records[i].id_dlc_flags);
                    if (rec.dlc > 8U) rec.dlc = 8U;
                    rec.flags  = ICM_UNPACK_SELF_TX(s_tcmBatch.records[i].id_dlc_flags) ? ICM_CAN_FLAG_SELF_TX : ICM_CAN_FLAG_NONE;
                    memcpy(rec.data, s_tcmBatch.records[i].data, 8U);
                    flasherOnCanRecord(rec);
                    notePbusCanRecord(rec, now);
                    if (rec.bus_id == ICM_BUS_IBUS && (rec.flags & ICM_CAN_FLAG_SELF_TX) == 0U) {
                        s_tcmSnap.ibusOk = true;
                        s_lastIbusRxMs   = (now == 0UL) ? 1UL : now;
                        if (rec.can_id == 0x247U || rec.can_id == 0x101U) {
                            icm2CoexistTeeToolIbusTx(rec.can_id, rec.dlc, rec.data);
                        }
                    }
                }
            }
            break;

        case ICM_MSG_CAN_FRAME:
            if (hdr.payload_len == sizeof(IcmCanFramePayload)) {
                IcmCanFramePayload f{};
                memcpy(&f, payload, sizeof(f));
                CanLogRecord rec{};
                rec.ts_ms  = f.ts_ms;
                rec.can_id = f.can_id;
                rec.bus_id = f.bus_id;
                rec.dlc    = (f.dlc > 8U) ? 8U : f.dlc;
                rec.flags  = f.frame_flags;
                memcpy(rec.data, f.data, 8U);
                flasherOnCanRecord(rec);
                notePbusCanRecord(rec, now);
                if (rec.bus_id == ICM_BUS_IBUS && (rec.flags & ICM_CAN_FLAG_SELF_TX) == 0U) {
                    s_tcmSnap.ibusOk = true;
                    s_lastIbusRxMs   = (now == 0UL) ? 1UL : now;
                    if (rec.can_id == 0x247U || rec.can_id == 0x101U) {
                        icm2CoexistTeeToolIbusTx(rec.can_id, rec.dlc, rec.data);
                    }
                }
            }
            break;

        case ICM_MSG_RTC_STATUS:
            if (hdr.payload_len == sizeof(IcmRtcStatusPayload)) {
                IcmRtcStatusPayload rs{};
                memcpy(&rs, payload, sizeof(rs));
                s_tcmSnap.rtcYear  = rs.year;
                s_tcmSnap.rtcMonth = rs.month;
                s_tcmSnap.rtcDay   = rs.day;
                s_tcmSnap.rtcHour  = static_cast<int8_t>(rs.hour);
                s_tcmSnap.rtcMin   = static_cast<int8_t>(rs.minute);
                s_tcmSnap.rtcSec   = static_cast<int8_t>(rs.second);
                s_tcmSnap.rtcStat  = rs.rtc_stat;
                (void)icmClockApplyRtc(rs.year, rs.month, rs.day, rs.hour, rs.minute, rs.second, rs.rtc_stat);
            }
            break;

        case ICM_MSG_VIN:
            if (hdr.payload_len == sizeof(IcmVinPayload)) {
                IcmVinPayload v{};
                memcpy(&v, payload, sizeof(v));
                memcpy(s_tcmSnap.vin, v.vin, 17U);
                s_tcmSnap.vin[17] = '\0';
            }
            break;

        case ICM_MSG_POWER_STATE:
            if (hdr.payload_len == sizeof(IcmPowerStatePayload)) {
                IcmPowerStatePayload ps{};
                memcpy(&ps, payload, sizeof(ps));
                s_tcmSnap.powerMode  = ps.power_mode;
                s_tcmSnap.powerFlags = ps.flags;
                s_tcmSnap.ign060Word = static_cast<uint16_t>((static_cast<uint16_t>(ps.key_060[0]) << 8U) | ps.key_060[1]);
                if (ps.key_060[2] > 0U) {
                    s_tcmSnap.batteryMv = static_cast<uint16_t>((static_cast<uint16_t>(ps.key_060[2]) + 30U) * 100U);
                }
            }
            break;

        case ICM_MSG_TELEM_PBUS:
            if (hdr.payload_len >= 19U) {
                IcmTelemPbusPayload tp{};
                memcpy(&tp, payload, min<size_t>(hdr.payload_len, sizeof(tp)));
                s_tcmSnap.pbusOk = (tp.pbus_ok != 0U);
                if (tp.pbus_ok != 0U) {
                    s_tcmSnap.rpm         = tp.rpm;
                    s_tcmSnap.speedKph10  = tp.speed_kph10;
                    s_tcmSnap.speedMph    = static_cast<float>(tp.speed_kph10) * 0.0621371f;
                    s_tcmSnap.atfC        = tp.atf_c;
                    s_tcmSnap.coolantC    = tp.coolant_c;
                    s_tcmSnap.gearPrndm   = tp.gear_prndm;
                    s_tcmSnap.crankStatus = tp.crank_status;
                    s_tcmSnap.lastTelemMs = (now == 0UL) ? 1UL : now;
                    if ((tp.crank_status & ICM_CRANK_ST_SEEN_110) != 0U || tp.rpm > 0U) {
                        s_ecmTrafficSeen   = true;
                        s_lastEcmTrafficMs = (now == 0UL) ? 1UL : now;
                        if (s_ecuPtr) {
                            portENTER_CRITICAL(&s_ecuMux);
                            s_ecuPtr->ecmTrafficDetected   = true;
                            s_ecuPtr->benchHarnessOverride = false;
                            portEXIT_CRITICAL(&s_ecuMux);
                        }
                    }
                }
            }
            break;

        case ICM_MSG_TELEM_FULL:
            if (hdr.payload_len >= 44U) {
                IcmTelemFullPayload tf{};
                memcpy(&tf, payload, min<size_t>(hdr.payload_len, sizeof(tf)));
                s_tcmSnap.pbusOk      = (tf.pbus_ok != 0U);
                s_tcmSnap.ibusOk      = (tf.ibus_ok != 0U);
                s_tcmSnap.ign060Word  = tf.ign_060_word;
                if (tf.battery_mv > 0U) s_tcmSnap.batteryMv = tf.battery_mv;
                s_tcmSnap.gearPrndm   = tf.gear_prndm;
                s_tcmSnap.atfC        = tf.atf_c;
                s_tcmSnap.coolantC    = tf.coolant_c;
                s_tcmSnap.crankStatus = tf.crank_status;
                if (tf.rtc_stat >= 1U && tf.rtc_year >= 2025U) {
                    s_tcmSnap.rtcYear  = tf.rtc_year;
                    s_tcmSnap.rtcMonth = tf.rtc_month;
                    s_tcmSnap.rtcDay   = tf.rtc_day;
                    s_tcmSnap.rtcHour  = tf.rtc_hour;
                    s_tcmSnap.rtcMin   = tf.rtc_min;
                    s_tcmSnap.rtcSec   = tf.rtc_sec;
                    s_tcmSnap.rtcStat  = tf.rtc_stat;
                    if (tf.rtc_hour >= 0 && tf.rtc_min >= 0 && tf.rtc_sec >= 0) {
                        (void)icmClockApplyRtc(tf.rtc_year, tf.rtc_month, tf.rtc_day,
                                               static_cast<uint8_t>(tf.rtc_hour),
                                               static_cast<uint8_t>(tf.rtc_min),
                                               static_cast<uint8_t>(tf.rtc_sec),
                                               tf.rtc_stat);
                    }
                }
                if (tf.pbus_ok != 0U || tf.ibus_ok != 0U) {
                    s_tcmSnap.rpm         = tf.rpm;
                    s_tcmSnap.speedKph10  = tf.speed_kph10;
                    s_tcmSnap.speedMph    = static_cast<float>(tf.speed_kph10) * 0.0621371f;
                    s_tcmSnap.lastTelemMs = (now == 0UL) ? 1UL : now;
                }
                if ((tf.crank_status & ICM_CRANK_ST_SEEN_110) != 0U || tf.rpm > 0U) {
                    s_ecmTrafficSeen   = true;
                    s_lastEcmTrafficMs = (now == 0UL) ? 1UL : now;
                    if (s_ecuPtr) {
                        portENTER_CRITICAL(&s_ecuMux);
                        s_ecuPtr->ecmTrafficDetected   = true;
                        s_ecuPtr->benchHarnessOverride = false;
                        portEXIT_CRITICAL(&s_ecuMux);
                    }
                }
            }
            break;

        default:
            break;
    }
}

void tcmUartTask(void* arg) {
    (void)arg;
    uint32_t lastHbMs     = 0UL;
    uint32_t lastSnapMs   = 0UL;
    uint8_t  prevMask     = 0xFFU;
    bool     wasJobActive = false;

    // Request immediate DS1339 RTC status from C6_2 so auto-backups get exact wall-clock timestamps
    if (s_tcmRouter) {
        s_tcmRouter->send(ICM_NODE_C6_IBUS_RTC, ICM_MSG_RTC_STATUS, ICM_FLAG_HIGH_PRIO, nullptr, 0U);
    }

    for (;;) {
        if (s_uartQuiesce) {
            vTaskDelay(pdMS_TO_TICKS(10));
            continue;
        }
        s_tcmRouter->poll(tcmOnPacket, nullptr);
        flasherServiceUart(*s_tcmRouter);

        // STRICT RULE: Assert ICM_HB_FLG_FLASH_SAFE | ICM_HB_FLG_STREAM_PBUS ONLY during active
        // TCM diagnostic / flash sessions (when IsoTpFlashTransport holds flasherBusSessionActive).
        const bool jobActive = !s_releaseSafe && flasherBusSessionActive();
        const bool ignActive = !s_releaseSafe && !jobActive &&
                               ((s_tcmSnap.powerMode >= ICM_PWR_IGN_ON) ||
                                ((s_tcmSnap.powerFlags & ICM_PWR_FLG_IGN_ON) != 0U) ||
                                (s_tcmSnap.ign060Word != 0U));
        icm2CoexistTick(ignActive, true);
        s_tcmRouter->serviceTx();

        const uint32_t now = millis();
        const uint8_t mask = jobActive
                                 ? static_cast<uint8_t>(ICM_HB_FLG_FLASH_SAFE |
                                                        (flasherBusStreamWanted(ICM_BUS_PBUS)
                                                             ? static_cast<uint8_t>(ICM_HB_FLG_STREAM_PBUS)
                                                             : 0U))
                                 : 0U;
        if (mask != prevMask || (now - lastHbMs) >= 250UL) {
            prevMask = mask;
            lastHbMs = now;
            IcmHeartbeatPayload hb{};
            hb.uptime_ms    = now;
            hb.status_flags = static_cast<uint8_t>((sa::sdReady() ? static_cast<uint8_t>(ICM_HB_FLG_BUS_OK) : 0U) |
                                                   static_cast<uint8_t>(ICM_HB_FLG_PEER_OK) | mask);
            hb.uart_drops   = s_tcmRouter->uartDrops() + s_tcmRouter->seqDrops();
            hb.crc_errors   = static_cast<uint16_t>(s_tcmRouter->crcErrors() > 0xFFFFU ? 0xFFFFU : s_tcmRouter->crcErrors());
            s_tcmRouter->send(ICM_NODE_BROADCAST, ICM_MSG_HEARTBEAT, ICM_FLAG_HIGH_PRIO, &hb, sizeof(hb));
        }

        if (wasJobActive && !jobActive && !s_releaseSafe) {
            IcmSysSleepPayload wake{};
            wake.action      = ICM_SYS_WAKE;
            wake.wake_source = ICM_BUS_NONE;
            wake.flags       = 0U;
            s_tcmRouter->send(ICM_NODE_BROADCAST, ICM_MSG_SYS_SLEEP, ICM_FLAG_HIGH_PRIO, &wake, sizeof(wake));
            s_tcmRouter->serviceTx();
        }
        wasJobActive = jobActive;

        if ((now - lastSnapMs) >= 50UL) {
            lastSnapMs = now;
            if (s_lastIbusRxMs != 0UL && (now - s_lastIbusRxMs) > 4000UL) {
                s_tcmSnap.ibusOk = false;
            }
            s_tcmSnap.c2LinkOk   = s_c2Seen && (now - s_c2LastMs) <= VehicleStateSnapshot::ICM_NODE_LINK_TIMEOUT_MS;
            s_tcmSnap.c1LinkOk   = s_c1Seen && (now - s_c1LastMs) <= VehicleStateSnapshot::ICM_NODE_LINK_TIMEOUT_MS;
            s_tcmSnap.c2LastRxMs = s_c2LastMs;
            s_tcmSnap.c1LastRxMs = s_c1LastMs;
            s_tcmSnap.sdReady    = sa::sdReady();
            writeSnapshot(s_tcmSnap);
            icmS3LinkService(now, s_tcmSnap.c1LinkOk, s_tcmSnap.c2LinkOk);
            if (icmS3TakeBusDiagPollRequest()) {
                s_tcmRouter->send(ICM_NODE_BROADCAST, ICM_MSG_BUS_DIAG, ICM_FLAG_HIGH_PRIO, nullptr, 0U);
            }
        }

        UiOutboundCmd dropCmd{};
        while (g_uiCmdQueue && xQueueReceive(g_uiCmdQueue, &dropCmd, 0) == pdTRUE) {
        }
        vTaskDelay(pdMS_TO_TICKS(1));
    }
}

// =============================================================================
// GMLAN P-Bus TCM Diagnostic & Flash Worker Helpers
// =============================================================================
bool openPbusTransport(uint16_t txId, uint16_t rxId, uint16_t tpMs, uint32_t p2StarMs,
                       bool manageSession, String& errOut) {
    FlashTransportConfig cfg{};
    cfg.busId           = ICM_BUS_PBUS;
    cfg.txId            = txId;
    cfg.rxId            = rxId;
    cfg.funcId          = 0x101U;
    cfg.hasFuncId       = true;
    cfg.nominalBitrate  = 500000UL;
    cfg.progBitrate     = 500000UL;
    cfg.testerPresentMs = tpMs;
    cfg.functionalTp    = true;
    cfg.p2Ms            = 1200UL;
    cfg.p2StarMs        = p2StarMs;
    cfg.manageSession   = manageSession;
    return s_tp.begin(cfg, &flasherC6Port(), nullptr, errOut);
}

void decode1ADidAsciiOrU32(const uint8_t* resp, size_t respLen, char* outStr, size_t outCap) {
    if (!outStr || outCap == 0U) return;
    outStr[0] = '\0';
    if (!resp || respLen <= 2U || resp[0] != 0x5AU) return;
    const uint8_t* d = resp + 2U;
    const size_t   n = respLen - 2U;

    bool allPrintable = (n >= 2U);
    for (size_t i = 0U; i < n; i++) {
        if (d[i] == 0x00U) break;
        if (d[i] < 0x20U || d[i] > 0x7EU) {
            allPrintable = false;
            break;
        }
    }
    if (allPrintable && (n >= 5U || n == 2U)) {
        size_t w = 0U;
        for (size_t i = 0U; i < n && w < (outCap - 1U); i++) {
            if (d[i] == 0x00U) break;
            outStr[w++] = static_cast<char>(d[i]);
        }
        while (w > 0U && outStr[w - 1U] == ' ') w--;
        outStr[w] = '\0';
        return;
    }
    if (n == 4U) {
        const uint32_t pn = tcmGetBe32(d);
        if (pn > 0UL && pn <= 999999999UL) {
            snprintf(outStr, outCap, "%lu", static_cast<unsigned long>(pn));
            return;
        }
    }
}

bool probeAndDetectTcmChannel(uint16_t& outTxId, uint16_t& outRxId,
                              uint8_t* respBuf, size_t respCap, char* errMsg, size_t errCap) {
    VehicleStateSnapshot snap{};
    readSnapshot(snap);
    if (!snap.c1LinkOk) {
        copyStr(errMsg, errCap, "C6_1 P-BUS BRIDGE OFFLINE");
        return false;
    }

    // Begin P-Bus session once on 0x7E1/0x7E9; also passively check 0x7E0->0x7E8 ECM presence
    String tpErr;
    if (!openPbusTransport(0x7E1U, 0x7E9U, 0U, 3000UL, true, tpErr)) {
        snprintf(errMsg, errCap, "BUS OPEN FAIL: %.38s", tpErr.c_str());
        return false;
    }

    size_t rLen = 0U;
    const uint8_t req3E[1]   = { 0x3EU };
    const uint8_t reqC2[2]   = { 0x1AU, 0xC2U };

    // 1. Probe primary NG 9-3 AW55 / SH7055 TCM channel 0x7E1 / 0x7E9
    FlashReqResult r = s_tp.request(reqC2, sizeof(reqC2), respBuf, respCap, rLen, 500UL, 1500UL);
    if (r != FLASH_REQ_OK && r != FLASH_REQ_NRC) {
        r = s_tp.request(req3E, sizeof(req3E), respBuf, respCap, rLen, 450UL, 1000UL);
    }
    if (r == FLASH_REQ_OK || r == FLASH_REQ_NRC) {
        outTxId = 0x7E1U;
        outRxId = 0x7E9U;
    } else {
        // 2. Fallback probe for early MY2003 TCM address 0x7E2 / 0x7EA
        s_tp.end();
        if (!openPbusTransport(0x7E2U, 0x7EAU, 0U, 3000UL, false, tpErr)) {
            flasherC6Port().endSession();
            snprintf(errMsg, errCap, "0x7E2 OPEN FAIL: %.34s", tpErr.c_str());
            return false;
        }
        // Re-open with manageSession=true so stream remains active
        s_tp.end();
        if (!openPbusTransport(0x7E2U, 0x7EAU, 0U, 3000UL, true, tpErr)) {
            snprintf(errMsg, errCap, "0x7E2 SESSION FAIL: %.32s", tpErr.c_str());
            return false;
        }
        r = s_tp.request(reqC2, sizeof(reqC2), respBuf, respCap, rLen, 500UL, 1500UL);
        if (r != FLASH_REQ_OK && r != FLASH_REQ_NRC) {
            r = s_tp.request(req3E, sizeof(req3E), respBuf, respCap, rLen, 450UL, 1000UL);
        }
        if (r == FLASH_REQ_OK || r == FLASH_REQ_NRC) {
            outTxId = 0x7E2U;
            outRxId = 0x7EAU;
        } else {
            s_tp.end();
            copyStr(errMsg, errCap, "NO TCM RESPONSE ON 0x7E1 OR 0x7E2");
            return false;
        }
    }

    if (s_ecuPtr) {
        portENTER_CRITICAL(&s_ecuMux);
        s_ecuPtr->detectedTxId = outTxId;
        s_ecuPtr->detectedRxId = outRxId;
        s_ecuPtr->seq++;
        portEXIT_CRITICAL(&s_ecuMux);
    }
    return true;
}

// Non-intrusive 1-frame check for ECM 0x7E8 when bench harness override is evaluated
void quickProbeEcmPresence() {
    if (s_ecmTrafficSeen) return;
    // Send single-frame TesterPresent [01 3E 00...] to 0x7E0; if ECM is on bus, 0x7E8 answers -> notePbusCanRecord catches it!
    const uint8_t sf3E[8] = { 0x01U, 0x3EU, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U };
    (void)flasherC6Port().sendFrame(ICM_BUS_PBUS, 0x7E0U, sf3E, 8U, 0UL);
    s_tp.drainRx(110U);
}

bool readTcmIdentOnOpenTp(uint8_t* respBuf, size_t respCap) {
    if (!s_ecuPtr) return false;
    size_t rLen = 0U;

    char hwPn[17]  = "";
    char osPn[17]  = "";
    char calPn[17] = "";
    char alpha[4]  = "";
    char vin[18]   = "";
    char pdate[12] = "";

    const uint8_t qC1[2] = { 0x1AU, 0xC1U };
    if (s_tp.request(qC1, 2U, respBuf, respCap, rLen, 800UL) == FLASH_REQ_OK) {
        decode1ADidAsciiOrU32(respBuf, rLen, hwPn, sizeof(hwPn));
    }
    const uint8_t qC2[2] = { 0x1AU, 0xC2U };
    if (s_tp.request(qC2, 2U, respBuf, respCap, rLen, 800UL) == FLASH_REQ_OK) {
        decode1ADidAsciiOrU32(respBuf, rLen, osPn, sizeof(osPn));
    }
    const uint8_t qC3[2] = { 0x1AU, 0xC3U };
    if (s_tp.request(qC3, 2U, respBuf, respCap, rLen, 800UL) == FLASH_REQ_OK) {
        decode1ADidAsciiOrU32(respBuf, rLen, calPn, sizeof(calPn));
    }
    if (hwPn[0] == '\0') {
        const uint8_t qCB[2] = { 0x1AU, 0xCBU };
        if (s_tp.request(qCB, 2U, respBuf, respCap, rLen, 800UL) == FLASH_REQ_OK) {
            decode1ADidAsciiOrU32(respBuf, rLen, hwPn, sizeof(hwPn));
        }
    }
    const uint8_t qDB[2] = { 0x1AU, 0xDBU };
    if (s_tp.request(qDB, 2U, respBuf, respCap, rLen, 600UL) == FLASH_REQ_OK) {
        decode1ADidAsciiOrU32(respBuf, rLen, alpha, sizeof(alpha));
    }
    const uint8_t q99[2] = { 0x1AU, 0x99U };
    if (s_tp.request(q99, 2U, respBuf, respCap, rLen, 600UL) == FLASH_REQ_OK && rLen >= 6U && respBuf[0] == 0x5AU) {
        snprintf(pdate, sizeof(pdate), "%02X%02X-%02X-%02X",
                 respBuf[2], respBuf[3], respBuf[4], respBuf[5]);
    }

    // VIN: try $1A 90 first; 55560822AA implements OBD Mode $09 PID $02 for VIN (@0x04DE94)
    const uint8_t q90[2] = { 0x1AU, 0x90U };
    if (s_tp.request(q90, 2U, respBuf, respCap, rLen, 600UL) == FLASH_REQ_OK && rLen >= 19U && respBuf[0] == 0x5AU) {
        memcpy(vin, respBuf + 2U, 17U);
        vin[17] = '\0';
    } else {
        const uint8_t q0902[2] = { 0x09U, 0x02U };
        if (s_tp.request(q0902, 2U, respBuf, respCap, rLen, 800UL) == FLASH_REQ_OK && rLen >= 20U && respBuf[0] == 0x49U) {
            const size_t vOff = rLen - 17U;
            bool okVin = true;
            for (size_t k = 0U; k < 17U; k++) {
                const uint8_t ch = respBuf[vOff + k];
                if (ch < 0x20U || ch > 0x7EU) { okVin = false; break; }
            }
            if (okVin) {
                memcpy(vin, respBuf + vOff, 17U);
                vin[17] = '\0';
            }
        }
    }
    if (vin[0] == '\0') {
        VehicleStateSnapshot st{};
        readSnapshot(st);
        if (strlen(st.vin) == 17U) {
            copyStr(vin, sizeof(vin), st.vin);
        } else {
            copyStr(vin, sizeof(vin), "BENCH_TCM");
        }
    }

    const bool gotAny = (osPn[0] != '\0') || (calPn[0] != '\0') || (hwPn[0] != '\0');
    portENTER_CRITICAL(&s_ecuMux);
    s_ecuPtr->identValid = gotAny;
    copyStr(s_ecuPtr->liveHwPn,     sizeof(s_ecuPtr->liveHwPn),     hwPn[0]  ? hwPn  : "--");
    copyStr(s_ecuPtr->liveOsPn,     sizeof(s_ecuPtr->liveOsPn),     osPn[0]  ? osPn  : "--");
    copyStr(s_ecuPtr->liveCalPn,    sizeof(s_ecuPtr->liveCalPn),    calPn[0] ? calPn : "--");
    copyStr(s_ecuPtr->liveAlpha,    sizeof(s_ecuPtr->liveAlpha),    alpha[0] ? alpha : "AA");
    copyStr(s_ecuPtr->liveVin,      sizeof(s_ecuPtr->liveVin),      vin);
    copyStr(s_ecuPtr->liveProgDate, sizeof(s_ecuPtr->liveProgDate), pdate[0] ? pdate : "--");
    s_ecuPtr->seq++;
    portEXIT_CRITICAL(&s_ecuMux);
    return gotAny;
}

bool unlockTcmSecurity032F(uint16_t rxId, bool inBootMode,
                           uint8_t* respBuf, size_t respCap, char* errMsg, size_t errCap) {
    FlashSecuritySpec spec{};
    copyStr(spec.algo, sizeof(spec.algo), "0x032F");
    spec.level      = 0x01U;
    spec.hasSecAlgo = true;
    spec.secAlgo    = 0x032FU;

    const uint8_t seedReq[2] = { 0x27U, 0x01U };
    const uint8_t max37Retries = inBootMode ? 5U : 2U;
    size_t rLen = 0U;

    FlashReqResult sr = FLASH_REQ_TIMEOUT;
    for (uint8_t r37 = 0U; r37 <= max37Retries; r37++) {
        if (s_workerAbort) {
            copyStr(errMsg, errCap, "ABORTED BY USER");
            return false;
        }
        sr = s_tp.request(seedReq, sizeof(seedReq), respBuf, respCap, rLen, 1200UL, 5000UL);
        if (sr == FLASH_REQ_NRC && s_tp.lastNrc() == 0x37U && r37 < max37Retries) {
            char waitTxt[48];
            snprintf(waitTxt, sizeof(waitTxt), "SEC DELAY 0x37 - WAIT 2S (%u/%u)",
                     static_cast<unsigned>(r37 + 1U), static_cast<unsigned>(max37Retries));
            ecuSetStatus(s_ecuPtr ? s_ecuPtr->progressPct : 10U, "$27 SECURITY", waitTxt);
            s_tp.drainRx(2000U);
            continue;
        }
        break;
    }

    if (sr != FLASH_REQ_OK || rLen < 4U || respBuf[0] != 0x67U || respBuf[1] != 0x01U) {
        if (sr == FLASH_REQ_NRC) {
            snprintf(errMsg, errCap, "$27 SEED NRC 0x%02X (%s)", s_tp.lastNrc(), flasherNrcStr(s_tp.lastNrc()));
        } else {
            snprintf(errMsg, errCap, "$27 SEED FAILED (%s)", flasherReqResultStr(sr));
        }
        return false;
    }

    uint8_t key[FLASHER_SEC_MAX_KEY_BYTES]{};
    size_t  keyLen = sizeof(key);
    String  secSt;
    flasherSetSecurityContext("TCM", rxId);
    const FlashSecurityEvalStatus ev = flasherEvaluateSecuritySeed(
        spec, 0x01U, respBuf + 2U, rLen - 2U, key, keyLen, nullptr, secSt);
    flasherSetSecurityContext(nullptr, 0U);

    if (ev == FLASH_SEC_ALREADY_UNLOCKED) {
        return true;
    }
    if (ev != FLASH_SEC_KEY_READY || keyLen == 0U) {
        snprintf(errMsg, errCap, "$27 KEY CALC FAIL: %.36s", secSt.c_str());
        return false;
    }

    uint8_t keyReq[2U + FLASHER_SEC_MAX_KEY_BYTES]{};
    keyReq[0] = 0x27U;
    keyReq[1] = 0x02U;
    memcpy(keyReq + 2U, key, keyLen);
    const FlashReqResult kr = s_tp.request(keyReq, 2U + keyLen, respBuf, respCap, rLen, 1200UL, 5000UL);
    if (kr != FLASH_REQ_OK || rLen < 2U || respBuf[0] != 0x67U || respBuf[1] != 0x02U) {
        if (kr == FLASH_REQ_NRC) {
            snprintf(errMsg, errCap, "$27 KEY NRC 0x%02X (%s)", s_tp.lastNrc(), flasherNrcStr(s_tp.lastNrc()));
        } else {
            snprintf(errMsg, errCap, "$27 KEY FAILED (%s)", flasherReqResultStr(kr));
        }
        return false;
    }
    return true;
}

void sendReturnToNormal20() {
    if (!s_tp.isActive()) return;
    s_tp.clearAbort();
    s_tp.clearAckFails();
    s_tp.setTesterPresentEnabled(false);
    s_tp.drainRx(200U);

    const uint8_t r20 = 0x20U;
    for (uint8_t k = 0U; k < 3U; k++) {
        if (s_tp.sendFunctional(&r20, 1U)) {
            s_tp.flushTx(FLASHER_TX_ACK_TIMEOUT_MS);
        }
        s_tp.drainRx(60U);
    }
    uint8_t rb[16]{};
    size_t  rl = 0U;
    (void)s_tp.request(&r20, 1U, rb, sizeof(rb), rl, 250UL, 0UL);
    s_tp.flushTx(FLASHER_TX_ACK_TIMEOUT_MS);
    s_tp.drainRx(120U);
}

bool checkInterlocksForFlash(bool requireLiveIdentMatch, char* reasonOut, size_t reasonCap) {
    if (!s_ws || !s_ws->calLoaded || !s_ws->calInfo.validMagic) {
        copyStr(reasonOut, reasonCap, "NO VALID AW55 CALIBRATION LOADED");
        return false;
    }
    if (!s_ws->calInfo.validTailTable) {
        copyStr(reasonOut, reasonCap, "INVALID 0xFFE0 TAIL CHECKSUM TABLE");
        return false;
    }

    // 1. Re-verify safety clamps & 0xFFF4 SH7055 checksum
    char clampErr[48] = "";
    if (!tcmVerifyFamilySafetyClamps(s_ws->baseCal, s_ws->workCal, s_ws->params.maxRpmCap,
                                     s_ws->calInfo.gearRatioX1000, true, clampErr, sizeof(clampErr))) {
        snprintf(reasonOut, reasonCap, "CLAMP FAIL: %.42s", clampErr);
        return false;
    }
    const uint32_t storedCsum = tcmGetBe32(s_ws->workCal + s_ws->calInfo.csum0Off);
    const uint32_t expectCsum = recalcTcmCalChecksum(s_ws->baseCal, s_ws->workCal);
    if (storedCsum != expectCsum) {
        copyStr(reasonOut, reasonCap, "0xFFF4 CHECKSUM MISMATCH");
        return false;
    }

    // 2. Verify 20-byte GBF header
    uint8_t hdr20[20]{};
    tcmBuildGbfHeader20(s_ws->calInfo, s_ws->baseCal, s_ws->workCal, hdr20);
    if (!tcmValidateGbfHeader20(hdr20)) {
        copyStr(reasonOut, reasonCap, "INVALID 20-BYTE GBF HEADER");
        return false;
    }

    // 3. Verify Pre-Flash Auto-Backup on SD ONLY when flashing modified calibration (requireLiveIdentMatch == true && isModified)
    if (requireLiveIdentMatch && tcmModIsModified()) {
        bool createdNew = false;
        char bakMsg[64] = "";
        if (!tcmModGateBeforeEditOrFlash(&createdNew, bakMsg, sizeof(bakMsg))) {
            copyStr(reasonOut, reasonCap, "SD CARD AUTO-BACKUP FAILED - LOCKED");
            return false;
        }
    }

    // 4. Live vehicle safety interlocks (C6_1 online, RPM==0, Speed==0, Vbat >= 12.2V or Bench Override)
    VehicleStateSnapshot st{};
    readSnapshot(st);
    if (!st.c1LinkOk) {
        copyStr(reasonOut, reasonCap, "C6_1 P-BUS BRIDGE OFFLINE");
        return false;
    }
    if (st.rpm > 0U) {
        copyStr(reasonOut, reasonCap, "STOP ENGINE FIRST (RPM MUST BE 0)");
        return false;
    }
    if (st.speedKph10 > 0U) {
        copyStr(reasonOut, reasonCap, "PARK VEHICLE FIRST (SPEED MUST BE 0)");
        return false;
    }

    bool benchOv = false;
    bool ecmSeen = s_ecmTrafficSeen;
    if (s_ecuPtr) {
        portENTER_CRITICAL(&s_ecuMux);
        benchOv = s_ecuPtr->benchHarnessOverride && !s_ecuPtr->ecmTrafficDetected;
        if (s_ecuPtr->ecmTrafficDetected) ecmSeen = true;
        portEXIT_CRITICAL(&s_ecuMux);
    }
    if (ecmSeen) benchOv = false;

    if (st.batteryMv < 12200U) {
        if (!benchOv) {
            if (st.batteryMv == 0U && !ecmSeen) {
                copyStr(reasonOut, reasonCap, "NO 0x060 VBAT (USE BENCH OVERRIDE IF ON BENCH)");
            } else {
                snprintf(reasonOut, reasonCap, "LOW BATTERY %u.%02uV (NEED >= 12.20V)",
                         static_cast<unsigned>(st.batteryMv / 1000U),
                         static_cast<unsigned>((st.batteryMv % 1000U) / 10U));
            }
            return false;
        }
    }

    // 5. Security provider 0x032F readiness
    String secStatus;
    if (!flasherSecurityProviderAvailable("0x032F", secStatus)) {
        copyStr(reasonOut, reasonCap,
                secStatus.length() > 0 ? secStatus.c_str() : "OPEN SECURITY ACCESS WITH AUTHORIZED TECH2.BIN");
        return false;
    }

    // 6. Exact OS PN match ($1A C2 == loaded Cal's OS PN, e.g. "55560822")
    if (requireLiveIdentMatch && s_ecuPtr) {
        char liveOs[17] = "";
        bool idOk = false;
        portENTER_CRITICAL(&s_ecuMux);
        idOk = s_ecuPtr->identValid;
        copyStr(liveOs, sizeof(liveOs), s_ecuPtr->liveOsPn);
        portEXIT_CRITICAL(&s_ecuMux);

        if (!idOk || liveOs[0] == '\0' || strcmp(liveOs, "--") == 0) {
            copyStr(reasonOut, reasonCap, "LIVE TCM OS PN UNKNOWN - READ IDs FIRST");
            return false;
        }
        if (strcmp(liveOs, s_ws->calInfo.osPn) != 0) {
            snprintf(reasonOut, reasonCap, "OS MISMATCH: ECU %s != CAL %s",
                     liveOs, s_ws->calInfo.osPn);
            return false;
        }
    }

    copyStr(reasonOut, reasonCap, "PRE-FLASH GATES VERIFIED OK");
    return true;
}

// ---- Worker Job Implementations ---------------------------------------------
bool jobReadIdsAndBackup(uint8_t* reqBuf, uint8_t* respBuf, size_t bufCap) {
    (void)reqBuf;
    uint16_t txId = 0U, rxId = 0U;
    char err[64] = "";
    ecuSetStatus(5U, "PROBING P-BUS", "Probing TCM on 0x7E1 / 0x7E2...");
    if (!probeAndDetectTcmChannel(txId, rxId, respBuf, bufCap, err, sizeof(err))) {
        ecuSetStatus(0U, "NO TCM", err, "Check ignition ON & P-Bus link");
        return false;
    }
    quickProbeEcmPresence();

    char chanMsg[48];
    snprintf(chanMsg, sizeof(chanMsg), "TCM found @ 0x%03X/0x%03X - reading $1A...", txId, rxId);
    ecuSetStatus(12U, "READING $1A IDs", chanMsg);
    if (!readTcmIdentOnOpenTp(respBuf, bufCap)) {
        s_tp.end();
        ecuSetStatus(0U, "$1A FAILED", "TCM did not return $1A C1/C2/C3 IDs");
        return false;
    }

    char liveVin[18] = "", liveOs[17] = "", liveCal[17] = "";
    portENTER_CRITICAL(&s_ecuMux);
    copyStr(liveVin, sizeof(liveVin), s_ecuPtr->liveVin);
    copyStr(liveOs,  sizeof(liveOs),  s_ecuPtr->liveOsPn);
    copyStr(liveCal, sizeof(liveCal), s_ecuPtr->liveCalPn);
    portEXIT_CRITICAL(&s_ecuMux);

    // Attempt live 64 KB $23 ReadMemoryByAddress on 0x070000..0x07FFFF (128 B chunks = 512 reads)
    ecuSetStatus(15U, "PROBING $23", "Testing $23 ReadMemoryByAddress @ 0x070000...");
    const uint8_t probe23[6] = { 0x23U, 0x07U, 0x00U, 0x00U, 0x00U, 0x80U };
    size_t rLen = 0U;
    FlashReqResult pr = s_tp.request(probe23, sizeof(probe23), respBuf, bufCap, rLen, 1000UL, 3000UL);
    if (pr == FLASH_REQ_NRC && s_tp.lastNrc() == 0x33U) {
        // Security gated on an alternate variant -> try $27 0x032F unlock and re-probe
        char secErr[48] = "";
        if (unlockTcmSecurity032F(rxId, false, respBuf, bufCap, secErr, sizeof(secErr))) {
            pr = s_tp.request(probe23, sizeof(probe23), respBuf, bufCap, rLen, 1000UL, 3000UL);
        }
    }

    if (pr == FLASH_REQ_OK && rLen == (4U + 128U) && respBuf[0] == 0x63U) {
        portENTER_CRITICAL(&s_ecuMux);
        s_ecuPtr->rm23Supported = true;
        portEXIT_CRITICAL(&s_ecuMux);

        // Dump full 64 KB live calibration into s_ws->scratch (first 64 KB) while keeping baseCal intact until verified
        uint8_t* dumpBuf = s_ws->scratch;
        memcpy(dumpBuf, respBuf + 4U, 128U);

        for (uint32_t off = 128UL; off < TCM_AW55_CAL_SIZE; off += 128UL) {
            if (s_workerAbort) {
                s_tp.end();
                ecuSetStatus(0U, "ABORTED", "Live $23 backup cancelled by user");
                return false;
            }
            const uint32_t addr = TCM_AW55_CAL_FLASH_ADDR + off;
            const uint8_t req23[6] = {
                0x23U,
                static_cast<uint8_t>((addr >> 16U) & 0xFFU),
                static_cast<uint8_t>((addr >> 8U) & 0xFFU),
                static_cast<uint8_t>(addr & 0xFFU),
                0x00U,
                0x80U
            };
            FlashReqResult rr = s_tp.request(req23, sizeof(req23), respBuf, bufCap, rLen, 1000UL, 3000UL);
            if (rr == FLASH_REQ_TIMEOUT && !s_workerAbort) {
                s_tp.drainRx(30U);
                rr = s_tp.request(req23, sizeof(req23), respBuf, bufCap, rLen, 1000UL, 3000UL);
            }
            if (rr != FLASH_REQ_OK || rLen != (4U + 128U) || respBuf[0] != 0x63U) {
                s_tp.end();
                char failTxt[64];
                snprintf(failTxt, sizeof(failTxt), "$23 FAIL @ 0x%06lX (%s)",
                         static_cast<unsigned long>(addr), flasherReqResultStr(rr));
                ecuSetStatus(0U, "$23 READ FAIL", failTxt);
                return false;
            }
            memcpy(dumpBuf + off, respBuf + 4U, 128U);
            if ((off & 0x07FFUL) == 0UL) {
                const uint8_t pct = static_cast<uint8_t>(15UL + (off * 75UL) / TCM_AW55_CAL_SIZE);
                char progTxt[56];
                snprintf(progTxt, sizeof(progTxt), "Reading 0x%06lX (%lu / 64 KB)",
                         static_cast<unsigned long>(addr), static_cast<unsigned long>(off / 1024UL));
                ecuSetStatus(pct, "READING 64KB ($23)", progTxt);
            }
        }
        s_tp.end(); // Release P-Bus FLASH_SAFE before SD file write + readback verification!

        char vinTok[20], calTok[20];
        sanitizeToken(liveVin, vinTok, sizeof(vinTok));
        sanitizeToken(liveCal[0] ? liveCal : "CAL", calTok, sizeof(calTok));
        char outPath[96];
        snprintf(outPath, sizeof(outPath), "%s/ECU_LIVE_%s_%s.bin", TCM_MOD_BACKUP_DIR, vinTok, calTok);

        ecuSetStatus(92U, "SAVING TO SD", outPath);
        // Allocate temporary 64 KB verify buffer in PSRAM so dumpBuf (s_ws->scratch) is compared cleanly
        uint8_t* verBuf = static_cast<uint8_t*>(heap_caps_malloc(TCM_AW55_CAL_SIZE, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
        if (!verBuf) {
            ecuSetStatus(0U, "PSRAM ERR", "Could not allocate 64 KB verify buffer");
            return false;
        }
        const bool savedOk = writeAndVerifySdFile(outPath, dumpBuf, TCM_AW55_CAL_SIZE, verBuf);
        // Also seed immutable GOLDEN_STOCK if not yet present and magic is valid
        if (savedOk && tcmGetBe32(dumpBuf) == TCM_AW55_MAGIC_BE) {
            char goldPath[96];
            snprintf(goldPath, sizeof(goldPath), "%s/%s_GOLDEN_STOCK.bin", TCM_MOD_BACKUP_DIR, calTok);
            bool goldExists = false;
            {
                Spi2Guard guard(true);
                goldExists = SD.exists(goldPath);
            }
            if (!goldExists) {
                (void)writeAndVerifySdFile(goldPath, dumpBuf, TCM_AW55_CAL_SIZE, verBuf);
            }
        }
        heap_caps_free(verBuf);

        if (!savedOk) {
            ecuSetStatus(0U, "SD WRITE FAIL", "Failed byte-for-byte readback on SD!");
            return false;
        }
        tcmModScanFiles();
        char l1[64], l2[64];
        snprintf(l1, sizeof(l1), "OS:%s CAL:%s VIN:%s", liveOs, liveCal, liveVin);
        const char* bn = strrchr(outPath, '/');
        snprintf(l2, sizeof(l2), "SAVED & VERIFIED: %s", bn ? (bn + 1) : outPath);
        ecuSetStatus(100U, "64KB BACKUP OK", l1, l2);
        return true;
    }

    // Normal-mode $23 blocked on this TCM firmware variant -> verify matching stock recovery image on SD!
    s_tp.end();
    portENTER_CRITICAL(&s_ecuMux);
    s_ecuPtr->rm23Supported = false;
    portEXIT_CRITICAL(&s_ecuMux);

    tcmModScanFiles();
    bool haveMatchingStock = false;
    char stockMatchName[44] = "";
    if (s_ws && liveCal[0] != '\0') {
        for (size_t i = 0U; i < s_ws->fileCount; i++) {
            if (strstr(s_ws->files[i].displayName, liveCal) != nullptr ||
                s_ws->files[i].kind == TCM_FILE_SPS_IMPORT) {
                haveMatchingStock = true;
                copyStr(stockMatchName, sizeof(stockMatchName), s_ws->files[i].displayName);
                break;
            }
        }
    }
    char l1[64], l2[64];
    snprintf(l1, sizeof(l1), "OS:%s CAL:%s ($23 N/A IN APP)", liveOs, liveCal);
    if (haveMatchingStock) {
        snprintf(l2, sizeof(l2), "SD STOCK RECOVERY OK: %.36s", stockMatchName);
        ecuSetStatus(100U, "IDs + SD STOCK OK", l1, l2);
        return true;
    } else {
        snprintf(l2, sizeof(l2), "NO %s STOCK IMAGE ON SD!", liveCal);
        ecuSetStatus(100U, "IDs OK (NO SD CAL)", l1, l2);
        return false;
    }
}

bool jobReadDtcs(uint8_t* respBuf, size_t bufCap) {
    uint16_t txId = 0U, rxId = 0U;
    char err[64] = "";
    ecuSetStatus(10U, "PROBING TCM", "Connecting to TCM for DTC scan...");
    if (!probeAndDetectTcmChannel(txId, rxId, respBuf, bufCap, err, sizeof(err))) {
        ecuSetStatus(0U, "NO TCM", err);
        return false;
    }

    // 1. Capture UUDT $A9 81 stream on 0x5E9 (or 0x5EA)
    s_uudtExpectId     = static_cast<uint16_t>(rxId - 0x200U);
    s_uudtRawCnt       = 0U;
    s_uudtEndFrameSeen = false;
    s_uudtListenActive = true;

    ecuSetStatus(35U, "READING DTCs", "Querying $A9 81 + OBD $03/$07...");
    const uint8_t reqA9[3] = { 0xA9U, 0x81U, 0xFFU };
    (void)s_tp.sendOnly(reqA9, sizeof(reqA9));
    s_tp.flushTx(FLASHER_TX_ACK_TIMEOUT_MS);
    for (uint8_t w = 0U; w < 14U && !s_uudtEndFrameSeen; w++) {
        s_tp.drainRx(25U);
    }
    s_uudtListenActive = false;

    // 2. Also query OBD Mode $03 (Confirmed) & Mode $07 (Pending) over ISO-TP 0x7E9/0x7EA
    auto mergeObdMode = [&](uint8_t sid, uint8_t posSid, uint8_t statusTag) {
        size_t rLen = 0U;
        if (s_tp.request(&sid, 1U, respBuf, bufCap, rLen, 800UL) == FLASH_REQ_OK &&
            rLen >= 2U && respBuf[0] == posSid) {
            // Standard CAN OBD $43/$47: [0x43, count, hi0, lo0, hi1, lo1, ...] (or pairs starting at +1/+2)
            const size_t startIdx = ((rLen % 2U) == 0U) ? 2U : 1U;
            for (size_t k = startIdx; (k + 1U) < rLen; k += 2U) {
                const uint16_t raw = static_cast<uint16_t>((static_cast<uint16_t>(respBuf[k]) << 8U) | respBuf[k + 1U]);
                if (raw == 0U) continue;
                bool dup = false;
                for (uint8_t i = 0U; i < s_uudtRawCnt; i++) {
                    if (s_uudtDtcCode[i] == raw) {
                        s_uudtDtcStat[i] |= statusTag;
                        dup = true;
                        break;
                    }
                }
                if (!dup && s_uudtRawCnt < TCM_MOD_MAX_DTCS) {
                    s_uudtDtcCode[s_uudtRawCnt] = raw;
                    s_uudtDtcStat[s_uudtRawCnt] = statusTag;
                    s_uudtRawCnt++;
                }
            }
        }
    };
    mergeObdMode(0x03U, 0x43U, 0x80U);
    mergeObdMode(0x07U, 0x47U, 0x04U);
    s_tp.end();

    portENTER_CRITICAL(&s_ecuMux);
    s_ecuPtr->dtcCount = s_uudtRawCnt;
    for (uint8_t i = 0U; i < s_uudtRawCnt; i++) {
        s_ecuPtr->dtcs[i].raw    = s_uudtDtcCode[i];
        s_ecuPtr->dtcs[i].status = s_uudtDtcStat[i];
        decodeDtcCode(s_uudtDtcCode[i], s_ecuPtr->dtcs[i].code);
        const char* desc = lookupSaabDtcDesc(s_ecuPtr->dtcs[i].code, 0U);
        copyStr(s_ecuPtr->dtcs[i].desc, sizeof(s_ecuPtr->dtcs[i].desc),
                (desc && desc[0]) ? desc : "TCM Diagnostic Fault");
    }
    s_ecuPtr->seq++;
    portEXIT_CRITICAL(&s_ecuMux);

    if (s_uudtRawCnt == 0U) {
        ecuSetStatus(100U, "0 TCM DTCs", "No stored or pending TCM fault codes", "TCM clean");
    } else {
        char l1[64], l2[64];
        snprintf(l1, sizeof(l1), "%u TCM DTC(s): %s %s",
                 static_cast<unsigned>(s_uudtRawCnt),
                 s_ecuPtr->dtcs[0].code,
                 (s_uudtRawCnt > 1U) ? s_ecuPtr->dtcs[1].code : "");
        copyStr(l2, sizeof(l2), s_ecuPtr->dtcs[0].desc);
        ecuSetStatus(100U, "DTC SCAN DONE", l1, l2);
    }
    return true;
}

bool jobClearDtcs(uint8_t* respBuf, size_t bufCap) {
    VehicleStateSnapshot st{};
    readSnapshot(st);
    if (st.rpm > 0U) {
        ecuSetStatus(0U, "ENGINE RUNNING", "Stop engine (RPM = 0) before clearing DTCs");
        return false;
    }

    uint16_t txId = 0U, rxId = 0U;
    char err[64] = "";
    ecuSetStatus(15U, "PROBING TCM", "Connecting to TCM to clear DTCs...");
    if (!probeAndDetectTcmChannel(txId, rxId, respBuf, bufCap, err, sizeof(err))) {
        ecuSetStatus(0U, "NO TCM", err);
        return false;
    }

    // Verified @ 0x04DEA0 -> 0x016142 in 55560822AA: physical $04 clears TCM DTCs (fallback $A4 / $14)
    size_t rLen = 0U;
    const uint8_t req04[1] = { 0x04U };
    FlashReqResult r = s_tp.request(req04, 1U, respBuf, bufCap, rLen, 1500UL, 5000UL);
    if (r == FLASH_REQ_NRC && s_tp.lastNrc() == 0x11U) {
        const uint8_t reqA4[1] = { 0xA4U };
        r = s_tp.request(reqA4, 1U, respBuf, bufCap, rLen, 1500UL, 5000UL);
    }
    s_tp.end();

    if (r != FLASH_REQ_OK) {
        char msg[64];
        if (r == FLASH_REQ_NRC) {
            snprintf(msg, sizeof(msg), "CLEAR NRC 0x%02X (%s)", s_tp.lastNrc(), flasherNrcStr(s_tp.lastNrc()));
        } else {
            snprintf(msg, sizeof(msg), "CLEAR FAILED (%s)", flasherReqResultStr(r));
        }
        ecuSetStatus(0U, "CLEAR FAILED", msg);
        return false;
    }

    portENTER_CRITICAL(&s_ecuMux);
    s_ecuPtr->dtcCount = 0U;
    s_ecuPtr->seq++;
    portEXIT_CRITICAL(&s_ecuMux);
    ecuSetStatus(100U, "DTCs CLEARED", "TCM fault memory cleared ($04 -> 0x44)", "0 active TCM DTCs");
    return true;
}

bool jobResetAdaptations(uint8_t* respBuf, size_t bufCap) {
    VehicleStateSnapshot st{};
    readSnapshot(st);
    if (st.rpm > 0U || st.speedKph10 > 0U) {
        ecuSetStatus(0U, "INTERLOCK", "Requires key ON, Engine OFF (RPM=0, Speed=0)");
        return false;
    }

    uint16_t txId = 0U, rxId = 0U;
    char err[64] = "";
    ecuSetStatus(15U, "PROBING TCM", "Connecting to TCM for adaptation reset...");
    if (!probeAndDetectTcmChannel(txId, rxId, respBuf, bufCap, err, sizeof(err))) {
        ecuSetStatus(0U, "NO TCM", err);
        return false;
    }

    ecuSetStatus(45U, "UNLOCKING $27", "Unlocking TCM SecurityAccess (0x032F)...");
    if (!unlockTcmSecurity032F(rxId, false, respBuf, bufCap, err, sizeof(err))) {
        s_tp.end();
        ecuSetStatus(0U, "$27 FAILED", err);
        return false;
    }

    // Disassembled 55560822AA @ 0x017BBC (CPID table 0x04E44C) & Tech 2 Saab 148.bin @ 0x055BF84:
    // $AE CPID 0x08 param 0x33 zeroes all 486 bytes of learned AW55-50SN shift adaptation cells!
    ecuSetStatus(75U, "RESETTING ($AE 08)", "Sending $AE 08 33 Shift Adaptation Reset...");
    const uint8_t reqAe[3] = { 0xAEU, 0x08U, 0x33U };
    size_t rLen = 0U;
    const FlashReqResult r = s_tp.request(reqAe, sizeof(reqAe), respBuf, bufCap, rLen, 1500UL, 5000UL);
    s_tp.end();

    if (r != FLASH_REQ_OK || rLen < 2U || respBuf[0] != 0xEEU || respBuf[1] != 0x08U) {
        if (r == FLASH_REQ_NRC) {
            snprintf(err, sizeof(err), "$AE 08 33 NRC 0x%02X (%s)", s_tp.lastNrc(), flasherNrcStr(s_tp.lastNrc()));
        } else {
            snprintf(err, sizeof(err), "$AE 08 33 FAILED (%s)", flasherReqResultStr(r));
        }
        ecuSetStatus(0U, "RESET FAILED", err);
        return false;
    }

    ecuSetStatus(100U, "ADAPTATIONS RESET",
                 "Shift adaptations reset ($27 0x032F + $AE 08 33 -> 0xEE 08)",
                 "Perform gentle 1-5 upshift/coast drive cycle");
    return true;
}

bool jobDryRunVerify(uint8_t* respBuf, size_t bufCap) {
    uint16_t txId = 0U, rxId = 0U;
    char err[64] = "";
    ecuSetStatus(15U, "DRY-RUN: BUS", "Probing TCM & checking P-Bus presence...");
    if (!probeAndDetectTcmChannel(txId, rxId, respBuf, bufCap, err, sizeof(err))) {
        ecuSetStatus(0U, "DRY-RUN FAIL", err);
        return false;
    }
    quickProbeEcmPresence();

    ecuSetStatus(45U, "DRY-RUN: $1A", "Reading live TCM OS/Cal Part Numbers...");
    if (!readTcmIdentOnOpenTp(respBuf, bufCap)) {
        s_tp.end();
        ecuSetStatus(0U, "DRY-RUN FAIL", "Could not read live TCM $1A OS PN");
        return false;
    }

    // Optional non-intrusive $A2 programmed-state check
    const uint8_t reqA2[1] = { 0xA2U };
    size_t rLen = 0U;
    (void)s_tp.request(reqA2, 1U, respBuf, bufCap, rLen, 600UL);
    s_tp.end();

    ecuSetStatus(80U, "DRY-RUN: GATES", "Verifying SD backup, clamps, csum & voltage...");
    char gateMsg[64] = "";
    if (!checkInterlocksForFlash(true, gateMsg, sizeof(gateMsg))) {
        portENTER_CRITICAL(&s_ecuMux);
        s_ecuPtr->dryRunPassed = false;
        portEXIT_CRITICAL(&s_ecuMux);
        ecuSetStatus(0U, "DRY-RUN BLOCKED", gateMsg);
        return false;
    }

    portENTER_CRITICAL(&s_ecuMux);
    s_ecuPtr->dryRunPassed = true;
    portEXIT_CRITICAL(&s_ecuMux);

    char l2[64];
    snprintf(l2, sizeof(l2), "CSUM 0x%08lX | %lu B MOD | OS %s OK",
             static_cast<unsigned long>(s_ws->stats.newCsum0),
             static_cast<unsigned long>(s_ws->stats.modifiedBytes),
             s_ws->calInfo.osPn);
    ecuSetStatus(100U, "DRY-RUN PASSED", "READY TO FLASH 64KB MODULE 03 (0x070000)", l2);
    return true;
}

bool jobFlash64kCal(uint8_t* reqBuf, uint8_t* respBuf, size_t bufCap) {
    char gateMsg[64] = "";
    // 1. Pre-check static & SD backup interlocks before touching bus
    ecuSetStatus(2U, "PRE-FLASH CHECK", "Verifying SD auto-backup, clamps & checksum...");
    if (!checkInterlocksForFlash(false, gateMsg, sizeof(gateMsg))) {
        ecuSetStatus(0U, "FLASH BLOCKED", gateMsg);
        return false;
    }

    // 2. Open P-Bus & verify live $1A C2 OS PN matches loaded calibration OS PN (e.g. "55560822")
    uint16_t txId = 0U, rxId = 0U;
    ecuSetStatus(5U, "CONNECTING TCM", "Opening 500k P-Bus & checking live OS PN...");
    if (!probeAndDetectTcmChannel(txId, rxId, respBuf, bufCap, gateMsg, sizeof(gateMsg))) {
        ecuSetStatus(0U, "FLASH BLOCKED", gateMsg);
        return false;
    }
    quickProbeEcmPresence();
    if (!readTcmIdentOnOpenTp(respBuf, bufCap)) {
        s_tp.end();
        ecuSetStatus(0U, "FLASH BLOCKED", "Failed to read live TCM $1A OS PN");
        return false;
    }
    if (!checkInterlocksForFlash(true, gateMsg, sizeof(gateMsg))) {
        s_tp.end();
        ecuSetStatus(0U, "FLASH BLOCKED", gateMsg);
        return false;
    }

    // Build final 20-byte Module 03 GBF header for workCal
    uint8_t gbfHdr20[20]{};
    tcmBuildGbfHeader20(s_ws->calInfo, s_ws->baseCal, s_ws->workCal, gbfHdr20);

    bool needRestore20 = false;
    auto abortAndRecover = [&](const char* stage, const char* msg) -> bool {
        if (needRestore20) {
            sendReturnToNormal20();
        }
        s_tp.end();
        portENTER_CRITICAL(&s_ecuMux);
        s_ecuPtr->flashLocked = false;
        portEXIT_CRITICAL(&s_ecuMux);
        ecuSetStatus(0U, stage, msg, "Bus restored ($20); OS 0x010000 untouched");
        return false;
    };

    // 3. Lock EXIT & Disable Normal Communication ($28 on functional 0x101) + functional $3E
    portENTER_CRITICAL(&s_ecuMux);
    s_ecuPtr->flashLocked = true;
    portEXIT_CRITICAL(&s_ecuMux);

    ecuSetStatus(8U, "MUTING BUS ($28)", "Disabling peer normal comm (0x101 $28)...");
    const uint8_t r3E = 0x3EU;
    const uint8_t r28 = 0x28U;
    if (!s_tp.sendFunctional(&r3E, 1U) || !s_tp.flushTx(FLASHER_TX_ACK_TIMEOUT_MS)) {
        return abortAndRecover("$3E TX FAIL", "Functional 0x101 $3E failed");
    }
    needRestore20 = true;
    if (!s_tp.sendFunctional(&r28, 1U) || !s_tp.flushTx(FLASHER_TX_ACK_TIMEOUT_MS)) {
        return abortAndRecover("$28 TX FAIL", "Functional 0x101 $28 failed");
    }
    s_tp.drainRx(50U);
    s_tp.setTesterPresentEnabled(true);

    // 4. Enter Programming Mode ($A5 01 + $A5 03 — MUST BE FUNCTIONAL ON 0x101 for SH7055!)
    ecuSetStatus(11U, "BOOT MODE ($A5)", "Entering SH7055 resident bootloader (0x101 $A5)...");
    size_t rLen = 0U;
    const uint8_t a5Req[2] = { 0xA5U, 0x01U };
    const FlashReqResult rA5 = s_tp.requestFunctional(a5Req, 2U, respBuf, bufCap, rLen, 1500UL, 5000UL);
    if (rA5 != FLASH_REQ_OK || rLen < 1U || respBuf[0] != 0xE5U) {
        char msg[64];
        snprintf(msg, sizeof(msg), "Func $A5 01 failed (%s)", flasherReqResultStr(rA5));
        return abortAndRecover("$A5 REJECTED", msg);
    }

    s_tp.setTesterPresentEnabled(false);
    const uint8_t a5Go[2] = { 0xA5U, 0x03U };
    if (!s_tp.sendFunctional(a5Go, 2U) || !s_tp.flushTx(FLASHER_TX_ACK_TIMEOUT_MS)) {
        return abortAndRecover("$A5 03 FAIL", "Functional $A5 03 send failed");
    }
    s_tp.drainRx(300U); // 300 ms SH7055 resident bootloader handoff settle
    s_tp.setTesterPresentEnabled(true);

    // 5. Post-$A5 SecurityAccess ($27 01 / $27 02 using SAS 0x032F, 5x 2s NRC 0x37 retry)
    ecuSetStatus(15U, "BOOT $27 (0x032F)", "Unlocking SH7055 bootloader ($27 0x032F)...");
    if (!unlockTcmSecurity032F(rxId, true, respBuf, bufCap, gateMsg, sizeof(gateMsg))) {
        return abortAndRecover("BOOT $27 FAIL", gateMsg);
    }

    // 6. Erase / RequestDownload Module 03 (64 KB @ 0x070000): 5-byte [34 00 01 00 00]
    ecuSetStatus(18U, "ERASING 64KB ($34)", "Erasing Cal partition 0x070000..0x07FFFF ($34)...");
    const uint8_t rd34[5] = { 0x34U, 0x00U, 0x01U, 0x00U, 0x00U };
    const FlashReqResult r34 = s_tp.request(rd34, sizeof(rd34), respBuf, bufCap, rLen, 1500UL, 20000UL);
    if (r34 != FLASH_REQ_OK || rLen < 1U || respBuf[0] != 0x74U) {
        char msg[64];
        if (r34 == FLASH_REQ_NRC) {
            snprintf(msg, sizeof(msg), "$34 NRC 0x%02X (%s)", s_tp.lastNrc(), flasherNrcStr(s_tp.lastNrc()));
        } else {
            snprintf(msg, sizeof(msg), "$34 failed (%s)", flasherReqResultStr(r34));
        }
        return abortAndRecover("$34 ERASE FAIL", msg);
    }

    // 7. TransferData Packet #1: 20-byte GBF header at 0x06FFEC (0x070000 - 0x14)
    ecuSetStatus(22U, "XFER GBF HDR", "Sending 20B Module 03 GBF header @ 0x06FFEC...");
    reqBuf[0] = 0x36U;
    reqBuf[1] = 0x00U;
    reqBuf[2] = 0x06U;
    reqBuf[3] = 0xFFU;
    reqBuf[4] = 0xECU;
    memcpy(reqBuf + 5U, gbfHdr20, 20U);
    const FlashReqResult rHdr = s_tp.request(reqBuf, 25U, respBuf, bufCap, rLen, 1500UL, 20000UL);
    if (rHdr != FLASH_REQ_OK || rLen < 1U || respBuf[0] != 0x76U) {
        char msg[64];
        if (rHdr == FLASH_REQ_NRC) {
            snprintf(msg, sizeof(msg), "$36 HDR NRC 0x%02X (%s)", s_tp.lastNrc(), flasherNrcStr(s_tp.lastNrc()));
        } else {
            snprintf(msg, sizeof(msg), "$36 HDR failed (%s)", flasherReqResultStr(rHdr));
        }
        return abortAndRecover("$36 HDR FAIL", msg);
    }

    // 8. TransferData Packets #2..#33: 32 x 2048 B blocks @ 0x070000..0x07F800 (2053 B PDU = max_msg_bytes)
    constexpr uint32_t kChunk = 2048UL;
    const uint32_t tStart = millis();
    for (uint32_t off = 0UL; off < TCM_AW55_CAL_SIZE; off += kChunk) {
        const uint32_t wireAddr = TCM_AW55_CAL_FLASH_ADDR + off;
        reqBuf[0] = 0x36U;
        reqBuf[1] = 0x00U;
        reqBuf[2] = static_cast<uint8_t>((wireAddr >> 16U) & 0xFFU);
        reqBuf[3] = static_cast<uint8_t>((wireAddr >> 8U) & 0xFFU);
        reqBuf[4] = static_cast<uint8_t>(wireAddr & 0xFFU);
        memcpy(reqBuf + 5U, s_ws->workCal + off, kChunk);

        FlashReqResult r36 = FLASH_REQ_TIMEOUT;
        for (uint8_t att = 0U; att < 2U; att++) {
            r36 = s_tp.request(reqBuf, 5U + kChunk, respBuf, bufCap, rLen, 1500UL, 20000UL);
            if (r36 == FLASH_REQ_OK || r36 == FLASH_REQ_NRC) break;
            s_tp.drainRx(250U);
        }
        if (r36 != FLASH_REQ_OK || rLen < 1U || respBuf[0] != 0x76U) {
            char msg[64];
            if (r36 == FLASH_REQ_NRC) {
                snprintf(msg, sizeof(msg), "$36 @0x%06lX NRC 0x%02X",
                         static_cast<unsigned long>(wireAddr), s_tp.lastNrc());
            } else {
                snprintf(msg, sizeof(msg), "$36 @0x%06lX %s",
                         static_cast<unsigned long>(wireAddr), flasherReqResultStr(r36));
            }
            return abortAndRecover("$36 WRITE FAIL", msg);
        }

        const uint8_t pct = static_cast<uint8_t>(24UL + ((off + kChunk) * 68UL) / TCM_AW55_CAL_SIZE);
        char prog[56];
        snprintf(prog, sizeof(prog), "Writing 0x%06lX (%lu / 64 KB)",
                 static_cast<unsigned long>(wireAddr),
                 static_cast<unsigned long>((off + kChunk) / 1024UL));
        ecuSetStatus(pct, "FLASHING CAL ($36)", prog, "DO NOT TURN OFF IGNITION");
    }

    // 9. Post-flash audit DIDs ($3B 98 + 80 ms + $3B 99) per 00_MOD1219 Steps 0x0F..0x10
    ecuSetStatus(94U, "AUDIT DIDs ($3B)", "Writing $3B 98 & $3B 99 audit DIDs...");
    s_tp.drainRx(80U);
    static const uint8_t kDid98[12] = { 0x3BU, 0x98U, 'I', 'C', 'M', '2', 'T', 'C', 'M', 'M', 'O', 'D' };
    (void)s_tp.request(kDid98, sizeof(kDid98), respBuf, bufCap, rLen, 1000UL, 3000UL);
    s_tp.drainRx(80U);

    uint8_t did99[6] = { 0x3BU, 0x99U, 0x20U, 0x26U, 0x12U, 0x21U };
    {
        VehicleStateSnapshot st{};
        readSnapshot(st);
        auto toBcd = [](uint8_t v) -> uint8_t { return static_cast<uint8_t>(((v / 10U) << 4U) | (v % 10U)); };
        if (st.rtcStat >= 1U && st.rtcYear >= 2025U && st.rtcYear <= 2099U &&
            st.rtcMonth >= 1U && st.rtcMonth <= 12U && st.rtcDay >= 1U && st.rtcDay <= 31U) {
            did99[2] = toBcd(static_cast<uint8_t>(st.rtcYear / 100U));
            did99[3] = toBcd(static_cast<uint8_t>(st.rtcYear % 100U));
            did99[4] = toBcd(st.rtcMonth);
            did99[5] = toBcd(st.rtcDay);
        }
    }
    (void)s_tp.request(did99, sizeof(did99), respBuf, bufCap, rLen, 1000UL, 3000UL);

    // 10. ReturnToNormalMode ($20) + $A2 ReportProgrammedState verification
    ecuSetStatus(97U, "RESTORING ($20)", "Returning P-Bus to normal & verifying $A2...");
    sendReturnToNormal20();
    needRestore20 = false;
    s_tp.drainRx(200U);

    uint8_t progState = 0xFFU;
    const uint8_t reqA2[1] = { 0xA2U };
    if (s_tp.request(reqA2, 1U, respBuf, bufCap, rLen, 1000UL, 3000UL) == FLASH_REQ_OK &&
        rLen >= 2U && respBuf[0] == 0xE2U) {
        progState = respBuf[1];
    }
    s_tp.end();

    portENTER_CRITICAL(&s_ecuMux);
    s_ecuPtr->flashLocked = false;
    portEXIT_CRITICAL(&s_ecuMux);

    const uint32_t secs = (millis() - tStart + 500UL) / 1000UL;
    char l1[64], l2[64];
    if (progState == 0x00U || progState == 0xFFU) {
        snprintf(l1, sizeof(l1), "64KB CAL FLASHED OK IN %lus ($A2=0x%02X)",
                 static_cast<unsigned long>(secs),
                 static_cast<unsigned>(progState == 0xFFU ? 0U : progState));
        snprintf(l2, sizeof(l2), "CSUM 0x%08lX | %lu B MODIFIED",
                 static_cast<unsigned long>(s_ws->stats.newCsum0),
                 static_cast<unsigned long>(s_ws->stats.modifiedBytes));
        ecuSetStatus(100U, "FLASH COMPLETE", l1, l2);
        return true;
    } else {
        snprintf(l1, sizeof(l1), "WARN: $A2 STATE = 0x%02X AFTER FLASH", static_cast<unsigned>(progState));
        ecuSetStatus(100U, "FLASH WARN ($A2)", l1, "Cycle ignition OFF 10s -> ON & check DTCs");
        return false;
    }
}

void tcmWorkerTaskEntry(void* arg) {
    const TcmEcuJobKind job = static_cast<TcmEcuJobKind>(reinterpret_cast<uintptr_t>(arg));
    constexpr size_t kIoBytes = 2304U;
    uint8_t* reqBuf  = static_cast<uint8_t*>(heap_caps_malloc(kIoBytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    uint8_t* respBuf = static_cast<uint8_t*>(heap_caps_malloc(kIoBytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));

    bool ok = false;
    if (!reqBuf || !respBuf) {
        ecuSetStatus(0U, "MEMORY ERR", "PSRAM allocation failed for ISO-TP buffer");
    } else {
        switch (job) {
            case TCM_JOB_READ_BACKUP: ok = jobReadIdsAndBackup(reqBuf, respBuf, kIoBytes); break;
            case TCM_JOB_READ_DTCS:   ok = jobReadDtcs(respBuf, kIoBytes); break;
            case TCM_JOB_CLEAR_DTCS:  ok = jobClearDtcs(respBuf, kIoBytes); break;
            case TCM_JOB_RESET_ADAPT: ok = jobResetAdaptations(respBuf, kIoBytes); break;
            case TCM_JOB_DRY_RUN:     ok = jobDryRunVerify(respBuf, kIoBytes); break;
            case TCM_JOB_FLASH_CAL:   ok = jobFlash64kCal(reqBuf, respBuf, kIoBytes); break;
            default: break;
        }
    }

    if (s_tp.isActive()) {
        s_tp.end();
    }
    if (reqBuf)  heap_caps_free(reqBuf);
    if (respBuf) heap_caps_free(respBuf);

    if (s_ecuPtr) {
        portENTER_CRITICAL(&s_ecuMux);
        s_ecuPtr->lastJob     = job;
        s_ecuPtr->lastJobOk   = ok;
        s_ecuPtr->activeJob   = TCM_JOB_NONE;
        s_ecuPtr->flashLocked = false;
        s_ecuPtr->jobRunning  = false;
        s_ecuPtr->seq++;
        portEXIT_CRITICAL(&s_ecuMux);
    }
    s_workerTask = nullptr;
    vTaskDelete(nullptr);
}

// ---- Clean EXIT Handler (Frees PSRAM, Quiesces UART1, Returns to ICM67) -----
void tcmModShellExit() {
    if (tcmModJobRunning()) {
        tcmModRequestAbortJob();
        for (uint8_t i = 0U; i < 40U && tcmModJobRunning(); i++) {
            delay(25);
        }
    }
    s_releaseSafe = true;
    delay(80);
    s_uartQuiesce = true;
    delay(20);

    // Explicitly resync UART1 with zero Flash-Safe/Stream flags + COBS delimiter so C6_2 & C6_1 stay ONLINE
    icmPrepareUart1ForAppRestart();

    // Free all PSRAM calibration & workspace allocations cleanly before reboot
    tcmModFreeWorkspace();

    VehicleStateSnapshot liveSnap{};
    readSnapshot(liveSnap);
    const bool liveCarAwake = (liveSnap.powerMode != ICM_PWR_SLEEP_OFF) || (liveSnap.ign060Word != 0U);
    icmHandoffUpdateLivePower(liveCarAwake, liveSnap.powerMode);
    {
        Spi2Guard guard(true);
        SD.end();
    }
    icmExitStandaloneToIcm67();
}

} // namespace

// =============================================================================
// Public Standalone API
// =============================================================================
TcmModWorkspace* tcmModWs() {
    if (!s_ws) {
        void* p = heap_caps_calloc(1U, sizeof(TcmModWorkspace), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        if (!p) p = heap_caps_calloc(1U, sizeof(TcmModWorkspace), MALLOC_CAP_8BIT);
        s_ws = static_cast<TcmModWorkspace*>(p);
    }
    if (!s_ecuPtr) {
        void* ep = heap_caps_calloc(1U, sizeof(TcmEcuLiveSnapshot), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        if (!ep) ep = heap_caps_calloc(1U, sizeof(TcmEcuLiveSnapshot), MALLOC_CAP_8BIT);
        s_ecuPtr = static_cast<TcmEcuLiveSnapshot*>(ep);
        if (s_ecuPtr) {
            copyStr(s_ecuPtr->liveHwPn,  sizeof(s_ecuPtr->liveHwPn),  "--");
            copyStr(s_ecuPtr->liveOsPn,  sizeof(s_ecuPtr->liveOsPn),  "--");
            copyStr(s_ecuPtr->liveCalPn, sizeof(s_ecuPtr->liveCalPn), "--");
            copyStr(s_ecuPtr->liveVin,   sizeof(s_ecuPtr->liveVin),   "--");
            copyStr(s_ecuPtr->stageText, sizeof(s_ecuPtr->stageText), "IDLE");
            copyStr(s_ecuPtr->statusLine1, sizeof(s_ecuPtr->statusLine1), "Tap READ TCM IDs & BACKUP to connect");
            s_ecuPtr->seq = 1UL;
        }
    }
    return s_ws;
}

void tcmModFreeWorkspace() {
    if (s_ws) {
        heap_caps_free(s_ws);
        s_ws = nullptr;
    }
    if (s_ecuPtr) {
        heap_caps_free(s_ecuPtr);
        s_ecuPtr = nullptr;
    }
}

bool tcmModScanFiles() {
    TcmModWorkspace* ws = tcmModWs();
    if (!ws) return false;
    ws->fileCount    = 0U;
    ws->filesScanned = true;
    if (!sa::sdReady()) return false;

    UiBusyLockScope busyLock("PLEASE WAIT...", "Scanning /TCM_TUNES on SD...");

    // Read-only directory scan: NEVER create directories or write files during scan/boot!
    auto scanDir = [&](const char* dirPath, TcmFileSourceKind kind) {
        Spi2Guard guard(true);
        if (!SD.exists(dirPath)) return;
        File dir = SD.open(dirPath);
        if (!dir || !dir.isDirectory()) {
            if (dir) dir.close();
            return;
        }
        while (ws->fileCount < TCM_MOD_MAX_FILES) {
            File f = dir.openNextFile();
            if (!f) break;
            if (!f.isDirectory()) {
                const size_t sz = f.size();
                const char* rawName = f.name();
                const char* bn = strrchr(rawName, '/');
                bn = bn ? (bn + 1) : rawName;
                const bool isBin = endsWithIgnoreCase(bn, ".bin");
                const bool isGbf = endsWithIgnoreCase(bn, ".gbf");
                if (bn[0] != '.' && (isBin || isGbf) &&
                    (sz == TCM_AW55_CAL_SIZE || sz == TCM_AW55_GBF_TOTAL_SIZE)) {
                    TcmFileCatalogEntry& e = ws->files[ws->fileCount++];
                    e.kind             = kind;
                    e.isGbf            = isGbf || (sz == TCM_AW55_GBF_TOTAL_SIZE);
                    e.isStockProtected = (kind != TCM_FILE_TUNE_DIR) || containsStockTagIgnoreCase(bn);
                    e.sizeBytes        = static_cast<uint32_t>(sz);
                    copyStr(e.displayName, sizeof(e.displayName), bn);
                    snprintf(e.fullPath, sizeof(e.fullPath), "%s/%s", dirPath, bn);
                }
            }
            f.close();
        }
        dir.close();
    };

    scanDir(TCM_MOD_ROOT_DIR,   TCM_FILE_TUNE_DIR);
    scanDir(TCM_MOD_BACKUP_DIR, TCM_FILE_BACKUP_DIR);

    // Also discover 1-tap import candidates from /FLASHER/TCM_*/ (64 KB Module 03 cal segments)
    {
        Spi2Guard guard(true);
        File flRoot = SD.open("/FLASHER");
        if (flRoot && flRoot.isDirectory()) {
            while (ws->fileCount < TCM_MOD_MAX_FILES) {
                File sub = flRoot.openNextFile();
                if (!sub) break;
                if (sub.isDirectory()) {
                    const char* sname = sub.name();
                    const char* sbn = strrchr(sname, '/');
                    sbn = sbn ? (sbn + 1) : sname;
                    if (strncasecmp(sbn, "TCM_", 4) == 0) {
                        char subPath[80];
                        snprintf(subPath, sizeof(subPath), "/FLASHER/%s", sbn);
                        File pkgDir = SD.open(subPath);
                        if (pkgDir && pkgDir.isDirectory()) {
                            while (ws->fileCount < TCM_MOD_MAX_FILES) {
                                File cf = pkgDir.openNextFile();
                                if (!cf) break;
                                if (!cf.isDirectory() && cf.size() == TCM_AW55_CAL_SIZE) {
                                    const char* cfn = cf.name();
                                    const char* cbn = strrchr(cfn, '/');
                                    cbn = cbn ? (cbn + 1) : cfn;
                                    if (endsWithIgnoreCase(cbn, ".bin")) {
                                        TcmFileCatalogEntry& e = ws->files[ws->fileCount++];
                                        e.kind             = TCM_FILE_SPS_IMPORT;
                                        e.isGbf            = false;
                                        e.isStockProtected = true;
                                        e.sizeBytes        = TCM_AW55_CAL_SIZE;
                                        snprintf(e.displayName, sizeof(e.displayName), "SPS:%s", cbn);
                                        snprintf(e.fullPath, sizeof(e.fullPath), "%s/%s", subPath, cbn);
                                    }
                                }
                                cf.close();
                            }
                            pkgDir.close();
                        }
                    }
                }
                sub.close();
            }
            flRoot.close();
        }
    }
    return ws->fileCount > 0U;
}

bool tcmModLoadFile(const char* fullPath, char* msgOut, size_t msgCap) {
    if (tcmModJobRunning()) {
        copyStr(msgOut, msgCap, "ECU BUSY - WAIT FOR ACTIVE JOB");
        return false;
    }
    TcmModWorkspace* ws = tcmModWs();
    if (!ws || !fullPath || !fullPath[0]) {
        copyStr(msgOut, msgCap, "NO FILE SELECTED");
        return false;
    }

    UiBusyLockScope busyLock("PLEASE WAIT...", "Loading 64 KB TCM Calibration...");
    size_t rawLen = 0U;
    if (!readSdFileToBuffer(fullPath, ws->scratch, sizeof(ws->scratch), rawLen)) {
        copyStr(msgOut, msgCap, "SD READ FAILED");
        return false;
    }

    TcmCalHeaderInfo info{};
    char parseErr[56] = "";
    if (!tcmParseCalibrationImage(ws->scratch, rawLen, ws->baseCal, info, parseErr, sizeof(parseErr))) {
        copyStr(msgOut, msgCap, parseErr[0] ? parseErr : "INVALID AW55 CAL");
        return false;
    }

    memcpy(ws->workCal, ws->baseCal, TCM_AW55_CAL_SIZE);
    ws->calInfo = info;
    ws->calLoaded = true;
    copyStr(ws->loadedPath, sizeof(ws->loadedPath), fullPath);
    extractStemFromPath(fullPath, ws->loadedStem, sizeof(ws->loadedStem));

    tcmInitStockParams(ws->params, ws->baseCal);
    ws->allowOver330Nm = (ws->params.torqueCapLowNm > 330U || ws->params.torqueCapHighNm > 330U);
    if (!ws->allowOver330Nm) {
        if (ws->params.torqueCapLowNm > 330U)  ws->params.torqueCapLowNm  = 330U;
        if (ws->params.torqueCapHighNm > 330U) ws->params.torqueCapHighNm = 330U;
    }
    memset(&ws->overrides, 0, sizeof(ws->overrides));
    memcpy(ws->workCal, ws->baseCal, TCM_AW55_CAL_SIZE);
    memset(&ws->stats, 0, sizeof(ws->stats));
    ws->stats.newCsum0    = ws->calInfo.baseCsum0;
    ws->calInfo.workCsum0 = ws->calInfo.baseCsum0;

    // Preserve session backup tracking (at most ONE pre-save backup per session; ZERO writes on load!)
    ws->sessionBackupVerified = s_sessionPreSaveWritten;
    ws->backupFailedLocked    = false;

    // Check if GOLDEN_STOCK already exists on SD for this Cal PN
    char calTok[20];
    sanitizeToken(ws->calInfo.calPn, calTok, sizeof(calTok));
    char goldPath[96];
    snprintf(goldPath, sizeof(goldPath), "%s/%s_GOLDEN_STOCK.bin", TCM_MOD_BACKUP_DIR, calTok);
    {
        Spi2Guard guard(true);
        if (SD.exists(goldPath)) {
            File gf = SD.open(goldPath, FILE_READ);
            ws->goldenBackupVerified = (gf && gf.size() == TCM_AW55_CAL_SIZE);
            if (gf) gf.close();
        } else {
            ws->goldenBackupVerified = false;
        }
    }

    if (s_ecuPtr) {
        portENTER_CRITICAL(&s_ecuMux);
        s_ecuPtr->dryRunPassed = false;
        portEXIT_CRITICAL(&s_ecuMux);
    }

    if (ws->calInfo.pnMismatchWarning) {
        snprintf(msgOut, msgCap, "LOADED %s (WARN: PN != 55560820)", ws->calInfo.calPn);
    } else {
        snprintf(msgOut, msgCap, "LOADED %s%s", ws->calInfo.calPn, ws->calInfo.alpha);
    }
    copyStr(ws->statusBanner, sizeof(ws->statusBanner), msgOut ? msgOut : "CAL LOADED");
    return true;
}

bool tcmModAutoLoadInitial() {
    TcmModWorkspace* ws = tcmModWs();
    if (!ws) return false;
    tcmModScanFiles();
    if (ws->calLoaded) return true;

    const char* preferred[] = {
        "/TCM_TUNES/55560820AA_stock.gbf",
        "/TCM_TUNES/55560820AA_stock.bin"
    };
    char msg[64] = "";
    for (size_t i = 0U; i < 2U; i++) {
        bool ex = false;
        if (sa::sdReady()) {
            Spi2Guard guard(true);
            ex = SD.exists(preferred[i]);
        }
        if (ex && tcmModLoadFile(preferred[i], msg, sizeof(msg))) {
            return true;
        }
    }
    for (size_t i = 0U; i < ws->fileCount; i++) {
        if (tcmModLoadFile(ws->files[i].fullPath, msg, sizeof(msg))) {
            return true;
        }
    }
    copyStr(ws->statusBanner, sizeof(ws->statusBanner),
            sa::sdReady() ? "NO CAL IN /TCM_TUNES - USE FILES/ECU" : "INSERT MICROSD CARD (EDITS LOCKED)");
    return false;
}

bool tcmModRestoreStockBaseline(char* msgOut, size_t msgCap) {
    if (tcmModJobRunning()) {
        copyStr(msgOut, msgCap, "ECU BUSY - WAIT FOR ACTIVE JOB");
        return false;
    }
    TcmModWorkspace* ws = tcmModWs();
    if (!ws || !ws->calLoaded) {
        copyStr(msgOut, msgCap, "NO CALIBRATION LOADED");
        return false;
    }

    // Prefer loading immutable <CalPN>_GOLDEN_STOCK.bin from /TCM_TUNES/BACKUPS/ or 55560820AA_stock.gbf
    char calTok[20];
    sanitizeToken(ws->calInfo.calPn, calTok, sizeof(calTok));
    char goldGbf[96], goldBin[96];
    snprintf(goldGbf, sizeof(goldGbf), "%s/%s_GOLDEN_STOCK.gbf", TCM_MOD_BACKUP_DIR, calTok);
    snprintf(goldBin, sizeof(goldBin), "%s/%s_GOLDEN_STOCK.bin", TCM_MOD_BACKUP_DIR, calTok);

    bool hasGoldGbf = false, hasGoldBin = false;
    if (sa::sdReady()) {
        Spi2Guard guard(true);
        hasGoldGbf = SD.exists(goldGbf);
        hasGoldBin = SD.exists(goldBin);
    }
    if (hasGoldGbf && tcmModLoadFile(goldGbf, msgOut, msgCap)) {
        copyStr(msgOut, msgCap, "RESTORED GOLDEN STOCK (.GBF)");
        return true;
    }
    if (hasGoldBin && tcmModLoadFile(goldBin, msgOut, msgCap)) {
        copyStr(msgOut, msgCap, "RESTORED GOLDEN STOCK (.BIN)");
        return true;
    }

    // Reset workCal in-place back to unmodified baseCal
    tcmInitStockParams(ws->params, ws->baseCal);
    memset(&ws->overrides, 0, sizeof(ws->overrides));
    (void)tcmRebuildWorkCalibration(ws->baseCal, ws->workCal, ws->calInfo, ws->params, &ws->overrides, ws->stats);
    ws->calInfo.workCsum0 = ws->stats.newCsum0;
    copyStr(msgOut, msgCap, "RESET TO LOADED BASELINE");
    return true;
}

bool tcmModIsModified() {
    const TcmModWorkspace* ws = tcmModWs();
    if (!ws || !ws->calLoaded) return false;
    return memcmp(ws->workCal, ws->baseCal, TCM_AW55_CAL_SIZE) != 0;
}

bool tcmModResetToDefaultInRam(char* msgOut, size_t msgCap) {
    if (tcmModJobRunning()) {
        copyStr(msgOut, msgCap, "ECU BUSY - WAIT FOR ACTIVE JOB");
        return false;
    }
    TcmModWorkspace* ws = tcmModWs();
    if (!ws || !ws->calLoaded) {
        copyStr(msgOut, msgCap, "NO CALIBRATION LOADED");
        return false;
    }
    tcmInitStockParams(ws->params, ws->baseCal);
    ws->allowOver330Nm = (ws->params.torqueCapLowNm > 330U || ws->params.torqueCapHighNm > 330U);
    memset(&ws->overrides, 0, sizeof(ws->overrides));
    memcpy(ws->workCal, ws->baseCal, TCM_AW55_CAL_SIZE);
    memset(&ws->stats, 0, sizeof(ws->stats));
    ws->stats.newCsum0    = ws->calInfo.baseCsum0;
    ws->calInfo.workCsum0 = ws->calInfo.baseCsum0;
    if (s_ecuPtr) {
        portENTER_CRITICAL(&s_ecuMux);
        s_ecuPtr->dryRunPassed = false;
        portEXIT_CRITICAL(&s_ecuMux);
    }
    copyStr(msgOut, msgCap, "RESET TO DEFAULT");
    return true;
}

bool tcmModGateBeforeEditOrFlash(bool* outCreatedNewBackup, char* msgOut, size_t msgCap) {
    if (outCreatedNewBackup) *outCreatedNewBackup = false;
    TcmModWorkspace* ws = tcmModWs();
    if (!ws || !ws->calLoaded || !ws->calInfo.validMagic) {
        copyStr(msgOut, msgCap, "LOAD A VALID AW55 CAL FIRST");
        return false;
    }

    const bool isModified = (memcmp(ws->workCal, ws->baseCal, TCM_AW55_CAL_SIZE) != 0);
    if (!isModified) {
        copyStr(msgOut, msgCap, "UNMODIFIED BASELINE");
        return true;
    }

    if (ws->goldenBackupVerified && s_sessionPreSaveWritten && !ws->backupFailedLocked) {
        ws->sessionBackupVerified = true;
        copyStr(msgOut, msgCap, "AUTO-BACKUP VERIFIED");
        return true;
    }

    UiBusyLockScope busyLock("PLEASE WAIT...", "Saving Pre-Write Backup to SD...");

    if (!sa::sdReady()) {
        ws->backupFailedLocked = true;
        copyStr(msgOut, msgCap, "SD CARD AUTO-BACKUP FAILED - LOCKED");
        copyStr(ws->statusBanner, sizeof(ws->statusBanner), "SD CARD AUTO-BACKUP FAILED - LOCKED");
        return false;
    }

    char calTok[20];
    sanitizeToken(ws->calInfo.calPn, calTok, sizeof(calTok));

    // 1. Immutable Golden Baseline: /TCM_TUNES/BACKUPS/<CalPN>_GOLDEN_STOCK.bin (once per Cal PN if missing)
    char goldBinPath[96];
    snprintf(goldBinPath, sizeof(goldBinPath), "%s/%s_GOLDEN_STOCK.bin", TCM_MOD_BACKUP_DIR, calTok);
    bool goldExists = false;
    size_t goldSize = 0U;
    {
        Spi2Guard guard(true);
        if (!ensureTcmDirsLocked()) {
            ws->backupFailedLocked = true;
            copyStr(msgOut, msgCap, "SD CARD AUTO-BACKUP FAILED - LOCKED");
            return false;
        }
        if (SD.exists(goldBinPath)) {
            goldExists = true;
            File gf = SD.open(goldBinPath, FILE_READ);
            if (gf) {
                goldSize = gf.size();
                gf.close();
            }
        }
    }

    bool wroteAny = false;
    if (!goldExists) {
        if (!writeAndVerifySdFile(goldBinPath, ws->baseCal, TCM_AW55_CAL_SIZE, ws->scratch)) {
            ws->backupFailedLocked = true;
            copyStr(msgOut, msgCap, "SD CARD AUTO-BACKUP FAILED - LOCKED");
            copyStr(ws->statusBanner, sizeof(ws->statusBanner), "SD CARD AUTO-BACKUP FAILED - LOCKED");
            return false;
        }
        wroteAny = true;
    } else if (goldSize != TCM_AW55_CAL_SIZE) {
        ws->backupFailedLocked = true;
        copyStr(msgOut, msgCap, "SD CARD AUTO-BACKUP FAILED - LOCKED");
        return false;
    }
    ws->goldenBackupVerified = true;

    // 2. At most ONE timestamped pre-write backup per session!
    if (!s_sessionPreSaveWritten) {
        char ts[24];
        formatRtcTimestamp(ts, sizeof(ts));
        char stemTok[28];
        sanitizeToken(ws->loadedStem[0] ? ws->loadedStem : calTok, stemTok, sizeof(stemTok));
        char prePath[96];
        snprintf(prePath, sizeof(prePath), "%s/%.22s_PRE_SAVE_%s.bin", TCM_MOD_BACKUP_DIR, stemTok, ts);

        if (!writeAndVerifySdFile(prePath, ws->baseCal, TCM_AW55_CAL_SIZE, ws->scratch)) {
            ws->backupFailedLocked    = true;
            ws->sessionBackupVerified = false;
            copyStr(msgOut, msgCap, "SD CARD AUTO-BACKUP FAILED - LOCKED");
            copyStr(ws->statusBanner, sizeof(ws->statusBanner), "SD CARD AUTO-BACKUP FAILED - LOCKED");
            return false;
        }
        s_sessionPreSaveWritten   = true;
        ws->sessionBackupVerified = true;
        const char* bn = strrchr(prePath, '/');
        copyStr(ws->lastBackupName, sizeof(ws->lastBackupName), bn ? (bn + 1) : prePath);
        wroteAny = true;
    } else {
        ws->sessionBackupVerified = true;
    }

    ws->backupFailedLocked = false;
    if (wroteAny) {
        tcmModScanFiles();
        if (outCreatedNewBackup) *outCreatedNewBackup = true;
        copyStr(msgOut, msgCap, "PRE-WRITE BACKUP SAVED TO SD");
    } else {
        copyStr(msgOut, msgCap, "AUTO-BACKUP VERIFIED");
    }
    return true;
}

bool tcmModSelectPreset(TcmModPreset preset, bool* outNewBackup, char* msgOut, size_t msgCap) {
    if (outNewBackup) *outNewBackup = false;
    if (preset == TCM_PRESET_STOCK) {
        return tcmModResetToDefaultInRam(msgOut, msgCap);
    }
    copyStr(msgOut, msgCap, "PRESETS REMOVED - USE DEFAULT");
    return false;
}

bool tcmModCommitEditedParams(const TcmModParams& nextParams,
                              const TcmPointOverrides* nextOverrides,
                              bool* outNewBackup, char* msgOut, size_t msgCap) {
    if (outNewBackup) *outNewBackup = false;
    if (tcmModJobRunning()) {
        copyStr(msgOut, msgCap, "ECU BUSY - WAIT FOR ACTIVE JOB");
        return false;
    }
    TcmModWorkspace* ws = tcmModWs();
    if (!ws || !ws->calLoaded) {
        copyStr(msgOut, msgCap, "LOAD A VALID AW55 CAL FIRST");
        return false;
    }
    if (!ws->calInfo.tablesRecognized) {
        copyStr(msgOut, msgCap, "UNKNOWN CAL LAYOUT - TABLE EDITS BLOCKED");
        return false;
    }

    // Pure PSRAM edit ONLY: NEVER write an SD backup on stepper tap!
    ws->params = nextParams;
    const uint16_t maxTq = ws->allowOver330Nm ? 360U : 330U;
    if (ws->params.torqueCapLowNm > maxTq)  ws->params.torqueCapLowNm  = maxTq;
    if (ws->params.torqueCapHighNm > maxTq) ws->params.torqueCapHighNm = maxTq;
    if (nextOverrides) {
        ws->overrides = *nextOverrides;
    }
    if (tcmParamsAreStock(ws->params, ws->baseCal, &ws->overrides)) {
        ws->params.preset = TCM_PRESET_STOCK;
        memcpy(ws->workCal, ws->baseCal, TCM_AW55_CAL_SIZE);
        memset(&ws->stats, 0, sizeof(ws->stats));
        ws->stats.newCsum0    = ws->calInfo.baseCsum0;
        ws->calInfo.workCsum0 = ws->calInfo.baseCsum0;
    } else {
        ws->params.preset = TCM_PRESET_CUSTOM;
        (void)tcmRebuildWorkCalibration(ws->baseCal, ws->workCal, ws->calInfo, ws->params, &ws->overrides, ws->stats);
        ws->calInfo.workCsum0 = ws->stats.newCsum0;
    }

    if (s_ecuPtr) {
        portENTER_CRITICAL(&s_ecuMux);
        s_ecuPtr->dryRunPassed = false;
        portEXIT_CRITICAL(&s_ecuMux);
    }
    return true;
}

bool tcmModSaveTunedCalibration(char* msgOut, size_t msgCap) {
    if (tcmModJobRunning()) {
        copyStr(msgOut, msgCap, "ECU BUSY - WAIT FOR ACTIVE JOB");
        return false;
    }
    TcmModWorkspace* ws = tcmModWs();
    if (!ws || !ws->calLoaded || !ws->calInfo.validMagic) {
        copyStr(msgOut, msgCap, "LOAD A VALID AW55 CAL FIRST");
        return false;
    }

    // Recompute fresh checksum & GBF header right before checking binary modification
    if (tcmParamsAreStock(ws->params, ws->baseCal, &ws->overrides)) {
        memcpy(ws->workCal, ws->baseCal, TCM_AW55_CAL_SIZE);
        memset(&ws->stats, 0, sizeof(ws->stats));
        ws->stats.newCsum0    = ws->calInfo.baseCsum0;
        ws->calInfo.workCsum0 = ws->calInfo.baseCsum0;
    } else {
        (void)tcmRebuildWorkCalibration(ws->baseCal, ws->workCal, ws->calInfo, ws->params, &ws->overrides, ws->stats);
        ws->calInfo.workCsum0 = ws->stats.newCsum0;
    }

    const bool isModified = (memcmp(ws->workCal, ws->baseCal, TCM_AW55_CAL_SIZE) != 0);
    if (!isModified) {
        copyStr(msgOut, msgCap, "NO EDITS TO SAVE (AT DEFAULT)");
        return false;
    }

    bool newBak = false;
    if (!tcmModGateBeforeEditOrFlash(&newBak, msgOut, msgCap)) {
        return false; // Fail-closed!
    }

    UiBusyLockScope busyLock("PLEASE WAIT...", "Saving Tuned TCM Calibration...");

    char calTok[20];
    sanitizeToken(ws->calInfo.calPn, calTok, sizeof(calTok));

    char slotTag[16];
    if (ws->saveSlotIdx >= 1U && ws->saveSlotIdx <= 9U) {
        snprintf(slotTag, sizeof(slotTag), "MOD%u", static_cast<unsigned>(ws->saveSlotIdx));
    } else {
        switch (ws->params.preset) {
            case TCM_PRESET_OEM_PLUS:   copyStr(slotTag, sizeof(slotTag), "OEMPLUS"); break;
            case TCM_PRESET_SPORT_STG1: copyStr(slotTag, sizeof(slotTag), "SPORT_STG1"); break;
            case TCM_PRESET_STOCK:      copyStr(slotTag, sizeof(slotTag), "VERIFIED_COPY"); break;
            default:                    copyStr(slotTag, sizeof(slotTag), "CUSTOM"); break;
        }
    }

    char binPath[96], gbfPath[96];
    snprintf(binPath, sizeof(binPath), "%s/%s%s_%s.bin", TCM_MOD_ROOT_DIR, calTok, ws->calInfo.alpha, slotTag);
    snprintf(gbfPath, sizeof(gbfPath), "%s/%s%s_%s.gbf", TCM_MOD_ROOT_DIR, calTok, ws->calInfo.alpha, slotTag);

    // Hard safety guard: NEVER overwrite *_stock.* or /TCM_TUNES/BACKUPS/*
    if (containsStockTagIgnoreCase(binPath) || containsStockTagIgnoreCase(gbfPath) ||
        strncmp(binPath, TCM_MOD_BACKUP_DIR, strlen(TCM_MOD_BACKUP_DIR)) == 0) {
        copyStr(msgOut, msgCap, "PROTECTED STOCK NAME - BLOCKED");
        return false;
    }

    if (!writeAndVerifySdFile(binPath, ws->workCal, TCM_AW55_CAL_SIZE, ws->scratch)) {
        copyStr(msgOut, msgCap, "SD SAVE FAILED (.BIN)");
        return false;
    }

    uint8_t* gbfBuf = static_cast<uint8_t*>(heap_caps_malloc(TCM_AW55_GBF_TOTAL_SIZE, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    if (!gbfBuf) {
        copyStr(msgOut, msgCap, "PSRAM ALLOC FAILED (.GBF)");
        return false;
    }
    tcmBuildGbfHeader20(ws->calInfo, ws->baseCal, ws->workCal, gbfBuf);
    memcpy(gbfBuf + 20U, ws->workCal, TCM_AW55_CAL_SIZE);
    const bool gbfOk = writeAndVerifySdFile(gbfPath, gbfBuf, TCM_AW55_GBF_TOTAL_SIZE, ws->scratch);
    heap_caps_free(gbfBuf);

    if (!gbfOk) {
        copyStr(msgOut, msgCap, "SD SAVE FAILED (.GBF)");
        return false;
    }

    // Cycle auto-slot MOD1..MOD9 if user was using numbered slots
    tcmModScanFiles();
    snprintf(msgOut, msgCap, "SAVED %s%s_%s (.BIN+.GBF)", calTok, ws->calInfo.alpha, slotTag);
    copyStr(ws->statusBanner, sizeof(ws->statusBanner), msgOut);
    return true;
}

void tcmModCopyEcuSnapshot(TcmEcuLiveSnapshot& out) {
    (void)tcmModWs();
    if (!s_ecuPtr) {
        memset(&out, 0, sizeof(out));
        return;
    }
    portENTER_CRITICAL(&s_ecuMux);
    out = *s_ecuPtr;
    portEXIT_CRITICAL(&s_ecuMux);
}

bool tcmModJobRunning() {
    if (!s_ecuPtr) return false;
    bool r = false;
    portENTER_CRITICAL(&s_ecuMux);
    r = s_ecuPtr->jobRunning;
    portEXIT_CRITICAL(&s_ecuMux);
    return r;
}

bool tcmModFlashLocked() {
    if (!s_ecuPtr) return false;
    bool l = false;
    portENTER_CRITICAL(&s_ecuMux);
    l = s_ecuPtr->flashLocked;
    portEXIT_CRITICAL(&s_ecuMux);
    return l;
}

bool tcmModEcmVehicleTrafficSeen() {
    return s_ecmTrafficSeen;
}

bool tcmModToggleBenchOverride(char* msgOut, size_t msgCap) {
    (void)tcmModWs();
    if (!s_ecuPtr) return false;
    if (s_ecmTrafficSeen) {
        portENTER_CRITICAL(&s_ecuMux);
        s_ecuPtr->benchHarnessOverride = false;
        s_ecuPtr->seq++;
        portEXIT_CRITICAL(&s_ecuMux);
        copyStr(msgOut, msgCap, "BLOCKED: 0x110/0x7E8 VEHICLE ECM ON P-BUS");
        return false;
    }
    bool nowOn = false;
    portENTER_CRITICAL(&s_ecuMux);
    s_ecuPtr->benchHarnessOverride = !s_ecuPtr->benchHarnessOverride;
    nowOn = s_ecuPtr->benchHarnessOverride;
    s_ecuPtr->seq++;
    portEXIT_CRITICAL(&s_ecuMux);
    copyStr(msgOut, msgCap, nowOn ? "BENCH HARNESS OVERRIDE ARMED" : "BENCH OVERRIDE OFF");
    return true;
}

bool tcmModStartEcuJob(TcmEcuJobKind job, char* errOut, size_t errCap) {
    (void)tcmModWs();
    if (!s_ecuPtr || job == TCM_JOB_NONE) {
        copyStr(errOut, errCap, "INVALID JOB");
        return false;
    }
    if (tcmModJobRunning()) {
        copyStr(errOut, errCap, "ECU JOB ALREADY RUNNING");
        return false;
    }

    // Immediate pre-flight checks before spawning worker (DRY_RUN never writes SD backups!)
    if (job == TCM_JOB_FLASH_CAL || job == TCM_JOB_DRY_RUN) {
        if (!s_ws || !s_ws->calLoaded || !s_ws->calInfo.validMagic) {
            copyStr(errOut, errCap, "LOAD A VALID 64KB CAL FIRST");
            return false;
        }
        if (job == TCM_JOB_FLASH_CAL && tcmModIsModified()) {
            bool newBak = false;
            if (!tcmModGateBeforeEditOrFlash(&newBak, errOut, errCap)) {
                return false;
            }
        }
    }

    VehicleStateSnapshot st{};
    readSnapshot(st);
    if (!st.c1LinkOk) {
        copyStr(errOut, errCap, "C6_1 P-BUS BRIDGE OFFLINE");
        return false;
    }
    if ((job == TCM_JOB_FLASH_CAL || job == TCM_JOB_RESET_ADAPT || job == TCM_JOB_CLEAR_DTCS) && st.rpm > 0U) {
        copyStr(errOut, errCap, "ENGINE RUNNING (RPM MUST BE 0)");
        return false;
    }
    if ((job == TCM_JOB_FLASH_CAL || job == TCM_JOB_RESET_ADAPT) && st.speedKph10 > 0U) {
        copyStr(errOut, errCap, "VEHICLE MOVING (SPEED MUST BE 0)");
        return false;
    }

    s_workerAbort = false;
    s_tp.clearAbort();
    portENTER_CRITICAL(&s_ecuMux);
    s_ecuPtr->activeJob   = job;
    s_ecuPtr->jobRunning  = true;
    s_ecuPtr->flashLocked = false;
    s_ecuPtr->progressPct = 1U;
    copyStr(s_ecuPtr->stageText, sizeof(s_ecuPtr->stageText), "STARTING");
    copyStr(s_ecuPtr->statusLine1, sizeof(s_ecuPtr->statusLine1), "Opening P-Bus diagnostic session...");
    s_ecuPtr->statusLine2[0] = '\0';
    s_ecuPtr->seq++;
    portEXIT_CRITICAL(&s_ecuMux);

    const BaseType_t rc = xTaskCreatePinnedToCore(
        tcmWorkerTaskEntry,
        "Task_TcmWork",
        8192,
        reinterpret_cast<void*>(static_cast<uintptr_t>(job)),
        10,
        &s_workerTask,
        1);
    if (rc != pdPASS) {
        portENTER_CRITICAL(&s_ecuMux);
        s_ecuPtr->activeJob  = TCM_JOB_NONE;
        s_ecuPtr->jobRunning = false;
        s_ecuPtr->seq++;
        portEXIT_CRITICAL(&s_ecuMux);
        copyStr(errOut, errCap, "WORKER TASK SPAWN FAILED");
        return false;
    }
    copyStr(errOut, errCap, "STARTED");
    return true;
}

void tcmModRequestAbortJob() {
    if (tcmModFlashLocked()) return; // Never abort mid-$A5/$34/$36 flash erase/program!
    s_workerAbort = true;
    s_tp.requestAbort();
}

void tcmModFormatGearLabel(uint8_t gearPrndm, char* out, size_t cap) {
    if (!out || cap == 0U) return;
    switch (gearPrndm) {
        case 0U:  copyStr(out, cap, "--"); break;
        case 1U:  copyStr(out, cap, "P");  break;
        case 2U:  copyStr(out, cap, "R");  break;
        case 3U:  copyStr(out, cap, "N");  break;
        case 4U:  copyStr(out, cap, "D");  break;
        case 5U:  copyStr(out, cap, "M1"); break;
        case 6U:  copyStr(out, cap, "M2"); break;
        case 7U:  copyStr(out, cap, "M3"); break;
        case 8U:  copyStr(out, cap, "M4"); break;
        case 9U:  copyStr(out, cap, "M5"); break;
        case 11U: copyStr(out, cap, "M1"); break;
        case 12U: copyStr(out, cap, "M2"); break;
        case 13U: copyStr(out, cap, "M3"); break;
        case 14U: copyStr(out, cap, "M4"); break;
        case 15U: copyStr(out, cap, "M5"); break;
        default:  snprintf(out, cap, "G%u", static_cast<unsigned>(gearPrndm)); break;
    }
}

void tcmModStandaloneRun(IcmLinkPort* c6Port, IcmRouter* router) {
    (void)c6Port;
    sa::initHardware(true);                         // display (PWM held at 0) + FT5x06 touch + exclusive SD
    g_displayHw.setAutoRevealOnFirstFrame(false);   // shell UI ramps 0 -> target after frame 1
    s_tcmRouter = router;
    if (!s_tcmRouter) {
        sa::fatalMessage("TCM ADJUSTMENTS", "UART router unavailable");
    }
    initErrorSystem();
    icm2CoexistInitOnSdReady(s_tcmRouter, false, true);
    if (sa::sdReady()) {
        userSdConfigLoadOrCreate();                 // /user_config.json security_keys table
    }

    // Allocate PSRAM calibration workspace & auto-load 55560820AA stock calibration if present
    (void)tcmModWs();
    (void)tcmModAutoLoadInitial();

    xTaskCreatePinnedToCore(tcmUartTask, "SA_TcmUart", 8192, nullptr, 22, nullptr, 0);

    initTouchNav();
    initIcm2UiShell(ICM2_SHELL_TCM_MOD);
    icm2UiSetShellExitHandler(tcmModShellExit);
    xTaskCreatePinnedToCore(taskInputTouch, "SA_Touch", 8192, nullptr, 16, nullptr, 1);
    if (!icmSpawnStaticUiRenderTask("SA_TcmUi")) {
        sa::fatalMessage("TCM ADJUSTMENTS", "Static UI task alloc failed");
    }
    for (;;) {
        vTaskDelay(portMAX_DELAY);
    }
}
