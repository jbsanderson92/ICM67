#include <Arduino.h>
#include <Preferences.h>
#include <SPI.h>
#include <math.h>
#include <string.h>

#include "../../user_config.h"
#include "../../shared_protocol.h"
#include "../common/icm_link.h"
#include "shared_state.h"
#include "psram_ring.h"
#include "sd_logger.h"
#include "usb_slcan_cli.h"
#include "display_hw.h"
#include "touch_nav.h"
#include "icm2_ui.h"
#include "sid_renderer.h"
#include "dtc_decoder.h"
#include "err_notify.h"
#include "tech2_mode.h"

namespace {

IcmLinkPort          g_c6Port;
IcmRouter            g_router;
bool                 g_inTech2Mode = false;
VehicleStateSnapshot g_core0Snap;
SidRenderer          g_sidRenderer;

// GoCAN scan/clear tracking (Core 0)
bool                 g_waitDiagP         = false;
bool                 g_waitDiagI         = false;
uint32_t             g_diagStartMs       = 0;
uint8_t              g_diagActiveCmd     = 0;
uint32_t             g_logStartUartDrops = 0;
bool                 g_core0WasCarAwake  = false;
IcmCanLogBatchPayload s_uartBatchTmp{};
SdLoggerStats         s_uartSdStatsTmp{};

// MPG integration state (Core 0)
uint32_t g_mpgLastUpdateMs = 0;
uint32_t g_mpgLastFuelMl   = 0;
bool     g_mpgFuelSynced   = false;
float    g_mpgWinMiles     = 0.0f;
float    g_mpgWinGal       = 0.0f;
uint32_t g_mpgWinMs        = 0;

// Last-pull auto-resetting Boost Peak state (Core 0)
bool     g_boostPullActive = false;
uint32_t g_boostLowSinceMs = 0;

// Boot-settle UART CRC baseline & subsystem ERR trackers (Core 0)
bool     g_crcArmed           = false;
bool     g_c2BaselineSet      = false;
bool     g_c1BaselineSet      = false;
uint32_t g_crcBaseS3          = 0;
uint32_t g_crcBaseC2          = 0;
uint32_t g_crcBaseC1          = 0;
uint32_t g_lastAckS3Crc       = 0;
uint32_t g_lastAckC2Crc       = 0;
uint32_t g_lastAckC1Crc       = 0;
uint32_t g_lastAckSimCrc      = 0;
bool     g_prevC2BusOff       = false;
bool     g_prevC1BusOff       = false;
uint16_t g_lastT8ErrSeq       = 0;
IcmUiBusModePayload g_uiBusMode{ ICM_UIBUS_SCREEN_AWAKE | ICM_UIBUS_NEED_PBUS_SUMMARY, 0U, 0U, 0U };
uint32_t g_lastBusModeTxMs    = 0;
uint32_t g_lastIbusRxActMs    = 0;
uint32_t g_lastPbusRxActMs    = 0;
uint32_t g_prevC2HbRxFrames   = 0;
uint32_t g_prevC1HbRxFrames   = 0;
uint32_t g_prevC2UptimeMs     = 0;
uint32_t g_prevC1UptimeMs     = 0;

void updateMpgModel(VehicleStateSnapshot& st, uint32_t nowMs) {
    if (g_mpgLastUpdateMs == 0U) {
        g_mpgLastUpdateMs = nowMs;
        return;
    }
    const uint32_t dtMs = nowMs - g_mpgLastUpdateMs;
    if (dtMs == 0U) return;
    g_mpgLastUpdateMs = nowMs;

    const float dtSec = (dtMs > 2000UL) ? 0.1f : (static_cast<float>(dtMs) / 1000.0f);
    st.speedMph = static_cast<float>(st.speedKph10) * 0.0621371f;

    const float dMiles = (st.speedMph * dtSec) / 3600.0f;
    st.tripMiles += dMiles;
    g_mpgWinMiles += dMiles;
    g_mpgWinMs    += dtMs;

    if (!g_mpgFuelSynced || st.usedFuelMl < g_mpgLastFuelMl) {
        g_mpgLastFuelMl = st.usedFuelMl;
        g_mpgFuelSynced = true;
    } else {
        const uint32_t dMl = st.usedFuelMl - g_mpgLastFuelMl;
        g_mpgLastFuelMl = st.usedFuelMl;
        const float dGal = static_cast<float>(dMl) / 3785.411784f;
        st.tripFuelGal += dGal;
        g_mpgWinGal    += dGal;
    }

    if (st.rpm == 0U || st.speedMph < 1.5f) {
        st.instMpg    = 0.0f;
        g_mpgWinMiles = 0.0f;
        g_mpgWinGal   = 0.0f;
        g_mpgWinMs    = 0U;
    } else if (g_mpgWinMs >= 1200UL) {
        const float rawInst = (g_mpgWinGal < 0.00005f) ? 99.9f : constrain(g_mpgWinMiles / g_mpgWinGal, 0.0f, 99.9f);
        st.instMpg    = (st.instMpg <= 0.1f) ? rawInst : (st.instMpg * 0.55f + rawInst * 0.45f);
        g_mpgWinMiles = 0.0f;
        g_mpgWinGal   = 0.0f;
        g_mpgWinMs    = 0U;
    }

    st.avgMpg = (st.tripFuelGal > 0.002f) ? constrain(st.tripMiles / st.tripFuelGal, 0.0f, 99.9f) : 0.0f;

    if (st.remFuelPct >= 0) {
        const float remGal = static_cast<float>(st.remFuelPct) * 0.264172f;
        const float estMpg = (st.avgMpg > 8.0f) ? st.avgMpg : 24.0f;
        st.rangeMiles = remGal * estMpg;
    } else {
        st.rangeMiles = -1.0f;
    }
}

struct PersistedS3MarriageV1 {
    uint32_t magic;
    uint8_t  married;
    uint16_t codeA;
    char     vin[18];
    uint8_t  crc8;
};
constexpr uint32_t kS3MarMagic = 0x53334D52UL; // 'S3MR'
PersistedS3MarriageV1 g_lastSavedS3Mar{};
bool                  g_hasSavedS3Mar = false;

void loadS3MarriageNvs(VehicleStateSnapshot& snap) {
    Preferences prefs;
    if (prefs.begin("icm2_mar", true)) {
        PersistedS3MarriageV1 m{};
        const size_t n = prefs.getBytes("mar_s3", &m, sizeof(m));
        prefs.end();
        if (n == sizeof(PersistedS3MarriageV1) && m.magic == kS3MarMagic) {
            const uint8_t crc = icm_crc8_j1850(reinterpret_cast<const uint8_t*>(&m), sizeof(m) - 1U);
            if (crc == m.crc8) {
                if (m.married != 0U) {
                    snap.statusBits |= ICM_TEL_MARRIED_045;
                } else {
                    snap.statusBits &= static_cast<uint16_t>(~ICM_TEL_MARRIED_045);
                }
                snap.marriageCodeA = m.codeA;
                m.vin[17]          = '\0';
                if (strlen(m.vin) >= 11U) {
                    strncpy(snap.vin, m.vin, 17);
                    snap.vin[17] = '\0';
                }
                g_lastSavedS3Mar = m;
                g_hasSavedS3Mar  = true;
            }
        }
    }
}

void saveS3MarriageNvsIfChanged(bool married, uint16_t codeA, const char* vin) {
    PersistedS3MarriageV1 m{};
    m.magic   = kS3MarMagic;
    m.married = married ? 1U : 0U;
    m.codeA   = married ? codeA : 0U;
    strncpy(m.vin, (vin && vin[0]) ? vin : USER_VEHICLE_VIN, 17);
    m.vin[17] = '\0';
    m.crc8    = icm_crc8_j1850(reinterpret_cast<const uint8_t*>(&m), sizeof(m) - 1U);
    if (g_hasSavedS3Mar && memcmp(&m, &g_lastSavedS3Mar, sizeof(m)) == 0) {
        return;
    }
    Preferences prefs;
    if (prefs.begin("icm2_mar", false)) {
        prefs.putBytes("mar_s3", &m, sizeof(m));
        prefs.end();
        g_lastSavedS3Mar = m;
        g_hasSavedS3Mar  = true;
    }
}

void pushCanRecord(uint8_t busId, const CanLogRecord& rec) {
    if (busId == ICM_BUS_IBUS) {
        g_ibusRing.push(rec);
    } else {
        g_pbusRing.push(rec);
    }
    if ((rec.flags & ICM_CAN_FLAG_SYNTH_TEST) == 0U) {
        g_sidRenderer.onCanRecord(rec, millis());
        usbSlcanOnCanRecord(rec);
    }
}

void onLocalPacket(const IcmPacketHeader& hdr, const uint8_t* payload, void* ctx) {
    (void)ctx;
    const uint32_t nowMs = millis();
    const bool wasC2     = g_core0Snap.c2LinkOk;
    const bool wasC1     = g_core0Snap.c1LinkOk;
    const bool relayed   = (ICM_GET_FLAGS(hdr.ver_flags) & ICM_FLAG_RELAYED) != 0U;

    if (hdr.src_node == ICM_NODE_C6_IBUS_RTC) {
        g_core0Snap.c2LinkOk   = true;
        g_core0Snap.c2LastRxMs = nowMs;
    } else if (hdr.src_node == ICM_NODE_C6_PBUS_HPD) {
        g_core0Snap.c1LinkOk   = true;
        g_core0Snap.c1LastRxMs = nowMs;
        if (relayed) {
            g_core0Snap.c2LinkOk   = true;
            g_core0Snap.c2LastRxMs = nowMs;
        }
    }

    switch (hdr.msg_type) {
        case ICM_MSG_HEARTBEAT:
            if (hdr.payload_len >= 5U) {
                IcmHeartbeatPayload hb{};
                const size_t copyLen = min<size_t>(hdr.payload_len, sizeof(hb));
                memcpy(&hb, payload, copyLen);
                const bool busOffNow = (hb.status_flags & ICM_HB_FLG_BUS_OFF) != 0U;
                if (hdr.src_node == ICM_NODE_C6_IBUS_RTC) {
                    if (!g_c2BaselineSet || hb.uptime_ms < 3000UL || !g_crcArmed) {
                        g_crcBaseC2     = hb.crc_errors;
                        g_lastAckC2Crc  = hb.crc_errors;
                        g_c2BaselineSet = true;
                    }
                    if (hb.uptime_ms < g_prevC2UptimeMs || !wasC2) {
                        g_core0Snap.c2BootSeq++;
                    }
                    g_prevC2UptimeMs = hb.uptime_ms;
                    if (busOffNow && !g_prevC2BusOff) {
                        icm2_notify_error(ERR_SRC_CAN_BUS, 2U, "C6_2 I-BUS TWAI BUS-OFF");
                    }
                    g_prevC2BusOff          = busOffNow;
                    g_core0Snap.c2LinkOk    = true;
                    g_core0Snap.c2LastRxMs  = nowMs;
                    if (hb.rx_frames > g_prevC2HbRxFrames) {
                        g_lastIbusRxActMs = nowMs;
                    }
                    g_prevC2HbRxFrames      = hb.rx_frames;
                    g_core0Snap.c2RxFrames  = hb.rx_frames;
                    g_core0Snap.c2CrcErrors = hb.crc_errors;
                    if ((hb.status_flags & ICM_HB_FLG_BUS_OK) != 0U) {
                        g_lastIbusRxActMs  = nowMs;
                        g_core0Snap.ibusOk = true;
                    } else if (!busOffNow && g_lastIbusRxActMs != 0U && icm_elapsed_ms(nowMs, g_lastIbusRxActMs) <= 2500UL) {
                        g_core0Snap.ibusOk = true;
                    } else {
                        g_core0Snap.ibusOk = false;
                    }
                } else if (hdr.src_node == ICM_NODE_C6_PBUS_HPD) {
                    if (!g_c1BaselineSet || hb.uptime_ms < 3000UL || !g_crcArmed) {
                        g_crcBaseC1     = hb.crc_errors;
                        g_lastAckC1Crc  = hb.crc_errors;
                        g_c1BaselineSet = true;
                    }
                    if (hb.uptime_ms < g_prevC1UptimeMs || !wasC1) {
                        g_core0Snap.c1BootSeq++;
                        g_sidRenderer.onPeerReconnect();
                    }
                    g_prevC1UptimeMs = hb.uptime_ms;
                    if (busOffNow && !g_prevC1BusOff) {
                        icm2_notify_error(ERR_SRC_CAN_BUS, 1U, "C6_1 P-BUS TWAI BUS-OFF");
                    }
                    g_prevC1BusOff          = busOffNow;
                    g_core0Snap.c1LinkOk    = true;
                    g_core0Snap.c1LastRxMs  = nowMs;
                    if (hb.rx_frames > g_prevC1HbRxFrames) {
                        g_lastPbusRxActMs = nowMs;
                    }
                    g_prevC1HbRxFrames      = hb.rx_frames;
                    g_core0Snap.c1RxFrames  = hb.rx_frames;
                    g_core0Snap.c1CrcErrors = hb.crc_errors;
                    if ((hb.status_flags & ICM_HB_FLG_BUS_OK) != 0U) {
                        g_lastPbusRxActMs  = nowMs;
                        g_core0Snap.pbusOk = true;
                    } else if (!busOffNow && g_lastPbusRxActMs != 0U && icm_elapsed_ms(nowMs, g_lastPbusRxActMs) <= 2500UL) {
                        g_core0Snap.pbusOk = true;
                    } else {
                        g_core0Snap.pbusOk = false;
                    }
                    g_core0Snap.hpdOk       = (hb.status_flags & ICM_HB_FLG_PERIPH_OK) != 0U;
                }
            }
            break;

        case ICM_MSG_BUS_DIAG:
            if (hdr.payload_len == sizeof(IcmBusDiagPayload)) {
                IcmBusDiagPayload bd{};
                memcpy(&bd, payload, sizeof(bd));
                if (hdr.src_node == ICM_NODE_C6_IBUS_RTC) {
                    if (bd.can_rx_frames > g_core0Snap.c2BusDiag.can_rx_frames) {
                        g_lastIbusRxActMs  = nowMs;
                        g_core0Snap.ibusOk = true;
                    }
                    g_core0Snap.c2BusDiag      = bd;
                    g_core0Snap.c2BusDiagValid = true;
                    g_core0Snap.c2RxFrames     = bd.can_rx_frames;
                } else if (hdr.src_node == ICM_NODE_C6_PBUS_HPD) {
                    if (bd.can_rx_frames > g_core0Snap.c1BusDiag.can_rx_frames) {
                        g_lastPbusRxActMs  = nowMs;
                        g_core0Snap.pbusOk = true;
                    }
                    g_core0Snap.c1BusDiag      = bd;
                    g_core0Snap.c1BusDiagValid = true;
                    g_core0Snap.c1RxFrames     = bd.can_rx_frames;
                }
                usbSlcanOnBusDiag(hdr.src_node, bd);
            }
            break;
        case ICM_MSG_PING_RESP:
            if (hdr.payload_len >= 12U) {
                IcmPingRespPayload pr{};
                const size_t copyLen = min<size_t>(hdr.payload_len, sizeof(pr));
                memcpy(&pr, payload, copyLen);
                usbSlcanOnPingResp(hdr.src_node, pr);
            }
            break;

        case ICM_MSG_CAN_LOG_BATCH:
            if (hdr.payload_len >= 6U) {
                memcpy(&s_uartBatchTmp, payload, hdr.payload_len > sizeof(s_uartBatchTmp) ? sizeof(s_uartBatchTmp) : hdr.payload_len);
                const uint8_t cnt = (s_uartBatchTmp.count > ICM_CAN_BATCH_MAX_RECORDS) ? ICM_CAN_BATCH_MAX_RECORDS : s_uartBatchTmp.count;
                uint16_t synthCount = 0U;
                uint16_t realRxCount = 0U;
                for (uint8_t i = 0; i < cnt; i++) {
                    CanLogRecord rec{};
                    rec.ts_ms  = s_uartBatchTmp.base_ts_ms + s_uartBatchTmp.records[i].dt_ms;
                    rec.can_id = ICM_UNPACK_CAN_ID(s_uartBatchTmp.records[i].id_dlc_flags);
                    rec.bus_id = s_uartBatchTmp.bus_id;
                    rec.dlc    = ICM_UNPACK_CAN_DLC(s_uartBatchTmp.records[i].id_dlc_flags);
                    if (rec.dlc > 8U) rec.dlc = 8U;
                    rec.flags  = ICM_UNPACK_SELF_TX(s_uartBatchTmp.records[i].id_dlc_flags) ? ICM_CAN_FLAG_SELF_TX : ICM_CAN_FLAG_NONE;
                    memcpy(rec.data, s_uartBatchTmp.records[i].data, 8U);
                    if (rec.can_id == 0x7FEU && rec.dlc == 8U &&
                        rec.data[0] == 'S' && rec.data[1] == 'E' && rec.data[2] == 'L' && rec.data[3] == 'F') {
                        rec.flags |= ICM_CAN_FLAG_SYNTH_TEST;
                        synthCount++;
                    } else if ((rec.flags & ICM_CAN_FLAG_SELF_TX) == 0U) {
                        realRxCount++;
                    }
                    pushCanRecord(s_uartBatchTmp.bus_id, rec);
                }
                if (realRxCount > 0U) {
                    if (s_uartBatchTmp.bus_id == ICM_BUS_IBUS) {
                        g_lastIbusRxActMs  = nowMs;
                        g_core0Snap.ibusOk = true;
                    } else if (s_uartBatchTmp.bus_id == ICM_BUS_PBUS) {
                        g_lastPbusRxActMs  = nowMs;
                        g_core0Snap.pbusOk = true;
                    }
                }
                if (synthCount > 0U) {
                    usbSlcanOnSynthFrame(synthCount);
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
                pushCanRecord(f.bus_id, rec);
                if ((rec.flags & (ICM_CAN_FLAG_SELF_TX | ICM_CAN_FLAG_SYNTH_TEST)) == 0U) {
                    if (f.bus_id == ICM_BUS_IBUS) {
                        g_lastIbusRxActMs  = nowMs;
                        g_core0Snap.ibusOk = true;
                    } else if (f.bus_id == ICM_BUS_PBUS) {
                        g_lastPbusRxActMs  = nowMs;
                        g_core0Snap.pbusOk = true;
                    }
                }
            }
            break;

        case ICM_MSG_POWER_STATE:
            if (hdr.payload_len == sizeof(IcmPowerStatePayload)) {
                IcmPowerStatePayload p{};
                memcpy(&p, payload, sizeof(p));
                g_core0Snap.powerMode    = p.power_mode;
                g_core0Snap.powerFlags   = p.flags;
                g_core0Snap.keyOutRemSec = p.key_out_rem_sec;
                const bool awake = (p.power_mode != ICM_PWR_SLEEP_OFF) || (p.key_060[0] != 0U) || (p.key_060[1] != 0U);
                if (awake) {
                    g_core0WasCarAwake = true;
                    notifySdBusAwake();
                } else if (g_core0WasCarAwake) {
                    g_core0WasCarAwake = false;
                    requestSdSleepClose();
                }
            }
            break;

        case ICM_MSG_RTC_STATUS:
            if (hdr.payload_len == sizeof(IcmRtcStatusPayload)) {
                IcmRtcStatusPayload r{};
                memcpy(&r, payload, sizeof(r));
                g_core0Snap.rtcYear  = r.year;
                g_core0Snap.rtcMonth = r.month;
                g_core0Snap.rtcDay   = r.day;
                g_core0Snap.rtcHour  = (r.rtc_stat >= 1U) ? static_cast<int8_t>(r.hour) : -1;
                g_core0Snap.rtcMin   = (r.rtc_stat >= 1U) ? static_cast<int8_t>(r.minute) : -1;
                g_core0Snap.rtcSec   = (r.rtc_stat >= 1U) ? static_cast<int8_t>(r.second) : -1;
                g_core0Snap.rtcStat  = r.rtc_stat;
                updateSdRtcStamp(r.year, r.month, r.day, g_core0Snap.rtcHour, g_core0Snap.rtcMin, g_core0Snap.rtcSec);
            }
            break;

        case ICM_MSG_TELEM_PBUS:
            if (hdr.payload_len >= 19U) {
                IcmTelemPbusPayload tp{};
                tp.iat_c = -99;
                const size_t copyLen = min<size_t>(hdr.payload_len, sizeof(tp));
                memcpy(&tp, payload, copyLen);
                g_core0Snap.pbusOk = (tp.pbus_ok != 0U) ||
                                     (g_lastPbusRxActMs != 0U && icm_elapsed_ms(nowMs, g_lastPbusRxActMs) <= 2500UL);
                if (tp.pbus_ok != 0U) {
                    g_lastPbusRxActMs = nowMs;
                }
                const bool c2Stale = !g_core0Snap.c2LinkOk ||
                                     (g_core0Snap.c2LastRxMs == 0U) ||
                                     (icm_elapsed_ms(nowMs, g_core0Snap.c2LastRxMs) > VehicleStateSnapshot::ICM_NODE_LINK_TIMEOUT_MS);
                if (c2Stale) {
                    g_core0Snap.rpm         = tp.rpm;
                    g_core0Snap.speedKph10  = tp.speed_kph10;
                    g_core0Snap.coolantC    = tp.coolant_c;
                    g_core0Snap.atfC        = tp.atf_c;
                    g_core0Snap.gearPrndm   = tp.gear_prndm;
                    g_core0Snap.boostPct    = tp.boost_pct;
                    g_core0Snap.boostPsi    = (hdr.payload_len >= 22U)
                                                  ? (static_cast<float>(tp.boost_psi_x10) * 0.1f)
                                                  : (static_cast<float>(tp.boost_pct) * 0.25f);
                    g_core0Snap.crankStatus = tp.crank_status;
                    g_core0Snap.iatC        = tp.iat_c;
                    g_core0Snap.iatValid    = (tp.ext_flags & ICM_EXT_IAT_VALID) != 0U;
                }
            }
            break;

        case ICM_MSG_TELEM_FULL:
            if (hdr.payload_len >= 44U) {
                IcmTelemFullPayload t{};
                t.iat_c = -99;
                const size_t copyLen = min<size_t>(hdr.payload_len, sizeof(t));
                memcpy(&t, payload, copyLen);
                const bool directC1Fresh = (g_core0Snap.c1LastRxMs != 0U) &&
                                           (icm_elapsed_ms(nowMs, g_core0Snap.c1LastRxMs) <= VehicleStateSnapshot::ICM_NODE_LINK_TIMEOUT_MS);
                g_core0Snap.c2LinkOk     = true;
                g_core0Snap.c2LastRxMs   = nowMs;
                g_core0Snap.c1LinkOk     = (t.c6_1_link_ok != 0U) || directC1Fresh;
                if (t.c6_1_link_ok != 0U) g_core0Snap.c1LastRxMs = nowMs;
                if (t.pbus_ok != 0U) g_lastPbusRxActMs = nowMs;
                if (t.ibus_ok != 0U) g_lastIbusRxActMs = nowMs;
                g_core0Snap.pbusOk       = g_core0Snap.c1LinkOk &&
                                           ((t.pbus_ok != 0U) ||
                                            (g_lastPbusRxActMs != 0U && icm_elapsed_ms(nowMs, g_lastPbusRxActMs) <= 2500UL));
                g_core0Snap.ibusOk       = g_core0Snap.c2LinkOk &&
                                           ((t.ibus_ok != 0U) ||
                                            (g_lastIbusRxActMs != 0U && icm_elapsed_ms(nowMs, g_lastIbusRxActMs) <= 2500UL));
                g_core0Snap.rpm          = t.rpm;
                g_core0Snap.speedKph10   = t.speed_kph10;
                g_core0Snap.coolantC     = t.coolant_c;
                g_core0Snap.ambientC     = t.ambient_c;
                g_core0Snap.atfC         = t.atf_c;
                g_core0Snap.iatC         = t.iat_c;
                g_core0Snap.iatValid     = (t.ext_flags & ICM_EXT_IAT_VALID) != 0U;
                g_core0Snap.reverseActive= (t.ext_flags & ICM_EXT_REVERSE_ACTIVE) != 0U;
                g_core0Snap.scanBusy     = (t.ext_flags & ICM_EXT_SCAN_BUSY) != 0U;
                g_core0Snap.remFuelPct   = t.rem_fuel_pct;
                g_core0Snap.usedFuelMl   = t.used_fuel_ml;
                g_core0Snap.boostPct     = t.boost_pct;
                if (t.boost_pct > g_core0Snap.peakBoostPct) {
                    g_core0Snap.peakBoostPct = t.boost_pct;
                }
                g_core0Snap.boostPsi = (hdr.payload_len >= 46U)
                                           ? (static_cast<float>(t.boost_psi_x10) * 0.1f)
                                           : (static_cast<float>(t.boost_pct) * 0.25f);
                // Last-pull auto-resetting Peak Boost state machine:
                // - Rising >= BOOST_PULL_START_PSI (1.5 PSI) from idle begins a new pull
                // - Dropping <= BOOST_PULL_END_PSI (0.5 PSI) continuously for BOOST_PULL_HOLD_MS (1.5 s) latches pull peak
                if (!g_boostPullActive) {
                    if (g_core0Snap.boostPsi >= BOOST_PULL_START_PSI) {
                        g_boostPullActive        = true;
                        g_boostLowSinceMs        = 0U;
                        g_core0Snap.peakBoostPsi = g_core0Snap.boostPsi;
                    }
                } else {
                    if (g_core0Snap.boostPsi > g_core0Snap.peakBoostPsi) {
                        g_core0Snap.peakBoostPsi = g_core0Snap.boostPsi;
                    }
                    if (g_core0Snap.boostPsi <= BOOST_PULL_END_PSI) {
                        if (g_boostLowSinceMs == 0U) {
                            g_boostLowSinceMs = nowMs;
                        } else if ((nowMs - g_boostLowSinceMs) >= BOOST_PULL_HOLD_MS) {
                            g_boostPullActive = false;
                            g_boostLowSinceMs = 0U;
                        }
                    } else {
                        g_boostLowSinceMs = 0U;
                    }
                }
                g_core0Snap.doorMask     = t.door_mask;
                g_core0Snap.gearPrndm    = t.gear_prndm;
                g_core0Snap.instBrt      = t.inst_brt;
                g_core0Snap.rtcYear      = t.rtc_year;
                g_core0Snap.rtcMonth     = t.rtc_month;
                g_core0Snap.rtcDay       = t.rtc_day;
                g_core0Snap.rtcHour      = t.rtc_hour;
                g_core0Snap.rtcMin       = t.rtc_min;
                g_core0Snap.rtcSec       = t.rtc_sec;
                g_core0Snap.rtcStat      = t.rtc_stat;
                g_core0Snap.ign060Word   = t.ign_060_word;
                g_core0Snap.batteryMv    = t.battery_mv;
#ifdef BATT_VOLT_ADC_PIN
                if (g_core0Snap.batteryMv == 0U) {
                    const uint32_t mv = static_cast<uint32_t>(analogReadMilliVolts(BATT_VOLT_ADC_PIN));
                    g_core0Snap.batteryMv = static_cast<uint16_t>(lroundf(static_cast<float>(mv) * BATT_VOLT_ADC_SCALE));
                }
#endif
                g_core0Snap.keyOutRemSec = t.key_out_rem_sec;
                g_core0Snap.dtcCount     = (dtcStoreCount() > 0U)
                                               ? static_cast<uint8_t>(min<size_t>(255U, dtcStoreCount()))
                                               : t.dtc_count;
                g_core0Snap.statusBits   = t.status_bits;
                g_core0Snap.telltaleBits = t.telltale_bits;
                g_core0Snap.dashFbFlags  = t.dash_fb_flags;
                g_core0Snap.crankStatus  = t.crank_status;
                g_core0Snap.nightPanel   = (t.status_bits & ICM_TEL_NIGHT_PANEL) != 0U;
                g_core0Snap.espOffActive = (t.status_bits & ICM_TEL_ESP_OFF_ACTIVE) != 0U;
                g_core0Snap.unitCfg      = (t.dash_fb_flags & ICM_DFB_UNIT_IMPERIAL) ? 0x20U : 0x10U;
                g_core0Snap.doorLockMask = (t.dash_fb_flags & ICM_DFB_LOCK_DRV_FIRST) ? 0x10U : 0x00U;
                g_core0Snap.ptMode = getUsbPassthroughMode();
                updateSdRtcStamp(t.rtc_year, t.rtc_month, t.rtc_day, t.rtc_hour, t.rtc_min, t.rtc_sec);
                updateMpgModel(g_core0Snap, nowMs);
                const bool awake = (g_core0Snap.powerMode != ICM_PWR_SLEEP_OFF) || (t.ign_060_word != 0U);
                if (awake) {
                    g_core0WasCarAwake = true;
                    notifySdBusAwake();
                } else if (g_core0WasCarAwake && ((t.status_bits & ICM_TEL_SID_SLEEPING) != 0U)) {
                    g_core0WasCarAwake = false;
                    requestSdSleepClose();
                }
            }
            break;

        case ICM_MSG_TELEM_T8_LIVE:
            if (hdr.payload_len == sizeof(IcmTelemT8LivePayload)) {
                IcmTelemT8LivePayload t8{};
                memcpy(&t8, payload, sizeof(t8));
                g_core0Snap.t8LiveFlags = t8.flags;
                g_core0Snap.t8IgnDegX10 = t8.ign_deg_x10;
                memcpy(g_core0Snap.t8KnkCnt, t8.knk_cnt, sizeof(t8.knk_cnt));
                memcpy(g_core0Snap.t8MissfCnt, t8.missf_cnt, sizeof(t8.missf_cnt));
                if ((t8.flags & ICM_T8_LIVE_POLL_ERR) != 0U && t8.err_seq != g_lastT8ErrSeq) {
                    g_lastT8ErrSeq = t8.err_seq;
                    char errTxt[36];
                    if (t8.last_nrc != 0U) {
                        snprintf(errTxt, sizeof(errTxt), "0x7E8 NRC 0x%02X", static_cast<unsigned>(t8.last_nrc));
                    } else {
                        snprintf(errTxt, sizeof(errTxt), "0x7E8 TIMEOUT");
                    }
                    icm2_notify_error(ERR_SRC_T8_POLL, t8.last_nrc, errTxt);
                }
            }
            break;

        case ICM_MSG_VIN:
            if (hdr.payload_len == sizeof(IcmVinPayload)) {
                IcmVinPayload v{};
                memcpy(&v, payload, sizeof(v));
                memcpy(g_core0Snap.vin, v.vin, 18U);
            }
            break;

        case ICM_MSG_MARRIAGE_SYNC:
            if (hdr.payload_len == sizeof(IcmMarriageSyncPayload)) {
                IcmMarriageSyncPayload ms{};
                memcpy(&ms, payload, sizeof(ms));
                if (ms.married != 0U) {
                    g_core0Snap.statusBits |= ICM_TEL_MARRIED_045;
                } else {
                    g_core0Snap.statusBits &= static_cast<uint16_t>(~ICM_TEL_MARRIED_045);
                }
                g_core0Snap.marriageCodeA = ms.code_a;
                if (ms.vin[0] != '\0') {
                    memcpy(g_core0Snap.vin, ms.vin, 18U);
                    g_core0Snap.vin[17] = '\0';
                }
                saveS3MarriageNvsIfChanged(ms.married != 0U, ms.code_a, g_core0Snap.vin);
            }
            break;

        case ICM_MSG_HPD_STATUS:
            if (hdr.payload_len == sizeof(IcmHpdStatusPayload)) {
                IcmHpdStatusPayload hs{};
                memcpy(&hs, payload, sizeof(hs));
                g_core0Snap.hpdOk = (hs.link_ok != 0U);
            }
            break;

        case ICM_MSG_LOG_FLUSH:
            requestSdFlush();
            break;

        case ICM_MSG_MARRY_LOG:
            if (hdr.payload_len == sizeof(IcmMarryLogPayload)) {
                DiagLogRecord d{};
                d.kind  = DIAG_REC_MARRY;
                d.ts_ms = nowMs;
                memcpy(&d.u.marry, payload, sizeof(IcmMarryLogPayload));
                g_diagRing.push(d);
            }
            break;

        case ICM_MSG_OBUS_EVENT:
            if (hdr.payload_len == sizeof(IcmObusEventPayload)) {
                IcmObusEventPayload oe{};
                memcpy(&oe, payload, sizeof(oe));
                g_core0Snap.obusQueries++;
                if (oe.was_rejected != 0U) g_core0Snap.obusRejects++;
                g_core0Snap.obusLastReqId = oe.req_id;
                g_core0Snap.obusLastSid   = oe.sid;
                g_core0Snap.obusLastNrc   = oe.nrc_code;
                DiagLogRecord d{};
                d.kind   = DIAG_REC_OBUS;
                d.ts_ms  = nowMs;
                d.u.obus = oe;
                g_diagRing.push(d);
            }
            break;

        case ICM_MSG_DIAG_DTC:
            if (hdr.payload_len == sizeof(IcmDiagDtcPayload)) {
                IcmDiagDtcPayload d{};
                memcpy(&d, payload, sizeof(d));
                dtcStoreAdd(d);
                g_core0Snap.dtcCount = static_cast<uint8_t>(min<size_t>(255U, dtcStoreCount()));
            }
            break;

        case ICM_MSG_DIAG_DONE:
            if (hdr.payload_len == sizeof(IcmDiagDonePayload)) {
                IcmDiagDonePayload done{};
                memcpy(&done, payload, sizeof(done));
                if (done.bus_id == ICM_BUS_PBUS) {
                    g_waitDiagP               = false;
                    g_core0Snap.dtcEcusHeardP = done.ecus_heard;
                    if (done.op_result != 0U) g_core0Snap.dtcLastOpResult = done.op_result;
                } else if (done.bus_id == ICM_BUS_IBUS) {
                    g_waitDiagI               = false;
                    g_core0Snap.dtcEcusHeardI = done.ecus_heard;
                    if (done.op_result != 0U) g_core0Snap.dtcLastOpResult = done.op_result;
                }
                if (!g_waitDiagP && !g_waitDiagI) {
                    g_core0Snap.dtcScanRunning  = false;
                    g_core0Snap.dtcClearRunning = false;
                    if (done.cmd == ICM_DIAG_CLEAR_ALL && done.op_result == 0U) {
                        dtcStoreClearAll();
                        g_core0Snap.dtcCount = 0U;
                    } else if (done.cmd == ICM_DIAG_SCAN_ALL && dtcStoreCount() > 0U) {
                        // Automatically export timestamped CSV report whenever DTCs are found
                        requestDtcCsvExport();
                    }
                }
            }
            break;

        default:
            break;
    }

    if (!wasC1 && g_core0Snap.c1LinkOk) {
        g_sidRenderer.onPeerReconnect();
    }
    if ((!wasC2 && g_core0Snap.c2LinkOk) || (!wasC1 && g_core0Snap.c1LinkOk)) {
        writeSnapshot(g_core0Snap);
    }
}

void drainUiCommands() {
    UiOutboundCmd cmd{};
    while (g_uiCmdQueue && xQueueReceive(g_uiCmdQueue, &cmd, 0) == pdTRUE) {
        switch (cmd.type) {
            case UI_CMD_DASH_BTN:
                if (cmd.data.dashBtn.button_id == ICM_BTN_CLEAR) {
                    g_sidRenderer.onClearPressed(millis());
                }
                g_router.send(ICM_NODE_C6_IBUS_RTC, ICM_MSG_ICM2_BUTTON, ICM_FLAG_HIGH_PRIO,
                              &cmd.data.dashBtn, sizeof(cmd.data.dashBtn));
                break;

            case UI_CMD_CUSTOM_310:
                g_core0Snap.unitCfg      = cmd.data.custom310.unit_cfg;
                g_core0Snap.doorLockMask = cmd.data.custom310.door_lock_mask;
                g_router.send(ICM_NODE_C6_IBUS_RTC, ICM_MSG_ICM2_CUSTOM_310, ICM_FLAG_HIGH_PRIO,
                              &cmd.data.custom310, sizeof(cmd.data.custom310));
                break;

            case UI_CMD_RTC_SET: {
                const uint32_t nowMs = millis();
                g_router.send(ICM_NODE_C6_IBUS_RTC, ICM_MSG_RTC_SET, ICM_FLAG_HIGH_PRIO,
                              &cmd.data.rtcSet, sizeof(cmd.data.rtcSet));
                g_core0Snap.rtcYear  = cmd.data.rtcSet.year;
                g_core0Snap.rtcMonth = cmd.data.rtcSet.month;
                g_core0Snap.rtcDay   = cmd.data.rtcSet.day;
                g_core0Snap.rtcHour  = static_cast<int8_t>(cmd.data.rtcSet.hour);
                g_core0Snap.rtcMin   = static_cast<int8_t>(cmd.data.rtcSet.minute);
                g_core0Snap.rtcSec   = static_cast<int8_t>(cmd.data.rtcSet.second);
                g_core0Snap.rtcStat  = 2U;
                updateSdRtcStamp(g_core0Snap.rtcYear, g_core0Snap.rtcMonth, g_core0Snap.rtcDay,
                                 g_core0Snap.rtcHour, g_core0Snap.rtcMin, g_core0Snap.rtcSec);
                g_sidRenderer.forceImmediateRefresh(g_core0Snap, &g_router, nowMs);
                writeSnapshot(g_core0Snap);
                break;
            }

            case UI_CMD_HPD_BRT:
                if (g_core0Snap.c2LinkOk && g_core0Snap.c1LinkOk) {
                    g_router.send(ICM_NODE_C6_PBUS_HPD, ICM_MSG_HPD_ICON_BRT, ICM_FLAG_HIGH_PRIO,
                                  &cmd.data.hpdBrt, sizeof(cmd.data.hpdBrt));
                }
                break;

            case UI_CMD_LOG_FLUSH:
                requestSdFlush();
                break;

            case UI_CMD_SD_TOGGLE:
                toggleSdLogging();
                g_logStartUartDrops = g_router.uartDrops() + g_router.seqDrops();
                break;

            case UI_CMD_SD_SET_MODE:
                setSdLoggingMode(static_cast<SdLoggingMode>(cmd.data.u8Val));
                g_logStartUartDrops = g_router.uartDrops() + g_router.seqDrops();
                break;

            case UI_CMD_RESET_TRIP:
                g_core0Snap.tripMiles    = 0.0f;
                g_core0Snap.tripFuelGal  = 0.0f;
                g_core0Snap.avgMpg       = 0.0f;
                g_core0Snap.peakBoostPct = 0U;
                g_core0Snap.peakBoostPsi = 0.0f;
                g_boostPullActive        = false;
                g_boostLowSinceMs        = 0U;
                g_mpgWinMiles = 0.0f;
                g_mpgWinGal   = 0.0f;
                g_mpgWinMs    = 0U;
                g_sidRenderer.onTripReset(millis());
                break;

            case UI_CMD_RESET_PEAK_BOOST:
                g_core0Snap.peakBoostPct = 0U;
                g_core0Snap.peakBoostPsi = 0.0f;
                g_boostPullActive        = false;
                g_boostLowSinceMs        = 0U;
                break;

            case UI_CMD_SID_ACTION: {
                const SidUiActionPayload& sa = cmd.data.sidAct;
                if (sa.action == SID_ACT_NEXT_PAGE) {
                    g_sidRenderer.nextPage();
                } else if (sa.action == SID_ACT_PREV_PAGE) {
                    g_sidRenderer.prevPage();
                } else if (sa.action == SID_ACT_SET_PAGE) {
                    g_sidRenderer.setPage(sa.pageIdx);
                } else if (sa.action == SID_ACT_CLEAR) {
                    g_sidRenderer.onClearPressed(millis());
                } else if (sa.action == SID_ACT_SELECT) {
                    g_sidRenderer.onSelectPressed(millis());
                } else if (sa.action == SID_ACT_SPEED_WARN_DELTA) {
                    g_sidRenderer.adjustSpeedWarn(sa.deltaVal);
                } else if (sa.action == SID_ACT_SET_SPEED_WARN) {
                    g_sidRenderer.setSpeedWarn(sa.pageIdx);
                } else if (sa.action == SID_ACT_SYNC_PREFS) {
                    g_sidRenderer.syncUiPrefs(sa.audioSrc, sa.clock24h != 0U,
                                              sa.nightPanel != 0U, sa.manualBrt, sa.unitModeIdx);
                } else if (sa.action == SID_ACT_SET_OVERTEMP) {
                    g_sidRenderer.setOverTempAlert((sa.overTempFlags & 0x01U) != 0U,
                                                   (sa.overTempFlags & 0x02U) != 0U,
                                                   sa.coolantF, sa.iatF);
                }
                break;
            }

            case UI_CMD_SPECIAL_CFG:
                g_router.send(ICM_NODE_BROADCAST, ICM_MSG_SPECIAL_CFG, ICM_FLAG_HIGH_PRIO,
                              &cmd.data.specialCfg, sizeof(cmd.data.specialCfg));
                break;

            case UI_CMD_CRANK:
                if (g_core0Snap.c2LinkOk && g_core0Snap.c1LinkOk) {
                    g_router.send(ICM_NODE_C6_PBUS_HPD, ICM_MSG_CRANK_CMD, ICM_FLAG_HIGH_PRIO,
                                  &cmd.data.crankCmd, sizeof(cmd.data.crankCmd));
                }
                break;

            case UI_CMD_DIAG_CMD: {
                const uint32_t nowMs = millis();
                g_diagActiveCmd = cmd.data.diagCmd.cmd;
                g_diagStartMs   = nowMs;
                g_core0Snap.dtcLastOpResult = 0U;
                if (cmd.data.diagCmd.cmd == ICM_DIAG_SCAN_ALL) {
                    dtcStoreBeginScan();
                    g_core0Snap.dtcCount        = 0U;
                    g_core0Snap.dtcEcusHeardP   = 0U;
                    g_core0Snap.dtcEcusHeardI   = 0U;
                    g_core0Snap.dtcScanRunning  = true;
                    g_core0Snap.dtcClearRunning = false;
                } else if (cmd.data.diagCmd.cmd == ICM_DIAG_CLEAR_ALL) {
                    g_core0Snap.dtcClearRunning = true;
                    g_core0Snap.dtcScanRunning  = false;
                }
                g_waitDiagP = ((cmd.data.diagCmd.bus_mask & 0x01U) != 0U) && g_core0Snap.c1LinkOk;
                g_waitDiagI = ((cmd.data.diagCmd.bus_mask & 0x02U) != 0U) && g_core0Snap.c2LinkOk;
                if (g_waitDiagP) {
                    g_router.send(ICM_NODE_C6_PBUS_HPD, ICM_MSG_DIAG_CMD, ICM_FLAG_HIGH_PRIO,
                                  &cmd.data.diagCmd, sizeof(cmd.data.diagCmd));
                }
                if (g_waitDiagI) {
                    g_router.send(ICM_NODE_C6_IBUS_RTC, ICM_MSG_DIAG_CMD, ICM_FLAG_HIGH_PRIO,
                                  &cmd.data.diagCmd, sizeof(cmd.data.diagCmd));
                }
                if (!g_waitDiagP && !g_waitDiagI) {
                    g_core0Snap.dtcScanRunning  = false;
                    g_core0Snap.dtcClearRunning = false;
                    g_core0Snap.dtcLastOpResult = 2U;
                }
                break;
            }

            case UI_CMD_DTC_SAVE_CSV:
                requestDtcCsvExport();
                break;

            case UI_CMD_PASSTHROUGH_SET: {
                const UsbPassthroughMode pt = static_cast<UsbPassthroughMode>(cmd.data.u8Val);
                setUsbPassthroughMode(pt);
                if (pt != PT_OFF) {
                    // Flash-Safe Mode: stop SD logging, stop cranking, stop windows & pause SID-HPD stream
                    if (g_core0Snap.c2LinkOk) {
                        IcmWindowCtrlPayload stopWin{ ICM_WIN_DDM, ICM_WIN_STOP, 0U };
                        g_router.send(ICM_NODE_C6_IBUS_RTC, ICM_MSG_WINDOW_CTRL, ICM_FLAG_HIGH_PRIO,
                                      &stopWin, sizeof(stopWin));
                    }
                    if (g_core0Snap.c2LinkOk && g_core0Snap.c1LinkOk) {
                        IcmCrankCmdPayload stopCmd{ ICM_CRANK_STOP, 0U, 0U };
                        g_router.send(ICM_NODE_C6_PBUS_HPD, ICM_MSG_CRANK_CMD, ICM_FLAG_HIGH_PRIO,
                                      &stopCmd, sizeof(stopCmd));
                    }
                    setSdLoggingMode(LOG_OFF);
                    g_sidRenderer.setPaused(true);
                } else {
                    g_sidRenderer.setPaused(false);
                    g_sidRenderer.forceImmediateRefresh(g_core0Snap, &g_router, millis());
                }
                break;
            }

            case UI_CMD_BUS_MODE: {
                g_uiBusMode = cmd.data.busMode;
                if (getUsbPassthroughMode() != PT_OFF || g_waitDiagP || g_waitDiagI) {
                    g_uiBusMode.mode_flags &= static_cast<uint8_t>(~ICM_UIBUS_POLL_T8_CARD7);
                }
                g_uiBusMode.seq++;
                g_lastBusModeTxMs = millis();
                if (!isFlashSafeActive()) {
                    g_router.send(ICM_NODE_BROADCAST, ICM_MSG_UI_BUS_MODE, ICM_FLAG_HIGH_PRIO,
                                  &g_uiBusMode, sizeof(g_uiBusMode));
                }
                break;
            }

            case UI_CMD_WINDOW_CTRL:
                if (getUsbPassthroughMode() == PT_OFF || cmd.data.winCtrl.dir == ICM_WIN_STOP) {
                    g_router.send(ICM_NODE_C6_IBUS_RTC, ICM_MSG_WINDOW_CTRL, ICM_FLAG_HIGH_PRIO,
                                  &cmd.data.winCtrl, sizeof(cmd.data.winCtrl));
                }
                break;

            case UI_CMD_MARRIAGE_SYNC:
                if (!isFlashSafeActive()) {
                    g_router.send(ICM_NODE_BROADCAST, ICM_MSG_MARRIAGE_SYNC, ICM_FLAG_HIGH_PRIO,
                                  &cmd.data.marSync, sizeof(cmd.data.marSync));
                }
                break;
        }
    }
}

void taskUartRxTx(void* param) {
    (void)param;
    uint32_t lastHbMs       = 0;
    uint32_t lastSnapMs     = 0;
    uint32_t lastDiagMs     = 0;
    uint8_t  prevStreamMask = 0xFFU;

    while (true) {
        g_router.poll(onLocalPacket, nullptr);
        drainUiCommands();
        const uint32_t nowMs = millis();

        g_sidRenderer.tick(g_core0Snap, &g_router, nowMs);
        g_router.serviceTx();

        if ((g_waitDiagP || g_waitDiagI) && icm_elapsed_ms(nowMs, g_diagStartMs) >= 8000UL) {
            g_waitDiagP                 = false;
            g_waitDiagI                 = false;
            g_core0Snap.dtcScanRunning  = false;
            g_core0Snap.dtcClearRunning = false;
            g_core0Snap.dtcLastOpResult = 2U;
        }

        if (g_core0Snap.c2LinkOk && icm_elapsed_ms(nowMs, g_core0Snap.c2LastRxMs) > VehicleStateSnapshot::ICM_NODE_LINK_TIMEOUT_MS) {
            g_core0Snap.c2LinkOk = false;
            g_core0Snap.ibusOk   = false;
            icm2_notify_error(ERR_SRC_C6_LINK, 2U, "C6_2 I-BUS LINK LOST");
        }
        if (g_core0Snap.c1LinkOk && icm_elapsed_ms(nowMs, g_core0Snap.c1LastRxMs) > VehicleStateSnapshot::ICM_NODE_LINK_TIMEOUT_MS) {
            g_core0Snap.c1LinkOk    = false;
            g_core0Snap.pbusOk      = false;
            g_core0Snap.rpm         = 0U;
            g_core0Snap.boostPsi    = 0.0f;
            g_core0Snap.crankStatus = 0U;
            g_core0Snap.iatValid    = false;
            g_core0Snap.iatC        = -99;
            icm2_notify_error(ERR_SRC_C6_LINK, 1U, "C6_1 P-BUS LINK LOST");
        }

        // Boot-settle CRC gate: ignore cold-boot UART noise until 3000 ms elapsed AND >= 5 consecutive valid COBS packets
        const uint32_t rawS3Crc = g_router.crcErrors();
        const uint32_t rawC2Crc = g_c2BaselineSet ? g_core0Snap.c2CrcErrors : 0U;
        const uint32_t rawC1Crc = g_c1BaselineSet ? g_core0Snap.c1CrcErrors : 0U;
        const uint32_t simCrc   = getSimCrcErrors();
        if (!g_crcArmed) {
            g_crcBaseS3     = rawS3Crc;
            g_lastAckS3Crc  = rawS3Crc;
            if (g_c2BaselineSet) {
                g_crcBaseC2    = rawC2Crc;
                g_lastAckC2Crc = rawC2Crc;
            }
            if (g_c1BaselineSet) {
                g_crcBaseC1    = rawC1Crc;
                g_lastAckC1Crc = rawC1Crc;
            }
            g_core0Snap.bootCrcIgnored = g_crcBaseS3 + g_crcBaseC2 + g_crcBaseC1;
            if (nowMs >= 3000UL && g_c6Port.consecValidPackets() >= 5U) {
                g_crcArmed = true;
            }
        } else {
            if (rawS3Crc < g_lastAckS3Crc) g_lastAckS3Crc = rawS3Crc;
            if (rawC2Crc < g_lastAckC2Crc) g_lastAckC2Crc = rawC2Crc;
            if (rawC1Crc < g_lastAckC1Crc) g_lastAckC1Crc = rawC1Crc;
            const uint32_t dS3  = rawS3Crc - g_lastAckS3Crc;
            const uint32_t dC2  = rawC2Crc - g_lastAckC2Crc;
            const uint32_t dC1  = rawC1Crc - g_lastAckC1Crc;
            if (dS3 > 0U || dC2 > 0U || dC1 > 0U) {
                g_lastAckS3Crc = rawS3Crc;
                g_lastAckC2Crc = rawC2Crc;
                g_lastAckC1Crc = rawC1Crc;
                const uint32_t dTot = dS3 + dC2 + dC1;
                const uint32_t postTot = (rawS3Crc - g_crcBaseS3) +
                                         (rawC2Crc >= g_crcBaseC2 ? (rawC2Crc - g_crcBaseC2) : rawC2Crc) +
                                         (rawC1Crc >= g_crcBaseC1 ? (rawC1Crc - g_crcBaseC1) : rawC1Crc) +
                                         simCrc;
                uint16_t hopMask = 0U;
                if (dS3 > 0U) hopMask |= 0x01U;
                if (dC2 > 0U) hopMask |= 0x02U;
                if (dC1 > 0U) hopMask |= 0x04U;
                const char* hopStr = (hopMask == 0x01U) ? "S3"
                                   : (hopMask == 0x02U) ? "C6_2"
                                   : (hopMask == 0x04U) ? "C6_1"
                                                        : "MULTI";
                char msg[40];
                snprintf(msg, sizeof(msg), "%s +%lu (TOT:%lu)",
                         hopStr, static_cast<unsigned long>(dTot), static_cast<unsigned long>(postTot));
                icm2_notify_error(ERR_SRC_UART_CRC, hopMask, msg, false);
            }
        }
        if (simCrc > g_lastAckSimCrc) {
            const uint32_t dSim = simCrc - g_lastAckSimCrc;
            g_lastAckSimCrc = simCrc;
            const uint32_t postS3 = (rawS3Crc >= g_crcBaseS3) ? (rawS3Crc - g_crcBaseS3) : 0U;
            const uint32_t postC2 = (rawC2Crc >= g_crcBaseC2) ? (rawC2Crc - g_crcBaseC2) : 0U;
            const uint32_t postC1 = (rawC1Crc >= g_crcBaseC1) ? (rawC1Crc - g_crcBaseC1) : 0U;
            const uint32_t postTot = postS3 + postC2 + postC1 + simCrc;
            char msg[40];
            snprintf(msg, sizeof(msg), "SIM +%lu (TOT:%lu)",
                     static_cast<unsigned long>(dSim), static_cast<unsigned long>(postTot));
            icm2_notify_error(ERR_SRC_UART_CRC, 0x0010U, msg, true);
        }

        const SdLoggingMode lm = getSdLoggingMode();
        const bool sdOpen      = (lm != LOG_OFF) && !isSdSleepClosed();
        const bool wantPbus    = (sdOpen && (lm == LOG_PBUS || lm == LOG_BOTH)) || isUsbPbusStreamWanted();
        const bool wantIbus    = (sdOpen && (lm == LOG_IBUS || lm == LOG_BOTH)) || isUsbIbusStreamWanted();
        const bool flashSafe   = isFlashSafeActive();
        const uint8_t streamMask = static_cast<uint8_t>(
            (wantPbus ? ICM_HB_FLG_STREAM_PBUS : 0U) |
            (wantIbus ? ICM_HB_FLG_STREAM_IBUS : 0U) |
            (flashSafe ? ICM_HB_FLG_FLASH_SAFE : 0U));

        const bool anyPeerOnline = g_core0Snap.c2LinkOk || g_core0Snap.c1LinkOk;
        if ((anyPeerOnline && streamMask != prevStreamMask) || icm_elapsed_ms(nowMs, lastHbMs) >= 500UL) {
            prevStreamMask = streamMask;
            lastHbMs       = nowMs;
            IcmHeartbeatPayload hb{};
            hb.uptime_ms    = nowMs;
            hb.status_flags = (g_core0Snap.sdReady ? ICM_HB_FLG_BUS_OK : 0x00U) |
                              ICM_HB_FLG_PEER_OK |
                              streamMask;
            hb.uart_drops   = g_router.uartDrops() + g_router.seqDrops();
            hb.crc_errors   = static_cast<uint16_t>(g_router.crcErrors() > 0xFFFFU ? 0xFFFFU : g_router.crcErrors());
            g_router.send(ICM_NODE_BROADCAST, ICM_MSG_HEARTBEAT, ICM_FLAG_HIGH_PRIO, &hb, sizeof(hb));
        }

        if (anyPeerOnline && icm_elapsed_ms(nowMs, g_lastBusModeTxMs) >= 500UL) {
            g_lastBusModeTxMs = nowMs;
            IcmUiBusModePayload bm = g_uiBusMode;
            if (flashSafe || g_waitDiagP || g_waitDiagI) {
                bm.mode_flags &= static_cast<uint8_t>(~ICM_UIBUS_POLL_T8_CARD7);
            }
            g_router.send(ICM_NODE_BROADCAST, ICM_MSG_UI_BUS_MODE, ICM_FLAG_HIGH_PRIO, &bm, sizeof(bm));
        }

        if (!isFlashSafeActive() && !isUsbCanStreamActive() && icm_elapsed_ms(nowMs, lastDiagMs) >= 3000UL) {
            lastDiagMs = nowMs;
            Serial.printf("[LINK S3] BAUD=%lu RX_BYTES=%lu RX_VALID_PKTS=%lu CRC_ERR=%lu SEQ_DROP=%lu TX_Q_DROP=%lu | C6_2=%s C6_1=%s\n",
                          static_cast<unsigned long>(g_c6Port.baud()),
                          static_cast<unsigned long>(g_c6Port.rxBytes()),
                          static_cast<unsigned long>(g_c6Port.rxPackets()),
                          static_cast<unsigned long>(g_c6Port.crcErrors()),
                          static_cast<unsigned long>(g_c6Port.seqDrops()),
                          static_cast<unsigned long>(g_c6Port.uartDrops()),
                          g_core0Snap.c2LinkOk ? "ONLINE" : "OFFLINE",
                          g_core0Snap.c1LinkOk ? "ONLINE" : "OFFLINE");
        }

        if (icm_elapsed_ms(nowMs, lastSnapMs) >= 20UL) {
            lastSnapMs = nowMs;
            getSdLoggerStats(s_uartSdStatsTmp);
            g_core0Snap.uartDrops      = g_router.uartDrops() + g_router.seqDrops();
            const uint32_t postS3      = g_crcArmed && (g_router.crcErrors() >= g_crcBaseS3)
                                             ? (g_router.crcErrors() - g_crcBaseS3)
                                             : 0U;
            g_core0Snap.crcErrors      = postS3 + getSimCrcErrors();
            g_core0Snap.sdReady        = s_uartSdStatsTmp.sdReady;
            g_core0Snap.logEnabled     = s_uartSdStatsTmp.logEnabled;
            g_core0Snap.loggingMode    = s_uartSdStatsTmp.loggingMode;
            g_core0Snap.sdAlert        = s_uartSdStatsTmp.sdAlert;
            if (s_uartSdStatsTmp.loggingMode != LOG_OFF && g_core0Snap.sdAlert == SD_ALERT_NONE &&
                g_core0Snap.uartDrops > g_logStartUartDrops) {
                g_core0Snap.sdAlert = SD_ALERT_DROPS;
            }
            strncpy(g_core0Snap.sdActivePath, s_uartSdStatsTmp.sdActivePath, sizeof(g_core0Snap.sdActivePath) - 1U);
            g_core0Snap.sdActivePath[sizeof(g_core0Snap.sdActivePath) - 1U] = '\0';
            g_core0Snap.loggedIBus     = s_uartSdStatsTmp.loggedIBus;
            g_core0Snap.loggedPBus     = s_uartSdStatsTmp.loggedPBus;
            g_core0Snap.ibusBytes      = s_uartSdStatsTmp.ibusBytes;
            g_core0Snap.pbusBytes      = s_uartSdStatsTmp.pbusBytes;
            g_core0Snap.sdDrops        = s_uartSdStatsTmp.sdDrops;
            g_core0Snap.dtcSaveSeq     = s_uartSdStatsTmp.dtcSaveSeq;
            g_core0Snap.dtcLastSavedOk = s_uartSdStatsTmp.dtcLastSavedOk;
            strncpy(g_core0Snap.dtcLastFile, s_uartSdStatsTmp.dtcLastFile, sizeof(g_core0Snap.dtcLastFile) - 1U);
            g_core0Snap.dtcLastFile[sizeof(g_core0Snap.dtcLastFile) - 1U] = '\0';

            g_core0Snap.ptMode = getUsbPassthroughMode();
            getUsbPassthroughStats(g_core0Snap.ptChannelOpen, g_core0Snap.ptTxFrames, g_core0Snap.ptRxFrames);
            writeSnapshot(g_core0Snap);
        }

        vTaskDelay(pdMS_TO_TICKS(1));
    }
}

} // namespace

void setup() {
    // Keep S3 -> C6_2 UART1 TX recessive at t=0ms and configure large RX/TX ring buffers
    digitalWrite(PIN_S3_UART_TX, HIGH);
    pinMode(PIN_S3_UART_TX, OUTPUT);
    pinMode(PIN_S3_UART_RX, INPUT_PULLUP);
    Serial1.setRxBufferSize(8192);
    Serial1.setTxBufferSize(4096);

    Serial.begin(115200);
#if ARDUINO_USB_CDC_ON_BOOT
    Serial.setTxTimeoutMs(0);
#endif
    if (consumeTech2BootFlag()) {
        g_inTech2Mode = true;
        initSharedState();
        pinMode(PIN_LCD_CS, OUTPUT);
        digitalWrite(PIN_LCD_CS, HIGH);
        pinMode(PIN_SD_CS, OUTPUT);
        digitalWrite(PIN_SD_CS, HIGH);
#if (PIN_TOUCH_CS >= 0)
        pinMode(PIN_TOUCH_CS, OUTPUT);
        digitalWrite(PIN_TOUCH_CS, HIGH);
#endif
        SPI.begin(PIN_SPI_SCK, PIN_SPI_MISO, PIN_SPI_MOSI, PIN_SD_CS);
        g_displayHw.init();
        g_c6Port.begin(&Serial1, PIN_S3_UART_RX, PIN_S3_UART_TX, UART_BRIDGE_BAUD, 8192, 4096);
        g_router.init(ICM_NODE_S3_MASTER, &g_c6Port, nullptr);
        tech2ModeSetup(&g_c6Port, &g_router);
        return;
    }

    auto bootLog = [](const char* msg) {
        if (!isFlashSafeActive()) {
            Serial.println(msg);
        }
    };

    bootLog("[BOOT] 1/8 Shared state & spi2Mutex");
    initSharedState();
    initErrorSystem();
    initDtcStore();

    // Deselect both SPI2 devices before initializing shared SPI2 bus
    bootLog("[BOOT] 2/8 SPI2 bus init (LCD+SD CS HIGH)");
    pinMode(PIN_LCD_CS, OUTPUT);
    digitalWrite(PIN_LCD_CS, HIGH);
    pinMode(PIN_SD_CS, OUTPUT);
    digitalWrite(PIN_SD_CS, HIGH);
#if (PIN_TOUCH_CS >= 0)
    pinMode(PIN_TOUCH_CS, OUTPUT);
    digitalWrite(PIN_TOUCH_CS, HIGH);
#endif
    SPI.begin(PIN_SPI_SCK, PIN_SPI_MISO, PIN_SPI_MOSI, PIN_SD_CS);

    bootLog("[BOOT] 3/8 PSRAM SPSC rings");
    initPsramRings();

    bootLog("[BOOT] 4/8 SD logger init");
    initSdLogger();
    g_sidRenderer.init();

    bootLog("[BOOT] 5/8 ST7796 IPS + FT5x06 touch init");
    g_displayHw.init();

    bootLog("[BOOT] 6/8 Touch nav & VLW UI/NVS init");
    initTouchNav();
    initIcm2Ui();
    initUsbSlcanCli(&g_router);

    // Start COBS UART1 link to Node 2 AFTER LCD reset delay so RX ring never overflows during boot
    if (!isFlashSafeActive()) {
        Serial.printf("[BOOT] 7/8 COBS UART1 bridge (%lu)\n", static_cast<unsigned long>(UART_BRIDGE_BAUD));
    }
    g_c6Port.begin(&Serial1, PIN_S3_UART_RX, PIN_S3_UART_TX, UART_BRIDGE_BAUD, 8192, 4096);
    g_router.init(ICM_NODE_S3_MASTER, &g_c6Port, nullptr);

    loadS3MarriageNvs(g_core0Snap);
    writeSnapshot(g_core0Snap);

    // Core 0 (PRO_CPU): Real-time UART, USB SLCan/CLI, and SD Logger (sizes in bytes)
    bootLog("[BOOT] 8/8 Starting FreeRTOS tasks");
    xTaskCreatePinnedToCore(taskUartRxTx,    "Task_UartRxTx",    10240, nullptr, 22, &g_taskHandleUart,  0);
    xTaskCreatePinnedToCore(taskUsbSlcanCli, "Task_UsbSlcanCli",  8192, nullptr, 14, &g_taskHandleUsb,   0);
    xTaskCreatePinnedToCore(taskSdLogger,    "Task_SdLogger",    10240, nullptr,  8, &g_taskHandleSd,    0);

    // Core 1 (APP_CPU): Capacitive Touch + Buttons + Saab ICM2 UI Renderer (sizes in bytes)
    xTaskCreatePinnedToCore(taskInputTouch,  "Task_InputTouch",   8192, nullptr, 16, &g_taskHandleTouch, 1);
    xTaskCreatePinnedToCore(taskUiRender,    "Task_UiRender",    16384, nullptr, 12, &g_taskHandleUi,    1);

    bootLog("[S3] Master ICM2 3-MCU Ready (Type '?' or 'selftest')");
}

void loop() {
    if (g_inTech2Mode) {
        tech2ModeLoop();
        return;
    }
    vTaskDelay(pdMS_TO_TICKS(1000));
}
