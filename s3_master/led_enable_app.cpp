// =============================================================================
// led_enable_app.cpp - Standalone Soft-Reboot LED Bulb-Check Configurator
// -----------------------------------------------------------------------------
// Clean-room GMLAN SW-CAN I-Bus (33.333 kbps via C6_2 under Flash-Safe isolation)
// client implementing openUEC (0x24F -> 0x64F, DIDs 0x90 / 0x40 / 0x4D) and
// openREC (0x249 -> 0x649, DID 0x45) filament pulse-check configuration with
// automatic per-VIN factory JSON backup on MicroSD (/LED_ENABLE/).
// =============================================================================
#include <Arduino.h>
#include <SD.h>
#include <esp_attr.h>
#include <ArduinoJson.h>
#include <ctype.h>
#include <stdarg.h>
#include <time.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/task.h>

#include "../user_config.h"
#include "../shared_protocol.h"
#include "../common/icm_link.h"
#include "shared_state.h"
#include "boot_handoff.h"
#include "games/game_boot.h"
#include "icm2_coexist.h"
#include "icm2_ui.h"
#include "display_hw.h"
#include "ui_theme.h"
#include "led_enable_app.h"

namespace {

// ---- openUEC (0x24F) & openREC (0x249) GMLAN DID constants ------------------------------------
constexpr uint16_t kUecReq     = 0x24FU;
constexpr uint16_t kUecResp    = 0x64FU;
constexpr uint16_t kRecReq     = 0x249U;
constexpr uint16_t kRecResp    = 0x649U;
constexpr uint16_t kFuncReq    = 0x101U;   // GMLAN functional (AllNodes) request ID
constexpr uint8_t  kDidVin     = 0x90U;
constexpr uint8_t  kDidUecPwm  = 0x40U;
constexpr uint8_t  kDidUecBulb = 0x4DU;
constexpr uint8_t  kDidRecBulb = 0x45U;
constexpr float    kUecMsPerCount = 14.5f;   // 14 channels on the UEC
constexpr float    kRecMsPerCount = 19.0f;   // 19 channels on the REC

// ---- GMLAN ISO-TP P2 / P2* client timing -----------------------------------------------------
constexpr uint32_t kP2Ms         = 200UL;
constexpr uint32_t kP2StarMs     = 5100UL;
constexpr uint8_t  kMaxPending   = 20U;
constexpr uint8_t  kBusyRetries  = 3U;
constexpr uint32_t kBusyDelayMs  = 100UL;
constexpr uint8_t  kMaxFcWaits   = 10U;

constexpr uint32_t kTicketBase   = 0xD3000000UL;
constexpr uint32_t kTicketMask   = 0xFF000000UL;
constexpr size_t   kMaxDid       = 16U;

const char* const kLedDir     = "/LED_ENABLE";
const char* const kLedLogPath = "/LOGS/led_enable_log.txt";

// =============================================================================
// Core 0: UART owner
// =============================================================================
struct LedCanFrame {
    uint16_t id;
    uint8_t  dlc;
    uint8_t  d[8];
};
struct LedTxAck {
    uint32_t ticket;
    uint8_t  ok;
};

IcmRouter*            s_router      = nullptr;
QueueHandle_t         s_rxQ         = nullptr;   // LedCanFrame (0x64F / 0x649 only)
QueueHandle_t         s_txQ         = nullptr;   // IcmCanFramePayload
QueueHandle_t         s_ackQ        = nullptr;   // LedTxAck
volatile uint32_t     s_c2LastMs    = 0;
volatile uint32_t     s_c1LastMs    = 0;
volatile bool         s_c2Seen      = false;
volatile bool         s_c1Seen      = false;
volatile bool         s_releaseSafe = false;
volatile bool         s_uartQuiesce = false;
volatile uint32_t     s_lastExtIbusRxMs = 0;
uint32_t              s_txSeq       = 0;
EXT_RAM_BSS_ATTR IcmCanLogBatchPayload s_batch;
VehicleStateSnapshot  s_snap{};

void ledOnCanRecord(uint8_t bus, uint16_t id, uint8_t dlc, uint8_t flags, const uint8_t* data) {
    if (bus != ICM_BUS_IBUS) return;
    if ((flags & (ICM_CAN_FLAG_SELF_TX | ICM_CAN_FLAG_SYNTH_TEST | ICM_CAN_FLAG_SLCAN_INJ)) != 0U) return;
    const uint32_t now = millis();
    s_lastExtIbusRxMs = (now != 0U) ? now : 1U;
    if (id == 0x247U || id == 0x101U) {
        icm2CoexistTeeToolIbusTx(id, dlc, data);
    }
    if (id != kUecResp && id != kRecResp) return;
    if (!s_rxQ) return;
    LedCanFrame f{};
    f.id  = id;
    f.dlc = (dlc > 8U) ? 8U : dlc;
    memcpy(f.d, data, 8U);
    if (xQueueSend(s_rxQ, &f, 0) != pdTRUE) {
        LedCanFrame drop{};
        (void)xQueueReceive(s_rxQ, &drop, 0);
        (void)xQueueSend(s_rxQ, &f, 0);
    }
}

void ledOnPacket(const IcmPacketHeader& hdr, const uint8_t* payload, void* ctx) {
    (void)ctx;
    const uint32_t now = millis();
    const bool relayed = (ICM_GET_FLAGS(hdr.ver_flags) & ICM_FLAG_RELAYED) != 0U;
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
            }
            break;
        case ICM_MSG_CAN_TX_ACK:
            if (hdr.payload_len == sizeof(IcmCanTxAckPayload) && s_ackQ) {
                IcmCanTxAckPayload ack{};
                memcpy(&ack, payload, sizeof(ack));
                if ((ack.ticket & kTicketMask) == kTicketBase) {
                    LedTxAck item{ ack.ticket, ack.tx_ok };
                    (void)xQueueSend(s_ackQ, &item, 0);
                }
            }
            break;
        case ICM_MSG_CAN_LOG_BATCH:
            if (hdr.payload_len >= 6U) {
                memcpy(&s_batch, payload, hdr.payload_len > sizeof(s_batch) ? sizeof(s_batch) : hdr.payload_len);
                const uint8_t cnt = (s_batch.count > ICM_CAN_BATCH_MAX_RECORDS) ? ICM_CAN_BATCH_MAX_RECORDS : s_batch.count;
                for (uint8_t i = 0; i < cnt; i++) {
                    const uint16_t meta = s_batch.records[i].id_dlc_flags;
                    uint8_t dlc = ICM_UNPACK_CAN_DLC(meta);
                    if (dlc > 8U) dlc = 8U;
                    ledOnCanRecord(s_batch.bus_id, ICM_UNPACK_CAN_ID(meta), dlc,
                                   ICM_UNPACK_SELF_TX(meta) ? ICM_CAN_FLAG_SELF_TX : ICM_CAN_FLAG_NONE,
                                   s_batch.records[i].data);
                }
            }
            break;
        case ICM_MSG_CAN_FRAME:
            if (hdr.payload_len == sizeof(IcmCanFramePayload)) {
                IcmCanFramePayload f{};
                memcpy(&f, payload, sizeof(f));
                ledOnCanRecord(f.bus_id, f.can_id, f.dlc, f.frame_flags, f.data);
            }
            break;
        case ICM_MSG_POWER_STATE:
            if (hdr.payload_len == sizeof(IcmPowerStatePayload)) {
                IcmPowerStatePayload ps{};
                memcpy(&ps, payload, sizeof(ps));
                s_snap.powerMode  = ps.power_mode;
                s_snap.powerFlags = ps.flags;
                s_snap.ign060Word = static_cast<uint16_t>((static_cast<uint16_t>(ps.key_060[0]) << 8) | ps.key_060[1]);
            }
            break;
        case ICM_MSG_TELEM_PBUS:
            if (hdr.payload_len >= 19U) {
                IcmTelemPbusPayload tp{};
                memcpy(&tp, payload, min<size_t>(hdr.payload_len, sizeof(tp)));
                s_snap.pbusOk = (tp.pbus_ok != 0U);
                if (tp.pbus_ok != 0U) {
                    s_snap.rpm         = tp.rpm;
                    s_snap.speedKph10  = tp.speed_kph10;
                    s_snap.speedMph    = static_cast<float>(tp.speed_kph10) * 0.0621371f;
                    s_snap.lastTelemMs = (now == 0U) ? 1U : now;
                }
            }
            break;
        case ICM_MSG_TELEM_FULL:
            if (hdr.payload_len >= 44U) {
                IcmTelemFullPayload tf{};
                memcpy(&tf, payload, min<size_t>(hdr.payload_len, sizeof(tf)));
                s_snap.pbusOk     = (tf.pbus_ok != 0U);
                s_snap.ibusOk     = (tf.ibus_ok != 0U);
                s_snap.ign060Word = tf.ign_060_word;
                s_snap.batteryMv  = tf.battery_mv;
                if (tf.pbus_ok != 0U || tf.ibus_ok != 0U) {
                    s_snap.rpm         = tf.rpm;
                    s_snap.speedKph10  = tf.speed_kph10;
                    s_snap.speedMph    = static_cast<float>(tf.speed_kph10) * 0.0621371f;
                    s_snap.lastTelemMs = (now == 0U) ? 1U : now;
                }
            }
            break;
        default:
            break;
    }
}

void ledUartTask(void* arg) {
    (void)arg;
    uint32_t lastHbMs   = 0;
    uint32_t lastSnapMs = 0;
    uint8_t  prevMask   = 0xFFU;
    for (;;) {
        if (s_uartQuiesce) {
            vTaskDelay(pdMS_TO_TICKS(10));
            continue;
        }
        s_router->poll(ledOnPacket, nullptr);
        // Ticketed I-Bus TX (UI task -> C6_2)
        IcmCanFramePayload f{};
        for (uint8_t n = 0U; n < 8U && s_txQ; ++n) {
            if (xQueuePeek(s_txQ, &f, 0) != pdTRUE) break;
            if (!s_router->send(ICM_NODE_C6_IBUS_RTC, ICM_MSG_CAN_FRAME, ICM_FLAG_HIGH_PRIO, &f, sizeof(f))) break;
            (void)xQueueReceive(s_txQ, &f, 0);
        }
        if (!s_releaseSafe) {
            icm2CoexistTick(false, true);   // diagnostic-safe isolation (no periodic VNMF)
        }
        s_router->serviceTx();

        const uint32_t now   = millis();
        const bool flashSafe = !s_releaseSafe;
        const uint8_t mask   = flashSafe ? static_cast<uint8_t>(ICM_HB_FLG_FLASH_SAFE) : 0U;
        if (mask != prevMask || (now - lastHbMs) >= 250UL) {
            prevMask = mask;
            lastHbMs = now;
            IcmHeartbeatPayload hb{};
            hb.uptime_ms    = now;
            hb.status_flags = static_cast<uint8_t>((sa::sdReady() ? static_cast<uint8_t>(ICM_HB_FLG_BUS_OK) : 0U) |
                                                   static_cast<uint8_t>(ICM_HB_FLG_PEER_OK) | mask);
            hb.uart_drops   = s_router->uartDrops() + s_router->seqDrops();
            hb.crc_errors   = static_cast<uint16_t>(s_router->crcErrors() > 0xFFFFU ? 0xFFFFU : s_router->crcErrors());
            s_router->send(ICM_NODE_BROADCAST, ICM_MSG_HEARTBEAT, ICM_FLAG_HIGH_PRIO, &hb, sizeof(hb));
        }
        if ((now - lastSnapMs) >= 50UL) {
            lastSnapMs = now;
            s_snap.c2LinkOk   = s_c2Seen && (now - s_c2LastMs) <= VehicleStateSnapshot::ICM_NODE_LINK_TIMEOUT_MS;
            s_snap.c1LinkOk   = s_c1Seen && (now - s_c1LastMs) <= VehicleStateSnapshot::ICM_NODE_LINK_TIMEOUT_MS;
            s_snap.c2LastRxMs = s_c2LastMs;
            s_snap.c1LastRxMs = s_c1LastMs;
            s_snap.sdReady    = sa::sdReady();
            writeSnapshot(s_snap);
            icmS3LinkService(now, s_snap.c1LinkOk, s_snap.c2LinkOk);
        }
        vTaskDelay(pdMS_TO_TICKS(1));
    }
}

// =============================================================================
// GMLAN ISO-TP / USDT service client
// =============================================================================
bool ledSendFrame(uint16_t id, const uint8_t* data, uint8_t len, uint8_t flags, uint32_t ackMs) {
    if (!s_txQ || !s_ackQ) return false;
    xQueueReset(s_ackQ);
    const uint32_t ticket = kTicketBase | ((++s_txSeq) & 0x00FFFFFFUL);
    IcmCanFramePayload f{};
    f.bus_id      = ICM_BUS_IBUS;
    f.frame_flags = static_cast<uint8_t>(flags | ICM_CAN_FLAG_SLCAN_INJ | ICM_CAN_FLAG_TX_ACK_REQ);
    f.can_id      = static_cast<uint16_t>(id & 0x7FFU);
    f.ts_ms       = ticket;
    f.dlc         = 8U;                                   // GMLAN USDT: always 8, 0x00 padded
    memset(f.data, 0x00, sizeof(f.data));
    if (data && len > 0U) memcpy(f.data, data, (len > 8U) ? 8U : len);
    if (id == 0x101U || id == 0x247U) {
        icm2CoexistTeeToolIbusTx(id, 8U, f.data);
    }
    if (xQueueSend(s_txQ, &f, pdMS_TO_TICKS(50)) != pdTRUE) return false;
    const uint32_t t0 = millis();
    LedTxAck ack{};
    while ((millis() - t0) < ackMs) {
        if (xQueueReceive(s_ackQ, &ack, pdMS_TO_TICKS(10)) == pdTRUE && ack.ticket == ticket) {
            return ack.ok != 0U;
        }
    }
    return false;
}

bool ledWaitFrame(uint16_t respId, LedCanFrame& out, uint32_t deadlineMs) {
    for (;;) {
        const int32_t left = static_cast<int32_t>(deadlineMs - millis());
        if (left <= 0) return false;
        if (xQueueReceive(s_rxQ, &out, pdMS_TO_TICKS(static_cast<uint32_t>(left))) != pdTRUE) return false;
        if (out.id == respId) return true;
    }
}

uint32_t ledStMinMs(uint8_t b) {
    if (b <= 0x7FU) return b;
    if (b >= 0xF1U && b <= 0xF9U) return 1U;   // 100..900 us -> 1 ms tick
    return 127U;
}

void ledSetErr(char* err, size_t cap, const char* fmt, ...) {
    if (!err || cap == 0U) return;
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(err, cap, fmt, ap);
    va_end(ap);
}

// Multi-frame ISO-TP request. Returns 1 = sent, 0 = failed, -1 = node answered the
// first frame with a negative response (nrc set) instead of flow control.
int ledSendMulti(uint16_t reqId, uint16_t respId, const uint8_t* req, uint8_t reqLen, uint8_t& nrc,
                 char* err, size_t errCap) {
    uint8_t ff[8] = { static_cast<uint8_t>(0x10U), reqLen, req[0], req[1], req[2], req[3], req[4], req[5] };
    if (!ledSendFrame(reqId, ff, 8U, 0U, 180UL)) { ledSetErr(err, errCap, "TX FF FAIL"); return 0; }
    uint8_t off = 6U;
    uint8_t seq = 0x21U;
    while (off < reqLen) {
        LedCanFrame fc{};
        uint8_t waits = 0U;
        for (;;) {
            if (!ledWaitFrame(respId, fc, millis() + kP2Ms)) { ledSetErr(err, errCap, "NO FLOW CONTROL"); return 0; }
            if ((fc.d[0] >> 4) != 3U) {
                if ((fc.d[0] >> 4) == 0U && fc.d[1] == 0x7FU && fc.d[2] == req[0]) {
                    nrc = fc.d[3];
                    ledSetErr(err, errCap, "NRC $%02X", static_cast<unsigned>(nrc));
                    return -1;
                }
                continue;   // unrelated frame
            }
            if (fc.d[0] == 0x30U) break;
            if (fc.d[0] == 0x31U && waits++ < kMaxFcWaits) continue;
            ledSetErr(err, errCap, "FC %02X ABORT", static_cast<unsigned>(fc.d[0]));
            return 0;
        }
        const uint8_t  bs    = fc.d[1];
        const uint32_t stmin = ledStMinMs(fc.d[2]);
        for (uint8_t n = 0U; off < reqLen && (bs == 0U || n < bs); n++) {
            if (n > 0U && stmin > 0U) vTaskDelay(pdMS_TO_TICKS(stmin));
            uint8_t cf[8] = { seq, 0, 0, 0, 0, 0, 0, 0 };
            const uint8_t chunk = static_cast<uint8_t>(((reqLen - off) > 7U) ? 7U : (reqLen - off));
            memcpy(&cf[1], &req[off], chunk);
            if (!ledSendFrame(reqId, cf, 8U, 0U, 180UL)) { ledSetErr(err, errCap, "TX CF FAIL"); return 0; }
            off = static_cast<uint8_t>(off + chunk);
            seq = static_cast<uint8_t>(0x20U | ((seq + 1U) & 0x0FU));
        }
    }
    return 1;
}

// One GMLAN service request -> final positive response (SID+0x40 ...) in resp.
bool gmTransact(uint16_t reqId, uint16_t respId, const uint8_t* req, uint8_t reqLen,
                uint8_t* resp, uint16_t respCap, uint16_t& respLen, uint8_t& nrc,
                char* err, size_t errCap) {
    const uint8_t sid = req[0];
    nrc     = 0U;
    respLen = 0U;
    for (uint8_t attempt = 0U; attempt <= kBusyRetries; attempt++) {
        xQueueReset(s_rxQ);
        if (reqLen <= 7U) {
            uint8_t sf[8] = { reqLen, 0, 0, 0, 0, 0, 0, 0 };
            memcpy(&sf[1], req, reqLen);
            if (!ledSendFrame(reqId, sf, 8U, 0U, 180UL)) { ledSetErr(err, errCap, "TX FAIL (C6_2)"); return false; }
        } else {
            const int r = ledSendMulti(reqId, respId, req, reqLen, nrc, err, errCap);
            if (r == 0) return false;
            if (r < 0) {
                if (nrc == 0x21U && attempt < kBusyRetries) { vTaskDelay(pdMS_TO_TICKS(kBusyDelayMs)); continue; }
                return false;
            }
        }
        uint32_t deadline = millis() + kP2Ms;
        uint8_t  pending  = 0U;
        bool     busy     = false;
        for (;;) {
            LedCanFrame f{};
            if (!ledWaitFrame(respId, f, deadline)) { ledSetErr(err, errCap, "NO RESPONSE"); return false; }
            const uint8_t pci = static_cast<uint8_t>(f.d[0] >> 4);
            if (pci == 0U) {
                const uint8_t len = static_cast<uint8_t>(f.d[0] & 0x0FU);
                if (len == 0U || len > 7U) continue;
                const uint8_t* p = &f.d[1];
                if (p[0] == 0x7FU) {
                    if (len < 3U || p[1] != sid) continue;
                    const uint8_t code = p[2];
                    if (code == 0x78U) {
                        if (++pending > kMaxPending) { ledSetErr(err, errCap, "NO FINAL RESPONSE ($78 x%u)", pending); return false; }
                        deadline = millis() + kP2StarMs;
                        continue;
                    }
                    if (code == 0x21U && attempt < kBusyRetries) { busy = true; break; }
                    nrc = code;
                    ledSetErr(err, errCap, "NRC $%02X", static_cast<unsigned>(code));
                    return false;
                }
                if (p[0] != static_cast<uint8_t>(sid + 0x40U)) continue;
                respLen = (len > respCap) ? respCap : len;
                memcpy(resp, p, respLen);
                return true;
            }
            if (pci == 1U) {
                const uint16_t total = static_cast<uint16_t>(((f.d[0] & 0x0FU) << 8) | f.d[1]);
                if (total < 2U || f.d[2] != static_cast<uint8_t>(sid + 0x40U)) continue;
                uint16_t got = 0U;
                for (uint8_t i = 2U; i < 8U && got < total; i++) {
                    if (got < respCap) resp[got] = f.d[i];
                    got++;
                }
                const uint8_t fcFrame[3] = { 0x30U, 0x00U, 0x00U };
                if (!ledSendFrame(reqId, fcFrame, 3U, 0U, 180UL)) { ledSetErr(err, errCap, "TX FC FAIL"); return false; }
                uint8_t seq = 0x21U;
                while (got < total) {
                    LedCanFrame cf{};
                    if (!ledWaitFrame(respId, cf, millis() + kP2Ms)) { ledSetErr(err, errCap, "CF TIMEOUT"); return false; }
                    if (cf.d[0] != seq) {
                        if ((cf.d[0] >> 4) == 0U && cf.d[1] == 0x7FU && cf.d[2] == sid) {
                            nrc = cf.d[3];
                            ledSetErr(err, errCap, "NRC $%02X", static_cast<unsigned>(nrc));
                        } else {
                            ledSetErr(err, errCap, "CF SEQ %02X", static_cast<unsigned>(cf.d[0]));
                        }
                        return false;
                    }
                    for (uint8_t i = 1U; i < 8U && got < total; i++) {
                        if (got < respCap) resp[got] = cf.d[i];
                        got++;
                    }
                    seq = static_cast<uint8_t>(0x20U | ((seq + 1U) & 0x0FU));
                }
                respLen = (total > respCap) ? respCap : total;
                return true;
            }
            // stray flow-control / consecutive frames are ignored
        }
        if (busy) {
            vTaskDelay(pdMS_TO_TICKS(kBusyDelayMs));
            continue;
        }
    }
    ledSetErr(err, errCap, "BUSY ($21)");
    return false;
}

// $1A ReadDataByIdentifier
bool gmReadDid(uint16_t reqId, uint16_t respId, uint8_t did, uint8_t* out, uint8_t outCap, uint8_t& outLen,
               char* err, size_t errCap) {
    const uint8_t req[2] = { 0x1AU, did };
    uint8_t  resp[64];
    uint16_t rl  = 0U;
    uint8_t  nrc = 0U;
    outLen = 0U;
    if (!gmTransact(reqId, respId, req, 2U, resp, sizeof(resp), rl, nrc, err, errCap)) return false;
    if (rl < 2U || resp[1] != did) { ledSetErr(err, errCap, "BAD $5A REPLY"); return false; }
    const uint16_t n = static_cast<uint16_t>(rl - 2U);
    outLen = static_cast<uint8_t>((n > outCap) ? outCap : n);
    memcpy(out, &resp[2], outLen);
    return true;
}

// $3B WriteDataByIdentifier
bool gmWriteDid(uint16_t reqId, uint16_t respId, uint8_t did, const uint8_t* data, uint8_t len,
                char* err, size_t errCap) {
    uint8_t req[2 + kMaxDid];
    req[0] = 0x3BU;
    req[1] = did;
    memcpy(&req[2], data, len);
    uint8_t  resp[16];
    uint16_t rl  = 0U;
    uint8_t  nrc = 0U;
    if (!gmTransact(reqId, respId, req, static_cast<uint8_t>(2U + len), resp, sizeof(resp), rl, nrc, err, errCap)) {
        return false;
    }
    if (rl >= 2U && resp[1] != did) { ledSetErr(err, errCap, "BAD $7B REPLY"); return false; }
    return true;
}

// TesterPresentNoResponseAllowed: functional 0x101 [FE 01 3E] + TH8056 HVWU (skip if awake)
void gmTesterPresentNoResponse() {
    const bool busQuiet = (s_lastExtIbusRxMs == 0U) || ((millis() - s_lastExtIbusRxMs) > 500UL);
    const uint8_t tp[3] = { 0xFEU, 0x01U, 0x3EU };
    (void)ledSendFrame(kFuncReq, tp, 3U,
                       static_cast<uint8_t>(ICM_CAN_FLAG_HV_WAKE | ICM_CAN_FLAG_HV_SKIP_IF_AWAKE), 320UL);
    if (busQuiet) vTaskDelay(pdMS_TO_TICKS(150));   // let freshly woken SW-CAN nodes boot
}

// =============================================================================
// LED Enable DID buffer model
// =============================================================================
struct DidBuf {
    uint8_t read[kMaxDid];
    uint8_t pend[kMaxDid];
    uint8_t len;
    bool    valid;
};

EXT_RAM_BSS_ATTR DidBuf s_uec4d;
EXT_RAM_BSS_ATTR DidBuf s_uec40;
EXT_RAM_BSS_ATTR DidBuf s_rec45;
char     s_vin[18]       = "";
bool     s_loaded        = false;
uint8_t  s_uecState      = 0U;   // 0 = --, 1 = OK, 2 = ERR
uint8_t  s_recState      = 0U;
bool     s_factorySaved  = false;
char     s_status[96]    = "Turn ignition ON, then tap READ CAR LIGHTING CONFIG";
uint32_t s_statusCol     = 0U;
bool     s_dirty         = true;

EXT_RAM_BSS_ATTR UiThemePalette s_pal;
lgfx::LGFX_Sprite*    s_spr = nullptr;

DidBuf* didByIdx(int8_t i) {
    if (i == 0) return &s_uec4d;
    if (i == 1) return &s_uec40;
    if (i == 2) return &s_rec45;
    return nullptr;
}

bool didChanged(const DidBuf& b) {
    return b.valid && memcmp(b.read, b.pend, b.len) != 0;
}
bool anyPending() {
    return didChanged(s_uec4d) || didChanged(s_uec40) || didChanged(s_rec45);
}

// openREC DID 0x45 Byte 0 sweep interval guard: REC interval 0 halts the whole REC bulb check (and trailer detection)
bool recStopsSweep(const DidBuf& r) {
    return r.len == 6U && r.pend[0] == 0U;
}
// openREC DID 0x45 Byte 2 trailer turn-lamp sense note: trailer detection on (b2 0x04) but turn (0x08) and trailer
// brake / fog / reverse checks (0x80 / 0x20 / 0x10) all off -> trailer never detected.
bool recTrailerUndetectable(const DidBuf& r) {
    return r.len == 6U && (r.pend[2] & 0x04U) != 0U && (r.pend[2] & 0xB8U) == 0U;
}

void hexStr(const uint8_t* b, uint8_t len, char* out, size_t cap, bool spaced = true) {
    size_t o = 0U;
    out[0] = '\0';
    for (uint8_t i = 0U; i < len && (o + 4U) < cap; i++) {
        o += static_cast<size_t>(snprintf(out + o, cap - o, (spaced && i) ? " %02X" : "%02X", b[i]));
    }
}

uint8_t parseHex(const char* s, uint8_t* out, uint8_t cap) {
    uint8_t n = 0U;
    int hi = -1;
    for (; s && *s && n < cap; ++s) {
        int v = -1;
        if (*s >= '0' && *s <= '9') v = *s - '0';
        else if (*s >= 'a' && *s <= 'f') v = *s - 'a' + 10;
        else if (*s >= 'A' && *s <= 'F') v = *s - 'A' + 10;
        else continue;
        if (hi < 0) { hi = v; } else { out[n++] = static_cast<uint8_t>((hi << 4) | v); hi = -1; }
    }
    return n;
}

void nowStamp(char* out, size_t cap) {
    const time_t t = time(nullptr);
    struct tm tmv{};
    localtime_r(&t, &tmv);
    strftime(out, cap, "%Y-%m-%d %H:%M:%S", &tmv);
}

bool vinValid() {
    if (strlen(s_vin) != 17U) return false;
    for (int i = 0; i < 17; i++) {
        if (!isalnum(static_cast<unsigned char>(s_vin[i]))) return false;
    }
    return true;
}

void setStatus(const char* msg, uint32_t col = 0U) {
    strncpy(s_status, msg, sizeof(s_status) - 1U);
    s_status[sizeof(s_status) - 1U] = '\0';
    s_statusCol = col;
    s_dirty     = true;
    Serial.printf("[LED] %s\n", msg);
}

// ---- SD: /LOGS/led_enable_log.txt action log + /LED_ENABLE/<VIN>_factory.json --------------
void ledLog(const char* action, const char* detail) {
    if (!sa::sdReady()) return;
    char ts[24];
    nowStamp(ts, sizeof(ts));
    Spi2Guard guard(true);
    if (!SD.exists("/LOGS")) SD.mkdir("/LOGS");
    if (!SD.exists(kLedDir)) SD.mkdir(kLedDir);
    File f = SD.open(kLedLogPath, FILE_APPEND);
    if (!f) return;
    f.printf("%s | VIN %s | %s | %s\n", ts, s_vin[0] ? s_vin : "-", action, detail ? detail : "");
    f.close();
}

void factoryPath(char* out, size_t cap) {
    snprintf(out, cap, "%s/%s_factory.json", kLedDir, s_vin);
}

// First untouched read per VIN only: never overwritten afterwards.
void saveFactoryIfAbsent() {
    s_factorySaved = false;
    if (!sa::sdReady() || !vinValid()) return;
    char path[48];
    factoryPath(path, sizeof(path));
    char h4d[3 * kMaxDid + 1], h40[3 * kMaxDid + 1], h45[3 * kMaxDid + 1], ts[24];
    hexStr(s_uec4d.read, s_uec4d.len, h4d, sizeof(h4d), false);
    hexStr(s_uec40.read, s_uec40.len, h40, sizeof(h40), false);
    hexStr(s_rec45.read, s_rec45.len, h45, sizeof(h45), false);
    nowStamp(ts, sizeof(ts));
    bool created = false;
    {
        Spi2Guard guard(true);
        if (!SD.exists(kLedDir)) SD.mkdir(kLedDir);
        if (SD.exists(path)) {
            s_factorySaved = true;
        } else {
            File f = SD.open(path, FILE_WRITE);
            if (f) {
                JsonDocument doc;
                doc["tool"]   = "ICM67 LED ENABLE (openUEC/openREC)";
                doc["vin"]    = s_vin;
                doc["saved"]  = ts;
                doc["uec_4d"] = h4d;
                doc["uec_40"] = h40;
                doc["rec_45"] = h45;
                serializeJsonPretty(doc, f);
                f.close();
                s_factorySaved = true;
                created        = true;
            }
        }
    }
    if (created) {
        char d[160];
        snprintf(d, sizeof(d), "UEC4D=%s UEC40=%s REC45=%s -> %s", h4d, h40, h45, path);
        ledLog("FACTORY_BACKUP_SAVED", d);
    }
}

// RESTORE FACTORY: loads the backup into PENDING only (SET CONFIG still required).
bool loadFactoryIntoPending(char* msg, size_t cap) {
    if (!s_loaded) { snprintf(msg, cap, "PRESS GET CONFIG FIRST"); return false; }
    if (!sa::sdReady()) { snprintf(msg, cap, "SD NOT READY"); return false; }
    char path[48];
    factoryPath(path, sizeof(path));
    uint8_t b4d[kMaxDid], b40[kMaxDid], b45[kMaxDid];
    uint8_t n4d = 0U, n40 = 0U, n45 = 0U;
    {
        Spi2Guard guard(true);
        File f = SD.open(path, FILE_READ);
        if (!f) { snprintf(msg, cap, "NO BACKUP %s", path); return false; }
        JsonDocument doc;
        const DeserializationError e = deserializeJson(doc, f);
        f.close();
        if (e) { snprintf(msg, cap, "BACKUP JSON ERROR"); return false; }
        if (strcmp(doc["vin"] | "", s_vin) != 0) { snprintf(msg, cap, "BACKUP VIN MISMATCH"); return false; }
        n4d = parseHex(doc["uec_4d"] | "", b4d, kMaxDid);
        n40 = parseHex(doc["uec_40"] | "", b40, kMaxDid);
        n45 = parseHex(doc["rec_45"] | "", b45, kMaxDid);
    }
    if (n4d != s_uec4d.len || n40 != s_uec40.len || n45 != s_rec45.len) {
        snprintf(msg, cap, "BACKUP LENGTH MISMATCH");
        return false;
    }
    memcpy(s_uec4d.pend, b4d, n4d);
    memcpy(s_uec40.pend, b40, n40);
    memcpy(s_rec45.pend, b45, n45);
    snprintf(msg, cap, "Factory backup loaded — tap SAVE LED SETTINGS TO CAR");
    return true;
}

// =============================================================================
// Drawing - Headerless Full-Height LED Enable Layout (y = 15..319, zero hex jargon)
// =============================================================================
struct Rect {
    int16_t x, y, w, h;
    bool contains(int16_t px, int16_t py) const { return px >= x && px < x + w && py >= y && py < y + h; }
};

constexpr int16_t kTop        = TOP_CROP_PIXELS; // 15 (y = 0..14 stays solid 0x0000 black bezel)
constexpr int16_t kActY       = kTop + 1;        // 16
constexpr int16_t kActUnreadH = 68;              // 16..84 before reading
constexpr int16_t kActSaveH   = 36;              // 16..52 after reading
constexpr int16_t kActQuickY  = kActY + kActSaveH + 3; // 55
constexpr int16_t kActQuickH  = 30;              // 55..85 ([ ALL LED ] / [ ALL HALOGEN ] / [ RE-READ ])
constexpr int16_t kStatusY    = 88;              // 88..105 plain-English status ribbon
constexpr int16_t kBodyY      = 107;             // 107..319 scrollable switch list
constexpr int16_t kBodyBot    = 319;
constexpr int16_t kBodyVisH   = kBodyBot - kBodyY; // 212 px full-height list!
constexpr int16_t kSecHdrH    = 30;
constexpr int16_t kRowH       = 50;
constexpr int16_t kExitRowH   = 52;
constexpr int16_t kScrollW    = 10;

const Rect kBtnReadUnread     = {   6, kActY,      468, kActUnreadH };
const Rect kBtnSaveLoaded     = {   6, kActY,      468, kActSaveH   };
const Rect kBtnAllLed         = {   6, kActQuickY, 152, kActQuickH  };
const Rect kBtnAllHalogen     = { 164, kActQuickY, 152, kActQuickH  };
const Rect kBtnReRead         = { 322, kActQuickY, 152, kActQuickH  };

constexpr uint32_t kAmber = 0xF2A900UL;
constexpr uint32_t kRed   = 0xE04448UL;
constexpr uint32_t kGreen = 0x2FB36AUL;

struct LampChannelDef {
    const char* label;
    const char* subtitle;
    bool        isRear;
    uint8_t     byteIdx;
    uint8_t     mask;   // bit=1 -> HALOGEN (filament pulse check ON), bit=0 -> LED (pulse check OFF)
};

// Exact user-friendly plain-English channels (zero raw hex IDs / DIDs)
const LampChannelDef kLampChannels[] = {
    // FRONT LIGHTS (UEC 0x24F DID 0x4D)
    { "Low Beam Headlights",        "Stops LED low-beam strobing & bulb-out alert",     false, 1U, 0x20U },
    { "High Beam Headlights",       "Stops LED main-beam pulse flash & SID alert",      false, 1U, 0x10U },
    { "Front Fog Lights",           "Disables cold/hot filament check on fog lamps",    false, 1U, 0x40U },
    { "Front Turn Signals",         "Stops front LED indicator strobe pulse",           false, 1U, 0x01U },
    { "Front Parking / Side Markers","Stops LED position & marker startup flicker",     false, 1U, 0x80U },
    // REAR LIGHTS (REC 0x249 DID 0x45)
    { "Tail & Brake Lights",        "Disables rear tail & stop lamp filament checks",   true,  1U, 0xA0U },
    { "Rear Turn Signals",          "Stops rear LED indicator pulse check",             true,  2U, 0x08U },
    { "Reverse Lights",             "Stops LED reverse lamp flicker when key is ON",    true,  1U, 0x10U },
    { "Rear Fog Light",             "Disables rear fog bulb-out filament check",        true,  1U, 0x40U },
    { "License Plate Lights",       "Stops license plate LED key-on strobe flash",      true,  1U, 0x08U },
};
constexpr int kFrontLampCount = 5;
constexpr int kTotalLampCount = static_cast<int>(sizeof(kLampChannels) / sizeof(kLampChannels[0])); // 10

enum ListItemKind : uint8_t {
    ITEM_SEC_FRONT = 0,
    ITEM_LAMP      = 1,
    ITEM_SEC_REAR  = 2,
    ITEM_FACTORY   = 3,
    ITEM_EXIT      = 4
};

struct ListItemLayout {
    ListItemKind kind;
    int          lampIdx;
    int          yOff;
    int          h;
};

float s_scrollPx = 0.0f;
int   s_selItem  = -1;

int buildListLayout(ListItemLayout* out, int maxItems, int& outTotalH) {
    int n = 0;
    int y = 2;
    auto push = [&](ListItemKind kind, int lampIdx, int h) {
        if (n < maxItems) {
            if (out) out[n] = { kind, lampIdx, y, h };
            n++;
        }
        y += h + 3;
    };

    push(ITEM_SEC_FRONT, -1, kSecHdrH);
    for (int i = 0; i < kFrontLampCount; ++i) {
        push(ITEM_LAMP, i, kRowH);
    }
    push(ITEM_SEC_REAR, -1, kSecHdrH);
    for (int i = kFrontLampCount; i < kTotalLampCount; ++i) {
        push(ITEM_LAMP, i, kRowH);
    }
    if (s_loaded && s_factorySaved) {
        push(ITEM_FACTORY, -1, 46);
    }
    push(ITEM_EXIT, -1, kExitRowH);

    outTotalH = y + 4;
    return n;
}

int maxScrollPx() {
    int totH = 0;
    (void)buildListLayout(nullptr, 20, totH);
    return (totH > kBodyVisH) ? (totH - kBodyVisH) : 0;
}

const DidBuf& lampBufConst(const LampChannelDef& ch) {
    return ch.isRear ? s_rec45 : s_uec4d;
}

DidBuf& lampBufMut(const LampChannelDef& ch) {
    return ch.isRear ? s_rec45 : s_uec4d;
}

bool lampIsAvailable(const LampChannelDef& ch) {
    const DidBuf& b = lampBufConst(ch);
    return s_loaded && b.valid && ch.byteIdx < b.len;
}

// Bit == 0 means bulb check is OFF (LED mode); Bit != 0 means bulb check is ON (HALOGEN mode)
bool lampIsLed(const LampChannelDef& ch) {
    const DidBuf& b = lampBufConst(ch);
    if (!s_loaded || !b.valid || ch.byteIdx >= b.len) return false;
    return (b.pend[ch.byteIdx] & ch.mask) == 0U;
}

bool lampIsChanged(const LampChannelDef& ch) {
    const DidBuf& b = lampBufConst(ch);
    if (!s_loaded || !b.valid || ch.byteIdx >= b.len) return false;
    return ((b.pend[ch.byteIdx] ^ b.read[ch.byteIdx]) & ch.mask) != 0U;
}

void setLampLedMode(const LampChannelDef& ch, bool enableLed) {
    DidBuf& b = lampBufMut(ch);
    if (!s_loaded || !b.valid || ch.byteIdx >= b.len) return;
    if (enableLed) {
        b.pend[ch.byteIdx] &= static_cast<uint8_t>(~ch.mask); // LED: disable filament check
    } else {
        b.pend[ch.byteIdx] |= ch.mask;                        // HALOGEN: enable filament check
    }
}

void applyAllLampsMode(bool enableLed) {
    if (!s_loaded) {
        setStatus("Tap READ CAR LIGHTING CONFIG first (ignition ON)", kAmber);
        return;
    }
    for (int i = 0; i < kTotalLampCount; ++i) {
        setLampLedMode(kLampChannels[i], enableLed);
    }
    setStatus(enableLed ? "All front & rear lights set to LED — tap SAVE TO CAR"
                        : "All front & rear lights set to HALOGEN — tap SAVE TO CAR",
              kAmber);
}

lgfx::LovyanGFX& G() {
    if (s_spr) return *s_spr;
    return sa::tft();
}

void btn(const Rect& r, const char* label, bool enabled, bool accent, const lgfx::IFont* font = nullptr) {
    auto& g = G();
    const lgfx::IFont* f = font ? font : icm2UiFont24();
    const uint32_t hairline = uiBlendRgb(0x2D3843UL, s_pal.line, 110U);
    const uint32_t fill = !enabled ? uiBlendRgb(0x0B0F13UL, s_pal.panel, 64U)
                        : (accent ? uiBlendRgb(uiBlendRgb(0x162029UL, s_pal.card, 128U), s_pal.primary, 52U)
                                  : uiBlendRgb(0x10161CUL, s_pal.panel, 88U));
    const uint32_t bd   = !enabled ? s_pal.dim
                        : (accent ? uiBlendRgb(hairline, s_pal.primary, 168U) : hairline);
    const uint32_t txt  = !enabled ? s_pal.dim : (accent ? s_pal.bright : s_pal.primary);
    g.fillRoundRect(r.x, r.y, r.w, r.h, 5, fill);
    g.drawRoundRect(r.x, r.y, r.w, r.h, 5, bd);
    if (enabled && accent && r.w > 12 && r.h >= 24) {
        g.fillRect(r.x + 5, r.y + r.h - 3, r.w - 10, 2, s_pal.primary);
    }
    g.setFont(f);
    g.setTextDatum(MC_DATUM);
    g.setTextColor(txt);
    g.drawString(label, r.x + r.w / 2, r.y + r.h / 2);
}

template <typename Canvas>
void drawSectionHeader(Canvas& c, int ry, int rowW, const char* title, const char* sub) {
    const uint32_t well = uiRecessedWellCol(s_pal);
    const uint32_t rim  = uiBlendRgb(0x2D3843UL, s_pal.line, 118U);
    c.fillRoundRect(6, ry, rowW, kSecHdrH - 2, 4, well);
    c.drawRoundRect(6, ry, rowW, kSecHdrH - 2, 4, rim);
    c.fillRoundRect(9, ry + 5, 3, kSecHdrH - 12, 1, s_pal.primary);
    c.setTextDatum(ML_DATUM);
    c.setTextColor(s_pal.primary);
    c.drawString(title, 18, ry + (kSecHdrH - 2) / 2, icm2UiFont24());
    if (sub && sub[0] != '\0') {
        c.setTextDatum(MR_DATUM);
        c.setTextColor(uiSubtleTextCol(s_pal));
        c.drawString(sub, 6 + rowW - 10, ry + (kSecHdrH - 2) / 2, &fonts::Font2);
    }
}

template <typename Canvas>
void drawLampRow(Canvas& c, int ry, int rowW, bool sel, const LampChannelDef& ch) {
    const bool have  = lampIsAvailable(ch);
    const bool isLed = lampIsLed(ch);
    const bool chg   = lampIsChanged(ch);
    const char* swTxt = have ? (isLed ? "LED" : "HALOGEN") : "READ CAR";
    uiDrawIcmCardRow(c, 6, ry, rowW, kRowH - 2, s_pal, 0U, sel,
                     ch.label, ch.subtitle,
                     icm2UiFont24(), &fonts::Font2,
                     swTxt,
                     uiRecessedWellCol(s_pal), chg ? kAmber : 0U, have ? s_pal.bright : s_pal.dim,
                     false, chg ? kAmber : (isLed && have ? s_pal.primary : 0U),
                     kBodyY, kBodyBot, false, &fonts::Font2);
}

void pushFrame() {
    if (s_spr) {
        s_spr->fillRect(0, 0, sa::kW, kTop, 0x000000UL); // enforce y=0..14 pitch-black bezel
        Spi2Guard guard(false);
        s_spr->pushSprite(0, 0);
    } else {
        g_displayHw.ensureTopCropBlack();
    }
    if (g_displayHw.isRevealPending()) {
        g_displayHw.revealAfterFirstFrame(icmHandoffTargetPwm(200U), 220U, true);
    }
}

void renderFrameBody() {
    auto& g = G();
    const uint32_t hairline = uiBlendRgb(0x2D3843UL, s_pal.line, 110U);
    g.fillRect(0, 0, sa::kW, kTop, 0x000000UL);
    g.fillRect(0, kTop, sa::kW, sa::kH - kTop, s_pal.bg);

    if (!s_spr) return;
    UiStripSpriteAdapter c(*s_spr, 0, sa::kH, sa::kW);

    // 1. Top Action Card at y = 16 (strictly inside y = 15..319, zero top < EXIT banner)
    if (!s_loaded) {
        uiDrawIcmActionBtn(c, kBtnReadUnread.x, kBtnReadUnread.y, kBtnReadUnread.w, kBtnReadUnread.h,
                           "READ CAR LIGHTING CONFIG",
                           "Reads Front UEC & Rear REC bulb-check settings",
                           UI_ACT_STYLE_PRIMARY, true,
                           s_pal, icm2UiFont30(), &fonts::Font2, 5);
    } else {
        const bool pend = anyPending();
        uiDrawIcmActionBtn(c, kBtnSaveLoaded.x, kBtnSaveLoaded.y, kBtnSaveLoaded.w, kBtnSaveLoaded.h,
                           pend ? "SAVE LED SETTINGS TO CAR" : "LED SETTINGS SYNCED TO CAR",
                           nullptr,
                           pend ? UI_ACT_STYLE_PRIMARY : UI_ACT_STYLE_SUCCESS, pend,
                           s_pal, icm2UiFont24(), &fonts::Font0, 5);

        uiDrawIcmActionBtn(c, kBtnAllLed.x, kBtnAllLed.y, kBtnAllLed.w, kBtnAllLed.h,
                           "ALL LED", nullptr,
                           UI_ACT_STYLE_ACCENT, false, s_pal, icm2UiFont24(), &fonts::Font0, 5);
        uiDrawIcmActionBtn(c, kBtnAllHalogen.x, kBtnAllHalogen.y, kBtnAllHalogen.w, kBtnAllHalogen.h,
                           "ALL HALOGEN", nullptr,
                           UI_ACT_STYLE_NEUTRAL, false, s_pal, icm2UiFont24(), &fonts::Font0, 5);
        uiDrawIcmActionBtn(c, kBtnReRead.x, kBtnReRead.y, kBtnReRead.w, kBtnReRead.h,
                           "RE-READ CAR", nullptr,
                           UI_ACT_STYLE_NEUTRAL, false, s_pal, icm2UiFont24(), &fonts::Font0, 5);
    }

    // 2. Compact Plain-English Status Strip (y = 88..105)
    c.drawFastHLine(6, kStatusY - 1, sa::kW - 12, hairline);
    c.setTextDatum(ML_DATUM);
    c.setTextColor(s_statusCol ? s_statusCol : uiSubtleTextCol(s_pal));
    c.setClipRect(8, kStatusY, (s_loaded && anyPending()) ? 364 : (sa::kW - 16), 17);
    c.drawString(s_status, 8, kStatusY + 8, &fonts::Font2);
    c.clearClipRect();
    if (s_loaded && anyPending()) {
        c.setTextDatum(MR_DATUM);
        c.setTextColor(kAmber);
        c.drawString("UNSAVED", sa::kW - 8, kStatusY + 8, &fonts::Font2);
    }
    c.drawFastHLine(6, kBodyY - 1, sa::kW - 12, hairline);

    // 3. Full-Height Scrollable Plain-English Switch List + Bottom [ EXIT ] Card (y = 107..319)
    ListItemLayout items[20]{};
    int totalH = 0;
    const int nItems  = buildListLayout(items, 20, totalH);
    const int scrollY = static_cast<int>(lroundf(s_scrollPx));
    const int rowW    = sa::kW - kScrollW - 12; // 458

    c.setClipRect(0, kBodyY, sa::kW, kBodyVisH);
    for (int i = 0; i < nItems; ++i) {
        const ListItemLayout& it = items[i];
        const int ry = kBodyY + it.yOff - scrollY;
        if ((ry + it.h) <= kBodyY || ry >= kBodyBot) continue;
        const bool sel = (i == s_selItem);

        switch (it.kind) {
            case ITEM_SEC_FRONT:
                drawSectionHeader(c, ry, rowW, "FRONT LIGHTS", "Front Lighting Module");
                break;
            case ITEM_SEC_REAR:
                drawSectionHeader(c, ry, rowW, "REAR LIGHTS", "Rear Lighting Module");
                break;
            case ITEM_LAMP:
                if (it.lampIdx >= 0 && it.lampIdx < kTotalLampCount) {
                    drawLampRow(c, ry, rowW, sel, kLampChannels[it.lampIdx]);
                }
                break;
            case ITEM_FACTORY:
                uiDrawIcmCardRow(c, 6, ry, rowW, it.h - 2, s_pal, 0U, sel,
                                 "Restore Original Car Settings",
                                 "Loads your saved factory lighting backup from SD",
                                 icm2UiFont24(), &fonts::Font2,
                                 "RESTORE", uiRecessedWellCol(s_pal), s_pal.line, s_pal.bright,
                                 false, 0U, kBodyY, kBodyBot, false, &fonts::Font2);
                break;
            case ITEM_EXIT:
                uiDrawIcmActionBtn(c, 6, ry, rowW, it.h - 2,
                                   "EXIT",
                                   "Return to APPS menu",
                                   UI_ACT_STYLE_NEUTRAL, sel,
                                   s_pal, icm2UiFont30(), &fonts::Font2, 5);
                break;
        }
    }
    c.clearClipRect();
    uiDrawIcmScrollbar(c, sa::kW - kScrollW - 2, kBodyY, kBodyVisH,
                       totalH, s_scrollPx, kScrollW, s_pal);
}

void render() {
    if (uiIsBusyLockActive()) return;
    if (s_spr) {
        renderFrameBody();
    } else {
        Spi2Guard guard(false);
        renderFrameBody();
    }
    pushFrame();
    s_dirty = false;
}

// ---- Touch: tap + vertical list scroll (integer >= 1 px dirty gating) -----------------------
enum TouchEvtType : uint8_t { TE_NONE = 0, TE_TAP };
struct TouchEvt {
    TouchEvtType type;
    int16_t      x, y;
};

bool     s_tDown     = false;
bool     s_tDragging = false;
int16_t  s_tX0 = 0, s_tY0 = 0, s_tX1 = 0, s_tY1 = 0;
float    s_tScroll0 = 0.0f;
uint32_t s_tMs0 = 0;

TouchEvt pollTouch(bool allowBodyScroll = true) {
    TouchEvt e{ TE_NONE, 0, 0 };
    sa::TouchPt p[1];
    const uint8_t n = sa::readTouch(p, 1U);
    const uint32_t now = millis();
    if (n > 0U) {
        if (!s_tDown) {
            s_tDown     = true;
            s_tDragging = false;
            s_tX0 = s_tX1 = p[0].x;
            s_tY0 = s_tY1 = p[0].y;
            s_tScroll0  = s_scrollPx;
            s_tMs0      = now;
        } else {
            s_tX1 = p[0].x;
            s_tY1 = p[0].y;
            const int dx = s_tX1 - s_tX0;
            const int dy = s_tY1 - s_tY0;
            if (allowBodyScroll && s_tY0 >= kBodyY && s_tY0 < kBodyBot) {
                if (!s_tDragging && abs(dy) >= 10 && abs(dy) > abs(dx)) {
                    s_tDragging = true;
                }
                if (s_tDragging) {
                    const float maxS = static_cast<float>(maxScrollPx());
                    float nextS = s_tScroll0 - static_cast<float>(dy);
                    if (nextS < 0.0f) nextS = 0.0f;
                    if (nextS > maxS) nextS = maxS;
                    const int prevYi = static_cast<int>(lroundf(s_scrollPx));
                    const int nextYi = static_cast<int>(lroundf(nextS));
                    s_scrollPx = nextS;
                    if (nextYi != prevYi) {
                        s_dirty = true;
                    }
                }
            }
        }
        return e;
    }
    if (!s_tDown) return e;
    s_tDown = false;
    const bool wasDrag = s_tDragging;
    s_tDragging = false;
    if (wasDrag) return e;

    const int dx = s_tX1 - s_tX0;
    const int dy = s_tY1 - s_tY0;
    if (s_tY0 >= kTop && (dx * dx + dy * dy) <= (24 * 24) && (now - s_tMs0) < 900UL) {
        e.type = TE_TAP;
        e.x    = s_tX0;
        e.y    = s_tY0;
    }
    return e;
}

// ---- Blocking modal (OK / CANCEL). cancel == nullptr -> single OK button ---------------------
bool modal(const char* title, const char* l1, const char* l2, const char* l3, const char* ok, const char* cancel,
           bool danger) {
    const Rect card   = { 30, 62, 420, 220 };
    const Rect bCancel = { 50, 222, 180, 46 };
    const Rect bOk     = cancel ? Rect{ 250, 222, 180, 46 } : Rect{ 150, 222, 180, 46 };
    auto draw = [&]() {
        renderFrameBody();
        auto& g = G();
        g.fillRect(0, kTop, sa::kW, sa::kH - kTop, uiBlendRgb(s_pal.bg, 0x000000UL, 136U));
        g.fillRoundRect(card.x, card.y, card.w, card.h, 6, uiBlendRgb(0x10161CUL, s_pal.panel, 104U));
        g.drawRoundRect(card.x, card.y, card.w, card.h, 6, danger ? kRed : s_pal.primary);
        g.setTextDatum(MC_DATUM);
        g.setFont(icm2UiFont30());
        g.setTextColor(danger ? kRed : s_pal.primary);
        g.drawString(title, card.x + card.w / 2, card.y + 24);
        g.drawFastHLine(card.x + 18, card.y + 44, card.w - 36, uiBlendRgb(0x2D3843UL, s_pal.line, 110U));
        g.setFont(icm2UiFont24());
        g.setTextColor(s_pal.bright);
        if (l1) g.drawString(l1, card.x + card.w / 2, card.y + 68);
        g.setFont(&fonts::Font2);
        g.setTextColor(uiSubtleTextCol(s_pal));
        if (l2) g.drawString(l2, card.x + card.w / 2, card.y + 98);
        if (l3) g.drawString(l3, card.x + card.w / 2, card.y + 122);
        if (cancel) btn(bCancel, cancel, true, false, icm2UiFont24());
        btn(bOk, ok, true, true, icm2UiFont24());
    };
    if (s_spr) {
        draw();
    } else {
        Spi2Guard guard(false);
        draw();
    }
    pushFrame();
    sa::waitRelease();
    s_tDown = false;
    bool result = false;
    for (;;) {
        const TouchEvt e = pollTouch(false);
        if (e.type == TE_TAP) {
            if (bOk.contains(e.x, e.y)) { result = true; break; }
            if (cancel && bCancel.contains(e.x, e.y)) { result = false; break; }
        }
        vTaskDelay(pdMS_TO_TICKS(12));
    }
    s_dirty = true;
    return result;
}

void busyStatus(const char* msg) {
    setStatus(msg, kAmber);
    uiDrawBusyLockModal("PLEASE WAIT...", msg);
}

// =============================================================================
// LED Enable plain-English GMLAN UEC / REC actions
// =============================================================================
bool carMoving() {
    VehicleStateSnapshot st{};
    readSnapshot(st);
    return st.speedKph10 > 0U;
}

void fmtAllHex(const char* tag, const DidBuf& b, bool pend, char* out, size_t cap) {
    char hx[3 * kMaxDid + 1];
    hexStr(pend ? b.pend : b.read, b.len, hx, sizeof(hx), false);
    snprintf(out, cap, "%s=%s", tag, hx);
}

void doGetConfig() {
    if (s_loaded && anyPending()) {
        if (!modal("RE-READ CAR?", "Discard unsaved LED / Halogen changes?",
                   "Re-reads Front & Rear lighting settings from the car", nullptr,
                   "RE-READ", "CANCEL", false)) {
            return;
        }
    }
    UiBusyLockScope busyScope("PLEASE WAIT...", "Waking Car Lighting Bus...");
    s_loaded   = false;
    s_uecState = 0U;
    s_recState = 0U;
    s_uec4d.valid = s_uec40.valid = s_rec45.valid = false;
    char err[48] = "";

    gmTesterPresentNoResponse();

    busyStatus("Reading Front Lighting Module...");
    uint8_t vinRaw[32];
    uint8_t vinLen = 0U;
    if (!gmReadDid(kUecReq, kUecResp, kDidVin, vinRaw, sizeof(vinRaw), vinLen, err, sizeof(err))) {
        s_uecState = 2U;
        setStatus("Could not reach Front Lighting Module — check Ignition ON", kRed);
        ledLog("GET_CONFIG_FAIL", err);
        return;
    }
    uint8_t o = 0U;
    for (uint8_t i = 0U; i < vinLen && o < 17U; i++) {
        if (vinRaw[i] > 0x20U && vinRaw[i] < 0x7FU) s_vin[o++] = static_cast<char>(vinRaw[i]);
    }
    s_vin[o] = '\0';

    if (!gmReadDid(kUecReq, kUecResp, kDidUecPwm, s_uec40.read, kMaxDid, s_uec40.len, err, sizeof(err))) {
        s_uecState = 2U;
        setStatus("Front Lighting PWM read failed — check Ignition ON", kRed);
        ledLog("GET_CONFIG_FAIL", err);
        return;
    }
    if (!gmReadDid(kUecReq, kUecResp, kDidUecBulb, s_uec4d.read, kMaxDid, s_uec4d.len, err, sizeof(err))) {
        s_uecState = 2U;
        setStatus("Front bulb-check read failed — check Ignition ON", kRed);
        ledLog("GET_CONFIG_FAIL", err);
        return;
    }
    if (s_uec4d.len < 4U || s_uec40.len < 2U) {
        s_uecState = 2U;
        setStatus("Unexpected Front Lighting Module data format", kRed);
        ledLog("GET_CONFIG_FAIL", "UEC_LEN");
        return;
    }
    s_uecState = 1U;

    busyStatus("Reading Rear Lighting Module...");
    if (!gmReadDid(kRecReq, kRecResp, kDidRecBulb, s_rec45.read, kMaxDid, s_rec45.len, err, sizeof(err))) {
        s_recState = 2U;
        setStatus("Could not reach Rear Lighting Module — check Ignition ON", kRed);
        ledLog("GET_CONFIG_FAIL", err);
        return;
    }
    if (s_rec45.len != 6U) {
        s_recState = 2U;
        setStatus("Unexpected Rear Lighting Module data format", kRed);
        ledLog("GET_CONFIG_FAIL", "REC_LEN");
        return;
    }
    s_recState = 1U;

    memcpy(s_uec4d.pend, s_uec4d.read, s_uec4d.len);
    memcpy(s_uec40.pend, s_uec40.read, s_uec40.len);
    memcpy(s_rec45.pend, s_rec45.read, s_rec45.len);
    s_uec4d.valid = s_uec40.valid = s_rec45.valid = true;
    s_loaded = true;

    busyStatus("Backing up original factory lighting settings...");
    saveFactoryIfAbsent();
    char a[60], b[60], c[60], d[200];
    fmtAllHex("UEC4D", s_uec4d, false, a, sizeof(a));
    fmtAllHex("UEC40", s_uec40, false, b, sizeof(b));
    fmtAllHex("REC45", s_rec45, false, c, sizeof(c));
    snprintf(d, sizeof(d), "%s %s %s", a, b, c);
    ledLog("GET_CONFIG", d);
    setStatus("Car lighting loaded — toggle HALOGEN / LED, then tap SAVE", kGreen);
}

bool writeOne(uint16_t reqId, uint16_t respId, uint8_t did, DidBuf& b, const char* plainTag) {
    if (!didChanged(b)) return true;
    char msg[64];
    snprintf(msg, sizeof(msg), "Saving %s settings...", plainTag);
    busyStatus(msg);
    char err[48] = "";
    char before[3 * kMaxDid + 1], after[3 * kMaxDid + 1], d[160];
    hexStr(b.read, b.len, before, sizeof(before), false);
    hexStr(b.pend, b.len, after, sizeof(after), false);
    if (!gmWriteDid(reqId, respId, did, b.pend, b.len, err, sizeof(err))) {
        snprintf(d, sizeof(d), "%s before=%s after=%s FAILED %s", plainTag, before, after, err);
        ledLog("SET_CONFIG_FAIL", d);
        char m[96];
        snprintf(m, sizeof(m), "Failed saving %s — check Ignition ON", plainTag);
        setStatus(m, kRed);
        return false;
    }
    snprintf(d, sizeof(d), "%s before=%s after=%s OK", plainTag, before, after);
    ledLog("SET_CONFIG", d);
    memcpy(b.read, b.pend, b.len);
    return true;
}

bool verifyOne(uint16_t reqId, uint16_t respId, uint8_t did, const DidBuf& b) {
    uint8_t tmp[kMaxDid];
    uint8_t n = 0U;
    char err[48];
    if (!gmReadDid(reqId, respId, did, tmp, kMaxDid, n, err, sizeof(err))) return false;
    return n == b.len && memcmp(tmp, b.read, n) == 0;
}

void doSetConfig() {
    if (!s_loaded) {
        setStatus("Tap READ CAR LIGHTING CONFIG first", kAmber);
        return;
    }
    if (carMoving()) {
        (void)modal("CAR IS MOVING", "Stop the car before saving", "Vehicle speed must be 0", nullptr, "OK", nullptr, true);
        return;
    }
    if (recStopsSweep(s_rec45)) {
        s_rec45.pend[0] = (s_rec45.read[0] != 0U) ? s_rec45.read[0] : 139U;
    }
    if (!anyPending()) {
        setStatus("All LED / Halogen settings are already saved to car", kGreen);
        return;
    }
    if (recTrailerUndetectable(s_rec45)) {
        if (!modal("TOWBAR NOTE", "Save Rear Turn LED setting?",
                   "Disabling Rear Turn check also pauses automatic trailer detection.",
                   "Completely normal if you are not towing a trailer.", "SAVE", "CANCEL", false)) {
            return;
        }
    }
    const bool chgFront = didChanged(s_uec4d) || didChanged(s_uec40);
    const bool chgRear  = didChanged(s_rec45);
    const char* scopeLine = (chgFront && chgRear) ? "Updates Front & Rear lighting modules"
                          : (chgFront             ? "Updates Front lighting module"
                                                  : "Updates Rear lighting module");
    if (!modal("SAVE LED SETTINGS", "Write lighting settings to car?", scopeLine,
               s_factorySaved ? "Original factory settings backed up on SD" : "Note: No MicroSD card for factory backup",
               "SAVE", "CANCEL", !s_factorySaved)) {
        return;
    }

    UiBusyLockScope busyScope("PLEASE WAIT...", "Saving LED Settings to Car...");
    char err[48] = "";
    gmTesterPresentNoResponse();
    uint8_t vinRaw[32];
    uint8_t vinLen = 0U;
    if (!gmReadDid(kUecReq, kUecResp, kDidVin, vinRaw, sizeof(vinRaw), vinLen, err, sizeof(err))) {
        setStatus("Could not reach Front Lighting Module — check Ignition ON", kRed);
        ledLog("SET_CONFIG_FAIL", err);
        return;
    }
    char vinNow[18];
    uint8_t o = 0U;
    for (uint8_t i = 0U; i < vinLen && o < 17U; i++) {
        if (vinRaw[i] > 0x20U && vinRaw[i] < 0x7FU) vinNow[o++] = static_cast<char>(vinRaw[i]);
    }
    vinNow[o] = '\0';
    if (strcmp(vinNow, s_vin) != 0) {
        setStatus("Different car detected — tap RE-READ CAR first", kRed);
        ledLog("SET_CONFIG_FAIL", "VIN_CHANGED");
        return;
    }
    if (s_uec4d.len < 4U || s_rec45.len != 6U || s_uec40.len < 2U) {
        setStatus("Tap RE-READ CAR first", kAmber);
        return;
    }
    const bool w4d = didChanged(s_uec4d);
    const bool w40 = didChanged(s_uec40);
    const bool w45 = didChanged(s_rec45);
    if (!writeOne(kUecReq, kUecResp, kDidUecBulb, s_uec4d, "Front Lights")) return;
    if (!writeOne(kUecReq, kUecResp, kDidUecPwm,  s_uec40, "Front Lighting")) return;
    if (!writeOne(kRecReq, kRecResp, kDidRecBulb, s_rec45, "Rear Lights")) return;

    busyStatus("Verifying saved LED settings...");
    bool vok = true;
    if (w4d) vok = verifyOne(kUecReq, kUecResp, kDidUecBulb, s_uec4d) && vok;
    if (w40) vok = verifyOne(kUecReq, kUecResp, kDidUecPwm,  s_uec40) && vok;
    if (w45) vok = verifyOne(kRecReq, kRecResp, kDidRecBulb, s_rec45) && vok;
    ledLog(vok ? "VERIFY_OK" : "VERIFY_MISMATCH", "");
    setStatus(vok ? "LED settings saved and verified on car!"
                  : "Saved, but read-back differed — tap RE-READ CAR",
              vok ? kGreen : kAmber);
}

void exitApp() {
    if (s_loaded && anyPending()) {
        if (!modal("UNSAVED CHANGES", "Exit LED Enable without saving?",
                   "Your unsaved LED / Halogen toggles will be discarded",
                   nullptr, "EXIT", "CANCEL", true)) {
            return;
        }
    }
    ledLog("EXIT", "");
    s_releaseSafe = true;   // heartbeats WITHOUT ICM_HB_FLG_FLASH_SAFE
    vTaskDelay(pdMS_TO_TICKS(300));
    s_uartQuiesce = true;
    vTaskDelay(pdMS_TO_TICKS(20));
    icmPrepareUart1ForAppRestart();
    VehicleStateSnapshot live{};
    readSnapshot(live);
    const bool awake = (live.powerMode != ICM_PWR_SLEEP_OFF) || (live.ign060Word != 0U);
    icmHandoffUpdateLivePower(awake, live.powerMode);
    if (s_spr) {
        s_spr->deleteSprite();
        delete s_spr;
        s_spr = nullptr;
    }
    {
        Spi2Guard guard(true);
        SD.end();
    }
    icmExitStandaloneToIcm67();
}

void handleTap(int16_t x, int16_t y) {
    if (y < kTop) return;

    // 1. Top Action Card (y = 16..85)
    if (!s_loaded) {
        if (kBtnReadUnread.contains(x, y)) {
            doGetConfig();
            return;
        }
    } else {
        if (kBtnSaveLoaded.contains(x, y)) {
            doSetConfig();
            return;
        }
        if (kBtnAllLed.contains(x, y)) {
            applyAllLampsMode(true);
            return;
        }
        if (kBtnAllHalogen.contains(x, y)) {
            applyAllLampsMode(false);
            return;
        }
        if (kBtnReRead.contains(x, y)) {
            doGetConfig();
            return;
        }
    }

    // 2. Scrollable Plain-English Switch List + Bottom [ EXIT ] Card
    if (y < kBodyY || y >= kBodyBot) return;
    ListItemLayout items[20]{};
    int totalH = 0;
    const int nItems = buildListLayout(items, 20, totalH);
    const int relY   = static_cast<int>(lroundf(static_cast<float>(y - kBodyY) + s_scrollPx));

    for (int i = 0; i < nItems; ++i) {
        const ListItemLayout& it = items[i];
        if (relY >= it.yOff && relY < (it.yOff + it.h)) {
            s_selItem = i;
            s_dirty   = true;
            if (it.kind == ITEM_LAMP && it.lampIdx >= 0 && it.lampIdx < kTotalLampCount) {
                if (!s_loaded) {
                    setStatus("Tap READ CAR LIGHTING CONFIG at top first", kAmber);
                    return;
                }
                const LampChannelDef& ch = kLampChannels[it.lampIdx];
                const bool nextLed = !lampIsLed(ch);
                setLampLedMode(ch, nextLed);
                char msg[80];
                snprintf(msg, sizeof(msg), "%s: %s", ch.label, nextLed ? "LED (bulb check OFF)" : "HALOGEN (bulb check ON)");
                setStatus(msg, kAmber);
                return;
            }
            if (it.kind == ITEM_FACTORY) {
                if (!modal("RESTORE ORIGINAL", "Load factory lighting backup?",
                           "Restores your car's original bulb-check settings.",
                           "Tap SAVE LED SETTINGS TO CAR afterwards to apply.", "RESTORE", "CANCEL", false)) {
                    return;
                }
                UiBusyLockScope busyScope("PLEASE WAIT...", "Loading Factory Backup from SD...");
                char m[96];
                const bool ok = loadFactoryIntoPending(m, sizeof(m));
                ledLog(ok ? "RESTORE_FACTORY_LOADED" : "RESTORE_FACTORY_FAIL", m);
                setStatus(m, ok ? kAmber : kRed);
                return;
            }
            if (it.kind == ITEM_EXIT) {
                exitApp();
                return;
            }
            return;
        }
    }
}

void ledUiTask(void* arg) {
    (void)arg;
    UiThemeConfig cfg = makeStockSaabTheme();
    loadThemeNvs(cfg);
    computeThemePalette(cfg, s_pal);
    s_statusCol = 0U;

    s_spr = new lgfx::LGFX_Sprite(&sa::tft());
    if (s_spr) {
        s_spr->setColorDepth(16);
        s_spr->setPsram(true);
        if (!s_spr->createSprite(sa::kW, sa::kH)) {
            delete s_spr;
            s_spr = nullptr;
        }
    }
    if (!sa::sdReady()) {
        setStatus("MicroSD not found — you can still read & change car LED settings", kAmber);
    }
    ledLog("ENTER", "LED ENABLE standalone started");
    sa::waitRelease();
    uint32_t lastPollMs = 0U;
    bool     lastMoving = false;
    for (;;) {
        if (uiConsumeBusyLockDirty()) {
            s_dirty = true;
        }
        if (s_dirty && !uiIsBusyLockActive()) {
            render();
        }
        const TouchEvt e = pollTouch();
        if (e.type == TE_TAP) {
            handleTap(e.x, e.y);
        }
        const uint32_t now = millis();
        if ((now - lastPollMs) >= 500UL) {
            lastPollMs = now;
            const bool moving = carMoving();
            if (moving != lastMoving) {
                lastMoving = moving;
                setStatus(moving ? "Car moving — stop car before saving settings" : "Car stopped", moving ? kRed : s_pal.dim);
            }
        }
        vTaskDelay(pdMS_TO_TICKS(12));
    }
}

} // namespace

void ledEnableAppRun(IcmLinkPort* c6Port, IcmRouter* router) {
    (void)c6Port;
    (void)icmHandoffApplySavedTime();               // valid dates for /LED_ENABLE/ backups
    sa::initHardware(true);                         // display (PWM held at 0) + touch + exclusive SD
    g_displayHw.setAutoRevealOnFirstFrame(false);   // reveal ramp after the first full frame
    s_router = router;
    if (!s_router) {
        sa::fatalMessage("LED ENABLE", "UART router unavailable");
    }
    s_rxQ  = xQueueCreate(48, sizeof(LedCanFrame));
    s_txQ  = xQueueCreate(16, sizeof(IcmCanFramePayload));
    s_ackQ = xQueueCreate(8, sizeof(LedTxAck));
    if (!s_rxQ || !s_txQ || !s_ackQ) {
        sa::fatalMessage("LED ENABLE", "Out of memory (queues)");
    }
    icm2CoexistInitOnSdReady(s_router, false, true);
    xTaskCreatePinnedToCore(ledUartTask, "SA_LedUart", 8192, nullptr, 22, nullptr, 0);
    xTaskCreatePinnedToCore(ledUiTask, "SA_LedUi", 16384, nullptr, 12, nullptr, 1);
    for (;;) {
        vTaskDelay(portMAX_DELAY);
    }
}
