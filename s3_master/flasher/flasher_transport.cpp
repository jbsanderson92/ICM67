// =============================================================================
// flasher_transport.cpp - ISO-TP client over the S3 <-> C6 UART bridge
// =============================================================================
#include "flasher_transport.h"

#include <atomic>
#include <stdio.h>
#include <string.h>
#include <strings.h>

#include "flasher_log.h"
#include "flasher_engine.h"      // GmlanFlashEngine framing helpers (used by the mock self-test)
#include "flasher_security.h"    // flasherEvaluateSecuritySeed (used by the mock self-test)
#include "../shared_state.h"     // readSnapshot() link status
#include "../usb_slcan_cli.h"    // IcmRouter (via ../common/icm_link.h) + isFlashSafeActive()
#include "../icm2_coexist.h"

namespace {

// ---- ISO-TP framing constants ------------------------------------------------------------
constexpr uint8_t  kIsoTpPadByte      = 0x00U;   // GMLAN modules expect DLC 8 padded frames
constexpr bool     kIsoTpPadFrames    = true;
constexpr uint8_t  kGmlanAllNodesExt  = 0xFEU;   // functional extended address (0x101 FE ..)
constexpr uint32_t kTicketBase        = 0xF1000000UL;
constexpr uint32_t kTicketMask        = 0xFF000000UL;
constexpr uint32_t kWaitSliceMs       = 5U;

// ---- Cross-task state -----------------------------------------------------------------------
std::atomic<IsoTpFlashTransport*> g_activeTransport{nullptr};
std::atomic<uint8_t>              g_sessionBus{0};
std::atomic<QueueHandle_t>        g_uartTxQ{nullptr};
std::atomic<QueueHandle_t>        g_bitrateReplyQ{nullptr};

struct FlasherUartPkt {
    uint8_t dst;
    uint8_t msgType;
    uint8_t len;
    uint8_t payload[20];
};
static_assert(sizeof(IcmCanFramePayload) <= 20U, "UART pkt payload too small");
static_assert(sizeof(IcmCanBitratePayload) <= 20U, "UART pkt payload too small");

QueueHandle_t ensureQueue(std::atomic<QueueHandle_t>& slot, UBaseType_t depth, UBaseType_t itemSize) {
    QueueHandle_t q = slot.load(std::memory_order_acquire);
    if (q) return q;
    QueueHandle_t created = xQueueCreate(depth, itemSize);
    if (!created) return nullptr;
    QueueHandle_t expected = nullptr;
    if (!slot.compare_exchange_strong(expected, created, std::memory_order_acq_rel)) {
        vQueueDelete(created);
        return expected;
    }
    return created;
}

QueueHandle_t uartTxQ()      { return ensureQueue(g_uartTxQ, 48U, sizeof(FlasherUartPkt)); }
QueueHandle_t bitrateReplyQ() { return ensureQueue(g_bitrateReplyQ, 4U, sizeof(IcmCanBitratePayload)); }

uint8_t nodeForBus(uint8_t busId) {
    return (busId == ICM_BUS_IBUS) ? static_cast<uint8_t>(ICM_NODE_C6_IBUS_RTC)
                                   : static_cast<uint8_t>(ICM_NODE_C6_PBUS_HPD);
}

bool timeReached(uint32_t now, uint32_t deadline) {
    return static_cast<int32_t>(now - deadline) >= 0;
}

VehicleStateSnapshot s_portSnap{};   // only touched by the (single) flasher session owner

} // namespace

// =============================================================================
// Helpers
// =============================================================================
const char* flasherReqResultStr(FlashReqResult r) {
    switch (r) {
        case FLASH_REQ_OK:       return "OK";
        case FLASH_REQ_NRC:      return "NRC";
        case FLASH_REQ_TIMEOUT:  return "TIMEOUT";
        case FLASH_REQ_TX_FAIL:  return "TX_FAIL";
        case FLASH_REQ_PROTOCOL: return "PROTOCOL";
        case FLASH_REQ_ABORTED:  return "ABORTED";
        default:                 return "?";
    }
}

const char* flasherNrcStr(uint8_t nrc) {
    switch (nrc) {
        case 0x10: return "generalReject";
        case 0x11: return "serviceNotSupported";
        case 0x12: return "subFunctionNotSupported";
        case 0x13: return "incorrectLength";
        case 0x21: return "busyRepeatRequest";
        case 0x22: return "conditionsNotCorrect";
        case 0x24: return "requestSequenceError";
        case 0x31: return "requestOutOfRange";
        case 0x33: return "securityAccessDenied";
        case 0x35: return "invalidKey";
        case 0x36: return "exceededNumberOfAttempts";
        case 0x37: return "requiredTimeDelayNotExpired";
        case 0x70: return "uploadDownloadNotAccepted";
        case 0x71: return "transferDataSuspended";
        case 0x72: return "generalProgrammingFailure";
        case 0x73: return "wrongBlockSequenceCounter";
        case 0x78: return "responsePending";
        case 0x7E: return "subFunctionNotSupportedInActiveSession";
        case 0x7F: return "serviceNotSupportedInActiveSession";
        case 0x81: return "schedulerFull";
        case 0x83: return "voltageOutOfRange";
        case 0x85: return "generalProgrammingFailure(GM)";
        case 0x89: return "deviceTypeError";
        case 0x99: return "readyForDownload/DTCStored";
        case 0xE3: return "deviceControlLimitsExceeded";
        default:   return "nrc";
    }
}

uint8_t flasherBusIdFromName(const char* bus) {
    if (!bus) return 0U;
    if (strcasecmp(bus, "P-BUS") == 0 || strcasecmp(bus, "PBUS") == 0 || strcasecmp(bus, "HS-CAN") == 0) return ICM_BUS_PBUS;
    if (strcasecmp(bus, "I-BUS") == 0 || strcasecmp(bus, "IBUS") == 0 || strcasecmp(bus, "SW-CAN") == 0 ||
        strcasecmp(bus, "SWCAN") == 0) return ICM_BUS_IBUS;
    return 0U;
}

// =============================================================================
// ICM67 integration hooks
// =============================================================================
bool flasherBusSessionActive() {
    return g_sessionBus.load(std::memory_order_acquire) != 0U;
}

bool flasherBusStreamWanted(uint8_t busId) {
    // P-Bus sessions no longer request the full 500 kbps raw stream: the C6 forwards every diagnostic
    // response ID (0x640..0x65F, 0x7E8..0x7EF, UUDT 0x5xx, learned tx+0x400) on a dedicated HIGH_PRIO
    // ICM_MSG_CAN_FRAME fast path while Flash-Safe is active. The raw P-Bus firehose previously saturated
    // the 24-slot UART high queue (C6_1 -> C6_2 relay -> S3) and silently dropped the 0x645 replies.
    const uint8_t b = g_sessionBus.load(std::memory_order_acquire);
    return b != 0U && b == busId && busId == ICM_BUS_IBUS;
}

void flasherOnCanRecord(const CanLogRecord& rec) {
    IsoTpFlashTransport* t = g_activeTransport.load(std::memory_order_acquire);
    if (!t) return;
    if ((rec.flags & (ICM_CAN_FLAG_SELF_TX | ICM_CAN_FLAG_SYNTH_TEST | ICM_CAN_FLAG_SLCAN_INJ)) != 0U) return;
    t->onRxFrame(rec.bus_id, rec.can_id, rec.data, rec.dlc);
}

void flasherOnCanTxAck(const IcmCanTxAckPayload& ack) {
    if ((ack.ticket & kTicketMask) != kTicketBase) return;   // not ours (e.g. Tech 2 CANdi)
    IsoTpFlashTransport* t = g_activeTransport.load(std::memory_order_acquire);
    if (t) t->onTxAck(ack.ticket, ack.tx_ok != 0U);
}

void flasherOnBitrateReply(const uint8_t* payload, uint8_t len) {
    if (!payload || len != sizeof(IcmCanBitratePayload)) return;
    QueueHandle_t q = g_bitrateReplyQ.load(std::memory_order_acquire);
    if (!q) return;
    IcmCanBitratePayload r{};
    memcpy(&r, payload, sizeof(r));
    if (r.action != ICM_BITRATE_ACT_REPLY) return;
    xQueueSend(q, &r, 0);
}

void flasherServiceUart(IcmRouter& router) {
    QueueHandle_t q = g_uartTxQ.load(std::memory_order_acquire);
    if (!q) return;
    FlasherUartPkt pkt;
    for (uint8_t n = 0; n < 12U; n++) {
        if (xQueuePeek(q, &pkt, 0) != pdTRUE) break;
        if (!router.send(pkt.dst, pkt.msgType, ICM_FLAG_HIGH_PRIO, pkt.payload, pkt.len)) {
            break;   // bridge TX queue full: retry on the next loop (frame stays queued, order kept)
        }
        xQueueReceive(q, &pkt, 0);
    }
}

// =============================================================================
// C6 bridge port
// =============================================================================
C6BridgeCanPort& flasherC6Port() {
    static C6BridgeCanPort s_port;
    return s_port;
}

bool C6BridgeCanPort::beginSession(uint8_t busId, String& err) {
    if (busId != ICM_BUS_PBUS && busId != ICM_BUS_IBUS) { err = "unsupported bus"; return false; }
    if (isFlashSafeActive()) { err = "USB passthrough active - close it first"; return false; }
    if (!uartTxQ() || !bitrateReplyQ()) { err = "queue alloc failed"; return false; }
    readSnapshot(s_portSnap);
    if (!s_portSnap.c2LinkOk) { err = "C6 I-Bus/relay node (c6_ibus_rtc) offline"; return false; }
    if (busId == ICM_BUS_PBUS && !s_portSnap.c1LinkOk) { err = "C6 P-Bus node (c6_pbus_hpd) offline"; return false; }
    uint8_t expected = 0U;
    if (!g_sessionBus.compare_exchange_strong(expected, busId)) { err = "another flasher session holds the bus"; return false; }
    return true;
}

void C6BridgeCanPort::endSession() {
    icm2CoexistSetSwcanHighSpeed(false);
    g_sessionBus.store(0U, std::memory_order_release);
}

bool C6BridgeCanPort::sendFrame(uint8_t busId, uint16_t canId, const uint8_t* data, uint8_t dlc, uint32_t ticket) {
    return sendFrameEx(busId, canId, data, dlc, ticket, 0U);
}

bool C6BridgeCanPort::sendFrameEx(uint8_t busId, uint16_t canId, const uint8_t* data, uint8_t dlc,
                                  uint32_t ticket, uint8_t extraFlags) {
    QueueHandle_t q = uartTxQ();
    if (!q) return false;
    if (busId == ICM_BUS_IBUS && (canId == 0x247U || canId == 0x101U)) {
        icm2CoexistTeeToolIbusTx(canId, (dlc > 8U) ? 8U : dlc, data);
    }
    IcmCanFramePayload f{};
    f.bus_id      = busId;
    f.frame_flags = static_cast<uint8_t>(ICM_CAN_FLAG_SLCAN_INJ | ICM_CAN_FLAG_TX_ACK_REQ | extraFlags);
    f.can_id      = static_cast<uint16_t>(canId & 0x7FFU);
    f.ts_ms       = ticket;
    f.dlc         = (dlc > 8U) ? 8U : dlc;
    if (data && f.dlc) memcpy(f.data, data, f.dlc);
    FlasherUartPkt pkt{};
    pkt.dst     = nodeForBus(busId);
    pkt.msgType = ICM_MSG_CAN_FRAME;
    pkt.len     = sizeof(f);
    memcpy(pkt.payload, &f, sizeof(f));
    return xQueueSend(q, &pkt, pdMS_TO_TICKS(50)) == pdTRUE;
}

bool C6BridgeCanPort::setBitrate(uint8_t busId, uint32_t bps, bool restoreNominal, uint32_t timeoutMs, String& err) {
    static uint8_t s_seq = 0;
    QueueHandle_t tx = uartTxQ();
    QueueHandle_t rq = bitrateReplyQ();
    if (!tx || !rq) { err = "queue alloc failed"; return false; }
    if (busId == ICM_BUS_IBUS && !restoreNominal && bps >= 40000UL) {
        icm2CoexistSetSwcanHighSpeed(true);
    }
    xQueueReset(rq);
    IcmCanBitratePayload req{};
    req.bus_id  = busId;
    req.action  = restoreNominal ? ICM_BITRATE_ACT_RESTORE : ICM_BITRATE_ACT_SET;
    req.seq     = ++s_seq;
    req.bitrate = bps;
    FlasherUartPkt pkt{};
    pkt.dst     = nodeForBus(busId);
    pkt.msgType = ICM_MSG_CAN_BITRATE;
    pkt.len     = sizeof(req);
    memcpy(pkt.payload, &req, sizeof(req));
    if (xQueueSend(tx, &pkt, pdMS_TO_TICKS(50)) != pdTRUE) { err = "UART queue full"; return false; }

    const uint32_t t0 = millis();
    IcmCanBitratePayload r{};
    while ((millis() - t0) < timeoutMs) {
        if (xQueueReceive(rq, &r, pdMS_TO_TICKS(10)) == pdTRUE) {
            if (r.seq != req.seq || r.bus_id != busId) continue;
            if (r.status != ICM_BITRATE_ST_OK) {
                char tmp[80];
                snprintf(tmp, sizeof(tmp), "C6 bitrate %lu rejected (status %u, active %lu)",
                         static_cast<unsigned long>(bps), static_cast<unsigned>(r.status),
                         static_cast<unsigned long>(r.bitrate));
                err = tmp;
                return false;
            }
            if (!restoreNominal && r.bitrate != bps) {
                err = "C6 reported unexpected bitrate";
                return false;
            }
            if (busId == ICM_BUS_IBUS && (restoreNominal || r.bitrate < 40000UL)) {
                icm2CoexistSetSwcanHighSpeed(false);
            }
            return true;
        }
    }
    err = "no C6 bitrate reply (old C6 firmware?)";
    return false;
}

// =============================================================================
// IsoTpFlashTransport
// =============================================================================
bool IsoTpFlashTransport::begin(const FlashTransportConfig& cfg, FlashCanPort* port, FlashSessionLog* log, String& err) {
    if (active_) end();
    if (!port) { err = "no CAN port"; return false; }
    if (cfg.busId != ICM_BUS_PBUS && cfg.busId != ICM_BUS_IBUS) { err = "unsupported bus"; return false; }
    if (cfg.txId > 0x7FFU || cfg.rxId > 0x7FFU || (cfg.hasFuncId && cfg.funcId > 0x7FFU)) {
        err = "29-bit CAN IDs are not supported by the C6 bridge";
        return false;
    }
    if (!rxQ_) {
        rxQ_ = xQueueCreate(FLASHER_RX_QUEUE_DEPTH, sizeof(FlashCanFrame));
        if (!rxQ_) { err = "RX queue alloc failed"; return false; }
    }
    cfg_             = cfg;
    if (cfg_.txWindow == 0U) cfg_.txWindow = 1U;
    if (cfg_.p2Ms == 0U) cfg_.p2Ms = FLASHER_P2_DEFAULT_MS;
    if (cfg_.p2StarMs < cfg_.p2Ms) cfg_.p2StarMs = cfg_.p2Ms;
    port_            = port;
    log_             = log;
    abort_           = false;
    bitrateSwitched_ = false;
    tpEnabled_       = false;
    inMultiFrame_    = false;
    lastRxDoneMs_    = 0;
    lastNrc_         = 0;
    lastPending_     = 0;
    lastBusyRetries_ = 0;
    txFrames_ = rxFrames_ = 0;
    rxDrops_         = 0;
    busTrafficSeen_  = 0;
    txSent_          = 0;
    txAcked_         = 0;
    txAckFails_      = 0;
    for (uint8_t i = 0; i < 4U; i++) {
        foreignIds_[i] = 0U;
        foreignCnt_[i] = 0U;
    }
    epoch_ = static_cast<uint8_t>(epoch_ + 1U);
    xQueueReset(rxQ_);

    if (cfg_.manageSession && !port_->beginSession(cfg_.busId, err)) return false;
    active_ = true;
    g_activeTransport.store(this, std::memory_order_release);
    if (log_) {
        log_->log("TP begin bus=%s tx=0x%03X rx=0x%03X func=%s0x%03X nominal=%lu prog=%lu P2=%lu P2*=%lu",
                  cfg_.busId == ICM_BUS_IBUS ? "I-BUS" : "P-BUS", cfg_.txId, cfg_.rxId,
                  cfg_.hasFuncId ? "" : "(none)", cfg_.funcId, static_cast<unsigned long>(cfg_.nominalBitrate),
                  static_cast<unsigned long>(cfg_.progBitrate), static_cast<unsigned long>(cfg_.p2Ms),
                  static_cast<unsigned long>(cfg_.p2StarMs));
    }
    if (cfg_.manageSession) {
        // Let the heartbeat (FLASH_SAFE + STREAM_*) reach the C6s and peers go quiet.
        const uint32_t t0 = millis();
        while ((millis() - t0) < FLASHER_BUS_SETTLE_MS) {
            waitTick();
            vTaskDelay(pdMS_TO_TICKS(kWaitSliceMs));
        }
        flushRx();
    }
    return true;
}

void IsoTpFlashTransport::end() {
    if (!active_) return;
    tpEnabled_ = false;
    if (bitrateSwitched_) {
        String e;
        if (!restoreNominalBitrate(e) && log_) log_->log("TP restore bitrate FAILED: %s", e.c_str());
    }
    // Let queued frames drain before the session releases the bus.
    waitTxCredit(1U, FLASHER_TX_ACK_TIMEOUT_MS);
    IsoTpFlashTransport* self = this;
    g_activeTransport.compare_exchange_strong(self, nullptr, std::memory_order_acq_rel);   // only detach ourselves
    active_ = false;
    if (cfg_.manageSession && port_) port_->endSession();
    if (log_) {
        logForeignResponders("session");
        log_->log("TP end tx=%lu rx=%lu rxDrops=%lu ackFails=%lu", static_cast<unsigned long>(txFrames_),
                  static_cast<unsigned long>(rxFrames_), static_cast<unsigned long>(rxDrops_),
                  static_cast<unsigned long>(txAckFails_));
    }
}

void IsoTpFlashTransport::onRxFrame(uint8_t busId, uint16_t canId, const uint8_t* data, uint8_t dlc) {
    if (!active_ || !rxQ_ || busId != cfg_.busId || !data) return;
    busTrafficSeen_ = busTrafficSeen_ + 1U;
    if (canId != cfg_.rxId) {
        // Silently ignore sibling ECU replies to functional $28 (0x68), $20 (0x60), $3E (0x7E), and $A5 (0xE5) broadcasts.
        const uint8_t sfLen = ((data[0] & 0xF0U) == 0x00U) ? (data[0] & 0x0FU) : 0U;
        const bool isBroadcastReply =
            (dlc >= 2U && sfLen >= 1U && sfLen <= 2U &&
             (data[1] == 0x68U || data[1] == 0x60U || data[1] == 0x7EU || data[1] == 0xE5U)) ||
            (dlc >= 4U && sfLen == 3U && data[1] == 0x7FU &&
             (data[2] == 0x28U || data[2] == 0x20U || data[2] == 0x3EU || data[2] == 0xA5U));
        if (!isBroadcastReply) {
            noteForeignResponder(canId);
        }
        return;
    }
    FlashCanFrame f{};
    f.id  = canId;
    f.dlc = (dlc > 8U) ? 8U : dlc;
    memcpy(f.data, data, f.dlc);
    if (xQueueSend(rxQ_, &f, 0) != pdTRUE) rxDrops_ = rxDrops_ + 1U;
}

void IsoTpFlashTransport::onTxAck(uint32_t ticket, bool ok) {
    if (((ticket >> 16) & 0xFFU) != epoch_) return;   // late ACK from a previous session
    txAcked_ = txAcked_ + 1U;
    if (!ok) txAckFails_ = txAckFails_ + 1U;
}

void IsoTpFlashTransport::noteForeignResponder(uint16_t canId) {
    // GMLAN diagnostic response ranges only (ignore normal broadcast traffic)
    const bool diagResp = (canId >= 0x640U && canId <= 0x65FU) || (canId >= 0x7E8U && canId <= 0x7EFU) ||
                          (canId >= 0x540U && canId <= 0x55FU) || (canId >= 0x5E8U && canId <= 0x5EFU);
    if (!diagResp) return;
    for (uint8_t i = 0; i < 4U; i++) {
        if (foreignIds_[i] == canId) {
            if (foreignCnt_[i] < 0xFFFFU) foreignCnt_[i] = static_cast<uint16_t>(foreignCnt_[i] + 1U);
            return;
        }
        if (foreignIds_[i] == 0U) {
            foreignIds_[i] = canId;
            foreignCnt_[i] = 1U;
            return;
        }
    }
}

void IsoTpFlashTransport::logForeignResponders(const char* when) {
    if (!log_) return;
    char buf[96];
    size_t w = 0U;
    buf[0] = '\0';
    for (uint8_t i = 0; i < 4U && w + 16U < sizeof(buf); i++) {
        if (foreignIds_[i] == 0U) break;
        w += static_cast<size_t>(snprintf(buf + w, sizeof(buf) - w, "%s0x%03X(x%u)", w ? " " : "",
                                          static_cast<unsigned>(foreignIds_[i]), static_cast<unsigned>(foreignCnt_[i])));
    }
    if (w > 0U) {
        log_->log("TP %s: diag responses from OTHER IDs than rx=0x%03X seen: %s (check manifest rx_id / bus)",
                  when, cfg_.rxId, buf);
    } else if (rxFrames_ == 0U) {
        log_->log("TP %s: no diagnostic response from ANY ECU on %s (module asleep/absent or wrong bus/tx_id 0x%03X)",
                  when, cfg_.busId == ICM_BUS_IBUS ? "I-BUS" : "P-BUS", cfg_.txId);
    }
}

uint32_t IsoTpFlashTransport::stminToUs(uint8_t st) {
    if (st <= 0x7FU) return static_cast<uint32_t>(st) * 1000UL;
    if (st >= 0xF1U && st <= 0xF9U) return static_cast<uint32_t>(st - 0xF0U) * 100UL;
    return 127000UL;   // reserved values -> max (ISO 15765-2)
}

void IsoTpFlashTransport::flushRx() {
    if (rxQ_) xQueueReset(rxQ_);
}

void IsoTpFlashTransport::waitTick() {
    if (port_) port_->idle();
    serviceKeepAlive();
    if (waitHook_) waitHook_(waitHookCtx_);
}

void IsoTpFlashTransport::setTesterPresentEnabled(bool en) {
    tpEnabled_ = en;
    tpLastMs_  = millis() - (en ? static_cast<uint32_t>(cfg_.testerPresentMs) : 0U);  // fire on next tick
}

void IsoTpFlashTransport::serviceKeepAlive() {
    if (!active_ || !tpEnabled_ || cfg_.testerPresentMs == 0U) return;
    const uint32_t now = millis();
    if ((now - tpLastMs_) < cfg_.testerPresentMs) return;
    if (cfg_.functionalTp && cfg_.hasFuncId) {
        tpLastMs_ = now;
        const uint8_t tp = 0x3EU;
        sendFunctional(&tp, 1U);
    } else if (!inMultiFrame_) {
        tpLastMs_ = now;
        const uint8_t sf[2] = {0x01U, 0x3EU};
        sendRaw(cfg_.txId, sf, 2U);
    }
}

bool IsoTpFlashTransport::waitTxCredit(uint32_t maxOutstanding, uint32_t timeoutMs) {
    const uint32_t t0 = millis();
    for (;;) {
        const int32_t outstanding = static_cast<int32_t>(txSent_ - txAcked_);
        if (outstanding < static_cast<int32_t>(maxOutstanding)) break;
        if (txAckFails_ != 0U) return false;
        if ((millis() - t0) >= timeoutMs) return false;
        if (port_) port_->idle();
        if (waitHook_) waitHook_(waitHookCtx_);
        vTaskDelay(1);
    }
    return txAckFails_ == 0U;
}

bool IsoTpFlashTransport::sendRaw(uint16_t canId, const uint8_t* data, uint8_t dlc) {
    uint8_t frame[8];
    uint8_t n = (dlc > 8U) ? 8U : dlc;
    memcpy(frame, data, n);
    if (kIsoTpPadFrames) {
        while (n < 8U) frame[n++] = kIsoTpPadByte;
    }
    const uint32_t ticket = kTicketBase | (static_cast<uint32_t>(epoch_) << 16) | (ticketSeq_++ & 0xFFFFUL);
    txSent_ = txSent_ + 1U;
    if (!port_->sendFrame(cfg_.busId, canId, frame, n, ticket)) {
        txSent_ = txSent_ - 1U;
        return false;
    }
    txFrames_++;
    return true;
}

bool IsoTpFlashTransport::popFrame(FlashCanFrame& f, uint32_t timeoutMs) {
    const uint32_t t0 = millis();
    for (;;) {
        if (abort_) return false;
        if (xQueueReceive(rxQ_, &f, pdMS_TO_TICKS(kWaitSliceMs)) == pdTRUE) {
            rxFrames_++;
            return true;
        }
        waitTick();
        if ((millis() - t0) >= timeoutMs) return false;
    }
}

void IsoTpFlashTransport::sendFlowControl(uint8_t fs, uint8_t bs, uint8_t stmin) {
    const uint8_t fc[3] = {static_cast<uint8_t>(0x30U | (fs & 0x0FU)), bs, stmin};
    sendRaw(cfg_.txId, fc, 3U);
}

bool IsoTpFlashTransport::enforceP3ClientGap() {
    if (lastRxDoneMs_ == 0U) return !abort_;
    const uint32_t minP3Ms = (cfg_.busId == ICM_BUS_IBUS) ? 20UL : 12UL;
    for (;;) {
        if (abort_) return false;
        const uint32_t elapsed = millis() - lastRxDoneMs_;
        if (elapsed >= minP3Ms) return true;
        if (port_) port_->idle();
        if (waitHook_) waitHook_(waitHookCtx_);
        const uint32_t rem = minP3Ms - elapsed;
        vTaskDelay(pdMS_TO_TICKS(rem > 5UL ? 5UL : rem));
    }
}

FlashReqResult IsoTpFlashTransport::sendPayload(const uint8_t* data, size_t len) {
    if (!active_) return FLASH_REQ_TX_FAIL;
    if (!data || len == 0U || len > FLASHER_ISOTP_MAX_PAYLOAD) return FLASH_REQ_PROTOCOL;
    if (abort_) return FLASH_REQ_ABORTED;

    if (len <= 7U) {
        uint8_t sf[8];
        sf[0] = static_cast<uint8_t>(len);
        memcpy(&sf[1], data, len);
        if (!waitTxCredit(cfg_.txWindow, FLASHER_TX_ACK_TIMEOUT_MS) || !sendRaw(cfg_.txId, sf, static_cast<uint8_t>(len + 1U))) {
            return FLASH_REQ_TX_FAIL;
        }
        return waitTxCredit(1U, FLASHER_TX_ACK_TIMEOUT_MS) ? FLASH_REQ_OK : FLASH_REQ_TX_FAIL;
    }

    inMultiFrame_ = true;
    FlashReqResult result = FLASH_REQ_OK;
    uint8_t ff[8];
    ff[0] = static_cast<uint8_t>(0x10U | ((len >> 8) & 0x0FU));
    ff[1] = static_cast<uint8_t>(len & 0xFFU);
    memcpy(&ff[2], data, 6U);
    size_t  off = 6U;
    uint8_t sn  = 1U;
    if (!waitTxCredit(cfg_.txWindow, FLASHER_TX_ACK_TIMEOUT_MS) || !sendRaw(cfg_.txId, ff, 8U)) {
        inMultiFrame_ = false;
        return FLASH_REQ_TX_FAIL;
    }

    while (off < len && result == FLASH_REQ_OK) {
        // ---- wait for FlowControl ----
        uint8_t  bs = 0, st = 0;
        uint8_t  waits = 0;
        bool     cts = false;
        while (!cts) {
            FlashCanFrame f;
            if (!popFrame(f, FLASHER_N_BS_TIMEOUT_MS)) {
                result = abort_ ? FLASH_REQ_ABORTED : FLASH_REQ_TIMEOUT;
                if (log_ && !abort_) log_->log("TP N_Bs timeout (no FlowControl) at %u/%u", (unsigned)off, (unsigned)len);
                break;
            }
            const uint8_t pci = f.data[0] >> 4;
            if (pci == 0x0U && (f.data[0] & 0x0FU) >= 3U && f.data[1] == 0x7FU) {
                lastNrc_ = f.data[3];   // ECU rejected the First Frame outright
                const uint32_t rxMs = millis();
                lastRxDoneMs_ = rxMs ? rxMs : 1UL;
                result = FLASH_REQ_NRC;
                break;
            }
            if (pci != 0x3U) continue;  // not a FlowControl frame -> ignore
            const uint8_t fs = f.data[0] & 0x0FU;
            if (fs == 0x0U) {
                bs = f.data[1];
                st = f.data[2];
                cts = true;
            } else if (fs == 0x1U) {
                if (++waits > FLASHER_FC_WAIT_MAX) { result = FLASH_REQ_TIMEOUT; break; }
            } else {
                if (log_) log_->log("TP FC overflow/abort (FS=%u)", fs);
                result = FLASH_REQ_PROTOCOL;
                break;
            }
        }
        if (result != FLASH_REQ_OK) break;

        // ---- ConsecutiveFrames for this block (Tech 2 + RS-232 CANdi inter-CF floor) ----
        const uint32_t rawStUs = stminToUs(st);
        const uint32_t minCfUs = (cfg_.busId == ICM_BUS_IBUS) ? 5000UL : 1500UL;
        const uint32_t effStUs = (rawStUs >= minCfUs) ? rawStUs : minCfUs;
        uint16_t sentInBlock = 0;
        while (off < len && (bs == 0U || sentInBlock < bs)) {
            if (abort_) { result = FLASH_REQ_ABORTED; break; }
            uint8_t cf[8];
            cf[0] = static_cast<uint8_t>(0x20U | (sn & 0x0FU));
            const size_t n = (len - off) > 7U ? 7U : (len - off);
            memcpy(&cf[1], data + off, n);
            // Previous frame must be ACKed by C6 TWAI, then enforce >= 1.5 ms (P-Bus) / >= 5.0 ms (I-Bus) inter-CF floor.
            const bool ok = waitTxCredit(1U, FLASHER_TX_ACK_TIMEOUT_MS);
            if (ok) {
                const uint32_t tCfUs = micros();
                if (effStUs >= 1000UL) {
                    vTaskDelay(pdMS_TO_TICKS(effStUs / 1000UL));
                }
                const uint32_t elapsedUs = micros() - tCfUs;
                if (elapsedUs < effStUs) {
                    delayMicroseconds(effStUs - elapsedUs);
                }
            }
            if (!ok || !sendRaw(cfg_.txId, cf, static_cast<uint8_t>(n + 1U))) { result = FLASH_REQ_TX_FAIL; break; }
            off += n;
            sn = static_cast<uint8_t>((sn + 1U) & 0x0FU);
            sentInBlock++;
        }
    }
    if (result == FLASH_REQ_OK && !waitTxCredit(1U, FLASHER_TX_ACK_TIMEOUT_MS)) result = FLASH_REQ_TX_FAIL;
    inMultiFrame_ = false;
    return result;
}

FlashReqResult IsoTpFlashTransport::receivePayload(uint8_t* buf, size_t cap, size_t& outLen, uint32_t deadlineMs) {
    outLen = 0;
    for (;;) {
        const uint32_t now = millis();
        if (timeReached(now, deadlineMs)) return FLASH_REQ_TIMEOUT;
        FlashCanFrame f;
        if (!popFrame(f, deadlineMs - now)) return abort_ ? FLASH_REQ_ABORTED : FLASH_REQ_TIMEOUT;
        const uint8_t pci = f.data[0] >> 4;
        if (pci == 0x0U) {
            const uint8_t n = f.data[0] & 0x0FU;
            if (n == 0U || n > 7U || n + 1U > f.dlc) continue;   // invalid / CAN-FD escape
            if (n > cap) return FLASH_REQ_PROTOCOL;
            memcpy(buf, &f.data[1], n);
            outLen = n;
            const uint32_t rxMs = millis();
            lastRxDoneMs_ = rxMs ? rxMs : 1UL;
            return FLASH_REQ_OK;
        }
        if (pci != 0x1U) continue;   // stray CF/FC -> ignore

        // ---- multi-frame response ----
        const size_t total = (static_cast<size_t>(f.data[0] & 0x0FU) << 8) | f.data[1];
        if (total < 8U) continue;
        if (total > cap) {
            sendFlowControl(0x2U, 0U, 0U);   // overflow
            return FLASH_REQ_PROTOCOL;
        }
        memcpy(buf, &f.data[2], 6U);
        size_t  got = 6U;
        uint8_t expectSn = 1U;
        inMultiFrame_ = true;
        sendFlowControl(0x0U, 0U, (cfg_.busId == ICM_BUS_IBUS) ? 5U : 2U);   // CTS, BS=0, STmin=2ms P-Bus / 5ms I-Bus
        while (got < total) {
            FlashCanFrame cf;
            if (!popFrame(cf, FLASHER_N_CR_TIMEOUT_MS)) {
                inMultiFrame_ = false;
                if (log_ && !abort_) log_->log("TP N_Cr timeout at %u/%u", (unsigned)got, (unsigned)total);
                return abort_ ? FLASH_REQ_ABORTED : FLASH_REQ_TIMEOUT;
            }
            if ((cf.data[0] >> 4) != 0x2U) continue;
            if ((cf.data[0] & 0x0FU) != expectSn) {
                inMultiFrame_ = false;
                if (log_) log_->log("TP CF sequence error (got %u, want %u)", cf.data[0] & 0x0FU, expectSn);
                return FLASH_REQ_PROTOCOL;
            }
            const size_t n = (total - got) > 7U ? 7U : (total - got);
            memcpy(buf + got, &cf.data[1], n);
            got += n;
            expectSn = static_cast<uint8_t>((expectSn + 1U) & 0x0FU);
        }
        inMultiFrame_ = false;
        outLen = total;
        const uint32_t rxMs = millis();
        lastRxDoneMs_ = rxMs ? rxMs : 1UL;
        return FLASH_REQ_OK;
    }
}

FlashReqResult IsoTpFlashTransport::awaitResponse(uint8_t sid, uint8_t* resp, size_t respCap, size_t& respLen,
                                                  uint32_t p2Ms, uint32_t p2StarMs) {
    const uint32_t p2    = p2Ms ? p2Ms : cfg_.p2Ms;
    const uint32_t cap   = p2StarMs ? p2StarMs : (cfg_.p2StarMs ? cfg_.p2StarMs : FLASHER_P2_STAR_STEP_MS);
    const uint32_t step  = (cap < FLASHER_P2_STAR_STEP_MS) ? cap : FLASHER_P2_STAR_STEP_MS;
    const uint32_t start = millis();
    const uint32_t maxAt = start + cap + p2;
    uint32_t deadline    = start + p2;
    respLen      = 0;
    lastPending_ = 0;
    for (;;) {
        size_t n = 0;
        const FlashReqResult r = receivePayload(resp, respCap, n, deadline);
        if (r != FLASH_REQ_OK) {
            if (r == FLASH_REQ_TIMEOUT && log_) {
                log_->log("TP timeout waiting for SID 0x%02X (%lu ms, %u pending)", sid,
                          static_cast<unsigned long>(millis() - start), lastPending_);
                logForeignResponders("timeout");
            }
            return r;
        }
        if (n >= 3U && resp[0] == 0x7FU && resp[1] == sid) {
            if (resp[2] == 0x78U) {
                lastPending_++;
                const uint32_t now = millis();
                if (timeReached(now, maxAt)) {
                    if (log_) {
                        log_->log("TP 0x%02X ResponsePending cap %lu ms exceeded",
                                  sid, static_cast<unsigned long>(cap));
                    }
                    return FLASH_REQ_TIMEOUT;
                }
                deadline = now + step;
                if (timeReached(deadline, maxAt)) deadline = maxAt;
                continue;
            }
            lastNrc_ = resp[2];
            respLen  = n;
            if (log_) log_->log("TP NRC 0x%02X for SID 0x%02X (%s)", lastNrc_, sid, flasherNrcStr(lastNrc_));
            return FLASH_REQ_NRC;
        }
        if (n >= 1U && resp[0] == static_cast<uint8_t>(sid + 0x40U)) {
            respLen = n;
            return FLASH_REQ_OK;
        }
        // Unrelated response (e.g. 0x7E TesterPresent, other SID) -> keep waiting, same deadline.
    }
}

FlashReqResult IsoTpFlashTransport::request(const uint8_t* req, size_t reqLen, uint8_t* resp, size_t respCap,
                                            size_t& respLen, uint32_t p2Ms, uint32_t p2StarMs) {
    respLen          = 0;
    lastNrc_         = 0;
    lastBusyRetries_ = 0;
    if (!req || reqLen == 0U || !resp) return FLASH_REQ_PROTOCOL;
    // Never auto-retry SecurityAccess sendKey ($27 <even subfunction>).
    const bool allowBusyRetry = !(req[0] == 0x27U && reqLen >= 2U && (req[1] & 1U) == 0U);
    for (uint8_t retry = 0; ; retry++) {
        if (!enforceP3ClientGap()) return FLASH_REQ_ABORTED;
        lastNrc_ = 0;
        flushRx();
        const FlashReqResult s = sendPayload(req, reqLen);
        if (s != FLASH_REQ_OK) return s;
        const FlashReqResult r = awaitResponse(req[0], resp, respCap, respLen, p2Ms, p2StarMs);
        if (!(allowBusyRetry && r == FLASH_REQ_NRC && lastNrc_ == 0x21U && retry < FLASHER_BUSY_REPEAT_RETRIES)) {
            return r;
        }
        lastBusyRetries_ = static_cast<uint8_t>(retry + 1U);
        if (log_) {
            log_->log("TP SID 0x%02X NRC 0x21 busyRepeatRequest - retry %u/%u after %u ms",
                      req[0], static_cast<unsigned>(lastBusyRetries_),
                      static_cast<unsigned>(FLASHER_BUSY_REPEAT_RETRIES),
                      static_cast<unsigned>(FLASHER_BUSY_REPEAT_DELAY_MS));
        }
        const uint32_t t0 = millis();
        while ((millis() - t0) < FLASHER_BUSY_REPEAT_DELAY_MS) {
            if (abort_) return FLASH_REQ_ABORTED;
            waitTick();
            vTaskDelay(pdMS_TO_TICKS(5));
        }
    }
}

FlashReqResult IsoTpFlashTransport::requestFunctional(const uint8_t* req, uint8_t reqLen, uint8_t* resp, size_t respCap,
                                                      size_t& respLen, uint32_t p2Ms, uint32_t p2StarMs) {
    respLen          = 0;
    lastNrc_         = 0;
    lastBusyRetries_ = 0;
    if (!req || reqLen == 0U || !resp) return FLASH_REQ_PROTOCOL;
    for (uint8_t retry = 0; ; retry++) {
        if (!enforceP3ClientGap()) return FLASH_REQ_ABORTED;
        lastNrc_ = 0;
        flushRx();
        if (!sendFunctional(req, reqLen)) return FLASH_REQ_TX_FAIL;
        const FlashReqResult r = awaitResponse(req[0], resp, respCap, respLen, p2Ms, p2StarMs);
        if (!(r == FLASH_REQ_NRC && lastNrc_ == 0x21U && retry < FLASHER_BUSY_REPEAT_RETRIES)) {
            return r;
        }
        lastBusyRetries_ = static_cast<uint8_t>(retry + 1U);
        if (log_) {
            log_->log("TP func SID 0x%02X NRC 0x21 busyRepeatRequest - retry %u/%u after %u ms",
                      req[0], static_cast<unsigned>(lastBusyRetries_),
                      static_cast<unsigned>(FLASHER_BUSY_REPEAT_RETRIES),
                      static_cast<unsigned>(FLASHER_BUSY_REPEAT_DELAY_MS));
        }
        const uint32_t t0 = millis();
        while ((millis() - t0) < FLASHER_BUSY_REPEAT_DELAY_MS) {
            if (abort_) return FLASH_REQ_ABORTED;
            waitTick();
            vTaskDelay(pdMS_TO_TICKS(5));
        }
    }
}

FlashReqResult IsoTpFlashTransport::sendOnly(const uint8_t* req, size_t reqLen) {
    if (!enforceP3ClientGap()) return FLASH_REQ_ABORTED;
    lastNrc_ = 0;
    flushRx();
    return sendPayload(req, reqLen);
}

bool IsoTpFlashTransport::sendFunctional(const uint8_t* data, uint8_t len) {
    if (!active_ || !cfg_.hasFuncId || !data || len == 0U || len > 6U) return false;
    uint8_t f[8];
    f[0] = kGmlanAllNodesExt;
    f[1] = len;
    memcpy(&f[2], data, len);
    if (!waitTxCredit(cfg_.txWindow, FLASHER_TX_ACK_TIMEOUT_MS)) return false;
    return sendRaw(cfg_.funcId, f, static_cast<uint8_t>(len + 2U));
}

bool IsoTpFlashTransport::flushTx(uint32_t timeoutMs) {
    if (!active_) return false;
    return waitTxCredit(1U, timeoutMs);
}

void IsoTpFlashTransport::drainRx(uint32_t durationMs) {
    const uint32_t t0 = millis();
    FlashCanFrame drop{};
    while ((millis() - t0) < durationMs) {
        if (rxQ_) {
            while (xQueueReceive(rxQ_, &drop, 0) == pdTRUE) {}
        }
        if (port_) port_->idle();
        if (waitHook_) waitHook_(waitHookCtx_);
        vTaskDelay(pdMS_TO_TICKS(kWaitSliceMs));
    }
    if (rxQ_) {
        while (xQueueReceive(rxQ_, &drop, 0) == pdTRUE) {}
    }
}

bool IsoTpFlashTransport::sendIbusHvWakeup() {
    if (!active_ || !port_ || cfg_.busId != ICM_BUS_IBUS) return false;
    if (!waitTxCredit(cfg_.txWindow, FLASHER_TX_ACK_TIMEOUT_MS)) return false;
    const uint32_t ticket = kTicketBase | (static_cast<uint32_t>(epoch_) << 16) | (ticketSeq_++ & 0xFFFFUL);
    txSent_ = txSent_ + 1U;
    const uint8_t flags = static_cast<uint8_t>(ICM_CAN_FLAG_HV_WAKE | ICM_CAN_FLAG_HV_SKIP_IF_AWAKE);
    if (!port_->sendFrameEx(ICM_BUS_IBUS, 0x100U, nullptr, 0U, ticket, flags)) {
        txSent_ = txSent_ - 1U;
        return false;
    }
    txFrames_++;
    return waitTxCredit(1U, FLASHER_TX_ACK_TIMEOUT_MS);
}

FlashReqResult IsoTpFlashTransport::checkNoNegative(uint8_t sid, uint32_t windowMs) {
    uint8_t buf[16];
    const uint32_t deadline = millis() + windowMs;
    for (;;) {
        size_t n = 0;
        const FlashReqResult r = receivePayload(buf, sizeof(buf), n, deadline);
        if (r == FLASH_REQ_TIMEOUT) return FLASH_REQ_OK;
        if (r == FLASH_REQ_ABORTED) return r;
        if (r == FLASH_REQ_OK && n >= 3U && buf[0] == 0x7FU && buf[1] == sid && buf[2] != 0x78U) {
            lastNrc_ = buf[2];
            return FLASH_REQ_NRC;
        }
    }
}

bool IsoTpFlashTransport::switchBitrate(uint32_t bps, String& err) {
    if (!active_ || !port_) { err = "transport inactive"; return false; }
    waitTxCredit(1U, FLASHER_TX_ACK_TIMEOUT_MS);   // never switch with frames still in flight
    if (!port_->setBitrate(cfg_.busId, bps, false, 1000U, err)) {
        if (log_) log_->log("TP bitrate -> %lu FAILED: %s", static_cast<unsigned long>(bps), err.c_str());
        return false;
    }
    bitrateSwitched_ = (bps != cfg_.nominalBitrate);
    if (log_) log_->log("TP bitrate -> %lu OK", static_cast<unsigned long>(bps));
    return true;
}

bool IsoTpFlashTransport::restoreNominalBitrate(String& err) {
    if (!port_) { err = "no port"; return false; }
    waitTxCredit(1U, FLASHER_TX_ACK_TIMEOUT_MS);
    bool ok = false;
    for (uint8_t attempt = 0; attempt < 3U && !ok; attempt++) {
        ok = port_->setBitrate(cfg_.busId, cfg_.nominalBitrate, true, 1000U, err);
    }
    if (ok) bitrateSwitched_ = false;
    if (log_) log_->log("TP bitrate restore %lu %s", static_cast<unsigned long>(cfg_.nominalBitrate), ok ? "OK" : "FAILED");
    return ok;
}

// =============================================================================
// Mock-ECU loopback self-test
// =============================================================================
namespace {

constexpr uint16_t kMockTx   = 0x245U;
constexpr uint16_t kMockRx   = 0x645U;
constexpr uint16_t kMockFunc = 0x101U;

class MockEcuPort : public FlashCanPort {
public:
    IsoTpFlashTransport* tp = nullptr;

    // ECU-side configuration
    uint8_t  fcBs      = 4U;     // forces several FlowControl rounds per 0x36 block
    uint8_t  fcStmin   = 1U;     // 1 ms -> exercises the STmin pacing path
    uint8_t  pending36 = 2U;     // 0x78 count before the positive 0x76
    uint32_t pendingGapMs = 150U;
    bool     spam34Pending = false;
    uint8_t  busy21Remaining = 0U;
    uint8_t  seed27Hi  = 0x12U;
    uint8_t  seed27Lo  = 0x34U;
    uint8_t  secKeyNrc = 0U;     // non-zero -> $27 sendKey returns NRC (tests no-retry)

    // Observations
    uint32_t rxReqCount     = 0;
    bool     last36Ok       = false;
    size_t   last36Len      = 0;
    bool     last36ExecOk   = false;
    bool     last34Ok       = false;
    bool     a503Seen       = false;
    uint32_t secKeyCount    = 0;
    uint8_t  lastFf[8]      = {0};
    uint32_t ffCount        = 0;
    uint8_t  lastFunc[8]    = {0};
    uint32_t funcCount      = 0;
    uint32_t fcSeenFromTester = 0;
    uint32_t bitrate        = 500000UL;
    const uint8_t* expect36Data = nullptr;
    size_t   expect36DataLen = 0;
    uint32_t expect36Addr    = 0;
    uint32_t expect34Size    = 0;

    bool beginSession(uint8_t, String&) override { return true; }
    void endSession() override {}
    bool setBitrate(uint8_t, uint32_t bps, bool restore, uint32_t, String&) override {
        bitrate = restore ? 500000UL : bps;
        return true;
    }

    bool sendFrame(uint8_t busId, uint16_t canId, const uint8_t* d, uint8_t dlc, uint32_t ticket) override {
        tp->onTxAck(ticket, true);
        if (canId == kMockFunc) {
            memcpy(lastFunc, d, dlc > 8U ? 8U : dlc);
            funcCount++;
            return true;
        }
        if (canId != kMockTx || dlc < 1U) return true;
        const uint8_t pci = d[0] >> 4;
        if (pci == 0x0U) {                       // SF request
            const uint8_t n = d[0] & 0x0FU;
            memcpy(rx_, &d[1], n);
            process(rx_, n);
        } else if (pci == 0x1U) {                // FF request
            memcpy(lastFf, d, dlc > 8U ? 8U : dlc);
            ffCount++;
            rxTotal_ = (static_cast<size_t>(d[0] & 0x0FU) << 8) | d[1];
            memcpy(rx_, &d[2], 6U);
            rxGot_ = 6U; rxSn_ = 1U; cfSinceFc_ = 0;
            emitFc();
        } else if (pci == 0x2U) {                // CF request
            if ((d[0] & 0x0FU) != rxSn_) { rxTotal_ = 0; return true; }
            const size_t n = (rxTotal_ - rxGot_) > 7U ? 7U : (rxTotal_ - rxGot_);
            memcpy(rx_ + rxGot_, &d[1], n);
            rxGot_ += n;
            rxSn_ = static_cast<uint8_t>((rxSn_ + 1U) & 0x0FU);
            cfSinceFc_++;
            if (rxGot_ >= rxTotal_) {
                process(rx_, rxTotal_);
            } else if (fcBs != 0U && cfSinceFc_ >= fcBs) {
                cfSinceFc_ = 0;
                emitFc();
            }
        } else if (pci == 0x3U) {                // tester FC for our multi-frame response
            fcSeenFromTester++;
            flushEcuCfs();
        }
        (void)busId;
        return true;
    }

    void idle() override {
        const uint32_t now = millis();
        for (auto& s : sched_) {
            if (s.used && static_cast<int32_t>(now - s.dueMs) >= 0) {
                s.used = false;
                ecuSend(s.data, s.len);
            }
        }
    }

    void clearSchedule() { for (auto& s : sched_) s.used = false; }

private:
    struct Sched { bool used; uint32_t dueMs; uint8_t len; uint8_t data[8]; };
    Sched   sched_[12] = {};
    uint8_t rx_[1100]  = {};
    size_t  rxTotal_ = 0, rxGot_ = 0;
    uint8_t rxSn_ = 1, cfSinceFc_ = 0;
    uint8_t ecuTx_[300] = {};
    size_t  ecuTxLen_ = 0, ecuTxOff_ = 0;
    uint8_t ecuSn_ = 1;

    void push(const uint8_t* f) { tp->onRxFrame(ICM_BUS_PBUS, kMockRx, f, 8U); }
    void emitFc() { const uint8_t fc[8] = {0x30U, fcBs, fcStmin, 0, 0, 0, 0, 0}; push(fc); }

    void schedule(uint32_t delayMs, const uint8_t* d, uint8_t len) {
        for (auto& s : sched_) {
            if (!s.used) { s.used = true; s.dueMs = millis() + delayMs; s.len = len; memcpy(s.data, d, len); return; }
        }
    }

    void ecuSend(const uint8_t* p, size_t n) {
        uint8_t f[8] = {0};
        if (n <= 7U) {
            f[0] = static_cast<uint8_t>(n);
            memcpy(&f[1], p, n);
            push(f);
            return;
        }
        memcpy(ecuTx_, p, n);
        ecuTxLen_ = n; ecuTxOff_ = 6U; ecuSn_ = 1U;
        f[0] = static_cast<uint8_t>(0x10U | ((n >> 8) & 0x0FU));
        f[1] = static_cast<uint8_t>(n & 0xFFU);
        memcpy(&f[2], p, 6U);
        push(f);
    }

    void flushEcuCfs() {
        while (ecuTxOff_ < ecuTxLen_) {
            uint8_t f[8] = {0};
            f[0] = static_cast<uint8_t>(0x20U | ecuSn_);
            const size_t n = (ecuTxLen_ - ecuTxOff_) > 7U ? 7U : (ecuTxLen_ - ecuTxOff_);
            memcpy(&f[1], ecuTx_ + ecuTxOff_, n);
            push(f);
            ecuTxOff_ += n;
            ecuSn_ = static_cast<uint8_t>((ecuSn_ + 1U) & 0x0FU);
        }
        ecuTxLen_ = 0;
    }

    void process(const uint8_t* req, size_t n) {
        rxReqCount++;
        switch (req[0]) {
            case 0x1A: {   // multi-frame positive response (VIN)
                static const char kVin[] = "YS3FH49Y061000000";
                uint8_t r[2 + 17];
                r[0] = 0x5AU; r[1] = req[1];
                memcpy(&r[2], kVin, 17);
                ecuSend(r, sizeof(r));
                break;
            }
            case 0x36: {   // TransferData: verify 4B addr framing ($00 data or $80 exec)
                last36Len = n;
                if (n == 6U && req[1] == 0x80U) {
                    const uint32_t a = (static_cast<uint32_t>(req[2]) << 24) |
                                       (static_cast<uint32_t>(req[3]) << 16) |
                                       (static_cast<uint32_t>(req[4]) << 8) | req[5];
                    last36ExecOk = (a == expect36Addr);
                    const uint8_t pos[1] = {0x76U};
                    ecuSend(pos, 1U);
                    break;
                }
                last36Ok = false;
                if (expect36Data && n == 6U + expect36DataLen && req[1] == 0x00U) {
                    const uint32_t a = (static_cast<uint32_t>(req[2]) << 24) |
                                       (static_cast<uint32_t>(req[3]) << 16) |
                                       (static_cast<uint32_t>(req[4]) << 8) | req[5];
                    last36Ok = (a == expect36Addr) && memcmp(&req[6], expect36Data, expect36DataLen) == 0;
                }
                const uint8_t pend[3] = {0x7FU, 0x36U, 0x78U};
                for (uint8_t i = 0; i < pending36; i++) {
                    if (i == 0U) ecuSend(pend, 3U); else schedule(pendingGapMs * i, pend, 3U);
                }
                const uint8_t pos[1] = {0x76U};
                schedule(pendingGapMs * pending36, pos, 1U);
                break;
            }
            case 0x34: {   // RequestDownload (6B: 34 00 sz3..0) or 0x78 spam test
                if (spam34Pending) {
                    const uint8_t pend[3] = {0x7FU, 0x34U, 0x78U};
                    ecuSend(pend, 3U);
                    for (uint8_t i = 1; i < 12U; i++) schedule(60U * i, pend, 3U);
                } else {
                    const uint32_t sz = (n == 6U)
                                            ? ((static_cast<uint32_t>(req[2]) << 24) |
                                               (static_cast<uint32_t>(req[3]) << 16) |
                                               (static_cast<uint32_t>(req[4]) << 8) | req[5])
                                            : 0UL;
                    last34Ok = (n == 6U && req[1] == 0x00U && sz == expect34Size);
                    const uint8_t pos[1] = {0x74U};
                    ecuSend(pos, 1U);
                }
                break;
            }
            case 0x23: {   // ReadMemoryByAddress: 6B [23][addr3][00][len<=0x40] -> 63 + addr3 + pattern
                if (n != 6U || req[4] != 0x00U || req[5] == 0U || req[5] > 0x40U) {
                    const uint8_t nrc[3] = {0x7FU, 0x23U, 0x31U};
                    ecuSend(nrc, 3U);
                    break;
                }
                const uint32_t a = (static_cast<uint32_t>(req[1]) << 16) |
                                   (static_cast<uint32_t>(req[2]) << 8) | req[3];
                const size_t m = req[5];
                uint8_t r[4 + 64];
                r[0] = 0x63U; r[1] = req[1]; r[2] = req[2]; r[3] = req[3];
                for (size_t i = 0; i < m; i++) r[4 + i] = static_cast<uint8_t>((a + i) ^ 0xA5U);
                ecuSend(r, 4U + m);
                break;
            }
            case 0xA5: {   // ProgrammingMode: $01/$02 -> $E5, $03 tx-only (no reply)
                if (n >= 2U && (req[1] == 0x01U || req[1] == 0x02U)) {
                    const uint8_t pos[1] = {0xE5U};
                    ecuSend(pos, 1U);
                } else if (n >= 2U && req[1] == 0x03U) {
                    a503Seen = true;
                }
                break;
            }
            case 0x20: {   // ReturnToNormalMode -> 0x60
                const uint8_t pos[1] = {0x60U};
                ecuSend(pos, 1U);
                break;
            }
            case 0xA2: {   // ReportProgrammedState -> 0xE2 0x00 (fully programmed)
                const uint8_t pos[2] = {0xE2U, 0x00U};
                ecuSend(pos, 2U);
                break;
            }
            case 0x2E: {   // BusyRepeatRequest ($21) retry test
                if (busy21Remaining > 0U) {
                    busy21Remaining--;
                    const uint8_t nrc[3] = {0x7FU, 0x2EU, 0x21U};
                    ecuSend(nrc, 3U);
                } else {
                    const uint8_t pos[2] = {0x6EU, static_cast<uint8_t>(n >= 2U ? req[1] : 0x00U)};
                    ecuSend(pos, 2U);
                }
                break;
            }
            case 0x27: {   // SecurityAccess seed / sendKey
                if (n >= 2U && (req[1] & 1U) != 0U) {
                    const uint8_t pos[4] = {0x67U, req[1], seed27Hi, seed27Lo};
                    ecuSend(pos, 4U);
                } else if (n >= 2U) {
                    secKeyCount++;
                    if (secKeyNrc != 0U) {
                        const uint8_t nrc[3] = {0x7FU, 0x27U, secKeyNrc};
                        ecuSend(nrc, 3U);
                    } else {
                        const uint8_t pos[2] = {0x67U, req[1]};
                        ecuSend(pos, 2U);
                    }
                }
                break;
            }
            case 0x31: {   // negative response
                const uint8_t nrc[3] = {0x7FU, 0x31U, 0x31U};
                ecuSend(nrc, 3U);
                break;
            }
            default:       // ignore (timeout test)
                break;
        }
    }
};

} // namespace

bool flasherRunTransportSelfTest(Print& out) {
    uint16_t pass = 0, fail = 0;
    auto check = [&](bool ok, const char* name, const String& detail) {
        if (ok) pass++; else fail++;
        out.printf("[FLASHER]   %-46s %s%s%s\n", name, ok ? "PASS" : "FAIL", detail.length() ? "  " : "", detail.c_str());
    };
    out.println("\n[FLASHER] ===== ISO-TP / GMLAN mock-ECU loopback =====");
    if (flasherBusSessionActive()) {
        out.println("[FLASHER] a real flasher session is active - test skipped");
        return false;
    }

    static IsoTpFlashTransport s_tp;
    static MockEcuPort         s_mock;
    s_mock = MockEcuPort();
    s_mock.tp = &s_tp;

    FlashTransportConfig cfg;
    cfg.busId         = ICM_BUS_PBUS;
    cfg.txId          = kMockTx;
    cfg.rxId          = kMockRx;
    cfg.funcId        = kMockFunc;
    cfg.hasFuncId     = true;
    cfg.p2Ms          = 100U;
    cfg.p2StarMs      = 1000U;
    cfg.testerPresentMs = 0U;
    cfg.manageSession = false;      // never touch the real bus / heartbeat gates
    String err;
    if (!s_tp.begin(cfg, &s_mock, nullptr, err)) {
        check(false, "transport begin", err);
        return false;
    }
    // begin() registered s_tp as the active transport; detach it so real UART RX can't leak in.
    g_activeTransport.store(nullptr, std::memory_order_release);

    uint8_t* resp = static_cast<uint8_t*>(malloc(512));
    uint8_t* req  = static_cast<uint8_t*>(malloc(512));
    if (!resp || !req) {
        free(resp); free(req);
        s_tp.end();
        check(false, "alloc", String());
        return false;
    }
    size_t rl = 0;
    char d[96];

    // 1. Multi-frame RESPONSE (FF + tester FC + CFs)
    {
        const uint8_t r1a[2] = {0x1AU, 0x90U};
        const FlashReqResult r = s_tp.request(r1a, 2, resp, 512, rl);
        const bool ok = r == FLASH_REQ_OK && rl == 19U && resp[0] == 0x5AU && memcmp(&resp[2], "YS3FH49Y061000000", 17) == 0 &&
                        s_mock.fcSeenFromTester == 1U;
        snprintf(d, sizeof(d), "%s len=%u fc=%lu", flasherReqResultStr(r), (unsigned)rl, (unsigned long)s_mock.fcSeenFromTester);
        check(ok, "0x1A multi-frame response reassembly", d);
    }

    // 2. 256-byte 0x36 multi-frame REQUEST (262B -> FF [11 06 ...], BS=4, STmin=1) + 2x 0x78
    {
        uint8_t data[256];
        for (size_t i = 0; i < sizeof(data); i++) data[i] = static_cast<uint8_t>((i * 7U) ^ 0x3CU);
        const size_t n = GmlanFlashEngine::buildTransferDataRequest(0x0D0100UL, data, sizeof(data), req, 512);
        s_mock.expect36Data = data; s_mock.expect36DataLen = sizeof(data); s_mock.expect36Addr = 0x0D0100UL;
        const uint32_t t0 = millis();
        const uint32_t tx0 = s_tp.txFrames();
        const FlashReqResult r = s_tp.request(req, n, resp, 512, rl);
        const uint32_t dt = millis() - t0;
        const uint32_t frames = s_tp.txFrames() - tx0;
        const bool ffOk = s_mock.ffCount == 1U && s_mock.lastFf[0] == 0x11U && s_mock.lastFf[1] == 0x06U &&
                          s_mock.lastFf[2] == 0x36U && s_mock.lastFf[3] == 0x00U;
        const bool ok = r == FLASH_REQ_OK && rl == 1U && resp[0] == 0x76U && s_mock.last36Ok &&
                        s_mock.last36Len == 262U && ffOk && s_tp.lastPendingCount() == 2U && frames == 38U && dt >= 250U;
        snprintf(d, sizeof(d), "%s len=%u ff=%02X%02X frames=%lu pend=%u", flasherReqResultStr(r),
                 (unsigned)s_mock.last36Len, s_mock.lastFf[0], s_mock.lastFf[1],
                 (unsigned long)frames, s_tp.lastPendingCount());
        check(ok, "0x36 262B block (FF 11 06) + 0x78", d);
        s_mock.clearSchedule();
    }

    // 3. $34 RequestDownload (4B size) + $36 $80 execute (4B addr)
    {
        s_mock.spam34Pending = false;
        s_mock.expect34Size = 0x02BE00UL;
        const size_t n34 = GmlanFlashEngine::buildRequestDownloadRequest(0x0D0000UL, 0x02BE00UL, req, 512);
        const FlashReqResult r34 = s_tp.request(req, n34, resp, 512, rl);
        const bool ok34 = n34 == 6U && r34 == FLASH_REQ_OK && rl == 1U && resp[0] == 0x74U && s_mock.last34Ok;
        check(ok34, "$34 RequestDownload (6B) -> 0x74", String());

        s_mock.expect36Addr = 0x0C0000UL;
        const size_t nExec = GmlanFlashEngine::buildExecuteRequest(0x0C0000UL, req, 512);
        const FlashReqResult rExec = s_tp.request(req, nExec, resp, 512, rl);
        const bool okExec = nExec == 6U && rExec == FLASH_REQ_OK && rl == 1U && resp[0] == 0x76U && s_mock.last36ExecOk;
        check(okExec, "$36 $80 execute (4B addr) -> 0x76", String());
    }

    // 4. 64-byte chunked 0x23 reassembly with 4-byte ($63 + 3B addr) header stripping
    {
        const bool badSize = GmlanFlashEngine::buildReadMemoryRequest(0x0FC000UL, 65U, req, 512) == 0U;
        uint8_t dump[140];
        const uint32_t base = 0x0FC000UL;
        size_t off = 0;
        bool readOk = badSize;
        while (readOk && off < sizeof(dump)) {
            const uint16_t chunk = (sizeof(dump) - off) > 64U ? 64U : static_cast<uint16_t>(sizeof(dump) - off);
            const size_t n = GmlanFlashEngine::buildReadMemoryRequest(base + off, chunk, req, 512);
            readOk = (n == 6U && req[4] == 0x00U && req[5] == chunk);
            if (!readOk) break;
            const FlashReqResult r = s_tp.request(req, n, resp, 512, rl);
            const uint8_t* stripped = nullptr;
            const size_t got = GmlanFlashEngine::stripReadMemoryHeader(base + off, resp, rl, chunk, stripped);
            readOk = (r == FLASH_REQ_OK && got == chunk && stripped != nullptr);
            if (readOk) {
                memcpy(dump + off, stripped, chunk);
                off += chunk;
            }
        }
        bool patternOk = readOk && (off == sizeof(dump));
        for (size_t i = 0; patternOk && i < sizeof(dump); i++) {
            patternOk = (dump[i] == static_cast<uint8_t>((base + i) ^ 0xA5U));
        }
        snprintf(d, sizeof(d), "%uB stripped", static_cast<unsigned>(off));
        check(patternOk, "0x23 64B chunks + 4B header strip", d);
    }

    // 5. ResponsePending spam must terminate at the erase_timeout_ms cap
    {
        s_mock.spam34Pending = true;
        const uint8_t r34[6] = {0x34U, 0x00U, 0x00U, 0x02U, 0xBEU, 0x00U};
        const uint32_t t0 = millis();
        const FlashReqResult r = s_tp.request(r34, sizeof(r34), resp, 512, rl, 100U, 400U);
        const uint32_t dt = millis() - t0;
        const uint32_t capMs = 400U + 100U;
        snprintf(d, sizeof(d), "%s pend=%u %lums (cap %lums)", flasherReqResultStr(r), s_tp.lastPendingCount(),
                 (unsigned long)dt, (unsigned long)capMs);
        check(r == FLASH_REQ_TIMEOUT && s_tp.lastPendingCount() >= 4U && dt <= capMs + 150U, "0x78 spam bounded by erase_timeout_ms", d);
        s_mock.spam34Pending = false;
        s_mock.clearSchedule();
        vTaskDelay(pdMS_TO_TICKS(20));
    }

    // 6. NRC $21 (busyRepeatRequest): 3 retries @ 100 ms succeed on 4th attempt, fail after 3 retries
    {
        const uint8_t r2e[2] = {0x2EU, 0x01U};
        s_mock.busy21Remaining = 3U;
        const uint32_t t0 = millis();
        const FlashReqResult rOk = s_tp.request(r2e, sizeof(r2e), resp, 512, rl);
        const uint32_t dt = millis() - t0;
        snprintf(d, sizeof(d), "%s retries=%u %lums", flasherReqResultStr(rOk), s_tp.lastRetryCount(), (unsigned long)dt);
        check(rOk == FLASH_REQ_OK && s_tp.lastRetryCount() == 3U && resp[0] == 0x6EU && dt >= 280U,
              "NRC 0x21 3 retries (100ms) -> OK", d);

        s_mock.busy21Remaining = 5U;
        const FlashReqResult rFail = s_tp.request(r2e, sizeof(r2e), resp, 512, rl);
        s_mock.busy21Remaining = 0U;
        check(rFail == FLASH_REQ_NRC && s_tp.lastNrc() == 0x21U && s_tp.lastRetryCount() == 3U,
              "NRC 0x21 stops after 3 retries", String());
    }

    // 7. Negative response & Silent ECU timeout
    {
        const uint8_t r31[2] = {0x31U, 0x01U};
        const FlashReqResult r = s_tp.request(r31, 2, resp, 512, rl);
        snprintf(d, sizeof(d), "%s nrc=0x%02X", flasherReqResultStr(r), s_tp.lastNrc());
        check(r == FLASH_REQ_NRC && s_tp.lastNrc() == 0x31U, "NRC 0x7F 31 31 reported", d);

        const uint8_t r3b[2] = {0x3BU, 0x01U};
        const uint32_t t0 = millis();
        const FlashReqResult rt = s_tp.request(r3b, 2, resp, 512, rl, 120U, 0U);
        const uint32_t dt = millis() - t0;
        snprintf(d, sizeof(d), "%s %lums", flasherReqResultStr(rt), (unsigned long)dt);
        check(rt == FLASH_REQ_TIMEOUT && dt >= 110U && dt < 400U, "silent ECU -> P2 timeout", d);
    }

    // 8. Functional 0x101 FE 01 28 & FE 01 3E
    {
        const uint8_t r28 = 0x28U;
        const bool s28 = s_tp.sendFunctional(&r28, 1U) && s_mock.funcCount == 1U &&
                         s_mock.lastFunc[0] == 0xFEU && s_mock.lastFunc[1] == 0x01U && s_mock.lastFunc[2] == 0x28U;
        check(s28, "functional 0x101 FE 01 28", String());

        const uint8_t r3e = 0x3EU;
        const bool s3e = s_tp.sendFunctional(&r3e, 1U) && s_mock.funcCount == 2U &&
                         s_mock.lastFunc[0] == 0xFEU && s_mock.lastFunc[1] == 0x01U && s_mock.lastFunc[2] == 0x3EU;
        check(s3e, "functional 0x101 FE 01 3E", String());
    }

    // 9. $A5 $01/$03 tx-only, $20 (0x60), and $A2 (0xE2 0x00)
    {
        const uint8_t a501[2] = {0xA5U, 0x01U};
        const FlashReqResult ra1 = s_tp.request(a501, 2, resp, 512, rl);
        const uint8_t a503[2] = {0xA5U, 0x03U};
        const FlashReqResult ra3 = s_tp.sendOnly(a503, 2);
        const uint8_t r20[1] = {0x20U};
        const FlashReqResult r20Res = s_tp.request(r20, 1, resp, 512, rl);
        const bool ok20 = (r20Res == FLASH_REQ_OK && rl == 1U && resp[0] == 0x60U);
        const uint8_t ra2[1] = {0xA2U};
        const FlashReqResult rA2Res = s_tp.request(ra2, 1, resp, 512, rl);
        const bool okA2 = (rA2Res == FLASH_REQ_OK && rl == 2U && resp[0] == 0xE2U && resp[1] == 0x00U);
        check(ra1 == FLASH_REQ_OK && ra3 == FLASH_REQ_OK && s_mock.a503Seen && ok20 && okA2,
              "$A5 01/03 tx-only + $20 (60) + $A2 (E2 00)", String());
    }

    // 10. $27 CIM_M16C (0x0365) 0x0000 / 0x1234 -> 0xDB24 / 0x1122 -> 0x3344 / sec_algo=0x0000 guard / no-retry on $35/$36/$37
    {
        FlashSecuritySpec spec{};
        strcpy(spec.algo, FLASHER_SEC_ALGO_CIM_M16C);
        spec.level = 0x01U;
        spec.hasSecAlgo = true;
        spec.secAlgo    = 0x0000U;   // Verify sec_algo=0x0000 never blocks CIM_M16C -> 0x0365
        uint8_t key[16];
        size_t klen = sizeof(key);
        String st;

        const uint8_t sZero[2] = {0x00U, 0x00U};
        const FlashSecurityEvalStatus eZero = flasherEvaluateSecuritySeed(spec, 0x01U, sZero, 2, key, klen, nullptr, st);
        const uint8_t sBench[2] = {0x12U, 0x34U};
        klen = sizeof(key);
        const FlashSecurityEvalStatus eBench = flasherEvaluateSecuritySeed(spec, 0x01U, sBench, 2, key, klen, nullptr, st);
        uint8_t keyBench[2] = {key[0], key[1]};
        const uint8_t sLive[2] = {0x11U, 0x22U};
        klen = sizeof(key);
        const FlashSecurityEvalStatus eLive = flasherEvaluateSecuritySeed(spec, 0x01U, sLive, 2, key, klen, nullptr, st);
        const bool evalOk = (eZero == FLASH_SEC_ALREADY_UNLOCKED) &&
                            (eBench == FLASH_SEC_KEY_READY && keyBench[0] == 0xDBU && keyBench[1] == 0x24U) &&
                            (eLive == FLASH_SEC_KEY_READY && klen == 2U && key[0] == 0xF4U && key[1] == 0xA3U);
        check(evalOk, "$27 CIM_M16C 0x0365 (0000 / 1234->DB24 / 931B->F4A3)", String());

        const uint8_t keyReq[4] = {0x27U, 0x02U, 0x33U, 0x44U};
        static const uint8_t kSecNrcs[] = {0x35U, 0x36U, 0x37U};
        bool noRetryOk = true;
        for (uint8_t nrc : kSecNrcs) {
            const uint32_t c0 = s_mock.secKeyCount;
            s_mock.secKeyNrc = nrc;
            const FlashReqResult rk = s_tp.request(keyReq, sizeof(keyReq), resp, 512, rl);
            noRetryOk = noRetryOk && (rk == FLASH_REQ_NRC && s_tp.lastNrc() == nrc &&
                                      s_tp.lastRetryCount() == 0U && (s_mock.secKeyCount - c0) == 1U);
        }
        s_mock.secKeyNrc = 0U;
        check(noRetryOk, "$27 sendKey no-retry on $35/$36/$37", String());
    }

    free(resp);
    free(req);
    s_tp.end();
    out.printf("[FLASHER] OVERALL: %s (%u passed, %u failed)\n", fail == 0U ? "PASS" : "FAIL",
               static_cast<unsigned>(pass), static_cast<unsigned>(fail));
    return fail == 0U;
}
