#include "icm_link.h"
#include <string.h>

namespace {

inline uint8_t dstSeqSlot(uint8_t dstNode) {
    return (dstNode == ICM_NODE_BROADCAST) ? 3U : static_cast<uint8_t>(dstNode & 0x03U);
}

inline bool isCriticalSystemOrUserMsg(uint8_t msgType) {
    switch (msgType) {
        case ICM_MSG_HEARTBEAT:
        case ICM_MSG_SYS_SLEEP:
        case ICM_MSG_ACK:
        case ICM_MSG_POWER_STATE:
        case ICM_MSG_PING_REQ:
        case ICM_MSG_PING_RESP:
        case ICM_MSG_SYNTH_BURST_CTRL:
        case ICM_MSG_UI_BUS_MODE:
        case ICM_MSG_BUS_DIAG:
        case ICM_MSG_RTC_SET:
        case ICM_MSG_RTC_STATUS:
        case ICM_MSG_ICM2_BUTTON:
        case ICM_MSG_ICM2_CUSTOM_310:
        case ICM_MSG_SPECIAL_CFG:
        case ICM_MSG_CRANK_CMD:
        case ICM_MSG_WINDOW_CTRL:
        case ICM_MSG_DIAG_CMD:
        case ICM_MSG_LOG_FLUSH:
            return true;
        default:
            return false;
    }
}

inline bool isReservedHeartbeatOrCmdMsg(uint8_t msgType) {
    switch (msgType) {
        case ICM_MSG_HEARTBEAT:
        case ICM_MSG_SYS_SLEEP:
        case ICM_MSG_UI_BUS_MODE:
        case ICM_MSG_ACK:
        case ICM_MSG_PING_REQ:
        case ICM_MSG_PING_RESP:
        case ICM_MSG_SYNTH_BURST_CTRL:
        case ICM_MSG_BUS_DIAG:
        case ICM_MSG_RTC_SET:
        case ICM_MSG_ICM2_BUTTON:
        case ICM_MSG_ICM2_CUSTOM_310:
        case ICM_MSG_WINDOW_CTRL:
        case ICM_MSG_CRANK_CMD:
        case ICM_MSG_DIAG_CMD:
            return true;
        default:
            return false;
    }
}

inline bool isHighPrioFrame(uint8_t verFlags, uint8_t msgType) {
    const bool bulkDisplayOrLog = (msgType == ICM_MSG_CAN_LOG_BATCH ||
                                   msgType == ICM_MSG_SID_CELL ||
                                   msgType == ICM_MSG_SID_FB_DIRTY);
    return ((ICM_GET_FLAGS(verFlags) & ICM_FLAG_HIGH_PRIO) != 0U) ||
           (!bulkDisplayOrLog && isCriticalSystemOrUserMsg(msgType));
}

} // namespace

IcmLinkPort::TxSlot* IcmLinkPort::TxQueue::pushAlloc() {
    if (isFull()) return nullptr;
    return &slots[tail];
}

void IcmLinkPort::TxQueue::pushCommit() {
    tail = static_cast<uint8_t>((tail + 1U) % TX_QUEUE_SLOTS);
    count++;
}

const IcmLinkPort::TxSlot* IcmLinkPort::TxQueue::peek() const {
    if (isEmpty()) return nullptr;
    return &slots[head];
}

void IcmLinkPort::TxQueue::pop() {
    if (isEmpty()) return;
    head = static_cast<uint8_t>((head + 1U) % TX_QUEUE_SLOTS);
    count--;
}

void IcmLinkPort::begin(HardwareSerial* serial,
                        int rxPin,
                        int txPin,
                        uint32_t baud,
                        size_t rxBufBytes,
                        size_t txBufBytes) {
    if (rxBufBytes < 8192U) {
        rxBufBytes = 8192U;
    }
    serial_     = serial;
    rxLen_      = 0;
    rxOverflow_ = false;
    rxBytes_    = 0;
    baud_       = baud;
    txBufBytes_ = txBufBytes;
    rxPackets_       = 0;
    consecValidPkts_ = 0;
    txPackets_       = 0;
    crcErrors_  = 0;
    uartDrops_  = 0;
    seqDrops_   = 0;
    lastRxMs_   = 0;
    lastByteRxMs_ = 0;
    highQ_      = TxQueue{};
    normQ_      = TxQueue{};
    memset(lastSeq_, 0, sizeof(lastSeq_));
    memset(seqSeen_, 0, sizeof(seqSeen_));
    if (!serial_) return;
    if (serial_->baudRate() != 0UL) {
        serial_->end();
    }
    if (txPin >= 0) {
        digitalWrite(txPin, HIGH);
        pinMode(txPin, OUTPUT);
    }
    if (rxPin >= 0) {
        pinMode(rxPin, INPUT_PULLUP);
    }
    serial_->setRxBufferSize(rxBufBytes);
    serial_->setTxBufferSize(txBufBytes);
    serial_->begin(baud, SERIAL_8N1, rxPin, txPin);
    while (serial_->available() > 0) {
        serial_->read();
    }
}

bool IcmLinkPort::enqueueRaw(const IcmPacketHeader& hdr, const uint8_t* payload, uint8_t payloadLen) {
    if (!serial_ || payloadLen > ICM_MAX_PAYLOAD_LEN) {
        portENTER_CRITICAL(&txMux_);
        uartDrops_++;
        portEXIT_CRITICAL(&txMux_);
        return false;
    }

    // Never let bulk CAN log batches or SID HPD cell/tile updates starve heartbeats or user controls.
    const bool highPrio = isHighPrioFrame(hdr.ver_flags, hdr.msg_type);

    uint8_t raw[ICM_MAX_RAW_FRAME_LEN];
    memcpy(raw, &hdr, ICM_HEADER_LEN);
    if (payloadLen > 0 && payload != nullptr) {
        memcpy(raw + ICM_HEADER_LEN, payload, payloadLen);
    }
    const size_t bodyLen = ICM_HEADER_LEN + static_cast<size_t>(payloadLen);
    raw[bodyLen] = icm_crc8_j1850(raw, bodyLen);

    uint8_t wireTmp[ICM_MAX_WIRE_FRAME_LEN];
    const size_t cobsLen = icm_cobs_encode(raw, bodyLen + ICM_CRC_LEN, wireTmp);
    if (cobsLen >= ICM_MAX_WIRE_FRAME_LEN) {
        portENTER_CRITICAL(&txMux_);
        uartDrops_++;
        portEXIT_CRITICAL(&txMux_);
        return false;
    }
    wireTmp[cobsLen] = ICM_COBS_DELIMITER;
    const uint16_t wireLen = static_cast<uint16_t>(cobsLen + 1U);

    bool ok = false;
    portENTER_CRITICAL(&txMux_);
    TxQueue& q = highPrio ? highQ_ : normQ_;
    // Reserve the final 4 highQ_ slots exclusively for heartbeats, ACKs, pings, and user actions.
    if (highPrio && highQ_.count >= (TX_QUEUE_SLOTS - 4U) && !isReservedHeartbeatOrCmdMsg(hdr.msg_type)) {
        uartDrops_++;
    } else {
        TxSlot* slot = q.pushAlloc();
        if (!slot) {
            uartDrops_++;
        } else {
            slot->len = wireLen;
            memcpy(slot->wire, wireTmp, wireLen);
            q.pushCommit();
            ok = true;
        }
    }
    portEXIT_CRITICAL(&txMux_);
    return ok;
}

bool IcmLinkPort::validateAndTrackFrame(const uint8_t* raw, size_t rawLen, IcmPacketHeader& hdrOut) {
    if (rawLen < (ICM_HEADER_LEN + ICM_CRC_LEN)) {
        crcErrors_++;
        consecValidPkts_ = 0;
        return false;
    }

    memcpy(&hdrOut, raw, ICM_HEADER_LEN);
    if (ICM_GET_VERSION(hdrOut.ver_flags) != ICM_PROTO_VERSION ||
        hdrOut.payload_len > ICM_MAX_PAYLOAD_LEN) {
        crcErrors_++;
        consecValidPkts_ = 0;
        return false;
    }

    const size_t expectedBody = ICM_HEADER_LEN + static_cast<size_t>(hdrOut.payload_len);
    if (rawLen != (expectedBody + ICM_CRC_LEN)) {
        crcErrors_++;
        consecValidPkts_ = 0;
        return false;
    }

    const uint8_t calcCrc = icm_crc8_j1850(raw, expectedBody);
    if (calcCrc != raw[expectedBody]) {
        crcErrors_++;
        consecValidPkts_ = 0;
        return false;
    }

    if (hdrOut.src_node < 4U) {
        const uint8_t srcIdx = hdrOut.src_node;
        const uint8_t dstIdx = dstSeqSlot(hdrOut.dst_node);
        const uint8_t lane   = isHighPrioFrame(hdrOut.ver_flags, hdrOut.msg_type) ? 1U : 0U;
        if (seqSeen_[srcIdx][dstIdx][lane]) {
            const uint8_t expectedSeq = static_cast<uint8_t>(lastSeq_[srcIdx][dstIdx][lane] + 1U);
            if (hdrOut.seq != expectedSeq) {
                seqDrops_++;
            }
        }
        seqSeen_[srcIdx][dstIdx][lane] = true;
        lastSeq_[srcIdx][dstIdx][lane] = hdrOut.seq;
    }

    rxPackets_++;
    consecValidPkts_++;
    lastRxMs_ = millis();
    return true;
}

void IcmLinkPort::drainQueue(TxQueue& q, uint8_t maxPackets, int minRemainingTxBytes) {
    uint8_t sent = 0U;
    TxSlot localSlot{};
    while (sent < maxPackets) {
        bool haveSlot = false;
        const int avail = serial_->availableForWrite();

        portENTER_CRITICAL(&txMux_);
        const TxSlot* slot = q.peek();
        if (slot && avail >= (static_cast<int>(slot->len) + minRemainingTxBytes)) {
            localSlot.len = slot->len;
            memcpy(localSlot.wire, slot->wire, slot->len);
            q.pop();
            txPackets_++;
            haveSlot = true;
        }
        portEXIT_CRITICAL(&txMux_);

        if (!haveSlot) {
            break;
        }
        serial_->write(localSlot.wire, localSlot.len);
        sent++;
    }
}

void IcmLinkPort::serviceTx() {
    if (!serial_) return;
    drainQueue(highQ_, 16U, 0);
    bool highEmpty = false;
    portENTER_CRITICAL(&txMux_);
    highEmpty = highQ_.isEmpty();
    portEXIT_CRITICAL(&txMux_);
    if (highEmpty) {
        // Pace normal/bulk packets (max 2 per tick) and leave UART TX headroom for heartbeats.
        const int normReserve = (txBufBytes_ >= 1024U) ? 256 : 0;
        drainQueue(normQ_, 2U, normReserve);
    }
}

void IcmLinkPort::sendSyncDelimiter() {
    if (!serial_) return;
    const uint8_t delim = ICM_COBS_DELIMITER;
    portENTER_CRITICAL(&txMux_);
    if (serial_->availableForWrite() >= 1) {
        serial_->write(&delim, 1U);
    }
    portEXIT_CRITICAL(&txMux_);
}

void IcmRouter::init(uint8_t localNodeId, IcmLinkPort* portA, IcmLinkPort* portB) {
    localNodeId_ = localNodeId;
    portA_ = portA;
    portB_ = portB;
    memset(txSeq_, 0, sizeof(txSeq_));
    relayedPackets_ = 0;
}

IcmLinkPort* IcmRouter::selectTxPort(uint8_t dstNode) const {
    if (!portB_) return portA_;
    if (localNodeId_ == ICM_NODE_C6_IBUS_RTC) {
        // Node 2 middle hop: portA -> S3 Master (0x00), portB -> Node 1 P-Bus/HPD (0x01)
        return (dstNode == ICM_NODE_C6_PBUS_HPD) ? portB_ : portA_;
    }
    if (localNodeId_ == ICM_NODE_C6_PBUS_HPD) {
        // Node 1 with optional alt S3 port: portA -> Node 2, portB -> S3
        return (dstNode == ICM_NODE_S3_MASTER) ? portB_ : portA_;
    }
    return portA_;
}

bool IcmRouter::send(uint8_t dstNode,
                     uint8_t msgType,
                     uint8_t flags,
                     const void* payload,
                     uint8_t payloadLen) {
    const uint8_t slot = dstSeqSlot(dstNode);
    const uint8_t verFlags = ICM_VER_FLAGS(ICM_PROTO_VERSION, flags);
    const uint8_t lane = isHighPrioFrame(verFlags, msgType) ? 1U : 0U;

    IcmPacketHeader hdr{};
    hdr.ver_flags   = verFlags;
    hdr.msg_type    = msgType;
    hdr.src_node    = localNodeId_;
    hdr.dst_node    = dstNode;
    hdr.seq         = txSeq_[slot][lane];
    hdr.payload_len = payloadLen;

    const uint8_t* p = static_cast<const uint8_t*>(payload);
    if (dstNode == ICM_NODE_BROADCAST && portA_ && portB_) {
        bool okA = portA_->enqueueRaw(hdr, p, payloadLen);
        bool okB = portB_->enqueueRaw(hdr, p, payloadLen);
        if (okA || okB) {
            txSeq_[slot][lane]++;
        }
        return okA && okB;
    }

    IcmLinkPort* target = selectTxPort(dstNode);
    const bool ok = target ? target->enqueueRaw(hdr, p, payloadLen) : false;
    if (ok) {
        txSeq_[slot][lane]++;
    }
    return ok;
}

void IcmRouter::handleIngress(IcmLinkPort* ingressPort,
                              IcmLinkPort* oppositePort,
                              const IcmPacketHeader& hdr,
                              const uint8_t* payload,
                              RxCallback onLocalPacket,
                              void* ctx) {
    (void)ingressPort;
    if (hdr.dst_node == localNodeId_) {
        if (onLocalPacket) {
            onLocalPacket(hdr, payload, ctx);
        }
        return;
    }

    if (hdr.dst_node == ICM_NODE_BROADCAST) {
        if (onLocalPacket) {
            onLocalPacket(hdr, payload, ctx);
        }
        if (oppositePort) {
            IcmPacketHeader fwd = hdr;
            fwd.ver_flags = ICM_VER_FLAGS(
                ICM_GET_VERSION(hdr.ver_flags),
                static_cast<uint8_t>(ICM_GET_FLAGS(hdr.ver_flags) | ICM_FLAG_RELAYED));
            bool enqOk = oppositePort->enqueueRaw(fwd, payload, hdr.payload_len);
            if (!enqOk) {
                oppositePort->serviceTx();
                enqOk = oppositePort->enqueueRaw(fwd, payload, hdr.payload_len);
            }
            if (enqOk) {
                relayedPackets_++;
            }
        }
        return;
    }

    if (oppositePort) {
        IcmPacketHeader fwd = hdr;
        fwd.ver_flags = ICM_VER_FLAGS(
            ICM_GET_VERSION(hdr.ver_flags),
            static_cast<uint8_t>(ICM_GET_FLAGS(hdr.ver_flags) | ICM_FLAG_RELAYED));
        bool enqOk = oppositePort->enqueueRaw(fwd, payload, hdr.payload_len);
        if (!enqOk) {
            oppositePort->serviceTx();
            enqOk = oppositePort->enqueueRaw(fwd, payload, hdr.payload_len);
        }
        if (enqOk) {
            relayedPackets_++;
        }
    }
}

void IcmRouter::poll(RxCallback onLocalPacket, void* ctx) {
    if (portA_) {
        portA_->pollRx([&](const IcmPacketHeader& hdr, const uint8_t* payload) {
            handleIngress(portA_, portB_, hdr, payload, onLocalPacket, ctx);
        });
    }
    if (portB_) {
        portB_->pollRx([&](const IcmPacketHeader& hdr, const uint8_t* payload) {
            handleIngress(portB_, portA_, hdr, payload, onLocalPacket, ctx);
        });
    }
    serviceTx();
}

void IcmRouter::serviceTx() {
    if (portA_) portA_->serviceTx();
    if (portB_) portB_->serviceTx();
}

uint32_t IcmRouter::rxBytes() const {
    return (portA_ ? portA_->rxBytes() : 0U) + (portB_ ? portB_->rxBytes() : 0U);
}

uint32_t IcmRouter::crcErrors() const {
    return (portA_ ? portA_->crcErrors() : 0U) + (portB_ ? portB_->crcErrors() : 0U);
}

uint32_t IcmRouter::uartDrops() const {
    return (portA_ ? portA_->uartDrops() : 0U) + (portB_ ? portB_->uartDrops() : 0U);
}

uint32_t IcmRouter::seqDrops() const {
    return (portA_ ? portA_->seqDrops() : 0U) + (portB_ ? portB_->seqDrops() : 0U);
}

uint32_t IcmRouter::rxPackets() const {
    return (portA_ ? portA_->rxPackets() : 0U) + (portB_ ? portB_->rxPackets() : 0U);
}

uint32_t IcmRouter::txPackets() const {
    return (portA_ ? portA_->txPackets() : 0U) + (portB_ ? portB_->txPackets() : 0U);
}
