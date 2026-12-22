#ifndef ICM_COMMON_LINK_H
#define ICM_COMMON_LINK_H

#include <Arduino.h>
#include <HardwareSerial.h>
#include "freertos/FreeRTOS.h"
#include <stddef.h>
#include <stdint.h>

#include "../user_config.h"
#include "../shared_protocol.h"

class IcmLinkPort {
public:
    static constexpr size_t TX_QUEUE_SLOTS = 24;

    void begin(HardwareSerial* serial,
               int rxPin,
               int txPin,
               uint32_t baud = UART_BRIDGE_BAUD,
               size_t rxBufBytes = 8192,
               size_t txBufBytes = 4096);

    bool enqueueRaw(const IcmPacketHeader& hdr, const uint8_t* payload, uint8_t payloadLen);

    template <typename RxFn>
    void pollRx(RxFn&& onPacket) {
        if (!serial_) return;
        while (serial_->available() > 0) {
            const uint32_t nowMs = millis();
            if ((rxLen_ > 0 || rxOverflow_) && lastByteRxMs_ != 0U && icm_elapsed_ms(nowMs, lastByteRxMs_) > 25UL) {
                rxLen_      = 0;
                rxOverflow_ = false;
            }
            lastByteRxMs_ = nowMs;
            uint8_t b = static_cast<uint8_t>(serial_->read());
            rxBytes_++;
            if (b == ICM_COBS_DELIMITER) {
                if (rxLen_ > 0 && !rxOverflow_) {
                    processWireFrame(onPacket);
                }
                rxLen_      = 0;
                rxOverflow_ = false;
                continue;
            }
            if (rxOverflow_) {
                continue;
            }
            if (rxLen_ >= sizeof(rxWire_)) {
                rxOverflow_      = true;
                crcErrors_++;
                consecValidPkts_ = 0;
                continue;
            }
            rxWire_[rxLen_++] = b;
        }
    }

    void serviceTx();
    void sendSyncDelimiter();

    uint32_t rxBytes() const { return rxBytes_; }
    uint32_t baud() const { return baud_; }
    uint32_t rxPackets() const { return rxPackets_; }
    uint32_t consecValidPackets() const { return consecValidPkts_; }
    uint32_t txPackets() const { return txPackets_; }
    uint32_t crcErrors() const { return crcErrors_; }
    uint32_t uartDrops() const { return uartDrops_; }
    uint32_t seqDrops() const { return seqDrops_; }
    uint32_t lastRxMs() const { return lastRxMs_; }

private:
    struct TxSlot {
        uint16_t len;
        uint8_t  wire[ICM_MAX_WIRE_FRAME_LEN];
    };

    struct TxQueue {
        TxSlot  slots[TX_QUEUE_SLOTS];
        uint8_t head = 0;
        uint8_t tail = 0;
        uint8_t count = 0;

        bool isEmpty() const { return count == 0; }
        bool isFull() const { return count >= TX_QUEUE_SLOTS; }
        TxSlot* pushAlloc();
        void pushCommit();
        const TxSlot* peek() const;
        void pop();
    };

    bool validateAndTrackFrame(const uint8_t* raw, size_t rawLen, IcmPacketHeader& hdrOut);

    template <typename RxFn>
    void processWireFrame(RxFn&& onPacket) {
        uint8_t raw[ICM_MAX_RAW_FRAME_LEN];
        size_t rawLen = icm_cobs_decode(rxWire_, rxLen_, raw, sizeof(raw));
        IcmPacketHeader hdr{};
        if (!validateAndTrackFrame(raw, rawLen, hdr)) {
            return;
        }
        onPacket(hdr, raw + ICM_HEADER_LEN);
    }

    void drainQueue(TxQueue& q, uint8_t maxPackets, int minRemainingTxBytes);

    HardwareSerial* serial_ = nullptr;
    uint8_t  rxWire_[ICM_MAX_WIRE_FRAME_LEN]{};
    size_t   rxLen_ = 0;
    bool     rxOverflow_ = false;

    TxQueue  highQ_;
    TxQueue  normQ_;
    portMUX_TYPE txMux_ = portMUX_INITIALIZER_UNLOCKED;

    uint8_t  lastSeq_[4][4][2]{};
    bool     seqSeen_[4][4][2]{};
    uint32_t rxBytes_   = 0;
    uint32_t baud_      = UART_BRIDGE_BAUD;
    size_t   txBufBytes_= 4096;
    uint32_t rxPackets_       = 0;
    uint32_t consecValidPkts_ = 0;
    uint32_t txPackets_       = 0;
    uint32_t crcErrors_ = 0;
    uint32_t uartDrops_ = 0;
    uint32_t seqDrops_  = 0;
    uint32_t lastRxMs_  = 0;
    uint32_t lastByteRxMs_ = 0;
};

class IcmRouter {
public:
    using RxCallback = void (*)(const IcmPacketHeader& hdr, const uint8_t* payload, void* ctx);

    void init(uint8_t localNodeId, IcmLinkPort* portA, IcmLinkPort* portB = nullptr);

    bool send(uint8_t dstNode,
              uint8_t msgType,
              uint8_t flags,
              const void* payload,
              uint8_t payloadLen);

    void poll(RxCallback onLocalPacket, void* ctx);
    void serviceTx();

    uint8_t localNodeId() const { return localNodeId_; }
    uint32_t rxBytes() const;
    uint32_t crcErrors() const;
    uint32_t uartDrops() const;
    uint32_t seqDrops() const;
    uint32_t rxPackets() const;
    uint32_t txPackets() const;
    uint32_t relayedPackets() const { return relayedPackets_; }
    uint32_t lastPortARxMs() const { return portA_ ? portA_->lastRxMs() : 0; }
    uint32_t lastPortBRxMs() const { return portB_ ? portB_->lastRxMs() : 0; }
    const IcmLinkPort* portA() const { return portA_; }
    const IcmLinkPort* portB() const { return portB_; }

private:
    IcmLinkPort* selectTxPort(uint8_t dstNode) const;
    void handleIngress(IcmLinkPort* ingressPort,
                       IcmLinkPort* oppositePort,
                       const IcmPacketHeader& hdr,
                       const uint8_t* payload,
                       RxCallback onLocalPacket,
                       void* ctx);

    uint8_t      localNodeId_    = ICM_NODE_S3_MASTER;
    IcmLinkPort* portA_          = nullptr;
    IcmLinkPort* portB_          = nullptr;
    uint8_t      txSeq_[4][2]{};
    uint32_t     relayedPackets_ = 0;
};

#endif // ICM_COMMON_LINK_H
