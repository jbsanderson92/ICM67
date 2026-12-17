#ifndef C6_IBUS_RTC_IBUS_DRIVER_H
#define C6_IBUS_RTC_IBUS_DRIVER_H

#include <Arduino.h>
#include <stdint.h>
#include "driver/twai.h"

#include "../user_config.h"
#include "../shared_protocol.h"
#include "../common/icm_link.h"
#include "../common/icm_twai_rate.h"

class IBusDriver {
public:
    enum Th8056Mode : uint8_t {
        TH8056_MODE_SLEEP   = 0, // MODE0=LOW,  MODE1=LOW
        TH8056_MODE_HV_WAKE = 1, // MODE0=LOW,  MODE1=HIGH
        TH8056_MODE_NORMAL  = 2, // MODE0=HIGH, MODE1=HIGH
        TH8056_MODE_HIGH_SPEED = 3  // MODE0=HIGH, MODE1=LOW (wave-shaping off, 83.3k programming)
    };

    using RxFrameCallback = void (*)(const twai_message_t& msg, uint32_t nowMs, void* ctx);

    bool begin(IcmRouter* router, bool listenOnly = true, bool allowHvWake = false);
    void poll(uint32_t nowMs, RxFrameCallback onRx, void* ctx);
    bool transmit(uint16_t canId, const uint8_t* data, uint8_t dlc, bool selfTx = true, bool logToStream = true, uint32_t timeoutMs = 0U);
    void setTransceiverMode(Th8056Mode mode);
    void setListenOnly(bool listenOnly);
    void setAllowHvWake(bool allow) { allowHvWake_ = allow; }
    bool isListenOnly() const { return listenOnly_; }
    bool sendWakePulse0x100(bool force = false);
    void wakeBusIfNeeded(uint32_t nowMs);
    void setRawCanStreamEnabled(bool en, uint32_t nowMs);
    void setFlashSafeMode(bool en) { flashSafeMode_ = en; }
    // DEBUG: ON - PASSIVE hard TX inhibit (lowest layer, before twai_transmit()).
    // Only an explicit Flash-Safe tool session (Tech 2 / SD Flasher / USB passthrough) may bypass it.
    void setTxInhibit(bool inhibit) { txInhibit_ = inhibit; }
    bool isTxInhibited() const { return txInhibit_ && !flashSafeMode_ && !diagBypassOnce_; }
    // GoCAN DTC scanner only: user-initiated SCAN/CLEAR frames pass the Passive inhibit, nothing else.
    bool transmitDiagBypass(uint16_t canId, const uint8_t* data, uint8_t dlc) {
        diagBypassOnce_ = true;
        const bool ok = transmit(canId, data, dlc, true);
        diagBypassOnce_ = false;
        return ok;
    }
    uint32_t inhibitedTxCount() const { return inhibitedTx_; }
    bool isRawCanStreamEnabled() const { return rawStreamEnabled_; }
    bool isFlashSafeMode() const { return flashSafeMode_; }
    // SD flasher bitrate switch (ICM_MSG_CAN_BITRATE). Returns enum IcmCanBitrateStatus.
    uint8_t setBitrate(uint32_t bps);
    uint32_t bitrate() const { return bitrate_; }
    static constexpr uint32_t kNominalBitrate  = 33333UL;
    static constexpr uint32_t kHighSpeedMinBps = 40000UL;   // above this the TH8056 must be in HIGH_SPEED

    bool isHealthy(uint32_t nowMs) const;
    bool isBusOff() const { return busOff_; }
    uint32_t rxFrames() const { return rxFrames_; }
    uint32_t txFrames() const { return txFrames_; }
    uint32_t dropCount() const { return dropCount_; }
    uint32_t lastRxMs() const { return lastRxMs_; }
    uint8_t twaiTxErr() const { return twaiTxErr_; }
    uint8_t twaiRxErr() const { return twaiRxErr_; }
    void fillBusDiag(IcmBusDiagPayload& out) const;

private:
    static constexpr size_t CC_WATCH_COUNT = 20;

    bool installTwaiDriver(bool listenOnly);
    bool ensureTwaiRunning();
    void appendLogBatch(uint16_t canId, const uint8_t* data, uint8_t dlc, bool selfTx, uint32_t nowMs);
    void flushLogBatch();
    void emitCheckControlEdgeIfNeeded(uint16_t canId, const uint8_t* data, uint8_t dlc, uint32_t nowMs);
    bool isFlasherDiagRespId(uint16_t id) const;
    void forwardDiagFrame(uint16_t canId, const uint8_t* data, uint8_t dlc, uint32_t nowMs);
    void learnInjectedTxId(uint16_t canId);

    IcmRouter* router_      = nullptr;
    bool       twaiReady_   = false;
    bool       listenOnly_  = true;
    bool       allowHvWake_ = false;
    bool       busOff_      = false;
    bool       rawStreamEnabled_ = false;
    bool       flashSafeMode_    = false;
    bool       txInhibit_        = true;   // Fail-safe: no TX until the saved DEBUG mode is applied
    bool       diagBypassOnce_   = false;
    uint32_t   inhibitedTx_      = 0;
    uint16_t   learnedRespId_    = 0;      // Flasher/Tech 2 tester request ID + 0x400 (USDT response)
    uint16_t   learnedUudtId_    = 0;      // Flasher/Tech 2 tester request ID + 0x300 (UUDT response)
    uint32_t   bitrate_          = kNominalBitrate;
    uint32_t   rawStreamLeaseMs_ = 0;
    uint32_t   rxFrames_    = 0;
    uint32_t   txFrames_    = 0;
    uint32_t   dropCount_   = 0;
    uint32_t   lastRxMs_    = 0;
    uint32_t   lastStatusMs_= 0;
    uint32_t   lastWakePulseMs_ = 0;
    uint32_t   twaiBusErr_  = 0;
    uint8_t    twaiState_   = 0xFFU;
    uint8_t    twaiTxErr_   = 0;
    uint8_t    twaiRxErr_   = 0;
    bool       mode0High_   = false;
    bool       mode1High_   = false;
    uint16_t   lastRxIds_[4]{ 0xFFFFU, 0xFFFFU, 0xFFFFU, 0xFFFFU };

    uint8_t    ccShadowData_[CC_WATCH_COUNT][8]{};
    uint8_t    ccShadowDlc_[CC_WATCH_COUNT]{};
    bool       ccShadowValid_[CC_WATCH_COUNT]{};

    IcmCanLogBatchPayload batch_{};
    uint32_t   batchStartMs_ = 0;
};

#endif // C6_IBUS_RTC_IBUS_DRIVER_H
