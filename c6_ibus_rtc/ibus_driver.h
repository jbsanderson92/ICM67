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
        TH8056_MODE_SLEEP      = 0, // MODE0=LOW,  MODE1=LOW  (~30-60 uA; 5V RX off; >6.6-7.9V HVW -> RXD LOW)
        TH8056_MODE_HV_WAKE    = 1, // MODE0=LOW,  MODE1=HIGH (~10-12.5V HVW TX; explicit wake command only)
        TH8056_MODE_NORMAL     = 2, // MODE0=HIGH, MODE1=HIGH (33.333 kbps 5V TX/RX)
        TH8056_MODE_HIGH_SPEED = 3  // MODE0=HIGH, MODE1=LOW  (83.333 kbps high-speed download)
    };

    enum WakeState : uint8_t {
        WAKE_STATE_AWAKE  = 0, // Normal operation (TH8056 1,1 or 1,0; TWAI active)
        WAKE_STATE_SLEEP  = 1, // Quiesced TWAI (TX HIGH), TH8056 0,0 Sleep, RXD falling-edge wake armed
        WAKE_STATE_VERIFY = 2  // 400 ms anti-glitch window: TH8056 1,1 + TWAI Listen-Only awaiting >=1 valid frame
    };

    static constexpr uint32_t kWakeVerifyWindowMs = 400UL;

    using RxFrameCallback = void (*)(const twai_message_t& msg, uint32_t nowMs, void* ctx);

    bool begin(IcmRouter* router, bool listenOnly = true, bool allowHvWake = false);
    void poll(uint32_t nowMs, RxFrameCallback onRx, void* ctx);
    bool transmit(uint16_t canId, const uint8_t* data, uint8_t dlc, bool selfTx = true, bool logToStream = true, uint32_t timeoutMs = 0U);
    void setTransceiverMode(Th8056Mode mode);
    WakeState wakeState() const { return wakeState_; }
    bool isTransceiverSleeping() const { return wakeState_ == WAKE_STATE_SLEEP; }
    bool isVerifyingWake() const { return wakeState_ == WAKE_STATE_VERIFY; }
    bool isSleepOrVerifying() const { return wakeState_ != WAKE_STATE_AWAKE; }
    void enterTransceiverSleep();
    void exitTransceiverSleep();
    void setListenOnly(bool listenOnly);
    void setAllowHvWake(bool allow) { allowHvWake_ = allow; }
    bool isListenOnly() const { return desiredListenOnly_; }
    bool sendWakePulse0x100(bool force = false);
    bool sendSwcanHvWakeup(uint16_t wakeupId, const uint8_t* data, uint8_t dlc,
                           bool skipIfActive500ms, RxFrameCallback onRx = nullptr, void* ctx = nullptr);
    void wakeBusIfNeeded(uint32_t nowMs);
    void setRawCanStreamEnabled(bool en, uint32_t nowMs);
    void setFlashSafeMode(bool en) { flashSafeMode_ = en; }
    // DEBUG: ON - PASSIVE role-based TX inhibit (lowest layer, before twai_transmit()).
    // Passive mutes every ICM2 head-unit identity frame (0x627/0x647/0x547/0x045/0x310/0x670/0x460/
    // 0x740/0x135/0x100). The ONLY frames that may pass are the MORE BLINKS comfort-turn / exterior
    // lighting RMW frames (0x211/0x300/0x370/0x091) and only while setPassiveLightingTx(true).
    // An explicit Flash-Safe tool session (Tech 2 / SD Flasher / USB passthrough) bypasses the inhibit.
    void setTxInhibit(bool inhibit) { txInhibit_ = inhibit; }
    void setPassiveLightingTx(bool allow) { passiveLightingTx_ = allow; }
    bool isTxInhibited() const { return txInhibit_ && !flashSafeMode_ && !diagBypassOnce_ && !userBtnBypassOnce_; }
    bool isTxInhibitedFor(uint16_t canId) const {
        if (!isTxInhibited()) return false;
        if (isIcm2IdentityId(canId)) return true;
        return !(passiveLightingTx_ && isPassiveLightingId(canId));
    }
    static bool isPassiveLightingId(uint16_t id) {
        return id == 0x211U || id == 0x300U || id == 0x370U || id == 0x091U;
    }
    static bool isIcm2IdentityId(uint16_t id) {
        return id == 0x627U || id == 0x647U || id == 0x547U || id == 0x045U || id == 0x310U ||
               id == 0x670U || id == 0x460U || id == 0x740U || id == 0x135U || id == 0x100U;
    }
    // Quick DTC scanner only: user-initiated SCAN/CLEAR frames pass the Passive inhibit, nothing else.
    bool transmitDiagBypass(uint16_t canId, const uint8_t* data, uint8_t dlc) {
        diagBypassOnce_ = true;
        const bool ok = transmit(canId, data, dlc, true);
        diagBypassOnce_ = false;
        return ok;
    }
    // Explicit user ESP button press/release pulse (0x310 b1[0]): strictly blocked in Flash-Safe; never periodic.
    bool transmitUserButtonFrame(uint16_t canId, const uint8_t* data, uint8_t dlc) {
        if (flashSafeMode_) return false;
        userBtnBypassOnce_ = true;
        const bool ok = transmit(canId, data, dlc, true);
        userBtnBypassOnce_ = false;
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
    bool hasExternalActivityWithin(uint32_t nowMs, uint32_t windowMs) const;
    uint32_t externalSilenceMs(uint32_t nowMs) const;
    bool consumeWakeEdge() {
        const bool w = wokeFromSleepEdge_;
        wokeFromSleepEdge_ = false;
        return w;
    }
    bool isBusOff() const { return busOff_; }
    // Honest link-state bits for IcmHeartbeatPayload::link_flags (enum IcmHbLinkFlags, always ICM_HB_LINK_VALID).
    // EXT_SEEN/EXT_LIVE come ONLY from external std frames (!msg.extd && !msg.self).
    uint8_t linkFlags(uint32_t nowMs) const;
    uint32_t rxFrames() const { return rxFrames_; }
    uint32_t txFrames() const { return txFrames_; }
    uint32_t dropCount() const { return dropCount_; }
    uint32_t lastRxMs() const { return lastExternalRxMs_; }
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
    void serviceTwaiAlerts(uint32_t nowMs);
    void quiesceTwaiForSleep();
    void armRxdWakeTrigger();
    void disarmRxdWakeTrigger();
    void beginWakeVerification(uint32_t nowMs);
    void handleExternalRxFrame(const twai_message_t& msg, uint32_t nowMs, RxFrameCallback onRx, void* ctx);

    IcmRouter* router_            = nullptr;
    bool       twaiReady_         = false;
    bool       listenOnly_        = true; // Active TWAI hardware mode (forced true during WAKE_STATE_VERIFY)
    bool       desiredListenOnly_ = true; // Caller-configured mode restored upon WAKE_STATE_AWAKE
    bool       allowHvWake_       = false;
    bool       busOff_            = false;
    bool       rawStreamEnabled_  = false;
    bool       flashSafeMode_     = false;
    bool       txInhibit_         = true;   // Fail-safe: no TX until the saved DEBUG mode is applied
    bool       passiveLightingTx_ = false;  // MORE BLINKS lighting frames permitted while Passive
    bool       diagBypassOnce_    = false;
    bool       userBtnBypassOnce_ = false;
    uint32_t   inhibitedTx_       = 0;
    uint16_t   learnedRespId_     = 0;      // Flasher/Tech 2 tester request ID + 0x400 (USDT response)
    uint16_t   learnedUudtId_     = 0;      // Flasher/Tech 2 tester request ID + 0x300 (UUDT response)
    uint32_t   bitrate_           = kNominalBitrate;
    uint32_t   rawStreamLeaseMs_  = 0;
    uint32_t   rxFrames_          = 0;
    uint32_t   txFrames_          = 0;
    uint32_t   dropCount_         = 0;
    uint32_t   lastRxMs_          = 0;
    uint32_t   lastExternalRxMs_  = 0;
    bool       hasExternalRx_     = false;
    bool       wokeFromSleepEdge_ = false;
    uint32_t   lastStatusMs_      = 0;
    uint32_t   lastWakePulseMs_   = 0;
    uint32_t   twaiBusErr_        = 0;
    uint8_t    twaiState_         = 0xFFU;
    uint8_t    twaiTxErr_         = 0;
    uint8_t    twaiRxErr_         = 0;
    bool       txFailPending_     = false;  // TWAI_ALERT_TX_FAILED seen; cleared by the next external RX
    uint32_t   lastTxFailMs_      = 0;
    bool       errPassive_        = false;  // TWAI_ALERT_ERR_PASS / counters >= 128
    // 2-stage OEM GMLAN SW-CAN sleep/wake state machine (TH8056 RXD HVW edge -> 400 ms Listen-Only verify)
    WakeState  wakeState_         = WAKE_STATE_AWAKE;
    bool       rxdWakeArmed_      = false;
    uint32_t   wakeVerifyStartMs_ = 0;
    bool       mode0High_         = false;
    bool       mode1High_         = false;
    uint16_t   lastRxIds_[4]{ 0xFFFFU, 0xFFFFU, 0xFFFFU, 0xFFFFU };

    uint8_t    ccShadowData_[CC_WATCH_COUNT][8]{};
    uint8_t    ccShadowDlc_[CC_WATCH_COUNT]{};
    bool       ccShadowValid_[CC_WATCH_COUNT]{};

    IcmCanLogBatchPayload batch_{};
    uint32_t   batchStartMs_ = 0;
};

#endif // C6_IBUS_RTC_IBUS_DRIVER_H
