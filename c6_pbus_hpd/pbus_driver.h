#ifndef C6_PBUS_HPD_PBUS_DRIVER_H
#define C6_PBUS_HPD_PBUS_DRIVER_H

#include <Arduino.h>
#include <Preferences.h>
#include <stdint.h>
#include "driver/twai.h"

#include "../user_config.h"
#include "../shared_protocol.h"
#include "../common/icm_link.h"
#include "../common/icm_t8_cipher.h"
#include "../common/icm_obus_diag.h"
#include "../common/icm_gocan_scanner.h"
#include "../common/icm_twai_rate.h"

class PBusDriver {
public:
    bool begin(IcmRouter* router);
    void poll(uint32_t nowMs);
    void tick(uint32_t nowMs);

    bool transmit(uint16_t canId, const uint8_t* data, uint8_t dlc, bool selfTx = true, bool logToStream = true, uint32_t timeoutMs = 0U, bool userCrankTx = false);
    void onUartPacket(const IcmPacketHeader& hdr, const uint8_t* payload);
    void notifyS3Heartbeat(uint32_t nowMs);
    void setRawCanStreamEnabled(bool en, uint32_t nowMs);
    void setFlashSafeMode(bool en, uint32_t nowMs);
    bool isRawCanStreamEnabled() const { return rawStreamEnabled_; }
    bool isFlashSafeMode() const { return flashSafeMode_; }
    // DEBUG: ON - PASSIVE hard TX inhibit (only an explicit Flash-Safe tool session may bypass it)
    bool isTxInhibited() const { return (debugMode_ == ICM_DBG_ON_PASSIVE) && !flashSafeMode_ && !diagBypassOnce_; }
    uint32_t bitrate() const { return bitrate_; }
    static constexpr uint32_t kNominalBitrate = 500000UL;

    bool isHealthy(uint32_t nowMs) const;
    bool hasExternalActivityWithin(uint32_t nowMs, uint32_t windowMs) const;
    uint32_t externalSilenceMs(uint32_t nowMs) const;
    bool isBusyForSleep() const { return crankActive_ || (crankPhase_ != CRANK_PHASE_IDLE) || synthActive_ || scanner_.isBusy() || flashSafeMode_; }
    void setUartSleepActive(bool sleeping) { uartSleepActive_ = sleeping; }
    bool isUartSleepActive() const { return uartSleepActive_; }
    bool consumeWakeEdge() {
        const bool w = wokeFromSleepEdge_;
        wokeFromSleepEdge_ = false;
        return w;
    }
    bool isBusOff() const { return busOff_; }
    // Honest link-state bits for IcmHeartbeatPayload::link_flags (enum IcmHbLinkFlags, always ICM_HB_LINK_VALID).
    // EXT_SEEN/EXT_LIVE come ONLY from external std frames (!msg.extd && !msg.self).
    uint8_t linkFlags(uint32_t nowMs) const;
    uint16_t rpm() const { return telem_.rpm; }
    uint32_t rxFrames() const { return rxFrames_; }
    uint32_t txFrames() const { return txFrames_; }
    uint32_t dropCount() const { return dropCount_; }
    uint8_t twaiTxErr() const { return twaiTxErr_; }
    uint8_t twaiRxErr() const { return twaiRxErr_; }
    void fillBusDiag(IcmBusDiagPayload& out) const;

private:
    bool installTwaiDriver(bool listenOnly);
    uint8_t applyBitrate(uint32_t bps);   // enum IcmCanBitrateStatus (SD flasher high-speed programming)
    void handleBitrateCmd(const IcmCanBitratePayload& req);
    bool ensureTwaiRunning();
    void abortStalePendingTx(uint32_t nowMs);
    void serviceTwaiAlerts(uint32_t nowMs);
    void setListenOnly(bool listenOnly);
    void loadBusModeNvs();
    void saveBusModeNvs();
    void loadMarriageNvs();
    void saveMarriageNvs(bool force = false);
    void syncDiagMarriageState();
    void applyBusModeConfig(uint8_t dbgMode, uint8_t txFlags, uint32_t nowMs);

    static bool diagCanTxCb(uint16_t canId, const uint8_t data[8], uint8_t dlc, void* ctx);
    static bool scannerTxCb(uint16_t canId, const uint8_t data[8], uint8_t dlc, void* ctx);
    static void obusEventCb(const IcmObusEventPayload& evt, void* ctx);
    static void marriageSyncCb(const IcmMarriageSyncPayload& syncEvt, void* ctx);
    static void didChangedCb(void* ctx);

    void appendLogBatch(uint16_t canId, const uint8_t* data, uint8_t dlc, bool selfTx, uint32_t nowMs);
    void flushLogBatch();
    void emitCheckControlEdgeIfNeeded(uint16_t canId, const uint8_t* data, uint8_t dlc, uint32_t nowMs);
    bool isFlasherDiagRespId(uint16_t id) const;
    void forwardDiagFrame(uint16_t canId, const uint8_t* data, uint8_t dlc, uint32_t nowMs);
    void learnInjectedTxId(uint16_t canId);
    bool waitTxDrained(uint32_t timeoutMs);
    void decodePBusFrame(const twai_message_t& msg, uint32_t nowMs);
    void handleImmo0x480(const uint8_t* data, uint8_t dlc);
    void handleImmo0x488(const uint8_t* data, uint8_t dlc);
    void handleCrankCmd(const IcmCrankCmdPayload& cmd, uint32_t nowMs);
    void serviceCrank(uint32_t nowMs);
    void serviceCrankActuation(uint32_t nowMs);
    bool isAutoGearParkedOrNeutral(uint32_t nowMs) const;
    bool sendCim245Cmd(uint8_t sid);
    bool sendCrank380Frame(uint8_t sysPwrMode);
    void stopCrankNow(uint32_t nowMs, bool enterCooldown);
    void serviceSynthBurst(uint32_t nowMs);
    void servicePeriodic740(uint32_t nowMs);
    void serviceT8Card7Poll(uint32_t nowMs, bool card7Allowed);
    void handleT8CanReply7E8(const uint8_t* d, uint8_t dlc, uint32_t nowMs);
    void emitT8LiveIfNeeded(uint32_t nowMs, bool force = false);

    IcmRouter*           router_        = nullptr;
    IcmObusDiagResponder diag_{};
    IcmGocanScanner      scanner_{};
    Preferences          prefs_{};
    bool                 marMarried_    = false;
    uint16_t             marCodeA_      = 0U;
    uint16_t             marCodeB_      = 0U;
    uint16_t             fakeCodeA_     = 0U;
    uint16_t             fakeCodeB_     = 0U;
    char                 marVin_[18]{};
    bool                 hasSavedMar_   = false;
    bool                 twaiReady_     = false;
    bool                 listenOnly_    = true;
    bool                 busOff_        = false;
    bool                 rawStreamEnabled_ = false;
    bool                 flashSafeMode_    = false;
    uint32_t             bitrate_          = kNominalBitrate;
    uint32_t             rawStreamLeaseMs_ = 0;
    uint32_t             flashSafeLeaseMs_ = 0;
    uint32_t             rxFrames_      = 0;
    uint32_t             txFrames_      = 0;
    uint32_t             dropCount_     = 0;
    uint32_t             inhibitedTx_   = 0;
    bool                 diagBypassOnce_= false;
    uint16_t             learnedRespId_ = 0;
    uint16_t             learnedUudtId_ = 0;
    uint32_t             lastRxMs_      = 0;
    uint32_t             lastExternalRxMs_ = 0;
    bool                 hasExternalRx_    = false;
    bool                 wokeFromSleepEdge_= false;
    bool                 uartSleepActive_  = false;
    uint32_t             lastStatusMs_  = 0;
    uint32_t             twaiBusErr_    = 0;
    uint8_t              twaiState_     = 0xFFU;
    uint8_t              twaiTxErr_     = 0;
    uint8_t              twaiRxErr_     = 0;
    bool                 txFailPending_ = false;  // TWAI_ALERT_TX_FAILED seen; cleared by the next external RX
    uint32_t             lastTxFailMs_  = 0;
    uint32_t             lastTxAttemptMs_ = 0;
    uint32_t             lastTxAbortMs_ = 0;
    bool                 errPassive_    = false;  // TWAI_ALERT_ERR_PASS / counters >= 128
    bool                 prevHealthy_   = false;
    uint16_t             lastRxIds_[4]{ 0xFFFFU, 0xFFFFU, 0xFFFFU, 0xFFFFU };

    // Edge-only Check Control shadow (when rawStreamEnabled_ == false)
    uint8_t              lastCc2F0_[3]{};
    bool                 haveCc2F0Shadow_  = false;
    uint8_t              lastCc301Byte0_   = 0;
    bool                 haveCc301Shadow_  = false;
    uint8_t              lastCc320Byte3_   = 0;
    bool                 haveCc320Shadow_  = false;

    // Passive T8 Boost 0x301 + passive IAT
    float                baroKpa_          = 101.3f;
    int16_t              passiveBoostPsiX10_= 0;
    int16_t              iatC_             = -99;
    uint32_t             lastExtTesterMs_  = 0;
    uint32_t             last301Ms_        = 0;
    uint32_t             lastIatMs_        = 0;

    // UI Bus Mode & Card-7-Only Non-Blocking Trionic 8 Poller
    enum T8PollState : uint8_t {
        T8_POLL_IDLE = 0,
        T8_POLL_WAIT_REPLY,
        T8_POLL_WAIT_CF
    };
    enum T8PollItem : uint8_t {
        T8_ITEM_IGN = 0,
        T8_ITEM_KNK = 1,
        T8_ITEM_MIS = 2
    };
    uint8_t               uiBusModeFlags_    = 0U;
    uint32_t              lastUiBusModeMs_   = 0U;
    bool                  wasCard7PollAllowed_ = false;
    T8PollState           t8State_           = T8_POLL_IDLE;
    T8PollItem            t8CurItem_         = T8_ITEM_IGN;
    uint8_t               t8NextSlot_        = 0U;
    uint32_t              t8ReqAddr_         = 0UL;
    uint8_t               t8ReqLen_          = 0U;
    bool                  t8ReqIsObd0E_      = false;
    uint32_t              t8LastPollTxMs_    = 0U;
    uint32_t              t8ReqStartMs_      = 0U;
    uint8_t               t8IsoExpLen_       = 0U;
    uint8_t               t8IsoRxLen_        = 0U;
    uint8_t               t8IsoNextSeq_      = 1U;
    uint8_t               t8IsoBuf_[16]{};
    uint8_t               t8TimeoutStreak_   = 0U;
    bool                  t8ErrNotified_     = false;
    IcmTelemT8LivePayload t8Live_{};
    bool                  t8LiveDirty_       = false;
    uint32_t              lastT8EmitMs_      = 0U;

    IcmCanLogBatchPayload batch_{};
    uint32_t              batchStartMs_ = 0;

    IcmTelemPbusPayload   telem_{};
    uint32_t              lastTelemMs_  = 0;
    uint8_t               powerMode_    = ICM_PWR_SLEEP_OFF;
    bool                  havePowerState_= false;

    uint8_t               lastChal4_[4]{};
    uint8_t               lastExpectedResp4_[4]{};
    bool                  haveChallenge_ = false;

    // Verified P-Bus 0x245 ($28/$3E/$20) + 0x380 (CRANK) Push-to-Start state & Car-Safe DEBUG Bus Mode
    enum CrankPhase : uint8_t {
        CRANK_PHASE_IDLE          = 0,
        CRANK_PHASE_WAIT_AFTER_28 = 1,
        CRANK_PHASE_REARM         = 2,
        CRANK_PHASE_ASSERT        = 3,
        CRANK_PHASE_RELEASE       = 4
    };
    uint8_t               specialFlags_             = 0U;
    uint8_t               debugMode_                = DEFAULT_DEBUG_BUS_MODE;
    uint8_t               busTxFlags_               = DEFAULT_BUS_TX_FLAGS;
    uint32_t              lastS3HbMs_               = 0U;
    uint32_t              lastPowerStateMs_         = 0U;
    uint32_t              last110ValidMs_           = 0U;
    uint32_t              lastRpmValidMs_           = 0U;
    uint32_t              last280ValidMs_           = 0U;
    uint32_t              last320ValidMs_           = 0U;
    uint32_t              zeroSpeedSinceMs_         = 0U;
    uint32_t              last740TxMs_              = 0U;
    uint8_t               lastRx380_[8]{};
    bool                  haveRx380_                = false;
    uint32_t              lastRx380Ms_              = 0U;
    uint8_t               crankBase380_[8]{};
    uint8_t               crankCnt380_              = 0U;
    bool                  engineRanThisIgnCycle_    = false;
    bool                  cimMuted28_               = false;
    CrankPhase            crankPhase_               = CRANK_PHASE_IDLE;
    uint8_t               crankRearmRem_            = 0U;
    uint8_t               crankReleaseStep_         = 0U;
    uint32_t              crankNextStepMs_          = 0U;
    uint32_t              lastCim3ETxMs_            = 0U;
    bool                  crankActive_              = false;
    bool                  requireStopBeforeNextHold_= false;
    bool                  forceTelemEmit_           = false;
    uint32_t              crankStartMs_             = 0U;
    uint32_t              lastCrankCmdMs_           = 0U;
    uint16_t              crankHoldTtlMs_           = PUSH_START_CMD_TTL_MS;
    uint32_t              crankCooldownUntilMs_     = 0U;

    // Bench selftest synthetic CAN->UART->SD burst (zero TWAI TX)
    bool                  synthActive_              = false;
    uint8_t               synthBatchCount_          = ICM_CAN_BATCH_MAX_RECORDS;
    uint16_t              synthIntervalMs_          = 20U;
    uint16_t              synthSeq_                 = 0U;
    uint32_t              synthEndMs_               = 0U;
    uint32_t              synthLastTxMs_            = 0U;
};

#endif // C6_PBUS_HPD_PBUS_DRIVER_H
