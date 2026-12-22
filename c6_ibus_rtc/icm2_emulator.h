#ifndef C6_IBUS_RTC_ICM2_EMULATOR_H
#define C6_IBUS_RTC_ICM2_EMULATOR_H

#include <Arduino.h>
#include <Preferences.h>
#include <stdint.h>
#include "driver/twai.h"

#include "../user_config.h"
#include "../shared_protocol.h"
#include "../common/icm_link.h"
#include "../common/icm_obus_diag.h"
#include "../common/icm_gocan_scanner.h"
#include "ibus_driver.h"
#include "rtc_ds1339.h"
#include "chime_driver.h"

class Icm2Emulator {
public:
    void begin(IcmRouter* router, IBusDriver* ibus, RtcDs1339* rtc, ChimeDriver* chime);
    static void loadSavedBusCfg(uint8_t& outDbgMode, uint8_t& outTxFlags);

    void onIBusFrame(const twai_message_t& msg, uint32_t nowMs);
    void onUartPacket(const IcmPacketHeader& hdr, const uint8_t* payload);
    void tick(uint32_t nowMs);

    bool isBusAwake() const { return busAwake_; }
    bool isBusyForSleep() const { return winActive_ || scanner_.isBusy() || flashSafeMode_; }
    void setUartSleepActive(bool sleeping) { uartSleepActive_ = sleeping; }
    bool isUartSleepActive() const { return uartSleepActive_; }
    bool isMarried() const { return (debugMode_ == ICM_DBG_ON_FAKE) ? true : married_; }
    uint8_t powerMode() const { return powerMode_; }
    const char* vin() const { return vinBuf_; }

private:
    static bool diagCanTxCb(uint16_t canId, const uint8_t data[8], uint8_t dlc, void* ctx);
    static bool scannerTxCb(uint16_t canId, const uint8_t data[8], uint8_t dlc, void* ctx);
    static void obusEventCb(const IcmObusEventPayload& evt, void* ctx);
    static void chimeEventCb(const IcmChimePayload& evt, void* ctx);

    void loadMarriageNvs();
    void saveMarriageNvs();
    void loadFakeCodesNvs();
    void saveFakeCodesNvs();
    uint16_t effectiveFakeCodeA() const;
    uint16_t effectiveFakeCodeB() const;
    void syncDiagMarriageState();
    void broadcastMarriageSync(IcmMarriageSyncAction act = ICM_MAR_ACT_STATUS);
    void broadcastFakeCodesSync();
    void setFlashSafeActive(bool en, uint32_t nowMs);
    void saveBusModeNvs();
    void applyBusModeConfig(uint8_t dbgMode, uint8_t txFlags, uint32_t nowMs);
    bool isFullBusMode() const {
        return (debugMode_ == ICM_DBG_OFF) || (debugMode_ == ICM_DBG_ON_FAKE);
    }
    bool isSidcControllerTxAllowed() const {
        return (busTxFlags_ & ICM_BUSTX_ICM2_PERIODIC) != 0U;
    }
    // 0x460 (Night Panel / dimmer) + 0x740 (SELECT): OFF, FAKE and "ON - ESP Button" (never Passive)
    bool isIllumSelectTxAllowed() const {
        return (debugMode_ != ICM_DBG_ON_PASSIVE) && isSidcControllerTxAllowed();
    }
    bool isFullIcm2CloneTxAllowed() const {
        return isFullBusMode() && ((busTxFlags_ & ICM_BUSTX_ICM2_PERIODIC) != 0U);
    }
    bool isIbusDiagAllowed() const { return (busTxFlags_ & ICM_BUSTX_VIRTUAL_OBUS) != 0U; }
    // 0x045 is an ICM2 head-unit identity frame: never in Passive (factory ICM2 may still be fitted)
    bool isMarriageTxAllowed() const { return !isPassiveMode() && (busTxFlags_ & ICM_BUSTX_MARRIAGE_045) != 0U; }
    bool isIcm2PeriodicTxAllowed() const { return isSidcControllerTxAllowed(); }
    bool isHvWakeAllowed() const { return (busTxFlags_ & ICM_BUSTX_HV_WAKE_100) != 0U && !isPassiveMode(); }
    bool isPassiveMode() const { return debugMode_ == ICM_DBG_ON_PASSIVE; }
    // 0x310 is the ONLY periodic frame in "ON - ESP Button"; full clone modes add 0x627/0x460/0x740/0x135/0x670
    bool is310TxAllowed() const { return !isPassiveMode() && isSidcControllerTxAllowed(); }
    bool isPassiveEspBtnAllowed() const { return (busTxFlags_ & ICM_BUSTX_ESP_BTN_PASSIVE) != 0U; }
    bool isEspBtnTxAllowed() const { return isPassiveMode() ? isPassiveEspBtnAllowed() : (is310TxAllowed() || isPassiveEspBtnAllowed()); }
    bool isAnyExtraLampEnabled() const {
        return (specialFlags_ & (ICM_SPEC_EXTRA_MASTER | ICM_SPEC_EXTRA_FRONT_FOG |
                                 ICM_SPEC_EXTRA_REAR_FOG | ICM_SPEC_EXTRA_REAR_BRAKE |
                                 ICM_SPEC_EXTRA_REAR_REVERSE)) != 0U;
    }
    // Role-based TX gating: Blinkers (Comfort Turn / Extra lighting / CHMSL 3-blink) runs when Master Blinkers
    // is enabled AND at least one comfort or extra lamp flag is active, plus lightingBaseTxAllowed() safety gates.
    bool isSpecialLightingAllowed() const {
        if ((busTxFlags_ & ICM_BUSTX_BLINKERS_MASTER) == 0U) return false;
        return (specialFlags_ & (ICM_SPEC_COMFORT_BLINKERS | ICM_SPEC_EXTRA_MASTER |
                                 ICM_SPEC_EXTRA_FRONT_FOG | ICM_SPEC_EXTRA_REAR_FOG |
                                 ICM_SPEC_EXTRA_REAR_BRAKE | ICM_SPEC_EXTRA_REAR_REVERSE |
                                 ICM_SPEC_CHMSL_3BLINK)) != 0U;
    }
    // GMLAN $28 DisableNormalCommunication tracker (functional 0x101 or physical 0x247), independent of
    // the disabled C6 diag responder. Cleared by $20 / $29 or a 15 s diagnostic-silence timeout.
    bool isCommMuted28Now() const { return diag_.isCommMuted28() || diagMute28_; }
    void noteDiagRequest(uint16_t canId, const uint8_t* data, uint8_t dlc, uint32_t nowMs);
    bool lightingBaseTxAllowed() const;
    static bool mirrorFresh(uint32_t lastRxMs, uint32_t nowMs, uint32_t maxAgeMs) {
        return lastRxMs != 0U && (nowMs - lastRxMs) <= maxAgeMs;
    }
    uint16_t currentSpeedKph10(uint32_t nowMs, bool& valid) const;
    void handleMarriage0x040(const uint8_t* data, uint8_t dlc, uint32_t nowMs);
    void handlePeerMarriage0x04x(uint16_t id, const uint8_t* data, uint8_t dlc, uint32_t nowMs);
    void transmitFake045Now(uint32_t nowMs);
    void handleDashButtonCmd(const IcmDashButtonPayload& cmd, uint32_t nowMs);
    void handleCustom310Cmd(const IcmCustom310Payload& cmd, uint32_t nowMs);
    bool txEsp310PulseNow(uint32_t nowMs);
    bool tx310Now(uint32_t nowMs);
    bool tx460Now(uint32_t nowMs);
    bool tx740Now(uint32_t nowMs);
    void handleWindowCtrlCmd(const IcmWindowCtrlPayload& cmd, uint32_t nowMs);
    void sendWindowAe(uint8_t doorNode, uint8_t dir);
    void sendWindowTesterPresent(uint8_t doorNode);
    void stopActiveWindow(uint32_t nowMs);

    void updatePowerState(uint32_t nowMs);
    void servicePeriodicIcm2Tx(uint32_t nowMs);
    void handleStalk290(const uint8_t* data, uint8_t dlc, uint32_t nowMs);
    void handleBlink211(const uint8_t* data, uint8_t dlc, uint32_t nowMs);
    void updateUnifiedBlinkPhase(uint8_t dir211, bool phaseOn, uint16_t halfMs, uint32_t nowMs);
    void sendComfort211(uint8_t dir, bool phaseOn, uint32_t nowMs);
    void stopComfort(uint32_t nowMs, bool sendOff);
    uint8_t  comfortTargetBlinks(uint32_t nowMs) const; // Base 3..5 (+2 >55 MPH when Highway Auto +2 ON)
    uint32_t comfortTapMaxMs() const;                   // 250 / 350 / 450 ms
    bool     comfortOppositeCancelOn() const { return (comfortBlinkCount_ & ICM_BLINK_OPT_NO_OPP_CANCEL) == 0U; }
    bool     comfortHighwayPlus2On() const   { return (comfortBlinkCount_ & ICM_BLINK_OPT_HIGHWAY_PLUS2) != 0U; }
    bool     comfortHazLatchAbortOn() const  { return (comfortBlinkCount_ & ICM_BLINK_OPT_NO_HAZ_ABORT) == 0U; }
    bool     extraFogLowSpeedOnly() const    { return (comfortBlinkCount_ & ICM_BLINK_OPT_FOG_ALL_SPEEDS) == 0U; }
    uint32_t comfortHardTimeoutMs() const;              // 3500 ms for 3 flashes, +1200 ms per extra flash
    uint32_t comfortMirrorMaxAgeMs() const;             // 0x211 RMW mirror age for the running sequence
    void serviceComfortAndLighting(uint32_t nowMs);
    void syncExtra300(uint32_t nowMs, bool fromRx300);
    void syncExtra370(uint32_t nowMs, bool fromRx370);
    void syncUnified091(uint32_t nowMs, bool fromRx091);
    void releaseAllLightingOverrides(uint32_t nowMs);
    void emitPowerState(uint32_t nowMs);
    void emitTelemFull(uint32_t nowMs);
    void emitLogFlush(uint8_t reason);
    uint16_t computeTelltaleBits(bool ibusOk, bool pbusOk, int16_t coolantC, uint16_t rpm) const;

    IcmRouter*           router_ = nullptr;
    IBusDriver*          ibus_   = nullptr;
    RtcDs1339*           rtc_    = nullptr;
    ChimeDriver*         chime_  = nullptr;
    IcmObusDiagResponder diag_{};
    IcmGocanScanner      scanner_{};
    Preferences          prefs_{};

    // Marriage 0x040 -> 0x045 (1:1 Virginized & Tech 2 Marriable)
    bool     married_                = false;
    uint16_t marriageCodeA_          = 0U;
    uint16_t marriageCodeB_          = 0U;
    uint16_t pendingCodeA_           = 0U;
    uint16_t tentativeCodeB_         = 0U;
    uint32_t learnArmedUntilMs_      = 0U;
    uint32_t mismatchLockoutUntilMs_ = 0U;
    uint32_t lastMarriageSyncMs_     = 0U;
    uint16_t fakeCodeA_              = 0U;
    uint16_t fakeCodeB_              = 0U;
    bool     pendingFake045_         = false;
    uint32_t pendingFake045DueMs_    = 0U;

    // Power & 3-second Turtle shutdown / 15-second no-key wake state
    uint8_t  powerMode_      = ICM_PWR_SLEEP_OFF;
    uint8_t  key060_[3]{};
    uint8_t  ism090_         = 0;
    uint8_t  ign140_         = 0;
    uint16_t batteryMv_      = 0;
    uint32_t last060Ms_      = 0;
    uint32_t last090Ms_      = 0;
    uint32_t ignOnSinceMs_   = 0;
    uint32_t last140Ms_      = 0;
    uint32_t last108Ms_      = 0;
    uint32_t keyOutStartMs_  = 0;
    uint32_t noKeyWakeUntilMs_ = 0;
    bool     busAwake_       = false;
    bool     prevBusAwake_   = false;
    bool     prevIbusHealthy_= false;
    uint8_t  prevPowerModeForRtc_ = ICM_PWR_SLEEP_OFF;
    bool     sidSleeping_    = false;

    // ICM2 TX Contract (0x460, 0x310, 0x627, 0x740, 0x135)
    bool     nightPanelOn_     = false;
    uint8_t  instBrt_          = 255;
    uint8_t  ambientLvl_       = 0x03;
    bool     headlights370On_  = false;
    bool     espUserHeld_       = false;
    bool     espOffActiveOnBus_ = false;
    uint8_t  espStartInd210_    = 0xFFU;
    bool     espToggledBy210_   = false;
    uint32_t espMinHoldUntilMs_ = 0U;
    uint32_t espHardCapUntilMs_ = 0U;
    uint32_t espReinforceTxAtMs_= 0U;
    bool     clearUserHeld_     = false;
    bool     clearActiveOnBus_  = false;
    uint32_t clearMinHoldUntilMs_ = 0U;
    uint32_t clearHardCapUntilMs_ = 0U;
    bool     customActiveOnBus_ = false;
    uint32_t customHoldUntilMs_ = 0U;
    bool     serviceResetReq_  = false;
    bool     serviceResetAck_  = false;
    bool     moreAuxOn_        = false;
    bool     have210_          = false;
    uint8_t  espInd210_        = 0;
    bool     doorsLocked320_   = false;
    bool     serviceDue440_    = false;
    bool     srsFault070_      = false;
    bool     absFault091_      = false;
    bool     engineRun108_     = false;
    bool     chargeWarn140_    = false;
    bool     oilWarn170_       = false;
    bool     hotWarn170_       = false;
    bool     gearboxWarn230_   = false;
    bool     lowCoolant440_    = false;
    bool     lowBrakeFluid440_ = false;
    uint16_t lastTelltales_    = 0U;
    bool     prevLeftLampOn_   = false;
    bool     prevRightLampOn_  = false;
    bool     prevEmitIbusOk_   = false;
    bool     prevEmitPbusOk_   = false;
    bool     forceTelemEmit_   = false;
    uint8_t  unitCfg_          = UI_USE_IMPERIAL_MPG ? 0x20U : 0x10U;
    uint8_t  doorLockMask_     = 0x00U;
    bool     unitCfgExplicit_  = false;  // 0x310 b0[5:4] = 0x00 (idle) until the UI pushes a unit config
    uint8_t  custom310Image_[8]{0x00, 0x00, 0x00, 0x42, 0x40, 0x00, 0x00, 0x00};
    bool     hasCustom310_     = false;
    uint8_t  raw310_[8]{0x00, 0x00, 0x00, 0x42, 0x40, 0x00, 0x00, 0x00};
    uint8_t  raw310Dlc_        = 8U;
    uint32_t last310RxMs_      = 0U;
    bool     have310_          = false;

    // Closed-loop ACC status mirror (0x400, 0x545, 0x575) forwarded rate-limited to S3 AccAutoManager
    uint8_t  lastAcc400_[3]{};
    uint8_t  lastAcc545_[8]{};
    uint8_t  lastAcc575_       = 0xFFU;
    uint32_t lastAcc400FwdMs_  = 0U;
    uint32_t lastAcc545FwdMs_  = 0U;
    uint32_t lastAcc575FwdMs_  = 0U;

    bool     dirty460_         = true;
    bool     dirty310_         = true;
    bool     dirty740_         = true;
    uint32_t last460TxMs_      = 0;
    uint32_t last310TxMs_      = 0;
    uint32_t last627TxMs_      = 0;
    uint32_t last740TxMs_      = 0;
    uint32_t last135TxMs_      = 0;
    uint8_t  variant210_       = 0;
    bool     rhdVehicle_       = false;

    // Decoded I-Bus vehicle telemetry
    int16_t  coolantC_         = -99;
    int16_t  ambientC_         = -99;
    int8_t   remFuelPct_       = -1;
    bool     lowFuel_          = false;
    uint32_t usedFuelMl_       = 0;
    uint16_t prevUsedRaw535_   = 0;
    bool     haveUsedRaw535_   = false;
    uint32_t usedFuelSubMlRem_ = 0;
    uint16_t ibusRpm_          = 0;
    uint16_t ibusSpeedKph10_   = 0;
    bool     ibusSpdValid_     = false;
    uint8_t  ibusSpdRejects_   = 0;
    uint16_t ibusSpdCandidate_ = 0;
    bool     ibusMil_          = false;
    bool     brake380_         = false;
    bool     parkBrake300_     = false;
    bool     brake091_         = false;
    bool     leftStalk_        = false;
    bool     rightStalk_       = false;
    bool     leftBlink211_     = false;
    bool     rightBlink211_    = false;
    uint32_t blink211UntilMs_  = 0;
    uint8_t  doorMask_         = 0;
    uint16_t turboRaw180_      = 0;
    uint16_t turboIdleBase_    = 0;
    uint16_t turboPeakRaw_     = 100;
    uint8_t  ibusGear230_      = 0;
    uint32_t nodeAliveMask_    = 0;

    // VIN assembly (0x690 + 0x700)
    char     vinBuf_[18]{};
    char     lastBroadcastVin_[18]{};
    bool     haveVin690_       = false;
    bool     haveVin700_       = false;
    bool     vinSent_          = false;

    // Window $AE safety timeout & periodic hold state
    bool     winActive_          = false;
    uint8_t  winDoorNode_        = ICM_WIN_DDM;
    uint8_t  winDir_             = ICM_WIN_STOP;
    uint32_t winExpiresMs_       = 0;
    uint32_t winConfirmAtMs_     = 0;
    uint32_t winNextKeepAliveMs_ = 0;
    uint32_t winStopRepeatAtMs_  = 0;
    uint8_t  winStopDoorNode_    = ICM_WIN_DDM;

    // Peer P-Bus telemetry from Node 1
    IcmTelemPbusPayload pbusTelem_{};
    uint32_t lastPbusTelemMs_  = 0;
    uint32_t lastC1HbMs_       = 0;
    bool     c1HbPbusOk_       = false;
    uint16_t prevPbusRpm_      = 0;

    uint32_t lastPowerEmitMs_  = 0;
    uint32_t lastTelemEmitMs_  = 0;
    uint8_t  lastPowerModeEmitted_ = 0xFFU;
    uint8_t  lastPowerFlagsEmitted_= 0xFFU;

    // Milestone 3 SPECIAL config + operational I-Bus lighting state & Car-Safe DEBUG Bus Mode
    uint8_t  specialFlags_        = 0U;
    uint8_t  debugMode_           = DEFAULT_DEBUG_BUS_MODE;
    uint8_t  busTxFlags_          = DEFAULT_BUS_TX_FLAGS;
    bool     flashSafeMode_       = false;
    uint32_t flashSafeLeaseMs_    = 0U;
    uint8_t  rawCim091_[8]{};
    uint8_t  rawCim091Dlc_        = 4U;
    uint32_t last091RxMs_         = 0U;
    bool     haveCim091_          = false;
    bool     driverBrake091_      = false;
    uint8_t  rawBcm300_[8]{};
    uint8_t  rawBcm300Dlc_        = 2U;
    uint32_t last300RxMs_         = 0U;
    bool     haveBcm300_          = false;
    uint8_t  rawUec370_[8]{};
    uint8_t  rawUec370Dlc_        = 4U;
    uint32_t last370RxMs_         = 0U;
    bool     haveUec370_          = false;
    uint8_t  raw211_[8]{};
    uint8_t  raw211Dlc_           = 4U;
    uint32_t last211RxMs_         = 0U;
    bool     have211_             = false;
    uint8_t  ovr300Mask_          = 0U;
    uint32_t fogAssistStartMs_    = 0U;
    bool     fogTimeoutLatched_   = false;
    uint32_t comfortStartMs_      = 0U;

    // Comfort Blinkers (0x290 stalk tap -> 0x211 N-cycle extension, N = comfortTargetBlinks())
    uint8_t  comfortBlinkCount_   = 0U; // Packed comfort flashes + tap window + blinker option flags
    uint8_t  comfortActiveTarget_ = 3U; // Latched flash target for the running comfort sequence
    uint8_t  stalkPressDir_       = 0U; // 0=none, 1=left, 2=right
    uint32_t stalkPressStartMs_   = 0U;
    uint8_t  stalkBcmBlinks_      = 0U;
    bool     suppressTapArm_      = false;
    uint8_t  comfortDir_          = 0U; // 0=idle, 1=left, 2=right
    bool     comfortPhaseOn_      = false;
    uint8_t  comfortPulsesRem_    = 0U;
    uint32_t nextComfortEdgeMs_   = 0U;
    bool     hazard211Active_     = false;
    uint8_t  last211B3_           = 0x43U;
    uint16_t last211HalfMs_       = 330U;
    uint32_t last211OnEdgeMs_     = 0U;
    uint32_t last211OffEdgeMs_    = 0U;

    // Unified 0x211 blink phase lock for EXTRA blinkers
    bool     blinkSessionActive_  = false;
    bool     blinkPhaseOn_        = false;
    uint8_t  blinkDir_            = 0U; // 0=off, 1=left, 2=right, 3=hazard
    uint32_t blinkSessionExpMs_   = 0U;

    // Reactive baseline-override trackers (0x300, 0x370, 0x091)
    bool     ovr300Active_        = false;
    bool     lastOvr300On_        = false;
    bool     ovr370Active_        = false;
    bool     lastOvr370On_        = false;
    bool     ovr091Active_        = false;
    bool     lastOvr091On_        = false;

    // HIGH MIDDLE 3 BLINK (CHMSL via 0x091 b1[7] + 6s / >5mph cooldown)
    bool     chmslArmed_          = true;
    bool     chmslStrobeActive_   = false;
    uint32_t chmslStartMs_        = 0U;
    uint8_t  chmslLastStep_       = 0xFFU;
    uint32_t brakeReleasedMs_     = 0U;
    uint8_t  lastPbusCrankSt_     = 0U;

    // GMLAN $28 normal-communication mute (pauses MORE BLINKS + 0x045 during diag sessions)
    bool     diagMute28_          = false;
    uint32_t diagMute28LastMs_    = 0U;
    bool     uartSleepActive_     = false;
};

#endif // C6_IBUS_RTC_ICM2_EMULATOR_H
