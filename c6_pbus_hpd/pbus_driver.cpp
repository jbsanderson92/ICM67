#include "pbus_driver.h"
#include <math.h>
#include <string.h>

namespace {
const QscanNodeDef kPBusQscanNodes[] = {
    { "ECM", 0x7E0U, 0x7E8U, 0x5E8U },
    { "TCM", 0x7E1U, 0x7E9U, 0x5E9U },
    { "ESP", 0x243U, 0x643U, 0x543U },
    { "CIM", 0x245U, 0x645U, 0x545U }   // Saab 9-3 CIM on P-Bus (CIM on I-Bus is 0x241/0x641)
};

int16_t decodeT8BoostMeter301Byte1(uint8_t b1) {
    // Inverse piecewise map of B207r BoostMeterCal in 0.1 PSI units:
    // 0..48 -> -2.9..0.0 PSI, 48..199 -> 0.0..+14.5 PSI, 199..255 -> +14.5..+20.3 PSI
    float psi = 0.0f;
    if (b1 <= 48U) {
        psi = -2.9f + (static_cast<float>(b1) * (2.9f / 48.0f));
    } else if (b1 <= 199U) {
        psi = static_cast<float>(b1 - 48U) * (14.5f / 151.0f);
    } else {
        psi = 14.5f + (static_cast<float>(b1 - 199U) * (5.8f / 56.0f));
    }
    return static_cast<int16_t>(lroundf(psi * 10.0f));
}
} // namespace

bool PBusDriver::diagCanTxCb(uint16_t canId, const uint8_t data[8], uint8_t dlc, void* ctx) {
    PBusDriver* self = static_cast<PBusDriver*>(ctx);
    return self ? self->transmit(canId, data, dlc, true) : false;
}

// Quick DTC SCAN/CLEAR only: temporary user-initiated diagnostic bypass of the Passive TX inhibit.
bool PBusDriver::scannerTxCb(uint16_t canId, const uint8_t data[8], uint8_t dlc, void* ctx) {
    PBusDriver* self = static_cast<PBusDriver*>(ctx);
    if (!self || !self->scanner_.isBusy()) return false;
    self->diagBypassOnce_ = true;
    const bool ok = self->transmit(canId, data, dlc, true);
    self->diagBypassOnce_ = false;
    return ok;
}

void PBusDriver::obusEventCb(const IcmObusEventPayload& evt, void* ctx) {
    PBusDriver* self = static_cast<PBusDriver*>(ctx);
    if (self && self->router_) {
        self->router_->send(ICM_NODE_S3_MASTER, ICM_MSG_OBUS_EVENT, ICM_FLAG_HIGH_PRIO, &evt, sizeof(evt));
    }
}

void PBusDriver::marriageSyncCb(const IcmMarriageSyncPayload& syncEvt, void* ctx) {
    PBusDriver* self = static_cast<PBusDriver*>(ctx);
    if (!self) return;
    if (syncEvt.action == ICM_MAR_ACT_VIRGINIZE) {
        self->marMarried_ = false;
        self->marCodeA_   = 0U;
        self->marCodeB_   = 0U;
        self->diag_.clearMarriageTokens();
        self->saveMarriageNvs(true);
    } else if (syncEvt.action == ICM_MAR_ACT_SET_VIN) {
        strncpy(self->marVin_, syncEvt.vin, 17);
        self->marVin_[17] = '\0';
        self->saveMarriageNvs(true);
    }
    if (self->router_) {
        self->router_->send(ICM_NODE_BROADCAST, ICM_MSG_MARRIAGE_SYNC, ICM_FLAG_HIGH_PRIO, &syncEvt, sizeof(syncEvt));
    }
}

void PBusDriver::didChangedCb(void* ctx) {
    PBusDriver* self = static_cast<PBusDriver*>(ctx);
    if (self) {
        self->saveMarriageNvs(true);
    }
}

bool PBusDriver::installTwaiDriver(bool listenOnly) {
    digitalWrite(PIN_C6_1_PBUS_TX, HIGH);
    pinMode(PIN_C6_1_PBUS_TX, OUTPUT);
    pinMode(PIN_C6_1_PBUS_RX, INPUT_PULLUP);

    twai_general_config_t g = TWAI_GENERAL_CONFIG_DEFAULT(
        static_cast<gpio_num_t>(PIN_C6_1_PBUS_TX),
        static_cast<gpio_num_t>(PIN_C6_1_PBUS_RX),
        listenOnly ? TWAI_MODE_LISTEN_ONLY : TWAI_MODE_NORMAL);
    g.rx_queue_len = 256;
    g.tx_queue_len = 32;
    // Honest link-state alerts (consumed non-blocking in poll(); no callbacks / no extra tasks)
    g.alerts_enabled = TWAI_ALERT_TX_FAILED | TWAI_ALERT_ERR_PASS | TWAI_ALERT_ERR_ACTIVE |
                       TWAI_ALERT_BUS_OFF | TWAI_ALERT_BUS_RECOVERED;

    twai_timing_config_t t = TWAI_TIMING_CONFIG_500KBITS();
#if SOC_TWAI_CLK_SUPPORT_XTAL
    t.clk_src = TWAI_CLK_SRC_XTAL;
#endif
    if (bitrate_ != kNominalBitrate && !icm_twai_timing_for_bitrate(bitrate_, t)) {
        bitrate_ = kNominalBitrate;   // unreachable rate: fall back to the 500k default timing
    }
    twai_filter_config_t f = TWAI_FILTER_CONFIG_ACCEPT_ALL();
    if (twai_driver_install(&g, &t, &f) != ESP_OK) {
        twaiReady_  = false;
        listenOnly_ = listenOnly;
        return false;
    }
    twaiReady_  = (twai_start() == ESP_OK);
    listenOnly_ = listenOnly;
    busOff_     = false;
    errPassive_ = false;
    twaiState_  = twaiReady_ ? static_cast<uint8_t>(TWAI_STATE_RUNNING) : 0xFFU;
    return twaiReady_;
}

void PBusDriver::setListenOnly(bool listenOnly) {
    if (twaiReady_ && listenOnly == listenOnly_) {
        return;
    }
    if (twaiReady_) {
        twai_stop();
        twai_driver_uninstall();
        twaiReady_ = false;
    }
    installTwaiDriver(listenOnly);
}

void PBusDriver::loadBusModeNvs() {
    // Diagnostic-safe boot default: ALWAYS start in PASSIVE (zero P-Bus TX on boot)
    debugMode_  = ICM_DBG_ON_PASSIVE;
    busTxFlags_ = 0x00U;
}

void PBusDriver::saveBusModeNvs() {
    if (prefs_.begin("icm2_p1", false)) {
        prefs_.putUChar("dbg", debugMode_);
        prefs_.putUChar("txf", busTxFlags_);
        prefs_.end();
    }
}

namespace {
struct PersistedPbusMarriageV1 {
    uint32_t            magic;
    uint8_t             married;
    uint16_t            codeA;
    uint16_t            codeB;
    char                vin[18];
    IcmPersistedDiagDids dids;
    uint8_t             crc8;
};
constexpr uint32_t kPbusMarMagic = 0x504D4152UL; // 'PMAR'
PersistedPbusMarriageV1 s_lastSavedPbusMar{};
} // namespace

void PBusDriver::loadMarriageNvs() {
    marMarried_ = (ICM2_DEFAULT_MARRIED != 0);
    marCodeA_   = ICM2_MARRIAGE_SECRET;
    marCodeB_   = ICM2_MARRIAGE_RESPONSE;
    if (marMarried_ && marCodeA_ == 0U) {
        marCodeA_ = 0xA55AU;
    }
    memset(marVin_, 0, sizeof(marVin_));
    strncpy(marVin_, USER_VEHICLE_VIN, 17);
    marVin_[17]  = '\0';
    hasSavedMar_ = false;

    if (prefs_.begin("icm2_p1", true)) {
        PersistedPbusMarriageV1 m{};
        const size_t n = prefs_.getBytes("mar_p1", &m, sizeof(m));
        prefs_.end();
        if (n == sizeof(PersistedPbusMarriageV1) && m.magic == kPbusMarMagic) {
            const uint8_t crc = icm_crc8_j1850(reinterpret_cast<const uint8_t*>(&m), sizeof(m) - 1U);
            if (crc == m.crc8) {
                marMarried_ = (m.married != 0U) && (m.codeA != 0x0000U) && (m.codeA != 0xFFFFU);
                marCodeA_   = marMarried_ ? m.codeA : 0U;
                marCodeB_   = marMarried_ ? m.codeB : 0U;
                m.vin[17]   = '\0';
                if (strlen(m.vin) >= 11U) {
                    strncpy(marVin_, m.vin, 17);
                    marVin_[17] = '\0';
                }
                diag_.importDids(m.dids);
                s_lastSavedPbusMar = m;
                hasSavedMar_       = true;
            }
        }
    }
    diag_.setVin(marVin_);
    syncDiagMarriageState();
}

void PBusDriver::syncDiagMarriageState() {
    const bool isFake = (debugMode_ == ICM_DBG_ON_FAKE);
    diag_.setFakeMarriedMode(isFake);
    if (isFake) {
        uint16_t effA = fakeCodeA_;
        if (effA == 0x0000U || effA == 0xFFFFU) {
            effA = (marMarried_ && marCodeA_ != 0x0000U && marCodeA_ != 0xFFFFU)
                       ? marCodeA_
                       : ((ICM2_MARRIAGE_SECRET != 0x0000U && ICM2_MARRIAGE_SECRET != 0xFFFFU)
                              ? ICM2_MARRIAGE_SECRET
                              : 0xA55AU);
        }
        uint16_t effB = fakeCodeB_;
        if (effB == 0x0000U || effB == 0xFFFFU) {
            effB = (marMarried_ && marCodeB_ != 0x0000U && marCodeB_ != 0xFFFFU) ? marCodeB_ : effA;
        }
        diag_.setMarriageState(true, effA, effB);
    } else {
        diag_.setMarriageState(marMarried_, marCodeA_, marCodeB_);
    }
}

void PBusDriver::saveMarriageNvs(bool force) {
    PersistedPbusMarriageV1 m{};
    m.magic   = kPbusMarMagic;
    m.married = marMarried_ ? 1U : 0U;
    m.codeA   = marCodeA_;
    m.codeB   = marCodeB_;
    memcpy(m.vin, marVin_, 18);
    diag_.exportDids(m.dids);
    m.crc8    = icm_crc8_j1850(reinterpret_cast<const uint8_t*>(&m), sizeof(m) - 1U);

    if (!force && hasSavedMar_ && memcmp(&m, &s_lastSavedPbusMar, sizeof(m)) == 0) {
        return;
    }
    if (prefs_.begin("icm2_p1", false)) {
        prefs_.putBytes("mar_p1", &m, sizeof(m));
        prefs_.end();
        s_lastSavedPbusMar = m;
        hasSavedMar_       = true;
    }
}

void PBusDriver::applyBusModeConfig(uint8_t dbgMode, uint8_t txFlags, uint32_t nowMs) {
    if (dbgMode > ICM_DBG_MODE_MAX) dbgMode = ICM_DBG_ON_PASSIVE;
    txFlags &= 0x7FU;
    const bool changed = (dbgMode != debugMode_) || (txFlags != busTxFlags_);
    debugMode_  = dbgMode;
    busTxFlags_ = txFlags;
    if (changed) {
        saveBusModeNvs();
    }

    // Keep P-Bus TWAI in TWAI_MODE_NORMAL with strict software TX gating so user-initiated QuickDtc & Push-Start work in all modes
    (void)nowMs;
    if ((busTxFlags_ & ICM_BUSTX_T8_CARD7_POLL) == 0U) {
        t8State_ = T8_POLL_IDLE;
    }
    setListenOnly(false);
    const bool allowObus = (busTxFlags_ & ICM_BUSTX_VIRTUAL_OBUS) != 0U;
    diag_.setPermissions(allowObus, allowObus);
    syncDiagMarriageState();
}

bool PBusDriver::begin(IcmRouter* router) {
    router_            = router;
    rawStreamEnabled_  = false;
    flashSafeMode_     = false;
    rawStreamLeaseMs_  = 0;
    haveCc2F0Shadow_   = false;
    haveCc301Shadow_   = false;
    haveCc320Shadow_   = false;
    baroKpa_           = 101.3f;
    passiveBoostPsiX10_= 0;
    iatC_              = -99;
    lastExtTesterMs_   = 0;
    last301Ms_         = 0;
    lastIatMs_         = 0;
    uiBusModeFlags_    = 0U;
    lastUiBusModeMs_   = 0U;
    wasCard7PollAllowed_ = false;
    t8State_           = T8_POLL_IDLE;
    t8CurItem_         = T8_ITEM_IGN;
    t8NextSlot_        = 0U;
    t8ReqAddr_         = 0UL;
    t8ReqLen_          = 0U;
    t8ReqIsObd0E_      = false;
    t8LastPollTxMs_    = 0U;
    t8ReqStartMs_      = 0U;
    t8IsoExpLen_       = 0U;
    t8IsoRxLen_        = 0U;
    t8IsoNextSeq_      = 1U;
    t8TimeoutStreak_   = 0U;
    t8ErrNotified_     = false;
    memset(&t8Live_, 0, sizeof(t8Live_));
    if (T8_ADDR_KNKDET_CNT == 0UL) t8Live_.flags |= ICM_T8_LIVE_KNK_UNCFG;
    if (T8_ADDR_MISSF_CNT == 0UL)  t8Live_.flags |= ICM_T8_LIVE_MIS_UNCFG;
    t8LiveDirty_       = false;
    lastT8EmitMs_      = 0U;
    batch_.bus_id      = ICM_BUS_PBUS;
    batch_.count       = 0U;
    twaiState_         = 0xFFU;
    twaiBusErr_        = 0U;
    prevHealthy_       = false;
    lastExternalRxMs_  = 0U;
    hasExternalRx_     = false;
    wokeFromSleepEdge_ = false;
    uartSleepActive_   = false;
    lastTxAttemptMs_   = 0U;
    lastTxAbortMs_     = 0U;
    for (uint8_t i = 0; i < 4U; i++) {
        lastRxIds_[i] = 0xFFFFU;
    }
    telem_.coolant_c   = -99;
    telem_.atf_c       = -99;
    telem_.iat_c       = -99;
    telem_.ext_flags   = 0U;
    telem_.trans_warn  = 0U;
    telem_.boost_psi_x10 = 0;
    telem_.crank_status  = 0U;

    specialFlags_              = 0U;
    lastS3HbMs_                = 0U;
    lastPowerStateMs_          = 0U;
    last110ValidMs_            = 0U;
    lastRpmValidMs_            = 0U;
    last280ValidMs_            = 0U;
    last320ValidMs_            = 0U;
    zeroSpeedSinceMs_          = 0U;
    memset(lastRx380_, 0, sizeof(lastRx380_));
    haveRx380_                 = false;
    lastRx380Ms_               = 0U;
    memset(crankBase380_, 0, sizeof(crankBase380_));
    crankCnt380_               = 0U;
    engineRanThisIgnCycle_     = false;
    cimMuted28_                = false;
    crankPhase_                = CRANK_PHASE_IDLE;
    crankRearmRem_             = 0U;
    crankReleaseStep_          = 0U;
    crankNextStepMs_           = 0U;
    lastCim3ETxMs_             = 0U;
    crankActive_               = false;
    requireStopBeforeNextHold_ = false;
    forceTelemEmit_            = false;
    crankStartMs_              = 0U;
    lastCrankCmdMs_            = 0U;
    crankHoldTtlMs_            = PUSH_START_CMD_TTL_MS;
    crankCooldownUntilMs_      = 0U;
    havePowerState_            = false;
    synthActive_               = false;
    synthBatchCount_           = ICM_CAN_BATCH_MAX_RECORDS;
    synthIntervalMs_           = 20U;
    synthSeq_                  = 0U;
    synthEndMs_                = 0U;
    synthLastTxMs_             = 0U;

    // Recessive boot safety before twai_driver_install
#ifdef PIN_OPT_C6_1_STARTER_RELAY
    digitalWrite(PIN_OPT_C6_1_STARTER_RELAY, LOW);
    pinMode(PIN_OPT_C6_1_STARTER_RELAY, OUTPUT);
#endif
    digitalWrite(PIN_C6_1_PBUS_TX, HIGH);
    pinMode(PIN_C6_1_PBUS_TX, OUTPUT);
    pinMode(PIN_C6_1_PBUS_RX, INPUT_PULLUP);

    diag_.init(true, VIRTUAL_OBUS_NODE_MASK, diagCanTxCb, obusEventCb, this, marriageSyncCb);
    diag_.setDidChangedCallback(didChangedCb);
    loadMarriageNvs();
    scanner_.init(ICM_BUS_PBUS, kPBusQscanNodes,
                  sizeof(kPBusQscanNodes) / sizeof(kPBusQscanNodes[0]),
                  scannerTxCb, router_, this);

    loadBusModeNvs();
    const bool allowObus = (busTxFlags_ & ICM_BUSTX_VIRTUAL_OBUS) != 0U;
    diag_.setPermissions(allowObus, allowObus);
    syncDiagMarriageState();
    return installTwaiDriver(false);
}

void PBusDriver::setRawCanStreamEnabled(bool en, uint32_t nowMs) {
    rawStreamEnabled_ = en;
    if (en) {
        rawStreamLeaseMs_ = nowMs;
    } else {
        batch_.count = 0U;
    }
}

void PBusDriver::setFlashSafeMode(bool en, uint32_t nowMs) {
    if (en) {
        flashSafeLeaseMs_ = nowMs;
    }
    if (en == flashSafeMode_) {
        return;
    }
    if (en) {
        if (crankActive_ || cimMuted28_) {
            stopCrankNow(nowMs, false);
#if PUSH_START_PBUS_CRANK_ENABLE
            // Enqueue remaining RUN + 2x $20 release frames into TWAI TX FIFO before latching flashSafeMode_
            if (cimMuted28_) {
                sendCrank380Frame(0x02U);
                sendCim245Cmd(0x20U);
                sendCim245Cmd(0x20U);
                cimMuted28_       = false;
                crankPhase_       = CRANK_PHASE_IDLE;
                crankReleaseStep_ = 0U;
            }
#endif
        }
        flashSafeMode_ = true;
        scanner_.abort();
        synthActive_ = false;
        t8State_     = T8_POLL_IDLE;
        setListenOnly(false);
        diag_.setPermissions(false, false);
    } else {
        flashSafeMode_ = false;
        const bool allowObus = (busTxFlags_ & ICM_BUSTX_VIRTUAL_OBUS) != 0U;
        diag_.setPermissions(allowObus, allowObus);
        syncDiagMarriageState();
        if (bitrate_ != kNominalBitrate) {
            applyBitrate(kNominalBitrate);   // SD flasher session ended / S3 lost: never stay off-rate
        }
    }
}

uint8_t PBusDriver::applyBitrate(uint32_t bps) {
    twai_timing_config_t probe{};
    if (bps != kNominalBitrate && !icm_twai_timing_for_bitrate(bps, probe)) {
        return ICM_BITRATE_ST_UNSUPPORTED;
    }
    if (bps == bitrate_ && twaiReady_) {
        return ICM_BITRATE_ST_OK;
    }
    const bool lo = listenOnly_;
    if (twaiReady_) {
        twai_stop();
        twai_driver_uninstall();
        twaiReady_ = false;
    }
    batch_.count = 0U;
    bitrate_     = bps;
    if (installTwaiDriver(lo)) {
        return ICM_BITRATE_ST_OK;
    }
    bitrate_ = kNominalBitrate;
    installTwaiDriver(lo);
    return ICM_BITRATE_ST_TWAI_ERR;
}

void PBusDriver::handleBitrateCmd(const IcmCanBitratePayload& req) {
    IcmCanBitratePayload rep{};
    rep.bus_id = ICM_BUS_PBUS;
    rep.action = ICM_BITRATE_ACT_REPLY;
    rep.seq    = req.seq;
    if (req.action == ICM_BITRATE_ACT_RESTORE) {
        rep.status = applyBitrate(kNominalBitrate);
    } else if (req.action == ICM_BITRATE_ACT_SET) {
        rep.status = flashSafeMode_ ? applyBitrate(req.bitrate) : static_cast<uint8_t>(ICM_BITRATE_ST_NOT_SAFE);
    } else {
        return;
    }
    rep.bitrate = bitrate_;
    if (router_) {
        router_->send(ICM_NODE_S3_MASTER, ICM_MSG_CAN_BITRATE, ICM_FLAG_HIGH_PRIO, &rep, sizeof(rep));
    }
}

void PBusDriver::abortStalePendingTx(uint32_t nowMs) {
    if (!twaiReady_) return;
    (void)twai_clear_transmit_queue();
    twai_status_info_t st{};
    if (twai_get_status_info(&st) != ESP_OK) return;
    if (st.state == TWAI_STATE_BUS_OFF) {
        busOff_ = true;
        (void)twai_initiate_recovery();
        return;
    }
    if (st.state == TWAI_STATE_STOPPED) {
        (void)twai_start();
        return;
    }
    if (st.state == TWAI_STATE_RUNNING && st.msgs_to_tx > 0U && !listenOnly_ &&
        !hasExternalActivityWithin(nowMs, 500UL) &&
        (lastTxAbortMs_ == 0U || icm_elapsed_ms(nowMs, lastTxAbortMs_) >= 20UL)) {
        lastTxAbortMs_ = nowMs;
        (void)twai_stop();
        (void)twai_start();
    }
}

bool PBusDriver::ensureTwaiRunning() {
    if (!twaiReady_) return false;
    twai_status_info_t st{};
    if (twai_get_status_info(&st) != ESP_OK) {
        return false;
    }
    if (st.state == TWAI_STATE_BUS_OFF) {
        (void)twai_clear_transmit_queue();
        (void)twai_initiate_recovery();
        twaiState_  = static_cast<uint8_t>(st.state);
        twaiTxErr_  = (st.tx_error_counter > 255U) ? 255U : static_cast<uint8_t>(st.tx_error_counter);
        twaiRxErr_  = (st.rx_error_counter > 255U) ? 255U : static_cast<uint8_t>(st.rx_error_counter);
        twaiBusErr_ = st.bus_error_count;
        busOff_     = true;
        return false;
    }
    if (st.state == TWAI_STATE_RECOVERING) {
        twaiState_  = static_cast<uint8_t>(st.state);
        twaiTxErr_  = (st.tx_error_counter > 255U) ? 255U : static_cast<uint8_t>(st.tx_error_counter);
        twaiRxErr_  = (st.rx_error_counter > 255U) ? 255U : static_cast<uint8_t>(st.rx_error_counter);
        twaiBusErr_ = st.bus_error_count;
        busOff_     = true;
        return false;
    }
    if (st.state == TWAI_STATE_STOPPED) {
        (void)twai_start();
        twai_get_status_info(&st);
    }
    twaiState_  = static_cast<uint8_t>(st.state);
    twaiTxErr_  = (st.tx_error_counter > 255U) ? 255U : static_cast<uint8_t>(st.tx_error_counter);
    twaiRxErr_  = (st.rx_error_counter > 255U) ? 255U : static_cast<uint8_t>(st.rx_error_counter);
    twaiBusErr_ = st.bus_error_count;
    busOff_     = (st.state == TWAI_STATE_BUS_OFF);
    return (st.state == TWAI_STATE_RUNNING) && !busOff_;
}

void PBusDriver::emitCheckControlEdgeIfNeeded(uint16_t canId, const uint8_t* data, uint8_t dlc, uint32_t nowMs) {
    if (!router_ || !data) return;
    bool changed = false;
    if (canId == 0x2F0U && dlc >= 3U) {
        const uint8_t cur[3] = {
            static_cast<uint8_t>(data[0] & 0x02U),
            static_cast<uint8_t>(data[1] & 0x20U),
            static_cast<uint8_t>(data[2] & 0x20U)
        };
        if (!haveCc2F0Shadow_ || memcmp(cur, lastCc2F0_, 3U) != 0) {
            haveCc2F0Shadow_ = true;
            memcpy(lastCc2F0_, cur, 3U);
            changed = true;
        }
    } else if (canId == 0x301U && dlc >= 1U) {
        if (!haveCc301Shadow_ || data[0] != lastCc301Byte0_) {
            haveCc301Shadow_ = true;
            lastCc301Byte0_  = data[0];
            changed = true;
        }
    } else if (canId == 0x320U && dlc >= 4U) {
        if (!haveCc320Shadow_ || (data[3] & 0x0FU) != (lastCc320Byte3_ & 0x0FU)) {
            haveCc320Shadow_ = true;
            lastCc320Byte3_  = data[3];
            changed = true;
        }
    }
    if (!changed) return;

    IcmCanFramePayload f{};
    f.bus_id      = ICM_BUS_PBUS;
    f.frame_flags = ICM_CAN_FLAG_NONE;
    f.can_id      = canId;
    f.ts_ms       = nowMs;
    f.dlc         = (dlc > 8U) ? 8U : dlc;
    memcpy(f.data, data, f.dlc);
    router_->send(ICM_NODE_S3_MASTER, ICM_MSG_CAN_FRAME, ICM_FLAG_NONE, &f, sizeof(f));
}

void PBusDriver::appendLogBatch(uint16_t canId, const uint8_t* data, uint8_t dlc, bool selfTx, uint32_t nowMs) {
    if (!router_) return;
    if (!rawStreamEnabled_) {
        batch_.count = 0U;
        if (!selfTx) {
            emitCheckControlEdgeIfNeeded(canId, data, dlc, nowMs);
        }
        return;
    }
    if (batch_.count == 0U) {
        batch_.bus_id     = ICM_BUS_PBUS;
        batch_.base_ts_ms = nowMs;
        batchStartMs_     = nowMs;
    }
    const uint32_t delta = nowMs - batch_.base_ts_ms;
    IcmPackedCanRecord& rec = batch_.records[batch_.count++];
    rec.dt_ms        = (delta > 0xFFFFUL) ? 0xFFFFU : static_cast<uint16_t>(delta);
    const uint8_t n  = (dlc > 8U) ? 8U : dlc;
    rec.id_dlc_flags = ICM_PACK_CAN_META(canId, n, selfTx);
    memset(rec.data, 0, sizeof(rec.data));
    if (n > 0U && data != nullptr) {
        memcpy(rec.data, data, n);
    }

    // Flash-Safe diagnostic responses use forwardDiagFrame(); the 500k raw stream never escalates to
    // HIGH_PRIO or forced per-frame flushes (that saturated the 24-slot UART high queue -> silent drops).
    if (batch_.count >= ICM_CAN_BATCH_MAX_RECORDS) {
        flushLogBatch();
    }
}

bool PBusDriver::isFlasherDiagRespId(uint16_t id) const {
    // GMLAN USDT physical responses 0x640..0x65F (0x641 CIM, 0x645 ...), ECM/TCM 0x7E8..0x7EF,
    // UUDT 0x540..0x55F / 0x5E8..0x5EF and the IDs learned from the active tester request ID.
    if (id >= 0x640U && id <= 0x65FU) return true;
    if (id >= 0x7E8U && id <= 0x7EFU) return true;
    if (id >= 0x540U && id <= 0x55FU) return true;
    if (id >= 0x5E8U && id <= 0x5EFU) return true;
    return (learnedRespId_ != 0U && id == learnedRespId_) || (learnedUudtId_ != 0U && id == learnedUudtId_);
}

void PBusDriver::learnInjectedTxId(uint16_t canId) {
    if (canId >= 0x7E0U && canId <= 0x7E7U) {
        learnedRespId_ = static_cast<uint16_t>(canId + 8U);
        learnedUudtId_ = static_cast<uint16_t>(canId - 0x1F8U);   // 0x7E0..0x7E7 -> 0x5E8..0x5EF
    } else if (canId >= 0x200U && canId <= 0x3FFU) {
        learnedRespId_ = static_cast<uint16_t>(canId + 0x400U);   // e.g. 0x245 -> 0x645
        learnedUudtId_ = static_cast<uint16_t>(canId + 0x300U);   // e.g. 0x245 -> 0x545
    }
}

void PBusDriver::forwardDiagFrame(uint16_t canId, const uint8_t* data, uint8_t dlc, uint32_t nowMs) {
    if (!router_) return;
    IcmCanFramePayload f{};
    f.bus_id      = ICM_BUS_PBUS;
    f.frame_flags = ICM_CAN_FLAG_NONE;
    f.can_id      = canId;
    f.ts_ms       = nowMs;
    f.dlc         = (dlc > 8U) ? 8U : dlc;
    if (f.dlc > 0U && data != nullptr) {
        memcpy(f.data, data, f.dlc);
    }
    if (!router_->send(ICM_NODE_S3_MASTER, ICM_MSG_CAN_FRAME, ICM_FLAG_HIGH_PRIO, &f, sizeof(f))) {
        // Flush queued HIGH_PRIO packets into UART TX FIFO so back-to-back 500k UUDT $A9 bursts never drop frames
        router_->serviceTx();
        if (!router_->send(ICM_NODE_S3_MASTER, ICM_MSG_CAN_FRAME, ICM_FLAG_HIGH_PRIO, &f, sizeof(f))) {
            dropCount_++;
            return;
        }
    }
    router_->serviceTx();
}

bool PBusDriver::waitTxDrained(uint32_t timeoutMs) {
    // Real TWAI completion: msgs_to_tx counts queued + in-flight frames; it only reaches 0 once the
    // frame was ACKed on the bus. A missing ACK (no node awake) keeps it pending -> report failure.
    if (timeoutMs > 5U) timeoutMs = 5U;
    const uint32_t t0 = millis();
    twai_status_info_t st{};
    for (;;) {
        if (twai_get_status_info(&st) != ESP_OK) return false;
        if (st.msgs_to_tx == 0U) return st.state == TWAI_STATE_RUNNING;
        if (st.state != TWAI_STATE_RUNNING || st.tx_error_counter >= 128U) {
            const uint32_t failMs = millis();
            errPassive_    = (st.tx_error_counter >= 128U);
            txFailPending_ = true;
            lastTxFailMs_  = failMs;
            abortStalePendingTx(failMs);
            return false;
        }
        if ((millis() - t0) >= timeoutMs) {
            const uint32_t failMs = millis();
            txFailPending_ = true;
            lastTxFailMs_  = failMs;
            if (!hasExternalActivityWithin(failMs, 500UL)) {
                abortStalePendingTx(failMs);
            }
            return false;
        }
        delayMicroseconds(100);
    }
}

void PBusDriver::flushLogBatch() {
    if (!router_ || batch_.count == 0U) return;
    const uint8_t payloadLen = static_cast<uint8_t>(6U + (batch_.count * sizeof(IcmPackedCanRecord)));
    const uint8_t flags      = ICM_FLAG_NONE;   // bulk log traffic must never occupy the HIGH_PRIO lane
    if (!router_->send(ICM_NODE_S3_MASTER, ICM_MSG_CAN_LOG_BATCH, flags, &batch_, payloadLen)) {
        dropCount_ += batch_.count;
    }
    batch_.count = 0U;
}

void PBusDriver::handleImmo0x480(const uint8_t* data, uint8_t dlc) {
    if (!data || dlc < 8U) return;
    memcpy(lastChal4_, &data[4], 4U);
    icm_t8_calc_immob_response(lastChal4_, lastExpectedResp4_);
    haveChallenge_ = true;

    IcmImmoLogPayload evt{};
    evt.event_type      = ICM_IMMO_EVT_T8_CHAL_480;
    evt.bus_id          = ICM_BUS_PBUS;
    evt.can_id          = 0x480U;
    evt.sec_level       = 0xFFU;
    evt.cipher_verified = 0U;
    memcpy(evt.seed_or_chal, lastChal4_, 4U);
    memcpy(evt.key_or_resp, lastExpectedResp4_, 4U);
    memcpy(evt.raw_can, data, 8U);
    if (router_) {
        router_->send(ICM_NODE_S3_MASTER, ICM_MSG_IMMO_LOG, ICM_FLAG_HIGH_PRIO, &evt, sizeof(evt));
    }

#if ENABLE_PBUS_IMMO_RESPONDER
    uint8_t respFrame[8] = { IMMO_RESP_PREFIX_4B, 0, 0, 0, 0 };
    memcpy(&respFrame[4], lastExpectedResp4_, 4U);
    if (transmit(0x488U, respFrame, 8U, true)) {
        IcmImmoLogPayload rEvt{};
        rEvt.event_type      = ICM_IMMO_EVT_T8_RESP_488;
        rEvt.bus_id          = ICM_BUS_PBUS;
        rEvt.can_id          = 0x488U;
        rEvt.sec_level       = 0xFFU;
        rEvt.cipher_verified = 1U;
        memcpy(rEvt.seed_or_chal, lastChal4_, 4U);
        memcpy(rEvt.key_or_resp, lastExpectedResp4_, 4U);
        memcpy(rEvt.raw_can, respFrame, 8U);
        if (router_) {
            router_->send(ICM_NODE_S3_MASTER, ICM_MSG_IMMO_LOG, ICM_FLAG_HIGH_PRIO, &rEvt, sizeof(rEvt));
        }
    }
#endif
}

void PBusDriver::handleImmo0x488(const uint8_t* data, uint8_t dlc) {
    if (!data || dlc < 8U) return;
    IcmImmoLogPayload evt{};
    evt.event_type      = ICM_IMMO_EVT_T8_RESP_488;
    evt.bus_id          = ICM_BUS_PBUS;
    evt.can_id          = 0x488U;
    evt.sec_level       = 0xFFU;
    evt.cipher_verified = (haveChallenge_ && memcmp(&data[4], lastExpectedResp4_, 4U) == 0) ? 1U : 0U;
    if (haveChallenge_) {
        memcpy(evt.seed_or_chal, lastChal4_, 4U);
    }
    memcpy(evt.key_or_resp, &data[4], 4U);
    memcpy(evt.raw_can, data, 8U);
    if (router_) {
        router_->send(ICM_NODE_S3_MASTER, ICM_MSG_IMMO_LOG, ICM_FLAG_HIGH_PRIO, &evt, sizeof(evt));
    }
}

void PBusDriver::decodePBusFrame(const twai_message_t& msg, uint32_t nowMs) {
    const uint16_t id  = static_cast<uint16_t>(msg.identifier & 0x7FFU);
    const uint8_t  dlc = (msg.data_length_code > 8U) ? 8U : msg.data_length_code;
    const uint8_t* d   = msg.data;

    // Back off background PID 0x0B MAP polling whenever an external OBD/Tech2 tester is on P-Bus
    if (id == 0x7DFU || id == 0x7E0U || id == 0x7E1U || id == 0x101U || (id >= 0x240U && id <= 0x25FU)) {
        lastExtTesterMs_ = nowMs;
    }

    if (!flashSafeMode_) {
        if (diag_.handleRxFrame(id, d, dlc, nowMs)) {
            return;
        }
        scanner_.onCanRx(id, d, dlc, nowMs);
    }

    switch (id) {
        case 0x108U: // Bridged/Bench 0x108 RPM (b1:b2 BE, b0[0]=run) when P-Bus 0x110 is absent/stale
            if (dlc >= 3U && (last110ValidMs_ == 0U || icm_elapsed_ms(nowMs, last110ValidMs_) > 250UL)) {
                const bool run = (d[0] & 0x01U) != 0U;
                const uint16_t rawRpm = static_cast<uint16_t>((static_cast<uint16_t>(d[1]) << 8) | d[2]);
                const uint16_t newRpm = (rawRpm <= 8500U && (run || rawRpm > 0U)) ? rawRpm : 0U;
                if ((newRpm > 0U) != (telem_.rpm > 0U)) {
                    forceTelemEmit_ = true;
                }
                telem_.rpm      = newRpm;
                lastRpmValidMs_ = nowMs;
                if (telem_.rpm >= PUSH_START_RPM_CUTOFF) {
                    engineRanThisIgnCycle_ = true;
                    if (crankActive_) {
                        stopCrankNow(nowMs, true);
                    }
                }
                if (dlc >= 5U && (last280ValidMs_ == 0U || icm_elapsed_ms(nowMs, last280ValidMs_) > 300UL)) {
                    const uint16_t spd10 = static_cast<uint16_t>((static_cast<uint16_t>(d[3]) << 8) | d[4]);
                    if (spd10 <= 2736U) {
                        telem_.speed_kph10 = spd10;
                        if (spd10 == 0U) {
                            if (zeroSpeedSinceMs_ == 0U) {
                                zeroSpeedSinceMs_ = (nowMs == 0U) ? 1U : nowMs;
                            }
                        } else {
                            zeroSpeedSinceMs_ = 0U;
                            if (crankActive_) {
                                stopCrankNow(nowMs, false);
                            }
                        }
                    }
                }
            }
            break;

        case 0x110U: // T8 RPM: 16-bit BE (b1<<8)|b2 when b0[7] valid (NO /4, never 0x280!)
            if (dlc >= 3U && (d[0] & 0x80U)) {
                const uint16_t r = static_cast<uint16_t>((static_cast<uint16_t>(d[1]) << 8) | d[2]);
                if (r <= 8500U) {
                    if ((r > 0U) != (telem_.rpm > 0U)) {
                        forceTelemEmit_ = true;
                    }
                    telem_.rpm      = r;
                    last110ValidMs_ = nowMs;
                    lastRpmValidMs_ = nowMs;
                    if (telem_.speed_kph10 == 0U && zeroSpeedSinceMs_ == 0U &&
                        (last280ValidMs_ == 0U || icm_elapsed_ms(nowMs, last280ValidMs_) > 500UL)) {
                        zeroSpeedSinceMs_ = (nowMs == 0U) ? 1U : nowMs;
                    }
                    if (telem_.rpm >= PUSH_START_RPM_CUTOFF) {
                        engineRanThisIgnCycle_ = true;
                        if (crankActive_) {
                            stopCrankNow(nowMs, true);
                        }
                    }
                }
            }
            if (dlc >= 4U) {
                telem_.throttle_pct = static_cast<uint8_t>((static_cast<uint16_t>(d[3]) * 100U) / 255U);
            }
            break;

        case 0x120U: // T8 torque frame (not boost)
            break;

        case 0x140U: // ESP/TCS Engine Torque Intervention (never spoofed for cranking)
            break;

        case 0x280U: // ESP 4x 15-bit wheel speeds (average valid wheels -> 0.1 km/h)
            if (dlc >= 8U) {
                uint32_t sum = 0;
                uint8_t  cnt = 0;
                for (uint8_t i = 0; i < 4U; i++) {
                    const uint8_t hi = d[i * 2U];
                    const uint8_t lo = d[i * 2U + 1U];
                    if (hi & 0x80U) {
                        const uint16_t w = static_cast<uint16_t>((static_cast<uint16_t>(hi & 0x7FU) << 8) | lo);
                        sum += w;
                        cnt++;
                    }
                }
                if (cnt > 0U) {
                    const uint16_t avg = static_cast<uint16_t>(sum / cnt);
                    // Plausibility: reject single-frame impossible wheel speeds (> 170 mph = 273.6 km/h)
                    if (avg <= 2736U) {
                        telem_.speed_kph10 = avg;
                        last280ValidMs_    = nowMs;
                        if (avg == 0U) {
                            if (zeroSpeedSinceMs_ == 0U) {
                                zeroSpeedSinceMs_ = (nowMs == 0U) ? 1U : nowMs;
                            }
                        } else {
                            zeroSpeedSinceMs_ = 0U;
                            if (crankActive_) {
                                stopCrankNow(nowMs, false);
                            }
                        }
                    }
                }
            }
            break;

        case 0x300U:
            if (dlc >= 7U) {
                telem_.fuel_raw_300 = d[6];
            }
            break;

        case 0x301U:
            // d[0] & 0x08U is W[10] "Tighten fuel filler cap." (not Check Engine MIL)
            if (dlc >= 2U) {
                passiveBoostPsiX10_ = decodeT8BoostMeter301Byte1(d[1]);
                last301Ms_          = nowMs;
            }
            if (dlc >= 8U) {
                // In.p_AirAmbient in B207r 0x301: 0.5 kPa/LSB in d[7] (fallback d[6] if d[7] == 0)
                const uint8_t rawBaro = (d[7] != 0U) ? d[7] : d[6];
                const float baro = static_cast<float>(rawBaro) * 0.5f;
                if (baro >= 65.0f && baro <= 115.0f) {
                    baroKpa_ = baro;
                }
            }
            break;

        case 0x7E8U: // Trionic 8 response: passive 0x41 0x0F IAT + Card-7-gated 0x7E0/$23 reply handler
            if (dlc >= 4U && d[0] >= 0x03U && d[1] == 0x41U && d[2] == 0x0FU) {
                iatC_      = static_cast<int16_t>(d[3]) - 40;
                lastIatMs_ = nowMs;
            }
            if (t8State_ != T8_POLL_IDLE) {
                handleT8CanReply7E8(d, dlc, nowMs);
            }
            break;

        case 0x320U:
            if (dlc >= 4U) {
                telem_.trans_warn = (d[3] & 0x01U) ? 1U : 0U;
            }
            if (dlc >= 6U) {
                telem_.gear_prndm = static_cast<uint8_t>((d[5] >> 2) & 0x3FU);
                last320ValidMs_   = (nowMs == 0U) ? 1U : nowMs;
                if (crankActive_ && !isAutoGearParkedOrNeutral(nowMs)) {
                    stopCrankNow(nowMs, false);
                }
            }
            break;

        case 0x380U: // CIM P-Bus SystemPowerMode (b1[1:0]), 2-bit rolling counter (b0[7:6]) & column switches
            if (dlc >= 8U) {
                memcpy(lastRx380_, d, 8U);
                haveRx380_       = true;
                lastRx380Ms_     = (nowMs == 0U) ? 1U : nowMs;
                telem_.esp_flags = d[7];
                if (crankPhase_ == CRANK_PHASE_IDLE) {
                    crankCnt380_ = static_cast<uint8_t>((d[0] >> 6) & 0x03U);
                }
                if ((d[1] & 0x03U) < 2U) {
                    engineRanThisIgnCycle_ = false;
                    if (crankActive_) {
                        stopCrankNow(nowMs, false);
                    }
                }
            }
            break;

        case 0x480U:
            handleImmo0x480(d, dlc);
            break;

        case 0x488U:
            handleImmo0x488(d, dlc);
            break;

        case 0x510U:
            if (dlc >= 2U && d[1] > 0U && d[1] < 240U) {
                telem_.coolant_c = static_cast<int16_t>(d[1]) - 40;
            }
            break;

        case 0x518U:
            if (dlc >= 2U && d[1] > 0U && d[1] < 240U) {
                telem_.atf_c = static_cast<int16_t>(d[1]) - 40;
            }
            break;

        default:
            break;
    }
}

void PBusDriver::poll(uint32_t nowMs) {
    if (!twaiReady_) return;

    if (rawStreamEnabled_ && icm_elapsed_ms(nowMs, rawStreamLeaseMs_) > 3500UL) {
        rawStreamEnabled_ = false;
        batch_.count      = 0U;
    }
    if (flashSafeMode_ && icm_elapsed_ms(nowMs, flashSafeLeaseMs_) > 3500UL) {
        setFlashSafeMode(false, nowMs);
    }
    if (!flashSafeMode_ && bitrate_ != kNominalBitrate) {
        applyBitrate(kNominalBitrate);
        if (!twaiReady_) return;
    }

    twai_message_t msg{};
    while (twai_receive(&msg, 0) == ESP_OK) {
        // Strictly ignore extended IDs and self-reception echoes so own TX / alerts NEVER reset bus activity timers
        if (!msg.extd && !msg.self) {
            if (uartSleepActive_) {
                wokeFromSleepEdge_ = true;
            }
            rxFrames_++;
            lastRxMs_         = nowMs;
            lastExternalRxMs_ = nowMs;
            hasExternalRx_    = true;
            txFailPending_    = false;   // a real external frame proves the bus is alive/ACKing
            const uint16_t id = static_cast<uint16_t>(msg.identifier & 0x7FFU);
            lastRxIds_[3] = lastRxIds_[2];
            lastRxIds_[2] = lastRxIds_[1];
            lastRxIds_[1] = lastRxIds_[0];
            lastRxIds_[0] = id;
            if (!prevHealthy_ && !busOff_) {
                prevHealthy_    = true;
                forceTelemEmit_ = true;
            }
            const uint8_t dlc = (msg.data_length_code > 8U) ? 8U : msg.data_length_code;
            if ((flashSafeMode_ || learnedRespId_ != 0U) && isFlasherDiagRespId(id)) {
                forwardDiagFrame(id, msg.data, dlc, nowMs);   // dedicated low-latency flasher/Tech 2/SaabDiagVM RX path
            } else {
                appendLogBatch(id, msg.data, dlc, false, nowMs);
            }
            decodePBusFrame(msg, nowMs);
        }
    }

    const uint32_t batchWaitMs = flashSafeMode_ ? 4UL : 15UL;
    if (batch_.count > 0U && (nowMs - batchStartMs_) >= batchWaitMs) {
        flushLogBatch();
    }

    serviceTwaiAlerts(nowMs);

    if ((nowMs - lastStatusMs_) >= 100UL) {
        lastStatusMs_ = nowMs;
        twai_status_info_t st{};
        if (twai_get_status_info(&st) == ESP_OK) {
            const uint8_t prevState = twaiState_;
            twaiState_  = static_cast<uint8_t>(st.state);
            twaiTxErr_  = (st.tx_error_counter > 255U) ? 255U : static_cast<uint8_t>(st.tx_error_counter);
            twaiRxErr_  = (st.rx_error_counter > 255U) ? 255U : static_cast<uint8_t>(st.rx_error_counter);
            twaiBusErr_ = st.bus_error_count;
            busOff_     = (st.state == TWAI_STATE_BUS_OFF);
            errPassive_ = (st.tx_error_counter >= 128U) || (st.rx_error_counter >= 128U);
            if (st.state == TWAI_STATE_BUS_OFF && prevState != TWAI_STATE_BUS_OFF) {
                (void)twai_clear_transmit_queue();
                (void)twai_initiate_recovery();
            } else if (st.state == TWAI_STATE_STOPPED) {
                (void)twai_start();
            } else if (st.msgs_to_tx > 0U && (st.tx_error_counter >= 128U || errPassive_) &&
                       !hasExternalActivityWithin(nowMs, 500UL) &&
                       (lastTxAttemptMs_ == 0U || icm_elapsed_ms(nowMs, lastTxAttemptMs_) >= 15UL)) {
                txFailPending_ = true;
                lastTxFailMs_  = nowMs;
                abortStalePendingTx(nowMs);
            }
        }
        if (prevHealthy_ && !isHealthy(nowMs)) {
            prevHealthy_    = false;
            forceTelemEmit_ = true;
        }
    }
}

bool PBusDriver::transmit(uint16_t canId, const uint8_t* data, uint8_t dlc, bool selfTx, bool logToStream, uint32_t timeoutMs, bool userCrankTx) {
    if (!twaiReady_ || listenOnly_) return false;
    if (userCrankTx) {
        if (flashSafeMode_) {
            inhibitedTx_++;
            return false;
        }
    } else if (selfTx && isTxInhibited()) {   // DEBUG: ON - PASSIVE -> strictly zero emulator frames on P-Bus
        inhibitedTx_++;
        return false;
    }
    if (!selfTx && !userCrankTx) {
        learnInjectedTxId(canId);
    }
    if (busOff_ || twaiState_ != TWAI_STATE_RUNNING) {
        if (!ensureTwaiRunning()) return false;
    }
    const uint32_t nowMs = millis();
    if ((errPassive_ || twaiTxErr_ >= 128U) && !hasExternalActivityWithin(nowMs, 500UL)) {
        abortStalePendingTx(nowMs);
    }
    twai_message_t tx{};
    tx.identifier       = canId & 0x7FFU;
    tx.data_length_code = (dlc > 8U) ? 8U : dlc;
    if (tx.data_length_code > 0U && data != nullptr) {
        memcpy(tx.data, data, tx.data_length_code);
    }
    const uint32_t clampedMs = (timeoutMs > 2U) ? 2U : timeoutMs;
    const TickType_t ticks   = (clampedMs > 0U) ? pdMS_TO_TICKS(clampedMs) : 0;
    if (twai_transmit(&tx, ticks) != ESP_OK) {
        dropCount_++;
        txFailPending_ = true;
        lastTxFailMs_  = nowMs;
        abortStalePendingTx(nowMs);
        return false;
    }
    lastTxAttemptMs_ = nowMs;
    txFrames_++;
    if (logToStream) {
        appendLogBatch(static_cast<uint16_t>(tx.identifier), tx.data, tx.data_length_code, selfTx, nowMs);
    }
    return true;
}

void PBusDriver::notifyS3Heartbeat(uint32_t nowMs) {
    lastS3HbMs_ = nowMs;
}

bool PBusDriver::isAutoGearParkedOrNeutral(uint32_t nowMs) const {
    const bool autoGearValid = (last320ValidMs_ != 0U) &&
                               (icm_elapsed_ms(nowMs, last320ValidMs_) <= 1000UL) &&
                               (telem_.gear_prndm != 0U);
    if (!autoGearValid) return true;
    return (telem_.gear_prndm == 1U) || (telem_.gear_prndm == 3U); // 1 = Park, 3 = Neutral
}

bool PBusDriver::sendCim245Cmd(uint8_t sid) {
#if PUSH_START_PBUS_CRANK_ENABLE
    // Strictly physical CIM P-Bus 0x245 (NEVER functional 0x101) & 1-byte GMW3110 PCI=0x01 (NO subfunction byte!)
    const uint8_t f[8] = { 0x01U, sid, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U };
    return transmit(0x245U, f, 8U, true, true, 0U, /*userCrankTx=*/true);
#else
    (void)sid;
    return false;
#endif
}

bool PBusDriver::sendCrank380Frame(uint8_t sysPwrMode) {
#if PUSH_START_PBUS_CRANK_ENABLE
    if (!twaiReady_) return false;
    crankCnt380_ = static_cast<uint8_t>((crankCnt380_ + 1U) & 0x03U);
    uint8_t tx380[8];
    memcpy(tx380, crankBase380_, 8U);
    tx380[0] = static_cast<uint8_t>((crankBase380_[0] & 0x3FU) | (crankCnt380_ << 6));
    tx380[1] = static_cast<uint8_t>((crankBase380_[1] & 0xFCU) | (sysPwrMode & 0x03U));
    return transmit(0x380U, tx380, 8U, true, false, 0U, /*userCrankTx=*/true);
#else
    (void)sysPwrMode;
    return false;
#endif
}

void PBusDriver::stopCrankNow(uint32_t nowMs, bool enterCooldown) {
#ifdef PIN_OPT_C6_1_STARTER_RELAY
    digitalWrite(PIN_OPT_C6_1_STARTER_RELAY, LOW);
#endif
    if (crankActive_) {
        crankActive_    = false;
        forceTelemEmit_ = true;
    }
    if (enterCooldown) {
        crankCooldownUntilMs_      = nowMs + PUSH_START_COOLDOWN_MS;
        requireStopBeforeNextHold_ = true;
        forceTelemEmit_            = true;
    }
#if PUSH_START_PBUS_CRANK_ENABLE
    if (cimMuted28_ && crankPhase_ != CRANK_PHASE_RELEASE) {
        // Guaranteed Clean Release: 2x 0x380 RUN (20 ms apart), then 2x 0x245 [01 20 ...] (20 ms apart)
        sendCrank380Frame(0x02U);
        crankPhase_       = CRANK_PHASE_RELEASE;
        crankReleaseStep_ = 1U;
        crankNextStepMs_  = nowMs + 20UL;
    } else if (!cimMuted28_) {
        crankPhase_       = CRANK_PHASE_IDLE;
        crankReleaseStep_ = 0U;
    }
#else
    crankPhase_       = CRANK_PHASE_IDLE;
    crankReleaseStep_ = 0U;
    cimMuted28_       = false;
#endif
}

void PBusDriver::serviceCrankActuation(uint32_t nowMs) {
    if (!crankActive_) return;

#ifdef PIN_OPT_C6_1_STARTER_RELAY
    digitalWrite(PIN_OPT_C6_1_STARTER_RELAY, HIGH);
#endif

#if PUSH_START_PBUS_CRANK_ENABLE
    if (cimMuted28_ && (nowMs - lastCim3ETxMs_) >= 1800UL) {
        sendCim245Cmd(0x3EU);
        lastCim3ETxMs_ = nowMs;
    }

    if (static_cast<int32_t>(nowMs - crankNextStepMs_) < 0) {
        return;
    }

    if (crankPhase_ == CRANK_PHASE_WAIT_AFTER_28) {
        if (crankRearmRem_ > 0U) {
            // Stall Re-Arm frame 1/3: SystemPowerMode = 1 (ACC)
            sendCrank380Frame(0x01U);
            crankRearmRem_   = 2U;
            crankPhase_      = CRANK_PHASE_REARM;
            crankNextStepMs_ = nowMs + 20UL;
        } else {
            // First 0x380 CRANK frame (10 ms after 0x245 $28)
            sendCrank380Frame(0x03U);
            crankPhase_      = CRANK_PHASE_ASSERT;
            crankNextStepMs_ = nowMs + 20UL;
        }
    } else if (crankPhase_ == CRANK_PHASE_REARM) {
        if (crankRearmRem_ == 2U) {
            // Stall Re-Arm frame 2/3: SystemPowerMode = 1 (ACC)
            sendCrank380Frame(0x01U);
            crankRearmRem_   = 1U;
            crankNextStepMs_ = nowMs + 20UL;
        } else {
            // Stall Re-Arm frame 3/3: SystemPowerMode = 2 (RUN) -> T8 anti-repeat $18(a5) re-armed
            sendCrank380Frame(0x02U);
            crankRearmRem_          = 0U;
            engineRanThisIgnCycle_  = false;
            crankPhase_             = CRANK_PHASE_ASSERT;
            crankNextStepMs_        = nowMs + 20UL;
        }
    } else if (crankPhase_ == CRANK_PHASE_ASSERT) {
        sendCrank380Frame(0x03U);
        crankNextStepMs_ = nowMs + 20UL;
    }
#else
    (void)nowMs;
#endif
}

void PBusDriver::handleCrankCmd(const IcmCrankCmdPayload& cmd, uint32_t nowMs) {
    if (cmd.action == ICM_CRANK_STOP) {
        requireStopBeforeNextHold_ = false;
        stopCrankNow(nowMs, false);
        return;
    }
    if (cmd.action != ICM_CRANK_HOLD) return;
    if (requireStopBeforeNextHold_) {
        if (!crankActive_ && crankPhase_ == CRANK_PHASE_IDLE &&
            lastCrankCmdMs_ != 0U && icm_elapsed_ms(nowMs, lastCrankCmdMs_) > 500UL) {
            requireStopBeforeNextHold_ = false;
        } else {
            return;
        }
    }

    lastCrankCmdMs_ = nowMs;
    crankHoldTtlMs_ = (cmd.hold_ttl_ms >= 100U && cmd.hold_ttl_ms <= 400U)
                          ? cmd.hold_ttl_ms
                          : static_cast<uint16_t>(PUSH_START_CMD_TTL_MS);

    if (crankActive_ || crankPhase_ != CRANK_PHASE_IDLE) {
        return;
    }

    const bool pushEnabled   = !listenOnly_ && !flashSafeMode_ && ((specialFlags_ & ICM_SPEC_PUSH_START) != 0U);
    const bool keyOnFresh    = (powerMode_ >= ICM_PWR_IGN_ON) && (lastPowerStateMs_ != 0U) &&
                               (icm_elapsed_ms(nowMs, lastPowerStateMs_) <= 2200UL);
    const bool s3LinkFresh   = (lastS3HbMs_ != 0U) && (icm_elapsed_ms(nowMs, lastS3HbMs_) <= 1500UL);
    const bool rx380FreshRun = haveRx380_ && (lastRx380Ms_ != 0U) &&
                               (icm_elapsed_ms(nowMs, lastRx380Ms_) < 500UL) &&
                               ((lastRx380_[1] & 0x03U) >= 2U);
    const bool pbus110Fresh  = isHealthy(nowMs) && (last110ValidMs_ != 0U) &&
                               (icm_elapsed_ms(nowMs, last110ValidMs_) <= 500UL);
    const bool speedZeroHeld = (telem_.speed_kph10 == 0U) && (zeroSpeedSinceMs_ != 0U) &&
                               (icm_elapsed_ms(nowMs, zeroSpeedSinceMs_) >= 500UL);
    const bool rpmZero       = (telem_.rpm == 0U);
    const bool gearParkedOk  = isAutoGearParkedOrNeutral(nowMs);
    const bool cooldownDone  = (crankCooldownUntilMs_ == 0U) ||
                               (static_cast<int32_t>(nowMs - crankCooldownUntilMs_) >= 0);

    if (!pushEnabled || !keyOnFresh || !s3LinkFresh || !rx380FreshRun ||
        !pbus110Fresh || !speedZeroHeld || !rpmZero || !gearParkedOk || !cooldownDone) {
        return;
    }

    memcpy(crankBase380_, lastRx380_, 8U);
    crankCnt380_      = static_cast<uint8_t>((lastRx380_[0] >> 6) & 0x03U);
    crankActive_      = true;
    crankStartMs_     = nowMs;
    forceTelemEmit_   = true;

#ifdef PIN_OPT_C6_1_STARTER_RELAY
    digitalWrite(PIN_OPT_C6_1_STARTER_RELAY, HIGH);
#endif

#if PUSH_START_PBUS_CRANK_ENABLE
    if (!sendCim245Cmd(0x28U)) {
        crankActive_ = false;
#ifdef PIN_OPT_C6_1_STARTER_RELAY
        digitalWrite(PIN_OPT_C6_1_STARTER_RELAY, LOW);
#endif
        return;
    }
    cimMuted28_       = true;
    lastCim3ETxMs_    = nowMs;
    crankRearmRem_    = engineRanThisIgnCycle_ ? 3U : 0U;
    crankReleaseStep_ = 0U;
    crankPhase_       = CRANK_PHASE_WAIT_AFTER_28;
    crankNextStepMs_  = nowMs + 10UL;
#endif
}

void PBusDriver::serviceCrank(uint32_t nowMs) {
    if (crankCooldownUntilMs_ != 0U && static_cast<int32_t>(nowMs - crankCooldownUntilMs_) >= 0) {
        crankCooldownUntilMs_ = 0U;
    }
    if (!crankActive_) {
#ifdef PIN_OPT_C6_1_STARTER_RELAY
        digitalWrite(PIN_OPT_C6_1_STARTER_RELAY, LOW);
#endif
        if (crankPhase_ == CRANK_PHASE_RELEASE) {
#if PUSH_START_PBUS_CRANK_ENABLE
            if (flashSafeMode_) {
                crankPhase_       = CRANK_PHASE_IDLE;
                crankReleaseStep_ = 0U;
                cimMuted28_       = false;
                return;
            }
            if (static_cast<int32_t>(nowMs - crankNextStepMs_) >= 0) {
                if (crankReleaseStep_ == 1U) {
                    sendCrank380Frame(0x02U);
                    crankReleaseStep_ = 2U;
                    crankNextStepMs_  = nowMs + 20UL;
                } else if (crankReleaseStep_ == 2U) {
                    sendCim245Cmd(0x20U);
                    crankReleaseStep_ = 3U;
                    crankNextStepMs_  = nowMs + 20UL;
                } else {
                    sendCim245Cmd(0x20U);
                    crankReleaseStep_ = 0U;
                    crankPhase_       = CRANK_PHASE_IDLE;
                    cimMuted28_       = false;
                }
            }
#else
            crankPhase_       = CRANK_PHASE_IDLE;
            crankReleaseStep_ = 0U;
            cimMuted28_       = false;
#endif
        }
        return;
    }

    const bool pushEnabled  = !listenOnly_ && !flashSafeMode_ && ((specialFlags_ & ICM_SPEC_PUSH_START) != 0U);
    const bool keyOnFresh   = (powerMode_ >= ICM_PWR_IGN_ON) && (lastPowerStateMs_ != 0U) &&
                              (icm_elapsed_ms(nowMs, lastPowerStateMs_) <= 2200UL);
    const bool s3LinkFresh  = (lastS3HbMs_ != 0U) && (icm_elapsed_ms(nowMs, lastS3HbMs_) <= 1500UL);
    const bool holdAlive    = (icm_elapsed_ms(nowMs, lastCrankCmdMs_) <= crankHoldTtlMs_);
    const bool pbus110Fresh = isHealthy(nowMs) && (last110ValidMs_ != 0U) &&
                              (icm_elapsed_ms(nowMs, last110ValidMs_) <= 500UL);
    const bool parkedStill  = (telem_.speed_kph10 == 0U) && isAutoGearParkedOrNeutral(nowMs);

    if (!pushEnabled || !keyOnFresh || !s3LinkFresh || !holdAlive || !pbus110Fresh || !parkedStill) {
        stopCrankNow(nowMs, false);
        return;
    }
    if (telem_.rpm >= PUSH_START_RPM_CUTOFF || (nowMs - crankStartMs_) >= PUSH_START_MAX_CRANK_MS) {
        if (telem_.rpm >= PUSH_START_RPM_CUTOFF) {
            engineRanThisIgnCycle_ = true;
        }
        stopCrankNow(nowMs, true);
        return;
    }

    serviceCrankActuation(nowMs);
}

void PBusDriver::onUartPacket(const IcmPacketHeader& hdr, const uint8_t* payload) {
    const uint32_t nowMs = millis();
    switch (hdr.msg_type) {
        case ICM_MSG_HEARTBEAT:
            // Accept legacy 25-byte and current 26-byte (link_flags) heartbeats
            if (hdr.src_node == ICM_NODE_S3_MASTER && hdr.payload_len >= 5U) {
                IcmHeartbeatPayload hb{};
                memcpy(&hb, payload, (hdr.payload_len < sizeof(hb)) ? hdr.payload_len : sizeof(hb));
                notifyS3Heartbeat(nowMs);
                setRawCanStreamEnabled((hb.status_flags & ICM_HB_FLG_STREAM_PBUS) != 0U, nowMs);
                setFlashSafeMode((hb.status_flags & ICM_HB_FLG_FLASH_SAFE) != 0U, nowMs);
            }
            break;

        case ICM_MSG_UI_BUS_MODE:
            if (hdr.payload_len == sizeof(IcmUiBusModePayload)) {
                IcmUiBusModePayload bm{};
                memcpy(&bm, payload, sizeof(bm));
                uiBusModeFlags_  = bm.mode_flags;
                lastUiBusModeMs_ = nowMs;
                if ((uiBusModeFlags_ & ICM_UIBUS_POLL_T8_CARD7) == 0U && t8State_ != T8_POLL_IDLE) {
                    t8State_ = T8_POLL_IDLE;
                }
            }
            break;

        case ICM_MSG_POWER_STATE:
            if (hdr.payload_len == sizeof(IcmPowerStatePayload)) {
                IcmPowerStatePayload p{};
                memcpy(&p, payload, sizeof(p));
                havePowerState_   = true;
                powerMode_        = p.power_mode;
                lastPowerStateMs_ = nowMs;
                if (powerMode_ < ICM_PWR_IGN_ON) {
                    engineRanThisIgnCycle_ = false;
                    if (crankActive_) {
                        stopCrankNow(nowMs, false);
                    }
                }
                if (powerMode_ == ICM_PWR_SLEEP_OFF) {
                    scanner_.abort();
                }
            }
            break;

        case ICM_MSG_SYNTH_BURST_CTRL:
            if (hdr.payload_len == sizeof(IcmSynthBurstCtrlPayload)) {
                IcmSynthBurstCtrlPayload sb{};
                memcpy(&sb, payload, sizeof(sb));
                if (sb.magic == 0x5354U && sb.enable != 0U && !flashSafeMode_) {
                    synthBatchCount_ = (sb.frames_per_batch >= 1U && sb.frames_per_batch <= ICM_CAN_BATCH_MAX_RECORDS)
                                           ? sb.frames_per_batch
                                           : ICM_CAN_BATCH_MAX_RECORDS;
                    synthIntervalMs_ = (sb.interval_ms >= 5U && sb.interval_ms <= 200U) ? sb.interval_ms : 20U;
                    const uint32_t durMs = (sb.duration_ms >= 200U && sb.duration_ms <= 10000U) ? sb.duration_ms : 5000U;
                    synthSeq_      = 0U;
                    synthEndMs_    = nowMs + durMs;
                    synthLastTxMs_ = 0U;
                    synthActive_   = true;
                } else {
                    synthActive_ = false;
                }
            }
            break;

        case ICM_MSG_SPECIAL_CFG:
            // Legacy 4-byte payload or current 5-byte payload (blink_count is consumed by C6_2 only)
            if (hdr.payload_len >= 4U) {
                IcmSpecialCfgPayload cfg{};
                memcpy(&cfg, payload, (hdr.payload_len < sizeof(cfg)) ? hdr.payload_len : sizeof(cfg));
                specialFlags_ = cfg.special_flags;
                if ((cfg.bus_tx_flags & ICM_BUSTX_CFG_VALID) != 0U) {
                    applyBusModeConfig(cfg.debug_mode, cfg.bus_tx_flags, nowMs);
                }
                if ((specialFlags_ & ICM_SPEC_PUSH_START) == 0U && crankActive_) {
                    stopCrankNow(nowMs, false);
                }
            }
            break;

        case ICM_MSG_CRANK_CMD:
            if (hdr.payload_len == sizeof(IcmCrankCmdPayload)) {
                IcmCrankCmdPayload cmd{};
                memcpy(&cmd, payload, sizeof(cmd));
                handleCrankCmd(cmd, nowMs);
            }
            break;

        case ICM_MSG_VIN:
            if (hdr.payload_len == sizeof(IcmVinPayload)) {
                IcmVinPayload v{};
                memcpy(&v, payload, sizeof(v));
                diag_.setVin(v.vin);
            }
            break;

        case ICM_MSG_MARRIAGE_SYNC:
            if (hdr.payload_len == sizeof(IcmMarriageSyncPayload)) {
                IcmMarriageSyncPayload ms{};
                memcpy(&ms, payload, sizeof(ms));
                if (ms.action == ICM_MAR_ACT_FAKE_CODES) {
                    fakeCodeA_ = ms.code_a;
                    fakeCodeB_ = ms.code_b;
                    syncDiagMarriageState();
                } else if (ms.action == ICM_MAR_ACT_STATUS || ms.action == ICM_MAR_ACT_VIRGINIZE) {
                    if (debugMode_ == ICM_DBG_ON_FAKE && ms.action == ICM_MAR_ACT_VIRGINIZE) {
                        break;
                    }
                    const bool newMar = (ms.married != 0U) && (ms.action != ICM_MAR_ACT_VIRGINIZE);
                    const uint16_t newA = newMar ? ms.code_a : 0U;
                    const uint16_t newB = newMar ? ms.code_b : 0U;
                    bool changed = (newMar != marMarried_) || (newA != marCodeA_) || (newB != marCodeB_);
                    marMarried_ = newMar;
                    marCodeA_   = newA;
                    marCodeB_   = newB;
                    if (!marMarried_ && ms.action == ICM_MAR_ACT_VIRGINIZE) {
                        diag_.clearMarriageTokens();
                    }
                    ms.vin[17] = '\0';
                    if (strlen(ms.vin) >= 11U && strncmp(marVin_, ms.vin, 17) != 0) {
                        strncpy(marVin_, ms.vin, 17);
                        marVin_[17] = '\0';
                        changed = true;
                    }
                    diag_.setVin(marVin_);
                    syncDiagMarriageState();
                    if (changed || ms.action == ICM_MAR_ACT_VIRGINIZE) {
                        saveMarriageNvs(ms.action == ICM_MAR_ACT_VIRGINIZE);
                    }
                }
            }
            break;

        case ICM_MSG_CAN_BITRATE:
            if (hdr.payload_len == sizeof(IcmCanBitratePayload)) {
                IcmCanBitratePayload req{};
                memcpy(&req, payload, sizeof(req));
                if (req.bus_id == ICM_BUS_PBUS) {
                    handleBitrateCmd(req);
                }
            }
            break;

        case ICM_MSG_CAN_FRAME:
            if (hdr.payload_len == sizeof(IcmCanFramePayload)) {
                IcmCanFramePayload f{};
                memcpy(&f, payload, sizeof(f));
                if (f.bus_id == ICM_BUS_PBUS) {
                    const bool isInj = (f.frame_flags & ICM_CAN_FLAG_SLCAN_INJ) != 0U;
                    if (isInj && listenOnly_) {
                        setListenOnly(false);
                    }
                    const bool txQueued = transmit(f.can_id, f.data, f.dlc, false, !isInj, isInj ? 2U : 0U);
                    // SD flasher tickets (0xF1xxxxxx) get the REAL bus completion status (frame ACKed),
                    // not just "accepted into the TWAI queue". Tech 2 tickets keep their legacy semantics.
                    const bool flasherTicket = ((f.ts_ms & 0xFF000000UL) == 0xF1000000UL);
                    const bool txOk = (txQueued && flashSafeMode_ && flasherTicket &&
                                       (f.frame_flags & ICM_CAN_FLAG_TX_ACK_REQ) != 0U)
                                          ? waitTxDrained(3U)
                                          : txQueued;
                    if ((f.frame_flags & ICM_CAN_FLAG_TX_ACK_REQ) != 0U && router_) {
                        IcmCanTxAckPayload ack{};
                        ack.bus_id = ICM_BUS_PBUS;
                        ack.tx_ok  = txOk ? 1U : 0U;
                        ack.can_id = f.can_id;
                        ack.ticket = f.ts_ms;
                        router_->send(ICM_NODE_S3_MASTER, ICM_MSG_CAN_TX_ACK, ICM_FLAG_HIGH_PRIO, &ack, sizeof(ack));
                    }
                    if (!flashSafeMode_ && (busTxFlags_ & ICM_BUSTX_VIRTUAL_OBUS) != 0U &&
                        (f.can_id == 0x101U || (f.can_id >= 0x251U && f.can_id <= 0x25AU))) {
                        diag_.handleRxFrame(f.can_id, f.data, (f.dlc > 8U) ? 8U : f.dlc, nowMs);
                    }
                }
            }
            break;

        case ICM_MSG_DIAG_CMD:
            if (hdr.payload_len == sizeof(IcmDiagCmdPayload) && !listenOnly_) {
                IcmDiagCmdPayload cmd{};
                memcpy(&cmd, payload, sizeof(cmd));
                if ((cmd.bus_mask & 0x01U) != 0U) {
                    if (cmd.cmd == ICM_DIAG_SCAN_ALL) {
                        scanner_.startScan(cmd.status_mask, nowMs);
                    } else if (cmd.cmd == ICM_DIAG_CLEAR_ALL) {
                        scanner_.startClear(telem_.rpm, nowMs);
                    }
                }
            }
            break;

        default:
            break;
    }
}

void PBusDriver::serviceSynthBurst(uint32_t nowMs) {
    if (!synthActive_ || !router_) return;
    if (flashSafeMode_ || uartSleepActive_ || static_cast<int32_t>(nowMs - synthEndMs_) >= 0) {
        synthActive_ = false;   // never stream synthetic batches into a coordinated-sleep (quiet) UART
        return;
    }
    if (synthLastTxMs_ != 0U && (nowMs - synthLastTxMs_) < synthIntervalMs_) {
        return;
    }
    synthLastTxMs_ = nowMs;

    IcmCanLogBatchPayload b{};
    b.bus_id     = ICM_BUS_PBUS;
    b.count      = synthBatchCount_;
    b.base_ts_ms = nowMs;
    for (uint8_t i = 0U; i < b.count; i++) {
        IcmPackedCanRecord& r = b.records[i];
        r.dt_ms        = 0U;
        r.id_dlc_flags = ICM_PACK_CAN_META(0x7FEU, 8U, true);
        r.data[0]      = 'S';
        r.data[1]      = 'E';
        r.data[2]      = 'L';
        r.data[3]      = 'F';
        r.data[4]      = static_cast<uint8_t>(synthSeq_ >> 8);
        r.data[5]      = static_cast<uint8_t>(synthSeq_ & 0xFFU);
        r.data[6]      = i;
        r.data[7]      = 0xA5U;
        synthSeq_++;
    }
    const uint8_t payloadLen = static_cast<uint8_t>(6U + (b.count * sizeof(IcmPackedCanRecord)));
    router_->send(ICM_NODE_S3_MASTER, ICM_MSG_CAN_LOG_BATCH, ICM_FLAG_NONE, &b, payloadLen);
}

void PBusDriver::emitT8LiveIfNeeded(uint32_t nowMs, bool force) {
    if (!router_ || uartSleepActive_) return;   // coordinated sleep: COBS UART stays silent
    if (!force && !t8LiveDirty_ && (nowMs - lastT8EmitMs_) < 200UL) return;
    lastT8EmitMs_ = nowMs;
    t8LiveDirty_  = false;
    router_->send(ICM_NODE_S3_MASTER, ICM_MSG_TELEM_T8_LIVE, ICM_FLAG_HIGH_PRIO, &t8Live_, sizeof(t8Live_));
}

void PBusDriver::handleT8CanReply7E8(const uint8_t* d, uint8_t dlc, uint32_t nowMs) {
    if (!d || dlc < 2U || t8State_ == T8_POLL_IDLE) return;

    // GMLAN / OBD Negative Response (0x7F)
    if (d[0] >= 0x03U && d[1] == 0x7FU) {
        const uint8_t expectedSid = t8ReqIsObd0E_ ? 0x01U : 0x23U;
        if (dlc >= 4U && d[2] == expectedSid) {
            if (d[3] == 0x78U) {
                // ResponsePending: extend non-blocking timeout once
                t8ReqStartMs_ = nowMs;
                return;
            }
            t8State_ = T8_POLL_IDLE;
            t8Live_.last_nrc = d[3];
            t8TimeoutStreak_++;
            if (!t8ErrNotified_) {
                t8ErrNotified_ = true;
                t8Live_.flags |= ICM_T8_LIVE_POLL_ERR;
                t8Live_.err_seq++;
                t8LiveDirty_ = true;
            }
            emitT8LiveIfNeeded(nowMs, true);
        }
        return;
    }

    auto commitCompletedBuffer = [&](const uint8_t* buf, uint8_t len) {
        t8TimeoutStreak_ = 0U;
        t8ErrNotified_   = false;
        t8Live_.last_nrc = 0x00U;
        t8Live_.flags   &= static_cast<uint8_t>(~ICM_T8_LIVE_POLL_ERR);

        if (t8CurItem_ == T8_ITEM_IGN) {
            if (len >= 2U) {
                const uint16_t raw16 = static_cast<uint16_t>((static_cast<uint16_t>(buf[0]) << 8) | buf[1]);
                const float val = T8_SIGNED_IGNPROT_FIOFFSET
                                      ? static_cast<float>(static_cast<int16_t>(raw16))
                                      : static_cast<float>(raw16);
                t8Live_.ign_deg_x10 = static_cast<int16_t>(lroundf(val * T8_SCALE_IGNPROT_FIOFFSET * 10.0f));
            } else if (len == 1U) {
                const float val = T8_SIGNED_IGNPROT_FIOFFSET
                                      ? static_cast<float>(static_cast<int8_t>(buf[0]))
                                      : static_cast<float>(buf[0]);
                t8Live_.ign_deg_x10 = static_cast<int16_t>(lroundf(val * T8_SCALE_IGNPROT_FIOFFSET * 10.0f));
            }
            t8Live_.flags = static_cast<uint8_t>((t8Live_.flags & ~ICM_T8_LIVE_IGN_OBD_FB) | ICM_T8_LIVE_IGN_VALID);
        } else if (t8CurItem_ == T8_ITEM_KNK) {
            for (uint8_t c = 0U; c < 4U; c++) {
                if (T8_ELEM_BYTES_KNKDET_CNT == 2U && (c * 2U + 1U) < len) {
                    t8Live_.knk_cnt[c] = static_cast<uint16_t>(
                        (static_cast<uint16_t>(buf[c * 2U]) << 8) | buf[c * 2U + 1U]);
                } else if (c < len) {
                    t8Live_.knk_cnt[c] = buf[c];
                }
            }
            t8Live_.flags = static_cast<uint8_t>((t8Live_.flags & ~ICM_T8_LIVE_KNK_UNCFG) | ICM_T8_LIVE_KNK_VALID);
        } else if (t8CurItem_ == T8_ITEM_MIS) {
            for (uint8_t c = 0U; c < 4U; c++) {
                if (T8_ELEM_BYTES_MISSF_CNT == 2U && (c * 2U + 1U) < len) {
                    t8Live_.missf_cnt[c] = static_cast<uint16_t>(
                        (static_cast<uint16_t>(buf[c * 2U]) << 8) | buf[c * 2U + 1U]);
                } else if (c < len) {
                    t8Live_.missf_cnt[c] = buf[c];
                }
            }
            t8Live_.flags = static_cast<uint8_t>((t8Live_.flags & ~ICM_T8_LIVE_MIS_UNCFG) | ICM_T8_LIVE_MIS_VALID);
        }
        t8LiveDirty_ = true;
        emitT8LiveIfNeeded(nowMs, true);
    };

    if (t8State_ == T8_POLL_WAIT_REPLY) {
        if (t8ReqIsObd0E_) {
            if (dlc >= 4U && d[0] >= 0x03U && d[1] == 0x41U && d[2] == 0x0EU) {
                t8Live_.ign_deg_x10 = static_cast<int16_t>(d[3]) * 5 - 640;
                t8Live_.flags |= (ICM_T8_LIVE_IGN_VALID | ICM_T8_LIVE_IGN_OBD_FB);
                t8Live_.flags &= static_cast<uint8_t>(~ICM_T8_LIVE_POLL_ERR);
                t8Live_.last_nrc = 0x00U;
                t8TimeoutStreak_ = 0U;
                t8ErrNotified_   = false;
                t8State_         = T8_POLL_IDLE;
                t8LiveDirty_     = true;
                emitT8LiveIfNeeded(nowMs, true);
            }
            return;
        }

        const uint8_t pciType = d[0] & 0xF0U;
        if (pciType == 0x00U && dlc >= 6U && d[1] == 0x63U) {
            const uint32_t rxAddr = (static_cast<uint32_t>(d[2]) << 16) |
                                    (static_cast<uint32_t>(d[3]) << 8) | d[4];
            if (rxAddr != (t8ReqAddr_ & 0x00FFFFFFUL)) return;
            const uint8_t avail = (d[0] > 4U) ? static_cast<uint8_t>(d[0] - 4U) : 0U;
            const uint8_t copyLen = min<uint8_t>(t8ReqLen_, min<uint8_t>(avail, static_cast<uint8_t>(dlc - 5U)));
            if (copyLen > 0U) {
                t8State_ = T8_POLL_IDLE;
                commitCompletedBuffer(&d[5], copyLen);
            }
            return;
        }

        if (pciType == 0x10U && dlc >= 7U && d[2] == 0x63U) {
            const uint32_t rxAddr = (static_cast<uint32_t>(d[3]) << 16) |
                                    (static_cast<uint32_t>(d[4]) << 8) | d[5];
            if (rxAddr != (t8ReqAddr_ & 0x00FFFFFFUL)) return;
            const uint16_t totalIso = static_cast<uint16_t>((static_cast<uint16_t>(d[0] & 0x0FU) << 8) | d[1]);
            if (totalIso <= 4U) return;
            const uint8_t dataBytes = static_cast<uint8_t>(min<uint16_t>(sizeof(t8IsoBuf_), totalIso - 4U));
            t8IsoExpLen_  = min<uint8_t>(t8ReqLen_, dataBytes);
            const uint8_t inFirst = min<uint8_t>(t8IsoExpLen_, static_cast<uint8_t>(dlc - 6U));
            memcpy(t8IsoBuf_, &d[6], inFirst);
            t8IsoRxLen_   = inFirst;
            t8IsoNextSeq_ = 1U;
            if (t8IsoRxLen_ >= t8IsoExpLen_) {
                t8State_ = T8_POLL_IDLE;
                commitCompletedBuffer(t8IsoBuf_, t8IsoExpLen_);
            } else {
                const uint8_t fc[8] = { 0x30U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U };
                transmit(0x7E0U, fc, 8U, true, false);
                t8State_      = T8_POLL_WAIT_CF;
                t8ReqStartMs_ = nowMs;
            }
            return;
        }
    } else if (t8State_ == T8_POLL_WAIT_CF) {
        if ((d[0] & 0xF0U) == 0x20U && (d[0] & 0x0FU) == (t8IsoNextSeq_ & 0x0FU)) {
            const uint8_t rem = static_cast<uint8_t>(t8IsoExpLen_ - t8IsoRxLen_);
            const uint8_t nCopy = min<uint8_t>(rem, static_cast<uint8_t>(dlc - 1U));
            if (nCopy > 0U) {
                memcpy(&t8IsoBuf_[t8IsoRxLen_], &d[1], nCopy);
                t8IsoRxLen_ += nCopy;
            }
            t8IsoNextSeq_ = static_cast<uint8_t>((t8IsoNextSeq_ + 1U) & 0x0FU);
            if (t8IsoRxLen_ >= t8IsoExpLen_) {
                t8State_ = T8_POLL_IDLE;
                commitCompletedBuffer(t8IsoBuf_, t8IsoExpLen_);
            }
        }
    }
}

void PBusDriver::servicePeriodic740(uint32_t nowMs) {
    if (!twaiReady_ || listenOnly_ || flashSafeMode_) return;
    if ((debugMode_ != ICM_DBG_OFF && debugMode_ != ICM_DBG_ON_FAKE) ||
        (busTxFlags_ & ICM_BUSTX_ICM2_PERIODIC) == 0U) return;
    if (havePowerState_ && powerMode_ < ICM_PWR_IGN_ON) {
        last740TxMs_ = 0U;
        return; // Halt periodic 0x740 immediately when ignition (0x060) turns OFF
    }
    if (diag_.isNormalCommDisabled(nowMs)) return;

    // Only transmit 0x740 while P-Bus is actively awake (valid external RX within last 1000 ms)
    const bool busActive = hasExternalRx_ && (icm_elapsed_ms(nowMs, lastExternalRxMs_) <= 1000UL);
    if (!busActive) {
        last740TxMs_ = 0U;
        return;
    }

    if (last740TxMs_ == 0U || (nowMs - last740TxMs_) >= 3000UL) {
        const uint8_t f740[6] = { 0x40U, 0x01U, 0x00U, 0x00U, 0x62U, 0x00U };
        if (transmit(0x740U, f740, 6U, true, true)) {
            last740TxMs_ = nowMs;
        }
    }
}

void PBusDriver::serviceT8Card7Poll(uint32_t nowMs, bool card7Allowed) {
    if (!card7Allowed) {
        if (wasCard7PollAllowed_ || t8State_ != T8_POLL_IDLE ||
            (t8Live_.flags & ICM_T8_LIVE_POLL_ACTIVE) != 0U) {
            t8State_             = T8_POLL_IDLE;
            wasCard7PollAllowed_ = false;
            t8TimeoutStreak_     = 0U;
            t8ErrNotified_       = false;
            t8Live_.flags       &= static_cast<uint8_t>(~(ICM_T8_LIVE_POLL_ACTIVE | ICM_T8_LIVE_POLL_ERR));
            t8LiveDirty_         = true;
            emitT8LiveIfNeeded(nowMs, true);
        }
        return;
    }

    if (!wasCard7PollAllowed_) {
        wasCard7PollAllowed_ = true;
        t8Live_.flags |= ICM_T8_LIVE_POLL_ACTIVE;
        if (T8_ADDR_KNKDET_CNT == 0UL) t8Live_.flags |= ICM_T8_LIVE_KNK_UNCFG;
        if (T8_ADDR_MISSF_CNT == 0UL)  t8Live_.flags |= ICM_T8_LIVE_MIS_UNCFG;
        t8LiveDirty_ = true;
    }

    if (t8State_ != T8_POLL_IDLE) {
        if ((nowMs - t8ReqStartMs_) >= T8_POLL_REPLY_TIMEOUT_MS) {
            t8State_ = T8_POLL_IDLE;
            t8TimeoutStreak_++;
            if (t8TimeoutStreak_ >= T8_POLL_ERR_STREAK_THRESH && !t8ErrNotified_) {
                t8ErrNotified_   = true;
                t8Live_.last_nrc = 0x00U;
                t8Live_.flags   |= ICM_T8_LIVE_POLL_ERR;
                t8Live_.err_seq++;
                t8LiveDirty_     = true;
                emitT8LiveIfNeeded(nowMs, true);
            }
        }
        return;
    }

    if (t8LastPollTxMs_ != 0U && (nowMs - t8LastPollTxMs_) < T8_POLL_INTERVAL_MS) {
        emitT8LiveIfNeeded(nowMs, false);
        return;
    }

    // Select next configured poll slot (IGN always enabled via $23 or OBD 01 0E fallback)
    T8PollItem chosen = T8_ITEM_IGN;
    for (uint8_t attempt = 0U; attempt < 3U; attempt++) {
        const uint8_t cand = static_cast<uint8_t>((t8NextSlot_ + attempt) % 3U);
        if (cand == T8_ITEM_IGN) {
            chosen     = T8_ITEM_IGN;
            t8NextSlot_= 1U;
            break;
        }
        if (cand == T8_ITEM_KNK && T8_ADDR_KNKDET_CNT != 0UL) {
            chosen     = T8_ITEM_KNK;
            t8NextSlot_= 2U;
            break;
        }
        if (cand == T8_ITEM_MIS && T8_ADDR_MISSF_CNT != 0UL) {
            chosen     = T8_ITEM_MIS;
            t8NextSlot_= 0U;
            break;
        }
        if (cand == 2U) t8NextSlot_ = 0U;
    }

    uint8_t txReq[8] = {};
    t8CurItem_    = chosen;
    t8ReqIsObd0E_ = false;
    t8ReqAddr_    = 0UL;
    t8ReqLen_     = 0U;

    if (chosen == T8_ITEM_IGN && T8_ADDR_IGNPROT_FIOFFSET == 0UL) {
        t8ReqIsObd0E_ = true;
        txReq[0] = 0x02U;
        txReq[1] = 0x01U;
        txReq[2] = 0x0EU;
    } else {
        if (chosen == T8_ITEM_IGN) {
            t8ReqAddr_ = T8_ADDR_IGNPROT_FIOFFSET;
            t8ReqLen_  = static_cast<uint8_t>(constrain(T8_SIZE_IGNPROT_FIOFFSET, 1U, 12U));
        } else if (chosen == T8_ITEM_KNK) {
            t8ReqAddr_ = T8_ADDR_KNKDET_CNT;
            t8ReqLen_  = static_cast<uint8_t>(constrain(T8_SIZE_KNKDET_CNT, 1U, 12U));
        } else {
            t8ReqAddr_ = T8_ADDR_MISSF_CNT;
            t8ReqLen_  = static_cast<uint8_t>(constrain(T8_SIZE_MISSF_CNT, 1U, 12U));
        }
        txReq[0] = 0x06U;
        txReq[1] = 0x23U;
        txReq[2] = static_cast<uint8_t>((t8ReqAddr_ >> 16) & 0xFFU);
        txReq[3] = static_cast<uint8_t>((t8ReqAddr_ >> 8) & 0xFFU);
        txReq[4] = static_cast<uint8_t>(t8ReqAddr_ & 0xFFU);
        txReq[5] = 0x00U;
        txReq[6] = t8ReqLen_;
        txReq[7] = 0x00U;
    }

    if (transmit(0x7E0U, txReq, 8U, true, false)) {
        t8LastPollTxMs_ = nowMs;
        t8ReqStartMs_   = nowMs;
        t8State_        = T8_POLL_WAIT_REPLY;
    }
    emitT8LiveIfNeeded(nowMs, false);
}

void PBusDriver::tick(uint32_t nowMs) {
    diag_.tick(nowMs);
    scanner_.tick(nowMs);
    servicePeriodic740(nowMs);
    serviceCrank(nowMs);
    serviceSynthBurst(nowMs);

    if (havePowerState_ && icm_elapsed_ms(nowMs, lastPowerStateMs_) > 5000UL) {
        havePowerState_ = false;
    }

    const bool healthy      = isHealthy(nowMs);
    if (!healthy) {
        zeroSpeedSinceMs_ = 0U;
    }
    if (last320ValidMs_ != 0U && icm_elapsed_ms(nowMs, last320ValidMs_) > 1500UL) {
        telem_.gear_prndm = 0U;
        last320ValidMs_   = 0U;
    }
    if (telem_.rpm > 0U && lastRpmValidMs_ != 0U && icm_elapsed_ms(nowMs, lastRpmValidMs_) > 600UL) {
        telem_.rpm      = 0U;
        forceTelemEmit_ = true;
    }
    const bool allowObdPoll = havePowerState_ ? (powerMode_ >= ICM_PWR_IGN_ON) : (healthy && telem_.rpm > 0U);
    const bool uiModeFresh  = (lastUiBusModeMs_ != 0U) && (icm_elapsed_ms(nowMs, lastUiBusModeMs_) <= 1500UL);
    const bool testerBusy   = (lastExtTesterMs_ != 0U) && (icm_elapsed_ms(nowMs, lastExtTesterMs_) < 3000UL);

    // STRICT ZERO-BOG BUS ARCHITECTURE:
    //  - Cards 1-6 & ALL submenus transmit ZERO frames onto P-Bus (no periodic 0x740 or 0x7E0).
    //  - Card 7 (TRIONIC) polls T8 at 5-8 Hz ONLY while Main Menu Card 7 is active, awake, and idle.
    const bool card7Allowed = twaiReady_ && !listenOnly_ &&
                              ((busTxFlags_ & ICM_BUSTX_T8_CARD7_POLL) != 0U) &&
                              healthy && uiModeFresh &&
                              ((uiBusModeFlags_ & ICM_UIBUS_POLL_T8_CARD7) != 0U) &&
                              allowObdPoll && !crankActive_ && (crankPhase_ == CRANK_PHASE_IDLE) && !flashSafeMode_ &&
                              !scanner_.isBusy() && !diag_.isNormalCommDisabled(nowMs) && !testerBusy;
    serviceT8Card7Poll(nowMs, card7Allowed);

    // Passive P-Bus 0x301 calibrated gauge Boost PSI (0x7E8 OBD MAP fallback removed from background)
    const int16_t curBoostX10 = (last301Ms_ != 0U && icm_elapsed_ms(nowMs, last301Ms_) <= 1000UL)
                                    ? passiveBoostPsiX10_
                                    : 0;

    uint8_t crankSt = 0U;
    if (crankActive_) crankSt |= ICM_CRANK_ST_ACTIVE;
    if (crankCooldownUntilMs_ != 0U && static_cast<int32_t>(nowMs - crankCooldownUntilMs_) < 0) {
        crankSt |= ICM_CRANK_ST_COOLDOWN;
    }
    if (haveChallenge_) crankSt |= ICM_CRANK_ST_IMMO_RDY;
    if (last110ValidMs_ != 0U && icm_elapsed_ms(nowMs, last110ValidMs_) <= 500UL) {
        crankSt |= ICM_CRANK_ST_SEEN_110;
    }
    if (crankSt != telem_.crank_status) {
        forceTelemEmit_ = true;
    }

    // Stream compact P-Bus summary at ~18 Hz ONLY when UI needs high-rate Boost/RPM/Trionic/Submenu/Crank;
    // otherwise throttle to 0 Hz so UART stays completely quiet while still maintaining 2 Hz Heartbeat health.
    const uint32_t lastPeerRxMs = router_ ? router_->lastPortARxMs() : 0U;
    const bool peerOnline   = (lastPeerRxMs > 0U) && (icm_elapsed_ms(nowMs, lastPeerRxMs) <= 3500UL);
    const bool needSummary  = crankActive_ || (crankPhase_ != CRANK_PHASE_IDLE) ||
                              (uiModeFresh && ((uiBusModeFlags_ & ICM_UIBUS_NEED_PBUS_SUMMARY) != 0U));
    // Speed/RPM feed for the SID + Speed Warn must never fall back to a frozen snapshot: keep a 4 Hz
    // UART-only (zero CAN TX) summary while the P-Bus is alive even when the UI does not need 18 Hz.
    const uint32_t telemPeriodMs = needSummary ? (peerOnline ? 55UL : 500UL) : 250UL;
    const bool periodicDue  = (needSummary || healthy) && (icm_elapsed_ms(nowMs, lastTelemMs_) >= telemPeriodMs);
    if (uartSleepActive_) {
        return; // Coordinated 3-MCU bus sleep active: keep COBS UART link completely silent
    }
    if (router_ && (forceTelemEmit_ || periodicDue)) {
        lastTelemMs_    = nowMs;
        forceTelemEmit_ = false;
        telem_.pbus_ok       = healthy ? 1U : 0U;
        telem_.pbus_dtc_count= scanner_.lastDtcCount();
        telem_.pbus_drops    = dropCount_;
        telem_.boost_psi_x10 = healthy ? curBoostX10 : 0;
        telem_.boost_pct     = (healthy && curBoostX10 > 0)
                                   ? static_cast<uint8_t>(constrain((static_cast<int32_t>(curBoostX10) * 100L) / 180L, 0L, 100L))
                                   : 0U;
        telem_.crank_status  = crankSt;
        const bool iatFresh  = healthy && (lastIatMs_ != 0U) && (icm_elapsed_ms(nowMs, lastIatMs_) <= 5000UL) && (iatC_ > -60);
        telem_.iat_c         = iatFresh ? iatC_ : -99;
        telem_.ext_flags     = (iatFresh ? ICM_EXT_IAT_VALID : 0U) |
                               (scanner_.isBusy() ? ICM_EXT_SCAN_BUSY : 0U);
        if (!healthy) {
            telem_.rpm           = 0U;
            telem_.speed_kph10   = 0U;
            telem_.boost_pct     = 0U;
            telem_.boost_psi_x10 = 0;
            telem_.iat_c         = -99;
        }
        router_->send(ICM_NODE_C6_IBUS_RTC, ICM_MSG_TELEM_PBUS, ICM_FLAG_HIGH_PRIO, &telem_, sizeof(telem_));
    }
}

bool PBusDriver::isHealthy(uint32_t nowMs) const {
    return twaiReady_ && !busOff_ && hasExternalRx_ && (icm_elapsed_ms(nowMs, lastExternalRxMs_) <= 2500UL);
}

void PBusDriver::serviceTwaiAlerts(uint32_t nowMs) {
    if (!twaiReady_) return;
    uint32_t alerts = 0U;
    if (twai_read_alerts(&alerts, 0) != ESP_OK || alerts == 0U) return;
    if ((alerts & TWAI_ALERT_TX_FAILED) != 0U) {
        txFailPending_ = true;      // frame aborted without bus ACK (single-shot / bus-off abort)
        lastTxFailMs_  = nowMs;
    }
    if ((alerts & TWAI_ALERT_ERR_PASS) != 0U) {
        errPassive_    = true;
        txFailPending_ = true;
        lastTxFailMs_  = nowMs;
        if (!hasExternalActivityWithin(nowMs, 500UL)) {
            abortStalePendingTx(nowMs);
        }
    }
    if ((alerts & TWAI_ALERT_ERR_ACTIVE) != 0U) errPassive_ = false;
    if ((alerts & TWAI_ALERT_BUS_OFF) != 0U) {
        busOff_        = true;
        txFailPending_ = true;
        lastTxFailMs_  = nowMs;
        (void)twai_clear_transmit_queue();
        (void)twai_initiate_recovery();
    }
    if ((alerts & TWAI_ALERT_BUS_RECOVERED) != 0U) {
        (void)twai_start();
        busOff_     = false;
        errPassive_ = false;
    }
}

uint8_t PBusDriver::linkFlags(uint32_t nowMs) const {
    uint8_t f = static_cast<uint8_t>(ICM_HB_LINK_VALID);
    if (hasExternalRx_) {
        f |= static_cast<uint8_t>(ICM_HB_LINK_EXT_SEEN);
        if (icm_elapsed_ms(nowMs, lastExternalRxMs_) <= ICM_LINK_LIVE_WINDOW_MS) {
            f |= static_cast<uint8_t>(ICM_HB_LINK_EXT_LIVE);
        }
    }
    if (txFailPending_ && icm_elapsed_ms(nowMs, lastTxFailMs_) <= ICM_LINK_LIVE_WINDOW_MS) {
        f |= static_cast<uint8_t>(ICM_HB_LINK_TX_FAIL);
    }
    if (errPassive_ || twaiTxErr_ >= 128U || twaiRxErr_ >= 128U) {
        f |= static_cast<uint8_t>(ICM_HB_LINK_ERR_PASSIVE);
    }
    if (busOff_ || twaiState_ == static_cast<uint8_t>(TWAI_STATE_BUS_OFF) ||
        twaiState_ == static_cast<uint8_t>(TWAI_STATE_RECOVERING)) {
        f |= static_cast<uint8_t>(ICM_HB_LINK_BUS_OFF);
    }
    if (uartSleepActive_) {
        f |= static_cast<uint8_t>(ICM_HB_LINK_SLEEP);
    }
    return f;
}

bool PBusDriver::hasExternalActivityWithin(uint32_t nowMs, uint32_t windowMs) const {
    return twaiReady_ && !busOff_ && hasExternalRx_ && (icm_elapsed_ms(nowMs, lastExternalRxMs_) <= windowMs);
}

uint32_t PBusDriver::externalSilenceMs(uint32_t nowMs) const {
    return hasExternalRx_ ? icm_elapsed_ms(nowMs, lastExternalRxMs_) : nowMs;
}

void PBusDriver::fillBusDiag(IcmBusDiagPayload& out) const {
    out.twai_state    = static_cast<uint8_t>(twaiState_ | (listenOnly_ ? ICM_TWAI_DIAG_LISTEN_ONLY_BIT : 0U));
    out.th8056_mode   = 0U;
    out.tec           = twaiTxErr_;
    out.rec           = twaiRxErr_;
    out.bus_err       = twaiBusErr_;
    out.can_rx_frames = rxFrames_;
    out.can_tx_frames = txFrames_;
    for (uint8_t i = 0; i < 4U; i++) {
        out.last_rx_ids[i] = lastRxIds_[i];
    }
    out.hpd_tx_frames = 0U;
    out.hpd_rx_frames = 0U;
}
