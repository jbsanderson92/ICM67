#include "ibus_driver.h"
#include "driver/gpio.h"
#include <string.h>

namespace {
constexpr uint16_t kCcWatchIds[20] = {
    0x060U, 0x070U, 0x090U, 0x091U, 0x108U, 0x140U, 0x160U, 0x170U, 0x183U, 0x210U,
    0x230U, 0x300U, 0x370U, 0x380U, 0x390U, 0x440U, 0x480U, 0x490U, 0x530U, 0x532U
};

int ccWatchIndex(uint16_t id) {
    for (size_t i = 0; i < 20U; i++) {
        if (kCcWatchIds[i] == id) return static_cast<int>(i);
    }
    return -1;
}

// Hardware wake-edge latch set by TH8056 RXD falling edge on PIN_C6_2_IBUS_RX when an OEM master
// (BCM / CIM / REC) emits a >6.6V-7.9V High-Voltage Wakeup pulse on the sleeping GMLAN SW-CAN bus.
volatile bool s_ibusRxdWakeEdge = false;

void IRAM_ATTR onIbusRxdWakeIsr() {
    s_ibusRxdWakeEdge = true;
}

bool isValidExternalIbusFrame(const twai_message_t& msg) {
    return !msg.extd && !msg.self && !msg.rtr && (msg.data_length_code <= 8U);
}
} // namespace

bool IBusDriver::installTwaiDriver(bool listenOnly) {
    // Always detach any GPIO wake ISR BEFORE twai_driver_install() binds ESP32-C6 TWAI0 GPIO matrix signals
    disarmRxdWakeTrigger();
    gpio_set_level(static_cast<gpio_num_t>(PIN_C6_2_IBUS_TX), 1);
    pinMode(PIN_C6_2_IBUS_TX, OUTPUT);
    digitalWrite(PIN_C6_2_IBUS_TX, HIGH);
    pinMode(PIN_C6_2_IBUS_RX, INPUT_PULLUP);

    twai_general_config_t g = TWAI_GENERAL_CONFIG_DEFAULT(
        static_cast<gpio_num_t>(PIN_C6_2_IBUS_TX),
        static_cast<gpio_num_t>(PIN_C6_2_IBUS_RX),
        listenOnly ? TWAI_MODE_LISTEN_ONLY : TWAI_MODE_NORMAL);
    g.rx_queue_len = 256;
    g.tx_queue_len = 32;
    // Honest link-state alerts (consumed non-blocking in poll(); no callbacks / no extra tasks)
    g.alerts_enabled = TWAI_ALERT_TX_FAILED | TWAI_ALERT_ERR_PASS | TWAI_ALERT_ERR_ACTIVE |
                       TWAI_ALERT_BUS_OFF | TWAI_ALERT_BUS_RECOVERED;

    // 40 MHz XTAL / (60 * (1 + 15 + 4)) = 33,333.33 bps (Saab 9-3 GMLAN SWCAN, 80% sample point)
    twai_timing_config_t t = TWAI_TIMING_CONFIG_50KBITS();
#if SOC_TWAI_CLK_SUPPORT_XTAL
    t.clk_src              = TWAI_CLK_SRC_XTAL;
#else
    t.clk_src              = TWAI_CLK_SRC_DEFAULT;
#endif
    t.quanta_resolution_hz = 0;
    t.brp                  = 60;
    t.prop_seg             = 0;
    t.tseg_1               = 15;
    t.tseg_2               = 4;
    t.sjw                  = 3;
    t.ssp_offset           = 0;
    t.triple_sampling      = false;
    if (bitrate_ != kNominalBitrate && !icm_twai_timing_for_bitrate(bitrate_, t)) {
        bitrate_ = kNominalBitrate;   // keep the historic 33.333k timing above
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
    if (bitrate_ >= kHighSpeedMinBps) {
        setTransceiverMode(TH8056_MODE_HIGH_SPEED);
    }
    return twaiReady_;
}

uint8_t IBusDriver::setBitrate(uint32_t bps) {
    twai_timing_config_t probe{};
    if (bps != kNominalBitrate && !icm_twai_timing_for_bitrate(bps, probe)) {
        return ICM_BITRATE_ST_UNSUPPORTED;
    }
    if (wakeState_ != WAKE_STATE_AWAKE) {
        exitTransceiverSleep();
    }
    if (bps == bitrate_ && twaiReady_) {
        return ICM_BITRATE_ST_OK;
    }
    const bool lo = desiredListenOnly_;
    if (twaiReady_) {
        twai_stop();
        twai_driver_uninstall();
        twaiReady_ = false;
    }
    batch_.count = 0U;
    bitrate_     = bps;
    if (bps < kHighSpeedMinBps) {
        setTransceiverMode(TH8056_MODE_NORMAL);   // wave-shaping back on for 33.3k
    }
    if (installTwaiDriver(lo)) {
        return ICM_BITRATE_ST_OK;
    }
    bitrate_ = kNominalBitrate;
    setTransceiverMode(TH8056_MODE_NORMAL);
    installTwaiDriver(lo);
    return ICM_BITRATE_ST_TWAI_ERR;
}

bool IBusDriver::begin(IcmRouter* router, bool listenOnly, bool allowHvWake) {
    router_            = router;
    desiredListenOnly_ = listenOnly;
    listenOnly_        = listenOnly;
    allowHvWake_       = allowHvWake;
    rawStreamEnabled_  = false;
    rawStreamLeaseMs_  = 0;
    batch_.bus_id      = ICM_BUS_IBUS;
    batch_.count       = 0;
    twaiState_         = 0xFFU;
    twaiBusErr_        = 0U;
    lastWakePulseMs_   = 0U;
    lastExternalRxMs_  = 0U;
    hasExternalRx_     = false;
    wokeFromSleepEdge_ = false;
    wakeState_         = WAKE_STATE_AWAKE;
    rxdWakeArmed_      = false;
    wakeVerifyStartMs_ = 0U;
    s_ibusRxdWakeEdge  = false;
    for (uint8_t i = 0; i < 4U; i++) {
        lastRxIds_[i] = 0xFFFFU;
    }
    memset(ccShadowData_, 0, sizeof(ccShadowData_));
    memset(ccShadowDlc_, 0, sizeof(ccShadowDlc_));
    memset(ccShadowValid_, 0, sizeof(ccShadowValid_));

    if (TH8056_MODE0_PIN >= 0) pinMode(TH8056_MODE0_PIN, OUTPUT);
    if (TH8056_MODE1_PIN >= 0) pinMode(TH8056_MODE1_PIN, OUTPUT);
    setTransceiverMode(TH8056_MODE_NORMAL);

    const bool ok = installTwaiDriver(desiredListenOnly_);
    if (ok && !desiredListenOnly_ && allowHvWake_ && !isTxInhibited()) {
        sendWakePulse0x100();
    }
    return ok;
}

void IBusDriver::setListenOnly(bool listenOnly) {
    desiredListenOnly_ = listenOnly;
    if (wakeState_ != WAKE_STATE_AWAKE) {
        // Keep SLEEP / WAKE_VERIFY undisturbed; desiredListenOnly_ takes effect upon AWAKE
        return;
    }
    if (twaiReady_ && listenOnly == listenOnly_) {
        return;
    }
    if (twaiReady_) {
        twai_stop();
        twai_driver_uninstall();
        twaiReady_ = false;
    }
    setTransceiverMode((bitrate_ >= kHighSpeedMinBps) ? TH8056_MODE_HIGH_SPEED : TH8056_MODE_NORMAL);
    installTwaiDriver(desiredListenOnly_);
}

void IBusDriver::setRawCanStreamEnabled(bool en, uint32_t nowMs) {
    rawStreamEnabled_ = en;
    if (en) {
        rawStreamLeaseMs_ = nowMs;
    } else {
        batch_.count = 0U;
    }
}

void IBusDriver::emitCheckControlEdgeIfNeeded(uint16_t canId, const uint8_t* data, uint8_t dlc, uint32_t nowMs) {
    if (!router_) return;
    const int idx = ccWatchIndex(canId);
    if (idx < 0) return;

    const uint8_t n = (dlc > 8U) ? 8U : dlc;
    uint8_t rawPadded[8] = {};
    if (n > 0U && data != nullptr) {
        memcpy(rawPadded, data, n);
    }

    uint8_t shadowKey[8] = {};
    memcpy(shadowKey, rawPadded, 8U);
    if (canId == 0x108U) {
        // Ignore continuous RPM and 1/128 km/h speed jitter; forward only engine-run state or >3 km/h threshold edges.
        const bool spdValid = ((rawPadded[0] & 0x08U) == 0U) && (n >= 6U);
        const uint16_t rawSpd128 = spdValid
            ? static_cast<uint16_t>((static_cast<uint16_t>(rawPadded[4]) << 8) | rawPadded[5])
            : 0U;
        memset(shadowKey, 0, sizeof(shadowKey));
        shadowKey[0] = rawPadded[0] & 0x07U;
        shadowKey[4] = ((rawSpd128 >> 7) > 3U) ? 1U : 0U;
    } else if (canId == 0x170U) {
        // Quantize coolant byte to >= 118C threshold (raw >= 158) so gradual warm-up doesn't spam edge packets.
        shadowKey[1] = (rawPadded[1] >= 158U && rawPadded[1] < 240U) ? 1U : 0U;
        if (n >= 3U) {
            shadowKey[2] = (rawPadded[2] == 0xFFU) ? 0xFFU : 0x00U;
        }
    }

    if (ccShadowValid_[idx] && ccShadowDlc_[idx] == n &&
        memcmp(ccShadowData_[idx], shadowKey, 8U) == 0) {
        return;
    }

    ccShadowValid_[idx] = true;
    ccShadowDlc_[idx]   = n;
    memcpy(ccShadowData_[idx], shadowKey, 8U);

    IcmCanFramePayload f{};
    f.bus_id      = ICM_BUS_IBUS;
    f.frame_flags = ICM_CAN_FLAG_NONE;
    f.can_id      = canId;
    f.ts_ms       = nowMs;
    f.dlc         = n;
    memcpy(f.data, rawPadded, 8U);
    router_->send(ICM_NODE_S3_MASTER, ICM_MSG_CAN_FRAME, ICM_FLAG_NONE, &f, sizeof(f));
}

void IBusDriver::appendLogBatch(uint16_t canId, const uint8_t* data, uint8_t dlc, bool selfTx, uint32_t nowMs) {
    if (!router_) return;
    if (!rawStreamEnabled_) {
        batch_.count = 0U;
        if (!selfTx) {
            if (canId == 0x247U || canId == 0x101U || canId == 0x645U) {
                forwardDiagFrame(canId, data, dlc, nowMs);
            } else {
                emitCheckControlEdgeIfNeeded(canId, data, dlc, nowMs);
            }
        }
        return;
    }
    if (batch_.count == 0U) {
        batch_.bus_id     = ICM_BUS_IBUS;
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

    // Flasher diagnostic responses never ride in batches during Flash-Safe (see forwardDiagFrame()),
    // so bulk batches no longer need forced flushes / HIGH_PRIO escalation that starved the UART queue.
    if (batch_.count >= ICM_CAN_BATCH_MAX_RECORDS) {
        flushLogBatch();
    }
}

bool IBusDriver::isFlasherDiagRespId(uint16_t id) const {
    // GMLAN USDT physical responses (0x640..0x65F incl. 0x641 CIM / 0x645), OBD/ECM 0x7E8..0x7EF,
    // UUDT 0x540..0x55F / 0x5E8..0x5EF, plus the response IDs learned from the active tester request ID.
    if (id >= 0x640U && id <= 0x65FU) return true;
    if (id >= 0x7E8U && id <= 0x7EFU) return true;
    if (id >= 0x540U && id <= 0x55FU) return true;
    if (id >= 0x5E8U && id <= 0x5EFU) return true;
    return (learnedRespId_ != 0U && id == learnedRespId_) || (learnedUudtId_ != 0U && id == learnedUudtId_);
}

void IBusDriver::learnInjectedTxId(uint16_t canId) {
    if (canId >= 0x7E0U && canId <= 0x7E7U) {
        learnedRespId_ = static_cast<uint16_t>(canId + 8U);
        learnedUudtId_ = static_cast<uint16_t>(canId - 0x1F8U); // 0x7E0..0x7E7 -> 0x5E8..0x5EF
    } else if (canId >= 0x200U && canId <= 0x2FFU) {
        learnedRespId_ = static_cast<uint16_t>(canId + 0x400U);
        learnedUudtId_ = static_cast<uint16_t>(canId + 0x300U);
    }
}

void IBusDriver::forwardDiagFrame(uint16_t canId, const uint8_t* data, uint8_t dlc, uint32_t nowMs) {
    if (!router_) return;
    IcmCanFramePayload f{};
    f.bus_id      = ICM_BUS_IBUS;
    f.frame_flags = ICM_CAN_FLAG_NONE;
    f.can_id      = canId;
    f.ts_ms       = nowMs;
    f.dlc         = (dlc > 8U) ? 8U : dlc;
    if (f.dlc > 0U && data != nullptr) {
        memcpy(f.data, data, f.dlc);
    }
    if (!router_->send(ICM_NODE_S3_MASTER, ICM_MSG_CAN_FRAME, ICM_FLAG_HIGH_PRIO, &f, sizeof(f))) {
        // Flush queued HIGH_PRIO packets into UART TX FIFO so UUDT $A9 bursts never drop frames
        router_->serviceTx();
        if (!router_->send(ICM_NODE_S3_MASTER, ICM_MSG_CAN_FRAME, ICM_FLAG_HIGH_PRIO, &f, sizeof(f))) {
            dropCount_++;
            return;
        }
    }
    router_->serviceTx();
}

void IBusDriver::flushLogBatch() {
    if (!router_ || batch_.count == 0U) return;
    const uint8_t payloadLen = static_cast<uint8_t>(6U + (batch_.count * sizeof(IcmPackedCanRecord)));
    const uint8_t flags      = ICM_FLAG_NONE;   // bulk log traffic must never occupy the HIGH_PRIO lane
    if (!router_->send(ICM_NODE_S3_MASTER, ICM_MSG_CAN_LOG_BATCH, flags, &batch_, payloadLen)) {
        dropCount_ += batch_.count;
    }
    batch_.count = 0U;
}

bool IBusDriver::ensureTwaiRunning() {
    if (!twaiReady_) return false;
    twai_status_info_t st{};
    if (twai_get_status_info(&st) != ESP_OK) {
        return false;
    }
    if (st.state == TWAI_STATE_BUS_OFF) {
        twai_initiate_recovery();
        twai_get_status_info(&st);
    } else if (st.state == TWAI_STATE_STOPPED) {
        twai_start();
        twai_get_status_info(&st);
    }
    twaiState_  = static_cast<uint8_t>(st.state);
    twaiTxErr_  = (st.tx_error_counter > 255U) ? 255U : static_cast<uint8_t>(st.tx_error_counter);
    twaiRxErr_  = (st.rx_error_counter > 255U) ? 255U : static_cast<uint8_t>(st.rx_error_counter);
    twaiBusErr_ = st.bus_error_count;
    busOff_     = (st.state == TWAI_STATE_BUS_OFF);
    return (st.state == TWAI_STATE_RUNNING) && !busOff_;
}

void IBusDriver::handleExternalRxFrame(const twai_message_t& msg, uint32_t nowMs, RxFrameCallback onRx, void* ctx) {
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
    const uint8_t dlc = (msg.data_length_code > 8U) ? 8U : msg.data_length_code;
    if ((flashSafeMode_ || learnedRespId_ != 0U) && isFlasherDiagRespId(id)) {
        forwardDiagFrame(id, msg.data, dlc, nowMs);   // dedicated low-latency flasher/Tech 2/SaabDiagVM RX path
    } else {
        appendLogBatch(id, msg.data, dlc, false, nowMs);
    }
    if (onRx) {
        onRx(msg, nowMs, ctx);
    }
}

void IBusDriver::poll(uint32_t nowMs, RxFrameCallback onRx, void* ctx) {
    // Stage 1: SLEEP — TWAI stopped/uninstalled (TX recessive HIGH), TH8056 in 0,0 Sleep Mode.
    // Watch for TH8056 RXD falling-edge / active-LOW High-Voltage Wakeup pulse on PIN_C6_2_IBUS_RX.
    if (wakeState_ == WAKE_STATE_SLEEP) {
        if (s_ibusRxdWakeEdge || (digitalRead(PIN_C6_2_IBUS_RX) == LOW)) {
            beginWakeVerification(nowMs);
        }
        if (wakeState_ != WAKE_STATE_VERIFY) {
            return;
        }
    }

    // Stage 2: WAKE_VERIFY — TH8056 in Normal Mode (1,1) + TWAI in silent Listen-Only mode for 400 ms.
    // Require >= 1 valid, error-free standard 11-bit external I-Bus frame before transitioning to AWAKE.
    if (wakeState_ == WAKE_STATE_VERIFY) {
        twai_message_t wakeBuf[8]{};
        uint8_t wakeCnt = 0U;
        if (twaiReady_) {
            twai_message_t msg{};
            while (twai_receive(&msg, 0) == ESP_OK) {
                if (isValidExternalIbusFrame(msg) && wakeCnt < 8U) {
                    wakeBuf[wakeCnt++] = msg;
                }
            }
        }
        if (wakeCnt >= 1U) {
            // Valid GMLAN SW-CAN frame verified! Transition WAKE_VERIFY -> AWAKE, restore normal TX/ACK
            // mode if configured (!desiredListenOnly_), and wake S3 / Node 1.
            wakeState_         = WAKE_STATE_AWAKE;
            wakeVerifyStartMs_ = 0U;
            wokeFromSleepEdge_ = true;
            if (!desiredListenOnly_ && listenOnly_) {
                if (twaiReady_) {
                    (void)twai_stop();
                    (void)twai_driver_uninstall();
                    twaiReady_ = false;
                }
                (void)installTwaiDriver(false);
            }
            for (uint8_t i = 0U; i < wakeCnt; i++) {
                handleExternalRxFrame(wakeBuf[i], nowMs, onRx, ctx);
            }
        } else {
            // Drain any Listen-Only alerts silently while awaiting valid frame
            if (twaiReady_) {
                uint32_t ignoredAlerts = 0U;
                (void)twai_read_alerts(&ignoredAlerts, 0);
            }
            if (icm_elapsed_ms(nowMs, wakeVerifyStartMs_) >= kWakeVerifyWindowMs) {
                // 400 ms expired with 0 valid frames (voltage spike / noise): quietly stop TWAI,
                // return TH8056 to 0,0 Sleep, and re-arm RXD wake without waking S3 or SID.
                quiesceTwaiForSleep();
#if !IBUS_BENCH_5V_SLEEP_WAKE
                setTransceiverMode(TH8056_MODE_SLEEP);
#endif
                wakeState_         = WAKE_STATE_SLEEP;
                wakeVerifyStartMs_ = 0U;
                armRxdWakeTrigger();
            }
            return;
        }
    }

    if (!twaiReady_) return;

    if (rawStreamEnabled_ && icm_elapsed_ms(nowMs, rawStreamLeaseMs_) > 3500UL) {
        rawStreamEnabled_ = false;
        flashSafeMode_    = false;
        batch_.count      = 0U;
    }

    twai_message_t msg{};
    while (twai_receive(&msg, 0) == ESP_OK) {
        // Strictly ignore extended IDs and any self-reception echoes so own TX / alerts NEVER reset bus activity timers
        if (isValidExternalIbusFrame(msg)) {
            handleExternalRxFrame(msg, nowMs, onRx, ctx);
        }
    }

    const uint32_t batchWaitMs = flashSafeMode_ ? 8UL : 25UL;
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
                twai_initiate_recovery();
            } else if (st.state == TWAI_STATE_STOPPED) {
                twai_start();
            }
        }
    }
}

bool IBusDriver::transmit(uint16_t canId, const uint8_t* data, uint8_t dlc, bool selfTx, bool logToStream, uint32_t timeoutMs) {
    if (wakeState_ != WAKE_STATE_AWAKE) {
        // Never allow background periodic frames to disturb SLEEP or the 400 ms WAKE_VERIFY window;
        // explicit injected tool frames wake cleanly before transmitting.
        if (selfTx && !diagBypassOnce_) return false;
        exitTransceiverSleep();
    }
    if (!twaiReady_ || listenOnly_) return false;
    if (selfTx && isTxInhibitedFor(canId)) {   // DEBUG: ON - PASSIVE -> zero ICM2 identity frames (lighting role only)
        inhibitedTx_++;
        return false;
    }
    if (!selfTx) {
        learnInjectedTxId(canId);
    }
    if (busOff_ || twaiState_ != TWAI_STATE_RUNNING) {
        if (!ensureTwaiRunning()) return false;
    }
    twai_message_t tx{};
    tx.identifier       = canId & 0x7FFU;
    tx.data_length_code = (dlc > 8U) ? 8U : dlc;
    if (tx.data_length_code > 0U && data != nullptr) {
        memcpy(tx.data, data, tx.data_length_code);
    }
    const TickType_t ticks = (timeoutMs > 0U) ? pdMS_TO_TICKS(timeoutMs) : 0;
    if (twai_transmit(&tx, ticks) != ESP_OK) {
        dropCount_++;
        return false;
    }
    txFrames_++;
    if (logToStream) {
        appendLogBatch(static_cast<uint16_t>(tx.identifier), tx.data, tx.data_length_code, selfTx, millis());
    }
    return true;
}

void IBusDriver::setTransceiverMode(Th8056Mode mode) {
    // Melexis TH8056 / NCV7356 mode truth table:
    //   MODE0=0, MODE1=0 : Sleep Mode (~30-60 uA; 5V RX off; >6.6-7.9V HVW detector -> RXD LOW)
    //   MODE0=0, MODE1=1 : High-Voltage Wake-Up TX Mode (~10-12.5V; explicit wake TX only)
    //   MODE0=1, MODE1=0 : High-Speed Mode (83.333 kbps download)
    //   MODE0=1, MODE1=1 : Normal Mode (33.333 kbps 5V TX/RX)
    switch (mode) {
        case TH8056_MODE_SLEEP:
            mode0High_ = false;
            mode1High_ = false;
            break;
        case TH8056_MODE_HV_WAKE:
            mode0High_ = false;
            mode1High_ = true;
            break;
        case TH8056_MODE_HIGH_SPEED:
            mode0High_ = true;
            mode1High_ = false;
            break;
        case TH8056_MODE_NORMAL:
        default:
            mode0High_ = true;
            mode1High_ = true;
            break;
    }
    if (TH8056_MODE0_PIN >= 0) digitalWrite(TH8056_MODE0_PIN, mode0High_ ? HIGH : LOW);
    if (TH8056_MODE1_PIN >= 0) digitalWrite(TH8056_MODE1_PIN, mode1High_ ? HIGH : LOW);
}

void IBusDriver::quiesceTwaiForSleep() {
    if (twaiReady_) {
        (void)twai_clear_transmit_queue();
        (void)twai_stop();
        (void)twai_driver_uninstall();
        twaiReady_ = false;
    }
    busOff_     = false;
    errPassive_ = false;
    twaiTxErr_  = 0U;
    twaiRxErr_  = 0U;
    twaiState_  = static_cast<uint8_t>(TWAI_STATE_STOPPED);
    // Re-bind TX pin to plain GPIO OUTPUT driven recessive HIGH so zero ACK bits, late frames,
    // or active error flags can disturb a sleeping car bus.
    gpio_set_level(static_cast<gpio_num_t>(PIN_C6_2_IBUS_TX), 1);
    pinMode(PIN_C6_2_IBUS_TX, OUTPUT);
    digitalWrite(PIN_C6_2_IBUS_TX, HIGH);
}

void IBusDriver::disarmRxdWakeTrigger() {
    if (rxdWakeArmed_) {
        const int irq = digitalPinToInterrupt(PIN_C6_2_IBUS_RX);
        if (irq >= 0) {
            detachInterrupt(irq);
        }
        gpio_intr_disable(static_cast<gpio_num_t>(PIN_C6_2_IBUS_RX));
        rxdWakeArmed_ = false;
    }
    s_ibusRxdWakeEdge = false;
}

void IBusDriver::armRxdWakeTrigger() {
    disarmRxdWakeTrigger();
    pinMode(PIN_C6_2_IBUS_RX, INPUT_PULLUP);
    delayMicroseconds(60); // Allow TH8056 RXD pin to settle after switching to 0,0 Sleep Mode
    s_ibusRxdWakeEdge = false;
    const int irq = digitalPinToInterrupt(PIN_C6_2_IBUS_RX);
    if (irq >= 0) {
        attachInterrupt(irq, onIbusRxdWakeIsr, FALLING);
        rxdWakeArmed_ = true;
    }
    if (digitalRead(PIN_C6_2_IBUS_RX) == LOW) {
        s_ibusRxdWakeEdge = true;
    }
}

void IBusDriver::beginWakeVerification(uint32_t nowMs) {
    // Detach RXD GPIO interrupt BEFORE twai_driver_install() so ESP32-C6 TWAI GPIO matrix mux
    // is bound cleanly when TWAI restarts.
    disarmRxdWakeTrigger();
    setTransceiverMode((bitrate_ >= kHighSpeedMinBps) ? TH8056_MODE_HIGH_SPEED : TH8056_MODE_NORMAL);
    if (!installTwaiDriver(true)) { // Strictly Listen-Only (silent) for 400 ms validation window
        quiesceTwaiForSleep();
#if !IBUS_BENCH_5V_SLEEP_WAKE
        setTransceiverMode(TH8056_MODE_SLEEP);
#endif
        wakeState_         = WAKE_STATE_SLEEP;
        wakeVerifyStartMs_ = 0U;
        armRxdWakeTrigger();
        return;
    }
    wakeState_         = WAKE_STATE_VERIFY;
    wakeVerifyStartMs_ = (nowMs != 0U) ? nowMs : 1U;
}

void IBusDriver::enterTransceiverSleep() {
    if (batch_.count > 0U) {
        flushLogBatch();
    }
    disarmRxdWakeTrigger();
    quiesceTwaiForSleep();
#if IBUS_BENCH_5V_SLEEP_WAKE
    // Optional 5V-only desk CAN generator bench mode (off by default): keep 5V RX comparator on
    // while TWAI stays uninstalled (TX recessive HIGH) and validate via 400 ms Listen-Only window.
    setTransceiverMode((bitrate_ >= kHighSpeedMinBps) ? TH8056_MODE_HIGH_SPEED : TH8056_MODE_NORMAL);
#else
    // True OEM Saab 9-3 Sleep: TH8056 MODE0=0, MODE1=0 (~30-60 uA; 5V RX off; HVW detector ON)
    setTransceiverMode(TH8056_MODE_SLEEP);
#endif
    wakeState_         = WAKE_STATE_SLEEP;
    wakeVerifyStartMs_ = 0U;
    wokeFromSleepEdge_ = false;
    armRxdWakeTrigger();
}

void IBusDriver::serviceTwaiAlerts(uint32_t nowMs) {
    if (!twaiReady_) return;
    uint32_t alerts = 0U;
    if (twai_read_alerts(&alerts, 0) != ESP_OK || alerts == 0U) return;
    if ((alerts & TWAI_ALERT_TX_FAILED) != 0U) {
        txFailPending_ = true;      // frame aborted without bus ACK (single-shot / bus-off abort)
        lastTxFailMs_  = nowMs;
    }
    if ((alerts & TWAI_ALERT_ERR_PASS) != 0U)   errPassive_ = true;
    if ((alerts & TWAI_ALERT_ERR_ACTIVE) != 0U) errPassive_ = false;
    if ((alerts & TWAI_ALERT_BUS_OFF) != 0U) {
        busOff_ = true;             // twaiState_ untouched so the 100 ms status block still initiates recovery
    }
    if ((alerts & TWAI_ALERT_BUS_RECOVERED) != 0U) {
        busOff_     = false;
        errPassive_ = false;
    }
}

uint8_t IBusDriver::linkFlags(uint32_t nowMs) const {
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
    if (isSleepOrVerifying()) {
        f |= static_cast<uint8_t>(ICM_HB_LINK_SLEEP);
    }
    return f;
}

void IBusDriver::exitTransceiverSleep() {
    if (wakeState_ == WAKE_STATE_AWAKE && twaiReady_ && (listenOnly_ == desiredListenOnly_) &&
        (mode0High_ || mode1High_)) {
        return;
    }
    disarmRxdWakeTrigger();
    if (twaiReady_ && listenOnly_ != desiredListenOnly_) {
        (void)twai_stop();
        (void)twai_driver_uninstall();
        twaiReady_ = false;
    }
    setTransceiverMode((bitrate_ >= kHighSpeedMinBps) ? TH8056_MODE_HIGH_SPEED : TH8056_MODE_NORMAL);
    wakeState_         = WAKE_STATE_AWAKE;
    wakeVerifyStartMs_ = 0U;
    if (!twaiReady_) {
        (void)installTwaiDriver(desiredListenOnly_);
    }
}

bool IBusDriver::sendSwcanHvWakeup(uint16_t wakeupId, const uint8_t* data, uint8_t dlc,
                                   bool skipIfActive500ms, RxFrameCallback onRx, void* ctx) {
    const uint32_t now0 = millis();
    if (wakeState_ != WAKE_STATE_AWAKE) {
        exitTransceiverSleep();
    }
    if (skipIfActive500ms && hasExternalActivityWithin(now0, 500UL)) {
        return true; // I-Bus already has live external ECU traffic within last 500 ms -> skip 12V HVWU pulse
    }
    if (!twaiReady_) {
        setTransceiverMode(TH8056_MODE_NORMAL);
        return false;
    }
    if (listenOnly_) {
        setListenOnly(false);
    }
    bool running = !busOff_ && (twaiState_ == TWAI_STATE_RUNNING);
    if (!running) {
        for (uint8_t attempt = 0U; attempt < 8U; attempt++) {
            if (ensureTwaiRunning()) {
                running = true;
                break;
            }
            delay(1);
        }
    }
    if (!running) {
        setTransceiverMode(TH8056_MODE_NORMAL);
        return false;
    }

    // Melexis TH8056 12V High-Voltage Wakeup TX Mode: MODE0=LOW, MODE1=HIGH
    setTransceiverMode(TH8056_MODE_HV_WAKE);
    delayMicroseconds(250);

    twai_message_t tx{};
    tx.identifier       = ((wakeupId != 0U) ? wakeupId : 0x100U) & 0x7FFU;
    tx.data_length_code = (dlc > 8U) ? 8U : dlc;
    if (tx.data_length_code > 0U && data != nullptr) {
        memcpy(tx.data, data, tx.data_length_code);
    }
    tx.ss           = 1; // Single-shot HV wake frame avoids endless retries on a sleeping bus
    const bool txOk = (twai_transmit(&tx, pdMS_TO_TICKS(20)) == ESP_OK);
    if (txOk) {
        txFrames_++;
        twai_status_info_t st{};
        for (uint16_t elapsedUs = 0U; elapsedUs < 12000U; elapsedUs += 200U) {
            if (twai_get_status_info(&st) == ESP_OK && st.msgs_to_tx == 0U) {
                break;
            }
            delayMicroseconds(200);
        }
        delayMicroseconds(2200); // Finish shifting 33.333 kbps HV wake frame before restoring NORMAL
    }

    // Restore TH8056 Normal Mode (MODE0=HIGH, MODE1=HIGH) and wait ~50 ms while draining incoming wake frames
    setTransceiverMode((bitrate_ >= kHighSpeedMinBps) ? TH8056_MODE_HIGH_SPEED : TH8056_MODE_NORMAL);
    const uint32_t settleStartMs = millis();
    lastWakePulseMs_ = settleStartMs;
    while ((millis() - settleStartMs) < 50UL) {
        poll(millis(), onRx, ctx);
        delay(2);
    }
    return txOk;
}

bool IBusDriver::sendWakePulse0x100(bool force) {
    if (!force && (isTxInhibited() || !allowHvWake_ || desiredListenOnly_)) {
        if (isTxInhibited()) inhibitedTx_++;
        exitTransceiverSleep();
        return false;
    }
    return sendSwcanHvWakeup(0x100U, nullptr, 0U, false, nullptr, nullptr);
}

void IBusDriver::wakeBusIfNeeded(uint32_t nowMs) {
    if (wakeState_ != WAKE_STATE_AWAKE) {
        exitTransceiverSleep();
    } else if (!mode0High_ || !mode1High_) {
        setTransceiverMode((bitrate_ >= kHighSpeedMinBps) ? TH8056_MODE_HIGH_SPEED : TH8056_MODE_NORMAL);
    }
    if (listenOnly_ || !allowHvWake_ || isTxInhibited()) {
        return;
    }
    if (!isHealthy(nowMs) && (lastWakePulseMs_ == 0U || icm_elapsed_ms(nowMs, lastWakePulseMs_) >= 1500UL)) {
        sendWakePulse0x100();
    }
}

bool IBusDriver::isHealthy(uint32_t nowMs) const {
    return twaiReady_ && !busOff_ && hasExternalRx_ && (icm_elapsed_ms(nowMs, lastExternalRxMs_) <= 2500UL);
}

bool IBusDriver::hasExternalActivityWithin(uint32_t nowMs, uint32_t windowMs) const {
    return twaiReady_ && !busOff_ && hasExternalRx_ && (icm_elapsed_ms(nowMs, lastExternalRxMs_) <= windowMs);
}

uint32_t IBusDriver::externalSilenceMs(uint32_t nowMs) const {
    return hasExternalRx_ ? icm_elapsed_ms(nowMs, lastExternalRxMs_) : nowMs;
}

void IBusDriver::fillBusDiag(IcmBusDiagPayload& out) const {
    out.twai_state    = static_cast<uint8_t>(twaiState_ | (listenOnly_ ? ICM_TWAI_DIAG_LISTEN_ONLY_BIT : 0U));
    out.th8056_mode   = static_cast<uint8_t>((mode0High_ ? 0x01U : 0x00U) | (mode1High_ ? 0x02U : 0x00U));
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
