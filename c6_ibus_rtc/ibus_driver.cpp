#include "ibus_driver.h"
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
} // namespace

bool IBusDriver::installTwaiDriver(bool listenOnly) {
    digitalWrite(PIN_C6_2_IBUS_TX, HIGH);
    pinMode(PIN_C6_2_IBUS_TX, OUTPUT);
    pinMode(PIN_C6_2_IBUS_RX, INPUT_PULLUP);

    twai_general_config_t g = TWAI_GENERAL_CONFIG_DEFAULT(
        static_cast<gpio_num_t>(PIN_C6_2_IBUS_TX),
        static_cast<gpio_num_t>(PIN_C6_2_IBUS_RX),
        listenOnly ? TWAI_MODE_LISTEN_ONLY : TWAI_MODE_NORMAL);
    g.rx_queue_len = 256;
    g.tx_queue_len = 32;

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
    router_           = router;
    listenOnly_       = listenOnly;
    allowHvWake_      = allowHvWake;
    rawStreamEnabled_ = false;
    rawStreamLeaseMs_ = 0;
    batch_.bus_id     = ICM_BUS_IBUS;
    batch_.count      = 0;
    twaiState_        = 0xFFU;
    twaiBusErr_       = 0U;
    lastWakePulseMs_  = 0U;
    for (uint8_t i = 0; i < 4U; i++) {
        lastRxIds_[i] = 0xFFFFU;
    }
    memset(ccShadowData_, 0, sizeof(ccShadowData_));
    memset(ccShadowDlc_, 0, sizeof(ccShadowDlc_));
    memset(ccShadowValid_, 0, sizeof(ccShadowValid_));

    pinMode(TH8056_MODE0_PIN, OUTPUT);
    pinMode(TH8056_MODE1_PIN, OUTPUT);
    setTransceiverMode(TH8056_MODE_NORMAL);

    const bool ok = installTwaiDriver(listenOnly_);
    if (ok && !listenOnly_ && allowHvWake_) {
        sendWakePulse0x100();
    }
    return ok;
}

void IBusDriver::setListenOnly(bool listenOnly) {
    if (twaiReady_ && listenOnly == listenOnly_) {
        return;
    }
    if (twaiReady_) {
        twai_stop();
        twai_driver_uninstall();
        twaiReady_ = false;
    }
    setTransceiverMode(TH8056_MODE_NORMAL);
    installTwaiDriver(listenOnly);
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
        learnedUudtId_ = 0U;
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
        dropCount_++;
    }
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

void IBusDriver::poll(uint32_t nowMs, RxFrameCallback onRx, void* ctx) {
    if (!twaiReady_) return;

    if (rawStreamEnabled_ && icm_elapsed_ms(nowMs, rawStreamLeaseMs_) > 3500UL) {
        rawStreamEnabled_ = false;
        flashSafeMode_    = false;
        batch_.count      = 0U;
    }

    twai_message_t msg{};
    while (twai_receive(&msg, 0) == ESP_OK) {
        if (!msg.extd) {
            rxFrames_++;
            lastRxMs_ = nowMs;
            const uint16_t id = static_cast<uint16_t>(msg.identifier & 0x7FFU);
            lastRxIds_[3] = lastRxIds_[2];
            lastRxIds_[2] = lastRxIds_[1];
            lastRxIds_[1] = lastRxIds_[0];
            lastRxIds_[0] = id;
            const uint8_t dlc = (msg.data_length_code > 8U) ? 8U : msg.data_length_code;
            if (flashSafeMode_ && isFlasherDiagRespId(id)) {
                forwardDiagFrame(id, msg.data, dlc, nowMs);   // dedicated low-latency flasher RX path
            } else {
                appendLogBatch(id, msg.data, dlc, false, nowMs);
            }
            if (onRx) {
                onRx(msg, nowMs, ctx);
            }
        }
    }

    const uint32_t batchWaitMs = flashSafeMode_ ? 8UL : 25UL;
    if (batch_.count > 0U && (nowMs - batchStartMs_) >= batchWaitMs) {
        flushLogBatch();
    }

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
            if (st.state == TWAI_STATE_BUS_OFF && prevState != TWAI_STATE_BUS_OFF) {
                twai_initiate_recovery();
            } else if (st.state == TWAI_STATE_STOPPED) {
                twai_start();
            }
        }
    }
}

bool IBusDriver::transmit(uint16_t canId, const uint8_t* data, uint8_t dlc, bool selfTx, bool logToStream, uint32_t timeoutMs) {
    if (!twaiReady_ || listenOnly_) return false;
    if (isTxInhibited()) {   // DEBUG: ON - PASSIVE -> strictly zero frames on I-Bus
        inhibitedTx_++;
        return false;
    }
    if (flashSafeMode_ && !selfTx) {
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
    digitalWrite(TH8056_MODE0_PIN, mode0High_ ? HIGH : LOW);
    digitalWrite(TH8056_MODE1_PIN, mode1High_ ? HIGH : LOW);
}

bool IBusDriver::sendWakePulse0x100(bool force) {
    if (isTxInhibited()) {   // Passive: never drive the 12 V HV wake level or the 0x100 frame
        inhibitedTx_++;
        setTransceiverMode(TH8056_MODE_NORMAL);
        return false;
    }
    if (!twaiReady_) {
        setTransceiverMode(TH8056_MODE_NORMAL);
        return false;
    }
    if (force && listenOnly_) {
        setListenOnly(false);
    }
    if (listenOnly_ || (!force && !allowHvWake_)) {
        setTransceiverMode(TH8056_MODE_NORMAL);
        return false;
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

    setTransceiverMode(TH8056_MODE_HV_WAKE);
    delayMicroseconds(200);

    twai_message_t tx{};
    tx.identifier       = 0x100U;
    tx.data_length_code = 0U;
    tx.ss               = 1; // Single-shot HV wake frame avoids endless retries on sleeping bus
    const bool txOk     = (twai_transmit(&tx, pdMS_TO_TICKS(15)) == ESP_OK);
    if (txOk) {
        txFrames_++;
        twai_status_info_t st{};
        for (uint16_t elapsedUs = 0U; elapsedUs < 10000U; elapsedUs += 200U) {
            if (twai_get_status_info(&st) == ESP_OK && st.msgs_to_tx == 0U) {
                break;
            }
            delayMicroseconds(200);
        }
        delayMicroseconds(1800); // Finish shifting 33.333 kbps HV wake frame before returning to NORMAL
    }
    setTransceiverMode(TH8056_MODE_NORMAL);
    lastWakePulseMs_ = millis();
    return txOk;
}

void IBusDriver::wakeBusIfNeeded(uint32_t nowMs) {
    if (!mode0High_ || !mode1High_) {
        setTransceiverMode(TH8056_MODE_NORMAL);
    }
    if (listenOnly_ || !allowHvWake_ || isTxInhibited()) {
        return;
    }
    if (!isHealthy(nowMs) && (lastWakePulseMs_ == 0U || icm_elapsed_ms(nowMs, lastWakePulseMs_) >= 1500UL)) {
        sendWakePulse0x100();
    }
}

bool IBusDriver::isHealthy(uint32_t nowMs) const {
    return twaiReady_ && !busOff_ && rxFrames_ > 0U && (icm_elapsed_ms(nowMs, lastRxMs_) <= 2500UL);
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
