#include "sid_hpd_driver.h"
#include <stdio.h>
#include <string.h>

namespace {
constexpr uint8_t  HPD_VIS_NORMAL       = 0x08U;
constexpr uint8_t  HPD_VIS_HIDE         = 0x01U;
constexpr uint8_t  HPD_ICON_X           = 72U;
constexpr uint32_t HPD_BOOT_SETTLE_MS   = 50UL;
constexpr uint32_t HPD_WAKE_SETTLE_MS   = 200UL;   // SID MCU boot after +5V wake re-asserted from sleep
constexpr uint32_t HPD_WAKE_OFF_MAX_MS  = 400UL;   // max wait for 0xC0 standby to drain before dropping 5V
constexpr uint32_t HPD_SLEEP_HOLDOFF_MS = 1500UL;
constexpr uint32_t HPD_ECHO_TIMEOUT_MS  = 25UL;
constexpr uint32_t HPD_REPLY_TIMEOUT_MS = 40UL;
constexpr uint32_t HPD_INTERBYTE_GAP_MS = 4UL;
constexpr uint32_t HPD_PACE_GAP_MS      = 3UL;
} // namespace

// Saab 9-3 SID-HPD checksum: LSB (sum & 0xFF) of all non-DLC bytes + DLC? Wait:
// Wire-verified SID OK reply [0x02, 0xFF, 0x00, 0x01] -> (0x02 + 0xFF + 0x00) & 0xFF = 0x01;
// Wire-verified AUX Play [0x11, 0x10, 0x00, ...] -> sum(bytes[0..len-1]) & 0xFF = 0xD0.
uint8_t SidHpdDriver::computeRawChecksum(const uint8_t* frameBytes, size_t nonCsumLen) {
    uint16_t sum = 0U;
    for (size_t i = 0; i < nonCsumLen; i++) {
        sum += frameBytes[i];
    }
    return static_cast<uint8_t>(sum & 0xFFU);
}

void SidHpdDriver::setWake5v(bool on) {
    wake5vOn_ = on;
#ifdef PIN_OPT_C6_1_HPD_WAKE
    digitalWrite(PIN_OPT_C6_1_HPD_WAKE, on ? HIGH : LOW);
#else
    (void)on;
#endif
}

void SidHpdDriver::forceStrictSleepNow() {
    fadeActive_       = false;
    wakeOffPending_   = false;
    displayOff_       = true;
    curGreenBrt_      = 0U;
    curAmberBrt_      = 0U;
    qHead_ = qTail_ = qCount_ = 0U;
    dirtyGreenTiles_  = 0ULL;
    dirtyOrangeTiles_ = 0U;
    pendingTileDraw_  = false;
    txState_          = HPD_TX_IDLE;
    setWake5v(false);
    pwrState_         = HPD_PWR_STRICT_SLEEP;
}

void SidHpdDriver::beginStandbyDrain(uint32_t nowMs) {
    fadeActive_       = false;
    qHead_ = qTail_ = qCount_ = 0U;
    dirtyGreenTiles_  = 0ULL;
    dirtyOrangeTiles_ = 0U;
    pendingTileDraw_  = false;
    curIconId_        = SID_ICON_NONE;
    curIconStyle_     = 0U;
    curDoorMask_      = 0U;
    setBacklightHw(0x00U, 0x00U);
    clearRegion(0x01U);
    clearRegion(0x02U);
    drawRegion(0x02U, 0x00U);
    standbyOff();
    pwrState_         = HPD_PWR_DRAIN_STANDBY;
    wakeOffPending_   = true;
    wakeOffDeadlineMs_= nowMs + HPD_WAKE_OFF_MAX_MS;
}

void SidHpdDriver::enterSidSleep(uint32_t nowMs, bool immediateCutoff) {
    if (pwrState_ == HPD_PWR_STRICT_SLEEP || pwrState_ == HPD_PWR_DRAIN_STANDBY) {
        return;
    }
    const bool emergency = immediateCutoff ||
                           (haveTelem_ && telem_.battery_mv > 0U && telem_.battery_mv < 9500U);
    if (pwrState_ == HPD_PWR_FADE_TO_SLEEP) {
        if (emergency || !fadeEnabled_) {
            beginStandbyDrain(nowMs);
        }
        return;
    }

    sleepHoldoffUntilMs_ = (nowMs + HPD_SLEEP_HOLDOFF_MS) | 1UL;
    displayOff_          = true; // Immediately gate all text/tile/keepalive/status packets
    qHead_ = qTail_ = qCount_ = 0U;
    dirtyGreenTiles_     = 0ULL;
    dirtyOrangeTiles_    = 0U;
    pendingTileDraw_     = false;

    // Immediately extinguish and hide the 64x64 orange attention square
    if (curIconId_ != SID_ICON_NONE || curDoorMask_ != 0U || curAmberBrt_ != 0U) {
        curIconId_    = SID_ICON_NONE;
        curIconStyle_ = 0U;
        curDoorMask_  = 0U;
        clearRegion(0x02U);
        drawRegion(0x02U, 0x00U);
        setBacklightHw(curGreenBrt_, 0x00U);
    }

    if (fadeEnabled_ && !emergency && curGreenBrt_ > 0U) {
        pwrState_        = HPD_PWR_FADE_TO_SLEEP;
        fadeStartGreen_  = curGreenBrt_;
        fadeStartAmber_  = 0U;
        targetGreenBrt_  = 0U;
        targetAmberBrt_  = 0U;
        fadeStep_        = 0U;
        fadeActive_      = true;
        lastFadeStepMs_  = nowMs;
    } else {
        beginStandbyDrain(nowMs);
    }
}

void SidHpdDriver::exitSidSleep(uint32_t nowMs, uint32_t settleMs) {
    pwrState_         = HPD_PWR_AWAKE;
    wakeOffPending_   = false;
    displayOff_       = false;
    needLayoutClear_  = true;
    curIconId_        = SID_ICON_NONE;
    curIconStyle_     = 0U;
    curDoorMask_      = 0U;
    qHead_ = qTail_ = qCount_ = 0U;   // drop any stale standby/backlight-off frames
    setWake5v(true);
    bootWakeMs_       = nowMs;
    bootSettleMs_     = settleMs;
    txState_          = HPD_TX_BOOT_SETTLE;
    enqueueBootHandshake();
}

void SidHpdDriver::begin(IcmRouter* router, HardwareSerial* serial) {
    router_ = router;
    serial_ = serial;

    // Keep VP230 Channel A TX recessive before UART1 init
    digitalWrite(PIN_C6_1_HPD_TX, HIGH);
    pinMode(PIN_C6_1_HPD_TX, OUTPUT);
    pinMode(PIN_C6_1_HPD_RX, INPUT_PULLUP);

#ifdef PIN_OPT_C6_1_HPD_WAKE
    pinMode(PIN_OPT_C6_1_HPD_WAKE, OUTPUT);
#endif
    setWake5v(true);

    if (serial_) {
        serial_->setRxBufferSize(512);
        serial_->setTxBufferSize(512);
        serial_->begin(SID_HPD_BAUD, SERIAL_8N1, PIN_C6_1_HPD_RX, PIN_C6_1_HPD_TX);
    }

    qHead_      = 0U;
    qTail_      = 0U;
    qCount_     = 0U;
    txFrames_   = 0U;
    rxFrames_   = 0U;
    pwrState_   = HPD_PWR_AWAKE;
    txState_    = HPD_TX_BOOT_SETTLE;
    bootWakeMs_ = millis();
    enqueueBootHandshake();
}

void SidHpdDriver::enqueueBootHandshake() {
    curIconId_    = SID_ICON_NONE;
    curIconStyle_ = 0U;
    curDoorMask_  = 0U;
    lastGreenBrt_ = 0xFFU;
    lastAmberBrt_ = 0xFFU;
    initLink();
    enqueueFrame(0x83U, nullptr, 0U);
    // Start illumination at 0x00 with Region 0x02 cleared & hidden (zero stuck orange square);
    // FADE engine smoothly ramps illumination up once clean text content is drawn.
    setBacklightHw(0x00U, 0x00U);
    clearRegion(0x01U);
    clearRegion(0x02U);
    drawRegion(0x02U, 0x00U);
    lastKeepaliveMs_ = millis();
    if (fadeEnabled_) {
        fadeStartGreen_ = 0U;
        fadeStartAmber_ = 0U;
        fadeStep_       = 0U;
        fadeActive_     = (targetGreenBrt_ > 0U || targetAmberBrt_ > 0U);
        lastFadeStepMs_ = lastKeepaliveMs_;
    } else {
        fadeActive_ = false;
        if (targetGreenBrt_ > 0U || targetAmberBrt_ > 0U) {
            setBacklightHw(targetGreenBrt_, targetAmberBrt_);
        }
    }
}

bool SidHpdDriver::enqueueFrame(uint8_t cmd, const uint8_t* data, size_t len, bool highPrio) {
    if (!serial_) return false;
    const uint8_t dlc = static_cast<uint8_t>(2U + len);
    const size_t totalLen = static_cast<size_t>(dlc) + 2U; // [DLC][CMD][0x00][data...][CSUM]
    if (totalLen > HPD_MAX_FRAME_BYTES) return false;

    if (qCount_ >= HPD_CMD_QUEUE_SLOTS) {
        // Drop oldest normal item if queue is full so real-time updates never stall
        if (!highPrio) return false;
        qHead_ = static_cast<uint8_t>((qHead_ + 1U) % HPD_CMD_QUEUE_SLOTS);
        qCount_--;
    }

    QueuedFrame& slot = txQ_[qTail_];
    slot.len         = static_cast<uint8_t>(totalLen);
    slot.cmd         = cmd;
    slot.retriesLeft = 2U;
    slot.bytes[0]    = dlc;
    slot.bytes[1]    = cmd;
    slot.bytes[2]    = 0x00U;
    if (len > 0U && data != nullptr) {
        memcpy(&slot.bytes[3], data, len);
    }
    slot.bytes[totalLen - 1U] = computeRawChecksum(slot.bytes, totalLen - 1U);

    qTail_ = static_cast<uint8_t>((qTail_ + 1U) % HPD_CMD_QUEUE_SLOTS);
    qCount_++;
    return true;
}

bool SidHpdDriver::enqueueRawBytes(const uint8_t* raw, size_t len) {
    if (!serial_ || !raw || len < 3U || len > HPD_MAX_FRAME_BYTES) return false;
    if (qCount_ >= HPD_CMD_QUEUE_SLOTS) return false;

    QueuedFrame& slot = txQ_[qTail_];
    slot.len         = static_cast<uint8_t>(len);
    slot.cmd         = raw[1];
    slot.retriesLeft = 1U;
    memcpy(slot.bytes, raw, len);

    qTail_ = static_cast<uint8_t>((qTail_ + 1U) % HPD_CMD_QUEUE_SLOTS);
    qCount_++;
    return true;
}

bool SidHpdDriver::initLink() {
    return enqueueFrame(0x81U, nullptr, 0U, true);
}

bool SidHpdDriver::setBacklightHw(uint8_t green, uint8_t amber) {
    if (green > SID_HPD_BRT_GREEN_MAX)  green = SID_HPD_BRT_GREEN_MAX;
    if (amber > SID_HPD_BRT_ORANGE_MAX) amber = SID_HPD_BRT_ORANGE_MAX;
    if (green == lastGreenBrt_ && amber == lastAmberBrt_) {
        curGreenBrt_ = green;
        curAmberBrt_ = amber;
        return true;
    }
    uint8_t d[2] = { green, amber };
    if (enqueueFrame(0x80U, d, 2U, true)) {
        lastGreenBrt_ = green;
        lastAmberBrt_ = amber;
        curGreenBrt_  = green;
        curAmberBrt_  = amber;
        return true;
    }
    return false;
}

bool SidHpdDriver::setBacklight(uint8_t green, uint8_t amber) {
    setTargetBacklight(green, amber, millis());
    return true;
}

void SidHpdDriver::setTargetBacklight(uint8_t green, uint8_t amber, uint32_t nowMs) {
    if (green > SID_HPD_BRT_GREEN_MAX)  green = SID_HPD_BRT_GREEN_MAX;
    if (amber > SID_HPD_BRT_ORANGE_MAX) amber = SID_HPD_BRT_ORANGE_MAX;

    if (pwrState_ != HPD_PWR_AWAKE) {
        targetGreenBrt_ = green;
        targetAmberBrt_ = amber;
        return;
    }

    // Immediate extinguish rule for the 64x64 orange square whenever an alert clears
    if (amber == 0U && curAmberBrt_ != 0U) {
        setBacklightHw(curGreenBrt_, 0U);
    }

    if (!fadeEnabled_) {
        fadeActive_     = false;
        targetGreenBrt_ = green;
        targetAmberBrt_ = amber;
        setBacklightHw(green, amber);
        return;
    }

    if (targetGreenBrt_ == green && targetAmberBrt_ == amber) {
        if (!fadeActive_ && (curGreenBrt_ != green || curAmberBrt_ != amber)) {
            fadeStartGreen_ = curGreenBrt_;
            fadeStartAmber_ = curAmberBrt_;
            fadeStep_       = 0U;
            fadeActive_     = true;
            lastFadeStepMs_ = nowMs;
        }
        return;
    }

    targetGreenBrt_ = green;
    targetAmberBrt_ = amber;
    const int dg = (green >= curGreenBrt_) ? (green - curGreenBrt_) : (curGreenBrt_ - green);
    const int da = (amber >= curAmberBrt_) ? (amber - curAmberBrt_) : (curAmberBrt_ - amber);
    if (dg <= 3 && da <= 3) {
        fadeActive_ = false;
        setBacklightHw(green, amber);
        return;
    }

    fadeStartGreen_ = curGreenBrt_;
    fadeStartAmber_ = curAmberBrt_;
    fadeStep_       = 0U;
    fadeActive_     = true;
    lastFadeStepMs_ = nowMs;
}

void SidHpdDriver::serviceBrightnessFade(uint32_t nowMs) {
    if (!fadeActive_ || txState_ == HPD_TX_BOOT_SETTLE) {
        return;
    }
    // On wake/boot fade-in, let the initial clear + text setup drain down to <= 3 frames first
    // so clean text is drawn before illumination ramps up from 0.
    if (pwrState_ == HPD_PWR_AWAKE && fadeStep_ == 0U && curGreenBrt_ == 0U && qCount_ > 3U) {
        return;
    }
    if (qCount_ >= (HPD_CMD_QUEUE_SLOTS / 2U)) {
        return;
    }
    if ((nowMs - lastFadeStepMs_) < HPD_FADE_STEP_MS) {
        return;
    }

    lastFadeStepMs_ = nowMs;
    fadeStep_++;
    uint8_t nextG = targetGreenBrt_;
    uint8_t nextA = targetAmberBrt_;
    if (fadeStep_ < HPD_FADE_STEPS) {
        const int32_t dg = static_cast<int32_t>(targetGreenBrt_) - static_cast<int32_t>(fadeStartGreen_);
        const int32_t da = static_cast<int32_t>(targetAmberBrt_) - static_cast<int32_t>(fadeStartAmber_);
        nextG = static_cast<uint8_t>(static_cast<int32_t>(fadeStartGreen_) +
                                     (dg * static_cast<int32_t>(fadeStep_)) / static_cast<int32_t>(HPD_FADE_STEPS));
        nextA = (targetAmberBrt_ == 0U)
                    ? 0U
                    : static_cast<uint8_t>(static_cast<int32_t>(fadeStartAmber_) +
                                           (da * static_cast<int32_t>(fadeStep_)) / static_cast<int32_t>(HPD_FADE_STEPS));
    } else {
        fadeActive_ = false;
    }

    setBacklightHw(nextG, nextA);

    if (pwrState_ == HPD_PWR_FADE_TO_SLEEP && !fadeActive_) {
        beginStandbyDrain(nowMs);
    }
}

bool SidHpdDriver::clearRegion(uint8_t regionId) {
    uint8_t d[3] = { regionId, 0x00U, 0x00U };
    return enqueueFrame(0x60U, d, 3U);
}

bool SidHpdDriver::drawRegion(uint8_t regionId, uint8_t drawFlag) {
    uint8_t d[3] = { regionId, 0x00U, drawFlag };
    return enqueueFrame(0x70U, d, 3U);
}

bool SidHpdDriver::makeText(uint8_t regionId, uint8_t sub0, uint8_t sub1,
                            uint16_t x, uint8_t y, uint8_t width, uint8_t font, uint8_t style, const char* txt) {
    (void)style;
    uint8_t d[64]{};
    size_t n = txt ? strlen(txt) : 0U;
    if (n > 48U) n = 48U;
    d[0]  = regionId;
    d[1]  = 0x00U;
    d[2]  = sub0;
    d[3]  = sub1;
    d[4]  = 0x00U;
    d[5]  = font;
    d[6]  = width;
    d[7]  = 0x00U;
    d[8]  = static_cast<uint8_t>(x & 0xFFU);
    d[9]  = static_cast<uint8_t>((x >> 8) & 0xFFU);
    d[10] = y;
    if (n > 0U) memcpy(&d[11], txt, n);
    return enqueueFrame(0x10U, d, 11U + n);
}

bool SidHpdDriver::setText(uint8_t regionId, uint8_t sub0, uint8_t sub1,
                           uint8_t visible, uint8_t style, const char* txt) {
    uint8_t d[64]{};
    size_t n = txt ? strlen(txt) : 0U;
    if (n > 52U) n = 52U;
    d[0] = regionId;
    d[1] = 0x00U;
    d[2] = sub0;
    d[3] = sub1;
    d[4] = visible;
    d[5] = style;
    if (n > 0U) memcpy(&d[6], txt, n);
    return enqueueFrame(0x11U, d, 6U + n);
}

bool SidHpdDriver::makeIcon(uint8_t regionId, uint8_t sub0, uint8_t sub1, uint8_t iconId, uint8_t style) {
    uint8_t d[8] = { regionId, 0x00U, sub0, sub1, iconId, style, HPD_ICON_X, 0x00U };
    return enqueueFrame(0x30U, d, 8U);
}

bool SidHpdDriver::writeRawTile(uint8_t regionId, uint8_t tileX, uint8_t tileY, const uint8_t bits64[64]) {
    uint8_t d[67];
    d[0] = regionId;
    d[1] = tileX;
    d[2] = tileY;
    memcpy(&d[3], bits64, 64U);
    return enqueueFrame(0x32U, d, sizeof(d));
}

bool SidHpdDriver::standbyOff() {
    displayOff_   = true;
    lastGreenBrt_ = 0xFFU;
    lastAmberBrt_ = 0xFFU;
    return enqueueFrame(0xC0U, nullptr, 0U, true);
}

void SidHpdDriver::finishTransaction(bool ok, uint32_t nowMs) {
    if (ok) {
        linkOk_         = true;
        lastErrCode_    = 0U;
        consecTimeouts_ = 0U;
    } else {
        if (curTx_.cmd == 0x10U && lastErrCode_ == 0x33U) {
            // Region already exists (0x33): trigger clean rebuild on next cycle rather than stalling
            needLayoutClear_ = true;
        } else if (curTx_.retriesLeft > 0U && qCount_ < HPD_CMD_QUEUE_SLOTS) {
            curTx_.retriesLeft--;
            txRetries_++;
            // Re-queue failed frame at tail without blocking
            txQ_[qTail_] = curTx_;
            qTail_ = static_cast<uint8_t>((qTail_ + 1U) % HPD_CMD_QUEUE_SLOTS);
            qCount_++;
        } else {
            consecTimeouts_++;
            if (consecTimeouts_ >= 3U) {
                linkOk_ = false;
            }
        }
    }
    stateStartMs_ = nowMs;
    txState_      = HPD_TX_PACE_GAP;
}

void SidHpdDriver::pumpTxStateMachine(uint32_t nowMs) {
    if (!serial_) return;

    switch (txState_) {
        case HPD_TX_BOOT_SETTLE:
            if ((nowMs - bootWakeMs_) >= bootSettleMs_) {
                txState_ = HPD_TX_IDLE;
            }
            break;

        case HPD_TX_IDLE:
            if (qCount_ == 0U) {
                // Drain stray noise on half-duplex bus while idle
                while (serial_->available() > 0) {
                    serial_->read();
                }
                break;
            }
            curTx_ = txQ_[qHead_];
            qHead_ = static_cast<uint8_t>((qHead_ + 1U) % HPD_CMD_QUEUE_SLOTS);
            qCount_--;

            while (serial_->available() > 0) {
                serial_->read();
            }
            serial_->write(curTx_.bytes, curTx_.len);
            txFrames_++;
            echoIdx_      = 0U;
            rxLen_        = 0U;
            stateStartMs_ = nowMs;
            lastRxByteMs_ = nowMs;
            txState_      = HPD_TX_WAIT_ECHO;
            break;

        case HPD_TX_WAIT_ECHO:
            while (serial_->available() > 0 && echoIdx_ < curTx_.len) {
                const uint8_t b = static_cast<uint8_t>(serial_->read());
                if (b == curTx_.bytes[echoIdx_]) {
                    echoIdx_++;
                } else {
                    if (rxLen_ < sizeof(rxBuf_)) {
                        rxBuf_[rxLen_++] = b;
                    }
                    lastRxByteMs_ = nowMs;
                    stateStartMs_ = nowMs;
                    txState_      = HPD_TX_WAIT_REPLY;
                    break;
                }
            }
            if (txState_ == HPD_TX_WAIT_ECHO) {
                if (echoIdx_ >= curTx_.len) {
                    stateStartMs_ = nowMs;
                    lastRxByteMs_ = nowMs;
                    txState_      = HPD_TX_WAIT_REPLY;
                } else if ((nowMs - stateStartMs_) >= HPD_ECHO_TIMEOUT_MS) {
                    stateStartMs_ = nowMs;
                    lastRxByteMs_ = nowMs;
                    txState_      = HPD_TX_WAIT_REPLY;
                }
            }
            break;

        case HPD_TX_WAIT_REPLY:
            while (serial_->available() > 0) {
                const uint8_t b = static_cast<uint8_t>(serial_->read());
                if (rxLen_ < sizeof(rxBuf_)) {
                    rxBuf_[rxLen_++] = b;
                }
                lastRxByteMs_ = nowMs;
            }
            {
                const bool haveCompleteFrame =
                    (rxLen_ >= 4U && rxBuf_[0] >= 2U && rxLen_ >= static_cast<size_t>(rxBuf_[0]) + 2U);
                const bool idleGapExpired =
                    (rxLen_ > 0U && (nowMs - lastRxByteMs_) >= HPD_INTERBYTE_GAP_MS);
                const bool totalTimeout =
                    ((nowMs - stateStartMs_) >= HPD_REPLY_TIMEOUT_MS);

                if (haveCompleteFrame || idleGapExpired || totalTimeout) {
                    bool ok = false;
                    if (rxLen_ >= 2U) {
                        const uint8_t cmdByte = (rxLen_ == 1U) ? rxBuf_[0] : rxBuf_[1];
                        lastReplyCmd_ = cmdByte;
                        if (cmdByte == 0xFFU || cmdByte == 0x1CU || cmdByte == 0x82U || cmdByte == 0x84U) {
                            if (haveCompleteFrame) {
                                const size_t payEnd = static_cast<size_t>(rxBuf_[0]) + 1U;
                                if (payEnd < sizeof(rxBuf_)) {
                                    const uint8_t expectedCsum = computeRawChecksum(rxBuf_, payEnd);
                                    ok = (rxBuf_[payEnd] == expectedCsum);
                                }
                            } else {
                                ok = true;
                            }
                            if (ok) {
                                rxFrames_++;
                            }
                        } else if (cmdByte == 0xFEU && rxLen_ >= 4U) {
                            lastErrCode_ = rxBuf_[3];
                            rxFrames_++;
                        }
                    } else if (rxLen_ == 1U && rxBuf_[0] == 0x1CU) {
                        lastReplyCmd_ = 0x1CU;
                        ok = true;
                        rxFrames_++;
                    }
                    finishTransaction(ok, nowMs);
                }
            }
            break;

        case HPD_TX_PACE_GAP:
            if ((nowMs - stateStartMs_) >= HPD_PACE_GAP_MS) {
                txState_ = HPD_TX_IDLE;
            }
            break;
    }
}

void SidHpdDriver::applyOrangeZone(uint8_t iconId, uint8_t iconStyle, uint8_t doorMask) {
    if (iconId == curIconId_ && iconStyle == curIconStyle_ && doorMask == curDoorMask_) {
        return;
    }
    curIconId_    = iconId;
    curIconStyle_ = iconStyle;
    curDoorMask_  = doorMask;

    clearRegion(0x02U);
    if (iconId == SID_ICON_NONE && doorMask == 0U) {
        drawRegion(0x02U, 0x00U);
        return;
    }

    const uint8_t hpdStyle = (iconStyle == 2U) ? 0x20U : 0x00U; // 0x20 = blinking
    if (doorMask != 0U && (iconId == SID_ICON_CAR || iconId == SID_ICON_BOOT || iconId == SID_ICON_NONE)) {
        uint8_t sub = 1U;
        makeIcon(0x02U, 0x00U, sub++, SID_ICON_CAR, 0x00U);
        if (doorMask & 0x01U) makeIcon(0x02U, 0x00U, sub++, SID_ICON_DOOR_FL, 0x00U);
        if (doorMask & 0x02U) makeIcon(0x02U, 0x00U, sub++, SID_ICON_DOOR_FR, 0x00U);
        if (doorMask & 0x04U) makeIcon(0x02U, 0x00U, sub++, SID_ICON_DOOR_RL, 0x00U);
        if (doorMask & 0x08U) makeIcon(0x02U, 0x00U, sub++, SID_ICON_DOOR_RR, 0x00U);
        if (doorMask & 0x10U) makeIcon(0x02U, 0x00U, sub++, SID_ICON_BOOT,    0x00U);
    } else {
        makeIcon(0x02U, 0x00U, 0x01U, iconId, hpdStyle);
    }
    drawRegion(0x02U, 0x01U);
}

void SidHpdDriver::handleSidCtrl(const IcmSidCtrlPayload& ctrl, uint32_t nowMs) {
    if (!s3RendererActive_ && fallbackBuilt_) {
        needLayoutClear_ = true;
        fallbackBuilt_   = false;
    }
    s3RendererActive_ = true;
    lastSidCtrlRxMs_  = nowMs;
    rawTileMode_      = ((ctrl.mode_flags & ICM_SID_CTRL_RAW_TILE_MODE) != 0U) || (SID_HPD_USE_RAW_TILES != 0);
    orangeRawMode_    = false; // Region 0x02 orange attention square is strictly reserved for real orange alerts
    toolHoldActive_   = ((ctrl.mode_flags & ICM_SID_CTRL_TOOL_HOLD) != 0U);
    fadeEnabled_      = ((ctrl.icon_style & ICM_SID_STYLE_TRANS_FADE) != 0U);
    const uint8_t cleanStyle = static_cast<uint8_t>(ctrl.icon_style & ICM_SID_STYLE_MASK);

    // Single wake/sleep authority when S3 is alive: never OR powerSleeping_ against S3 tool overrides / 15s no-key wake
    const bool wantSleep = ((ctrl.mode_flags & ICM_SID_CTRL_SLEEP_OFF) != 0U);
    if (wantSleep) {
        enterSidSleep(nowMs, false);
        return;
    }

    if ((pwrState_ == HPD_PWR_FADE_TO_SLEEP) && wake5vOn_ && !wakeOffPending_ &&
        ((ctrl.mode_flags & ICM_SID_CTRL_FORCE_REINIT) == 0U)) {
        // Mid-transition FADE_OUT cancel: +5V rail and SID objects are still live;
        // abort fade-out immediately and snap illumination right back to active brightness.
        pwrState_            = HPD_PWR_AWAKE;
        displayOff_          = false;
        fadeActive_          = false;
        sleepHoldoffUntilMs_ = 0U;
        const bool hasAlertOnCancel = (ctrl.icon_id != SID_ICON_NONE) || (ctrl.door_mask != 0U);
        targetGreenBrt_      = ctrl.green_brt;
        targetAmberBrt_      = hasAlertOnCancel ? ctrl.orange_brt : 0x00U;
        setBacklightHw(targetGreenBrt_, targetAmberBrt_);
    } else if (pwrState_ != HPD_PWR_AWAKE || displayOff_ || (ctrl.mode_flags & ICM_SID_CTRL_FORCE_REINIT) != 0U) {
        // S3 is the single authority: re-assert +5V, wait the HPD settle, then rebuild the layout
        const bool wasOff = (pwrState_ != HPD_PWR_AWAKE) || displayOff_ || !wake5vOn_ || wakeOffPending_;
        const bool hasAlertOnWake = (ctrl.icon_id != SID_ICON_NONE) || (ctrl.door_mask != 0U);
        targetGreenBrt_ = ctrl.green_brt;
        targetAmberBrt_ = hasAlertOnWake ? ctrl.orange_brt : 0x00U;
        exitSidSleep(nowMs, wasOff ? HPD_WAKE_SETTLE_MS : HPD_BOOT_SETTLE_MS);
    }

    const bool hasOrangeAlert = (ctrl.icon_id != SID_ICON_NONE) || (ctrl.door_mask != 0U);
    const uint8_t safeAmberBrt = hasOrangeAlert ? ctrl.orange_brt : 0x00U;
    setTargetBacklight(ctrl.green_brt, safeAmberBrt, nowMs);

    if (!rawTileMode_) {
        if (hasOrangeAlert) {
            dirtyOrangeTiles_ = 0U;
            applyOrangeZone(ctrl.icon_id, cleanStyle, ctrl.door_mask);
        } else {
            dirtyOrangeTiles_ = 0U;
            applyOrangeZone(SID_ICON_NONE, 0U, 0U);
        }
    } else if (!hasOrangeAlert) {
        dirtyOrangeTiles_ = 0U;
        applyOrangeZone(SID_ICON_NONE, 0U, 0U);
    }
}

void SidHpdDriver::handleSidCell(const IcmSidCellPayload& cell) {
    if (pwrState_ != HPD_PWR_AWAKE || displayOff_) {
        return;
    }
    if (!s3RendererActive_ && fallbackBuilt_) {
        needLayoutClear_ = true;
        fallbackBuilt_   = false;
    }
    s3RendererActive_ = true;
    if (cell.slot_idx >= MAX_CELLS) return;

    if (cell.layout_id != curLayoutId_ || needLayoutClear_) {
        curLayoutId_ = cell.layout_id;
        memset(cells_, 0, sizeof(cells_));
        if (rawTileMode_ || clearRegion(0x01U)) {
            needLayoutClear_ = false;
        } else {
            needLayoutClear_ = true;
        }
    }

    ShadowCell& s = cells_[cell.slot_idx];
    const uint8_t sub1 = static_cast<uint8_t>(0xD0U + cell.slot_idx);
    const bool geometryChanged = !s.created || s.x != cell.x_pos || s.y != cell.y_pos ||
                                 s.width != cell.width || s.font != cell.font;

    s.x       = cell.x_pos;
    s.y       = cell.y_pos;
    s.width   = cell.width;
    s.font    = cell.font;
    s.style   = cell.style;
    s.visible = cell.visible;
    strncpy(s.text, cell.text, sizeof(s.text) - 1U);
    s.text[sizeof(s.text) - 1U] = '\0';

    if (!rawTileMode_ && !displayOff_) {
        if (geometryChanged) {
            if (makeText(0x01U, 0x02U, sub1, cell.x_pos, cell.y_pos, cell.width, cell.font, cell.style, cell.text)) {
                s.created = true;
            }
        }
        setText(0x01U, 0x02U, sub1, cell.visible, cell.style, cell.text);
        if (cell.commit_draw != 0U) {
            drawRegion(0x01U, 0x01U);
        }
    }
}

void SidHpdDriver::handleSidFbDirty(const IcmSidFbDirtyPayload& fb) {
    if (pwrState_ != HPD_PWR_AWAKE || displayOff_) {
        return;
    }
    s3RendererActive_ = true;
    const uint8_t cnt = (fb.tile_count > ICM_SID_TILE_BATCH_MAX) ? ICM_SID_TILE_BATCH_MAX : fb.tile_count;
    for (uint8_t k = 0; k < cnt; k++) {
        const IcmSidTile64& t = fb.tiles[k];
        if (t.panel == 0x02U && t.tile_idx < ORANGE_TILES) {
            if (!rawTileMode_ || (curIconId_ == SID_ICON_NONE && curDoorMask_ == 0U)) {
                continue; // Never draw idle content into Region 0x02 orange square
            }
            const size_t off = static_cast<size_t>(t.tile_idx) * 8U * SID_PANEL_ORANGE_STRIDE;
            memcpy(&orangeFb_[off], t.bits, 64U);
            haveOrangeFbData_  = true;
            dirtyOrangeTiles_ |= static_cast<uint8_t>(1U << t.tile_idx);
            pendingTileDraw_   = true;
        } else if (t.panel == 0x01U && t.tile_idx < GREEN_TILES) {
            const uint8_t ty = static_cast<uint8_t>(t.tile_idx / 6U);
            const uint8_t tx = static_cast<uint8_t>(t.tile_idx % 6U);
            for (uint8_t r = 0; r < 8U; r++) {
                const size_t off = (static_cast<size_t>(ty * 8U + r) * SID_PANEL_GREEN_STRIDE) + (static_cast<size_t>(tx) * 8U);
                memcpy(&greenFb_[off], &t.bits[r * 8U], 8U);
            }
            dirtyGreenTiles_ |= (1ULL << t.tile_idx);
            pendingTileDraw_  = true;
        }
    }
}

void SidHpdDriver::flushNextDirtyTile() {
    if (pwrState_ != HPD_PWR_AWAKE || displayOff_ || qCount_ >= (HPD_CMD_QUEUE_SLOTS - 2U)) return;

    const bool allowOrangeTiles = rawTileMode_ && (curIconId_ != SID_ICON_NONE || curDoorMask_ != 0U);
    if (allowOrangeTiles && dirtyOrangeTiles_ != 0U) {
        for (uint8_t ty = 0; ty < ORANGE_TILES; ty++) {
            if ((dirtyOrangeTiles_ & (1U << ty)) == 0U) continue;
            const size_t off = static_cast<size_t>(ty) * 8U * SID_PANEL_ORANGE_STRIDE;
            if (writeRawTile(0x02U, 0U, ty, &orangeFb_[off])) {
                dirtyOrangeTiles_ &= static_cast<uint8_t>(~(1U << ty));
            }
            if (dirtyOrangeTiles_ == 0U) {
                drawRegion(0x02U, 0x01U);
            }
            return;
        }
    }

    if (rawTileMode_ && dirtyGreenTiles_ != 0ULL) {
        for (uint8_t tIdx = 0; tIdx < GREEN_TILES; tIdx++) {
            if ((dirtyGreenTiles_ & (1ULL << tIdx)) == 0ULL) continue;
            const uint8_t ty = static_cast<uint8_t>(tIdx / 6U);
            const uint8_t tx = static_cast<uint8_t>(tIdx % 6U);
            uint8_t tileBits[64];
            for (uint8_t r = 0; r < 8U; r++) {
                const size_t off = (static_cast<size_t>(ty * 8U + r) * SID_PANEL_GREEN_STRIDE) + (static_cast<size_t>(tx) * 8U);
                memcpy(&tileBits[r * 8U], &greenFb_[off], 8U);
            }
            if (writeRawTile(0x01U, tx, ty, tileBits)) {
                dirtyGreenTiles_ &= ~(1ULL << tIdx);
            }
            if (dirtyGreenTiles_ == 0ULL && pendingTileDraw_) {
                drawRegion(0x01U, 0x01U);
                pendingTileDraw_ = false;
            }
            return;
        }
    }
}

void SidHpdDriver::sendStatusToS3() {
    if (!router_ || coordinatedBusSleep_ || pwrState_ != HPD_PWR_AWAKE) return;
    IcmHpdStatusPayload st{};
    st.link_ok        = linkOk_ ? 1U : 0U;
    st.wake_5v_on     = wake5vOn_ ? 1U : 0U;
    st.active_mode    = 1U; // AUX
    st.last_reply_cmd = lastReplyCmd_;
    st.last_err_code  = lastErrCode_;
    st.tx_retries     = txRetries_;
    router_->send(ICM_NODE_S3_MASTER, ICM_MSG_HPD_STATUS, ICM_FLAG_NONE, &st, sizeof(st));
}

void SidHpdDriver::onUartPacket(const IcmPacketHeader& hdr, const uint8_t* payload) {
    switch (hdr.msg_type) {
        case ICM_MSG_POWER_STATE:
            if (hdr.payload_len == sizeof(IcmPowerStatePayload)) {
                IcmPowerStatePayload p{};
                memcpy(&p, payload, sizeof(p));
                const bool sleepNow = (p.power_mode == ICM_PWR_SLEEP_OFF) &&
                                      ((p.flags & ICM_PWR_FLG_SID_SLEEPING) != 0U);
                powerSleeping_ = sleepNow;
                // Yield setWake5v authority to S3 while S3 SID control heartbeat is active (<4 s);
                // only enforce fallback sleep here if S3 has gone offline.
                if (sleepNow && !displayOff_ && !s3CtrlAlive(millis())) {
                    s3RendererActive_ = false;
                    enterSidSleep(millis());
                }
            }
            break;

        case ICM_MSG_TELEM_FULL:
            if (hdr.payload_len == sizeof(IcmTelemFullPayload)) {
                memcpy(&telem_, payload, sizeof(telem_));
                haveTelem_ = true;
            }
            break;

        case ICM_MSG_SID_CTRL:
            if (hdr.payload_len == sizeof(IcmSidCtrlPayload)) {
                IcmSidCtrlPayload ctrl{};
                memcpy(&ctrl, payload, sizeof(ctrl));
                handleSidCtrl(ctrl, millis());
            }
            break;

        case ICM_MSG_SID_CELL:
            if (hdr.payload_len == sizeof(IcmSidCellPayload)) {
                IcmSidCellPayload cell{};
                memcpy(&cell, payload, sizeof(cell));
                handleSidCell(cell);
            }
            break;

        case ICM_MSG_SID_FB_DIRTY:
            if (hdr.payload_len >= 2U && hdr.payload_len <= sizeof(IcmSidFbDirtyPayload)) {
                IcmSidFbDirtyPayload fb{};
                memcpy(&fb, payload, hdr.payload_len);
                handleSidFbDirty(fb);
            }
            break;

        case ICM_MSG_HPD_RAW:
            if (hdr.payload_len == sizeof(IcmHpdRawPayload)) {
                IcmHpdRawPayload r{};
                memcpy(&r, payload, sizeof(r));
                if (r.dir == 0U && r.len >= 3U && r.len <= sizeof(r.raw)) {
                    s3OverrideActive_ = true;
                    enqueueRawBytes(r.raw, r.len);
                }
            }
            break;

        case ICM_MSG_HPD_TEXT:
            if (hdr.payload_len == sizeof(IcmHpdTextPayload)) {
                IcmHpdTextPayload t{};
                memcpy(&t, payload, sizeof(t));
                s3OverrideActive_ = true;
                makeText(t.region_id, t.sub_id_hi, t.sub_id_lo, t.x_pos, t.y_pos, t.width, t.font, t.style, t.text);
                setText(t.region_id, t.sub_id_hi, t.sub_id_lo, t.visible, t.style, t.text);
                drawRegion(t.region_id, 0x01U);
                sendStatusToS3();
            }
            break;

        case ICM_MSG_HPD_ICON_BRT:
            if (hdr.payload_len == sizeof(IcmHpdIconBrtPayload)) {
                IcmHpdIconBrtPayload b{};
                memcpy(&b, payload, sizeof(b));
                if (b.display_off != 0U) {
                    enterSidSleep(millis(), b.night_panel == 0xFFU);
                } else if (!sleepHoldoffActive(millis()) && !coordinatedBusSleep_) {
                    if (pwrState_ == HPD_PWR_FADE_TO_SLEEP && wake5vOn_ && !wakeOffPending_) {
                        pwrState_            = HPD_PWR_AWAKE;
                        displayOff_          = false;
                        fadeActive_          = false;
                        sleepHoldoffUntilMs_ = 0U;
                    } else if (pwrState_ != HPD_PWR_AWAKE || displayOff_) {
                        exitSidSleep(millis(), HPD_WAKE_SETTLE_MS);
                    }
                    displayOff_ = false;
                    setWake5v(true);
                    const uint8_t g = b.night_panel ? static_cast<uint8_t>(b.green_brt / 2U) : b.green_brt;
                    const bool hasAlert = (b.icon_id > 0U) && (b.icon_state > 0U);
                    setTargetBacklight(g, hasAlert ? b.amber_brt : 0x00U, millis());
                    if (hasAlert) {
                        applyOrangeZone(b.icon_id, (b.icon_state == 2U) ? 2U : 1U, 0U);
                    } else {
                        applyOrangeZone(SID_ICON_NONE, 0U, 0U);
                    }
                }
                sendStatusToS3();
            }
            break;

        default:
            break;
    }
}

void SidHpdDriver::renderFallbackTelem(uint32_t nowMs) {
    if (!haveTelem_ || s3CtrlAlive(nowMs) || coordinatedBusSleep_) return;

    const bool sleeping = (telem_.status_bits & ICM_TEL_SID_SLEEPING) != 0U;
    if (sleeping) {
        if (pwrState_ == HPD_PWR_AWAKE && !displayOff_) {
            enterSidSleep(nowMs, false);
        }
        return;
    }

    if (pwrState_ != HPD_PWR_AWAKE || displayOff_) {
        if (sleepHoldoffActive(nowMs)) return;   // 1.5 s holdoff after any sleep entry
        fallbackBuilt_ = false;
        exitSidSleep(nowMs, HPD_WAKE_SETTLE_MS);
    }

    const bool night = (telem_.status_bits & ICM_TEL_NIGHT_PANEL) != 0U;
    const uint8_t eff = night ? static_cast<uint8_t>(telem_.inst_brt / 2U) : telem_.inst_brt;
    const uint8_t greenBrt = static_cast<uint8_t>(map(constrain(eff, 15, 255), 15, 255, 0x18, SID_HPD_BRT_GREEN_MAX));
    const uint8_t doors    = telem_.door_mask;
    const uint8_t amberBrt = (doors != 0U) ? SID_HPD_BRT_ORANGE_MAX : 0x00U;
    setTargetBacklight(greenBrt, amberBrt, nowMs);

    if (doors != 0U) {
        applyOrangeZone(SID_ICON_CAR, 1U, doors);
    } else {
        applyOrangeZone(SID_ICON_NONE, 0U, 0U);
    }

    if (!fallbackBuilt_) {
        clearRegion(0x01U);
        makeText(0x01U, 0x02U, 0xD1U, 148U,  6U, 228U, SID_HPD_FONT_SMALL, 0x00U, "");
        makeText(0x01U, 0x02U, 0xD2U, 148U, 34U, 228U, SID_HPD_FONT_VALUE, 0x00U, "");
        drawRegion(0x01U, 0x01U);
        fallbackBuilt_ = true;
        prevLine1_[0]  = '\0';
        prevLine2_[0]  = '\0';
    }

    char clk[8];
    if (telem_.rtc_hour >= 0 && telem_.rtc_min >= 0) {
        snprintf(clk, sizeof(clk), "%02d:%02d", static_cast<int>(telem_.rtc_hour), static_cast<int>(telem_.rtc_min));
    } else {
        snprintf(clk, sizeof(clk), "--:--");
    }

    char line1[36];
    if (telem_.ambient_c > -60) {
        const int amb = UI_USE_FAHRENHEIT ? ((telem_.ambient_c * 9) / 5 + 32) : telem_.ambient_c;
        snprintf(line1, sizeof(line1), "OUT %3d%c  %s", amb, UI_USE_FAHRENHEIT ? 'F' : 'C', clk);
    } else {
        snprintf(line1, sizeof(line1), "SAAB 9-3  %s", clk);
    }

    char line2[36];
    if (telem_.rpm > 0U) {
        snprintf(line2, sizeof(line2), "RPM %4u  BST %3u%%", static_cast<unsigned>(telem_.rpm), static_cast<unsigned>(telem_.boost_pct));
    } else {
        snprintf(line2, sizeof(line2), "ICM2  P:%s I:%s",
                 telem_.pbus_ok ? "OK" : "--",
                 telem_.ibus_ok ? "OK" : "--");
    }

    bool dirty = false;
    if (strcmp(line1, prevLine1_) != 0) {
        setText(0x01U, 0x02U, 0xD1U, HPD_VIS_NORMAL, 0x00U, line1);
        strncpy(prevLine1_, line1, sizeof(prevLine1_) - 1U);
        prevLine1_[sizeof(prevLine1_) - 1U] = '\0';
        dirty = true;
    }
    if (strcmp(line2, prevLine2_) != 0) {
        setText(0x01U, 0x02U, 0xD2U, HPD_VIS_NORMAL, 0x00U, line2);
        strncpy(prevLine2_, line2, sizeof(prevLine2_) - 1U);
        prevLine2_[sizeof(prevLine2_) - 1U] = '\0';
        dirty = true;
    }
    if (dirty) {
        drawRegion(0x01U, 0x01U);
    }
}

void SidHpdDriver::tick(uint32_t nowMs) {
    if (pwrState_ == HPD_PWR_STRICT_SLEEP) {
        return; // Strictly silent: zero HPD frames and zero COBS status packets
    }

    if (pwrState_ == HPD_PWR_AWAKE && rawTileMode_ && txState_ == HPD_TX_IDLE && qCount_ == 0U) {
        flushNextDirtyTile();
    }

    serviceBrightnessFade(nowMs);
    pumpTxStateMachine(nowMs);

    // Drop +5V SID wake and lock into STRICT_SLEEP once final 0x80(0,0) + 0xC0 standby drained
    if (pwrState_ == HPD_PWR_DRAIN_STANDBY &&
        ((qCount_ == 0U && txState_ == HPD_TX_IDLE) || static_cast<int32_t>(nowMs - wakeOffDeadlineMs_) >= 0)) {
        forceStrictSleepNow();
        return;
    }

    // Gate ALL periodic timers (fallback telemetry, HPD keepalive, COBS status) the instant sleep entry begins
    if (coordinatedBusSleep_ || pwrState_ != HPD_PWR_AWAKE || displayOff_) {
        return;
    }

    if (!s3CtrlAlive(nowMs) && !s3OverrideActive_ && (nowMs - lastRenderMs_) >= 200UL) {
        if (s3RendererActive_) {
            s3RendererActive_ = false;
            fallbackBuilt_    = false;
        }
        lastRenderMs_ = nowMs;
        renderFallbackTelem(nowMs);
    }

    if ((nowMs - lastKeepaliveMs_) >= SID_HPD_KEEPALIVE_MS && qCount_ < 2U) {
        lastKeepaliveMs_ = nowMs;
        initLink();
    }

    if ((nowMs - lastStatusMs_) >= 2000UL) {
        lastStatusMs_ = nowMs;
        sendStatusToS3();
    }
}
