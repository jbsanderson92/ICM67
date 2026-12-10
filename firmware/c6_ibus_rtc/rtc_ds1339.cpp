#include "rtc_ds1339.h"
#include <Wire.h>
#include <stdlib.h>
#include <string.h>

namespace {
constexpr uint8_t DS1339_REG_SECONDS = 0x00;
constexpr uint8_t DS1339_REG_CONTROL = 0x0E;
constexpr uint8_t DS1339_REG_STATUS  = 0x0F;
constexpr uint8_t DS1339_REG_TRICKLE = 0x10;

uint8_t computeDs1339Dow(uint16_t y, uint8_t m, uint8_t d) {
    static const uint8_t t[12] = { 0, 3, 2, 5, 0, 3, 5, 1, 4, 6, 2, 4 };
    if (m < 1U || m > 12U) return 1U;
    uint16_t yy = y;
    if (m < 3U) yy--;
    const uint8_t dow0 = static_cast<uint8_t>((yy + (yy / 4U) - (yy / 100U) + (yy / 400U) + t[m - 1U] + d) % 7U);
    return static_cast<uint8_t>(dow0 + 1U); // 1=Sun .. 7=Sat
}
} // namespace

uint8_t RtcDs1339::bcdToDec(uint8_t bcd) {
    return static_cast<uint8_t>(((bcd >> 4) * 10U) + (bcd & 0x0FU));
}

uint8_t RtcDs1339::decToBcd(uint8_t dec) {
    return static_cast<uint8_t>(((dec / 10U) << 4) | (dec % 10U));
}

int32_t RtcDs1339::secOfDay(uint8_t hr, uint8_t mi, uint8_t se) {
    return (static_cast<int32_t>(hr) * 3600L) +
           (static_cast<int32_t>(mi) * 60L) +
            static_cast<int32_t>(se);
}

bool RtcDs1339::writeReg(uint8_t reg, uint8_t val) {
    Wire.beginTransmission(DS1339_I2C_ADDR);
    Wire.write(reg);
    Wire.write(val);
    return Wire.endTransmission() == 0;
}

bool RtcDs1339::readRegs(uint8_t startReg, uint8_t* buf, uint8_t len) {
    Wire.beginTransmission(DS1339_I2C_ADDR);
    Wire.write(startReg);
    if (Wire.endTransmission(false) != 0) return false;
    if (Wire.requestFrom(static_cast<uint8_t>(DS1339_I2C_ADDR), len) != len) return false;
    for (uint8_t i = 0; i < len; i++) {
        buf[i] = Wire.read();
    }
    return true;
}

bool RtcDs1339::ensureConfigured() {
    Wire.beginTransmission(DS1339_I2C_ADDR);
    if (Wire.endTransmission() != 0) {
        rtcStat_ = 0;
        return false;
    }

#if DS1339_FORCE_TRICKLE_OFF
    writeReg(DS1339_REG_TRICKLE, 0x00);
#endif
    uint8_t ctrl = 0;
    uint8_t stat = 0;
    if (!readRegs(DS1339_REG_CONTROL, &ctrl, 1) ||
        !readRegs(DS1339_REG_STATUS, &stat, 1)) {
        rtcStat_ = 0;
        return false;
    }
    if (ctrl & 0x80U) {
        // Ensure EOSC=0 so oscillator keeps running on CR2032 during killswitch OFF
        writeReg(DS1339_REG_CONTROL, static_cast<uint8_t>(ctrl & 0x7FU));
    }

    const bool osf = (stat & 0x80U) != 0U;
    if (!readTime(now_)) {
        rtcStat_ = 0;
        return false;
    }
    rtcStat_      = (!osf && now_.year >= 2024U) ? 2U : 1U;
    hwConfigured_ = true;
    i2cFailStreak_= 0U;
    return true;
}

void RtcDs1339::begin() {
#if !ENABLE_DS1339_RTC
    rtcStat_              = 0;
    hwConfigured_         = false;
    bcm520Valid_          = false;
    bcmVerifiedSynced_    = false;
    pending0x670_         = false;
    manualImmediate0x670_ = false;
    bootOrWakeSyncPending_= false;
    return;
#else
#if (PIN_C6_2_RTC_SQW >= 0)
    pinMode(PIN_C6_2_RTC_SQW, INPUT_PULLUP);
#endif
    Wire.begin(PIN_C6_2_RTC_SDA, PIN_C6_2_RTC_SCL);
    Wire.setClock(100000);
    Wire.setTimeOut(20);

    hwConfigured_          = false;
    i2cFailStreak_         = 0;
    bcm520Valid_           = false;
    bcmVerifiedSynced_     = false;
    pending0x670_          = false;
    manualImmediate0x670_  = false;
    txAttempts_            = 0;
    bootOrWakeSyncPending_ = true;
    settleUntilMs_         = millis() + BCM_RTC_SETTLE_MS;

    ensureConfigured();
#endif
}

bool RtcDs1339::readTime(RtcDateTime& out) {
    uint8_t b[7] = {};
    if (!readRegs(DS1339_REG_SECONDS, b, 7)) return false;

    out.second = bcdToDec(b[0] & 0x7FU);
    out.minute = bcdToDec(b[1] & 0x7FU);
    if (b[2] & 0x40U) {
        uint8_t hr = bcdToDec(b[2] & 0x1FU);
        const bool pm = (b[2] & 0x20U) != 0U;
        if (pm && hr < 12U) hr = static_cast<uint8_t>(hr + 12U);
        if (!pm && hr == 12U) hr = 0U;
        out.hour = hr;
    } else {
        out.hour = bcdToDec(b[2] & 0x3FU);
    }
    out.dow   = static_cast<uint8_t>(b[3] & 0x07U);
    out.day   = bcdToDec(b[4] & 0x3FU);
    out.month = bcdToDec(b[5] & 0x1FU);
    out.year  = static_cast<uint16_t>(2000U + bcdToDec(b[6]));
    return (out.hour <= 23U && out.minute <= 59U && out.second <= 59U &&
            out.month >= 1U && out.month <= 12U && out.day >= 1U && out.day <= 31U);
}

bool RtcDs1339::setTime(uint16_t year, uint8_t month, uint8_t day,
                        uint8_t hour, uint8_t minute, uint8_t second) {
    if (year < 2000U || year > 2099U || month < 1U || month > 12U ||
        day < 1U || day > 31U || hour > 23U || minute > 59U || second > 59U) {
        return false;
    }

    Wire.beginTransmission(DS1339_I2C_ADDR);
    Wire.write(DS1339_REG_SECONDS);
    Wire.write(decToBcd(second));
    Wire.write(decToBcd(minute));
    Wire.write(decToBcd(hour));
    Wire.write(computeDs1339Dow(year, month, day));
    Wire.write(decToBcd(day));
    Wire.write(decToBcd(month));
    Wire.write(decToBcd(static_cast<uint8_t>(year - 2000U)));
    if (Wire.endTransmission() != 0) {
        rtcStat_ = 0;
        return false;
    }

    writeReg(DS1339_REG_CONTROL, 0x04);
    writeReg(DS1339_REG_STATUS, 0x00);
#if DS1339_FORCE_TRICKLE_OFF
    writeReg(DS1339_REG_TRICKLE, 0x00);
#endif
    hwConfigured_ = true;
    i2cFailStreak_= 0;
    rtcStat_      = readTime(now_) ? 2U : 0U;
    return rtcStat_ == 2U;
}

bool RtcDs1339::poll1Hz(uint32_t nowMs) {
#if !ENABLE_DS1339_RTC
    (void)nowMs;
    return false;
#else
    if (lastPollMs_ != 0 && (nowMs - lastPollMs_) < 1000UL) {
        return false;
    }
    lastPollMs_ = nowMs;

    if (!hwConfigured_) {
        ensureConfigured();
        return true;
    }

    if (readTime(now_)) {
        i2cFailStreak_ = 0;
        uint8_t sReg = 0;
        if (readRegs(DS1339_REG_STATUS, &sReg, 1)) {
            const bool osf = (sReg & 0x80U) != 0U;
            rtcStat_ = (!osf && now_.year >= 2024U) ? 2U : 1U;
        } else {
            rtcStat_ = (now_.year >= 2024U) ? 2U : 1U;
        }
    } else {
        rtcStat_ = 0U;
        if (++i2cFailStreak_ >= 3U) {
            i2cFailStreak_ = 0U;
            hwConfigured_  = false;
            Wire.begin(PIN_C6_2_RTC_SDA, PIN_C6_2_RTC_SCL);
            Wire.setClock(100000);
            Wire.setTimeOut(20);
        }
    }
    return true;
#endif
}

void RtcDs1339::notifyBusWake(uint32_t nowMs, bool keyOrIgnActive) {
    txAttempts_ = 0U;
    if (!bcmVerifiedSynced_) {
        const uint32_t waitMs = keyOrIgnActive ? 2500UL : BCM_RTC_SETTLE_MS;
        const uint32_t target = nowMs + waitMs;
        if (settleUntilMs_ == 0U || static_cast<int32_t>(target - settleUntilMs_) > 0) {
            settleUntilMs_ = target;
        }
        bootOrWakeSyncPending_ = true;
    }
}

void RtcDs1339::observeBcm0x520(const uint8_t* data, uint8_t dlc, uint32_t nowMs) {
    if (!data || dlc < 6U) return;
    lastBcm520RxMs_ = nowMs;

    const bool     invalid = (data[5] & 0x80U) != 0U;
    const uint16_t yr      = static_cast<uint16_t>(2000U + data[0]);
    const uint8_t  mo      = static_cast<uint8_t>(data[1] & 0x0FU);
    const uint8_t  da      = static_cast<uint8_t>(data[2] & 0x1FU);
    const uint8_t  hr      = static_cast<uint8_t>(data[3] & 0x1FU);
    const uint8_t  mi      = static_cast<uint8_t>(data[4] & 0x3FU);
    const uint8_t  se      = static_cast<uint8_t>(data[5] & 0x3FU);

    if (rtcStat_ == 2U) {
        bool matches = !invalid &&
                       (yr == now_.year) &&
                       (mo == now_.month) &&
                       (da == now_.day);
        if (matches) {
            const int32_t diff = abs(secOfDay(hr, mi, se) - secOfDay(now_.hour, now_.minute, now_.second));
            matches = (diff <= 45L) || (diff >= 86355L);
        }

        if (matches) {
            bcm520Valid_          = true;
            bcmVerifiedSynced_    = true;
            pending0x670_         = false;
            manualImmediate0x670_ = false;
        } else {
            // BCM lost battery/killswitch (e.g. b5[7]=1 or 2000-01-01) or drifted -> schedule 0x670 after settle
            bcm520Valid_       = !invalid;
            bcmVerifiedSynced_ = false;
            pending0x670_      = true;
            if (settleUntilMs_ == 0U) {
                settleUntilMs_ = nowMs + BCM_RTC_SETTLE_MS;
            }
        }
        return;
    }

    bcm520Valid_ = !invalid;

    // If local DS1339 has OSF set (needs set) and BCM carries a valid post-2024 date, adopt BCM time
    if (rtcStat_ == 1U && !invalid && yr >= 2024U) {
        setTime(yr, mo, da, hr, mi, se);
    }
}

void RtcDs1339::requestBcmSync0x670(bool immediate) {
    if (rtcStat_ == 2U) {
        pending0x670_      = true;
        bcmVerifiedSynced_ = false;
        txAttempts_        = 0U;
        if (immediate) {
            manualImmediate0x670_ = true;
        }
    }
}

void RtcDs1339::cancelPending0x670() {
    if (bcmVerifiedSynced_) {
        pending0x670_ = false;
    }
    bootOrWakeSyncPending_ = false;
    manualImmediate0x670_  = false;
}

bool RtcDs1339::readTrickleReg(uint8_t& outVal) {
#if !ENABLE_DS1339_RTC
    outVal = 0x00U;
    return false;
#else
    outVal = 0xFFU;
    if (!readRegs(DS1339_REG_TRICKLE, &outVal, 1U)) {
        return false;
    }
#if DS1339_FORCE_TRICKLE_OFF
    if (outVal != 0x00U) {
        writeReg(DS1339_REG_TRICKLE, 0x00U);
    }
#endif
    return true;
#endif
}

bool RtcDs1339::pollPending0x670(uint8_t outFrame[8], uint32_t nowMs, bool busAwake, bool commMuted28) {
    // Strict 8-second I-Bus sleep compliance: never TX 0x670 when 0x060==00 00 (busAwake == false)
    if (!busAwake || commMuted28 || rtcStat_ != 2U) return false;
    if (!pending0x670_ && !bootOrWakeSyncPending_) return false;

    if (bcmVerifiedSynced_ && !manualImmediate0x670_) {
        bootOrWakeSyncPending_ = false;
        return false;
    }

    if (!manualImmediate0x670_ && txAttempts_ >= 6U) {
        return false;
    }

    if (!manualImmediate0x670_ && settleUntilMs_ != 0U &&
        static_cast<int32_t>(nowMs - settleUntilMs_) < 0) {
        return false;
    }

    const uint32_t retryGap = manualImmediate0x670_ ? 150UL : BCM_RTC_RETRY_MS;
    if (last0x670TxMs_ != 0U && (nowMs - last0x670TxMs_) < retryGap) {
        return false;
    }

    // Fresh I2C read right at TX time so BCM receives exact current seconds
    if (!readTime(now_)) {
        return false;
    }

    pack0x670(outFrame, now_, false);
    last0x670TxMs_         = nowMs;
    manualImmediate0x670_  = false;
    if (bootOrWakeSyncPending_ && !bcmVerifiedSynced_) {
        pending0x670_ = true;
    }
    bootOrWakeSyncPending_ = false;
    txAttempts_++;
    return true;
}

void RtcDs1339::pack0x670(uint8_t out[8], const RtcDateTime& dt, bool invalid) {
    out[0] = 0x20U; // cmd_mode = 1 (write clock/date) << 5
    out[1] = 0x00U;
    out[2] = static_cast<uint8_t>(dt.year >= 2000U ? (dt.year - 2000U) : dt.year);
    out[3] = static_cast<uint8_t>((dt.month & 0x0FU) << 4);
    out[4] = static_cast<uint8_t>((dt.day & 0x1FU) << 3);
    out[5] = static_cast<uint8_t>((dt.hour & 0x1FU) << 3);
    out[6] = static_cast<uint8_t>((dt.minute & 0x3FU) << 2);
    out[7] = static_cast<uint8_t>(((dt.second & 0x3FU) << 2) | (invalid ? 0x02U : 0x00U));
}

void RtcDs1339::fillStatusPayload(IcmRtcStatusPayload& out) const {
    out.year          = now_.year;
    out.month         = now_.month;
    out.day           = now_.day;
    out.dow           = now_.dow;
    out.hour          = now_.hour;
    out.minute        = now_.minute;
    out.second        = now_.second;
    out.rtc_stat      = rtcStat_;
    out.bcm_520_valid = bcm520Valid_ ? 1U : 0U;
}
