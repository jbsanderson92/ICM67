#ifndef C6_IBUS_RTC_DS1339_H
#define C6_IBUS_RTC_DS1339_H

#include <Arduino.h>
#include <stdint.h>

#include "../user_config.h"
#include "../shared_protocol.h"

struct RtcDateTime {
    uint16_t year   = 2026;
    uint8_t  month  = 12;
    uint8_t  day    = 7;
    uint8_t  dow    = 1;
    uint8_t  hour   = 0;
    uint8_t  minute = 0;
    uint8_t  second = 0;
};

class RtcDs1339 {
public:
    void begin();
    bool readTime(RtcDateTime& out);
    bool setTime(uint16_t year, uint8_t month, uint8_t day,
                 uint8_t hour, uint8_t minute, uint8_t second);

    // 1 Hz poll: refreshes cached time & OSF status without ever transmitting 0x520
    bool poll1Hz(uint32_t nowMs);
    // Forced immediate DS1339 re-read (boot sync / S3 on-demand RTC request), bypasses the 1 Hz limiter
    bool refreshNow(uint32_t nowMs) {
        if (!hwConfigured_) ensureConfigured();
        lastPollMs_ = 0;
        return poll1Hz(nowMs);
    }

    // Called when I-Bus wakes after killswitch/sleep or 0x060 enters key-in/ign-on
    void notifyBusWake(uint32_t nowMs, bool keyOrIgnActive);

    // Closed-loop BCM 0x520 observer: verifies date & time match DS1339
    void observeBcm0x520(const uint8_t* data, uint8_t dlc, uint32_t nowMs);
    bool pollPending0x670(uint8_t outFrame[8], uint32_t nowMs, bool busAwake, bool commMuted28);
    void requestBcmSync0x670(bool immediate = false);
    void cancelPending0x670();
    bool readTrickleReg(uint8_t& outVal);

    uint8_t status() const { return rtcStat_; } // 0=ERR, 1=OSF/NeedsSet, 2=OK
    bool isBcm520Valid() const { return bcm520Valid_; }
    bool isBcmVerifiedSynced() const { return bcmVerifiedSynced_; }
    const RtcDateTime& current() const { return now_; }
    void fillStatusPayload(IcmRtcStatusPayload& out) const;

    static void pack0x670(uint8_t out[8], const RtcDateTime& dt, bool invalid = false);

private:
    static uint8_t bcdToDec(uint8_t bcd);
    static uint8_t decToBcd(uint8_t dec);
    static int32_t secOfDay(uint8_t hr, uint8_t mi, uint8_t se);
    bool ensureConfigured();
    bool writeReg(uint8_t reg, uint8_t val);
    bool readRegs(uint8_t startReg, uint8_t* buf, uint8_t len);

    RtcDateTime now_{};
    uint8_t  rtcStat_               = 0;
    bool     hwConfigured_          = false;
    uint8_t  i2cFailStreak_         = 0;
    bool     bcm520Valid_           = false;
    bool     bcmVerifiedSynced_     = false;
    bool     pending0x670_          = false;
    bool     bootOrWakeSyncPending_ = false;
    bool     manualImmediate0x670_  = false;
    uint8_t  txAttempts_            = 0;
    uint32_t settleUntilMs_         = 0;
    uint32_t lastBcm520RxMs_        = 0;
    uint32_t lastPollMs_            = 0;
    uint32_t last0x670TxMs_         = 0;
};

#endif // C6_IBUS_RTC_DS1339_H
