// =============================================================================
// boot_handoff.cpp - Unified sleep-safe soft-reboot handoff (RTC_NOINIT_ATTR)
// =============================================================================
#include "boot_handoff.h"

#include <SD.h>
#include <esp_attr.h>
#include <esp_system.h>
#include <string.h>
#include <sys/time.h>
#include <time.h>

#include "../shared_protocol.h"
#include "shared_state.h"
#include "sd_logger.h"

RTC_NOINIT_ATTR static IcmBootHandoff g_icmBootHandoff;
static IcmBootHandoff s_bootCopy{};   // copy taken at early boot (WIS jump fields)

namespace {

uint32_t handoffChecksum(const IcmBootHandoff& h) {
    const uint8_t* p = reinterpret_cast<const uint8_t*>(&h);
    uint32_t acc = 0xA5C3E1F0UL;
    for (size_t i = 0; i < sizeof(IcmBootHandoff); i++) {
        if (i >= offsetof(IcmBootHandoff, xorChecksum) &&
            i < offsetof(IcmBootHandoff, xorChecksum) + sizeof(uint32_t)) {
            continue;
        }
        acc = ((acc << 5) | (acc >> 27)) ^ p[i];
    }
    return acc;
}

bool handoffValid() {
    return g_icmBootHandoff.magic == ICM_BOOT_HANDOFF_MAGIC &&
           g_icmBootHandoff.xorChecksum == handoffChecksum(g_icmBootHandoff);
}

void handoffSeal() {
    g_icmBootHandoff.magic       = ICM_BOOT_HANDOFF_MAGIC;
    g_icmBootHandoff.xorChecksum = handoffChecksum(g_icmBootHandoff);
}

void copyField(char* dst, size_t cap, const char* src) {
    memset(dst, 0, cap);
    if (src) strncpy(dst, src, cap - 1U);
}

// Civil date -> days since 1970-01-01 (proleptic Gregorian, H. Hinnant).
int64_t daysFromCivil(int y, unsigned m, unsigned d) {
    y -= (m <= 2U) ? 1 : 0;
    const int era = (y >= 0 ? y : y - 399) / 400;
    const unsigned yoe = static_cast<unsigned>(y - era * 400);
    const unsigned doy = (153U * (m + (m > 2U ? static_cast<unsigned>(-3) : 9U)) + 2U) / 5U + d - 1U;
    const unsigned doe = yoe * 365U + yoe / 4U - yoe / 100U + doy;
    return static_cast<int64_t>(era) * 146097 + static_cast<int64_t>(doe) - 719468;
}

constexpr int64_t kMinPlausibleEpoch = 1704067200LL;   // 2024-01-01

// Live ICM67 clock: DS1339 date/time relayed by C6_2 (ICM_MSG_RTC_STATUS / telemetry).
bool snapshotEpoch(const VehicleStateSnapshot& st, int64_t& out) {
    if (st.rtcHour < 0 || st.rtcMin < 0 || st.rtcYear < 2020U || st.rtcYear > 2099U ||
        st.rtcMonth < 1U || st.rtcMonth > 12U || st.rtcDay < 1U || st.rtcDay > 31U) {
        return false;
    }
    const int sec = (st.rtcSec >= 0 && st.rtcSec < 60) ? st.rtcSec : 0;
    out = daysFromCivil(st.rtcYear, st.rtcMonth, st.rtcDay) * 86400LL +
          st.rtcHour * 3600LL + st.rtcMin * 60LL + sec;
    return true;
}

} // namespace

uint8_t icmHandoffConsumeStandaloneTarget() {
    const bool swReset = (esp_reset_reason() == ESP_RST_SW);
    if (!swReset || !handoffValid()) {
        // Cold boot / crash / power cut: never trust RTC noinit contents.
        memset(&g_icmBootHandoff, 0, sizeof(g_icmBootHandoff));
        handoffSeal();
        return ICM_BOOT_NORMAL;
    }
    s_bootCopy = g_icmBootHandoff;
    const uint8_t target = g_icmBootHandoff.targetMode;
    if (target == ICM_BOOT_NORMAL || target > ICM_BOOT_TARGET_MAX) {
        return ICM_BOOT_NORMAL;
    }
    // Clear the target BEFORE entering the standalone mode: any reset from here on lands in ICM67.
    g_icmBootHandoff.targetMode              = ICM_BOOT_NORMAL;
    g_icmBootHandoff.returningFromStandalone = 1U;
    handoffSeal();
    return target;
}

bool icmHandoffConsumeReturn(bool& wasCarAwake, uint8_t& powerMode) {
    wasCarAwake = false;
    powerMode   = ICM_PWR_SLEEP_OFF;
    if (esp_reset_reason() != ESP_RST_SW || !handoffValid() ||
        g_icmBootHandoff.returningFromStandalone == 0U) {
        return false;
    }
    wasCarAwake = (g_icmBootHandoff.savedWasCarAwake != 0U);
    powerMode   = g_icmBootHandoff.savedPowerMode;
    g_icmBootHandoff.returningFromStandalone = 0U;
    handoffSeal();
    return true;
}

const IcmBootHandoff& icmHandoffCurrent() {
    return s_bootCopy;
}

bool icmHandoffApplySavedTime() {
    if (s_bootCopy.magic == ICM_BOOT_HANDOFF_MAGIC && s_bootCopy.savedTimeValid == 1U &&
        s_bootCopy.savedEpochSec >= kMinPlausibleEpoch) {
        timeval tv{};
        tv.tv_sec  = static_cast<time_t>(s_bootCopy.savedEpochSec);
        tv.tv_usec = 0;
        settimeofday(&tv, nullptr);
        return true;
    }
    // System time survives esp_restart(): accept it when it already looks like a real date.
    return static_cast<int64_t>(time(nullptr)) >= kMinPlausibleEpoch;
}

void icmLaunchStandalone(uint8_t target, const char* wisModel, const char* wisYear, const char* wisDocId) {
    if (target == ICM_BOOT_NORMAL || target > ICM_BOOT_TARGET_MAX) return;

    // 1. Save the live vehicle sleep/wake context so the return boot never fakes a wake / sleep.
    VehicleStateSnapshot st{};
    readSnapshot(st);
    const bool carAwake = (st.powerMode != ICM_PWR_SLEEP_OFF) || (st.ign060Word != 0U);
    int64_t epoch = 0;
    bool timeValid = snapshotEpoch(st, epoch);
    if (!timeValid && static_cast<int64_t>(time(nullptr)) >= kMinPlausibleEpoch) {
        epoch = static_cast<int64_t>(time(nullptr));   // clock already set by a previous game session
        timeValid = true;
    }

    // 2. Flush + close SD logging cleanly (the SD logger task closes its CSV handles on LOG_OFF).
    setSdLoggingMode(LOG_OFF);
    requestSdFlush();
    for (uint8_t i = 0; i < 40U && getSdLoggingMode() != LOG_OFF; i++) {
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    vTaskDelay(pdMS_TO_TICKS(250));
    {
        Spi2Guard guard(true);
        SD.end();
    }

    // 3. Arm the handoff and reboot.
    memset(&g_icmBootHandoff, 0, sizeof(g_icmBootHandoff));
    g_icmBootHandoff.targetMode              = target;
    g_icmBootHandoff.returningFromStandalone = 0U;
    g_icmBootHandoff.savedWasCarAwake        = carAwake ? 1U : 0U;
    g_icmBootHandoff.savedPowerMode          = st.powerMode;
    copyField(g_icmBootHandoff.wisJumpModel, sizeof(g_icmBootHandoff.wisJumpModel), wisModel);
    copyField(g_icmBootHandoff.wisJumpYear, sizeof(g_icmBootHandoff.wisJumpYear), wisYear);
    copyField(g_icmBootHandoff.wisJumpDocId, sizeof(g_icmBootHandoff.wisJumpDocId), wisDocId);
    g_icmBootHandoff.savedEpochSec           = timeValid ? epoch : 0;
    g_icmBootHandoff.savedTimeValid          = timeValid ? 1U : 0U;
    handoffSeal();
    Serial.flush();
    delay(30);
    esp_restart();
}

void icmExitStandaloneToIcm67() {
    SD.end();
    if (!handoffValid()) {
        memset(&g_icmBootHandoff, 0, sizeof(g_icmBootHandoff));
        g_icmBootHandoff.savedWasCarAwake = s_bootCopy.savedWasCarAwake;
        g_icmBootHandoff.savedPowerMode   = s_bootCopy.savedPowerMode;
    }
    g_icmBootHandoff.targetMode              = ICM_BOOT_NORMAL;
    g_icmBootHandoff.returningFromStandalone = 1U;
    handoffSeal();
    Serial.flush();
    delay(30);
    esp_restart();
}
