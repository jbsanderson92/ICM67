// =============================================================================
// boot_handoff.cpp - Unified sleep-safe soft-reboot handoff (RTC_NOINIT_ATTR)
// =============================================================================
#include "boot_handoff.h"

#include <SD.h>
#include <driver/uart.h>
#include <esp_attr.h>
#include <esp_system.h>
#include <stdlib.h>
#include <string.h>
#include <sys/time.h>
#include <time.h>

#include "../shared_protocol.h"
#include "shared_state.h"
#include "sd_logger.h"
#include "display_hw.h"

RTC_NOINIT_ATTR static IcmBootHandoff g_icmBootHandoff;
static IcmBootHandoff s_bootCopy{};   // copy taken at early boot (WIS jump fields)

// Visual for the next silent launch / exit (set by the UI from THEME + live backlight)
static bool     s_visPrepared = false;
static uint8_t  s_visStyle    = ICM_TRANS_OFF;
static uint8_t  s_visPwm      = 200U;
static uint32_t s_visAccent   = 0x30FF60UL;

// Return menu branch staged before launching any standalone reboot app
static bool     s_retPrepared = false;
static uint16_t s_retScreen   = 0U;
static int16_t  s_retScroll   = 0;
static int16_t  s_retSel      = 0;

// Game ROM & cheat bitmasks staged before launching standalone games
static bool     s_gameCfgPrepared = false;
static char     s_gameRomName[64] = "";
static uint8_t  s_doomCheatMask   = 0U;
static uint8_t  s_laraCheatMask   = 0U;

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
constexpr int64_t kMinRtcEpoch       = 1735689600LL;   // 2025-01-01 (valid DS1339 sync floor)

volatile bool s_clockRtcSynced = false;   // DS1339 packet applied this boot
volatile bool s_clockTrusted   = false;   // RTC- or handoff-derived (never the build-date seed)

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

// ---- Silent visual handoff ---------------------------------------------------------------------
void icmHandoffPrepareVisual(uint8_t transitionStyle, uint8_t targetPwm, uint32_t accentRgb) {
    s_visPrepared = true;
    s_visStyle    = (transitionStyle < ICM_TRANS_COUNT) ? transitionStyle : static_cast<uint8_t>(ICM_TRANS_OFF);
    s_visPwm      = (targetPwm != 0U) ? targetPwm : 200U;
    s_visAccent   = (accentRgb != 0U) ? accentRgb : 0x30FF60UL;
    icmSaveTransitionAccentNvs(s_visAccent);
}

uint8_t icmHandoffTransitionStyle() {
    if (s_visPrepared) return s_visStyle;
    if (s_bootCopy.magic == ICM_BOOT_HANDOFF_MAGIC && s_bootCopy.visualValid == 1U &&
        s_bootCopy.transitionStyle < ICM_TRANS_COUNT) {
        return s_bootCopy.transitionStyle;
    }
    return icmLoadTransitionStyleNvs();
}

uint8_t icmHandoffTargetPwm(uint8_t fallback) {
    if (s_bootCopy.magic == ICM_BOOT_HANDOFF_MAGIC && s_bootCopy.visualValid == 1U &&
        s_bootCopy.lastPwmDuty != 0U) {
        return s_bootCopy.lastPwmDuty;
    }
    return fallback;
}

uint32_t icmHandoffAccentRgb(uint32_t fallback) {
    if (s_visPrepared && s_visAccent != 0U) return s_visAccent;
    if (s_bootCopy.magic == ICM_BOOT_HANDOFF_MAGIC && s_bootCopy.visualValid == 1U &&
        s_bootCopy.accentRgb != 0U) {
        return s_bootCopy.accentRgb;
    }
    const uint32_t nvsAcc = icmLoadTransitionAccentNvs();
    return (nvsAcc != 0U) ? nvsAcc : fallback;
}

void icmHandoffPrepareReturnMenu(uint16_t screen, int16_t scrollPx, int16_t selIdx) {
    s_retPrepared = true;
    s_retScreen   = screen;
    s_retScroll   = scrollPx;
    s_retSel      = selIdx;
    if (handoffValid()) {
        g_icmBootHandoff.returnMenuScreen = screen;
        g_icmBootHandoff.returnMenuScroll = scrollPx;
        g_icmBootHandoff.returnMenuSel    = selIdx;
        g_icmBootHandoff.returnMenuValid  = 1U;
        handoffSeal();
    }
}

void icmHandoffPrepareGameConfig(const char* romName, uint8_t doomCheats, uint8_t laraCheats) {
    s_gameCfgPrepared = true;
    copyField(s_gameRomName, sizeof(s_gameRomName), romName);
    s_doomCheatMask = doomCheats;
    s_laraCheatMask = laraCheats;
}

namespace {
void stampVisual(IcmBootHandoff& h) {
    h.transitionStyle = icmHandoffTransitionStyle();
    h.lastPwmDuty     = s_visPrepared ? s_visPwm : icmHandoffTargetPwm(200U);
    h.accentRgb       = icmHandoffAccentRgb(0x30FF60UL);
    h.visualValid     = 1U;
}

void stampReturnMenu(IcmBootHandoff& h) {
    if (s_retPrepared) {
        h.returnMenuScreen = s_retScreen;
        h.returnMenuScroll = s_retScroll;
        h.returnMenuSel    = s_retSel;
        h.returnMenuValid  = 1U;
    } else if (s_bootCopy.magic == ICM_BOOT_HANDOFF_MAGIC && s_bootCopy.returnMenuValid == 1U) {
        h.returnMenuScreen = s_bootCopy.returnMenuScreen;
        h.returnMenuScroll = s_bootCopy.returnMenuScroll;
        h.returnMenuSel    = s_bootCopy.returnMenuSel;
        h.returnMenuValid  = 1U;
    }
}

// Transition -> GRAM 0x0000 -> PWM 0 (BL pad latched LOW). Never draws any status text.
void silentBlackout() {
    g_displayHw.blackoutForReboot(icmHandoffTransitionStyle(), icmHandoffAccentRgb(0x30FF60UL));
}
} // namespace

void icmSilentBlackoutForReboot() {
    if (!handoffValid()) {
        memset(&g_icmBootHandoff, 0, sizeof(g_icmBootHandoff));
    }
    VehicleStateSnapshot st{};
    readSnapshot(st);
    const bool carAwake = (st.powerMode != ICM_PWR_SLEEP_OFF) || (st.ign060Word != 0U);
    g_icmBootHandoff.savedWasCarAwake = carAwake ? 1U : 0U;
    g_icmBootHandoff.savedPowerMode   = st.powerMode;
    stampVisual(g_icmBootHandoff);
    stampReturnMenu(g_icmBootHandoff);
    if (s_gameCfgPrepared) {
        copyField(g_icmBootHandoff.gameRomName, sizeof(g_icmBootHandoff.gameRomName), s_gameRomName);
        g_icmBootHandoff.doomCheatMask = s_doomCheatMask;
        g_icmBootHandoff.laraCheatMask = s_laraCheatMask;
    }
    handoffSeal();
    silentBlackout();
}

void icmHandoffPreserveForTech2Boot() {
    if (esp_reset_reason() == ESP_RST_SW && handoffValid()) {
        s_bootCopy = g_icmBootHandoff;
    } else {
        memset(&g_icmBootHandoff, 0, sizeof(g_icmBootHandoff));
    }
    g_icmBootHandoff.targetMode              = ICM_BOOT_NORMAL;
    g_icmBootHandoff.returningFromStandalone = 1U;
    stampReturnMenu(g_icmBootHandoff);
    handoffSeal();
}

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

bool icmHandoffConsumeReturn(bool& wasCarAwake, uint8_t& powerMode,
                             uint16_t* outMenuScreen,
                             int16_t* outMenuScroll,
                             int16_t* outMenuSel,
                             bool* outMenuValid) {
    wasCarAwake = false;
    powerMode   = ICM_PWR_SLEEP_OFF;
    if (outMenuScreen) *outMenuScreen = 0U;
    if (outMenuScroll) *outMenuScroll = 0;
    if (outMenuSel)    *outMenuSel    = 0;
    if (outMenuValid)  *outMenuValid  = false;
    if (esp_reset_reason() != ESP_RST_SW || !handoffValid() ||
        g_icmBootHandoff.returningFromStandalone == 0U) {
        return false;
    }
    wasCarAwake = (g_icmBootHandoff.savedWasCarAwake != 0U);
    powerMode   = g_icmBootHandoff.savedPowerMode;
    if (g_icmBootHandoff.returnMenuValid == 1U) {
        if (outMenuScreen) *outMenuScreen = g_icmBootHandoff.returnMenuScreen;
        if (outMenuScroll) *outMenuScroll = g_icmBootHandoff.returnMenuScroll;
        if (outMenuSel)    *outMenuSel    = g_icmBootHandoff.returnMenuSel;
        if (outMenuValid)  *outMenuValid  = true;
    }
    g_icmBootHandoff.returningFromStandalone = 0U;
    g_icmBootHandoff.returnMenuValid         = 0U;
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
        s_clockTrusted = true;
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
    if (!timeValid && s_clockTrusted && static_cast<int64_t>(time(nullptr)) >= kMinPlausibleEpoch) {
        epoch = static_cast<int64_t>(time(nullptr));   // clock already set by RTC / a previous session
        timeValid = true;
    }

    // 2. Silent launch transition FIRST (instant feedback): THEME effect -> GRAM black -> PWM 0.
    silentBlackout();

    // 3. Flush + close SD logging cleanly in darkness (the SD logger task closes CSVs on LOG_OFF).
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

    // 4. Arm the handoff and reboot.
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
    stampVisual(g_icmBootHandoff);
    stampReturnMenu(g_icmBootHandoff);
    if (s_gameCfgPrepared) {
        copyField(g_icmBootHandoff.gameRomName, sizeof(g_icmBootHandoff.gameRomName), s_gameRomName);
        g_icmBootHandoff.doomCheatMask = s_doomCheatMask;
        g_icmBootHandoff.laraCheatMask = s_laraCheatMask;
    }
    handoffSeal();
    icmPrepareUart1ForAppRestart();
    Serial.flush();
    delay(30);
    esp_restart();
}

void icmHandoffUpdateLivePower(bool wasCarAwake, uint8_t powerMode) {
    if (!handoffValid()) {
        memset(&g_icmBootHandoff, 0, sizeof(g_icmBootHandoff));
    }
    g_icmBootHandoff.savedWasCarAwake = wasCarAwake ? 1U : 0U;
    g_icmBootHandoff.savedPowerMode   = powerMode;
    s_bootCopy.savedWasCarAwake       = g_icmBootHandoff.savedWasCarAwake;
    s_bootCopy.savedPowerMode         = g_icmBootHandoff.savedPowerMode;
    stampReturnMenu(g_icmBootHandoff);
    handoffSeal();
}

void icmExitToIcm67WithPower(bool wasCarAwake, uint8_t powerMode) {
    icmHandoffUpdateLivePower(wasCarAwake, powerMode);
    icmExitStandaloneToIcm67();
}

void icmExitStandaloneToIcm67() {
    // Silent exit transition from the current frame (no "Returning to ICM67..." text).
    silentBlackout();
    SD.end();
    if (!handoffValid()) {
        memset(&g_icmBootHandoff, 0, sizeof(g_icmBootHandoff));
        g_icmBootHandoff.savedWasCarAwake = s_bootCopy.savedWasCarAwake;
        g_icmBootHandoff.savedPowerMode   = s_bootCopy.savedPowerMode;
    }
    g_icmBootHandoff.targetMode              = ICM_BOOT_NORMAL;
    g_icmBootHandoff.returningFromStandalone = 1U;
    stampVisual(g_icmBootHandoff);
    stampReturnMenu(g_icmBootHandoff);
    if (s_gameCfgPrepared) {
        copyField(g_icmBootHandoff.gameRomName, sizeof(g_icmBootHandoff.gameRomName), s_gameRomName);
        g_icmBootHandoff.doomCheatMask = s_doomCheatMask;
        g_icmBootHandoff.laraCheatMask = s_laraCheatMask;
    }
    handoffSeal();
    icmPrepareUart1ForAppRestart();
    Serial.flush();
    delay(30);
    esp_restart();
}

// ---- POSIX system clock <- DS1339 (C6_2 ICM_MSG_RTC_STATUS) ---------------------------------
bool icmClockApplyRtc(uint16_t year, uint8_t month, uint8_t day,
                      uint8_t hour, uint8_t minute, uint8_t second, uint8_t rtcStat) {
    if (rtcStat < 1U || year < 2025U || year > 2099U || month < 1U || month > 12U ||
        day < 1U || day > 31U || hour > 23U || minute > 59U || second > 59U) {
        return false;
    }
    const int64_t epoch = daysFromCivil(year, month, day) * 86400LL +
                          hour * 3600LL + minute * 60LL + second;
    if (epoch < kMinRtcEpoch) return false;
    const int64_t nowEpoch = static_cast<int64_t>(time(nullptr));
    const int64_t drift    = (nowEpoch > epoch) ? (nowEpoch - epoch) : (epoch - nowEpoch);
    // First valid packet always applies; afterwards only correct real drift (> 2 s) so the
    // 1 Hz stream never makes the clock step backwards inside a second.
    if (!s_clockRtcSynced || drift > 2) {
        timeval tv{};
        tv.tv_sec  = static_cast<time_t>(epoch);
        tv.tv_usec = 0;
        settimeofday(&tv, nullptr);
        if (!s_clockRtcSynced) {
            Serial.printf("[CLOCK] DS1339 sync -> %04u-%02u-%02u %02u:%02u:%02u (SD file dates valid)\n",
                          static_cast<unsigned>(year), static_cast<unsigned>(month), static_cast<unsigned>(day),
                          static_cast<unsigned>(hour), static_cast<unsigned>(minute), static_cast<unsigned>(second));
        }
    }
    s_clockRtcSynced = true;
    s_clockTrusted   = true;
    return true;
}

bool icmClockRtcSynced() {
    return s_clockRtcSynced;
}

void icmClockSeedEarlyBoot() {
    // 1. Soft reset: the running system clock survives esp_restart() and is the freshest source.
    if (static_cast<int64_t>(time(nullptr)) >= kMinPlausibleEpoch) {
        s_clockTrusted = true;
        return;
    }
    // 2. Standalone launch handoff (DS1339 time captured by the launching ICM67).
    if (s_bootCopy.magic == ICM_BOOT_HANDOFF_MAGIC && s_bootCopy.savedTimeValid == 1U &&
        s_bootCopy.savedEpochSec >= kMinPlausibleEpoch) {
        timeval tv{};
        tv.tv_sec  = static_cast<time_t>(s_bootCopy.savedEpochSec);
        tv.tv_usec = 0;
        settimeofday(&tv, nullptr);
        s_clockTrusted = true;
        return;
    }
    // 3. Cold boot before the first RTC packet: seed with the firmware build time so FatFS never
    //    stamps 1970 / out-of-range (pre-1980) dates. Replaced by the DS1339 packet within ~1 s.
    static const char kMon[] = "JanFebMarAprMayJunJulAugSepOctNovDec";
    const char* bd = __DATE__;   // "Mmm dd yyyy"
    const char* bt = __TIME__;   // "hh:mm:ss"
    unsigned mon = 1U;
    for (unsigned i = 0U; i < 12U; i++) {
        if (strncmp(bd, kMon + i * 3U, 3) == 0) { mon = i + 1U; break; }
    }
    const unsigned day  = static_cast<unsigned>(atoi(bd + 4));
    const int      year = atoi(bd + 7);
    const int64_t  epoch = daysFromCivil(year, mon, (day >= 1U && day <= 31U) ? day : 1U) * 86400LL +
                           atoi(bt) * 3600LL + atoi(bt + 3) * 60LL + atoi(bt + 6);
    if (epoch >= kMinPlausibleEpoch) {
        timeval tv{};
        tv.tv_sec  = static_cast<time_t>(epoch);
        tv.tv_usec = 0;
        settimeofday(&tv, nullptr);
    }
}
