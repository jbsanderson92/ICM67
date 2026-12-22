// =============================================================================
// boot_handoff.h - Unified sleep-safe soft-reboot handoff (RTC_NOINIT_ATTR)
// -----------------------------------------------------------------------------
// ONE struct shared by every standalone mode (FLASHER, SAAB WIS, games). It
// survives esp_restart() (software reset) but is treated as garbage after any
// power-on / brown-out / watchdog reset, so a crash or key-off power cut always
// recovers into normal ICM67.
// =============================================================================
#ifndef S3_MASTER_BOOT_HANDOFF_H
#define S3_MASTER_BOOT_HANDOFF_H

#include <Arduino.h>
#include <stdint.h>
#include "build_profile.h"

#define ICM_BOOT_HANDOFF_MAGIC 0x49434D49UL   // 'ICMI' (v3: includes game ROM & cheat handoff)

enum IcmDoomCheatBits : uint8_t {
    ICM_DOOM_CHT_GOD     = (1U << 0), // God Mode (IDDQD)
    ICM_DOOM_CHT_IDKFA   = (1U << 1), // All Weapons & Keys (IDKFA)
    ICM_DOOM_CHT_IDFA    = (1U << 2), // Weapons & Ammo (IDFA)
    ICM_DOOM_CHT_NOCLIP  = (1U << 3), // No-Clip Walk Through Walls (IDCLIP / IDSPISPOPD)
    ICM_DOOM_CHT_AUTOMAP = (1U << 4)  // Full Automap (IDDT)
};

enum IcmLaraCheatBits : uint8_t {
    ICM_LARA_CHT_GOD      = (1U << 0), // God Mode / Invincible
    ICM_LARA_CHT_WEAPONS  = (1U << 1), // All Weapons & Infinite Ammo
    ICM_LARA_CHT_SKIP_LVL = (1U << 2)  // Level Skip Unlock
};

enum IcmBootTarget : uint8_t {
    ICM_BOOT_NORMAL        = 0,
    ICM_BOOT_FLASHER       = 1,
    ICM_BOOT_WIS           = 2,
    ICM_BOOT_GAME_CUBEBOY  = 3,
    ICM_BOOT_GAME_DOOM     = 4,
    ICM_BOOT_GAME_OPENLARA = 5,
    ICM_BOOT_SAAB_DIAG     = 6,   // standalone SAAB DIAGNOSTICS shell
    ICM_BOOT_LED_ENABLE           = 7,   // Standalone LED Enable (openUEC 0x24F / openREC 0x249)
    ICM_BOOT_TCM_MOD       = 8,   // standalone TCM ADJUSTMENTS (AW55-50SN / SH7055 cal editor & flasher)
    ICM_BOOT_MARRIAGE      = 9,   // standalone MARRIAGE & DIVORCE shell
    ICM_BOOT_KEYS          = 10,  // standalone KEYS & REMOTES shell
    ICM_BOOT_TARGET_MAX    = 10
};
#define BOOT_MODE_SAAB_DIAG ICM_BOOT_SAAB_DIAG

struct IcmBootHandoff {
    uint32_t magic;
    uint32_t xorChecksum;
    uint8_t  targetMode;               // enum IcmBootTarget
    uint8_t  returningFromStandalone;
    uint8_t  savedWasCarAwake;
    uint8_t  savedPowerMode;
    char     wisJumpModel[8];
    char     wisJumpYear[8];
    char     wisJumpDocId[24];
    int64_t  savedEpochSec;            // live ICM67 wall clock (DS1339 via C6_2) at launch
    uint8_t  savedTimeValid;           // 1 = savedEpochSec valid (local wall time, TZ = UTC)
    uint8_t  transitionStyle;          // IcmTransitionStyle used for the silent launch / exit
    uint8_t  lastPwmDuty;              // target LEDC backlight level to gamma-ramp to after reboot
    uint8_t  visualValid;              // 1 = transitionStyle / lastPwmDuty / accentRgb populated
    uint32_t accentRgb;                // active theme primary RGB24 preserved across soft reboots
    uint16_t returnMenuScreen;         // icm2_ui ScreenId active when standalone app was launched
    int16_t  returnMenuScroll;         // active menu scroll offset (px) at launch
    int16_t  returnMenuSel;            // active menu selected row index at launch
    uint8_t  returnMenuValid;          // 1 = returnMenuScreen / Scroll / Sel populated
    char     gameRomName[64];          // Optional preselected CubeBoy ROM filename in /roms/
    uint8_t  doomCheatMask;            // enum IcmDoomCheatBits
    uint8_t  laraCheatMask;            // enum IcmLaraCheatBits
};

// ---- Early boot (very top of setup(), before ANY ICM67 subsystem) ------------------------
// Returns the standalone target to run (0 = normal ICM67). Only honoured after a software
// reset with a valid magic + checksum. targetMode is cleared and returningFromStandalone set
// BEFORE this returns, so any crash / WDT / power cut inside the standalone mode recovers
// cleanly into normal ICM67.
uint8_t icmHandoffConsumeStandaloneTarget();

// ---- Normal ICM67 boot ---------------------------------------------------------------------
// true when this boot is the soft return from a standalone mode; outputs the saved vehicle
// sleep/wake context (and optional return menu state) and clears the return flags.
bool icmHandoffConsumeReturn(bool& wasCarAwake, uint8_t& powerMode,
                             uint16_t* outMenuScreen = nullptr,
                             int16_t* outMenuScroll = nullptr,
                             int16_t* outMenuSel = nullptr,
                             bool* outMenuValid = nullptr);

// Stage the active icm2_ui screen, scroll offset, and selection before launching any standalone app.
void icmHandoffPrepareReturnMenu(uint16_t screen, int16_t scrollPx, int16_t selIdx);

// Stage preselected CubeBoy ROM filename and DOOM / OpenLara cheat bitmasks before launching a game.
void icmHandoffPrepareGameConfig(const char* romName, uint8_t doomCheats, uint8_t laraCheats);

// Preserve staged return-menu & visual handoff fields when entering Tech 2 NVS-flag boot mode.
void icmHandoffPreserveForTech2Boot();

// WIS jump fields of the handoff that started this boot (valid inside standalone WIS).
const IcmBootHandoff& icmHandoffCurrent();

// Standalone modes: if the launching ICM67 had a valid DS1339 wall clock, applies it with
// settimeofday() (local wall time encoded as UTC epoch) and returns true. Falls back to an
// already-running system clock (preserved across soft resets) when that is plausible.
bool icmHandoffApplySavedTime();

// ---- Transitions ---------------------------------------------------------------------------
// SILENT: no "ICM2" / "ICM67" / "Rebooting..." text is ever drawn. Every launch / exit plays the
// THEME transition (or a 150 ms gamma PWM fade when OFF), clears ST7796 GRAM to 0x0000 and drives
// the LEDC backlight to 0 BEFORE esp_restart().
// Optional: set the visual used by the next launch / exit (style, target PWM, theme accent).
void     icmHandoffPrepareVisual(uint8_t transitionStyle, uint8_t targetPwm, uint32_t accentRgb);
// Transition style, target PWM & theme accent recorded by the launch that started this boot (NVS fallback).
uint8_t  icmHandoffTransitionStyle();
uint8_t  icmHandoffTargetPwm(uint8_t fallback);
uint32_t icmHandoffAccentRgb(uint32_t fallback = 0x30FF60UL);
// Blackout only (Tech 2 NVS-flag reboot path): records the visual in the handoff, plays the
// transition, GRAM black, PWM 0. Caller performs its own restart.
void    icmSilentBlackoutForReboot();

// From normal ICM67 (UI task): flush/close SD logging, save car context, reboot into target.
void icmLaunchStandalone(uint8_t target, const char* wisModel = nullptr,
                         const char* wisYear = nullptr, const char* wisDocId = nullptr);
// Quiesce UART1, clear Flash-Safe/stream flags, send normal heartbeat + 0x00 delimiter before restart.
void icmPrepareUart1ForAppRestart();
// From any standalone mode: unmount SD, mark return, reboot into normal ICM67.
void icmExitStandaloneToIcm67();
// Update saved vehicle power/sleep context from live C6 0x060 telemetry right before soft-reboot return.
void icmHandoffUpdateLivePower(bool wasCarAwake, uint8_t powerMode);
void icmExitToIcm67WithPower(bool wasCarAwake, uint8_t powerMode);

// ---- POSIX system clock <- DS1339 (FatFS get_fattime() file dates) --------------------------
// Applies a C6_2 RTC packet (local wall time encoded as UTC epoch, TZ unset) with settimeofday()
// when rtcStat >= 1 and year >= 2025. Returns true when the packet was valid.
bool icmClockApplyRtc(uint16_t year, uint8_t month, uint8_t day,
                      uint8_t hour, uint8_t minute, uint8_t second, uint8_t rtcStat);
// true once a valid DS1339 timestamp has set the system clock during this boot
bool icmClockRtcSynced();
// Early boot: never let FatFS stamp 1970/garbage dates before the first RTC packet. Applies the
// soft-reboot handoff time when present, otherwise seeds the clock with the firmware build time.
void icmClockSeedEarlyBoot();

#endif // S3_MASTER_BOOT_HANDOFF_H
