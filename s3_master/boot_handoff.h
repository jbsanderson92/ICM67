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

#define ICM_BOOT_HANDOFF_MAGIC 0x49434D47UL   // 'ICMG'

enum IcmBootTarget : uint8_t {
    ICM_BOOT_NORMAL        = 0,
    ICM_BOOT_FLASHER       = 1,
    ICM_BOOT_WIS           = 2,
    ICM_BOOT_GAME_CUBEBOY  = 3,
    ICM_BOOT_GAME_DOOM     = 4,
    ICM_BOOT_GAME_OPENLARA = 5,
    ICM_BOOT_TARGET_MAX    = 5
};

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
};

// ---- Early boot (very top of setup(), before ANY ICM67 subsystem) ------------------------
// Returns the standalone target to run (0 = normal ICM67). Only honoured after a software
// reset with a valid magic + checksum. targetMode is cleared and returningFromStandalone set
// BEFORE this returns, so any crash / WDT / power cut inside the standalone mode recovers
// cleanly into normal ICM67.
uint8_t icmHandoffConsumeStandaloneTarget();

// ---- Normal ICM67 boot ---------------------------------------------------------------------
// true when this boot is the soft return from a standalone mode; outputs the saved vehicle
// sleep/wake context and clears the flag.
bool icmHandoffConsumeReturn(bool& wasCarAwake, uint8_t& powerMode);

// WIS jump fields of the handoff that started this boot (valid inside standalone WIS).
const IcmBootHandoff& icmHandoffCurrent();

// Standalone modes: if the launching ICM67 had a valid DS1339 wall clock, applies it with
// settimeofday() (local wall time encoded as UTC epoch) and returns true. Falls back to an
// already-running system clock (preserved across soft resets) when that is plausible.
bool icmHandoffApplySavedTime();

// ---- Transitions ---------------------------------------------------------------------------
// From normal ICM67 (UI task): flush/close SD logging, save car context, reboot into target.
void icmLaunchStandalone(uint8_t target, const char* wisModel = nullptr,
                         const char* wisYear = nullptr, const char* wisDocId = nullptr);
// From any standalone mode: unmount SD, mark return, reboot into normal ICM67.
void icmExitStandaloneToIcm67();

#endif // S3_MASTER_BOOT_HANDOFF_H
