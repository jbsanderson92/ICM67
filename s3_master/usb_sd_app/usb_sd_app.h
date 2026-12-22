#ifndef S3_MASTER_USB_SD_APP_H
#define S3_MASTER_USB_SD_APP_H

#include <Arduino.h>
#include <LovyanGFX.hpp>
#include <stdint.h>

#include "../ui_theme.h"
#include "../user_config.h"

enum UsbSdState : uint8_t {
    USB_SD_STATE_NOT_READY = 0,
    USB_SD_STATE_MOUNTED_TO_PC = 1,
    USB_SD_STATE_EJECTED_BY_PC = 2
};

enum UsbSdExitResult : uint8_t {
    USB_SD_EXIT_NEEDS_CONFIRM = 0,
    USB_SD_EXIT_DONE_OK       = 1,
    USB_SD_EXIT_DONE_NO_SD    = 2
};

struct UsbSdAppSnapshot {
    bool       supportedBuild;
    bool       active;
    UsbSdState state;
    uint32_t   sectorCount;
    uint16_t   sectorSize;
    uint64_t   capacityBytes;
    uint32_t   readSectors;
    uint32_t   writeSectors;
    uint32_t   ioErrors;
    bool       readActive;
    bool       writeActive;
    bool       ejectedByHost;
    bool       confirmExitArmed;
    bool       localSdOk;        // local FAT mounted (SD READY) at the last stats refresh
    uint64_t   localCardBytes;   // physical card size
    uint64_t   localTotalBytes;  // FAT volume size
    uint64_t   localUsedBytes;   // FAT used bytes (free = total - used)
    bool       rtcSynced;        // POSIX clock set from the DS1339 (valid SD file dates)
};

struct UsbSdUiDrawArgs {
    LGFX_Sprite*          sp;
    int16_t               stripY;
    int16_t               stripH;
    int16_t               bodyTopY;
    int16_t               bodyBotY;
    const UiThemePalette* pal;
    const lgfx::IFont*    font24;
    const lgfx::IFont*    font30;
};

bool            usbSdAppIsSupportedBuild();
bool            usbSdAppIsActive();
UsbSdState      usbSdAppEnter();
UsbSdExitResult usbSdAppRequestExit(uint32_t nowMs);
bool            usbSdAppForceExitAndRemount();
void            usbSdAppTick(uint32_t nowMs);
void            usbSdAppGetSnapshot(uint32_t nowMs, UsbSdAppSnapshot& out);
uint32_t        usbSdAppComputeUiHash(uint32_t nowMs, uint32_t themeSeq);
void            usbSdAppDrawScreen(const UsbSdUiDrawArgs& args, uint32_t nowMs);
bool            usbSdAppHitExitButton(int16_t x, int16_t y, int16_t bodyTopY, int16_t bodyBotY);
// Reads card capacity + FAT free space (SPI2-locked). Call while the local FAT is mounted
// (screen entry / after EJECT); never from the strip renderer.
void            usbSdAppRefreshLocalStats();

#endif // S3_MASTER_USB_SD_APP_H
