// =============================================================================
// s3_fw_update.h - SETTINGS > SYSTEM: "S3 USB UPDATE" + "UPDATE S3 FROM SD"
// -----------------------------------------------------------------------------
// Both entry points are called from the ICM2 UI task (after the unified confirm modal has been
// dismissed) and never return: they pause the bus/bridge tasks, close SD logging, draw a static
// full-screen ST7796 card and reboot.
// =============================================================================
#ifndef S3_MASTER_S3_FW_UPDATE_H
#define S3_MASTER_S3_FW_UPDATE_H

#include <Arduino.h>
#include "ui_theme.h"

#define S3_FW_SD_IMAGE_PATH "/FIRMWARE/s3_master.bin"

// Validates /FIRMWARE/s3_master.bin on SD: ESP image magic 0xE9, chip id ESP32-S3, segment count,
// size <= next OTA partition. On success sizeOut = file size and msg = short description
// (e.g. "s3_master.bin 2408 KB v1.0"). Caller must NOT hold Spi2Guard.
bool s3FwSdImageCheck(uint32_t& sizeOut, char* msg, size_t msgCap);

// Pause tasks -> flush/close SD -> static "USB FIRMWARE DOWNLOAD MODE" card -> TinyUSB detach (if
// active) -> RTC_CNTL_FORCE_DOWNLOAD_BOOT -> esp_restart(). Never returns.
void s3FwEnterUsbDownloadMode(const UiThemePalette& pal);

// Pause tasks -> flush SD logging -> Update.h OTA from /FIRMWARE/s3_master.bin with a progress bar
// -> reboot (new image on success, unchanged image on failure). Never returns.
void s3FwRunSdUpdate(const UiThemePalette& pal);

#endif // S3_MASTER_S3_FW_UPDATE_H
