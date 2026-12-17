#ifndef S3_MASTER_SD_LOGGER_H
#define S3_MASTER_SD_LOGGER_H

#include <Arduino.h>
#include <stdint.h>

#include "../user_config.h"
#include "../shared_protocol.h"
#include "shared_state.h"
#include "psram_ring.h"

struct SdLoggerStats {
    bool          sdReady;
    bool          logEnabled;
    SdLoggingMode loggingMode;
    SdAlertCode   sdAlert;
    char          sdActivePath[48];
    uint32_t      loggedIBus;
    uint32_t      loggedPBus;
    uint32_t      ibusBytes;
    uint32_t      pbusBytes;
    uint32_t      sdDrops;
    uint32_t      dtcSaveSeq;
    bool          dtcLastSavedOk;
    char          dtcLastFile[48];
};

void initSdLogger();
void requestSdFlush();
void requestSdSleepClose();
void notifySdBusAwake();
bool isSdSleepClosed();
bool querySdCardInfo(bool& mounted, uint64_t& totalBytes, uint64_t& freeBytes);
bool sdEnsureMounted();   // cheap: re-probes only if not mounted; do NOT call while holding Spi2Guard
bool sdLoggerPauseAndUnmountForUsb();
bool sdLoggerRemountAndResumeFromUsb(uint64_t* outTotalBytes = nullptr, uint64_t* outFreeBytes = nullptr);
bool isSdHeldByUsbMsc();
void setSdSelfTestSink(bool active);
bool didSdSelfTestWriteFail();
void requestDtcCsvExport();
void toggleSdLogging();
void setSdLoggingMode(SdLoggingMode mode);
SdLoggingMode getSdLoggingMode();
bool isSdLoggingActive();
void updateSdRtcStamp(uint16_t year, uint8_t month, uint8_t day, int8_t hour, int8_t minute, int8_t second = 0);
void getSdLoggerStats(SdLoggerStats& out);
void taskSdLogger(void* param);

#endif // S3_MASTER_SD_LOGGER_H
