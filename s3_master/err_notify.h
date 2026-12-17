#ifndef S3_MASTER_ERR_NOTIFY_H
#define S3_MASTER_ERR_NOTIFY_H

#include <Arduino.h>
#include <stddef.h>
#include <stdint.h>

enum ErrSource : uint8_t {
    ERR_SRC_UART_CRC = 0, // "UART CRC"
    ERR_SRC_C6_LINK  = 1, // "C6 LINK"
    ERR_SRC_SD_WRITE = 2, // "SD WRITE"
    ERR_SRC_T8_POLL  = 3, // "T8 POLL"
    ERR_SRC_CAN_BUS  = 4, // "CAN BUS"
    ERR_SRC_DEBUG    = 5, // "DEBUG"
    ERR_SRC_COUNT    = 6
};

struct ErrLogEntry {
    uint32_t  tsMs;
    ErrSource src;
    uint8_t   severity; // 0=amber, 1=red
    uint16_t  code;
    uint16_t  count;
    char      msg[40];
};

struct ErrUiState {
    bool     badgeActive;
    bool     badgeRed;
    bool     toastActive;
    uint32_t toastSeq;
    uint16_t entryCount;
    uint32_t totalLogged;
    uint32_t toastUntilMs;
};

static constexpr size_t ICM_ERR_RING_CAPACITY = 16U;

void initErrorSystem();
void setErrorAlertsEnabled(bool enabled);
bool isErrorAlertsEnabled();

// Thread-safe non-blocking notification & ring-buffer API (usable from Core 0 & Core 1).
// Never wakes a blanked/sleeping screen.
void icm2_notify_error(ErrSource src, uint16_t code, const char* msg, bool bypassCooldown = false);

void getErrorUiState(uint32_t nowMs, ErrUiState& outState, char* outToastText = nullptr, size_t outToastSz = 0U);
void dismissActiveErrorToast(uint32_t nowMs);
void clearAllErrors();
void copyErrorLogSnapshot(ErrLogEntry* outEntries, size_t maxEntries, size_t& outCount);
const char* errSourceName(ErrSource src);

#endif // S3_MASTER_ERR_NOTIFY_H
