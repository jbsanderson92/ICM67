// =============================================================================
// flasher_log.h - Buffered flasher session logger (/FLASHER/_LOGS/<ms>_<id>.log)
// -----------------------------------------------------------------------------
// log()/logHex() NEVER touch the SD card and never block: lines are formatted
// on the stack and memcpy'd into a PSRAM double buffer under a short spinlock.
// If the active buffer is full the line is dropped and counted.
// SD writes only happen in flush()/close(), which swap buffers so producers
// can keep logging while the inactive half is written out.
//
// Call flush() only at safe points (between transfer phases / after a session);
// do not call close() concurrently with log() from another task.
// =============================================================================
#ifndef S3_MASTER_FLASHER_LOG_H
#define S3_MASTER_FLASHER_LOG_H

#include <Arduino.h>
#include <stdarg.h>
#include <stddef.h>
#include <stdint.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>

#include "flasher_types.h"

class FlashSessionLog {
public:
    static constexpr size_t kDefaultHalfBytes = 32U * 1024U;  // per buffer half (PSRAM)
    static constexpr size_t kFallbackHalfBytes = 4U * 1024U;  // per half if no PSRAM
    static constexpr size_t kMaxLineBytes = 256U;

    FlashSessionLog();
    ~FlashSessionLog();
    FlashSessionLog(const FlashSessionLog&) = delete;
    FlashSessionLog& operator=(const FlashSessionLog&) = delete;

    // Starts a session in RAM only (no SD I/O). Path = /FLASHER/_LOGS/<millis>_<id>.log
    bool open(const char* pkgId, size_t halfBufBytes = kDefaultHalfBytes);
    bool isOpen() const { return open_; }

    void log(const char* fmt, ...) __attribute__((format(printf, 2, 3)));
    void logv(const char* fmt, va_list ap);
    void logHex(const char* prefix, const uint8_t* data, size_t len);  // 32 bytes per line

    // Append buffered text to the SD file (creates dirs/file on first flush).
    bool flush();
    // flush() + free buffers. Returns the flush result. path() stays valid.
    bool close();

    const char* path() const { return path_; }
    uint32_t    startMs() const { return startMs_; }
    size_t      pendingBytes() const;
    uint32_t    droppedBytes() const { return droppedTotal_; }
    bool        writeFailed() const { return writeFailed_; }

private:
    void append(const char* s, size_t n);
    void freeBuffers();

    char*             buf_[2]       = {nullptr, nullptr};
    size_t            len_[2]       = {0, 0};
    size_t            cap_          = 0;
    uint8_t           active_       = 0;
    bool              open_         = false;
    bool              writeFailed_  = false;
    uint32_t          startMs_      = 0;
    uint32_t          droppedTotal_ = 0;
    uint32_t          droppedUnreported_ = 0;
    char              path_[FLASHER_PATH_LEN] = {0};
    portMUX_TYPE      mux_;
    SemaphoreHandle_t flushMutex_   = nullptr;
};

#endif // S3_MASTER_FLASHER_LOG_H
