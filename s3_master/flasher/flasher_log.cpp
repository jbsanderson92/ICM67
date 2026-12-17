// =============================================================================
// flasher_log.cpp - Buffered flasher session logger
// =============================================================================
#include "flasher_log.h"

#include <FS.h>
#include <SD.h>
#include <esp_heap_caps.h>
#include <stdio.h>
#include <string.h>

#include "flasher_pkg.h"       // flasherEnsureDirs()
#include "../shared_state.h"   // Spi2Guard

namespace {

constexpr size_t kSdWriteChunk = 4096U;
constexpr size_t kIdMaxChars   = 32U;

void sanitizeId(const char* in, char* out, size_t cap) {
    size_t n = 0;
    if (in) {
        for (; *in && n + 1U < cap && n < kIdMaxChars; in++) {
            const char c = *in;
            const bool ok = (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') ||
                            (c >= '0' && c <= '9') || c == '-' || c == '_';
            out[n++] = ok ? c : '_';
        }
    }
    if (n == 0U) {
        strncpy(out, "session", cap - 1U);
        out[cap - 1U] = '\0';
        return;
    }
    out[n] = '\0';
}

} // namespace

FlashSessionLog::FlashSessionLog() {
    portMUX_INITIALIZE(&mux_);
}

FlashSessionLog::~FlashSessionLog() {
    if (open_) close();
    freeBuffers();
    if (flushMutex_) {
        vSemaphoreDelete(flushMutex_);
        flushMutex_ = nullptr;
    }
}

void FlashSessionLog::freeBuffers() {
    heap_caps_free(buf_[0]);
    heap_caps_free(buf_[1]);
    buf_[0] = buf_[1] = nullptr;
    len_[0] = len_[1] = 0;
    cap_ = 0;
}

bool FlashSessionLog::open(const char* pkgId, size_t halfBufBytes) {
    if (open_) close();
    if (!flushMutex_) {
        flushMutex_ = xSemaphoreCreateMutex();
        if (!flushMutex_) return false;
    }
    if (halfBufBytes < 1024U) halfBufBytes = 1024U;

    freeBuffers();
    buf_[0] = static_cast<char*>(heap_caps_malloc(halfBufBytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    buf_[1] = static_cast<char*>(heap_caps_malloc(halfBufBytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    cap_ = halfBufBytes;
    if (!buf_[0] || !buf_[1]) {
        freeBuffers();
        buf_[0] = static_cast<char*>(heap_caps_malloc(kFallbackHalfBytes, MALLOC_CAP_8BIT));
        buf_[1] = static_cast<char*>(heap_caps_malloc(kFallbackHalfBytes, MALLOC_CAP_8BIT));
        cap_ = kFallbackHalfBytes;
        if (!buf_[0] || !buf_[1]) {
            freeBuffers();
            return false;
        }
    }

    char id[kIdMaxChars + 1U];
    sanitizeId(pkgId, id, sizeof(id));
    startMs_ = millis();
    snprintf(path_, sizeof(path_), "%s/%lu_%s.log", FLASHER_LOG_DIR, static_cast<unsigned long>(startMs_), id);

    active_            = 0;
    droppedTotal_      = 0;
    droppedUnreported_ = 0;
    writeFailed_       = false;
    portENTER_CRITICAL(&mux_);
    open_ = true;
    portEXIT_CRITICAL(&mux_);

    log("=== FLASHER SESSION id=%s start_ms=%lu ===", pkgId ? pkgId : "", static_cast<unsigned long>(startMs_));
    return true;
}

void FlashSessionLog::append(const char* s, size_t n) {
    if (!s || n == 0U) return;
    portENTER_CRITICAL(&mux_);
    if (open_ && buf_[active_]) {
        if (len_[active_] + n <= cap_) {
            memcpy(buf_[active_] + len_[active_], s, n);
            len_[active_] += n;
        } else {
            droppedTotal_      += static_cast<uint32_t>(n);
            droppedUnreported_ += static_cast<uint32_t>(n);
        }
    }
    portEXIT_CRITICAL(&mux_);
}

void FlashSessionLog::log(const char* fmt, ...) {
    va_list ap;
    va_start(ap, fmt);
    logv(fmt, ap);
    va_end(ap);
}

void FlashSessionLog::logv(const char* fmt, va_list ap) {
    if (!open_ || !fmt) return;
    char line[kMaxLineBytes];
    const uint32_t rel = millis() - startMs_;
    int p = snprintf(line, sizeof(line), "[%6lu.%03lu] ", static_cast<unsigned long>(rel / 1000UL),
                     static_cast<unsigned long>(rel % 1000UL));
    if (p < 0) p = 0;
    if (static_cast<size_t>(p) > sizeof(line) - 2U) p = static_cast<int>(sizeof(line) - 2U);
    const size_t room = sizeof(line) - 1U - static_cast<size_t>(p);  // keep 1 byte for '\n'
    const int m = vsnprintf(line + p, room, fmt, ap);
    size_t written = (m < 0) ? 0U : static_cast<size_t>(m);
    if (written > room - 1U) written = room - 1U;
    size_t n = static_cast<size_t>(p) + written;
    if (n == 0U || line[n - 1U] != '\n') line[n++] = '\n';
    append(line, n);
}

void FlashSessionLog::logHex(const char* prefix, const uint8_t* data, size_t len) {
    if (!open_ || !data) return;
    if (!prefix) prefix = "";
    char hex[32U * 3U + 1U];
    for (size_t off = 0; off < len; off += 32U) {
        const size_t cnt = (len - off) > 32U ? 32U : (len - off);
        size_t h = 0;
        for (size_t i = 0; i < cnt; i++) {
            h += static_cast<size_t>(snprintf(hex + h, sizeof(hex) - h, "%02X ", data[off + i]));
        }
        if (h > 0U) hex[h - 1U] = '\0';
        log("%s +%04lX: %s", prefix, static_cast<unsigned long>(off), hex);
    }
}

size_t FlashSessionLog::pendingBytes() const {
    portMUX_TYPE* mux = const_cast<portMUX_TYPE*>(&mux_);
    portENTER_CRITICAL(mux);
    const size_t n = len_[0] + len_[1];
    portEXIT_CRITICAL(mux);
    return n;
}

bool FlashSessionLog::flush() {
    if (!open_ || !flushMutex_) return false;
    xSemaphoreTake(flushMutex_, portMAX_DELAY);

    uint8_t  idx;
    size_t   n;
    uint32_t dropped;
    portENTER_CRITICAL(&mux_);
    idx = active_;
    active_ = static_cast<uint8_t>(active_ ^ 1U);
    n = len_[idx];
    dropped = droppedUnreported_;
    droppedUnreported_ = 0;
    portEXIT_CRITICAL(&mux_);

    bool ok = true;
    if (n > 0U || dropped > 0U) {
        if (!flasherEnsureDirs()) {
            ok = false;
        } else {
            File f;
            {
                Spi2Guard guard(true);
                f = SD.open(path_, FILE_APPEND);
            }
            if (!f) {
                ok = false;
            } else {
                if (dropped > 0U) {
                    char note[64];
                    const int k = snprintf(note, sizeof(note), "[... %lu log bytes dropped (buffer full) ...]\n",
                                           static_cast<unsigned long>(dropped));
                    Spi2Guard guard(true);
                    if (k > 0) f.write(reinterpret_cast<const uint8_t*>(note), static_cast<size_t>(k));
                }
                size_t off = 0;
                while (off < n) {
                    const size_t chunk = (n - off) > kSdWriteChunk ? kSdWriteChunk : (n - off);
                    size_t w;
                    {
                        Spi2Guard guard(true);
                        w = f.write(reinterpret_cast<const uint8_t*>(buf_[idx] + off), chunk);
                    }
                    if (w != chunk) { ok = false; break; }
                    off += w;
                    yield();
                }
                Spi2Guard guard(true);
                f.close();
            }
        }
        if (!ok) {
            writeFailed_ = true;
            droppedTotal_ += static_cast<uint32_t>(n);
        }
    }
    len_[idx] = 0;   // inactive half: producers cannot touch it until the next swap (mutex held)
    xSemaphoreGive(flushMutex_);
    return ok;
}

bool FlashSessionLog::close() {
    if (!open_) return false;
    bool ok = flush();
    ok = flush() && ok;   // drain anything logged into the other half during the first write
    portENTER_CRITICAL(&mux_);
    open_ = false;
    portEXIT_CRITICAL(&mux_);
    freeBuffers();
    return ok;
}
