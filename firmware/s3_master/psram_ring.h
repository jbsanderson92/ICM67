#ifndef S3_MASTER_PSRAM_RING_H
#define S3_MASTER_PSRAM_RING_H

#include <Arduino.h>
#include <atomic>
#include <stdint.h>

#include "../../user_config.h"
#include "../../shared_protocol.h"

struct CanLogRecord {
    uint32_t ts_ms;
    uint16_t can_id;
    uint8_t  bus_id;
    uint8_t  dlc;
    uint8_t  flags;
    uint8_t  pad[3];
    uint8_t  data[8];
    uint32_t reserved;
};
static_assert(sizeof(CanLogRecord) == 24, "CanLogRecord must be 24 bytes");

enum DiagRecordKind : uint8_t {
    DIAG_REC_MARRY = 1,
    DIAG_REC_OBUS  = 2,
    DIAG_REC_DTC   = 3
};

struct DiagLogRecord {
    uint8_t  kind;
    uint8_t  pad[3];
    uint32_t ts_ms;
    union {
        IcmMarryLogPayload  marry;
        IcmObusEventPayload obus;
        IcmDiagDtcPayload   dtc;
    } u;
};

template <typename T>
class SpscRingBuffer {
public:
    bool init(size_t psramCapacityItems, size_t sramFallbackItems, bool preferPsram) {
        buf_       = nullptr;
        capacity_  = 0;
        usedPsram_ = false;
        head_.store(0, std::memory_order_relaxed);
        tail_.store(0, std::memory_order_relaxed);
        drops_.store(0, std::memory_order_relaxed);

        const size_t psramCap = (psramCapacityItems < 4U) ? 4U : psramCapacityItems;
        const size_t sramCap  = (sramFallbackItems < 4U) ? 4U : sramFallbackItems;

        if (preferPsram && psramFound()) {
            buf_ = static_cast<T*>(ps_malloc(psramCap * sizeof(T)));
            if (buf_) {
                capacity_  = psramCap;
                usedPsram_ = true;
                return true;
            }
        }
        buf_ = static_cast<T*>(malloc(sramCap * sizeof(T)));
        if (buf_) {
            capacity_  = sramCap;
            usedPsram_ = false;
            return true;
        }
        return false;
    }

    bool push(const T& item) {
        if (!buf_ || capacity_ == 0U) return false;
        const uint32_t h = head_.load(std::memory_order_relaxed);
        const uint32_t next = (h + 1U) % static_cast<uint32_t>(capacity_);
        if (next == tail_.load(std::memory_order_acquire)) {
            drops_.fetch_add(1U, std::memory_order_relaxed);
            return false;
        }
        buf_[h] = item;
        head_.store(next, std::memory_order_release);
        return true;
    }

    bool pop(T& out) {
        if (!buf_ || capacity_ == 0U) return false;
        const uint32_t t = tail_.load(std::memory_order_relaxed);
        if (t == head_.load(std::memory_order_acquire)) {
            return false;
        }
        out = buf_[t];
        tail_.store((t + 1U) % static_cast<uint32_t>(capacity_), std::memory_order_release);
        return true;
    }

    bool isEmpty() const {
        return head_.load(std::memory_order_acquire) == tail_.load(std::memory_order_acquire);
    }

    size_t size() const {
        if (capacity_ == 0U) return 0U;
        const uint32_t h = head_.load(std::memory_order_acquire);
        const uint32_t t = tail_.load(std::memory_order_acquire);
        return (h >= t) ? static_cast<size_t>(h - t) : (capacity_ - t + h);
    }

    uint8_t fillPercent() const {
        if (capacity_ <= 1U) return 0U;
        const size_t usable = capacity_ - 1U;
        const size_t used   = size();
        const size_t pct    = (used * 100U) / usable;
        return static_cast<uint8_t>(pct > 100U ? 100U : pct);
    }

    uint32_t drops() const { return drops_.load(std::memory_order_relaxed); }
    size_t capacity() const { return capacity_; }
    bool usedPsram() const { return usedPsram_; }

private:
    T*                    buf_ = nullptr;
    size_t                capacity_ = 0;
    bool                  usedPsram_ = false;
    std::atomic<uint32_t> head_{0};
    std::atomic<uint32_t> tail_{0};
    std::atomic<uint32_t> drops_{0};
};

extern SpscRingBuffer<CanLogRecord>  g_pbusRing;
extern SpscRingBuffer<CanLogRecord>  g_ibusRing;
extern SpscRingBuffer<DiagLogRecord> g_diagRing;

bool initPsramRings();
uint8_t getMaxLogRingFillPct();

#endif // S3_MASTER_PSRAM_RING_H
