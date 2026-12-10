#include "shared_state.h"
#include <esp_timer.h>
#include <string.h>

SemaphoreHandle_t g_spi2Mutex       = nullptr;
QueueHandle_t     g_uiCmdQueue      = nullptr;
TaskHandle_t      g_taskHandleUart  = nullptr;
TaskHandle_t      g_taskHandleUsb   = nullptr;
TaskHandle_t      g_taskHandleSd    = nullptr;
TaskHandle_t      g_taskHandleTouch = nullptr;
TaskHandle_t      g_taskHandleUi    = nullptr;

namespace {
std::atomic<uint32_t> g_seq{0};
VehicleStateSnapshot  g_snap{};
std::atomic<uint32_t> g_perfSeq{0};
UiPerfStats           g_perfStats{};
std::atomic<uint32_t> g_simCrcErrors{0};
std::atomic<bool>     g_gaugeTestMode{false};
} // namespace

Spi2Guard::Spi2Guard(bool forSd, uint32_t* outWaitUs) {
    if (g_spi2Mutex) {
        if (outWaitUs) {
            const int64_t t0 = esp_timer_get_time();
            xSemaphoreTake(g_spi2Mutex, portMAX_DELAY);
            *outWaitUs = static_cast<uint32_t>(esp_timer_get_time() - t0);
        } else {
            xSemaphoreTake(g_spi2Mutex, portMAX_DELAY);
        }
    } else if (outWaitUs) {
        *outWaitUs = 0U;
    }
    if (forSd) {
        digitalWrite(PIN_LCD_CS, HIGH);
    } else {
        digitalWrite(PIN_SD_CS, HIGH);
    }
}

Spi2Guard::~Spi2Guard() {
    if (g_spi2Mutex) {
        xSemaphoreGive(g_spi2Mutex);
    }
}

void initSharedState() {
    if (!g_spi2Mutex) {
        g_spi2Mutex = xSemaphoreCreateMutex();
    }
    if (!g_uiCmdQueue) {
        g_uiCmdQueue = xQueueCreate(32, sizeof(UiOutboundCmd));
    }
}

void writeSnapshot(const VehicleStateSnapshot& src) {
    uint32_t s = g_seq.load(std::memory_order_relaxed);
    g_seq.store(s + 1U, std::memory_order_release);
    g_snap = src;
    g_seq.store(s + 2U, std::memory_order_release);
}

void readSnapshot(VehicleStateSnapshot& dst) {
    while (true) {
        uint32_t s1 = g_seq.load(std::memory_order_acquire);
        if (s1 & 1U) continue;
        VehicleStateSnapshot copy = g_snap;
        uint32_t s2 = g_seq.load(std::memory_order_acquire);
        if (s1 == s2) {
            const uint32_t nowMs = millis();
            if (copy.c2LastRxMs != 0U && static_cast<int32_t>(nowMs - copy.c2LastRxMs) < 0) {
                copy.c2LastRxMs = (nowMs > 1U) ? (nowMs - 1U) : 1U;
            }
            if (copy.c1LastRxMs != 0U && static_cast<int32_t>(nowMs - copy.c1LastRxMs) < 0) {
                copy.c1LastRxMs = (nowMs > 1U) ? (nowMs - 1U) : 1U;
            }
            dst = copy;
            return;
        }
    }
}

bool pushUiCommand(const UiOutboundCmd& cmd) {
    if (!g_uiCmdQueue) return false;
    return xQueueSend(g_uiCmdQueue, &cmd, 0) == pdTRUE;
}

void setUiPerfStats(const UiPerfStats& src) {
    uint32_t s = g_perfSeq.load(std::memory_order_relaxed);
    g_perfSeq.store(s + 1U, std::memory_order_release);
    g_perfStats = src;
    g_perfSeq.store(s + 2U, std::memory_order_release);
}

void getUiPerfStats(UiPerfStats& dst) {
    while (true) {
        uint32_t s1 = g_perfSeq.load(std::memory_order_acquire);
        if (s1 & 1U) continue;
        UiPerfStats copy = g_perfStats;
        uint32_t s2 = g_perfSeq.load(std::memory_order_acquire);
        if (s1 == s2) {
            dst = copy;
            return;
        }
    }
}

void setUiFpsStats(uint16_t measuredFpsX10, uint8_t targetFps, bool backpressurePaused) {
    UiPerfStats cur{};
    getUiPerfStats(cur);
    cur.measuredFpsX10     = measuredFpsX10;
    cur.targetFps          = targetFps;
    cur.backpressurePaused = backpressurePaused;
    setUiPerfStats(cur);
}

void getUiFpsStats(uint16_t& measuredFpsX10, uint8_t& targetFps, bool& backpressurePaused) {
    UiPerfStats cur{};
    getUiPerfStats(cur);
    measuredFpsX10     = cur.measuredFpsX10;
    targetFps          = cur.targetFps;
    backpressurePaused = cur.backpressurePaused;
}

void injectSimCrcError(uint32_t count) {
    if (count == 0U) return;
    g_simCrcErrors.fetch_add(count, std::memory_order_relaxed);
}

uint32_t getSimCrcErrors() {
    return g_simCrcErrors.load(std::memory_order_relaxed);
}

void setGaugeTestMode(bool enabled) {
    g_gaugeTestMode.store(enabled, std::memory_order_release);
}

bool toggleGaugeTestMode() {
    bool expected = g_gaugeTestMode.load(std::memory_order_acquire);
    while (!g_gaugeTestMode.compare_exchange_weak(expected, !expected,
                                                  std::memory_order_acq_rel,
                                                  std::memory_order_acquire)) {
    }
    return !expected;
}

bool isGaugeTestMode() {
    return g_gaugeTestMode.load(std::memory_order_acquire);
}
