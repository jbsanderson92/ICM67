#include "usb_slcan_cli.h"
#include "can_log_filter.h"
#include "psram_ring.h"
#include "err_notify.h"
#include "tech2_mode.h"
#include "flasher/flasher_pkg.h"
#include "flasher/flasher_transport.h"
#include <atomic>
#include <esp_heap_caps.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>

namespace {

IcmRouter*                  g_router         = nullptr;
volatile UsbPassthroughMode g_ptMode         = PT_OFF;
volatile bool               g_slcanOpen      = false;
volatile uint8_t            g_slcanBus       = ICM_BUS_PBUS;
volatile bool               g_slcanTimestamp = false;
volatile bool               g_humanSnoop     = false;
volatile uint32_t           g_ptTxFrames     = 0;
volatile uint32_t           g_ptRxFrames     = 0;
std::atomic<bool>           g_ptFlushReq{false};   // STOP: drop partial SLCAN line + pending USB RX bytes

VehicleStateSnapshot        s_cliSnap{};
std::atomic<uint32_t>       g_pingSeq{0};
std::atomic<bool>           g_c2PingGot{false};
std::atomic<bool>           g_c1PingGot{false};
std::atomic<uint32_t>       g_c2PingExpectSeq{0};
std::atomic<uint32_t>       g_c1PingExpectSeq{0};
std::atomic<uint32_t>       g_c2PingRttUs{0};
std::atomic<uint32_t>       g_c1PingRttUs{0};
IcmPingRespPayload          g_c2PingResp{};
IcmPingRespPayload          g_c1PingResp{};
portMUX_TYPE                g_pingMux = portMUX_INITIALIZER_UNLOCKED;
std::atomic<uint32_t>       g_synthRxFrames{0};
std::atomic<bool>           g_c2BusDiagGot{false};
std::atomic<bool>           g_c1BusDiagGot{false};
IcmBusDiagPayload           g_c2BusDiagRx{};
IcmBusDiagPayload           g_c1BusDiagRx{};
portMUX_TYPE                g_busDiagMux = portMUX_INITIALIZER_UNLOCKED;

const char* twaiStateStr(uint8_t st) {
    if ((st & ICM_TWAI_DIAG_LISTEN_ONLY_BIT) != 0U) {
        return "LISTEN_ONLY";
    }
    switch (st & 0x7FU) {
        case 0:  return "STOPPED";
        case 1:  return "RUNNING";
        case 2:  return "BUS_OFF";
        case 3:  return "RECOVERING";
        default: return "UNINIT";
    }
}

void formatLast4Ids(const uint16_t ids[4], char* out, size_t len) {
    char b[4][8];
    for (uint8_t i = 0; i < 4U; i++) {
        if (ids[i] <= 0x7FFU) {
            snprintf(b[i], sizeof(b[i]), "0x%03X", static_cast<unsigned>(ids[i]));
        } else {
            snprintf(b[i], sizeof(b[i]), "----");
        }
    }
    snprintf(out, len, "%s %s %s %s", b[0], b[1], b[2], b[3]);
}

void printBusDiag() {
    if (g_ptMode != PT_OFF || g_slcanOpen) return;

    readSnapshot(s_cliSnap);
    if (g_router) {
        g_c2BusDiagGot.store(false, std::memory_order_release);
        g_c1BusDiagGot.store(false, std::memory_order_release);
        g_router->send(ICM_NODE_BROADCAST, ICM_MSG_BUS_DIAG, ICM_FLAG_HIGH_PRIO, nullptr, 0U);
        const uint32_t t0 = millis();
        while ((millis() - t0) < 80UL) {
            if (g_ptMode != PT_OFF || g_slcanOpen) return;
            const bool c2Ready = !s_cliSnap.c2LinkOk || g_c2BusDiagGot.load(std::memory_order_acquire);
            const bool c1Ready = !s_cliSnap.c1LinkOk || g_c1BusDiagGot.load(std::memory_order_acquire);
            if (c2Ready && c1Ready) break;
            vTaskDelay(pdMS_TO_TICKS(5));
        }
        readSnapshot(s_cliSnap);
    }

    IcmBusDiagPayload c2d = s_cliSnap.c2BusDiag;
    IcmBusDiagPayload c1d = s_cliSnap.c1BusDiag;
    if (g_c2BusDiagGot.load(std::memory_order_acquire)) {
        portENTER_CRITICAL(&g_busDiagMux);
        c2d = g_c2BusDiagRx;
        portEXIT_CRITICAL(&g_busDiagMux);
    }
    if (g_c1BusDiagGot.load(std::memory_order_acquire)) {
        portENTER_CRITICAL(&g_busDiagMux);
        c1d = g_c1BusDiagRx;
        portEXIT_CRITICAL(&g_busDiagMux);
    }

    const uint32_t uartBaud = (g_router && g_router->portA()) ? g_router->portA()->baud() : UART_BRIDGE_BAUD;
    const uint32_t rxPkts   = g_router ? g_router->rxPackets() : 0UL;
    const uint32_t crcErr   = g_router ? g_router->crcErrors() : s_cliSnap.crcErrors;
    const uint8_t m0 = (c2d.th8056_mode & 0x01U) ? 1U : 0U;
    const uint8_t m1 = (c2d.th8056_mode & 0x02U) ? 1U : 0U;
    const char* thModeStr = (!m0 && !m1) ? "SLEEP" : ((!m0 && m1) ? "HVWU" : ((m0 && m1) ? "NORMAL" : "INVAL"));

    char c2Last4[36];
    char c1Last4[36];
    formatLast4Ids(c2d.last_rx_ids, c2Last4, sizeof(c2Last4));
    formatLast4Ids(c1d.last_rx_ids, c1Last4, sizeof(c1Last4));

    Serial.println("--- ICM2 BUSDIAG ---");
    Serial.printf("UART          : BAUD=%lu RX_VALID_PKTS=%lu CRC_ERR=%lu | C6_2=%s C6_1=%s\n",
                  static_cast<unsigned long>(uartBaud),
                  static_cast<unsigned long>(rxPkts),
                  static_cast<unsigned long>(crcErr),
                  s_cliSnap.c2LinkOk ? "ONLINE" : "OFFLINE",
                  s_cliSnap.c1LinkOk ? "ONLINE" : "OFFLINE");
    Serial.printf("I-BUS (C6_2)  : M0=%u M1=%u (%s) TWAI=%s RX_FRAMES=%lu TX_FRAMES=%lu TEC=%u REC=%u BUS_ERR=%lu LAST4=[%s]\n",
                  static_cast<unsigned>(m0),
                  static_cast<unsigned>(m1),
                  thModeStr,
                  twaiStateStr(c2d.twai_state),
                  static_cast<unsigned long>(c2d.can_rx_frames),
                  static_cast<unsigned long>(c2d.can_tx_frames),
                  static_cast<unsigned>(c2d.tec),
                  static_cast<unsigned>(c2d.rec),
                  static_cast<unsigned long>(c2d.bus_err),
                  c2Last4);
    Serial.printf("P-BUS (C6_1)  : TWAI=%s RX_FRAMES=%lu TX_FRAMES=%lu TEC=%u REC=%u BUS_ERR=%lu LAST4=[%s]\n",
                  twaiStateStr(c1d.twai_state),
                  static_cast<unsigned long>(c1d.can_rx_frames),
                  static_cast<unsigned long>(c1d.can_tx_frames),
                  static_cast<unsigned>(c1d.tec),
                  static_cast<unsigned>(c1d.rec),
                  static_cast<unsigned long>(c1d.bus_err),
                  c1Last4);
    Serial.printf("SID-HPD (C6_1): TX_FRAMES=%lu RX_FRAMES=%lu BAUD=%lu TX_PIN=%d RX_PIN=%d\n",
                  static_cast<unsigned long>(c1d.hpd_tx_frames),
                  static_cast<unsigned long>(c1d.hpd_rx_frames),
                  static_cast<unsigned long>(SID_HPD_BAUD),
                  PIN_C6_1_HPD_TX,
                  PIN_C6_1_HPD_RX);
}

bool isHexStr(const char* s, size_t len) {
    if (len == 0U) return false;
    for (size_t i = 0; i < len; i++) {
        const char c = s[i];
        const bool ok = (c >= '0' && c <= '9') || (c >= 'A' && c <= 'F') || (c >= 'a' && c <= 'f');
        if (!ok) return false;
    }
    return true;
}

uint8_t activeTxBus() {
    if (g_ptMode == PT_PBUS) return ICM_BUS_PBUS;
    if (g_ptMode == PT_IBUS) return ICM_BUS_IBUS;
    return g_slcanBus;
}

bool rxBusMatches(uint8_t busId) {
    if (g_ptMode == PT_PBUS) return busId == ICM_BUS_PBUS;
    if (g_ptMode == PT_IBUS) return busId == ICM_BUS_IBUS;
    if (g_ptMode == PT_DUAL) return (busId == ICM_BUS_PBUS || busId == ICM_BUS_IBUS);
    return busId == g_slcanBus;
}

void printStatus() {
    if (g_ptMode != PT_OFF) return;
    readSnapshot(s_cliSnap);
    const VehicleStateSnapshot& st = s_cliSnap;
    Serial.printf("[STATUS] C2=%s C1=%s | P=%s I=%s HPD=%s | PWR=%u RPM=%u SPD=%.1fMPH | CLT=%dC AMB=%dC\n",
                  st.c2LinkOk ? "OK" : "ERR",
                  st.c1LinkOk ? "OK" : "ERR",
                  st.pbusOk ? "OK" : "--",
                  st.ibusOk ? "OK" : "--",
                  st.hpdOk ? "OK" : "--",
                  static_cast<unsigned>(st.powerMode),
                  static_cast<unsigned>(st.rpm),
                  st.speedMph,
                  static_cast<int>(st.coolantC),
                  static_cast<int>(st.ambientC));
    Serial.printf("[LINKS]  UART_DRP=%lu CRC_ERR=%lu | SD=%s I=%lu(%luK) P=%lu(%luK) SD_DRP=%lu\n",
                  static_cast<unsigned long>(st.uartDrops),
                  static_cast<unsigned long>(st.crcErrors),
                  st.sdReady ? (st.logEnabled ? "REC" : "PAUSED") : "NO_SD",
                  static_cast<unsigned long>(st.loggedIBus),
                  static_cast<unsigned long>(st.ibusBytes / 1024UL),
                  static_cast<unsigned long>(st.loggedPBus),
                  static_cast<unsigned long>(st.pbusBytes / 1024UL),
                  static_cast<unsigned long>(st.sdDrops));
    Serial.printf("[OBUS]   Queries=%lu Rejects=%lu LastReq=0x%03X SID=0x%02X NRC=0x%02X | RTC=%04u-%02u-%02u %02d:%02d\n",
                  static_cast<unsigned long>(st.obusQueries),
                  static_cast<unsigned long>(st.obusRejects),
                  static_cast<unsigned>(st.obusLastReqId),
                  static_cast<unsigned>(st.obusLastSid),
                  static_cast<unsigned>(st.obusLastNrc),
                  static_cast<unsigned>(st.rtcYear),
                  static_cast<unsigned>(st.rtcMonth),
                  static_cast<unsigned>(st.rtcDay),
                  static_cast<int>(st.rtcHour),
                  static_cast<int>(st.rtcMin));
    Serial.printf("[SIDHPD] Page=%u (%s) Icon=%u Warns=%u DTCs=%u\n",
                  static_cast<unsigned>(st.sidPage),
                  st.sidSummary,
                  static_cast<unsigned>(st.sidIconId),
                  static_cast<unsigned>(st.sidWarnCount),
                  static_cast<unsigned>(st.dtcCount));
    UiPerfStats pf{};
    getUiPerfStats(pf);
    const uint32_t freeIntHeap = (pf.freeIntHeapBytes > 0U)
                                     ? pf.freeIntHeapBytes
                                     : static_cast<uint32_t>(heap_caps_get_free_size(MALLOC_CAP_INTERNAL));
    Serial.printf("[UI]     FPS=%.1f (Cap=%uHz) | DRAW_MS=%.2f DMA_WAIT_MS=%.2f MUTEX_MS=%.2f | STRIPS_SENT=%.1f/%u\n",
                  static_cast<double>(pf.measuredFpsX10) * 0.1,
                  static_cast<unsigned>(pf.targetFps),
                  static_cast<double>(pf.avgDrawUs) * 0.001,
                  static_cast<double>(pf.avgDmaWaitUs) * 0.001,
                  static_cast<double>(pf.avgMutexUs) * 0.001,
                  static_cast<double>(pf.avgStripsSentX10) * 0.1,
                  static_cast<unsigned>(pf.totalStrips));
    Serial.printf("[HW]     SPI_HZ=%lu | FREE_INT_HEAP=%lu (%luKB) | RingFill=%u%% | Backpressure=%s\n",
                  static_cast<unsigned long>(pf.spiHz),
                  static_cast<unsigned long>(freeIntHeap),
                  static_cast<unsigned long>(freeIntHeap / 1024U),
                  static_cast<unsigned>(getMaxLogRingFillPct()),
                  pf.backpressurePaused ? "PAUSED" : "OK");
}

bool pingNode(uint8_t nodeId, IcmPingRespPayload& outResp, uint32_t& outRttUs) {
    if (!g_router) return false;
    const uint32_t seq = g_pingSeq.fetch_add(1U, std::memory_order_relaxed) + 1U;
    if (nodeId == ICM_NODE_C6_IBUS_RTC) {
        g_c2PingExpectSeq.store(seq, std::memory_order_release);
        g_c2PingGot.store(false, std::memory_order_release);
    } else {
        g_c1PingExpectSeq.store(seq, std::memory_order_release);
        g_c1PingGot.store(false, std::memory_order_release);
    }

    for (uint8_t attempt = 0U; attempt < 2U; attempt++) {
        if (g_ptMode != PT_OFF || g_slcanOpen) return false;
        IcmPingReqPayload req{};
        req.ping_seq = seq;
        req.tx_us    = micros();
        g_router->send(nodeId, ICM_MSG_PING_REQ, ICM_FLAG_HIGH_PRIO, &req, sizeof(req));

        const uint32_t t0 = millis();
        while ((millis() - t0) < 250UL) {
            if (g_ptMode != PT_OFF || g_slcanOpen) return false;
            const bool got = (nodeId == ICM_NODE_C6_IBUS_RTC)
                                 ? g_c2PingGot.load(std::memory_order_acquire)
                                 : g_c1PingGot.load(std::memory_order_acquire);
            if (got) {
                portENTER_CRITICAL(&g_pingMux);
                if (nodeId == ICM_NODE_C6_IBUS_RTC) {
                    outResp  = g_c2PingResp;
                    outRttUs = g_c2PingRttUs.load(std::memory_order_relaxed);
                } else {
                    outResp  = g_c1PingResp;
                    outRttUs = g_c1PingRttUs.load(std::memory_order_relaxed);
                }
                portEXIT_CRITICAL(&g_pingMux);
                return true;
            }
            vTaskDelay(pdMS_TO_TICKS(5));
        }
    }
    return false;
}

void runSelfTest() {
    if (g_slcanOpen || g_ptMode != PT_OFF) return;

    Serial.println("\n================ ICM2 3-MCU BENCH SELFTEST ================");
    uint8_t passedChecks = 0U;

    // 1. FreeRTOS Task Stack High-Water Marks
    struct TaskCheck { const char* name; TaskHandle_t h; };
    const TaskCheck tasks[5] = {
        { "Task_UartRxTx",    g_taskHandleUart },
        { "Task_UsbSlcanCli", g_taskHandleUsb },
        { "Task_SdLogger",    g_taskHandleSd },
        { "Task_InputTouch",  g_taskHandleTouch },
        { "Task_UiRender",    g_taskHandleUi }
    };
    bool stacksOk = true;
    Serial.println("[SELFTEST] 1. FreeRTOS Task Stack High-Water Marks:");
    for (size_t i = 0; i < 5U; i++) {
        if (!tasks[i].h) {
            stacksOk = false;
            Serial.printf("             - %-16s : NULL HANDLE (FAIL)\n", tasks[i].name);
            continue;
        }
        const uint32_t freeBytes = static_cast<uint32_t>(uxTaskGetStackHighWaterMark(tasks[i].h)) *
                                   static_cast<uint32_t>(sizeof(StackType_t));
        const bool ok = (freeBytes >= 1024UL);
        if (!ok) stacksOk = false;
        Serial.printf("             - %-16s : %5lu B free (%s)\n",
                      tasks[i].name, static_cast<unsigned long>(freeBytes), ok ? "OK" : "<1024B FAIL");
    }
    Serial.printf("[SELFTEST]    Stack Watermarks  : %s\n", stacksOk ? "PASS" : "FAIL");
    if (stacksOk) passedChecks++;

    // 2. 5/5 KEEYSEED Immobilizer Cipher Self-Test
    uint8_t immoPassed = 0U;
    const bool immoOk = icm_t8_immo_self_test(&immoPassed);
    Serial.printf("[SELFTEST] 2. KEEYSEED Cipher   : %u/5 (%s)\n",
                  static_cast<unsigned>(immoPassed), immoOk ? "PASS" : "FAIL");
    if (immoOk) passedChecks++;

    // Ping C6_2 and C6_1 for live state, RTT, baud, trickle reg & pre-burst counters
    IcmPingRespPayload respC2{};
    IcmPingRespPayload respC1{};
    uint32_t rttC2Us = 0U;
    uint32_t rttC1Us = 0U;
    const bool c2Online = pingNode(ICM_NODE_C6_IBUS_RTC, respC2, rttC2Us);
    const bool c1Online = pingNode(ICM_NODE_C6_PBUS_HPD, respC1, rttC1Us);
    readSnapshot(s_cliSnap);

    // 3. ICM2 MARRIED Status + VIN Match from user_config.h (Virgin is valid for Tech 2 marriage)
    const bool marriedOk = c2Online
                               ? ((respC2.node_flags & ICM_PING_FLG_AUTH_OK) != 0U)
                               : (((s_cliSnap.statusBits & ICM_TEL_MARRIED_045) != 0U) || (ICM2_DEFAULT_MARRIED != 0));
    const bool vinMatchSnap = (strcmp(s_cliSnap.vin, USER_VEHICLE_VIN) == 0);
    const bool vinMatchC2   = !c2Online || ((respC2.node_flags & ICM_PING_FLG_VIN_MATCH) != 0U);
    const bool marVinOk     = c2Online && vinMatchSnap && vinMatchC2 && (marriedOk || (ICM2_DEFAULT_MARRIED == 0));
    Serial.printf("[SELFTEST] 3. ICM2 Married+VIN  : %s | VIN=%s (cfg=%s) -> %s\n",
                  marriedOk ? "MARRIED" : "VIRGIN (TECH2)",
                  s_cliSnap.vin, USER_VEHICLE_VIN, marVinOk ? "PASS" : "FAIL");
    if (marVinOk) passedChecks++;

    // 4. C6_2 & C6_1 Online, RTT Latency & UART_BRIDGE_BAUD Match (unified with live snapshot)
    const uint32_t portBaud = (g_router && g_router->portA()) ? g_router->portA()->baud() : 0UL;
    const bool liveRxOk = g_router && (g_router->rxPackets() > 0U) && (portBaud == UART_BRIDGE_BAUD);
    const bool c2Live   = c2Online || (s_cliSnap.c2LinkOk && liveRxOk);
    const bool c1Live   = c1Online || (s_cliSnap.c1LinkOk && liveRxOk);
    const uint32_t c2Baud = c2Online ? respC2.uart_baud : (c2Live ? portBaud : 0UL);
    const uint32_t c1Baud = c1Online ? respC1.uart_baud : (c1Live ? portBaud : 0UL);
    const bool baudC2Ok = c2Live && (c2Baud == UART_BRIDGE_BAUD);
    const bool baudC1Ok = c1Live && (c1Baud == UART_BRIDGE_BAUD);
    const bool linksOk  = baudC2Ok && baudC1Ok;
    Serial.printf("[SELFTEST] 4. C6 Links & Baud   : C6_2=%s (%.2fms, %lu bps) | C6_1=%s (%.2fms, %lu bps) -> %s\n",
                  c2Live ? "ONLINE" : "OFFLINE", static_cast<double>(rttC2Us) / 1000.0,
                  static_cast<unsigned long>(c2Baud),
                  c1Live ? "ONLINE" : "OFFLINE", static_cast<double>(rttC1Us) / 1000.0,
                  static_cast<unsigned long>(c1Baud),
                  linksOk ? "PASS" : "FAIL");
    if (linksOk) passedChecks++;

    // 5. DS1339 RTC Valid Time + REG_TRICKLE == 0x00
    const bool rtcValid   = (s_cliSnap.rtcStat == 2U) && (s_cliSnap.rtcYear >= 2024U) &&
                            (!c2Online || ((respC2.node_flags & ICM_PING_FLG_PERIPH_OK) != 0U));
    const bool trickleOff = c2Online && ((respC2.node_flags & ICM_PING_FLG_TRICKLE_ZERO) != 0U) &&
                            (respC2.rtc_trickle_reg == 0x00U);
    const bool rtcOk      = rtcValid && trickleOff;
    Serial.printf("[SELFTEST] 5. DS1339 RTC+Trickle: %04u-%02u-%02u %02d:%02d:%02d stat=%u | REG_TRICKLE=0x%02X -> %s\n",
                  static_cast<unsigned>(s_cliSnap.rtcYear), static_cast<unsigned>(s_cliSnap.rtcMonth),
                  static_cast<unsigned>(s_cliSnap.rtcDay), static_cast<int>(s_cliSnap.rtcHour),
                  static_cast<int>(s_cliSnap.rtcMin), static_cast<int>(s_cliSnap.rtcSec),
                  static_cast<unsigned>(s_cliSnap.rtcStat),
                  static_cast<unsigned>(c2Online ? respC2.rtc_trickle_reg : 0xFFU),
                  rtcOk ? "PASS" : "FAIL");
    if (rtcOk) passedChecks++;

    // 6. SD Mount + Free Space + PSRAM Size
    bool sdMounted = false;
    uint64_t sdTotalB = 0ULL;
    uint64_t sdFreeB  = 0ULL;
    querySdCardInfo(sdMounted, sdTotalB, sdFreeB);
    const uint32_t psramTotalKb = static_cast<uint32_t>(ESP.getPsramSize() / 1024U);
    const uint32_t psramFreeKb  = static_cast<uint32_t>(ESP.getFreePsram() / 1024U);
    const bool sdPsramOk = sdMounted && (sdFreeB >= (2ULL * 1024ULL * 1024ULL)) &&
                           psramFound() && (psramTotalKb > 0UL);
    Serial.printf("[SELFTEST] 6. SD & PSRAM        : SD=%s (%llu/%llu MB free) | PSRAM=%lu KB (%lu KB free) -> %s\n",
                  sdMounted ? "MOUNTED" : "MISSING",
                  static_cast<unsigned long long>(sdFreeB / (1024ULL * 1024ULL)),
                  static_cast<unsigned long long>(sdTotalB / (1024ULL * 1024ULL)),
                  static_cast<unsigned long>(psramTotalKb),
                  static_cast<unsigned long>(psramFreeKb),
                  sdPsramOk ? "PASS" : "FAIL");
    if (sdPsramOk) passedChecks++;

    // 7. 5-Second Synthetic CAN Burst Test (C6_1 -> C6_2 -> S3 -> PSRAM Ring -> SD)
    Serial.println("[SELFTEST] 7. Running 5-second synthetic CAN burst (C6_1 -> C6_2 -> S3)...");
    bool burstOk = false;
    if (c1Online && c2Online && g_router) {
        const uint32_t s3Crc0  = g_router->crcErrors();
        const uint32_t s3Drop0 = g_router->uartDrops() + g_router->seqDrops();
        const uint32_t sdDrop0 = s_cliSnap.sdDrops;
        const uint16_t c2Crc0  = respC2.crc_errors;
        const uint32_t c2Drop0 = respC2.uart_drops;
        const uint16_t c1Crc0  = respC1.crc_errors;
        const uint32_t c1Drop0 = respC1.uart_drops;

        g_synthRxFrames.store(0U, std::memory_order_release);
        if (sdMounted) {
            setSdSelfTestSink(true);
        }

        IcmSynthBurstCtrlPayload sbStart{};
        sbStart.enable           = 1U;
        sbStart.frames_per_batch = ICM_CAN_BATCH_MAX_RECORDS;
        sbStart.interval_ms      = 20U;
        sbStart.duration_ms      = 5000U;
        sbStart.magic            = 0x5354U;
        g_router->send(ICM_NODE_C6_PBUS_HPD, ICM_MSG_SYNTH_BURST_CTRL, ICM_FLAG_HIGH_PRIO,
                       &sbStart, sizeof(sbStart));

        bool aborted = false;
        for (uint16_t step = 0U; step < 250U; step++) {
            if (g_ptMode != PT_OFF || g_slcanOpen) {
                aborted = true;
                break;
            }
            vTaskDelay(pdMS_TO_TICKS(20));
        }

        IcmSynthBurstCtrlPayload sbStop{};
        sbStop.enable = 0U;
        sbStop.magic  = 0x5354U;
        g_router->send(ICM_NODE_C6_PBUS_HPD, ICM_MSG_SYNTH_BURST_CTRL, ICM_FLAG_HIGH_PRIO,
                       &sbStop, sizeof(sbStop));
        vTaskDelay(pdMS_TO_TICKS(150));

        if (sdMounted) {
            setSdSelfTestSink(false);
            vTaskDelay(pdMS_TO_TICKS(60));
        }

        if (!aborted) {
            IcmPingRespPayload postC2{};
            IcmPingRespPayload postC1{};
            uint32_t dummyRtt = 0U;
            const bool postC2Ok = pingNode(ICM_NODE_C6_IBUS_RTC, postC2, dummyRtt);
            const bool postC1Ok = pingNode(ICM_NODE_C6_PBUS_HPD, postC1, dummyRtt);
            readSnapshot(s_cliSnap);

            const uint32_t rxFrames = g_synthRxFrames.load(std::memory_order_acquire);
            const uint32_t dCrc = (g_router->crcErrors() - s3Crc0) +
                                  (postC2Ok ? static_cast<uint32_t>(postC2.crc_errors - c2Crc0) : 0U) +
                                  (postC1Ok ? static_cast<uint32_t>(postC1.crc_errors - c1Crc0) : 0U);
            const uint32_t dSeqDrp = ((g_router->uartDrops() + g_router->seqDrops()) - s3Drop0) +
                                     (postC2Ok ? (postC2.uart_drops - c2Drop0) : 0U) +
                                     (postC1Ok ? (postC1.uart_drops - c1Drop0) : 0U);
            const uint32_t dSdDrp = (s_cliSnap.sdDrops - sdDrop0) + (didSdSelfTestWriteFail() ? 1U : 0U);

            burstOk = postC2Ok && postC1Ok && (rxFrames >= 1000UL) &&
                      (dCrc == 0UL) && (dSeqDrp == 0UL) && (dSdDrp == 0UL);
            Serial.printf("[SELFTEST]    Burst Result      : rx=%lu frames | dCRC=%lu | dUART_DRP=%lu | dSD_DRP=%lu -> %s\n",
                          static_cast<unsigned long>(rxFrames),
                          static_cast<unsigned long>(dCrc),
                          static_cast<unsigned long>(dSeqDrp),
                          static_cast<unsigned long>(dSdDrp),
                          burstOk ? "PASS" : "FAIL");
        }
    } else {
        Serial.println("[SELFTEST]    Burst Result      : C6_1/C6_2 offline -> FAIL");
    }
    if (burstOk) passedChecks++;

    Serial.printf("[SELFTEST] OVERALL: %s (%u/7 checks passed)\n",
                  (passedChecks == 7U) ? "PASS" : "FAIL",
                  static_cast<unsigned>(passedChecks));
    Serial.println("=========================================================\n");
}

void handleLine(const char* s, size_t len, char term) {
    if (len == 0U) {
        if (term == '\r') Serial.write('\r');
        return;
    }

    // Lawicel SLCAN + goCAN / TrionicCANFlasher / SavvyCAN serial commands
    if (len == 1U && s[0] == '\x1B') { g_slcanOpen = false; Serial.write('\r'); return; }
    if (len == 1U && (s[0] == 'O' || s[0] == 'L')) { g_slcanOpen = true; Serial.write('\r'); return; }
    if (len == 1U && s[0] == 'C') { g_slcanOpen = false; Serial.write('\r'); return; }
    if (len == 1U && (s[0] == 'V' || s[0] == 'v')) {
        Serial.print((s[0] == 'V') ? "V1011\r" : "v1011\r");
        return;
    }
    if (len == 1U && s[0] == 'N') { Serial.print("NA123\r"); return; }
    if (len == 1U && s[0] == 'F') { Serial.print("F00\r"); return; }
    if (len == 2U && (s[0] == 'Z' || s[0] == 'W') && (s[1] == '0' || s[1] == '1')) {
        if (s[0] == 'Z') g_slcanTimestamp = (s[1] == '1');
        Serial.write('\r');
        return;
    }
    if (len == 2U && s[0] == 'S' && s[1] >= '0' && s[1] <= '9') {
        if (g_ptMode == PT_PBUS)      g_slcanBus = ICM_BUS_PBUS;
        else if (g_ptMode == PT_IBUS) g_slcanBus = ICM_BUS_IBUS;
        else                          g_slcanBus = (s[1] <= '2') ? ICM_BUS_IBUS : ICM_BUS_PBUS;
        Serial.write('\r');
        return;
    }
    if (len == 5U && s[0] == 's' && isHexStr(s + 1, 4U)) {
        if (g_ptMode == PT_PBUS)      g_slcanBus = ICM_BUS_PBUS;
        else if (g_ptMode == PT_IBUS) g_slcanBus = ICM_BUS_IBUS;
        else                          g_slcanBus = (strncasecmp(s + 1, "0e1c", 4) == 0) ? ICM_BUS_IBUS : ICM_BUS_PBUS;
        Serial.write('\r');
        return;
    }
    if (len == 9U && (s[0] == 'M' || s[0] == 'm') && isHexStr(s + 1, 8U)) {
        Serial.write('\r');
        return;
    }
    if ((s[0] == 't' || s[0] == 'r') && len >= 5U && isHexStr(s + 1, 3U) && s[4] >= '0' && s[4] <= '8') {
        const uint8_t dlc = static_cast<uint8_t>(s[4] - '0');
        const bool isRtr  = (s[0] == 'r');
        const bool dataOk = isRtr || (len >= static_cast<size_t>(5U + dlc * 2U) && (dlc == 0U || isHexStr(s + 5, dlc * 2U)));
        if (dataOk) {
            char idHex[4] = { s[1], s[2], s[3], '\0' };
            const uint8_t txBus = activeTxBus();
            IcmCanFramePayload f{};
            f.bus_id      = txBus;
            f.frame_flags = static_cast<uint8_t>(ICM_CAN_FLAG_SLCAN_INJ) |
                            (isRtr ? static_cast<uint8_t>(ICM_CAN_FLAG_RTR) : 0U);
            f.can_id      = static_cast<uint16_t>(strtoul(idHex, nullptr, 16) & 0x7FFU);
            f.ts_ms       = millis();
            f.dlc         = dlc;
            if (!isRtr) {
                for (uint8_t i = 0; i < dlc; i++) {
                    char bStr[3] = { s[5 + i * 2], s[6 + i * 2], '\0' };
                    f.data[i] = static_cast<uint8_t>(strtoul(bStr, nullptr, 16));
                }
            }
            if (g_router && !flasherBusSessionActive()) {   // SD flasher owns the bus during a session
                const uint8_t dst = (txBus == ICM_BUS_IBUS) ? ICM_NODE_C6_IBUS_RTC : ICM_NODE_C6_PBUS_HPD;
                g_router->send(dst, ICM_MSG_CAN_FRAME, ICM_FLAG_HIGH_PRIO, &f, sizeof(f));
            }
            g_ptTxFrames = g_ptTxFrames + 1U;
            Serial.print("z\r");
            return;
        }
    }

    // Strict Flash-Safe / Passthrough isolation: suppress ALL debug/CLI text output when passthrough active
    if (g_slcanOpen || g_ptMode != PT_OFF) return;

    if (strcmp(s, "?") == 0 || strcasecmp(s, "help") == 0) {
        Serial.println("\n--- Saab 9-3 ICM2 S3 Master CLI + SLCan ---");
        Serial.println("  status                  : 3-board link, telemetry, SD & O-Bus status");
        Serial.println("  busdiag                 : Compact UART, TH8056, I-Bus, P-Bus & SID-HPD diagnostics");
        Serial.println("  save                    : Flush & sync /logs/ SD files immediately");
        Serial.println("  snoop                   : Toggle live CAN monitor");
        Serial.println("  scan                    : Run GoCAN $A9 DTC scan on P-Bus + I-Bus");
        Serial.println("  clear                   : Run GoCAN $04 DTC clear (RPM == 0)");
        Serial.println("  rtc YYYY-MM-DD HH:MM:SS : Set DS1339 RTC & sync BCM (0x670)");
        Serial.println("  sid [next|clear]        : Show SID-HPD state / step page / CLEAR warning");
        Serial.println("  immo                    : Run 5-vector KEEYSEED.csv cipher self-test");
        Serial.println("  testmode [on|off]       : Toggle/set local UI Gauge Test Mode (zero CAN/UART TX)");
        Serial.println("  testcrc [n]             : Inject n simulated S3 UART CRC error(s) (default 1)");
        Serial.println("  testerr <text>          : Trigger ERR debug toast & log entry");
        Serial.println("  selftest                : Run full 3-MCU bench integration & watermark suite");
        Serial.println("  tech2                   : Reboot S3 into ESP32 Tech 2 Mode (SD /tech2/)");
        Serial.println("  flasher [test|tptest|scan|verify <n>|run <mode> <n>|status|abort] : SD /FLASHER/ manager");
    } else if (strcasecmp(s, "flasher") == 0 || strncasecmp(s, "flasher ", 8) == 0) {
        flasherCliCommand(s + 7, Serial);
    } else if (strcasecmp(s, "tech2") == 0) {
        requestSdFlush();
        Serial.println("[BOOT] Flushing SD & switching to ESP32 Tech 2 Mode...");
        delay(100);
        requestTech2Reboot();
    } else if (strcasecmp(s, "testmode") == 0) {
        const bool on = toggleGaugeTestMode();
        if (g_taskHandleUi) xTaskNotifyGive(g_taskHandleUi);
        Serial.printf("[TESTMODE] Gauge Test Mode %s\n", on ? "ON" : "OFF");
    } else if (strcasecmp(s, "testmode on") == 0) {
        setGaugeTestMode(true);
        if (g_taskHandleUi) xTaskNotifyGive(g_taskHandleUi);
        Serial.println("[TESTMODE] Gauge Test Mode ON");
    } else if (strcasecmp(s, "testmode off") == 0) {
        setGaugeTestMode(false);
        if (g_taskHandleUi) xTaskNotifyGive(g_taskHandleUi);
        Serial.println("[TESTMODE] Gauge Test Mode OFF");
    } else if (strcasecmp(s, "testerr") == 0 || strncasecmp(s, "testerr ", 8) == 0) {
        const char* msg = (strncasecmp(s, "testerr ", 8) == 0 && s[8] != '\0') ? (s + 8) : "CLI TEST";
        icm2_notify_error(ERR_SRC_DEBUG, 0xDEB0U, msg, true);
        Serial.printf("[TEST] Triggered ERR toast & ring entry: \"%s\"\n", msg);
    } else if (strcasecmp(s, "testcrc") == 0 || strncasecmp(s, "testcrc ", 8) == 0) {
        uint32_t cnt = 1U;
        if (strncasecmp(s, "testcrc ", 8) == 0) {
            const long parsed = strtol(s + 8, nullptr, 10);
            if (parsed > 0L && parsed <= 1000L) {
                cnt = static_cast<uint32_t>(parsed);
            }
        }
        injectSimCrcError(cnt);
        Serial.printf("[TEST] Injected +%lu simulated S3 UART CRC error(s) -> ERR alert (sim_tot=%lu)\n",
                      static_cast<unsigned long>(cnt),
                      static_cast<unsigned long>(getSimCrcErrors()));
    } else if (strcasecmp(s, "selftest") == 0) {
        runSelfTest();
    } else if (strcasecmp(s, "status") == 0) {
        printStatus();
    } else if (strcasecmp(s, "busdiag") == 0) {
        printBusDiag();
    } else if (strcasecmp(s, "save") == 0) {
        requestSdFlush();
        Serial.println("[SD] Flush requested");
    } else if (strcasecmp(s, "snoop") == 0) {
        g_humanSnoop = !g_humanSnoop;
        Serial.printf("[USB] Snoop %s\n", g_humanSnoop ? "ON" : "OFF");
    } else if (strcasecmp(s, "scan") == 0) {
        UiOutboundCmd cmd{};
        cmd.type = UI_CMD_DIAG_CMD;
        cmd.data.diagCmd.cmd         = ICM_DIAG_SCAN_ALL;
        cmd.data.diagCmd.bus_mask    = 0x03U;
        cmd.data.diagCmd.status_mask = 0x1AU;
        pushUiCommand(cmd);
        Serial.println("[GOCAN] Queued P-Bus + I-Bus $A9 DTC scan");
    } else if (strcasecmp(s, "clear") == 0) {
        UiOutboundCmd cmd{};
        cmd.type = UI_CMD_DIAG_CMD;
        cmd.data.diagCmd.cmd         = ICM_DIAG_CLEAR_ALL;
        cmd.data.diagCmd.bus_mask    = 0x03U;
        cmd.data.diagCmd.status_mask = 0x00U;
        pushUiCommand(cmd);
        Serial.println("[GOCAN] Queued P-Bus + I-Bus $04 DTC clear");
    } else if (strcasecmp(s, "sid") == 0) {
        readSnapshot(s_cliSnap);
        Serial.printf("[SIDHPD] Page=%u (%s) Icon=%u Warns=%u\n",
                      static_cast<unsigned>(s_cliSnap.sidPage), s_cliSnap.sidSummary,
                      static_cast<unsigned>(s_cliSnap.sidIconId), static_cast<unsigned>(s_cliSnap.sidWarnCount));
    } else if (strcasecmp(s, "sid next") == 0) {
        UiOutboundCmd cmd{};
        cmd.type = UI_CMD_SID_ACTION;
        cmd.data.sidAct.action = SID_ACT_NEXT_PAGE;
        pushUiCommand(cmd);
        Serial.println("[SIDHPD] Stepped to next SID page");
    } else if (strcasecmp(s, "sid clear") == 0) {
        UiOutboundCmd cmd{};
        cmd.type = UI_CMD_SID_ACTION;
        cmd.data.sidAct.action = SID_ACT_CLEAR;
        pushUiCommand(cmd);
        Serial.println("[SIDHPD] Queued CLEAR action");
    } else if (strcasecmp(s, "immo") == 0) {
        uint8_t passed = 0;
        const bool ok = icm_t8_immo_self_test(&passed);
        Serial.printf("[IMMO] KEEYSEED 5-vector self-test: %u/5 (%s)\n",
                      static_cast<unsigned>(passed), ok ? "PASS" : "FAIL");
    } else if (strncasecmp(s, "rtc ", 4) == 0) {
        int yr = 0, mo = 0, da = 0, hr = 0, mi = 0, se = 0;
        if (sscanf(s + 4, "%d-%d-%d %d:%d:%d", &yr, &mo, &da, &hr, &mi, &se) == 6) {
            UiOutboundCmd cmd{};
            cmd.type = UI_CMD_RTC_SET;
            cmd.data.rtcSet.year          = static_cast<uint16_t>(yr);
            cmd.data.rtcSet.month         = static_cast<uint8_t>(mo);
            cmd.data.rtcSet.day           = static_cast<uint8_t>(da);
            cmd.data.rtcSet.hour          = static_cast<uint8_t>(hr);
            cmd.data.rtcSet.minute        = static_cast<uint8_t>(mi);
            cmd.data.rtcSet.second        = static_cast<uint8_t>(se);
            cmd.data.rtcSet.sync_bcm_0x670 = 1U;
            pushUiCommand(cmd);
            Serial.printf("[RTC] Queued set -> %04d-%02d-%02d %02d:%02d:%02d\n", yr, mo, da, hr, mi, se);
        } else {
            Serial.println("[RTC] Usage: rtc YYYY-MM-DD HH:MM:SS");
        }
    }
}

} // namespace

void initUsbSlcanCli(IcmRouter* router) {
    g_router = router;
}

void usbSlcanOnPingResp(uint8_t srcNode, const IcmPingRespPayload& resp) {
    const uint32_t nowUs = micros();
    portENTER_CRITICAL(&g_pingMux);
    if (srcNode == ICM_NODE_C6_IBUS_RTC &&
        resp.ping_seq == g_c2PingExpectSeq.load(std::memory_order_acquire)) {
        g_c2PingResp = resp;
        g_c2PingRttUs.store(nowUs - resp.echo_tx_us, std::memory_order_relaxed);
        g_c2PingGot.store(true, std::memory_order_release);
    } else if (srcNode == ICM_NODE_C6_PBUS_HPD &&
               resp.ping_seq == g_c1PingExpectSeq.load(std::memory_order_acquire)) {
        g_c1PingResp = resp;
        g_c1PingRttUs.store(nowUs - resp.echo_tx_us, std::memory_order_relaxed);
        g_c1PingGot.store(true, std::memory_order_release);
    }
    portEXIT_CRITICAL(&g_pingMux);
}

void usbSlcanOnBusDiag(uint8_t srcNode, const IcmBusDiagPayload& diag) {
    portENTER_CRITICAL(&g_busDiagMux);
    if (srcNode == ICM_NODE_C6_IBUS_RTC) {
        g_c2BusDiagRx = diag;
        g_c2BusDiagGot.store(true, std::memory_order_release);
    } else if (srcNode == ICM_NODE_C6_PBUS_HPD) {
        g_c1BusDiagRx = diag;
        g_c1BusDiagGot.store(true, std::memory_order_release);
    }
    portEXIT_CRITICAL(&g_busDiagMux);
}

void usbSlcanOnSynthFrame(uint16_t count) {
    g_synthRxFrames.fetch_add(count, std::memory_order_relaxed);
}

void setUsbPassthroughMode(UsbPassthroughMode mode) {
    g_ptMode = mode;
    if (mode == PT_OFF) {
        // STOP: halt USB<->CAN forwarding immediately (rxBusMatches()/TX paths gate on g_slcanOpen
        // and g_ptMode), keep the last RX/TX counters visible on the STOPPED panel, and ask the
        // CLI task to flush its buffers (non-blocking, never waits on the USB host).
        g_slcanOpen = false;
        g_ptFlushReq.store(true, std::memory_order_release);
    } else {
        g_humanSnoop = false;
        g_ptTxFrames = 0;
        g_ptRxFrames = 0;
        g_slcanBus   = (mode == PT_IBUS) ? ICM_BUS_IBUS : ICM_BUS_PBUS;
    }
}

UsbPassthroughMode getUsbPassthroughMode() {
    return g_ptMode;
}

void getUsbPassthroughStats(bool& channelOpen, uint32_t& txFrames, uint32_t& rxFrames) {
    channelOpen = g_slcanOpen;
    txFrames    = g_ptTxFrames;
    rxFrames    = g_ptRxFrames;
}

bool isUsbCanStreamActive() {
    return g_slcanOpen || (g_humanSnoop && g_ptMode == PT_OFF);
}

bool isUsbPbusStreamWanted() {
    if (g_ptMode != PT_OFF) {
        return g_slcanOpen && (g_ptMode == PT_PBUS || g_ptMode == PT_DUAL);
    }
    return (g_slcanOpen && g_slcanBus == ICM_BUS_PBUS) || g_humanSnoop;
}

bool isUsbIbusStreamWanted() {
    if (g_ptMode != PT_OFF) {
        return g_slcanOpen && (g_ptMode == PT_IBUS || g_ptMode == PT_DUAL);
    }
    return (g_slcanOpen && g_slcanBus == ICM_BUS_IBUS) || g_humanSnoop;
}

bool isFlashSafeActive() {
    return g_ptMode != PT_OFF;
}

void usbSlcanOnCanRecord(const CanLogRecord& rec) {
    if ((rec.flags & (ICM_CAN_FLAG_SLCAN_INJ | ICM_CAN_FLAG_SYNTH_TEST)) != 0U) return;
    if (canLogFilterAppliesToUsb() && !canLogFilterAllows(rec.bus_id, rec.can_id)) return;

    if (g_slcanOpen && rxBusMatches(rec.bus_id)) {
        static const char kHex[17] = "0123456789ABCDEF";
        char out[32];
        size_t pos = 0;
        out[pos++] = 't';
        out[pos++] = kHex[(rec.can_id >> 8) & 0x0FU];
        out[pos++] = kHex[(rec.can_id >> 4) & 0x0FU];
        out[pos++] = kHex[rec.can_id & 0x0FU];
        const uint8_t n = (rec.dlc > 8U) ? 8U : rec.dlc;
        out[pos++] = static_cast<char>('0' + n);
        for (uint8_t i = 0; i < n; i++) {
            out[pos++] = kHex[(rec.data[i] >> 4) & 0x0FU];
            out[pos++] = kHex[rec.data[i] & 0x0FU];
        }
        if (g_slcanTimestamp) {
            const uint16_t ts = static_cast<uint16_t>(rec.ts_ms % 60000UL);
            out[pos++] = kHex[(ts >> 12) & 0x0FU];
            out[pos++] = kHex[(ts >> 8) & 0x0FU];
            out[pos++] = kHex[(ts >> 4) & 0x0FU];
            out[pos++] = kHex[ts & 0x0FU];
        }
        out[pos++] = '\r';
        Serial.write(reinterpret_cast<const uint8_t*>(out), pos);
        g_ptRxFrames = g_ptRxFrames + 1U;
        return;
    }

    if (g_humanSnoop && !g_slcanOpen && g_ptMode == PT_OFF) {
        char hex[18];
        const uint8_t n = (rec.dlc > 8U) ? 8U : rec.dlc;
        for (uint8_t i = 0; i < n; i++) {
            snprintf(&hex[i * 2U], 3U, "%02X", rec.data[i]);
        }
        hex[n * 2U] = '\0';
        Serial.printf("[%lu] %c 0x%03X %s\n",
                      static_cast<unsigned long>(rec.ts_ms),
                      (rec.bus_id == ICM_BUS_IBUS) ? 'I' : 'P',
                      static_cast<unsigned>(rec.can_id),
                      hex);
    }
}

void taskUsbSlcanCli(void* param) {
    (void)param;
    char line[72];
    size_t idx = 0;

    while (true) {
        if (g_ptFlushReq.exchange(false, std::memory_order_acq_rel)) {
            idx = 0;   // discard any half-received SLCAN command
            for (int n = 0; n < 4096 && Serial.available() > 0; n++) {
                (void)Serial.read();
            }
        }
        while (Serial.available() > 0) {
            char c = static_cast<char>(Serial.read());
            if (c == '\r' || c == '\n') {
                line[idx] = '\0';
                handleLine(line, idx, c);
                idx = 0;
            } else if (idx < (sizeof(line) - 1U)) {
                line[idx++] = c;
            }
        }
        vTaskDelay(pdMS_TO_TICKS(g_ptMode != PT_OFF ? 1 : 2));
    }
}
