// =============================================================================
// saab_diag_engine.cpp - Native Saab Tech 2 Engine (SaabDiagVM + /saab_diag/)
// =============================================================================
#include "saab_diag_engine.h"

#include <SD.h>
#include <atomic>
#include <esp_attr.h>
#include <esp_heap_caps.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/semphr.h>
#include <freertos/task.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <time.h>

#include "../boot_handoff.h"
#include "../build_profile.h"
#include "../sec_vault.h"
#include "../display_hw.h"
#include "../dtc_decoder.h"
#include "../flasher/flasher_engine.h"
#include "../flasher/flasher_security.h"
#include "../flasher/flasher_transport.h"
#include "../games/game_boot.h"
#include "../icm2_coexist.h"
#include "../icm2_ui.h"
#include "../sd_logger.h"
#include "../usb_slcan_cli.h"

namespace {

// ---- Ticket namespace & queue depths ----------------------------------------
constexpr uint32_t kSaabDiagTicketBase      = 0xD2000000UL;
constexpr uint32_t kSaabDiagTicketMask      = 0xFF000000UL;
constexpr size_t   kCanRxQueueDepth         = 96U;
constexpr size_t   kUartTxQueueDepth        = 32U;
constexpr size_t   kCmdQueueDepth           = 16U;
constexpr uint32_t kSwcanExtAwakeWindowMs   = 1500UL;
constexpr uint32_t kSwcanWakeHoldoffMs      = 2500UL;

struct SaabDiagUartPkt {
    uint8_t dst;
    uint8_t msgType;
    uint8_t len;
    uint8_t payload[20];
};
static_assert(sizeof(IcmCanFramePayload) <= 20U, "SaabDiagUartPkt too small");
static_assert(sizeof(IcmCanBitratePayload) <= 20U, "SaabDiagUartPkt too small");

struct SaabDiagCanFrame {
    uint16_t canId;
    uint8_t  dlc;
    uint8_t  data[8];
};

struct SaabDiagTxAckItem {
    uint32_t ticket;
    uint8_t  ok;
};

enum SaabDiagCmdType : uint8_t {
    SD_CMD_LOAD_MANIFEST = 1,
    SD_CMD_AUTO_DETECT,
    SD_CMD_OPEN_MODULE,
    SD_CMD_CLOSE_MODULE,
    SD_CMD_READ_IDENT,
    SD_CMD_READ_DTCS,
    SD_CMD_CLEAR_DTCS,
    SD_CMD_POLL_PIDS,
    SD_CMD_ACTUATOR,
    SD_CMD_RELEASE_ACTUATOR,
    SD_CMD_READ_CFG3B,
    SD_CMD_WRITE_CFG3B,
    SD_CMD_EXIT_SESSION,
    SD_CMD_SEC_READ_MASKS,
    SD_CMD_SEC_WRITE_MASKS,
    SD_CMD_SEC_SYNC_VIN,
    SD_CMD_SEC_SYNC_VIN_MASK,
    SD_CMD_SEC_SYNC_MIU_ODO,
    SD_CMD_SEC_IMMO_PROBE,
    SD_CMD_SEC_MARRY_ECM,
    SD_CMD_SEC_MARRY_VIRGIN_CIM,
    SD_CMD_SEC_SCL_PAIR,
    SD_CMD_SEC_SAS_CAL,
    SD_CMD_SEC_READ_KEYS,
    SD_CMD_SEC_AUTH_PIN,
    SD_CMD_SEC_ERASE_KEYS,
    SD_CMD_SEC_KWIZ_START,
    SD_CMD_SEC_KWIZ_PROG,
    SD_CMD_SEC_KWIZ_NEXT,
    SD_CMD_SEC_KWIZ_FINISH,
    SD_CMD_SEC_SYNC_KEYS_T8,
    SD_CMD_SEC_SCAN_EEP,
    SD_CMD_SEC_LOAD_EEP,
    SD_CMD_SEC_DUMP_SHADOW23,
    SD_CMD_SEC_SAVE_VIRGIN,
    SD_CMD_SEC_INCAR_BACKUP23,
    SD_CMD_SEC_INCAR_RELEASE,
};

struct SaabDiagCmd {
    SaabDiagCmdType type;
    int16_t         idx;
    uint8_t         argA;
    uint8_t         argB;
    bool            flag;
    uint8_t         extra[6];
    char            vinHint[18];
};

// ---- PSRAM ArduinoJson v7 allocator (keeps internal DRAM unfragmented) ------
class SaabDiagPsramAllocator : public ArduinoJson::Allocator {
public:
    void* allocate(size_t size) override {
        void* p = heap_caps_malloc(size, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        return p ? p : heap_caps_malloc(size, MALLOC_CAP_8BIT);
    }
    void deallocate(void* ptr) override {
        heap_caps_free(ptr);
    }
    void* reallocate(void* ptr, size_t new_size) override {
        void* p = heap_caps_realloc(ptr, new_size, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        return p ? p : heap_caps_realloc(ptr, new_size, MALLOC_CAP_8BIT);
    }
};

SaabDiagPsramAllocator s_psramAlloc;

// ---- Cross-core atomic bus/session state ------------------------------------
std::atomic<bool>            g_sessionActive{false};
std::atomic<uint8_t>         g_activeBusMask{0U};     // bit0=PBUS, bit1=IBUS
std::atomic<bool>            g_wantIbusBroadcastVin{false};
std::atomic<uint32_t>        g_lastExtIbusRxMs{0U};
std::atomic<uint32_t>        g_stateSeq{1U};
std::atomic<QueueHandle_t>   g_uartTxQ{nullptr};
std::atomic<QueueHandle_t>   g_txAckQ{nullptr};
std::atomic<QueueHandle_t>   g_bitrateReplyQ{nullptr};
std::atomic<QueueHandle_t>   g_pbusRxQ{nullptr};
std::atomic<QueueHandle_t>   g_ibusRxQ{nullptr};
std::atomic<QueueHandle_t>   g_cmdQ{nullptr};
SemaphoreHandle_t            g_stateMux = nullptr;
TaskHandle_t                 g_workerTask = nullptr;

portMUX_TYPE                 g_liveVinMux = portMUX_INITIALIZER_UNLOCKED;
char                         g_liveIbusVin[18] = "";
bool                         g_have690 = false;
bool                         g_have700 = false;
char                         g_stageVin690_700[18] = "";
uint32_t                     g_liveIbusVinRxMs = 0U;

void clearLiveBroadcastVin() {
    portENTER_CRITICAL(&g_liveVinMux);
    memset(g_liveIbusVin, 0, sizeof(g_liveIbusVin));
    memset(g_stageVin690_700, 0, sizeof(g_stageVin690_700));
    g_have690 = false;
    g_have700 = false;
    g_liveIbusVinRxMs = 0U;
    portEXIT_CRITICAL(&g_liveVinMux);
}

bool readRecentBroadcastVin(char outVin[18], uint32_t maxAgeMs = 8000UL) {
    bool ok = false;
    const uint32_t now = millis();
    portENTER_CRITICAL(&g_liveVinMux);
    if (g_liveIbusVin[0] != '\0' && g_liveIbusVinRxMs != 0U &&
        (now - g_liveIbusVinRxMs) <= maxAgeMs) {
        memcpy(outVin, g_liveIbusVin, 18U);
        ok = true;
    }
    portEXIT_CRITICAL(&g_liveVinMux);
    return ok;
}

// =============================================================================
// Persistent Append-Only Master SD Log (/SAAB_DIAG/saab_diag_master.txt)
// =============================================================================
constexpr const char* kSaabDiagMasterLogDir  = "/SAAB_DIAG";
constexpr const char* kSaabDiagMasterLogPath = "/SAAB_DIAG/saab_diag_master.txt";

const char* masterBusLabel(SaabDiag::BusType bus) {
    switch (bus) {
        case SaabDiag::BusType::PBUS_500K:  return "P-BUS";
        case SaabDiag::BusType::IBUS_33K3:  return "I-BUS";
        case SaabDiag::BusType::KLINE_PIN7: return "K-LINE(P7)";
        case SaabDiag::BusType::KLINE_PIN8: return "K-LINE(P8)";
        default:                            return "SYS";
    }
}

void formatHexCompact(const uint8_t* bytes, size_t len, size_t maxBytes, char* out, size_t cap) {
    if (!out || cap == 0U) return;
    out[0] = '\0';
    if (!bytes || len == 0U) {
        strncpy(out, "-", cap - 1U);
        out[cap - 1U] = '\0';
        return;
    }
    const size_t n = (len > maxBytes) ? maxBytes : len;
    size_t pos = 0U;
    for (size_t i = 0U; i < n && (pos + 4U) < cap; ++i) {
        pos += static_cast<size_t>(snprintf(out + pos, cap - pos, "%s%02X", (i > 0U) ? " " : "", bytes[i]));
    }
    if (len > maxBytes && (pos + 4U) < cap) {
        snprintf(out + pos, cap - pos, "..");
    }
}

struct DiagLogScratch {
    VehicleStateSnapshot snap;
    char                 ts[44];
    char                 txHex[64];
    char                 rxHex[72];
    char                 idBuf[28];
    char                 line[320];
};
EXT_RAM_BSS_ATTR DiagLogScratch s_logScratch;

bool saabDiagEnsureSdMounted() {
    if (isSdHeldByUsbMsc()) {
        return false;
    }
    if (sa::sdReady()) {
        Spi2Guard guard(true);
        if (SD.cardType() != CARD_NONE) {
            return true;
        }
        SD.end();
    } else if (g_displayHw.spriteReady()) {
        (void)sa::initHardware(true);
        if (sa::sdReady()) {
            Spi2Guard guard(true);
            if (SD.cardType() != CARD_NONE) {
                return true;
            }
        }
    }
    return sdEnsureMounted();
}

void formatWallClockStamp(char* out, size_t cap) {
    const uint32_t upMs = millis();
    readSnapshot(s_logScratch.snap);
    const VehicleStateSnapshot& snap = s_logScratch.snap;
    if (snap.rtcYear >= 2024U && snap.rtcMonth >= 1U && snap.rtcMonth <= 12U &&
        snap.rtcDay >= 1U && snap.rtcDay <= 31U && snap.rtcHour >= 0 && snap.rtcMin >= 0) {
        snprintf(out, cap, "%04u-%02u-%02u %02d:%02d:00 (+%lums)",
                 static_cast<unsigned>(snap.rtcYear),
                 static_cast<unsigned>(snap.rtcMonth),
                 static_cast<unsigned>(snap.rtcDay),
                 static_cast<int>(snap.rtcHour),
                 static_cast<int>(snap.rtcMin),
                 static_cast<unsigned long>(upMs));
        return;
    }
    time_t nowSec = time(nullptr);
    struct tm tmv{};
    if (nowSec > 1700000000 && gmtime_r(&nowSec, &tmv) != nullptr && (tmv.tm_year + 1900) >= 2024) {
        snprintf(out, cap, "%04d-%02d-%02d %02d:%02d:%02d (+%lums)",
                 tmv.tm_year + 1900, tmv.tm_mon + 1, tmv.tm_mday,
                 tmv.tm_hour, tmv.tm_min, tmv.tm_sec,
                 static_cast<unsigned long>(upMs));
        return;
    }
    snprintf(out, cap, "0000-00-00 --:--:-- (+%lums)", static_cast<unsigned long>(upMs));
}

void appendMasterDiagLog(const char*       action,
                         SaabDiag::BusType bus,
                         uint16_t          txId,
                         uint16_t          rxId,
                         const uint8_t*    txBytes,
                         size_t            txLen,
                         const uint8_t*    rxBytes,
                         size_t            rxLen,
                         bool              ok,
                         const char*       summary) {
    if (isSdHeldByUsbMsc() || !saabDiagEnsureSdMounted()) return;

    formatWallClockStamp(s_logScratch.ts, sizeof(s_logScratch.ts));
    formatHexCompact(txBytes, txLen, 18U, s_logScratch.txHex, sizeof(s_logScratch.txHex));
    formatHexCompact(rxBytes, rxLen, 20U, s_logScratch.rxHex, sizeof(s_logScratch.rxHex));
    if (txId != 0U || rxId != 0U) {
        snprintf(s_logScratch.idBuf, sizeof(s_logScratch.idBuf), "TX:0x%03X RX:0x%03X",
                 static_cast<unsigned>(txId), static_cast<unsigned>(rxId));
    } else {
        snprintf(s_logScratch.idBuf, sizeof(s_logScratch.idBuf), "TX:--- RX:---");
    }

    const int n = snprintf(s_logScratch.line, sizeof(s_logScratch.line),
                           "%s | %-15s | %-10s | %-17s | CMD[%s] | RX[%s] | %s: %s\n",
                           s_logScratch.ts,
                           action ? action : "EVENT",
                           masterBusLabel(bus),
                           s_logScratch.idBuf,
                           s_logScratch.txHex,
                           s_logScratch.rxHex,
                           ok ? "OK" : "FAIL",
                           (summary && summary[0]) ? summary : "-");
    if (n <= 0) return;

    Spi2Guard guard(true);
    if (!SD.exists(kSaabDiagMasterLogDir)) {
        SD.mkdir(kSaabDiagMasterLogDir);
    }
    File f = SD.open(kSaabDiagMasterLogPath, FILE_APPEND);
    if (!f) {
        f = SD.open(kSaabDiagMasterLogPath, FILE_WRITE);
    }
    if (f) {
        const size_t wrLen = static_cast<size_t>(
            (n < static_cast<int>(sizeof(s_logScratch.line))) ? n : (sizeof(s_logScratch.line) - 1));
        f.write(reinterpret_cast<const uint8_t*>(s_logScratch.line), wrLen);
        f.flush();
        f.close();
    }
}

void saabDiagVmTraceHook(const char*       action,
                         SaabDiag::BusType bus,
                         uint16_t          txId,
                         uint16_t          rxId,
                         const uint8_t*    txBytes,
                         size_t            txLen,
                         const uint8_t*    rxBytes,
                         size_t            rxLen,
                         bool              ok,
                         const char*       summary) {
    appendMasterDiagLog(action, bus, txId, rxId, txBytes, txLen, rxBytes, rxLen, ok, summary);
}

void sdCopyStr(char* dst, size_t cap, const char* src) {
    if (!dst || cap == 0U) return;
    strncpy(dst, src ? src : "", cap - 1U);
    dst[cap - 1U] = '\0';
}

QueueHandle_t ensureQueue(std::atomic<QueueHandle_t>& slot, UBaseType_t depth, UBaseType_t itemSize) {
    QueueHandle_t q = slot.load(std::memory_order_acquire);
    if (q) return q;
    QueueHandle_t created = xQueueCreate(depth, itemSize);
    if (!created) return nullptr;
    QueueHandle_t expected = nullptr;
    if (!slot.compare_exchange_strong(expected, created, std::memory_order_acq_rel)) {
        vQueueDelete(created);
        return expected;
    }
    return created;
}

uint8_t nodeForBusId(uint8_t busId) {
    return (busId == ICM_BUS_IBUS) ? static_cast<uint8_t>(ICM_NODE_C6_IBUS_RTC)
                                   : static_cast<uint8_t>(ICM_NODE_C6_PBUS_HPD);
}

void activateBusSessionAndSettle(uint8_t busMask) {
    const bool wasActive = g_sessionActive.exchange(true, std::memory_order_acq_rel);
    g_activeBusMask.fetch_or(busMask, std::memory_order_acq_rel);
    if (!wasActive) {
        // Give Core 0 taskUartRxTx time to wake any sleeping C6 link and broadcast ICM_HB_FLG_FLASH_SAFE
        vTaskDelay(pdMS_TO_TICKS(30));
    }
}

// ---- Clean-Room Service $27 SecurityAccess -> SecVault::calcSeedKey ---
// Ground-truth mappings extracted from all 193 entries of t3apps.dwn ecu_channel_t[] @ 0x05D28FE
// Opaque GMLAN $27 algorithm IDs resolved strictly from /SECURITY/sec_vault.bin
SaabDiag::VehicleEra currentDetectedEraForSas();
void notifyWorkspaceSecDeny(const char* msg);

uint16_t resolveModuleSasAlgo(const char* moduleId, uint8_t accessLevel) {
    if (!moduleId || !moduleId[0]) return 0xFF00U;
    const SaabDiag::VehicleEra era = currentDetectedEraForSas();

    if (strstr(moduleId, "_cim_") != nullptr) {
        return (accessLevel == 0xFBU) ? 0x0361U : 0x0365U; // All NG 9-3 M16C CIMs (0x241 / 0x245) = 0x0365
    }
    if (strstr(moduleId, "_bcm_") != nullptr) return 0x0361U;
    if (strstr(moduleId, "_tcs_") != nullptr || strstr(moduleId, "_esp_") != nullptr) {
        return 0xFF01U; // Opaque GMLAN $27 algorithm IDs resolved strictly from /SECURITY/sec_vault.bin
    }
    if (strstr(moduleId, "_ecm_") != nullptr ||
        strstr(moduleId, "_ddm_") != nullptr ||
        strstr(moduleId, "_pdm_") != nullptr ||
        strstr(moduleId, "_rldm_") != nullptr ||
        strstr(moduleId, "_rrdm_") != nullptr ||
        strstr(moduleId, "_scm_") != nullptr) {
        return 0x0339U;
    }
    if (strstr(moduleId, "_miu_") != nullptr) {
        // ecu_channel_t[120] + SAS.bin golden vector: 2003-2006 MOST MIU uses 0x0374; 2007-2011 MIU uses 0x0398
        return (era == SaabDiag::VehicleEra::NG93_MOST_03_06) ? 0x0374U : 0x0398U;
    }
    if (strstr(moduleId, "_tcm_") != nullptr) return 0x032FU;
    if (strstr(moduleId, "_twice_") != nullptr || strstr(moduleId, "_scl_") != nullptr) return 0x0367U;
    if (strstr(moduleId, "_acm_") != nullptr) return 0x0366U;
    if (strstr(moduleId, "_ehu_") != nullptr) {
        // ecu_channel_t[23..27] 2003-2006 MOST EHU uses 0x03A6; [28..34] 2007+ EHU uses 0x0360
        return (era == SaabDiag::VehicleEra::NG93_MOST_03_06) ? 0x03A6U : 0x0360U;
    }
    if (strstr(moduleId, "_uhp_") != nullptr ||
        strstr(moduleId, "_dab_") != nullptr ||
        strstr(moduleId, "icm_pbus") != nullptr) {
        return 0x0360U;
    }
    if (strstr(moduleId, "_amp1_") != nullptr || strstr(moduleId, "_cdc_") != nullptr || strstr(moduleId, "_phm_") != nullptr) {
        return 0x0362U;
    }
    if (strstr(moduleId, "_amp2_") != nullptr || strstr(moduleId, "_media_") != nullptr) {
        return 0x0364U;
    }
    if (strstr(moduleId, "_rdcm_") != nullptr) return 0x03D9U;

    uint16_t byName = 0U;
    if (flasherResolveSasAlgoByName(moduleId, byName)) {
        return byName;
    }
    return 0xFF00U;       return 0xFF00U;
}

bool saabDiagComputeSecurityKey(const char*    moduleId,
                                uint8_t        accessLevel,
                                const uint8_t* seed,
                                size_t         seedLen,
                                uint8_t*       keyOut,
                                size_t&        keyOutLen) {
    if (!seed || !keyOut || seedLen != 2U) return false;
    const uint16_t seed16 = static_cast<uint16_t>((static_cast<uint16_t>(seed[0]) << 8U) | seed[1]);
    const uint16_t algoId = resolveModuleSasAlgo(moduleId, accessLevel);
    uint16_t key16 = 0U;
    char vErr[72] = "";
    if (!secVaultCalcSeedKey(seed16, algoId, key16, vErr, sizeof(vErr))) {
        keyOutLen = 0U;
        notifyWorkspaceSecDeny(vErr[0] ? vErr : SEC_VAULT_MISSING_MSG);
        appendMasterDiagLog("SAS_27_DENY", SaabDiag::BusType::UNKNOWN, 0U, 0U, seed, 2U, nullptr, 0U, false,
                            vErr[0] ? vErr : "NO SEC_VAULT.BIN");
        return false;
    }
    keyOut[0] = static_cast<uint8_t>((key16 >> 8U) & 0xFFU);
    keyOut[1] = static_cast<uint8_t>(key16 & 0xFFU);
    keyOutLen = 2U;

    char note[64];
    snprintf(note, sizeof(note), "MOD=%s ALGO=0x%04X SEED=0x%04X->KEY=0x%04X",
             moduleId ? moduleId : "?",
             static_cast<unsigned>(algoId),
             static_cast<unsigned>(seed16),
             static_cast<unsigned>(key16));
    appendMasterDiagLog("SAS_27_SOLVE", SaabDiag::BusType::UNKNOWN, 0U, 0U, seed, 2U, keyOut, 2U, true, note);
    return true;
}

// =============================================================================
// ISaabHal Implementation Over 1 Mbps COBS UART Bridge
// =============================================================================
class SaabCobsHal final : public SaabDiag::ISaabHal {
public:
    uint32_t millisNow() override { return millis(); }

    void delayMs(uint32_t ms) override {
        if (ms == 0U) return;
        vTaskDelay(pdMS_TO_TICKS(ms));
    }

    void delayUs(uint32_t us) override {
        delayMicroseconds(us);
    }

    bool canConfigure(SaabDiag::BusType bus, uint32_t baudRate) override {
        if (bus != SaabDiag::BusType::PBUS_500K && bus != SaabDiag::BusType::IBUS_33K3) {
            return false;
        }
        VehicleStateSnapshot snap{};
        readSnapshot(snap);
        if (isFlashSafeActive() || flasherBusSessionActive() || flasherEngine().isRunning()) {
            return false;
        }
        if (!snap.c2LinkOk) return false;
        if (bus == SaabDiag::BusType::PBUS_500K && !snap.c1LinkOk) return false;

        const uint8_t busId = (bus == SaabDiag::BusType::IBUS_33K3) ? ICM_BUS_IBUS : ICM_BUS_PBUS;
        const uint8_t mask  = (busId == ICM_BUS_IBUS) ? 0x02U : 0x01U;
        activateBusSessionAndSettle(mask);

        // Flush stale RX frames on the target bus before starting a fresh channel
        QueueHandle_t rxQ = (busId == ICM_BUS_IBUS)
                                ? g_ibusRxQ.load(std::memory_order_acquire)
                                : g_pbusRxQ.load(std::memory_order_acquire);
        if (rxQ) xQueueReset(rxQ);

        // Nominal bitrates (500 kbps P-Bus, 33.333 kbps I-Bus) are already active on the C6 nodes;
        // only send an explicit bitrate switch if a non-nominal baud rate (e.g. 83.333 kbps) is requested.
        const uint32_t nominal = (busId == ICM_BUS_IBUS) ? 33333UL : 500000UL;
        if (baudRate != 0UL && baudRate != nominal) {
            return requestBitrateChange(busId, baudRate, false);
        } else if (busId == ICM_BUS_IBUS && swcanHighSpeedSet_) {
            return requestBitrateChange(ICM_BUS_IBUS, 33333UL, true);
        }
        return true;
    }

    bool canSendSwcanWakeup(SaabDiag::BusType bus, uint16_t wakeupId) override {
        // Strictly restrict 12V TH8056 HVWU to 33.333 kbps SW-CAN I-Bus (never pulse on P-Bus shards)
        if (bus != SaabDiag::BusType::IBUS_33K3 || wakeupId == 0U) {
            return false;
        }
        const uint32_t now = millis();
        const uint32_t lastExt = g_lastExtIbusRxMs.load(std::memory_order_acquire);
        const bool ibusLive = (icmS3BusLinkState(ICM_BUS_IBUS) == ICM_LINK_ST_LIVE) ||
                              (lastExt != 0U && (now - lastExt) < kSwcanExtAwakeWindowMs);
        if (ibusLive || (lastHvWakeMs_ != 0U && (now - lastHvWakeMs_) < kSwcanWakeHoldoffMs)) {
            return true;   // I-Bus is already awake -> skip redundant 12V pulse & settle on channel switch
        }
        VehicleStateSnapshot snap{};
        readSnapshot(snap);
        if (!snap.c2LinkOk) return false;

        activateBusSessionAndSettle(0x02U);
        const uint8_t zeroData[8] = {0, 0, 0, 0, 0, 0, 0, 0};
        const uint8_t flags = ICM_CAN_FLAG_SLCAN_INJ |
                              ICM_CAN_FLAG_HV_WAKE |
                              ICM_CAN_FLAG_HV_SKIP_IF_AWAKE |
                              ICM_CAN_FLAG_TX_ACK_REQ;
        const bool ok = transmitTaggedFrame(ICM_BUS_IBUS, wakeupId, zeroData, 8U, flags, 350UL);
        // Broadcast GMLAN functional wakeup/keepalive 0x101 [FE 01 3E ...] and wait 150 ms bus-wake settle
        const uint8_t funcWake[8] = { 0xFE, 0x01, 0x3E, 0x00, 0x00, 0x00, 0x00, 0x00 };
        (void)canSendFrame(SaabDiag::BusType::IBUS_33K3, 0x101U, funcWake, 8U);
        delayMs(150);
        canFlushRx(SaabDiag::BusType::IBUS_33K3);
        const uint32_t doneMs = millis();
        lastHvWakeMs_ = (doneMs != 0U) ? doneMs : 1U;
        char note[52];
        snprintf(note, sizeof(note), "HVWU 0x%03X + 0x101 [FE 01 3E] + 150ms", static_cast<unsigned>(wakeupId));
        appendMasterDiagLog("SWCAN_HVWU", SaabDiag::BusType::IBUS_33K3, wakeupId, 0x101U,
                            funcWake, 3U, nullptr, 0U, ok, note);
        return ok;
    }

    bool canSendFrame(SaabDiag::BusType bus, uint16_t canId, const uint8_t data[8], uint8_t dlc = 8) override {
        if (bus != SaabDiag::BusType::PBUS_500K && bus != SaabDiag::BusType::IBUS_33K3) {
            return false;
        }
        const uint8_t busId = (bus == SaabDiag::BusType::IBUS_33K3) ? ICM_BUS_IBUS : ICM_BUS_PBUS;
        const uint8_t clampedDlc = (dlc > 8U) ? 8U : dlc;
        if (busId == ICM_BUS_IBUS && (canId == 0x247U || canId == 0x101U)) {
            icm2CoexistTeeToolIbusTx(canId, clampedDlc, data);
        }
        const uint8_t flags = ICM_CAN_FLAG_SLCAN_INJ | ICM_CAN_FLAG_TX_ACK_REQ;
        return transmitTaggedFrame(busId, canId, data, clampedDlc, flags, 180UL);
    }

    bool canReceiveFrame(SaabDiag::BusType bus,
                         uint16_t&         outCanId,
                         uint8_t           outData[8],
                         uint8_t&          outDlc,
                         uint32_t          timeoutMs) override {
        QueueHandle_t rxQ = nullptr;
        if (bus == SaabDiag::BusType::PBUS_500K) {
            rxQ = g_pbusRxQ.load(std::memory_order_acquire);
        } else if (bus == SaabDiag::BusType::IBUS_33K3) {
            rxQ = g_ibusRxQ.load(std::memory_order_acquire);
        } else {
            return false;
        }
        if (!rxQ) return false;

        SaabDiagCanFrame f{};
        const TickType_t waitTicks = (timeoutMs == 0U) ? 0 : pdMS_TO_TICKS(timeoutMs);
        if (xQueueReceive(rxQ, &f, waitTicks) != pdTRUE) {
            return false;
        }
        outCanId = f.canId;
        outDlc   = f.dlc;
        memcpy(outData, f.data, 8U);
        return true;
    }

    void canFlushRx(SaabDiag::BusType bus) override {
        QueueHandle_t rxQ = nullptr;
        if (bus == SaabDiag::BusType::PBUS_500K) {
            rxQ = g_pbusRxQ.load(std::memory_order_acquire);
        } else if (bus == SaabDiag::BusType::IBUS_33K3) {
            rxQ = g_ibusRxQ.load(std::memory_order_acquire);
        }
        if (rxQ) xQueueReset(rxQ);
    }

    // ---- Clean K-Line HAL Stubs (ready for external ISO 14230 transceiver) --
    bool klineSelectPin(uint8_t obdPin) override {
        (void)obdPin;
        return false;
    }
    void klineSetTxPinLevel(bool highLevel) override {
        (void)highLevel;
    }
    bool klineBeginUart(uint32_t baudRate) override {
        (void)baudRate;
        return false;
    }
    void klineFlushRx() override {}
    bool klineWriteBytes(const uint8_t* buf, size_t len) override {
        (void)buf;
        (void)len;
        return false;
    }
    int klineReadByte(uint32_t timeoutMs) override {
        (void)timeoutMs;
        return -1;
    }

    void restoreNominalBitrateIfNeeded() {
        if (swcanHighSpeedSet_) {
            (void)requestBitrateChange(ICM_BUS_IBUS, 33333UL, true);
        }
    }

private:
    bool transmitTaggedFrame(uint8_t        busId,
                             uint16_t       canId,
                             const uint8_t* data,
                             uint8_t        dlc,
                             uint8_t        frameFlags,
                             uint32_t       ackTimeoutMs) {
        QueueHandle_t txQ  = g_uartTxQ.load(std::memory_order_acquire);
        QueueHandle_t ackQ = g_txAckQ.load(std::memory_order_acquire);
        if (!txQ || !ackQ) return false;

        xQueueReset(ackQ);
        const uint32_t ticket = kSaabDiagTicketBase | ((++txSeq_) & 0x00FFFFFFUL);

        IcmCanFramePayload f{};
        f.bus_id      = busId;
        f.frame_flags = frameFlags;
        f.can_id      = static_cast<uint16_t>(canId & 0x7FFU);
        f.ts_ms       = ticket;
        f.dlc         = (dlc > 8U) ? 8U : dlc;
        if (data && f.dlc > 0U) {
            memcpy(f.data, data, f.dlc);
        }

        SaabDiagUartPkt pkt{};
        pkt.dst     = nodeForBusId(busId);
        pkt.msgType = ICM_MSG_CAN_FRAME;
        pkt.len     = sizeof(f);
        memcpy(pkt.payload, &f, sizeof(f));
        if (xQueueSend(txQ, &pkt, pdMS_TO_TICKS(50)) != pdTRUE) {
            return false;
        }

        const uint32_t t0 = millis();
        SaabDiagTxAckItem ack{};
        while ((millis() - t0) < ackTimeoutMs) {
            if (xQueueReceive(ackQ, &ack, pdMS_TO_TICKS(10)) == pdTRUE) {
                if (ack.ticket == ticket) {
                    return ack.ok != 0U;
                }
            }
        }
        return false;
    }

    bool requestBitrateChange(uint8_t busId, uint32_t bps, bool restoreNominal) {
        QueueHandle_t txQ = g_uartTxQ.load(std::memory_order_acquire);
        QueueHandle_t rq  = g_bitrateReplyQ.load(std::memory_order_acquire);
        if (!txQ || !rq) return false;

        if (busId == ICM_BUS_IBUS && !restoreNominal && bps >= 40000UL) {
            icm2CoexistSetSwcanHighSpeed(true);
            swcanHighSpeedSet_ = true;
        }
        xQueueReset(rq);

        IcmCanBitratePayload req{};
        req.bus_id  = busId;
        req.action  = restoreNominal ? ICM_BITRATE_ACT_RESTORE : ICM_BITRATE_ACT_SET;
        req.seq     = static_cast<uint8_t>(++bitrateSeq_ | 0x80U);
        req.bitrate = bps;

        SaabDiagUartPkt pkt{};
        pkt.dst     = nodeForBusId(busId);
        pkt.msgType = ICM_MSG_CAN_BITRATE;
        pkt.len     = sizeof(req);
        memcpy(pkt.payload, &req, sizeof(req));
        if (xQueueSend(txQ, &pkt, pdMS_TO_TICKS(50)) != pdTRUE) return false;

        const uint32_t t0 = millis();
        IcmCanBitratePayload r{};
        while ((millis() - t0) < 400UL) {
            if (xQueueReceive(rq, &r, pdMS_TO_TICKS(10)) == pdTRUE) {
                if (r.seq != req.seq || r.bus_id != busId) continue;
                if (r.status != ICM_BITRATE_ST_OK) return false;
                if (busId == ICM_BUS_IBUS && (restoreNominal || r.bitrate < 40000UL)) {
                    icm2CoexistSetSwcanHighSpeed(false);
                    swcanHighSpeedSet_ = false;
                }
                return true;
            }
        }
        return false;
    }

    uint32_t txSeq_             = 0U;
    uint8_t  bitrateSeq_        = 0U;
    uint32_t lastHvWakeMs_      = 0U;
    bool     swcanHighSpeedSet_ = false;
};

// =============================================================================
// PSRAM-Backed Workspace (zero static internal DRAM bloat)
// =============================================================================
struct SaabDiagWorkspace {
    SaabCobsHal              hal;
    SaabDiag::SaabDiagVM     vm;
    JsonDocument             manifestDoc;
    JsonDocument             moduleDoc;

    SaabDiagStatusView       status{};
    uint8_t                  moduleCount = 0U;
    SaabDiagModuleSummary    modules[SAAB_DIAG_MAX_MODULES]{};
    SaabDiagActiveModuleView active{};
    bool                     activeObd03Fallback = false;
    bool                     pidSessionLogged    = false;

    // PSRAM worker scratch buffers (prevents >9 KB stack frames on Task_SaabDiag)
    char                     activeBaseDir[48] = "/SAAB_DIAG";
    SaabDiagModuleSummary    scratchParsedMods[SAAB_DIAG_MAX_MODULES]{};
    SaabDiag::DtcEntry       scratchRawDtcs[SAAB_DIAG_MAX_DTCS]{};
    SaabDiagDtcView          scratchEnrichedDtcs[SAAB_DIAG_MAX_DTCS]{};
    SaabDiagCfgEditView      scratchCfgEdit{};
    uint8_t                  scratchPdu[SaabDiag::SaabDiagVM::MAX_PDU_LEN]{};

    // PSRAM-backed Security / Marriage / Keys / CIM NVM Provisioning state
    SaabDiagSecurityView     sec{};
    uint8_t                  secEepRaw[512]{};
    uint8_t                  secEepPlain[512]{};
    uint8_t                  secEepOut[512]{};
    uint8_t                  secEepVerify[512]{};
    uint8_t                  secShadow[276]{};
    uint8_t                  secHdr27[27]{};
    uint8_t                  secKey32[32]{};
    bool                     secEepActiveLoaded = false;
    char                     secLoadedPath[72]{};

    SaabDiagWorkspace()
        : hal(),
          vm(hal),
          manifestDoc(&s_psramAlloc),
          moduleDoc(&s_psramAlloc) {
        vm.setSecurityKeyCallback(&saabDiagComputeSecurityKey);
        vm.setTraceCallback(&saabDiagVmTraceHook);
        status.sdMounted         = true;
        status.shardErr          = false;
        status.lastOpenModIdx    = -1;
        status.missingPath[0]    = '\0';
        status.detectedEra       = SaabDiag::VehicleEra::UNKNOWN;
        status.selectedEraFilter = 0xFFU;
        status.vehicleDetected   = false;
        status.presenceChecked   = false;
        status.stateSeq          = 1U;
        sdCopyStr(status.statusText, sizeof(status.statusText), "SCANNING VEHICLE...");
        active.activeActIdx      = -1;
        active.cfgEdit.cfgIdx    = -1;
    }
};

SaabDiagWorkspace* g_ws = nullptr;

SaabDiag::VehicleEra currentDetectedEraForSas() {
    if (!g_ws) return SaabDiag::VehicleEra::UNKNOWN;
    return g_ws->status.detectedEra;
}

void notifyWorkspaceSecDeny(const char* msg) {
    if (g_ws && g_stateMux) {
        xSemaphoreTake(g_stateMux, portMAX_DELAY);
        sdCopyStr(g_ws->status.statusText, sizeof(g_ws->status.statusText),
                  (msg && msg[0]) ? msg : "OPEN SECURITY ACCESS WITH AUTHORIZED TECH2.BIN");
        g_ws->status.stateSeq = g_stateSeq.fetch_add(1U, std::memory_order_acq_rel) + 1U;
        xSemaphoreGive(g_stateMux);
    }
}

// Compile-time t3apps.dwn ecu_channel_t[] channel & year-applicability table for fast presence sweeps
struct GmlanChannelMeta {
    const char* moduleId;
    uint16_t    reqId;
    uint16_t    respId;
    uint16_t    uudtId;
    uint16_t    wakeupId;
    uint16_t    minYear;
    uint16_t    maxYear;
};

static const GmlanChannelMeta kGmlanChannelMeta[] = {
    { "gmlan_ecm_pbus_7e0",    0x7E0, 0x7E8, 0x5E8, 0x211, 2003, 2011 },
    { "gmlan_tcm_pbus_7e1",    0x7E1, 0x7E9, 0x5E9, 0x218, 2003, 2011 },
    { "gmlan_tcm_pbus_7e2",    0x7E2, 0x7EA, 0x5EA, 0x218, 2005, 2011 },
    { "gmlan_scm_pbus_7e3",    0x7E3, 0x7EB, 0x5EB, 0x213, 2005, 2011 },
    { "gmlan_tcs_pbus_243",    0x243, 0x643, 0x543, 0x228, 2003, 2011 },
    { "gmlan_ehps_pbus_244",   0x244, 0x644, 0x544, 0x231, 2003, 2011 },
    { "gmlan_cim_pbus_245",    0x245, 0x645, 0x545, 0x241, 2003, 2011 },
    { "gmlan_icm_pbus_247",    0x247, 0x647, 0x547, 0x262, 2003, 2006 },
    { "gmlan_ahl_pbus_249",    0x249, 0x649, 0x549, 0x272, 2003, 2011 },
    { "gmlan_rdcm_pbus_24f",   0x24F, 0x64F, 0x54F, 0x000, 2008, 2011 },
    { "gmlan_cim_ibus_241",    0x241, 0x641, 0x541, 0x141, 2003, 2011 },
    { "gmlan_sid_ibus_241",    0x241, 0x641, 0x541, 0x765, 2003, 2003 }, // 2003-only SID alias
    { "gmlan_bcm_ibus_242",    0x242, 0x642, 0x542, 0x145, 2003, 2011 },
    { "gmlan_ddm_ibus_243",    0x243, 0x643, 0x543, 0x1A0, 2003, 2011 },
    { "gmlan_dsm_ibus_244",    0x244, 0x644, 0x544, 0x1B0, 2003, 2011 },
    { "gmlan_acc_ibus_245",    0x245, 0x645, 0x545, 0x198, 2003, 2011 },
    { "gmlan_miu_ibus_246",    0x246, 0x646, 0x546, 0x160, 2003, 2011 },
    { "gmlan_icm_ibus_247",    0x247, 0x647, 0x547, 0x162, 2003, 2006 },
    { "gmlan_pdm_ibus_248",    0x248, 0x648, 0x548, 0x1A1, 2003, 2011 },
    { "gmlan_rec_ibus_249",    0x249, 0x649, 0x549, 0x143, 2003, 2011 },
    { "gmlan_rldm_ibus_24a",   0x24A, 0x64A, 0x54A, 0x1A2, 2003, 2011 },
    { "gmlan_rrdm_ibus_24b",   0x24B, 0x64B, 0x54B, 0x1A3, 2003, 2011 },
    { "gmlan_srm_ibus_24d",    0x24D, 0x64D, 0x54D, 0x1A7, 2003, 2011 },
    { "gmlan_onstar_ibus_24d", 0x24D, 0x64D, 0x54D, 0x197, 2003, 2003 }, // avoid duplicating SRM 0x24D on MY04+
    { "gmlan_stc_ibus_24e",    0x24E, 0x64E, 0x54E, 0x0A5, 2003, 2011 },
    { "gmlan_uec_ibus_24f",    0x24F, 0x64F, 0x54F, 0x142, 2003, 2011 },
    { "gmlan_sdar_ibus_253",   0x253, 0x653, 0x553, 0x000, 2007, 2011 },
    { "gmlan_acm_ibus_257",    0x257, 0x657, 0x557, 0x158, 2003, 2011 },
    { "gmlan_ehu_ibus_258",    0x258, 0x658, 0x558, 0x180, 2003, 2011 },
    { "gmlan_uhp_ibus_259",    0x259, 0x659, 0x559, 0x187, 2003, 2011 },
    { "gmlan_psm_ibus_25a",    0x25A, 0x65A, 0x55A, 0x000, 2003, 2011 },
    { "gmlan_spa_ibus_25b",    0x25B, 0x65B, 0x55B, 0x161, 2003, 2011 },
    { "gmlan_slm_ibus_25c",    0x25C, 0x65C, 0x55C, 0x119, 2003, 2011 },
    { "gmlan_onstar_ibus_25d", 0x25D, 0x65D, 0x55D, 0x197, 2003, 2011 },
    { "gmlan_ahm_ibus_25e",    0x25E, 0x65E, 0x55E, 0x1A6, 2003, 2011 },
    { "gmlan_tpmm_ibus_25f",   0x25F, 0x65F, 0x55F, 0x120, 2003, 2011 }
};

const GmlanChannelMeta* findGmlanChannelMeta(const char* moduleId) {
    if (!moduleId || !moduleId[0]) return nullptr;
    for (size_t i = 0U; i < sizeof(kGmlanChannelMeta) / sizeof(kGmlanChannelMeta[0]); ++i) {
        if (strcmp(kGmlanChannelMeta[i].moduleId, moduleId) == 0) {
            return &kGmlanChannelMeta[i];
        }
    }
    return nullptr;
}

void bumpStateSeqLocked() {
    const uint32_t next = g_stateSeq.fetch_add(1U, std::memory_order_acq_rel) + 1U;
    if (g_ws) {
        g_ws->status.stateSeq = next;
    }
}

void setStatusLocked(bool busy, const char* msg) {
    if (!g_ws) return;
    g_ws->status.busy = busy;
    if (msg) {
        sdCopyStr(g_ws->status.statusText, sizeof(g_ws->status.statusText), msg);
    }
    bumpStateSeqLocked();
}

uint8_t parseEraBit(const char* eraId) {
    if (!eraId) return 0U;
    if (strcmp(eraId, "OG93_KLINE") == 0)          return static_cast<uint8_t>(1U << static_cast<uint8_t>(SaabDiag::VehicleEra::OG93_KLINE));
    if (strcmp(eraId, "SAAB95_KLINE") == 0)        return static_cast<uint8_t>(1U << static_cast<uint8_t>(SaabDiag::VehicleEra::SAAB95_KLINE));
    if (strcmp(eraId, "SAAB95_CANDI") == 0)        return static_cast<uint8_t>(1U << static_cast<uint8_t>(SaabDiag::VehicleEra::SAAB95_CANDI));
    if (strcmp(eraId, "NG93_MOST_03_06") == 0)     return static_cast<uint8_t>(1U << static_cast<uint8_t>(SaabDiag::VehicleEra::NG93_MOST_03_06));
    if (strcmp(eraId, "NG93_TRANSITION_07") == 0)  return static_cast<uint8_t>(1U << static_cast<uint8_t>(SaabDiag::VehicleEra::NG93_TRANSITION_07));
    if (strcmp(eraId, "NG93_FACELIFT_08_11") == 0) return static_cast<uint8_t>(1U << static_cast<uint8_t>(SaabDiag::VehicleEra::NG93_FACELIFT_08_11));
    return 0U;
}

// Chunked SD->PSRAM file loader (holds Spi2Guard only across 4 KB SPI bursts)
bool loadJsonFromSdToPsram(const char* path, JsonDocument& outDoc, char* errOut, size_t errCap) {
    if (!path || !path[0]) {
        sdCopyStr(errOut, errCap, "INVALID SD PATH");
        return false;
    }
    if (isSdHeldByUsbMsc()) {
        sdCopyStr(errOut, errCap, "SD MOUNTED TO PC (EJECT FIRST)");
        return false;
    }
    if (!saabDiagEnsureSdMounted()) {
        sdCopyStr(errOut, errCap, "SD CARD NOT MOUNTED");
        return false;
    }

    File f;
    size_t fileSize = 0U;
    {
        Spi2Guard guard(true);
        if (!SD.exists(path)) {
            snprintf(errOut, errCap, "MISSING %s", path);
            return false;
        }
        f = SD.open(path, FILE_READ);
        if (!f) {
            snprintf(errOut, errCap, "OPEN FAIL %s", path);
            return false;
        }
        fileSize = f.size();
    }

    if (fileSize == 0U || fileSize > (512UL * 1024UL)) {
        Spi2Guard guard(true);
        f.close();
        sdCopyStr(errOut, errCap, "INVALID JSON SIZE");
        return false;
    }

    char* buf = static_cast<char*>(heap_caps_malloc(fileSize + 1U, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    if (!buf) buf = static_cast<char*>(heap_caps_malloc(fileSize + 1U, MALLOC_CAP_8BIT));
    if (!buf) {
        Spi2Guard guard(true);
        f.close();
        sdCopyStr(errOut, errCap, "PSRAM ALLOC FAILED");
        return false;
    }

    size_t offset = 0U;
    bool   readOk = true;
    while (offset < fileSize) {
        const size_t chunk = ((fileSize - offset) > 4096U) ? 4096U : (fileSize - offset);
        size_t got = 0U;
        {
            Spi2Guard guard(true);
            got = f.read(reinterpret_cast<uint8_t*>(buf + offset), chunk);
        }
        if (got == 0U) {
            readOk = false;
            break;
        }
        offset += got;
        if (offset < fileSize) {
            taskYIELD();
        }
    }
    {
        Spi2Guard guard(true);
        f.close();
    }

    if (!readOk || offset != fileSize) {
        heap_caps_free(buf);
        sdCopyStr(errOut, errCap, "SD READ ERROR");
        return false;
    }
    buf[fileSize] = '\0';

    outDoc.clear();
    const DeserializationError jErr = deserializeJson(outDoc, buf, fileSize);
    heap_caps_free(buf);
    if (jErr) {
        snprintf(errOut, errCap, "JSON ERR: %s", jErr.c_str());
        return false;
    }
    return true;
}

void releaseActiveActuatorInWorker(bool restoreModuleKeepAlive = true) {
    if (!g_ws) return;
    int8_t  actIdx  = -1;
    uint16_t modKa  = 2500U;
    SaabDiag::ProtocolType proto = SaabDiag::ProtocolType::GMLAN_ISOTP;
    xSemaphoreTake(g_stateMux, portMAX_DELAY);
    if (g_ws->active.loaded) {
        modKa = g_ws->active.keepAliveMs;
        proto = g_ws->active.proto;
        if (g_ws->active.activeActIdx >= 0) {
            actIdx = g_ws->active.activeActIdx;
            g_ws->active.activeActIdx = -1;
            bumpStateSeqLocked();
        }
    }
    xSemaphoreGive(g_stateMux);

    if (actIdx >= 0) {
        JsonArrayConst acts = g_ws->moduleDoc["actuator_tests"].as<JsonArrayConst>();
        if (!acts.isNull() && static_cast<size_t>(actIdx) < acts.size()) {
            JsonObjectConst actDef = acts[static_cast<size_t>(actIdx)];
            (void)g_ws->vm.runActuatorTest(actDef, false);
        }
        if (proto == SaabDiag::ProtocolType::GMLAN_ISOTP) {
            (void)g_ws->vm.returnToNormalMode20();
        }
        if (restoreModuleKeepAlive) {
            g_ws->vm.setKeepAlive(true, modKa);
        }
    }
}

void closeActiveModuleInWorker(bool closeBusSession) {
    if (!g_ws) return;
    bool wasLoaded = false;
    bool wasCommOk = false;
    bool hadAct    = false;
    SaabDiag::ProtocolType proto = SaabDiag::ProtocolType::GMLAN_ISOTP;
    xSemaphoreTake(g_stateMux, portMAX_DELAY);
    wasLoaded = g_ws->active.loaded;
    wasCommOk = g_ws->active.commOk;
    hadAct    = (g_ws->active.activeActIdx >= 0);
    proto     = g_ws->active.proto;
    xSemaphoreGive(g_stateMux);

    releaseActiveActuatorInWorker(false);
    if (closeBusSession && wasLoaded && wasCommOk && !hadAct && proto == SaabDiag::ProtocolType::GMLAN_ISOTP) {
        (void)g_ws->vm.returnToNormalMode20();
    }
    g_ws->vm.setKeepAlive(false);
    g_ws->hal.restoreNominalBitrateIfNeeded();

    xSemaphoreTake(g_stateMux, portMAX_DELAY);
    g_ws->active.loaded          = false;
    g_ws->active.commOk          = false;
    g_ws->active.activeActIdx    = -1;
    g_ws->active.cfgEdit.cfgIdx  = -1;
    g_ws->status.keepAliveActive = false;
    bumpStateSeqLocked();
    xSemaphoreGive(g_stateMux);

    if (closeBusSession) {
        g_activeBusMask.store(0U, std::memory_order_release);
        g_sessionActive.store(false, std::memory_order_release);
    }
}

void handleAutoDetectInWorker();

bool resolveExistingSdPath(const char* const* candidates, size_t count, char* outPath, size_t outCap) {
    if (!candidates || count == 0U || !outPath || outCap == 0U) return false;
    outPath[0] = '\0';
    Spi2Guard guard(true);
    for (size_t i = 0U; i < count; ++i) {
        if (candidates[i] && candidates[i][0] != '\0' && SD.exists(candidates[i])) {
            sdCopyStr(outPath, outCap, candidates[i]);
            return true;
        }
    }
    return false;
}

bool handleLoadManifestInWorker(const char* vinHint) {
    if (!g_ws) return false;
    xSemaphoreTake(g_stateMux, portMAX_DELAY);
    g_ws->status.shardErr = false;
    setStatusLocked(true, "LOADING /SAAB_DIAG/manifest.json...");
    xSemaphoreGive(g_stateMux);

    if (isSdHeldByUsbMsc() || !saabDiagEnsureSdMounted()) {
        xSemaphoreTake(g_stateMux, portMAX_DELAY);
        g_ws->status.sdMounted      = false;
        g_ws->status.manifestLoaded = false;
        g_ws->status.manifestErr    = true;
        g_ws->moduleCount           = 0U;
        sdCopyStr(g_ws->status.missingPath, sizeof(g_ws->status.missingPath), "/SAAB_DIAG/manifest.json");
        setStatusLocked(false, isSdHeldByUsbMsc() ? "SD MOUNTED TO PC (EJECT FIRST)" : "SD CARD NOT MOUNTED");
        xSemaphoreGive(g_stateMux);
        return false;
    }

    static constexpr const char* kManifestFallbacks[] = {
        "/SAAB_DIAG/manifest.json",
        "/saab_diag/manifest.json",
        "/SAAB_DIAG/MANIFEST.JSON",
        "/SD_CARD_READY/SAAB_DIAG/manifest.json",
        "/SD_CARD_READY/saab_diag/manifest.json"
    };
    char resolvedPath[64] = "";
    if (!resolveExistingSdPath(kManifestFallbacks,
                               sizeof(kManifestFallbacks) / sizeof(kManifestFallbacks[0]),
                               resolvedPath,
                               sizeof(resolvedPath))) {
        xSemaphoreTake(g_stateMux, portMAX_DELAY);
        g_ws->status.sdMounted      = true;
        g_ws->status.manifestLoaded = false;
        g_ws->status.manifestErr    = true;
        g_ws->moduleCount           = 0U;
        sdCopyStr(g_ws->status.missingPath, sizeof(g_ws->status.missingPath), "/SAAB_DIAG/manifest.json");
        setStatusLocked(false, "MISSING /SAAB_DIAG/manifest.json");
        xSemaphoreGive(g_stateMux);
        return false;
    }

    // Record matched base folder so relative or mixed-case shard paths resolve consistently
    sdCopyStr(g_ws->activeBaseDir, sizeof(g_ws->activeBaseDir), resolvedPath);
    if (char* slash = strrchr(g_ws->activeBaseDir, '/')) {
        if (slash != g_ws->activeBaseDir) *slash = '\0';
    }

    char err[64] = "";
    if (!loadJsonFromSdToPsram(resolvedPath, g_ws->manifestDoc, err, sizeof(err))) {
        xSemaphoreTake(g_stateMux, portMAX_DELAY);
        g_ws->status.sdMounted      = saabDiagEnsureSdMounted();
        g_ws->status.manifestLoaded = false;
        g_ws->status.manifestErr    = true;
        g_ws->moduleCount           = 0U;
        sdCopyStr(g_ws->status.missingPath, sizeof(g_ws->status.missingPath), resolvedPath);
        setStatusLocked(false, err[0] ? err : "OPEN FAIL /SAAB_DIAG/manifest.json");
        xSemaphoreGive(g_stateMux);
        return false;
    }

    JsonArrayConst mods = g_ws->manifestDoc["modules"].as<JsonArrayConst>();
    uint8_t count = 0U;
    memset(g_ws->scratchParsedMods, 0, sizeof(g_ws->scratchParsedMods));

    for (JsonObjectConst m : mods) {
        if (count >= SAAB_DIAG_MAX_MODULES) break;
        SaabDiagModuleSummary& dst = g_ws->scratchParsedMods[count++];
        sdCopyStr(dst.moduleId, sizeof(dst.moduleId), m["module_id"] | "");
        sdCopyStr(dst.code, sizeof(dst.code), m["code"] | "?");
        sdCopyStr(dst.name, sizeof(dst.name), m["name"] | dst.code);
        sdCopyStr(dst.shardFile, sizeof(dst.shardFile), m["shard_file"] | "");
        dst.bus = SaabDiag::SaabDiagVM::parseBusType(m["bus"] | "");
        const char* protoStr = m["protocol"] | "GMLAN_ISOTP";
        dst.proto = (strcmp(protoStr, "ISO14230_KWP2000") == 0)
                        ? SaabDiag::ProtocolType::ISO14230_KWP2000
                        : SaabDiag::ProtocolType::GMLAN_ISOTP;
        dst.eraMask = 0U;
        for (JsonVariantConst ev : m["eras"].as<JsonArrayConst>()) {
            dst.eraMask |= parseEraBit(ev.as<const char*>());
        }
        JsonObjectConst cnts = m["counts"];
        dst.cntPids      = static_cast<uint8_t>(cnts["live_data_pids"] | 0);
        dst.cntActs      = static_cast<uint8_t>(cnts["actuator_tests"] | 0);
        dst.cntCfg3B     = static_cast<uint8_t>(cnts["configurations_3b"] | 0);
        dst.cntProcs     = static_cast<uint8_t>(cnts["procedures"] | 0);
        dst.presentOnCar = false;
        if (const GmlanChannelMeta* meta = findGmlanChannelMeta(dst.moduleId)) {
            dst.reqId    = meta->reqId;
            dst.respId   = meta->respId;
            dst.uudtId   = meta->uudtId;
            dst.wakeupId = meta->wakeupId;
        }
    }

    xSemaphoreTake(g_stateMux, portMAX_DELAY);
    memcpy(g_ws->modules, g_ws->scratchParsedMods, sizeof(g_ws->modules));
    g_ws->moduleCount              = count;
    g_ws->status.sdMounted         = true;
    g_ws->status.totalModules      = count;
    g_ws->status.presentModules    = 0U;
    g_ws->status.manifestLoaded    = (count > 0U);
    g_ws->status.manifestErr       = (count == 0U);
    g_ws->status.shardErr          = false;
    g_ws->status.vehicleDetected   = false;
    g_ws->status.presenceChecked   = false;
    g_ws->status.detectedEra       = SaabDiag::VehicleEra::UNKNOWN;
    g_ws->status.detectedYear      = 0U;
    g_ws->status.selectedEraFilter = 0xFFU;
    memset(g_ws->status.detectedVin, 0, sizeof(g_ws->status.detectedVin));
    g_ws->vm.clearDetectedVehicle();
    if (count > 0U) {
        g_ws->status.missingPath[0] = '\0';
        setStatusLocked(true, "AUTO-DETECTING VEHICLE VIN...");
    } else {
        sdCopyStr(g_ws->status.missingPath, sizeof(g_ws->status.missingPath), resolvedPath);
        setStatusLocked(false, "EMPTY / INVALID manifest.json");
    }
    xSemaphoreGive(g_stateMux);

    (void)vinHint; // Strictly live-VIN driven (never pre-seeded from hardcoded/cached VIN)
    char logNote[64];
    snprintf(logNote, sizeof(logNote), "MANIFEST LOADED (%u MODULES)", static_cast<unsigned>(count));
    appendMasterDiagLog("SESSION_OPEN", SaabDiag::BusType::UNKNOWN, 0U, 0U, nullptr, 0U, nullptr, 0U, count > 0U, logNote);
    return count > 0U;
}

bool fastPingGmlanModule(SaabDiag::BusType bus, uint16_t reqId, uint16_t respId, uint32_t waitMs) {
    if (!g_ws || reqId == 0U || respId == 0U) return false;
    const uint32_t p3Ms = (bus == SaabDiag::BusType::PBUS_500K)
                              ? SaabDiag::SaabDiagVM::P3_CLIENT_PBUS_MS
                              : SaabDiag::SaabDiagVM::P3_CLIENT_IBUS_MS;
    g_ws->hal.canFlushRx(bus);

    // Pass 1: GMW3110 Service $3E TesterPresent (1-byte SF -> positive 0x7E or NRC 0x7F 0x3E proves physical presence)
    const uint8_t tpSf[8] = { 0x01, 0x3E, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 };
    if (g_ws->hal.canSendFrame(bus, reqId, tpSf, 8U)) {
        const uint32_t dl = millis() + waitMs;
        while (static_cast<int32_t>(dl - millis()) > 0) {
            uint16_t cid = 0U;
            uint8_t  rx[8] = {0};
            uint8_t  dlc = 0U;
            const uint32_t rem = static_cast<uint32_t>(dl - millis());
            if (!g_ws->hal.canReceiveFrame(bus, cid, rx, dlc, (rem > 20U) ? 20U : rem)) continue;
            if (cid == respId && dlc >= 2U) {
                const uint8_t sfl = rx[0] & 0x0FU;
                if ((rx[0] & 0xF0U) == 0x00U && sfl >= 1U &&
                    (rx[1] == 0x7EU || (sfl >= 3U && rx[1] == 0x7FU && rx[2] == 0x3EU))) {
                    vTaskDelay(pdMS_TO_TICKS(p3Ms));
                    return true;
                }
            }
        }
    }

    // Pass 2: Service $1A DID $9A (Diagnostic Data / State) fallback for ECUs silent on $3E in default mode
    vTaskDelay(pdMS_TO_TICKS(p3Ms));
    g_ws->hal.canFlushRx(bus);
    const uint8_t idSf[8] = { 0x02, 0x1A, 0x9A, 0x00, 0x00, 0x00, 0x00, 0x00 };
    if (g_ws->hal.canSendFrame(bus, reqId, idSf, 8U)) {
        const uint32_t dl = millis() + waitMs;
        while (static_cast<int32_t>(dl - millis()) > 0) {
            uint16_t cid = 0U;
            uint8_t  rx[8] = {0};
            uint8_t  dlc = 0U;
            const uint32_t rem = static_cast<uint32_t>(dl - millis());
            if (!g_ws->hal.canReceiveFrame(bus, cid, rx, dlc, (rem > 20U) ? 20U : rem)) continue;
            if (cid == respId && dlc >= 2U) {
                const uint8_t pci = rx[0] & 0xF0U;
                if ((pci == 0x00U && (rx[1] == 0x5AU || (rx[1] == 0x7FU && rx[2] == 0x1AU))) ||
                    (pci == 0x10U && dlc >= 3U && rx[2] == 0x5AU)) {
                    if (pci == 0x10U) {
                        const uint8_t stMin = (bus == SaabDiag::BusType::PBUS_500K)
                                                  ? SaabDiag::SaabDiagVM::FC_STMIN_PBUS
                                                  : SaabDiag::SaabDiagVM::FC_STMIN_IBUS;
                        const uint8_t fc[8] = { 0x30, 0x00, stMin, 0x00, 0x00, 0x00, 0x00, 0x00 };
                        (void)g_ws->hal.canSendFrame(bus, reqId, fc, 8U);
                        vTaskDelay(pdMS_TO_TICKS(20));
                        g_ws->hal.canFlushRx(bus);
                    }
                    vTaskDelay(pdMS_TO_TICKS(p3Ms));
                    return true;
                }
            }
        }
    }
    return false;
}

uint8_t runFastPresenceSweepInWorker(SaabDiag::VehicleEra era, uint16_t modelYear) {
    if (!g_ws || era == SaabDiag::VehicleEra::UNKNOWN) return 0U;
    const uint8_t eraBit = static_cast<uint8_t>(1U << static_cast<uint8_t>(era));

    xSemaphoreTake(g_stateMux, portMAX_DELAY);
    setStatusLocked(true, "SWEEPING EQUIPPED ECUs ($3E / $1A)...");
    xSemaphoreGive(g_stateMux);

    const bool pbusOk = g_ws->hal.canConfigure(SaabDiag::BusType::PBUS_500K, 500000UL);
    const bool ibusOk = g_ws->hal.canConfigure(SaabDiag::BusType::IBUS_33K3, 33333UL);
    if (ibusOk) {
        (void)g_ws->hal.canSendSwcanWakeup(SaabDiag::BusType::IBUS_33K3, 0x141U);
    }

    // Cache responses per (bus, reqId, respId) so shared addresses don't double-ping
    struct SeenAddr {
        SaabDiag::BusType bus;
        uint16_t          reqId;
        uint16_t          respId;
        bool              alive;
    };
    SeenAddr cache[SAAB_DIAG_MAX_MODULES]{};
    size_t   cacheCnt = 0U;
    uint8_t  onlineCount = 0U;

    for (uint8_t i = 0U; i < g_ws->moduleCount; ++i) {
        SaabDiagModuleSummary& m = g_ws->modules[i];
        m.presentOnCar = false;
        if ((m.eraMask & eraBit) == 0U) continue;

        const GmlanChannelMeta* meta = findGmlanChannelMeta(m.moduleId);
        if (meta && modelYear != 0U && (modelYear < meta->minYear || modelYear > meta->maxYear)) {
            continue;
        }

        bool alive = false;
        if (m.proto == SaabDiag::ProtocolType::GMLAN_ISOTP && m.reqId != 0U && m.respId != 0U) {
            if ((m.bus == SaabDiag::BusType::PBUS_500K && !pbusOk) ||
                (m.bus == SaabDiag::BusType::IBUS_33K3 && !ibusOk)) {
                continue;
            }
            bool cached = false;
            for (size_t c = 0U; c < cacheCnt; ++c) {
                if (cache[c].bus == m.bus && cache[c].reqId == m.reqId && cache[c].respId == m.respId) {
                    alive  = cache[c].alive;
                    cached = true;
                    break;
                }
            }
            if (!cached) {
                const uint32_t tmo = (m.bus == SaabDiag::BusType::PBUS_500K)
                                         ? SaabDiag::SaabDiagVM::P2_SWEEP_PBUS_MS
                                         : SaabDiag::SaabDiagVM::P2_SWEEP_IBUS_MS;
                alive = fastPingGmlanModule(m.bus, m.reqId, m.respId, tmo);
                if (cacheCnt < SAAB_DIAG_MAX_MODULES) {
                    cache[cacheCnt++] = { m.bus, m.reqId, m.respId, alive };
                }
                const uint8_t pingCmd[1] = { 0x3E };
                appendMasterDiagLog("ECU_PING", m.bus, m.reqId, m.respId, pingCmd, 1U, nullptr, 0U, alive, m.code);
            }
        } else if (m.proto == SaabDiag::ProtocolType::ISO14230_KWP2000) {
            // Only keep K-Line modules when external K-Line hardware initializes cleanly
            g_ws->vm.selectKlineChannel(m.moduleId, m.bus, (m.bus == SaabDiag::BusType::KLINE_PIN7) ? 7U : 8U, 0x41U, 0xF1U);
            alive = g_ws->vm.kwpFastInit();
        }

        m.presentOnCar = alive;
        if (alive) onlineCount++;
    }
    return onlineCount;
}

void handleAutoDetectInWorker() {
    if (!g_ws) return;
    closeActiveModuleInWorker(false);
    clearLiveBroadcastVin();

    xSemaphoreTake(g_stateMux, portMAX_DELAY);
    g_ws->status.vehicleDetected   = false;
    g_ws->status.presenceChecked   = false;
    g_ws->status.presentModules    = 0U;
    g_ws->status.detectedEra       = SaabDiag::VehicleEra::UNKNOWN;
    g_ws->status.detectedYear      = 0U;
    g_ws->status.selectedEraFilter = 0xFFU;
    memset(g_ws->status.detectedVin, 0, sizeof(g_ws->status.detectedVin));
    g_ws->vm.clearDetectedVehicle();
    setStatusLocked(true, "PROBING LIVE VIN ($1A 90 / 0x690+0x700)...");
    xSemaphoreGive(g_stateMux);

    VehicleStateSnapshot snap{};
    readSnapshot(snap);
    if (isFlashSafeActive() || flasherBusSessionActive() || flasherEngine().isRunning()) {
        xSemaphoreTake(g_stateMux, portMAX_DELAY);
        setStatusLocked(false, "BUS BUSY (PASSTHROUGH / FLASHER)");
        xSemaphoreGive(g_stateMux);
        appendMasterDiagLog("VIN_SCAN", SaabDiag::BusType::UNKNOWN, 0U, 0U, nullptr, 0U, nullptr, 0U, false, "BUS BUSY");
        return;
    }

    // On fresh standalone SAAB DIAG boot, wait up to 950 ms for C6_1 / C6_2 heartbeats to arrive
    const uint32_t linkDeadline = millis() + 950UL;
    while ((!snap.c2LinkOk || !snap.c1LinkOk) && static_cast<int32_t>(linkDeadline - millis()) > 0) {
        vTaskDelay(pdMS_TO_TICKS(35));
        readSnapshot(snap);
        if (snap.c1LinkOk && snap.c2LinkOk) break;
    }

    // Arm passive I-Bus 0x690/0x700 broadcast VIN sniffer across the scan window
    g_wantIbusBroadcastVin.store(true, std::memory_order_release);
    activateBusSessionAndSettle(0x03U);

    SaabDiag::VehicleEra era = g_ws->vm.autoDetectVehicle();

    // If $1A 90 did not answer yet, check live I-Bus 0x690 + 0x700 broadcast VIN frames
    if (era == SaabDiag::VehicleEra::UNKNOWN && snap.c2LinkOk) {
        char bcastVin[18] = {0};
        const uint32_t bcastWait = millis() + 320UL;
        while (static_cast<int32_t>(bcastWait - millis()) > 0) {
            if (readRecentBroadcastVin(bcastVin, 5000UL) && g_ws->vm.decodeVinToEra(bcastVin, true)) {
                era = g_ws->vm.detectedEra();
                appendMasterDiagLog("VIN_BCAST_690", SaabDiag::BusType::IBUS_33K3, 0x690U, 0x700U,
                                    nullptr, 0U, reinterpret_cast<const uint8_t*>(bcastVin), 17U, true, bcastVin);
                break;
            }
            vTaskDelay(pdMS_TO_TICKS(25));
        }
    }
    g_wantIbusBroadcastVin.store(false, std::memory_order_release);

    if (era != SaabDiag::VehicleEra::UNKNOWN) {
        char lockedVin[18] = {0};
        sdCopyStr(lockedVin, sizeof(lockedVin), g_ws->vm.detectedVin());
        const uint16_t lockedYear = g_ws->vm.detectedYear();

        const uint8_t presentCnt = runFastPresenceSweepInWorker(era, lockedYear);

        xSemaphoreTake(g_stateMux, portMAX_DELAY);
        sdCopyStr(g_ws->status.detectedVin, sizeof(g_ws->status.detectedVin), lockedVin);
        g_ws->status.detectedYear      = lockedYear;
        g_ws->status.detectedEra       = era;
        g_ws->status.selectedEraFilter = static_cast<uint8_t>(era);
        g_ws->status.vehicleDetected   = true;
        g_ws->status.presenceChecked   = true;
        g_ws->status.presentModules    = presentCnt;
        char msg[64];
        snprintf(msg, sizeof(msg), "%u %s · %u ECUs ONLINE",
                 static_cast<unsigned>(lockedYear),
                 saabDiagEraShortLabel(static_cast<uint8_t>(era)),
                 static_cast<unsigned>(presentCnt));
        setStatusLocked(false, msg);
        xSemaphoreGive(g_stateMux);

        char sum[96];
        snprintf(sum, sizeof(sum), "VIN=%s MY=%u ERA=%s ECUS_ONLINE=%u",
                 lockedVin, static_cast<unsigned>(lockedYear),
                 SaabDiag::SaabDiagVM::eraToIdString(era),
                 static_cast<unsigned>(presentCnt));
        appendMasterDiagLog("VIN_LOCKED", SaabDiag::BusType::UNKNOWN, 0U, 0U, nullptr, 0U, nullptr, 0U, true, sum);
    } else {
        xSemaphoreTake(g_stateMux, portMAX_DELAY);
        g_ws->status.vehicleDetected   = false;
        g_ws->status.presenceChecked   = false;
        g_ws->status.presentModules    = 0U;
        g_ws->status.detectedEra       = SaabDiag::VehicleEra::UNKNOWN;
        g_ws->status.selectedEraFilter = 0xFFU;
        setStatusLocked(false, "NO VEHICLE DETECTED (BENCH / IGN OFF)");
        xSemaphoreGive(g_stateMux);

        appendMasterDiagLog("VIN_SCAN", SaabDiag::BusType::UNKNOWN, 0U, 0U, nullptr, 0U, nullptr, 0U, false, "NO VEHICLE DETECTED");
    }
}

uint8_t lookupDtcStatusMask(const char* profileId, bool& outObd03Fallback) {
    outObd03Fallback = false;
    if (!profileId || !profileId[0] || !g_ws) return 0xFFU;
    for (JsonObjectConst prof : g_ws->manifestDoc["dtc_profiles"].as<JsonArrayConst>()) {
        if (strcmp(prof["dtc_profile_id"] | "", profileId) == 0) {
            const char* fb = prof["fallback_obd_service"] | "";
            outObd03Fallback = (strcmp(fb, "0x03") == 0);
            const uint8_t rawMask = static_cast<uint8_t>(SaabDiag::SaabDiagVM::parseHexU32(prof["read_request"]["status_mask"] | "0xFF"));
            // Upgrade legacy 0x12 shard mask to 0xFF so confirmed, history, pending, and MIL DTCs are never hidden
            return (rawMask == 0x12U || rawMask == 0x00U) ? 0xFFU : rawMask;
        }
    }
    if (strstr(profileId, "powertrain") != nullptr) {
        outObd03Fallback = true;
    }
    return 0xFFU;
}

void formatIdentAsciiOrHex(const uint8_t* d, size_t n, char* out, size_t cap) {
    if (!out || cap == 0U) return;
    out[0] = '\0';
    if (!d || n == 0U) {
        sdCopyStr(out, cap, "N/A");
        return;
    }
    size_t s = 0U;
    size_t e = n;
    while (s < e && (d[s] == 0x00U || d[s] == 0xFFU || d[s] == ' ')) s++;
    while (e > s && (d[e - 1U] == 0x00U || d[e - 1U] == 0xFFU || d[e - 1U] == ' ')) e--;
    if (s >= e) {
        sdCopyStr(out, cap, "UNSET");
        return;
    }
    bool allAscii = true;
    for (size_t i = s; i < e; ++i) {
        if (d[i] < 0x20U || d[i] > 0x7EU) {
            allAscii = false;
            break;
        }
    }
    if (allAscii) {
        size_t len = e - s;
        if (len >= cap) len = cap - 1U;
        memcpy(out, d + s, len);
        out[len] = '\0';
    } else {
        formatHexCompact(d, n, 8U, out, cap);
    }
}

void formatIdentPartNum(const uint8_t* d, size_t n, char* out, size_t cap) {
    if (!out || cap == 0U) return;
    if (!d || n == 0U) {
        sdCopyStr(out, cap, "N/A");
        return;
    }
    if (n == 4U) {
        const uint32_t pn = (static_cast<uint32_t>(d[0]) << 24U) |
                            (static_cast<uint32_t>(d[1]) << 16U) |
                            (static_cast<uint32_t>(d[2]) << 8U) |
                            static_cast<uint32_t>(d[3]);
        if (pn == 0UL || pn == 0xFFFFFFFFUL) {
            sdCopyStr(out, cap, "UNSET");
            return;
        }
        bool asciiPn = true;
        for (size_t i = 0U; i < 4U; ++i) {
            if (d[i] < '0' || d[i] > 'Z') { asciiPn = false; break; }
        }
        if (asciiPn && pn > 99999999UL) {
            formatIdentAsciiOrHex(d, n, out, cap);
            return;
        }
        snprintf(out, cap, "%lu", static_cast<unsigned long>(pn));
        return;
    }
    formatIdentAsciiOrHex(d, n, out, cap);
}

void formatIdentBcdDate(const uint8_t* d, size_t n, char* out, size_t cap) {
    if (!out || cap == 0U) return;
    if (!d || n == 0U) {
        sdCopyStr(out, cap, "N/A");
        return;
    }
    bool allBlank = true;
    for (size_t i = 0U; i < n; ++i) {
        if (d[i] != 0x00U && d[i] != 0xFFU && d[i] != ' ') { allBlank = false; break; }
    }
    if (allBlank) {
        sdCopyStr(out, cap, "UNSET");
        return;
    }
    auto isBcd = [](uint8_t b) { return ((b >> 4U) <= 9U) && ((b & 0x0FU) <= 9U); };
    if (n >= 4U && isBcd(d[0]) && isBcd(d[1]) && isBcd(d[2]) && isBcd(d[3])) {
        snprintf(out, cap, "%02X%02X-%02X-%02X", d[0], d[1], d[2], d[3]);
        return;
    }
    if (n == 3U && isBcd(d[0]) && isBcd(d[1]) && isBcd(d[2])) {
        snprintf(out, cap, "20%02X-%02X-%02X", d[0], d[1], d[2]);
        return;
    }
    formatIdentAsciiOrHex(d, n, out, cap);
}

void prefillMatchingIdentPid(SaabDiagActiveModuleView& view, uint8_t did, const char* formatted) {
    if (!formatted || !formatted[0] || strcmp(formatted, "N/A") == 0) return;
    for (uint8_t i = 0U; i < view.pidCount; ++i) {
        SaabDiagPidView& pv = view.pids[i];
        if (pv.service == 0x1AU && pv.didOrPid == did) {
            pv.hasValue = true;
            pv.ok       = true;
            sdCopyStr(pv.formatted, sizeof(pv.formatted), formatted);
        }
    }
}

void populateActiveModuleIdent(SaabDiagActiveModuleView& view) {
    if (!g_ws) return;
    SaabDiagIdentView& id = view.ident;
    memset(&id, 0, sizeof(id));
    sdCopyStr(id.vin90, sizeof(id.vin90), "N/A");
    sdCopyStr(id.systemName97, sizeof(id.systemName97), "N/A");
    sdCopyStr(id.hwPnC1, sizeof(id.hwPnC1), "N/A");
    sdCopyStr(id.swEndPnCB, sizeof(id.swEndPnCB), "N/A");
    sdCopyStr(id.swPnC2, sizeof(id.swPnC2), "N/A");
    sdCopyStr(id.basePnCC, sizeof(id.basePnCC), "N/A");
    sdCopyStr(id.alphaCode, sizeof(id.alphaCode), "--");
    sdCopyStr(id.progDate99, sizeof(id.progDate99), "N/A");
    sdCopyStr(id.shopSerial98, sizeof(id.shopSerial98), "N/A");
    sdCopyStr(id.ecuAddrB0, sizeof(id.ecuAddrB0), "N/A");
    sdCopyStr(id.diagState9A, sizeof(id.diagState9A), "N/A");
    id.identRead = true;

    if (!view.commOk) return;

    uint8_t buf[64]{};
    size_t  len = 0U;
    auto rd1A = [&](uint8_t did) -> bool {
        len = 0U;
        if (!g_ws->vm.readIdentifierRaw(0x1AU, did, buf, len) || len == 0U || len > sizeof(buf)) {
            return false;
        }
        id.anyOk = true;
        return true;
    };

    if (rd1A(0x90U)) {
        formatIdentAsciiOrHex(buf, len, id.vin90, sizeof(id.vin90));
        prefillMatchingIdentPid(view, 0x90U, id.vin90);
    }
    if (rd1A(0x97U)) {
        formatIdentAsciiOrHex(buf, len, id.systemName97, sizeof(id.systemName97));
        prefillMatchingIdentPid(view, 0x97U, id.systemName97);
    }
    if (view.proto == SaabDiag::ProtocolType::ISO14230_KWP2000) {
        if (rd1A(0x91U)) formatIdentPartNum(buf, len, id.hwPnC1, sizeof(id.hwPnC1));
        if (rd1A(0x94U)) formatIdentPartNum(buf, len, id.swEndPnCB, sizeof(id.swEndPnCB));
        if (rd1A(0x95U)) formatIdentPartNum(buf, len, id.swPnC2, sizeof(id.swPnC2));
        if (rd1A(0x99U)) formatIdentBcdDate(buf, len, id.progDate99, sizeof(id.progDate99));
        if (rd1A(0x98U)) formatIdentAsciiOrHex(buf, len, id.shopSerial98, sizeof(id.shopSerial98));
        return;
    }

    if (rd1A(0xC1U)) {
        formatIdentPartNum(buf, len, id.hwPnC1, sizeof(id.hwPnC1));
        prefillMatchingIdentPid(view, 0xC1U, id.hwPnC1);
    } else if (rd1A(0xC4U) || rd1A(0x91U)) {
        formatIdentPartNum(buf, len, id.hwPnC1, sizeof(id.hwPnC1));
    }

    if (rd1A(0xCBU)) {
        formatIdentPartNum(buf, len, id.swEndPnCB, sizeof(id.swEndPnCB));
        prefillMatchingIdentPid(view, 0xCBU, id.swEndPnCB);
    }
    if (rd1A(0xC2U)) {
        formatIdentPartNum(buf, len, id.swPnC2, sizeof(id.swPnC2));
        prefillMatchingIdentPid(view, 0xC2U, id.swPnC2);
    } else if (rd1A(0xC0U)) {
        formatIdentAsciiOrHex(buf, len, id.swPnC2, sizeof(id.swPnC2));
    }
    if (rd1A(0xCCU)) {
        formatIdentPartNum(buf, len, id.basePnCC, sizeof(id.basePnCC));
        prefillMatchingIdentPid(view, 0xCCU, id.basePnCC);
    }

    char aEnd[12]  = "";
    char aBase[12] = "";
    if (rd1A(0xDBU)) {
        formatIdentAsciiOrHex(buf, len, aEnd, sizeof(aEnd));
        prefillMatchingIdentPid(view, 0xDBU, aEnd);
    }
    if (rd1A(0xDCU)) {
        formatIdentAsciiOrHex(buf, len, aBase, sizeof(aBase));
        prefillMatchingIdentPid(view, 0xDCU, aBase);
    }
    const bool okEnd  = (aEnd[0] != '\0' && strcmp(aEnd, "UNSET") != 0 && strcmp(aEnd, "N/A") != 0);
    const bool okBase = (aBase[0] != '\0' && strcmp(aBase, "UNSET") != 0 && strcmp(aBase, "N/A") != 0);
    if (okEnd && okBase && strcmp(aEnd, aBase) != 0) {
        snprintf(id.alphaCode, sizeof(id.alphaCode), "%s / %s", aEnd, aBase);
    } else if (okEnd) {
        sdCopyStr(id.alphaCode, sizeof(id.alphaCode), aEnd);
    } else if (okBase) {
        sdCopyStr(id.alphaCode, sizeof(id.alphaCode), aBase);
    } else if (rd1A(0xD9U)) {
        formatIdentAsciiOrHex(buf, len, id.alphaCode, sizeof(id.alphaCode));
    }

    if (rd1A(0x99U)) {
        formatIdentBcdDate(buf, len, id.progDate99, sizeof(id.progDate99));
        prefillMatchingIdentPid(view, 0x99U, id.progDate99);
    }
    if (rd1A(0x98U)) {
        formatIdentAsciiOrHex(buf, len, id.shopSerial98, sizeof(id.shopSerial98));
        prefillMatchingIdentPid(view, 0x98U, id.shopSerial98);
    }
    if ((strcmp(id.shopSerial98, "N/A") == 0 || strcmp(id.shopSerial98, "UNSET") == 0) && rd1A(0xB4U)) {
        formatIdentAsciiOrHex(buf, len, id.shopSerial98, sizeof(id.shopSerial98));
    }
    if (rd1A(0xB0U)) {
        snprintf(id.ecuAddrB0, sizeof(id.ecuAddrB0), "0x%02X", static_cast<unsigned>(buf[0]));
        prefillMatchingIdentPid(view, 0xB0U, id.ecuAddrB0);
    }
    if (rd1A(0x9AU)) {
        formatHexCompact(buf, len, 4U, id.diagState9A, sizeof(id.diagState9A));
        prefillMatchingIdentPid(view, 0x9AU, id.diagState9A);
    }

    char idSummary[96];
    snprintf(idSummary, sizeof(idSummary), "%s VIN=%s HW=%s SW=%s/%s ALPHA=%s",
             view.code, id.vin90, id.hwPnC1, id.swEndPnCB, id.swPnC2, id.alphaCode);
    appendMasterDiagLog("IDENT_1A", view.bus, view.reqId, view.respId, nullptr, 0U, nullptr, 0U, id.anyOk, idSummary);
}

void handleReadIdentInWorker() {
    if (!g_ws) return;
    auto* tmp = static_cast<SaabDiagActiveModuleView*>(
        heap_caps_calloc(1U, sizeof(SaabDiagActiveModuleView), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    if (!tmp) tmp = static_cast<SaabDiagActiveModuleView*>(heap_caps_calloc(1U, sizeof(SaabDiagActiveModuleView), MALLOC_CAP_8BIT));
    if (!tmp) return;

    xSemaphoreTake(g_stateMux, portMAX_DELAY);
    if (!g_ws->active.loaded) {
        xSemaphoreGive(g_stateMux);
        heap_caps_free(tmp);
        return;
    }
    *tmp = g_ws->active;
    setStatusLocked(true, "READING $1A IDENTIFICATION...");
    xSemaphoreGive(g_stateMux);

    if (!tmp->commOk && tmp->proto == SaabDiag::ProtocolType::GMLAN_ISOTP) {
        const uint8_t tpProbe[1] = { 0x3E };
        uint8_t rx[16];
        size_t  rxLen = 0U;
        tmp->commOk = g_ws->vm.gmlanTransceive(tpProbe, 1U, rx, rxLen, 260UL);
    }
    populateActiveModuleIdent(*tmp);

    xSemaphoreTake(g_stateMux, portMAX_DELAY);
    if (g_ws->active.loaded && strcmp(g_ws->active.moduleId, tmp->moduleId) == 0) {
        g_ws->active.commOk = tmp->commOk || tmp->ident.anyOk;
        g_ws->active.ident  = tmp->ident;
        for (uint8_t i = 0U; i < g_ws->active.pidCount && i < tmp->pidCount; ++i) {
            if (tmp->pids[i].hasValue && tmp->pids[i].ok) {
                g_ws->active.pids[i] = tmp->pids[i];
            }
        }
        setStatusLocked(false, tmp->ident.anyOk ? "ECU IDENTIFICATION ($1A) READ OK" : "NO $1A IDENTIFICATION REPLY");
    } else {
        setStatusLocked(false, "MODULE CHANGED");
    }
    xSemaphoreGive(g_stateMux);
    heap_caps_free(tmp);
}

void handleOpenModuleInWorker(int modIdx) {
    if (!g_ws) return;
    closeActiveModuleInWorker(false);

    char rawShard[56]  = "";
    char modId[36]     = "";
    char codeLbl[12]   = "";
    char baseDir[48]   = "/SAAB_DIAG";
    xSemaphoreTake(g_stateMux, portMAX_DELAY);
    if (modIdx < 0 || modIdx >= static_cast<int>(g_ws->moduleCount)) {
        setStatusLocked(false, "INVALID MODULE INDEX");
        xSemaphoreGive(g_stateMux);
        return;
    }
    g_ws->status.lastOpenModIdx = static_cast<int16_t>(modIdx);
    g_ws->status.shardErr       = false;
    sdCopyStr(rawShard, sizeof(rawShard), g_ws->modules[modIdx].shardFile);
    sdCopyStr(modId, sizeof(modId), g_ws->modules[modIdx].moduleId);
    sdCopyStr(codeLbl, sizeof(codeLbl), g_ws->modules[modIdx].code);
    sdCopyStr(baseDir, sizeof(baseDir), g_ws->activeBaseDir);
    char openMsg[64];
    snprintf(openMsg, sizeof(openMsg), "OPENING %s SHARD...", codeLbl);
    setStatusLocked(true, openMsg);
    xSemaphoreGive(g_stateMux);

    char cand0[64] = "";
    char cand1[64] = "";
    char cand2[64] = "";
    char cand3[64] = "";
    char cand4[64] = "";
    char cand5[64] = "";
    if (rawShard[0] == '/') {
        sdCopyStr(cand0, sizeof(cand0), rawShard);
    } else if (rawShard[0] != '\0') {
        snprintf(cand0, sizeof(cand0), "%s/%s", baseDir, rawShard);
    }
    snprintf(cand1, sizeof(cand1), "%s/modules/%s.json", baseDir, modId);
    snprintf(cand2, sizeof(cand2), "/SAAB_DIAG/modules/%s.json", modId);
    snprintf(cand3, sizeof(cand3), "/saab_diag/modules/%s.json", modId);
    snprintf(cand4, sizeof(cand4), "/SD_CARD_READY/SAAB_DIAG/modules/%s.json", modId);
    snprintf(cand5, sizeof(cand5), "/SD_CARD_READY/saab_diag/modules/%s.json", modId);

    const char* const kShardFallbacks[] = { cand0, cand1, cand2, cand3, cand4, cand5 };
    const char* expectedPath = (cand0[0] != '\0') ? cand0 : cand2;

    if (isSdHeldByUsbMsc() || !saabDiagEnsureSdMounted()) {
        xSemaphoreTake(g_stateMux, portMAX_DELAY);
        g_ws->status.sdMounted = false;
        g_ws->status.shardErr  = true;
        sdCopyStr(g_ws->status.missingPath, sizeof(g_ws->status.missingPath), expectedPath);
        setStatusLocked(false, isSdHeldByUsbMsc() ? "SD MOUNTED TO PC (EJECT FIRST)" : "SD CARD NOT MOUNTED");
        xSemaphoreGive(g_stateMux);
        return;
    }

    char shardPath[64] = "";
    if (!resolveExistingSdPath(kShardFallbacks,
                               sizeof(kShardFallbacks) / sizeof(kShardFallbacks[0]),
                               shardPath,
                               sizeof(shardPath))) {
        xSemaphoreTake(g_stateMux, portMAX_DELAY);
        g_ws->status.sdMounted = true;
        g_ws->status.shardErr  = true;
        sdCopyStr(g_ws->status.missingPath, sizeof(g_ws->status.missingPath), expectedPath);
        setStatusLocked(false, "MISSING PROFILE SHARD");
        xSemaphoreGive(g_stateMux);
        return;
    }

    char err[64] = "";
    if (!loadJsonFromSdToPsram(shardPath, g_ws->moduleDoc, err, sizeof(err))) {
        xSemaphoreTake(g_stateMux, portMAX_DELAY);
        g_ws->status.sdMounted = saabDiagEnsureSdMounted();
        g_ws->status.shardErr  = true;
        sdCopyStr(g_ws->status.missingPath, sizeof(g_ws->status.missingPath), shardPath);
        setStatusLocked(false, err[0] ? err : "SHARD LOAD FAILED");
        xSemaphoreGive(g_stateMux);
        return;
    }

    JsonObjectConst mod = g_ws->moduleDoc["module"];
    if (mod.isNull()) {
        xSemaphoreTake(g_stateMux, portMAX_DELAY);
        g_ws->status.shardErr = true;
        sdCopyStr(g_ws->status.missingPath, sizeof(g_ws->status.missingPath), shardPath);
        setStatusLocked(false, "INVALID MODULE SHARD");
        xSemaphoreGive(g_stateMux);
        return;
    }

    auto* view = static_cast<SaabDiagActiveModuleView*>(
        heap_caps_calloc(1U, sizeof(SaabDiagActiveModuleView), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    if (!view) {
        view = static_cast<SaabDiagActiveModuleView*>(heap_caps_calloc(1U, sizeof(SaabDiagActiveModuleView), MALLOC_CAP_8BIT));
    }
    if (!view) {
        xSemaphoreTake(g_stateMux, portMAX_DELAY);
        setStatusLocked(false, "OUT OF MEMORY");
        xSemaphoreGive(g_stateMux);
        return;
    }

    view->activeActIdx   = -1;
    view->cfgEdit.cfgIdx = -1;
    sdCopyStr(view->moduleId, sizeof(view->moduleId), mod["module_id"] | "");
    sdCopyStr(view->code, sizeof(view->code), mod["code"] | "?");
    sdCopyStr(view->name, sizeof(view->name), mod["name"] | view->code);
    view->bus = SaabDiag::SaabDiagVM::parseBusType(mod["bus"] | "");
    const char* protoStr = mod["protocol"] | "GMLAN_ISOTP";
    view->proto = (strcmp(protoStr, "ISO14230_KWP2000") == 0)
                      ? SaabDiag::ProtocolType::ISO14230_KWP2000
                      : SaabDiag::ProtocolType::GMLAN_ISOTP;
    view->baudRate    = mod["baud_rate"] | ((view->bus == SaabDiag::BusType::PBUS_500K) ? 500000UL : 33333UL);
    view->reqId       = static_cast<uint16_t>(SaabDiag::SaabDiagVM::parseHexU32(mod["req_id"] | "0x000"));
    view->respId      = static_cast<uint16_t>(SaabDiag::SaabDiagVM::parseHexU32(mod["resp_id"] | "0x000"));
    view->uudtId      = static_cast<uint16_t>(SaabDiag::SaabDiagVM::parseHexU32(mod["uudt_id"] | "0x000"));
    view->wakeupId    = static_cast<uint16_t>(SaabDiag::SaabDiagVM::parseHexU32(mod["wakeup_id"] | "0x000"));
    view->keepAliveMs = static_cast<uint16_t>(mod["tester_present"]["interval_ms"] | 2500);
    bool obd03Fb      = false;
    view->dtcStatusMask = lookupDtcStatusMask(mod["dtc_profile_id"] | "", obd03Fb);

    for (JsonObjectConst p : g_ws->moduleDoc["live_data_pids"].as<JsonArrayConst>()) {
        if (view->pidCount >= SAAB_DIAG_MAX_PIDS) break;
        SaabDiagPidView& pv = view->pids[view->pidCount++];
        sdCopyStr(pv.name, sizeof(pv.name), p["name"] | p["id"] | "PID");
        pv.service  = static_cast<uint8_t>(SaabDiag::SaabDiagVM::parseHexU32(p["service"] | "0x1A"));
        pv.didOrPid = static_cast<uint16_t>(SaabDiag::SaabDiagVM::parseHexU32(p["did_or_pid"] | "0x00"));
        sdCopyStr(pv.unit, sizeof(pv.unit), p["unit"] | "");
        pv.hasValue = false;
        pv.ok       = false;
        sdCopyStr(pv.formatted, sizeof(pv.formatted), "---");
    }

    for (JsonObjectConst a : g_ws->moduleDoc["actuator_tests"].as<JsonArrayConst>()) {
        if (view->actCount >= SAAB_DIAG_MAX_ACTS) break;
        SaabDiagActuatorView& av = view->acts[view->actCount++];
        sdCopyStr(av.name, sizeof(av.name), a["name"] | a["id"] | "ACTUATOR");
        av.service     = static_cast<uint8_t>(SaabDiag::SaabDiagVM::parseHexU32(a["service"] | "0xAE"));
        av.cpid        = static_cast<uint8_t>(SaabDiag::SaabDiagVM::parseHexU32(a["cpid"] | "0x01"));
        sdCopyStr(av.activateHex, sizeof(av.activateHex), a["control_bytes_activate"] | "0xFF00");
        sdCopyStr(av.releaseHex, sizeof(av.releaseHex), a["control_bytes_release"] | "0x0000");
        av.keepAliveMs = static_cast<uint16_t>(a["keep_alive_3e_ms"] | view->keepAliveMs);
    }

    for (JsonObjectConst c : g_ws->moduleDoc["configurations_3b"].as<JsonArrayConst>()) {
        if (view->cfgCount >= SAAB_DIAG_MAX_CFGS) break;
        SaabDiagCfgItemView& cv = view->cfgs[view->cfgCount++];
        sdCopyStr(cv.name, sizeof(cv.name), c["name"] | c["id"] | "CONFIG");
        cv.did             = static_cast<uint8_t>(SaabDiag::SaabDiagVM::parseHexU32(c["did"] | "0x00"));
        cv.didLen          = static_cast<uint8_t>(c["did_length_bytes"] | 0);
        cv.byteIdx         = static_cast<uint8_t>(c["byte_index"] | 0);
        cv.bitmask         = static_cast<uint8_t>(SaabDiag::SaabDiagVM::parseHexU32(c["bitmask"] | "0x00"));
        cv.verified        = c["verified"] | false;
        cv.readOnlyPreview = c["read_only_preview"] | true;
        cv.requiresSec27   = c["requires_security_27"] | false;
        uint8_t nOpt = 0U;
        JsonObjectConst om = c["options_masked"];
        if (!om.isNull() && om.size() > 0U) {
            nOpt = static_cast<uint8_t>(om.size() > 255U ? 255U : om.size());
        } else {
            JsonObjectConst op = c["options"];
            nOpt = static_cast<uint8_t>(op.size() > 255U ? 255U : op.size());
        }
        cv.optionCount = nOpt;
    }

    bool commOk = false;
    bool kaOn   = false;
    char statusMsg[64] = "";

    if (view->proto == SaabDiag::ProtocolType::ISO14230_KWP2000) {
        const uint8_t pin = static_cast<uint8_t>(mod["obd_pin"] | 8);
        const uint8_t tgt = static_cast<uint8_t>(SaabDiag::SaabDiagVM::parseHexU32(mod["target_addr"] | "0x41"));
        const uint8_t src = static_cast<uint8_t>(SaabDiag::SaabDiagVM::parseHexU32(mod["source_addr"] | "0xF1"));
        g_ws->vm.selectKlineChannel(view->moduleId, view->bus, pin, tgt, src);
        commOk = g_ws->vm.kwpFastInit();
        snprintf(statusMsg, sizeof(statusMsg), "%s: K-LINE STUB (EXT HW READY)", view->code);
    } else {
        if (!g_ws->hal.canConfigure(view->bus, view->baudRate)) {
            snprintf(statusMsg, sizeof(statusMsg), "%s: C6 BRIDGE OFFLINE / BUS BUSY", view->code);
        } else {
            const uint16_t effWake = (view->bus == SaabDiag::BusType::IBUS_33K3) ? view->wakeupId : 0U;
            g_ws->vm.selectGmlanChannel(view->moduleId, view->bus, view->reqId, view->respId, view->uudtId, effWake);
            g_ws->vm.setKeepAlive(true, view->keepAliveMs);
            kaOn = true;

            // IMPORTANT: Do NOT send GMLAN $10 0x02 on module open! In GMW3110, $10 0x02 is
            // InitiateDiagnosticOperation(disableAllDTCs), which suppresses DTC reporting or returns NRC 0x22.
            // Verify live ECU presence cleanly with $3E TesterPresent (or $1A 0x9A / $1A 0x90 fallback).
            const uint8_t tpProbe[1] = { 0x3E };
            uint8_t rx[32];
            size_t  rxLen = 0U;
            commOk = g_ws->vm.gmlanTransceive(tpProbe, 1U, rx, rxLen, 280UL);
            if (!commOk) {
                const uint8_t idProbe[2] = { 0x1A, 0x9A };
                commOk = g_ws->vm.gmlanTransceive(idProbe, 2U, rx, rxLen, 300UL) || (g_ws->vm.lastNrc() != 0U);
            }
            snprintf(statusMsg, sizeof(statusMsg), "%s %s (0x%03X->0x%03X UUDT:0x%03X)",
                     view->code,
                     commOk ? "ONLINE" : "READY (NO $3E/$1A ACK)",
                     static_cast<unsigned>(view->reqId),
                     static_cast<unsigned>(view->respId),
                     static_cast<unsigned>(g_ws->vm.activeUudtId()));
            appendMasterDiagLog("MODULE_OPEN", view->bus, view->reqId, view->respId, tpProbe, 1U, rx, rxLen, commOk, statusMsg);
        }
    }

    view->loaded = true;
    view->commOk = commOk;
    if (commOk) {
        xSemaphoreTake(g_stateMux, portMAX_DELAY);
        char idWait[64];
        snprintf(idWait, sizeof(idWait), "READING %s $1A IDENTIFICATION...", view->code);
        setStatusLocked(true, idWait);
        xSemaphoreGive(g_stateMux);
        populateActiveModuleIdent(*view);
    }

    xSemaphoreTake(g_stateMux, portMAX_DELAY);
    g_ws->active              = *view;
    g_ws->activeObd03Fallback = obd03Fb;
    g_ws->pidSessionLogged    = false;
    g_ws->status.sdMounted    = true;
    g_ws->status.shardErr     = false;
    g_ws->status.missingPath[0] = '\0';
    g_ws->status.keepAliveActive = kaOn;
    setStatusLocked(false, statusMsg);
    xSemaphoreGive(g_stateMux);

    heap_caps_free(view);
}

void handleReadDtcsInWorker() {
    if (!g_ws) return;
    bool loaded = false;
    uint8_t mask = 0x12U;
    bool obd03Fb = false;
    SaabDiag::ProtocolType proto = SaabDiag::ProtocolType::GMLAN_ISOTP;

    xSemaphoreTake(g_stateMux, portMAX_DELAY);
    loaded  = g_ws->active.loaded;
    mask    = g_ws->active.dtcStatusMask;
    proto   = g_ws->active.proto;
    obd03Fb = g_ws->activeObd03Fallback;
    if (loaded) {
        setStatusLocked(true, "READING FAULT CODES ($A9 $81 UUDT)...");
    }
    xSemaphoreGive(g_stateMux);
    if (!loaded) return;

    SaabDiag::DtcEntry* raw = g_ws->scratchRawDtcs;
    memset(raw, 0, sizeof(g_ws->scratchRawDtcs));
    bool dtcCommOk = false;
    size_t cnt = g_ws->vm.readModuleDtcs(raw, SAAB_DIAG_MAX_DTCS, mask, &dtcCommOk);

    // Powertrain OBD Service $03 fallback when $A9 returns 0 codes
    if (cnt == 0U && obd03Fb && proto == SaabDiag::ProtocolType::GMLAN_ISOTP) {
        const uint8_t obdReq[1] = { 0x03 };
        uint8_t* rx = g_ws->scratchPdu;
        size_t   rxLen = 0U;
        if (g_ws->vm.gmlanTransceive(obdReq, 1U, rx, rxLen, 700UL) && rxLen >= 2U && rx[0] == 0x43U) {
            dtcCommOk = true;
            for (size_t pos = 2U; pos + 1U < rxLen && cnt < SAAB_DIAG_MAX_DTCS; pos += 2U) {
                const uint16_t r16 = static_cast<uint16_t>((static_cast<uint16_t>(rx[pos]) << 8U) | rx[pos + 1U]);
                if (r16 == 0x0000U) continue;
                raw[cnt].rawCode     = r16;
                raw[cnt].symptomByte = 0x00U;
                raw[cnt].statusByte  = 0xAFU;
                SaabDiag::SaabDiagVM::formatSaeDtc(r16, raw[cnt].code);
                cnt++;
            }
            appendMasterDiagLog("DTC_READ_OBD03", g_ws->vm.activeBus(), g_ws->vm.activeReqId(), g_ws->vm.activeRespId(),
                                obdReq, 1U, rx, rxLen, true, "OBD $03 FALLBACK");
        }
    }

    SaabDiagDtcView* enriched = g_ws->scratchEnrichedDtcs;
    memset(enriched, 0, sizeof(g_ws->scratchEnrichedDtcs));
    for (size_t i = 0U; i < cnt; ++i) {
        SaabDiagDtcView& d = enriched[i];
        sdCopyStr(d.code, sizeof(d.code), raw[i].code);
        d.rawCode     = raw[i].rawCode;
        d.symptomByte = raw[i].symptomByte;
        d.statusByte  = raw[i].statusByte;
        formatDtcStatusText(d.statusByte, d.stateStr, sizeof(d.stateStr));
        sdCopyStr(d.symptomStr, sizeof(d.symptomStr), gmwFailureTypeString(d.symptomByte));
        sdCopyStr(d.desc, sizeof(d.desc), lookupSaabDtcDesc(d.code, d.symptomByte));

        char itemLog[120];
        snprintf(itemLog, sizeof(itemLog), "%s-%02X [0x%02X %s] %s",
                 d.code, static_cast<unsigned>(d.symptomByte),
                 static_cast<unsigned>(d.statusByte), d.stateStr, d.desc);
        appendMasterDiagLog("DTC_ITEM", g_ws->vm.activeBus(), g_ws->vm.activeReqId(), g_ws->vm.activeUudtId(),
                            nullptr, 0U, nullptr, 0U, true, itemLog);
    }

    xSemaphoreTake(g_stateMux, portMAX_DELAY);
    g_ws->active.dtcScanned = true;
    g_ws->active.dtcCount   = static_cast<uint8_t>(cnt);
    if (dtcCommOk) g_ws->active.commOk = true;
    memcpy(g_ws->active.dtcs, enriched, sizeof(g_ws->active.dtcs));
    char msg[64];
    if (!dtcCommOk && cnt == 0U) {
        snprintf(msg, sizeof(msg), "NO DTC REPLY FROM %s (CHECK IGNITION)", g_ws->active.code);
    } else {
        snprintf(msg, sizeof(msg), "%u FAULT CODE%s READ", static_cast<unsigned>(cnt), (cnt == 1U) ? "" : "S");
    }
    setStatusLocked(false, msg);
    xSemaphoreGive(g_stateMux);
}

void handleClearDtcsInWorker() {
    if (!g_ws) return;
    bool loaded = false;
    SaabDiag::ProtocolType proto = SaabDiag::ProtocolType::GMLAN_ISOTP;
    xSemaphoreTake(g_stateMux, portMAX_DELAY);
    loaded = g_ws->active.loaded;
    proto  = g_ws->active.proto;
    if (loaded) {
        setStatusLocked(true, (proto == SaabDiag::ProtocolType::ISO14230_KWP2000)
                                  ? "CLEARING FAULT CODES ($14)..."
                                  : "CLEARING FAULT CODES ($A4 / $04)...");
    }
    xSemaphoreGive(g_stateMux);
    if (!loaded) return;

    const bool ok = g_ws->vm.clearModuleDtcs();
    if (ok) {
        g_ws->hal.delayMs(100);
        handleReadDtcsInWorker();
        xSemaphoreTake(g_stateMux, portMAX_DELAY);
        char msg[64];
        snprintf(msg, sizeof(msg), "DTCs CLEARED (%s) · %u REMAINING",
                 (proto == SaabDiag::ProtocolType::ISO14230_KWP2000) ? "$14" : "$A4/$04",
                 static_cast<unsigned>(g_ws->active.dtcCount));
        setStatusLocked(false, msg);
        xSemaphoreGive(g_stateMux);
    } else {
        xSemaphoreTake(g_stateMux, portMAX_DELAY);
        setStatusLocked(false, "CLEAR DTCs REJECTED / NO REPLY");
        xSemaphoreGive(g_stateMux);
    }
}

void handlePollPidsInWorker(uint8_t startIdx, uint8_t reqCount) {
    if (!g_ws) return;
    uint8_t totalPids = 0U;
    xSemaphoreTake(g_stateMux, portMAX_DELAY);
    if (!g_ws->active.loaded) {
        xSemaphoreGive(g_stateMux);
        return;
    }
    totalPids = g_ws->active.pidCount;
    xSemaphoreGive(g_stateMux);

    if (totalPids == 0U || startIdx >= totalPids) return;
    const uint8_t endIdx = static_cast<uint8_t>(
        ((static_cast<uint16_t>(startIdx) + reqCount) > totalPids) ? totalPids : (startIdx + reqCount));

    JsonArrayConst pidArr = g_ws->moduleDoc["live_data_pids"].as<JsonArrayConst>();
    if (pidArr.isNull()) return;

    // Cache up to 6 raw (service, didOrPid) responses per poll pass so multi-bitfield PIDs don't re-poll
    struct RawDidCache {
        bool     used;
        bool     ok;
        uint8_t  svc;
        uint16_t did;
        size_t   len;
        uint8_t  data[SaabDiag::SaabDiagVM::MAX_PDU_LEN];
    };
    auto* cache = static_cast<RawDidCache*>(
        heap_caps_calloc(6U, sizeof(RawDidCache), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    if (!cache) cache = static_cast<RawDidCache*>(heap_caps_calloc(6U, sizeof(RawDidCache), MALLOC_CAP_8BIT));
    if (!cache) return;

    QueueHandle_t cmdQ = g_cmdQ.load(std::memory_order_acquire);
    uint8_t okCnt   = 0U;
    uint8_t doneCnt = 0U;
    for (uint8_t idx = startIdx; idx < endIdx; ++idx) {
        // Yield immediately if user tapped Back, Stop, DTCs, Config, or Exit so UI never starves
        if (cmdQ && uxQueueMessagesWaiting(cmdQ) > 0U) {
            break;
        }
        if (idx >= pidArr.size()) break;
        doneCnt++;
        JsonObjectConst pidDef = pidArr[idx];
        const uint8_t  svc = static_cast<uint8_t>(SaabDiag::SaabDiagVM::parseHexU32(pidDef["service"] | "0x1A"));
        const uint16_t did = static_cast<uint16_t>(SaabDiag::SaabDiagVM::parseHexU32(pidDef["did_or_pid"] | "0x00"));

        RawDidCache* slot = nullptr;
        for (size_t c = 0U; c < 6U; ++c) {
            if (cache[c].used && cache[c].svc == svc && cache[c].did == did) {
                slot = &cache[c];
                break;
            }
        }
        if (!slot) {
            for (size_t c = 0U; c < 6U; ++c) {
                if (!cache[c].used) {
                    slot = &cache[c];
                    break;
                }
            }
            if (!slot) slot = &cache[0];
            slot->used = true;
            slot->svc  = svc;
            slot->did  = did;
            slot->len  = 0U;
            slot->ok   = g_ws->vm.readIdentifierRaw(svc, did, slot->data, slot->len);
        }

        SaabDiag::PidValue val{};
        val.ok = false;
        if (slot->ok) {
            val = SaabDiag::SaabDiagVM::evaluatePidPayload(pidDef, slot->data, slot->len);
        }
        if (val.ok) okCnt++;

        xSemaphoreTake(g_stateMux, portMAX_DELAY);
        if (g_ws->active.loaded && idx < g_ws->active.pidCount) {
            SaabDiagPidView& pv = g_ws->active.pids[idx];
            pv.hasValue = true;
            pv.ok       = val.ok;
            sdCopyStr(pv.formatted, sizeof(pv.formatted), val.ok ? val.formatted : "NO DATA");
            if (val.ok) g_ws->active.commOk = true;
            bumpStateSeqLocked();
        }
        xSemaphoreGive(g_stateMux);
    }

    heap_caps_free(cache);

    xSemaphoreTake(g_stateMux, portMAX_DELAY);
    char msg[64];
    snprintf(msg, sizeof(msg), "LIVE DATA: %u/%u OK",
             static_cast<unsigned>(okCnt),
             static_cast<unsigned>((doneCnt > 0U) ? doneCnt : (endIdx - startIdx)));
    const bool logSnap = !g_ws->pidSessionLogged;
    g_ws->pidSessionLogged = true;
    setStatusLocked(false, msg);
    xSemaphoreGive(g_stateMux);

    if (logSnap) {
        appendMasterDiagLog("PID_SNAPSHOT", g_ws->vm.activeBus(), g_ws->vm.activeReqId(), g_ws->vm.activeRespId(),
                            nullptr, 0U, nullptr, 0U, okCnt > 0U, msg);
    }
}

void handleActuatorInWorker(uint8_t actIdx, bool activate) {
    if (!g_ws) return;
    uint8_t actCount = 0U;
    int8_t  prevAct  = -1;
    uint16_t modKaMs = 2500U;
    uint16_t actKaMs = 2000U;

    xSemaphoreTake(g_stateMux, portMAX_DELAY);
    if (!g_ws->active.loaded || actIdx >= g_ws->active.actCount) {
        xSemaphoreGive(g_stateMux);
        return;
    }
    actCount = g_ws->active.actCount;
    prevAct  = g_ws->active.activeActIdx;
    modKaMs  = g_ws->active.keepAliveMs;
    actKaMs  = g_ws->active.acts[actIdx].keepAliveMs;
    setStatusLocked(true, activate ? "SENDING $AE ACTIVATE..." : "SENDING $AE RELEASE...");
    xSemaphoreGive(g_stateMux);
    (void)actCount;

    JsonArrayConst acts = g_ws->moduleDoc["actuator_tests"].as<JsonArrayConst>();
    if (acts.isNull() || actIdx >= acts.size()) return;

    // Release any previously active CPID before activating a different CPID
    if (activate && prevAct >= 0 && prevAct != static_cast<int8_t>(actIdx) && static_cast<size_t>(prevAct) < acts.size()) {
        (void)g_ws->vm.runActuatorTest(acts[static_cast<size_t>(prevAct)], false);
    }

    const bool ok = g_ws->vm.runActuatorTest(acts[actIdx], activate);
    if (ok && activate) {
        uint32_t ka = (actKaMs > 0U) ? actKaMs : SaabDiag::SaabDiagVM::ACTUATOR_KEEPALIVE_MS;
        if (ka > SaabDiag::SaabDiagVM::ACTUATOR_KEEPALIVE_MS) {
            ka = SaabDiag::SaabDiagVM::ACTUATOR_KEEPALIVE_MS;
        }
        g_ws->vm.setKeepAlive(true, ka);
    } else if (!activate) {
        if (g_ws->active.proto == SaabDiag::ProtocolType::GMLAN_ISOTP) {
            (void)g_ws->vm.returnToNormalMode20();
        }
        g_ws->vm.setKeepAlive(true, modKaMs);
    }

    xSemaphoreTake(g_stateMux, portMAX_DELAY);
    if (ok) {
        g_ws->active.activeActIdx = activate ? static_cast<int8_t>(actIdx) : -1;
        g_ws->status.keepAliveActive = true;
    } else if (!activate && prevAct == static_cast<int8_t>(actIdx)) {
        g_ws->active.activeActIdx = -1;
    }
    char msg[64];
    snprintf(msg, sizeof(msg), "CPID 0x%02X %s %s",
             static_cast<unsigned>(g_ws->active.acts[actIdx].cpid),
             activate ? "ACTIVATE" : "RELEASE",
             ok ? "OK ($EE)" : "REJECTED");
    setStatusLocked(false, msg);
    xSemaphoreGive(g_stateMux);
}

void decodeCfgValueLabel(JsonObjectConst cfgDef, uint8_t maskedVal, char* outLbl, size_t cap) {
    char keyUpper[8];
    char keyLower[8];
    snprintf(keyUpper, sizeof(keyUpper), "0x%02X", static_cast<unsigned>(maskedVal));
    snprintf(keyLower, sizeof(keyLower), "0x%02x", static_cast<unsigned>(maskedVal));
    JsonObjectConst v2l = cfgDef["value_to_label"];
    if (!v2l.isNull()) {
        const char* lbl = v2l[keyUpper] | static_cast<const char*>(nullptr);
        if (!lbl) lbl = v2l[keyLower] | static_cast<const char*>(nullptr);
        if (lbl && lbl[0]) {
            sdCopyStr(outLbl, cap, lbl);
            return;
        }
    }
    snprintf(outLbl, cap, "UNMAPPED (0x%02X)", static_cast<unsigned>(maskedVal));
}

void handleReadCfg3BInWorker(uint8_t cfgIdx) {
    if (!g_ws) return;
    xSemaphoreTake(g_stateMux, portMAX_DELAY);
    if (!g_ws->active.loaded || cfgIdx >= g_ws->active.cfgCount) {
        xSemaphoreGive(g_stateMux);
        return;
    }
    setStatusLocked(true, "READING VARIANT DID ($1A)...");
    xSemaphoreGive(g_stateMux);

    JsonArrayConst cfgs = g_ws->moduleDoc["configurations_3b"].as<JsonArrayConst>();
    if (cfgs.isNull() || cfgIdx >= cfgs.size()) return;
    JsonObjectConst cfgDef = cfgs[cfgIdx];

    SaabDiagCfgEditView& edit = g_ws->scratchCfgEdit;
    memset(&edit, 0, sizeof(edit));
    edit.cfgIdx          = static_cast<int>(cfgIdx);
    edit.did             = static_cast<uint8_t>(SaabDiag::SaabDiagVM::parseHexU32(cfgDef["did"] | "0x00"));
    edit.byteIdx         = static_cast<uint8_t>(cfgDef["byte_index"] | 0);
    edit.bitmask         = static_cast<uint8_t>(SaabDiag::SaabDiagVM::parseHexU32(cfgDef["bitmask"] | "0x00"));
    edit.verified        = cfgDef["verified"] | false;
    edit.readOnlyPreview = cfgDef["read_only_preview"] | true;
    edit.matchedOptIdx   = 0;

    JsonObjectConst om = cfgDef["options_masked"];
    JsonObjectConst optSrc = (!om.isNull() && om.size() > 0U) ? om : cfgDef["options"].as<JsonObjectConst>();
    for (JsonPairConst kv : optSrc) {
        if (edit.optionCount >= SAAB_DIAG_MAX_CFG_OPTS) break;
        SaabDiagCfgOptionView& ov = edit.options[edit.optionCount++];
        sdCopyStr(ov.key, sizeof(ov.key), kv.key().c_str());
        const char* hx = kv.value().as<const char*>();
        const uint8_t rawOpt = static_cast<uint8_t>(SaabDiag::SaabDiagVM::parseHexU32(hx ? hx : "0x00"));
        ov.maskedVal = static_cast<uint8_t>(rawOpt & edit.bitmask);
        snprintf(ov.hexStr, sizeof(ov.hexStr), "0x%02X", static_cast<unsigned>(ov.maskedVal));
    }

    const char* reqSess = cfgDef["requires_session"] | "";
    const char* colon   = strchr(reqSess, ':');
    if (colon && g_ws->active.proto != SaabDiag::ProtocolType::GMLAN_ISOTP) {
        (void)g_ws->vm.startDiagnosticSession(static_cast<uint8_t>(SaabDiag::SaabDiagVM::parseHexU32(colon + 1)));
    }

    size_t rawLen = 0U;
    const bool rOk = g_ws->vm.readIdentifierRaw(0x1AU, edit.did, edit.rawBytes, rawLen);
    const uint8_t didReq[2] = { 0x1A, edit.did };
    appendMasterDiagLog("CFG_1A_READ", g_ws->vm.activeBus(), g_ws->vm.activeReqId(), g_ws->vm.activeRespId(),
                        didReq, 2U, edit.rawBytes, rawLen, rOk, edit.readOk ? "DID READ OK" : "DID READ");
    edit.readValid = true;
    edit.readOk    = rOk && (rawLen > edit.byteIdx) && (rawLen <= sizeof(edit.rawBytes));
    if (edit.readOk) {
        edit.rawLen        = static_cast<uint8_t>(rawLen);
        edit.currentMasked = static_cast<uint8_t>(edit.rawBytes[edit.byteIdx] & edit.bitmask);
        decodeCfgValueLabel(cfgDef, edit.currentMasked, edit.currentLabel, sizeof(edit.currentLabel));
        for (uint8_t i = 0U; i < edit.optionCount; ++i) {
            if (edit.options[i].maskedVal == edit.currentMasked) {
                edit.matchedOptIdx = static_cast<int>(i);
                break;
            }
        }
    } else {
        sdCopyStr(edit.currentLabel, sizeof(edit.currentLabel), "DID READ FAILED ($1A)");
    }

    xSemaphoreTake(g_stateMux, portMAX_DELAY);
    g_ws->active.cfgEdit = edit;
    char msg[64];
    if (edit.readOk) {
        snprintf(msg, sizeof(msg), "DID 0x%02X[B%u] = 0x%02X (MASK 0x%02X -> 0x%02X)",
                 static_cast<unsigned>(edit.did),
                 static_cast<unsigned>(edit.byteIdx),
                 static_cast<unsigned>(edit.rawBytes[edit.byteIdx]),
                 static_cast<unsigned>(edit.bitmask),
                 static_cast<unsigned>(edit.currentMasked));
    } else {
        snprintf(msg, sizeof(msg), "DID 0x%02X READ FAILED", static_cast<unsigned>(edit.did));
    }
    setStatusLocked(false, msg);
    xSemaphoreGive(g_stateMux);
}

void handleWriteCfg3BInWorker(uint8_t cfgIdx, uint8_t optIdx, bool forcePreview) {
    if (!g_ws) return;
    char optKey[36] = "";
    bool previewMode = forcePreview;

    xSemaphoreTake(g_stateMux, portMAX_DELAY);
    if (!g_ws->active.loaded || cfgIdx >= g_ws->active.cfgCount ||
        g_ws->active.cfgEdit.cfgIdx != static_cast<int>(cfgIdx) ||
        optIdx >= g_ws->active.cfgEdit.optionCount) {
        xSemaphoreGive(g_stateMux);
        return;
    }
    sdCopyStr(optKey, sizeof(optKey), g_ws->active.cfgEdit.options[optIdx].key);
    previewMode = forcePreview || (!g_ws->active.cfgEdit.verified) || g_ws->active.cfgEdit.readOnlyPreview;
    setStatusLocked(true, previewMode ? "COMPUTING RMW PREVIEW..." : "WRITING $3B VARIANT CODING...");
    xSemaphoreGive(g_stateMux);

    // Parked safety interlock on live $3B writes
    if (!previewMode) {
        VehicleStateSnapshot snap{};
        readSnapshot(snap);
        const uint32_t now = millis();
        const bool busLive = (snap.lastTelemMs != 0U) && ((now - snap.lastTelemMs) < 2500UL);
        if (busLive && snap.speedKph10 > 0U) {
            xSemaphoreTake(g_stateMux, portMAX_DELAY);
            setStatusLocked(false, "BLOCKED: VEHICLE MUST BE PARKED (0 KM/H)");
            xSemaphoreGive(g_stateMux);
            return;
        }
    }

    JsonArrayConst cfgs = g_ws->moduleDoc["configurations_3b"].as<JsonArrayConst>();
    if (cfgs.isNull() || cfgIdx >= cfgs.size()) return;
    JsonObjectConst cfgDef = cfgs[cfgIdx];

    const SaabDiag::ConfigWriteResult res = g_ws->vm.applyConfiguration3B(cfgDef, optKey, forcePreview);

    xSemaphoreTake(g_stateMux, portMAX_DELAY);
    g_ws->active.cfgEdit.hasWriteResult = true;
    g_ws->active.cfgEdit.writeResult    = res;
    if (res.ok && res.dataLen > g_ws->active.cfgEdit.byteIdx && res.dataLen <= sizeof(g_ws->active.cfgEdit.rawBytes)) {
        if (!res.previewOnly) {
            g_ws->active.cfgEdit.rawLen = static_cast<uint8_t>(res.dataLen);
            memcpy(g_ws->active.cfgEdit.rawBytes, res.afterBytes, res.dataLen);
            g_ws->active.cfgEdit.currentMasked =
                static_cast<uint8_t>(res.afterBytes[g_ws->active.cfgEdit.byteIdx] & g_ws->active.cfgEdit.bitmask);
            decodeCfgValueLabel(cfgDef,
                                g_ws->active.cfgEdit.currentMasked,
                                g_ws->active.cfgEdit.currentLabel,
                                sizeof(g_ws->active.cfgEdit.currentLabel));
            g_ws->active.cfgEdit.matchedOptIdx = static_cast<int>(optIdx);
        }
    }
    setStatusLocked(false, res.message);
    xSemaphoreGive(g_stateMux);
}

#include "saab_diag_security_impl.h"

void taskSaabDiagWorker(void* param) {
    (void)param;
    QueueHandle_t cmdQ = g_cmdQ.load(std::memory_order_acquire);

    while (true) {
        SaabDiagCmd cmd{};
        if (xQueueReceive(cmdQ, &cmd, pdMS_TO_TICKS(50)) == pdTRUE) {
            if (!g_ws) continue;
            switch (cmd.type) {
                case SD_CMD_LOAD_MANIFEST:
                    if (handleLoadManifestInWorker(cmd.vinHint)) {
                        handleAutoDetectInWorker();
                    }
                    break;
                case SD_CMD_AUTO_DETECT:
                    handleAutoDetectInWorker();
                    break;
                case SD_CMD_OPEN_MODULE:
                    handleOpenModuleInWorker(cmd.idx);
                    break;
                case SD_CMD_CLOSE_MODULE:
                    closeActiveModuleInWorker(false);
                    xSemaphoreTake(g_stateMux, portMAX_DELAY);
                    setStatusLocked(false, "MODULE CLOSED");
                    xSemaphoreGive(g_stateMux);
                    break;
                case SD_CMD_READ_IDENT:
                    handleReadIdentInWorker();
                    break;
                case SD_CMD_READ_DTCS:
                    handleReadDtcsInWorker();
                    break;
                case SD_CMD_CLEAR_DTCS:
                    handleClearDtcsInWorker();
                    break;
                case SD_CMD_POLL_PIDS:
                    handlePollPidsInWorker(cmd.argA, cmd.argB);
                    break;
                case SD_CMD_ACTUATOR:
                    handleActuatorInWorker(cmd.argA, cmd.flag);
                    break;
                case SD_CMD_RELEASE_ACTUATOR:
                    releaseActiveActuatorInWorker();
                    xSemaphoreTake(g_stateMux, portMAX_DELAY);
                    setStatusLocked(false, "ACTUATOR RELEASED");
                    xSemaphoreGive(g_stateMux);
                    break;
                case SD_CMD_READ_CFG3B:
                    handleReadCfg3BInWorker(cmd.argA);
                    break;
                case SD_CMD_WRITE_CFG3B:
                    handleWriteCfg3BInWorker(cmd.argA, cmd.argB, cmd.flag);
                    break;
                case SD_CMD_EXIT_SESSION:
                    closeActiveModuleInWorker(true);
                    appendMasterDiagLog("SESSION_EXIT", SaabDiag::BusType::UNKNOWN, 0U, 0U, nullptr, 0U, nullptr, 0U, true, "SESSION CLOSED");
                    xSemaphoreTake(g_stateMux, portMAX_DELAY);
                    setStatusLocked(false, "SESSION CLOSED");
                    xSemaphoreGive(g_stateMux);
                    break;
                case SD_CMD_SEC_READ_MASKS:
                    handleSecReadMasksInWorker();
                    break;
                case SD_CMD_SEC_WRITE_MASKS:
                    handleSecWriteMasksInWorker(cmd.extra[0], cmd.extra[1], cmd.extra[2]);
                    break;
                case SD_CMD_SEC_SYNC_VIN:
                    handleSecSyncModuleVinInWorker(cmd.argA);
                    break;
                case SD_CMD_SEC_SYNC_VIN_MASK: {
                    const uint32_t selMask = (static_cast<uint32_t>(cmd.extra[0])      ) |
                                             (static_cast<uint32_t>(cmd.extra[1]) << 8U)  |
                                             (static_cast<uint32_t>(cmd.extra[2]) << 16U) |
                                             (static_cast<uint32_t>(cmd.extra[3]) << 24U);
                    handleSecSyncSelectedVinsInWorker(selMask);
                    break;
                }
                case SD_CMD_SEC_SYNC_MIU_ODO: {
                    const uint32_t newKm = (static_cast<uint32_t>(cmd.extra[0])      ) |
                                           (static_cast<uint32_t>(cmd.extra[1]) << 8U)  |
                                           (static_cast<uint32_t>(cmd.extra[2]) << 16U) |
                                           (static_cast<uint32_t>(cmd.extra[3]) << 24U);
                    handleSecSyncMiuOdometerInWorker(newKm);
                    break;
                }
                case SD_CMD_SEC_IMMO_PROBE:
                    handleSecImmoProbeInWorker();
                    break;
                case SD_CMD_SEC_MARRY_ECM:
                    handleSecMarryEcmToCimInWorker();
                    break;
                case SD_CMD_SEC_MARRY_VIRGIN_CIM:
                    handleSecMarryVirginCimInWorker(cmd.flag, cmd.extra[0], cmd.extra[1], cmd.extra[2]);
                    break;
                case SD_CMD_SEC_SCL_PAIR:
                    handleSecCimSclPairInWorker(cmd.flag);
                    break;
                case SD_CMD_SEC_SAS_CAL:
                    handleSecCimSasZeroCalInWorker();
                    break;
                case SD_CMD_SEC_READ_KEYS:
                    handleSecReadKeysInWorker();
                    break;
                case SD_CMD_SEC_AUTH_PIN:
                    handleSecAuthPinInWorker(cmd.extra);
                    break;
                case SD_CMD_SEC_ERASE_KEYS:
                    handleSecEraseKeysInWorker();
                    break;
                case SD_CMD_SEC_KWIZ_START:
                    handleSecKeyWizStartInWorker(cmd.flag, cmd.extra);
                    break;
                case SD_CMD_SEC_KWIZ_PROG:
                    handleSecKeyWizProgramCurrentInWorker();
                    break;
                case SD_CMD_SEC_KWIZ_NEXT:
                    handleSecKeyWizNextKeyInWorker();
                    break;
                case SD_CMD_SEC_KWIZ_FINISH:
                    handleSecKeyWizFinishInWorker();
                    break;
                case SD_CMD_SEC_SYNC_KEYS_T8:
                    handleSecSyncKeysToT8InWorker();
                    break;
                case SD_CMD_SEC_SCAN_EEP:
                    handleSecScanEepromDirInWorker();
                    break;
                case SD_CMD_SEC_LOAD_EEP:
                    handleSecLoadEepromFileInWorker(cmd.argA);
                    break;
                case SD_CMD_SEC_DUMP_SHADOW23:
                    handleSecDumpCimShadow23InWorker();
                    break;
                case SD_CMD_SEC_SAVE_VIRGIN:
                    handleSecProvisionSdEepromInWorker(cmd.flag, cmd.argA != 0U);
                    break;
                case SD_CMD_SEC_INCAR_BACKUP23:
                    handleSecInCarBackup23InWorker();
                    break;
                case SD_CMD_SEC_INCAR_RELEASE:
                    handleSecInCarReleaseInWorker(cmd.flag);
                    break;
                default:
                    break;
            }
        } else if (g_ws && g_sessionActive.load(std::memory_order_acquire)) {
            bool kaWanted = false;
            xSemaphoreTake(g_stateMux, portMAX_DELAY);
            kaWanted = g_ws->active.loaded && g_ws->status.keepAliveActive;
            xSemaphoreGive(g_stateMux);
            if (kaWanted) {
                g_ws->vm.tickKeepAlive();
            }
        }
    }
}

bool ensureSaabDiagInitialized() {
    if (!g_stateMux) {
        g_stateMux = xSemaphoreCreateMutex();
        if (!g_stateMux) return false;
    }
    if (!ensureQueue(g_uartTxQ, kUartTxQueueDepth, sizeof(SaabDiagUartPkt))) return false;
    if (!ensureQueue(g_txAckQ, 8U, sizeof(SaabDiagTxAckItem))) return false;
    if (!ensureQueue(g_bitrateReplyQ, 4U, sizeof(IcmCanBitratePayload))) return false;
    if (!ensureQueue(g_pbusRxQ, kCanRxQueueDepth, sizeof(SaabDiagCanFrame))) return false;
    if (!ensureQueue(g_ibusRxQ, kCanRxQueueDepth, sizeof(SaabDiagCanFrame))) return false;
    if (!ensureQueue(g_cmdQ, kCmdQueueDepth, sizeof(SaabDiagCmd))) return false;

    if (!g_ws) {
        void* mem = heap_caps_malloc(sizeof(SaabDiagWorkspace), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        if (!mem) mem = heap_caps_malloc(sizeof(SaabDiagWorkspace), MALLOC_CAP_8BIT);
        if (!mem) return false;
        g_ws = new (mem) SaabDiagWorkspace();
    }
    if (!g_workerTask) {
        BaseType_t rc = xTaskCreatePinnedToCore(
            taskSaabDiagWorker, "Task_SaabDiag", 12288, nullptr, 10, &g_workerTask, 1);
        if (rc != pdPASS) {
            g_workerTask = nullptr;
            return false;
        }
    }
    return true;
}

bool pushSaabDiagCmd(const SaabDiagCmd& cmd) {
    if (!ensureSaabDiagInitialized()) return false;
    QueueHandle_t q = g_cmdQ.load(std::memory_order_acquire);
    if (!q) return false;
    return xQueueSend(q, &cmd, pdMS_TO_TICKS(25)) == pdTRUE;
}

} // namespace

// =============================================================================
// Core 0 UART / CAN Bridge Hooks
// =============================================================================
bool saabDiagBusSessionActive() {
    return g_sessionActive.load(std::memory_order_acquire);
}

bool saabDiagBusStreamWanted(uint8_t busId) {
    // Both C6_1 (P-Bus) and C6_2 (I-Bus) forward all diagnostic USDT (0x640..0x65F, 0x7E8..0x7EF)
    // and UUDT (0x540..0x55F, 0x5E8..0x5EF) frames on the low-latency HIGH_PRIO fast path under
    // ICM_HB_FLG_FLASH_SAFE. We enable raw STREAM_IBUS during 0x690/0x700 VIN scan, and raw
    // STREAM_PBUS briefly during the 250 ms bench-isolation vehicle-traffic watch.
    if (!g_sessionActive.load(std::memory_order_acquire)) return false;
    return (busId == ICM_BUS_IBUS) && g_wantIbusBroadcastVin.load(std::memory_order_acquire);
}

static bool isDiagnosticRxCanId(uint16_t id) {
    if (id >= 0x540U && id <= 0x55FU) return true;
    if (id >= 0x5E8U && id <= 0x5EFU) return true;
    if (id >= 0x640U && id <= 0x65FU) return true;
    if (id >= 0x7E8U && id <= 0x7EFU) return true;
    return false;
}

void saabDiagOnBroadcastVin(const char* vin17) {
    if (!vin17 || strncmp(vin17, "YS3", 3) != 0) return;
    for (int i = 0; i < 17; ++i) {
        if (vin17[i] <= 0x20 || vin17[i] >= 0x7F) return;
    }
    const uint32_t now = millis();
    portENTER_CRITICAL(&g_liveVinMux);
    memcpy(g_liveIbusVin, vin17, 17U);
    g_liveIbusVin[17] = '\0';
    g_liveIbusVinRxMs = (now != 0U) ? now : 1U;
    portEXIT_CRITICAL(&g_liveVinMux);
}

void saabDiagOnCanRecord(const CanLogRecord& rec) {
    if ((rec.flags & (ICM_CAN_FLAG_SELF_TX | ICM_CAN_FLAG_SYNTH_TEST | ICM_CAN_FLAG_SLCAN_INJ)) != 0U) {
        return;
    }
    if (rec.bus_id == ICM_BUS_IBUS) {
        const uint32_t now = millis();
        g_lastExtIbusRxMs.store((now != 0U) ? now : 1U, std::memory_order_release);

        // Passively assemble Saab 9-3 I-Bus 0x690 (chars 1..8) + 0x700 (chars 9..16) broadcast VIN
        if ((rec.can_id == 0x690U || rec.can_id == 0x700U) && rec.dlc >= 8U) {
            char assembled[18] = {0};
            bool complete = false;
            portENTER_CRITICAL(&g_liveVinMux);
            g_stageVin690_700[0] = 'Y';
            if (rec.can_id == 0x690U) {
                memcpy(&g_stageVin690_700[1], rec.data, 8U);
                g_have690 = true;
            } else {
                memcpy(&g_stageVin690_700[9], rec.data, 8U);
                g_stageVin690_700[17] = '\0';
                g_have700 = true;
            }
            if (g_have690 && g_have700) {
                memcpy(assembled, g_stageVin690_700, 18U);
                complete = true;
            }
            portEXIT_CRITICAL(&g_liveVinMux);
            if (complete) {
                saabDiagOnBroadcastVin(assembled);
            }
        }
    }
    if (!g_sessionActive.load(std::memory_order_acquire)) return;
    if (!isDiagnosticRxCanId(rec.can_id)) return; // Never let periodic broadcast traffic flood diagnostic RX queues!

    QueueHandle_t q = nullptr;
    if (rec.bus_id == ICM_BUS_PBUS) {
        q = g_pbusRxQ.load(std::memory_order_acquire);
    } else if (rec.bus_id == ICM_BUS_IBUS) {
        q = g_ibusRxQ.load(std::memory_order_acquire);
    }
    if (!q) return;

    SaabDiagCanFrame f{};
    f.canId = rec.can_id;
    f.dlc   = (rec.dlc > 8U) ? 8U : rec.dlc;
    memcpy(f.data, rec.data, 8U);
    if (xQueueSend(q, &f, 0) != pdTRUE) {
        SaabDiagCanFrame drop{};
        (void)xQueueReceive(q, &drop, 0);
        (void)xQueueSend(q, &f, 0);
    }
}

void saabDiagOnCanTxAck(const IcmCanTxAckPayload& ack) {
    if ((ack.ticket & kSaabDiagTicketMask) != kSaabDiagTicketBase) return;
    QueueHandle_t q = g_txAckQ.load(std::memory_order_acquire);
    if (!q) return;
    SaabDiagTxAckItem item{ ack.ticket, ack.tx_ok };
    (void)xQueueSend(q, &item, 0);
}

void saabDiagOnBitrateReply(const uint8_t* payload, uint8_t len) {
    if (!payload || len != sizeof(IcmCanBitratePayload)) return;
    QueueHandle_t q = g_bitrateReplyQ.load(std::memory_order_acquire);
    if (!q) return;
    IcmCanBitratePayload r{};
    memcpy(&r, payload, sizeof(r));
    if (r.action != ICM_BITRATE_ACT_REPLY || (r.seq & 0x80U) == 0U) return;
    (void)xQueueSend(q, &r, 0);
}

void saabDiagServiceUart(IcmRouter& router) {
    QueueHandle_t q = g_uartTxQ.load(std::memory_order_acquire);
    if (!q) return;
    SaabDiagUartPkt pkt{};
    for (uint8_t n = 0U; n < 10U; ++n) {
        if (xQueuePeek(q, &pkt, 0) != pdTRUE) break;
        if (!router.send(pkt.dst, pkt.msgType, ICM_FLAG_HIGH_PRIO, pkt.payload, pkt.len)) {
            break;
        }
        (void)xQueueReceive(q, &pkt, 0);
    }
}

// =============================================================================
// UI Session & Command API
// =============================================================================
bool saabDiagEnterSession(const char* hintVin, bool autoScanModules) {
    if (!ensureSaabDiagInitialized()) return false;
    // Pause background ICM67 periodic CAN transmissions cleanly on session entry
    g_sessionActive.store(true, std::memory_order_release);

    if (!autoScanModules) {
        xSemaphoreTake(g_stateMux, portMAX_DELAY);
        setStatusLocked(false, "READY");
        xSemaphoreGive(g_stateMux);
        return true;
    }

    bool needLoad = false;
    xSemaphoreTake(g_stateMux, portMAX_DELAY);
    needLoad = !g_ws->status.manifestLoaded;
    xSemaphoreGive(g_stateMux);

    if (needLoad) {
        saabDiagRequestLoadManifest(hintVin);
    } else {
        // Re-verify live vehicle VIN & equipped modules whenever re-entering SAAB DIAGNOSTICS
        saabDiagRequestAutoDetectVin();
    }
    return true;
}

void saabDiagExitSession() {
    if (!g_ws) {
        g_activeBusMask.store(0U, std::memory_order_release);
        g_sessionActive.store(false, std::memory_order_release);
        return;
    }
    QueueHandle_t q = g_cmdQ.load(std::memory_order_acquire);
    if (q) xQueueReset(q);
    SaabDiagCmd cmd{};
    cmd.type = SD_CMD_EXIT_SESSION;
    if (!pushSaabDiagCmd(cmd)) {
        g_activeBusMask.store(0U, std::memory_order_release);
        g_sessionActive.store(false, std::memory_order_release);
        return;
    }
    // Wait up to 800 ms so active $AE <cpid> 00 actuator release and $20 ReturnToNormalMode
    // finish transmitting while ICM_HB_FLG_FLASH_SAFE is still asserted on the C6 nodes.
    const uint32_t waitDl = millis() + 800UL;
    while (g_sessionActive.load(std::memory_order_acquire) &&
           static_cast<int32_t>(waitDl - millis()) > 0) {
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    g_activeBusMask.store(0U, std::memory_order_release);
    g_sessionActive.store(false, std::memory_order_release);
}

void saabDiagRequestLoadManifest(const char* hintVin) {
    SaabDiagCmd cmd{};
    cmd.type = SD_CMD_LOAD_MANIFEST;
    sdCopyStr(cmd.vinHint, sizeof(cmd.vinHint), hintVin);
    (void)pushSaabDiagCmd(cmd);
}

void saabDiagSetEraFilter(uint8_t eraFilter) {
    (void)eraFilter; // Manual era switching removed: SAAB DIAG is strictly live-VIN driven
}

void saabDiagRequestAutoDetectVin() {
    SaabDiagCmd cmd{};
    cmd.type = SD_CMD_AUTO_DETECT;
    (void)pushSaabDiagCmd(cmd);
}

void saabDiagRequestOpenModule(int manifestModIdx) {
    SaabDiagCmd cmd{};
    cmd.type = SD_CMD_OPEN_MODULE;
    cmd.idx  = static_cast<int16_t>(manifestModIdx);
    (void)pushSaabDiagCmd(cmd);
}

void saabDiagRequestCloseModule() {
    SaabDiagCmd cmd{};
    cmd.type = SD_CMD_CLOSE_MODULE;
    (void)pushSaabDiagCmd(cmd);
}

void saabDiagRequestReadIdent() {
    SaabDiagCmd cmd{};
    cmd.type = SD_CMD_READ_IDENT;
    (void)pushSaabDiagCmd(cmd);
}

void saabDiagRequestReadDtcs() {
    SaabDiagCmd cmd{};
    cmd.type = SD_CMD_READ_DTCS;
    (void)pushSaabDiagCmd(cmd);
}

void saabDiagRequestClearDtcs() {
    SaabDiagCmd cmd{};
    cmd.type = SD_CMD_CLEAR_DTCS;
    (void)pushSaabDiagCmd(cmd);
}

void saabDiagRequestPollPids(uint8_t startIdx, uint8_t count) {
    if (!g_ws) return;
    QueueHandle_t q = g_cmdQ.load(std::memory_order_acquire);
    if (!q || uxQueueMessagesWaiting(q) > 0U) return;   // coalesce background live poll ticks cleanly
    SaabDiagCmd cmd{};
    cmd.type = SD_CMD_POLL_PIDS;
    cmd.argA = startIdx;
    cmd.argB = (count == 0U) ? 6U : count;
    (void)xQueueSend(q, &cmd, 0);
}

void saabDiagRequestActuator(uint8_t actIdx, bool activate) {
    SaabDiagCmd cmd{};
    cmd.type = SD_CMD_ACTUATOR;
    cmd.argA = actIdx;
    cmd.flag = activate;
    (void)pushSaabDiagCmd(cmd);
}

void saabDiagRequestReleaseActuator() {
    SaabDiagCmd cmd{};
    cmd.type = SD_CMD_RELEASE_ACTUATOR;
    (void)pushSaabDiagCmd(cmd);
}

void saabDiagRequestReadCfg3B(uint8_t cfgIdx) {
    SaabDiagCmd cmd{};
    cmd.type = SD_CMD_READ_CFG3B;
    cmd.argA = cfgIdx;
    (void)pushSaabDiagCmd(cmd);
}

void saabDiagRequestWriteCfg3B(uint8_t cfgIdx, uint8_t optIdx, bool forcePreview) {
    SaabDiagCmd cmd{};
    cmd.type = SD_CMD_WRITE_CFG3B;
    cmd.argA = cfgIdx;
    cmd.argB = optIdx;
    cmd.flag = forcePreview;
    (void)pushSaabDiagCmd(cmd);
}

// =============================================================================
// Security / Marriage / Keys / CIM NVM Virginizer Public API
// =============================================================================
void saabDiagCopySecurityView(SaabDiagSecurityView& out) {
    if (!g_ws || !g_stateMux) {
        memset(&out, 0, sizeof(out));
        return;
    }
    xSemaphoreTake(g_stateMux, portMAX_DELAY);
    out = g_ws->sec;
    xSemaphoreGive(g_stateMux);
}

size_t saabDiagVinSyncTargetCount() {
    return sizeof(kVinSyncTargets) / sizeof(kVinSyncTargets[0]);
}

bool saabDiagGetVinSyncTarget(size_t idx, SaabDiagVinSyncTargetInfo& out) {
    if (idx >= saabDiagVinSyncTargetCount()) return false;
    out = kVinSyncTargets[idx];
    return true;
}

const char* saabDiagEcuMaskBitLabel(uint8_t didOffset, uint8_t bit) {
    return secMaskBitLabelImpl(didOffset, bit);
}

bool saabDiagRequestReadMarriageMasks() {
    SaabDiagCmd cmd{}; cmd.type = SD_CMD_SEC_READ_MASKS;
    return pushSaabDiagCmd(cmd);
}

bool saabDiagRequestWriteMarriageMasks(uint8_t m4A, uint8_t m4B, uint8_t m4C) {
    SaabDiagCmd cmd{}; cmd.type = SD_CMD_SEC_WRITE_MASKS;
    cmd.extra[0] = m4A; cmd.extra[1] = m4B; cmd.extra[2] = m4C;
    return pushSaabDiagCmd(cmd);
}

bool saabDiagRequestSyncModuleVin(uint8_t targetIdx) {
    SaabDiagCmd cmd{}; cmd.type = SD_CMD_SEC_SYNC_VIN; cmd.argA = targetIdx;
    return pushSaabDiagCmd(cmd);
}

bool saabDiagRequestSyncSelectedVins(uint32_t targetMask) {
    SaabDiagCmd cmd{};
    cmd.type     = SD_CMD_SEC_SYNC_VIN_MASK;
    cmd.extra[0] = static_cast<uint8_t>(targetMask & 0xFFU);
    cmd.extra[1] = static_cast<uint8_t>((targetMask >> 8U) & 0xFFU);
    cmd.extra[2] = static_cast<uint8_t>((targetMask >> 16U) & 0xFFU);
    cmd.extra[3] = static_cast<uint8_t>((targetMask >> 24U) & 0xFFU);
    return pushSaabDiagCmd(cmd);
}

bool saabDiagRequestSyncMiuOdometer(uint32_t newKm) {
    SaabDiagCmd cmd{};
    cmd.type     = SD_CMD_SEC_SYNC_MIU_ODO;
    cmd.extra[0] = static_cast<uint8_t>(newKm & 0xFFU);
    cmd.extra[1] = static_cast<uint8_t>((newKm >> 8U) & 0xFFU);
    cmd.extra[2] = static_cast<uint8_t>((newKm >> 16U) & 0xFFU);
    cmd.extra[3] = static_cast<uint8_t>((newKm >> 24U) & 0xFFU);
    return pushSaabDiagCmd(cmd);
}

bool saabDiagRequestImmoProbe() {
    SaabDiagCmd cmd{}; cmd.type = SD_CMD_SEC_IMMO_PROBE;
    return pushSaabDiagCmd(cmd);
}

bool saabDiagRequestMarryEcmToCim() {
    SaabDiagCmd cmd{}; cmd.type = SD_CMD_SEC_MARRY_ECM;
    return pushSaabDiagCmd(cmd);
}

bool saabDiagRequestMarryVirginCimFromEcm(bool writeEditedMasks, uint8_t m4A, uint8_t m4B, uint8_t m4C) {
    SaabDiagCmd cmd{}; cmd.type = SD_CMD_SEC_MARRY_VIRGIN_CIM;
    cmd.flag = writeEditedMasks;
    cmd.extra[0] = m4A; cmd.extra[1] = m4B; cmd.extra[2] = m4C;
    return pushSaabDiagCmd(cmd);
}

bool saabDiagRequestCimSclPair(bool enableLatch) {
    SaabDiagCmd cmd{}; cmd.type = SD_CMD_SEC_SCL_PAIR; cmd.flag = enableLatch;
    return pushSaabDiagCmd(cmd);
}

bool saabDiagRequestCimSasZeroCal() {
    SaabDiagCmd cmd{}; cmd.type = SD_CMD_SEC_SAS_CAL;
    return pushSaabDiagCmd(cmd);
}

void saabDiagAdvanceAddCimChain(SaabDiagAddCimChainStage nextStage) {
    if (!g_ws || !g_stateMux) return;
    xSemaphoreTake(g_stateMux, portMAX_DELAY);
    g_ws->sec.addCimChainStage = nextStage;
    bumpStateSeqLocked();
    xSemaphoreGive(g_stateMux);
}

bool saabDiagRequestReadKeysAndRemotes() {
    SaabDiagCmd cmd{}; cmd.type = SD_CMD_SEC_READ_KEYS;
    return pushSaabDiagCmd(cmd);
}

bool saabDiagRequestAuthCimPin(const uint8_t pin4[4]) {
    SaabDiagCmd cmd{}; cmd.type = SD_CMD_SEC_AUTH_PIN;
    if (pin4) memcpy(cmd.extra, pin4, 4U);
    return pushSaabDiagCmd(cmd);
}

bool saabDiagRequestEraseCimKeys() {
    SaabDiagCmd cmd{}; cmd.type = SD_CMD_SEC_ERASE_KEYS;
    return pushSaabDiagCmd(cmd);
}

bool saabDiagRequestKeyWizStart(bool usePin, const uint8_t pin4[4]) {
    SaabDiagCmd cmd{}; cmd.type = SD_CMD_SEC_KWIZ_START; cmd.flag = usePin;
    if (pin4) memcpy(cmd.extra, pin4, 4U);
    return pushSaabDiagCmd(cmd);
}

bool saabDiagRequestKeyWizProgramCurrent() {
    SaabDiagCmd cmd{}; cmd.type = SD_CMD_SEC_KWIZ_PROG;
    return pushSaabDiagCmd(cmd);
}

bool saabDiagRequestKeyWizNextKey() {
    SaabDiagCmd cmd{}; cmd.type = SD_CMD_SEC_KWIZ_NEXT;
    return pushSaabDiagCmd(cmd);
}

bool saabDiagRequestKeyWizFinish() {
    SaabDiagCmd cmd{}; cmd.type = SD_CMD_SEC_KWIZ_FINISH;
    return pushSaabDiagCmd(cmd);
}

bool saabDiagRequestSyncKeysToT8() {
    SaabDiagCmd cmd{}; cmd.type = SD_CMD_SEC_SYNC_KEYS_T8;
    return pushSaabDiagCmd(cmd);
}

bool saabDiagRequestScanCimEepromDir() {
    SaabDiagCmd cmd{}; cmd.type = SD_CMD_SEC_SCAN_EEP;
    return pushSaabDiagCmd(cmd);
}

bool saabDiagRequestLoadCimEepromFile(uint8_t fileIdx) {
    SaabDiagCmd cmd{}; cmd.type = SD_CMD_SEC_LOAD_EEP; cmd.argA = fileIdx;
    return pushSaabDiagCmd(cmd);
}

bool saabDiagRequestDumpCimShadow23() {
    SaabDiagCmd cmd{}; cmd.type = SD_CMD_SEC_DUMP_SHADOW23;
    return pushSaabDiagCmd(cmd);
}

bool saabDiagRequestSaveVirginCimEeprom() {
    return saabDiagRequestProvisionSdCimEeprom(false, false);
}

bool saabDiagRequestProvisionSdCimEeprom(bool keepVin, bool keepScl) {
    SaabDiagCmd cmd{};
    cmd.type = SD_CMD_SEC_SAVE_VIRGIN;
    cmd.flag = keepVin;
    cmd.argA = keepScl ? 1U : 0U;
    return pushSaabDiagCmd(cmd);
}

bool saabDiagRequestInCarCimBackup23() {
    SaabDiagCmd cmd{}; cmd.type = SD_CMD_SEC_INCAR_BACKUP23;
    return pushSaabDiagCmd(cmd);
}

bool saabDiagRequestInCarCimRelease(bool keepScl) {
    SaabDiagCmd cmd{}; cmd.type = SD_CMD_SEC_INCAR_RELEASE; cmd.flag = keepScl;
    return pushSaabDiagCmd(cmd);
}


// =============================================================================
// Fast Thread-Safe View Readers
// =============================================================================
uint32_t saabDiagStateSeq() {
    return g_stateSeq.load(std::memory_order_acquire);
}

void saabDiagCopyStatus(SaabDiagStatusView& out) {
    memset(&out, 0, sizeof(out));
    out.detectedEra       = SaabDiag::VehicleEra::UNKNOWN;
    out.selectedEraFilter = 0xFFU;
    if (!g_ws || !g_stateMux) {
        sdCopyStr(out.statusText, sizeof(out.statusText), "NOT INITIALIZED");
        return;
    }
    xSemaphoreTake(g_stateMux, portMAX_DELAY);
    out = g_ws->status;
    xSemaphoreGive(g_stateMux);
}

size_t saabDiagCopyFilteredModules(uint8_t eraFilter, SaabDiagModuleSummary* out, size_t maxOut, int* outManifestIndices) {
    (void)eraFilter;
    if (!g_ws || !g_stateMux || !out || maxOut == 0U) return 0U;
    size_t n = 0U;
    xSemaphoreTake(g_stateMux, portMAX_DELAY);
    // Strictly live-VIN driven: return 0 modules when no live vehicle VIN is detected
    if (g_ws->status.vehicleDetected && g_ws->status.detectedEra != SaabDiag::VehicleEra::UNKNOWN) {
        const uint8_t bit = static_cast<uint8_t>(1U << static_cast<uint8_t>(g_ws->status.detectedEra));
        for (uint8_t i = 0U; i < g_ws->moduleCount && n < maxOut; ++i) {
            if ((g_ws->modules[i].eraMask & bit) == 0U) continue;
            if (g_ws->status.presenceChecked && !g_ws->modules[i].presentOnCar) continue;
            out[n] = g_ws->modules[i];
            if (outManifestIndices) outManifestIndices[n] = static_cast<int>(i);
            n++;
        }
    }
    xSemaphoreGive(g_stateMux);
    return n;
}

bool saabDiagCopyActiveModule(SaabDiagActiveModuleView& out) {
    if (!g_ws || !g_stateMux) {
        out.loaded = false;
        return false;
    }
    xSemaphoreTake(g_stateMux, portMAX_DELAY);
    out = g_ws->active;
    xSemaphoreGive(g_stateMux);
    return out.loaded;
}

const char* saabDiagEraShortLabel(uint8_t eraFilter) {
    switch (eraFilter) {
        case static_cast<uint8_t>(SaabDiag::VehicleEra::NG93_MOST_03_06):     return "03-06 NG9-3 MOST";
        case static_cast<uint8_t>(SaabDiag::VehicleEra::NG93_TRANSITION_07):  return "2007 NG9-3 TRANS";
        case static_cast<uint8_t>(SaabDiag::VehicleEra::NG93_FACELIFT_08_11): return "08-11 NG9-3 FACE";
        case static_cast<uint8_t>(SaabDiag::VehicleEra::SAAB95_CANDI):        return "06-10 9-5 CANDI";
        case static_cast<uint8_t>(SaabDiag::VehicleEra::SAAB95_KLINE):        return "98-05 9-5 KLINE";
        case static_cast<uint8_t>(SaabDiag::VehicleEra::OG93_KLINE):          return "98-03 OG9-3 KLN";
        default:                                                              return "NO VEHICLE";
    }
}

const char* saabDiagBusShortLabel(SaabDiag::BusType bus) {
    switch (bus) {
        case SaabDiag::BusType::PBUS_500K:  return "P-BUS";
        case SaabDiag::BusType::IBUS_33K3:  return "I-BUS";
        case SaabDiag::BusType::KLINE_PIN7: return "KLN-7";
        case SaabDiag::BusType::KLINE_PIN8: return "KLN-8";
        default:                            return "BUS?";
    }
}
