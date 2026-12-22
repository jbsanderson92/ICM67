#include "sd_logger.h"
#include "can_log_filter.h"
#include "dtc_decoder.h"
#include "err_notify.h"
#include "user_sd_config.h"
#include <SD.h>
#include <SPI.h>
#include <esp_attr.h>
#include <esp_heap_caps.h>
#include <stdio.h>
#include <string.h>

namespace {

constexpr size_t SD_FLUSH_CHUNK_BYTES = 8192U;

File          g_ibusFile;
File          g_pbusFile;
bool          g_sdReady           = false;
SdLoggingMode g_loggingMode       = LOG_OFF; // MUST default to OFF on cold boot
bool          g_logEnabled        = false;
SdAlertCode   g_sdAlert           = SD_ALERT_NONE;
bool          g_namesStampedI     = false;
bool          g_namesStampedP     = false;
char          g_ibusPath[48]      = "OFF";
char          g_pbusPath[48]      = "OFF";
uint32_t      g_ibusBytes         = 0;
uint32_t      g_pbusBytes         = 0;
uint32_t      g_loggedIBus        = 0;
uint32_t      g_loggedPBus        = 0;
uint32_t      g_sdDrops           = 0;
uint32_t      g_lastSyncMs        = 0;
uint32_t      g_lastSpaceCheckMs  = 0;
uint32_t      g_openRetryAtMs     = 0;   // lazy-open back-off after an SD open failure

uint16_t      g_rtcYear           = 0;
uint8_t       g_rtcMonth          = 0;
uint8_t       g_rtcDay            = 0;
int8_t        g_rtcHour           = -1;
int8_t        g_rtcMin            = -1;
int8_t        g_rtcSec            = 0;

volatile bool    g_flushRequested    = false;
volatile bool    g_sleepCloseReq     = false;
volatile bool    g_busAwakeNotify    = false;
volatile bool    g_filesClosedSleep  = false;
volatile bool    g_dtcSaveRequested  = false;
volatile bool    g_toggleRequested   = false;
volatile uint8_t g_pendingModeReq    = 0xFFU;
volatile bool    g_selfTestSinkWant  = false;
volatile bool    g_selfTestSinkActive= false;
volatile bool    g_selfTestWriteFail = false;
volatile bool    g_usbHoldReq        = false;
volatile bool    g_usbHoldAck        = false;
SdLoggingMode    g_savedModeBeforeUsb = LOG_OFF;

File                 g_selfTestFile;
DtcEntry*            s_sdDtcSnap = nullptr;
VehicleStateSnapshot s_sdVehSnap{};
char                 s_sdLineBuf[96]{};
CanLogRecord         s_sdRecTmp{};
DiagLogRecord        s_sdDiagTmp{};

uint32_t      g_dtcSaveSeq        = 0;
bool          g_dtcLastSavedOk    = false;
char          g_dtcLastFile[48]   = "";

char*         g_stageI            = nullptr;
char*         g_stageP            = nullptr;
size_t        g_stageCap          = 0;
size_t        g_stageILen         = 0;
size_t        g_stagePLen         = 0;

bool hasValidDate() {
    return g_rtcYear >= 2020U && g_rtcMonth >= 1U && g_rtcMonth <= 12U &&
           g_rtcDay >= 1U && g_rtcDay <= 31U;
}

bool hasValidDateTime() {
    return hasValidDate() && g_rtcHour >= 0 && g_rtcMin >= 0;
}

void ensureLogDirs() {
    if (!SD.exists("/logs"))         SD.mkdir("/logs");
    if (!SD.exists("/logs/I-bus"))   SD.mkdir("/logs/I-bus");
    if (!SD.exists("/logs/P-bus"))   SD.mkdir("/logs/P-bus");
    if (!SD.exists("/logs/DTC"))     SD.mkdir("/logs/DTC");
    if (!SD.exists("/logs/Keyseed")) SD.mkdir("/logs/Keyseed");
    if (!SD.exists("/CAN_LOGGER"))   SD.mkdir("/CAN_LOGGER");
}

bool probeOrMountSd() {
    Spi2Guard guard(true);
    g_sdReady = SD.begin(PIN_SD_CS, SPI, ICM_SD_SPI_HZ);
    if (!g_sdReady) {
        g_sdReady = SD.begin(PIN_SD_CS, SPI, ICM_SD_FALLBACK_HZ);
    }
    if (!g_sdReady) {
        g_sdAlert = SD_ALERT_MISSING;
    } else if (g_sdAlert == SD_ALERT_MISSING) {
        g_sdAlert = SD_ALERT_NONE;
    }
    return g_sdReady;
}

void checkSdFreeSpace(uint32_t nowMs) {
    if (!g_sdReady || (nowMs - g_lastSpaceCheckMs) < 5000UL) return;
    g_lastSpaceCheckMs = nowMs;
    Spi2Guard guard(true);
    const uint64_t total = SD.totalBytes();
    const uint64_t used  = SD.usedBytes();
    if (total > 0ULL && total >= used && (total - used) < (2ULL * 1024ULL * 1024ULL)) {
        if (g_sdAlert != SD_ALERT_FULL) {
            icm2_notify_error(ERR_SRC_SD_WRITE, 3U, "SD CARD FULL (<2MB)");
        }
        g_sdAlert = SD_ALERT_FULL;
    } else if (g_sdAlert == SD_ALERT_FULL) {
        g_sdAlert = SD_ALERT_NONE;
    }
}

void buildBusPath(char bus, bool stamped, char* out, size_t sz) {
    const char* folder = (bus == 'I') ? "/logs/I-bus" : "/logs/P-bus";
    const char* prefix = (bus == 'I') ? "ibus" : "pbus";
    if (stamped && hasValidDateTime()) {
        const int sec = (g_rtcSec >= 0 && g_rtcSec <= 59) ? g_rtcSec : 0;
        snprintf(out, sz, "%s/%s_%04u%02u%02u_%02d%02d%02d.csv",
                 folder, prefix,
                 static_cast<unsigned>(g_rtcYear),
                 static_cast<unsigned>(g_rtcMonth),
                 static_cast<unsigned>(g_rtcDay),
                 static_cast<int>(g_rtcHour),
                 static_cast<int>(g_rtcMin),
                 sec);
        if (!SD.exists(out)) return;
        for (uint16_t idx = 1; idx < 100U; idx++) {
            snprintf(out, sz, "%s/%s_%04u%02u%02u_%02d%02d%02d_%02u.csv",
                     folder, prefix,
                     static_cast<unsigned>(g_rtcYear),
                     static_cast<unsigned>(g_rtcMonth),
                     static_cast<unsigned>(g_rtcDay),
                     static_cast<int>(g_rtcHour),
                     static_cast<int>(g_rtcMin),
                     sec,
                     static_cast<unsigned>(idx));
            if (!SD.exists(out)) return;
        }
    } else {
        for (uint16_t idx = 1; idx < 999U; idx++) {
            snprintf(out, sz, "%s/%s_BOOT_%03u.csv", folder, prefix, static_cast<unsigned>(idx));
            if (!SD.exists(out)) return;
        }
    }
    snprintf(out, sz, "%s/%s_LAST.csv", folder, prefix);
}

bool openBusFile(char bus) {
    if (!g_sdReady) return false;
    if (!g_logEnabled || g_loggingMode == LOG_OFF) return false;   // never create bus logs while logging is OFF
    char path[48];
    const bool stamped = hasValidDateTime();
    buildBusPath(bus, stamped, path, sizeof(path));

    File f = SD.open(path, FILE_WRITE);
    if (!f) {
        g_sdAlert = SD_ALERT_WRITE_FAIL;
        icm2_notify_error(ERR_SRC_SD_WRITE, 2U, "OPEN LOG FILE FAIL");
        return false;
    }
    const char* hdr = "date,time,ms,bus,can_id,data_hex,flags\n";
    const size_t w = f.print(hdr);
    f.flush();
    if (w == 0U) {
        f.close();
        g_sdAlert = SD_ALERT_WRITE_FAIL;
        icm2_notify_error(ERR_SRC_SD_WRITE, 2U, "WRITE HEADER FAIL");
        return false;
    }

    if (bus == 'I') {
        if (g_ibusFile) g_ibusFile.close();
        g_ibusFile     = f;
        g_ibusBytes    = static_cast<uint32_t>(strlen(hdr));
        g_namesStampedI= stamped;
        strncpy(g_ibusPath, path, sizeof(g_ibusPath) - 1U);
        g_ibusPath[sizeof(g_ibusPath) - 1U] = '\0';
    } else {
        if (g_pbusFile) g_pbusFile.close();
        g_pbusFile     = f;
        g_pbusBytes    = static_cast<uint32_t>(strlen(hdr));
        g_namesStampedP= stamped;
        strncpy(g_pbusPath, path, sizeof(g_pbusPath) - 1U);
        g_pbusPath[sizeof(g_pbusPath) - 1U] = '\0';
    }
    return true;
}

// Lazy creation: a bus CSV is only created when logging is ON *and* the first real frame for that bus
// arrives. Boot, bus-wake and sleep transitions can therefore never leave empty/header-only files.
// Must be called WITHOUT holding Spi2Guard.
bool ensureBusFileOpen(char bus) {
    if (!g_sdReady || !g_logEnabled || g_loggingMode == LOG_OFF) return false;
    File& f = (bus == 'I') ? g_ibusFile : g_pbusFile;
    if (f) return true;
    const uint32_t nowMs = millis();
    if (g_openRetryAtMs != 0U && static_cast<int32_t>(nowMs - g_openRetryAtMs) < 0) return false;
    bool ok = false;
    {
        Spi2Guard guard(true);
        ensureLogDirs();
        ok = openBusFile(bus);
    }
    g_openRetryAtMs = ok ? 0U : ((nowMs + 2000UL) | 1UL);
    return ok;
}

void flushStages(bool syncDir) {
    if (!g_sdReady) return;
    if (g_stageILen == 0U && g_stagePLen == 0U && !syncDir) return;

    Spi2Guard guard(true);
    if (g_stageILen > 0U && g_ibusFile) {
        const size_t w = g_ibusFile.write(reinterpret_cast<const uint8_t*>(g_stageI), g_stageILen);
        g_ibusBytes += static_cast<uint32_t>(w);
        if (w != g_stageILen) {
            g_sdDrops++;
            g_sdAlert = SD_ALERT_WRITE_FAIL;
            icm2_notify_error(ERR_SRC_SD_WRITE, 2U, "IBUS STAGE WRITE FAIL");
        }
        g_stageILen = 0U;
    }
    if (g_stagePLen > 0U && g_pbusFile) {
        const size_t w = g_pbusFile.write(reinterpret_cast<const uint8_t*>(g_stageP), g_stagePLen);
        g_pbusBytes += static_cast<uint32_t>(w);
        if (w != g_stagePLen) {
            g_sdDrops++;
            g_sdAlert = SD_ALERT_WRITE_FAIL;
            icm2_notify_error(ERR_SRC_SD_WRITE, 2U, "PBUS STAGE WRITE FAIL");
        }
        g_stagePLen = 0U;
    }

    if (syncDir) {
        if (g_ibusFile) g_ibusFile.flush();
        if (g_pbusFile) g_pbusFile.flush();
        g_lastSyncMs = millis();
    }

    if (g_ibusFile && g_ibusBytes >= SD_ROTATE_MAX_BYTES) {
        openBusFile('I');
    }
    if (g_pbusFile && g_pbusBytes >= SD_ROTATE_MAX_BYTES) {
        openBusFile('P');
    }
}

void maybeStampBootFiles() {
    if (!g_sdReady || !g_logEnabled || !hasValidDateTime()) return;
    const bool needI = g_ibusFile && !g_namesStampedI;
    const bool needP = g_pbusFile && !g_namesStampedP;
    if (!needI && !needP) return;

    flushStages(true);

    Spi2Guard guard(true);
    if (needI) {
        char np[48];
        buildBusPath('I', true, np, sizeof(np));
        g_ibusFile.close();
        if (SD.rename(g_ibusPath, np)) {
            strncpy(g_ibusPath, np, sizeof(g_ibusPath) - 1U);
            g_ibusPath[sizeof(g_ibusPath) - 1U] = '\0';
        }
        g_ibusFile      = SD.open(g_ibusPath, FILE_APPEND);
        g_namesStampedI = true;
    }
    if (needP) {
        char np[48];
        buildBusPath('P', true, np, sizeof(np));
        g_pbusFile.close();
        if (SD.rename(g_pbusPath, np)) {
            strncpy(g_pbusPath, np, sizeof(g_pbusPath) - 1U);
            g_pbusPath[sizeof(g_pbusPath) - 1U] = '\0';
        }
        g_pbusFile      = SD.open(g_pbusPath, FILE_APPEND);
        g_namesStampedP = true;
    }
}

void formatCanCsvLine(const CanLogRecord& rec, char* out, size_t sz, size_t& outLen) {
    char dateStr[16];
    char clkStr[12];
    if (hasValidDate()) {
        snprintf(dateStr, sizeof(dateStr), "%04u-%02u-%02u",
                 static_cast<unsigned>(g_rtcYear), static_cast<unsigned>(g_rtcMonth), static_cast<unsigned>(g_rtcDay));
    } else {
        snprintf(dateStr, sizeof(dateStr), "--");
    }
    if (g_rtcHour >= 0 && g_rtcMin >= 0) {
        snprintf(clkStr, sizeof(clkStr), "%02d:%02d:%02d",
                 static_cast<int>(g_rtcHour), static_cast<int>(g_rtcMin),
                 static_cast<int>(g_rtcSec >= 0 ? g_rtcSec : 0));
    } else {
        snprintf(clkStr, sizeof(clkStr), "--:--:--");
    }

    char hex[18];
    const uint8_t n = (rec.dlc > 8U) ? 8U : rec.dlc;
    for (uint8_t i = 0; i < n; i++) {
        snprintf(&hex[i * 2U], 3U, "%02X", rec.data[i]);
    }
    hex[n * 2U] = '\0';

    const char busChar = (rec.bus_id == ICM_BUS_IBUS) ? 'I' : 'P';
    const char* flagStr = (rec.flags & ICM_CAN_FLAG_SELF_TX) ? "SELF" : "RX";
    const int len = snprintf(out, sz, "%s,%s,%lu,%c,0x%03X,%s,%s\n",
                             dateStr, clkStr, static_cast<unsigned long>(rec.ts_ms),
                             busChar, static_cast<unsigned>(rec.can_id), hex, flagStr);
    outLen = (len > 0) ? static_cast<size_t>(len) : 0U;
}

void writeDiagRecordToSd(const DiagLogRecord& d) {
    if (!g_sdReady) return;
    if (g_loggingMode == LOG_OFF || !g_logEnabled) return;   // Keyseed/O-Bus CSVs only while logging is ON
    Spi2Guard guard(true);
    ensureLogDirs();

    char dateStr[16];
    if (hasValidDate()) {
        snprintf(dateStr, sizeof(dateStr), "%04u-%02u-%02u",
                 static_cast<unsigned>(g_rtcYear), static_cast<unsigned>(g_rtcMonth), static_cast<unsigned>(g_rtcDay));
    } else {
        snprintf(dateStr, sizeof(dateStr), "BOOT");
    }

    char path[56];
    if (d.kind == DIAG_REC_IMMO) {
        snprintf(path, sizeof(path), "/logs/Keyseed/KEYSEED_%s.csv", dateStr);
        const bool existed = SD.exists(path);
        File f = SD.open(path, FILE_APPEND);
        if (!f) return;
        if (!existed) {
            f.println("ms,bus,event,can_id,verified,chal_hex,resp_hex");
        }
        char cHex[18]{}, rHex[18]{};
        for (int i = 0; i < 4; i++) {
            snprintf(&cHex[i * 2], 3, "%02X", d.u.immo.seed_or_chal[i]);
            snprintf(&rHex[i * 2], 3, "%02X", d.u.immo.key_or_resp[i]);
        }
        f.printf("%lu,%u,%u,0x%03X,%u,%s,%s\n",
                 static_cast<unsigned long>(d.ts_ms),
                 static_cast<unsigned>(d.u.immo.bus_id),
                 static_cast<unsigned>(d.u.immo.event_type),
                 static_cast<unsigned>(d.u.immo.can_id),
                 static_cast<unsigned>(d.u.immo.cipher_verified),
                 cHex, rHex);
        f.flush();
        f.close();
    } else if (d.kind == DIAG_REC_OBUS) {
        snprintf(path, sizeof(path), "/logs/DTC/OBUS_%s.csv", dateStr);
        const bool existed = SD.exists(path);
        File f = SD.open(path, FILE_APPEND);
        if (!f) return;
        if (!existed) {
            f.println("ms,req_id,resp_id,sid,subfunc,rejected,nrc");
        }
        f.printf("%lu,0x%03X,0x%03X,%02X,%02X,%u,%02X\n",
                 static_cast<unsigned long>(d.ts_ms),
                 static_cast<unsigned>(d.u.obus.req_id),
                 static_cast<unsigned>(d.u.obus.resp_id),
                 static_cast<unsigned>(d.u.obus.sid),
                 static_cast<unsigned>(d.u.obus.subfunc),
                 static_cast<unsigned>(d.u.obus.was_rejected),
                 static_cast<unsigned>(d.u.obus.nrc_code));
        f.flush();
        f.close();
    }
}

void writeDtcReportToSd() {
    if (!g_sdReady) {
        probeOrMountSd();
    }
    if (!g_sdReady) {
        g_dtcLastSavedOk = false;
        snprintf(g_dtcLastFile, sizeof(g_dtcLastFile), "NO SD CARD");
        g_dtcSaveSeq++;
        return;
    }

    if (!s_sdDtcSnap) {
        s_sdDtcSnap = static_cast<DtcEntry*>(
            heap_caps_calloc(MAX_DTC_ENTRIES, sizeof(DtcEntry), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
        if (!s_sdDtcSnap) {
            s_sdDtcSnap = static_cast<DtcEntry*>(heap_caps_calloc(MAX_DTC_ENTRIES, sizeof(DtcEntry), MALLOC_CAP_8BIT));
        }
    }
    size_t count = 0U;
    if (s_sdDtcSnap) {
        dtcStoreSnapshot(s_sdDtcSnap, MAX_DTC_ENTRIES, count);
    }
    readSnapshot(s_sdVehSnap);

    Spi2Guard guard(true);
    ensureLogDirs();

    char path[48];
    if (hasValidDateTime()) {
        const int sec = (g_rtcSec >= 0 && g_rtcSec <= 59) ? g_rtcSec : 0;
        snprintf(path, sizeof(path), "/logs/DTC/dtc_%04u%02u%02u_%02d%02d%02d.csv",
                 static_cast<unsigned>(g_rtcYear),
                 static_cast<unsigned>(g_rtcMonth),
                 static_cast<unsigned>(g_rtcDay),
                 static_cast<int>(g_rtcHour),
                 static_cast<int>(g_rtcMin),
                 sec);
        if (SD.exists(path)) {
            for (uint16_t idx = 1; idx < 100U; idx++) {
                snprintf(path, sizeof(path), "/logs/DTC/dtc_%04u%02u%02u_%02d%02d%02d_%02u.csv",
                         static_cast<unsigned>(g_rtcYear),
                         static_cast<unsigned>(g_rtcMonth),
                         static_cast<unsigned>(g_rtcDay),
                         static_cast<int>(g_rtcHour),
                         static_cast<int>(g_rtcMin),
                         sec,
                         static_cast<unsigned>(idx));
                if (!SD.exists(path)) break;
            }
        }
    } else {
        uint16_t idx = 1;
        while (idx < 999U) {
            snprintf(path, sizeof(path), "/logs/DTC/dtc_BOOT_%03u.csv", static_cast<unsigned>(idx));
            if (!SD.exists(path)) break;
            idx++;
        }
    }

    File f = SD.open(path, FILE_WRITE);
    if (!f) {
        g_sdAlert        = SD_ALERT_WRITE_FAIL;
        g_dtcLastSavedOk = false;
        snprintf(g_dtcLastFile, sizeof(g_dtcLastFile), "WRITE ERR");
        g_dtcSaveSeq++;
        icm2_notify_error(ERR_SRC_SD_WRITE, 2U, "DTC CSV WRITE FAIL");
        return;
    }

    char dateStr[16], timeStr[12];
    if (hasValidDate()) {
        snprintf(dateStr, sizeof(dateStr), "%04u-%02u-%02u",
                 static_cast<unsigned>(g_rtcYear), static_cast<unsigned>(g_rtcMonth), static_cast<unsigned>(g_rtcDay));
    } else {
        snprintf(dateStr, sizeof(dateStr), "--");
    }
    if (g_rtcHour >= 0 && g_rtcMin >= 0) {
        snprintf(timeStr, sizeof(timeStr), "%02d:%02d:%02d",
                 static_cast<int>(g_rtcHour), static_cast<int>(g_rtcMin),
                 static_cast<int>(g_rtcSec >= 0 ? g_rtcSec : 0));
    } else {
        snprintf(timeStr, sizeof(timeStr), "--:--:--");
    }

    f.println("date,time,ms,bus,ecu_id,dtc_code,ftb,status_hex");
    if (count == 0U) {
        f.printf("%s,%s,%lu,ALL,NONE,NO_DTC,00,00\n",
                 dateStr, timeStr, static_cast<unsigned long>(millis()));
    } else {
        for (size_t i = 0; i < count; i++) {
            const DtcEntry& e = s_sdDtcSnap[i];
            f.printf("%s,%s,%lu,%s,%s(0x%03X),%s,%02X,%02X\n",
                     dateStr, timeStr, static_cast<unsigned long>(millis()),
                     (e.bus_id == ICM_BUS_IBUS) ? "I-BUS" : "P-BUS",
                     e.ecu_tag, static_cast<unsigned>(e.req_id),
                     e.code,
                     static_cast<unsigned>(e.failure_type),
                     static_cast<unsigned>(e.status));
        }
    }
    f.flush();
    f.close();

    g_dtcLastSavedOk = true;
    const char* slash = strrchr(path, '/');
    strncpy(g_dtcLastFile, slash ? (slash + 1) : path, sizeof(g_dtcLastFile) - 1U);
    g_dtcLastFile[sizeof(g_dtcLastFile) - 1U] = '\0';
    g_dtcSaveSeq++;
}

} // namespace

void initSdLogger() {
    g_stageI   = nullptr;
    g_stageP   = nullptr;
    g_stageCap = 0U;

    if (psramFound()) {
        const size_t psramSz = 32UL * 1024UL;
        g_stageI = static_cast<char*>(ps_malloc(psramSz));
        g_stageP = static_cast<char*>(ps_malloc(psramSz));
        if (g_stageI && g_stageP) {
            g_stageCap = psramSz;
        } else {
            free(g_stageI);
            free(g_stageP);
            g_stageI = nullptr;
            g_stageP = nullptr;
        }
    }
    if (g_stageCap == 0U) {
        const size_t sramSz = 4096U;
        g_stageI = static_cast<char*>(malloc(sramSz));
        g_stageP = static_cast<char*>(malloc(sramSz));
        if (g_stageI && g_stageP) {
            g_stageCap = sramSz;
        } else {
            free(g_stageI);
            free(g_stageP);
            g_stageI   = nullptr;
            g_stageP   = nullptr;
            g_stageCap = 0U;
        }
    }

    canLogFilterInit();
    if (probeOrMountSd()) {
        {
            Spi2Guard guard(true);
            ensureLogDirs();
        }
        userSdConfigLoadOrCreate();
        (void)canLogFilterLoadFromSd();
    }
    g_loggingMode      = LOG_OFF;
    g_logEnabled       = false;
    g_filesClosedSleep = false;
}

void requestSdFlush() {
    g_flushRequested = true;
}

void requestSdSleepClose() {
    g_sleepCloseReq = true;
}

void notifySdBusAwake() {
    if (g_filesClosedSleep) {
        g_busAwakeNotify = true;
    }
}

bool isSdSleepClosed() {
    return g_filesClosedSleep;
}

bool sdEnsureMounted() {
    if (isSdHeldByUsbMsc()) {
        return false;
    }
    if (!g_sdReady) {
        probeOrMountSd();
    }
    return g_sdReady;
}

bool querySdCardInfo(bool& mounted, uint64_t& totalBytes, uint64_t& freeBytes) {
    totalBytes = 0ULL;
    freeBytes  = 0ULL;
    if (isSdHeldByUsbMsc()) {
        mounted = false;
        return false;
    }
    if (!g_sdReady) {
        probeOrMountSd();
    }
    mounted = g_sdReady;
    if (!mounted) return false;
    Spi2Guard guard(true);
    totalBytes = SD.totalBytes();
    const uint64_t used = SD.usedBytes();
    freeBytes  = (totalBytes >= used) ? (totalBytes - used) : 0ULL;
    return true;
}

bool isSdHeldByUsbMsc() {
    return g_usbHoldReq || g_usbHoldAck;
}

bool sdLoggerPauseAndUnmountForUsb() {
    if (g_usbHoldAck) {
        return true;
    }
    if (g_taskHandleSd == nullptr) {
        g_savedModeBeforeUsb = g_loggingMode;
        {
            Spi2Guard guard(true);
            if (g_selfTestFile) {
                g_selfTestFile.flush();
                g_selfTestFile.close();
                SD.remove("/logs/_selftest.tmp");
            }
            if (g_ibusFile) g_ibusFile.close();
            if (g_pbusFile) g_pbusFile.close();
            SD.end();
        }
        g_selfTestSinkWant   = false;
        g_selfTestSinkActive = false;
        g_stageILen          = 0U;
        g_stagePLen          = 0U;
        g_sdReady            = false;
        g_sdAlert            = SD_ALERT_NONE;
        g_logEnabled         = false;
        g_loggingMode        = LOG_OFF;
        g_filesClosedSleep   = false;
        snprintf(g_ibusPath, sizeof(g_ibusPath), "OFF");
        snprintf(g_pbusPath, sizeof(g_pbusPath), "OFF");
        g_usbHoldReq         = true;
        g_usbHoldAck         = true;
        return true;
    }

    g_usbHoldReq = true;
    const uint32_t t0 = millis();
    while (!g_usbHoldAck && (millis() - t0) < 2000UL) {
        vTaskDelay(pdMS_TO_TICKS(5));
    }
    return g_usbHoldAck;
}

bool sdLoggerRemountAndResumeFromUsb(uint64_t* outTotalBytes, uint64_t* outFreeBytes) {
    if (outTotalBytes) *outTotalBytes = 0ULL;
    if (outFreeBytes)  *outFreeBytes  = 0ULL;

    bool ok = probeOrMountSd();
    if (ok) {
        Spi2Guard guard(true);
        const bool cardOk = (SD.cardType() != CARD_NONE);
        if (cardOk) {
            ensureLogDirs();
        }
        File root = cardOk ? SD.open("/") : File();
        const bool rootOk = root && root.isDirectory();
        if (root) root.close();

        File logs = cardOk ? SD.open("/logs") : File();
        const bool logsOk = logs && logs.isDirectory();
        if (logs) logs.close();

        const uint64_t total = cardOk ? SD.totalBytes() : 0ULL;
        const uint64_t used  = cardOk ? SD.usedBytes() : 0ULL;

        if (!cardOk || !rootOk || !logsOk || total == 0ULL) {
            SD.end();
            g_sdReady = false;
            g_sdAlert = SD_ALERT_MISSING;
            ok = false;
        } else {
            if (outTotalBytes) *outTotalBytes = total;
            if (outFreeBytes)  *outFreeBytes  = (total >= used) ? (total - used) : 0ULL;
        }
    }

    if (ok) {
        userSdConfigLoadOrCreate();
        (void)canLogFilterLoadFromSd();
    }

    if (ok && g_savedModeBeforeUsb != LOG_OFF) {
        g_pendingModeReq = static_cast<uint8_t>(g_savedModeBeforeUsb);
    }
    g_savedModeBeforeUsb = LOG_OFF;

    g_usbHoldReq = false;
    const uint32_t t0 = millis();
    while (g_usbHoldAck && (millis() - t0) < 250UL) {
        vTaskDelay(pdMS_TO_TICKS(5));
    }
    return ok;
}

void setSdSelfTestSink(bool active) {
    if (active) {
        g_selfTestWriteFail = false;
    }
    g_selfTestSinkWant = active;
}

bool didSdSelfTestWriteFail() {
    return g_selfTestWriteFail;
}

void requestDtcCsvExport() {
    g_dtcSaveRequested = true;
}

void toggleSdLogging() {
    g_toggleRequested = true;
}

void setSdLoggingMode(SdLoggingMode mode) {
    g_pendingModeReq = static_cast<uint8_t>(mode);
}

SdLoggingMode getSdLoggingMode() {
    return g_loggingMode;
}

bool isSdLoggingActive() {
    return g_loggingMode != LOG_OFF;
}

void updateSdRtcStamp(uint16_t year, uint8_t month, uint8_t day, int8_t hour, int8_t minute, int8_t second) {
    g_rtcYear  = year;
    g_rtcMonth = month;
    g_rtcDay   = day;
    g_rtcHour  = hour;
    g_rtcMin   = minute;
    g_rtcSec   = second;
}

void getSdLoggerStats(SdLoggerStats& out) {
    if (isSdHeldByUsbMsc()) {
        out.sdReady     = false;
        out.logEnabled  = false;
        out.loggingMode = LOG_OFF;
        out.sdAlert     = SD_ALERT_NONE;
        snprintf(out.sdActivePath, sizeof(out.sdActivePath), "USB MSC");
    } else {
        out.sdReady     = g_sdReady;
        out.logEnabled  = (g_loggingMode != LOG_OFF) && g_logEnabled;
        out.loggingMode = g_loggingMode;
        out.sdAlert     = g_sdAlert;
        if (g_loggingMode == LOG_IBUS) {
            strncpy(out.sdActivePath, g_ibusPath, sizeof(out.sdActivePath) - 1U);
        } else if (g_loggingMode == LOG_PBUS) {
            strncpy(out.sdActivePath, g_pbusPath, sizeof(out.sdActivePath) - 1U);
        } else if (g_loggingMode == LOG_BOTH) {
            snprintf(out.sdActivePath, sizeof(out.sdActivePath), "I+P ACTIVE");
        } else {
            snprintf(out.sdActivePath, sizeof(out.sdActivePath), "LOG OFF");
        }
        out.sdActivePath[sizeof(out.sdActivePath) - 1U] = '\0';
    }

    out.loggedIBus     = g_loggedIBus;
    out.loggedPBus     = g_loggedPBus;
    out.ibusBytes      = g_ibusBytes;
    out.pbusBytes      = g_pbusBytes;
    out.sdDrops        = g_sdDrops + g_pbusRing.drops() + g_ibusRing.drops();
    out.dtcSaveSeq     = g_dtcSaveSeq;
    out.dtcLastSavedOk = g_dtcLastSavedOk;
    strncpy(out.dtcLastFile, g_dtcLastFile, sizeof(out.dtcLastFile) - 1U);
    out.dtcLastFile[sizeof(out.dtcLastFile) - 1U] = '\0';
}

void taskSdLogger(void* param) {
    (void)param;

    while (true) {
        if (g_usbHoldReq) {
            if (!g_usbHoldAck) {
                g_savedModeBeforeUsb = g_loggingMode;
                if (g_selfTestFile) {
                    Spi2Guard guard(true);
                    g_selfTestFile.flush();
                    g_selfTestFile.close();
                    SD.remove("/logs/_selftest.tmp");
                }
                g_selfTestSinkWant   = false;
                g_selfTestSinkActive = false;

                flushStages(true);
                {
                    Spi2Guard guard(true);
                    if (g_ibusFile) g_ibusFile.close();
                    if (g_pbusFile) g_pbusFile.close();
                    SD.end();
                }
                g_sdReady          = false;
                g_sdAlert          = SD_ALERT_NONE;
                g_stageILen        = 0U;
                g_stagePLen        = 0U;
                g_logEnabled       = false;
                g_loggingMode      = LOG_OFF;
                g_filesClosedSleep = false;
                snprintf(g_ibusPath, sizeof(g_ibusPath), "OFF");
                snprintf(g_pbusPath, sizeof(g_pbusPath), "OFF");
                g_usbHoldAck = true;
            }
            while (g_pbusRing.pop(s_sdRecTmp)) {}
            while (g_ibusRing.pop(s_sdRecTmp)) {}
            while (g_diagRing.pop(s_sdDiagTmp)) {}
            g_flushRequested   = false;
            g_dtcSaveRequested = false;
            g_toggleRequested  = false;
            g_pendingModeReq   = 0xFFU;
            g_sleepCloseReq    = false;
            g_busAwakeNotify   = false;
            vTaskDelay(pdMS_TO_TICKS(20));
            continue;
        } else if (g_usbHoldAck) {
            g_usbHoldAck = false;
        }

        const uint32_t nowMs = millis();

        if (g_dtcSaveRequested) {
            g_dtcSaveRequested = false;
            writeDtcReportToSd();
        }

        // Synthetic selftest SD sink lifecycle (writes /logs/_selftest.tmp then removes it)
        if (g_selfTestSinkWant != g_selfTestSinkActive) {
            if (g_selfTestSinkWant) {
                if (!g_sdReady) probeOrMountSd();
                if (g_sdReady) {
                    Spi2Guard guard(true);
                    ensureLogDirs();
                    if (g_selfTestFile) g_selfTestFile.close();
                    g_selfTestFile = SD.open("/logs/_selftest.tmp", FILE_WRITE);
                    if (!g_selfTestFile) {
                        g_selfTestWriteFail = true;
                    }
                } else {
                    g_selfTestWriteFail = true;
                }
                g_stagePLen = 0U;
                g_selfTestSinkActive = true;
            } else {
                if (g_sdReady && g_selfTestFile) {
                    Spi2Guard guard(true);
                    if (g_stagePLen > 0U && g_stageP) {
                        const size_t w = g_selfTestFile.write(reinterpret_cast<const uint8_t*>(g_stageP), g_stagePLen);
                        if (w != g_stagePLen) g_selfTestWriteFail = true;
                        g_stagePLen = 0U;
                    }
                    g_selfTestFile.flush();
                    g_selfTestFile.close();
                    SD.remove("/logs/_selftest.tmp");
                }
                g_selfTestSinkActive = false;
            }
        }

        // Sleep close on 0x060 -> 00 00: flush remaining rings & close open FAT32 CSV handles
        if (g_sleepCloseReq) {
            g_sleepCloseReq  = false;
            g_busAwakeNotify = false;
            if (!g_filesClosedSleep) {
                const bool wantP = (g_loggingMode == LOG_PBUS || g_loggingMode == LOG_BOTH);
                const bool wantI = (g_loggingMode == LOG_IBUS || g_loggingMode == LOG_BOTH);
                while (g_pbusRing.pop(s_sdRecTmp)) {
                    if (!wantP || (s_sdRecTmp.flags & ICM_CAN_FLAG_SYNTH_TEST) != 0U ||
                        !canLogFilterAllows(ICM_BUS_PBUS, s_sdRecTmp.can_id)) continue;
                    g_loggedPBus++;
                    if (g_sdReady && g_logEnabled && ensureBusFileOpen('P')) {
                        size_t len = 0;
                        formatCanCsvLine(s_sdRecTmp, s_sdLineBuf, sizeof(s_sdLineBuf), len);
                        if (len > 0U) {
                            if (g_stageP && g_stageCap > 0U) {
                                if (g_stagePLen + len > g_stageCap) flushStages(false);
                                memcpy(g_stageP + g_stagePLen, s_sdLineBuf, len);
                                g_stagePLen += len;
                            } else if (g_pbusFile) {
                                Spi2Guard guard(true);
                                g_pbusBytes += static_cast<uint32_t>(g_pbusFile.write(reinterpret_cast<const uint8_t*>(s_sdLineBuf), len));
                            }
                        }
                    }
                }
                while (g_ibusRing.pop(s_sdRecTmp)) {
                    if (!wantI || (s_sdRecTmp.flags & ICM_CAN_FLAG_SYNTH_TEST) != 0U ||
                        !canLogFilterAllows(ICM_BUS_IBUS, s_sdRecTmp.can_id)) continue;
                    g_loggedIBus++;
                    if (g_sdReady && g_logEnabled && ensureBusFileOpen('I')) {
                        size_t len = 0;
                        formatCanCsvLine(s_sdRecTmp, s_sdLineBuf, sizeof(s_sdLineBuf), len);
                        if (len > 0U) {
                            if (g_stageI && g_stageCap > 0U) {
                                if (g_stageILen + len > g_stageCap) flushStages(false);
                                memcpy(g_stageI + g_stageILen, s_sdLineBuf, len);
                                g_stageILen += len;
                            } else if (g_ibusFile) {
                                Spi2Guard guard(true);
                                g_ibusBytes += static_cast<uint32_t>(g_ibusFile.write(reinterpret_cast<const uint8_t*>(s_sdLineBuf), len));
                            }
                        }
                    }
                }
                while (g_diagRing.pop(s_sdDiagTmp)) {
                    writeDiagRecordToSd(s_sdDiagTmp);
                }
                flushStages(true);
                {
                    Spi2Guard guard(true);
                    if (g_ibusFile) g_ibusFile.close();
                    if (g_pbusFile) g_pbusFile.close();
                }
                g_stageILen        = 0U;
                g_stagePLen        = 0U;
                g_filesClosedSleep = true;
            }
        }

        bool applyStateChange = false;
        SdLoggingMode targetMode = g_loggingMode;

        if (g_pendingModeReq != 0xFFU) {
            const uint8_t req = g_pendingModeReq;
            g_pendingModeReq = 0xFFU;
            if (req <= static_cast<uint8_t>(LOG_BOTH)) {
                targetMode = static_cast<SdLoggingMode>(req);
                applyStateChange = (targetMode != g_loggingMode) || g_filesClosedSleep;
                g_filesClosedSleep = false;
            }
        } else if (g_toggleRequested) {
            g_toggleRequested = false;
            targetMode = (g_loggingMode == LOG_OFF) ? LOG_BOTH : LOG_OFF;
            applyStateChange = true;
            g_filesClosedSleep = false;
        } else if (g_busAwakeNotify) {
            g_busAwakeNotify = false;
            if (g_filesClosedSleep) {
                g_filesClosedSleep = false;
                if (g_loggingMode != LOG_OFF) {
                    targetMode       = g_loggingMode;
                    applyStateChange = true;
                }
            }
        }

        if (applyStateChange) {
            flushStages(true);
            {
                Spi2Guard guard(true);
                if (g_ibusFile) g_ibusFile.close();
                if (g_pbusFile) g_pbusFile.close();
            }
            g_stageILen = 0U;
            g_stagePLen = 0U;

            if (targetMode == LOG_OFF) {
                g_loggingMode = LOG_OFF;
                g_logEnabled  = false;
                snprintf(g_ibusPath, sizeof(g_ibusPath), "OFF");
                snprintf(g_pbusPath, sizeof(g_pbusPath), "OFF");
            } else {
                if (!g_sdReady) {
                    probeOrMountSd();
                }
                if (g_sdReady) {
                    checkSdFreeSpace(nowMs);
                    {
                        Spi2Guard guard(true);
                        ensureLogDirs();
                    }
                    // ARM only: CSVs are created lazily by ensureBusFileOpen() on the first real frame,
                    // so enabling logging (or a bus wake) with a silent bus never leaves empty files.
                    g_logEnabled     = true;
                    g_loggingMode    = targetMode;
                    g_lastSyncMs     = nowMs;
                    g_openRetryAtMs  = 0U;
                    snprintf(g_ibusPath, sizeof(g_ibusPath), "WAIT I-BUS");
                    snprintf(g_pbusPath, sizeof(g_pbusPath), "WAIT P-BUS");
                    if (g_sdAlert != SD_ALERT_FULL) {
                        g_sdAlert = SD_ALERT_NONE;
                    }
                } else {
                    g_sdAlert     = SD_ALERT_MISSING;
                    g_logEnabled  = false;
                    g_loggingMode = LOG_OFF;
                    icm2_notify_error(ERR_SRC_SD_WRITE, 1U, "NO SD CARD");
                }
            }
        }

        if (g_selfTestSinkActive) {
            while (g_pbusRing.pop(s_sdRecTmp)) {
                if ((s_sdRecTmp.flags & ICM_CAN_FLAG_SYNTH_TEST) == 0U) continue;
                if (g_sdReady && g_selfTestFile) {
                    size_t len = 0;
                    formatCanCsvLine(s_sdRecTmp, s_sdLineBuf, sizeof(s_sdLineBuf), len);
                    if (len > 0U) {
                        if (g_stageP && g_stageCap > 0U) {
                            if (g_stagePLen + len > g_stageCap) {
                                Spi2Guard guard(true);
                                const size_t w = g_selfTestFile.write(reinterpret_cast<const uint8_t*>(g_stageP), g_stagePLen);
                                if (w != g_stagePLen) g_selfTestWriteFail = true;
                                g_stagePLen = 0U;
                            }
                            memcpy(g_stageP + g_stagePLen, s_sdLineBuf, len);
                            g_stagePLen += len;
                            if (g_stagePLen >= SD_FLUSH_CHUNK_BYTES) {
                                Spi2Guard guard(true);
                                const size_t w = g_selfTestFile.write(reinterpret_cast<const uint8_t*>(g_stageP), g_stagePLen);
                                if (w != g_stagePLen) g_selfTestWriteFail = true;
                                g_stagePLen = 0U;
                            }
                        } else {
                            Spi2Guard guard(true);
                            const size_t w = g_selfTestFile.write(reinterpret_cast<const uint8_t*>(s_sdLineBuf), len);
                            if (w != len) g_selfTestWriteFail = true;
                        }
                    }
                }
            }
            while (g_ibusRing.pop(s_sdRecTmp)) {}
            vTaskDelay(pdMS_TO_TICKS(10));
            continue;
        }

        if (g_loggingMode == LOG_OFF || g_filesClosedSleep) {
            while (g_pbusRing.pop(s_sdRecTmp)) {}
            while (g_ibusRing.pop(s_sdRecTmp)) {}
            while (g_diagRing.pop(s_sdDiagTmp)) {}
            g_flushRequested = false;
            vTaskDelay(pdMS_TO_TICKS(25));
            continue;
        }

        checkSdFreeSpace(nowMs);
        maybeStampBootFiles();

        const bool wantP = (g_loggingMode == LOG_PBUS || g_loggingMode == LOG_BOTH);
        const bool wantI = (g_loggingMode == LOG_IBUS || g_loggingMode == LOG_BOTH);

        while (g_pbusRing.pop(s_sdRecTmp)) {
            if (!wantP || (s_sdRecTmp.flags & ICM_CAN_FLAG_SYNTH_TEST) != 0U ||
                !canLogFilterAllows(ICM_BUS_PBUS, s_sdRecTmp.can_id)) continue;
            g_loggedPBus++;
            if (g_sdReady && g_logEnabled && ensureBusFileOpen('P')) {
                size_t len = 0;
                formatCanCsvLine(s_sdRecTmp, s_sdLineBuf, sizeof(s_sdLineBuf), len);
                if (len > 0U) {
                    if (g_stageP && g_stageCap > 0U) {
                        if (g_stagePLen + len > g_stageCap) {
                            flushStages(false);
                            taskYIELD();
                        }
                        memcpy(g_stageP + g_stagePLen, s_sdLineBuf, len);
                        g_stagePLen += len;
                        if (g_stagePLen >= SD_FLUSH_CHUNK_BYTES) {
                            flushStages(false);
                            taskYIELD();
                        }
                    } else if (g_pbusFile) {
                        Spi2Guard guard(true);
                        const size_t w = g_pbusFile.write(reinterpret_cast<const uint8_t*>(s_sdLineBuf), len);
                        g_pbusBytes += static_cast<uint32_t>(w);
                        if (w != len) {
                            g_sdDrops++;
                            g_sdAlert = SD_ALERT_WRITE_FAIL;
                        }
                    }
                }
            }
        }

        while (g_ibusRing.pop(s_sdRecTmp)) {
            if (!wantI || (s_sdRecTmp.flags & ICM_CAN_FLAG_SYNTH_TEST) != 0U ||
                !canLogFilterAllows(ICM_BUS_IBUS, s_sdRecTmp.can_id)) continue;
            g_loggedIBus++;
            if (g_sdReady && g_logEnabled && ensureBusFileOpen('I')) {
                size_t len = 0;
                formatCanCsvLine(s_sdRecTmp, s_sdLineBuf, sizeof(s_sdLineBuf), len);
                if (len > 0U) {
                    if (g_stageI && g_stageCap > 0U) {
                        if (g_stageILen + len > g_stageCap) {
                            flushStages(false);
                            taskYIELD();
                        }
                        memcpy(g_stageI + g_stageILen, s_sdLineBuf, len);
                        g_stageILen += len;
                        if (g_stageILen >= SD_FLUSH_CHUNK_BYTES) {
                            flushStages(false);
                            taskYIELD();
                        }
                    } else if (g_ibusFile) {
                        Spi2Guard guard(true);
                        const size_t w = g_ibusFile.write(reinterpret_cast<const uint8_t*>(s_sdLineBuf), len);
                        g_ibusBytes += static_cast<uint32_t>(w);
                        if (w != len) {
                            g_sdDrops++;
                            g_sdAlert = SD_ALERT_WRITE_FAIL;
                        }
                    }
                }
            }
        }

        while (g_diagRing.pop(s_sdDiagTmp)) {
            writeDiagRecordToSd(s_sdDiagTmp);
        }

        if ((g_sdDrops + g_pbusRing.drops() + g_ibusRing.drops()) > 0U && g_sdAlert == SD_ALERT_NONE) {
            g_sdAlert = SD_ALERT_DROPS;
        }

        const bool wantFlush = g_flushRequested || ((nowMs - g_lastSyncMs) >= SD_SYNC_INTERVAL_MS);
        if (wantFlush) {
            g_flushRequested = false;
            flushStages(true);
        }

        vTaskDelay(pdMS_TO_TICKS(25));
    }
}
