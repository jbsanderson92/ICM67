// =============================================================================
// flasher_engine.cpp - GMLAN service programming state machine
// =============================================================================
#include "flasher_engine.h"

#include <FS.h>
#include <SD.h>
#include <esp_heap_caps.h>
#include <esp_task_wdt.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#include <strings.h>

#include "flasher_pkg.h"
#include "flasher_security.h"
#include "../err_notify.h"     // icm2_notify_error (ERR toast on unreachable bus/ECU)
#include "../shared_state.h"   // Spi2Guard

// =============================================================================
// GMLAN FRAMING CONSTANTS  (per-module framing adjustments only touch this block)
// =============================================================================
namespace flasher_gmlan {

// ---- Service IDs ------------------------------------------------------------------
constexpr uint8_t  kSidReturnToNormal     = 0x20;
constexpr uint8_t  kSidReadDataById       = 0x1A;
constexpr uint8_t  kSidReadMemoryByAddr   = 0x23;
constexpr uint8_t  kSidSecurityAccess     = 0x27;
constexpr uint8_t  kSidDisableNormalComm  = 0x28;
constexpr uint8_t  kSidRequestDownload    = 0x34;
constexpr uint8_t  kSidTransferData       = 0x36;
constexpr uint8_t  kSidTesterPresent      = 0x3E;
constexpr uint8_t  kSidReportProgState    = 0xA2;
constexpr uint8_t  kSidProgrammingMode    = 0xA5;

// ---- $34 RequestDownload : [34][00][size x 4] -> [74] ------------------------------
constexpr uint8_t  kRd34DataFormat        = 0x00;  // 0x00 = uncompressed / unencrypted
constexpr uint8_t  kRd34AddrBytes         = 0;     // GMLAN sec 8.12: no address in $34
constexpr uint8_t  kRd34SizeBytes         = 4;     // 4-byte Big-Endian size ([06 34 00 sz3 sz2 sz1 sz0])

// ---- $36 TransferData : [36][sub][addr x 4][data...] --------------------------------
constexpr uint8_t  kTd36SubDownload       = 0x00;  // download
constexpr uint8_t  kTd36SubDownloadExec   = 0x80;  // downloadAndExecute (start loader)
constexpr uint8_t  kTd36AddrBytes         = 4;     // 4-byte Big-Endian addr -> 262B (0x106) for 256B blocks
constexpr uint8_t  kTd36Retries           = 0;     // re-send a block on TIMEOUT/TX_FAIL (never on NRC)
constexpr bool     kExecuteLoaderAfterDownload = true;
constexpr uint32_t kLoaderExecP2Ms        = 5000UL;
constexpr uint32_t kLoaderStartDelayMs    = 250;

// ---- $23 ReadMemoryByAddress : [23][addr x 3][00][chunkLen<=0x40] -> [63][addr x 3][data]
constexpr uint8_t  kRm23AddrBytes         = 3;
constexpr uint16_t kRm23MaxBlock          = 0x40;  // 64 bytes max (len MSB stays 0x00)

// ---- $1A ident DIDs queried (GMW3110 standard order) ---------------------------------
constexpr uint8_t  kIdentDids[]           = {0xCB, 0xC1, 0x90, 0xB0};

// ---- $A5 programming mode -------------------------------------------------------------
constexpr uint8_t  kA5RequestProgMode     = 0x01;  // requestProgrammingMode -> [01 E5]
constexpr uint8_t  kA5RequestProgModeHS   = 0x02;  // requestProgrammingMode_HighSpeed -> [01 E5]
constexpr uint8_t  kA5EnableProgMode      = 0x03;  // enableProgrammingMode (transmit-only)
constexpr uint32_t kA5EnterSettleMs       = 50;
constexpr uint32_t kBitrateSettleMs       = 100;

// ---- Finalize -------------------------------------------------------------------------
constexpr uint32_t kPostResetDelayMs      = 200;

// ---- Bus nominal rates (C6 TWAI defaults) ------------------------------------------------
constexpr uint32_t kPBusNominalBps        = 500000UL;
constexpr uint32_t kIBusNominalBps        = 33333UL;

constexpr size_t   kWorkBufBytes          = 4096U + 16U;   // >= $36 header + max chunk_size

} // namespace flasher_gmlan

using namespace flasher_gmlan;

namespace flasher_engine_impl {

const char* programmedStateStr(uint8_t state) {
    switch (state) {
        case 0x00U: return "fullyProgrammed";
        case 0x01U: return "noOpSwOrCal";
        case 0x02U: return "noOpSw";
        case 0x03U: return "noCal";
        case 0x50U: return "eepromErased";
        case 0x51U: return "eepromProgrammed";
        default:    return "unknown";
    }
}

void putBe(uint8_t* p, uint32_t v, uint8_t n) {
    for (uint8_t i = 0; i < n; i++) p[i] = static_cast<uint8_t>(v >> (8U * (n - 1U - i)));
}

uint32_t getBe(const uint8_t* p, uint8_t n) {
    uint32_t v = 0;
    for (uint8_t i = 0; i < n; i++) v = (v << 8) | p[i];
    return v;
}

bool rateMatches(uint32_t a, uint32_t b) {
    const uint32_t d = a > b ? a - b : b - a;
    return d * 100UL <= b;   // within 1 %
}

void hexAscii(const uint8_t* d, size_t n, char* out, size_t cap) {
    size_t w = 0;
    out[0] = '\0';
    for (size_t i = 0; i < n && w + 4U < cap; i++) w += snprintf(out + w, cap - w, "%02X", d[i]);
    if (w + 4U < cap) { out[w++] = ' '; out[w++] = '"'; }
    for (size_t i = 0; i < n && w + 2U < cap; i++) out[w++] = (d[i] >= 0x20 && d[i] < 0x7F) ? static_cast<char>(d[i]) : '.';
    if (w + 1U < cap) out[w++] = '"';
    out[w < cap ? w : cap - 1U] = '\0';
}

} // namespace flasher_engine_impl

using namespace flasher_engine_impl;

// =============================================================================
// Names
// =============================================================================
const char* flasherModeStr(FlashMode m) {
    switch (m) {
        case FLASH_MODE_READ_BACKUP: return "READ_BACKUP";
        case FLASH_MODE_DRY_RUN:     return "DRY_RUN";
        case FLASH_MODE_PROGRAM:     return "PROGRAM";
        default:                     return "?";
    }
}

const char* flasherStateStr(FlashEngineState s) {
    switch (s) {
        case FES_IDLE:            return "IDLE";
        case FES_PRELOAD:         return "PRELOAD";
        case FES_BUS_OPEN:        return "BUS_OPEN";
        case FES_IDENT:           return "IDENT";
        case FES_DISABLE_COMM:    return "DISABLE_COMM";
        case FES_SECURITY:        return "SECURITY";
        case FES_PROG_MODE:       return "PROG_MODE";
        case FES_BITRATE:         return "BITRATE";
        case FES_LOADER_DOWNLOAD: return "LOADER_DOWNLOAD";
        case FES_LOADER_EXEC:     return "LOADER_EXEC";
        case FES_APP_ERASE:       return "APP_ERASE";
        case FES_APP_TRANSFER:    return "APP_TRANSFER";
        case FES_FINALIZE:        return "FINALIZE";
        case FES_READ_MEMORY:     return "READ_MEMORY";
        case FES_SAVE_DUMP:       return "SAVE_DUMP";
        case FES_RESTORE:         return "RESTORE";
        case FES_DONE:            return "DONE";
        case FES_FAILED:          return "FAILED";
        case FES_ABORTED:         return "ABORTED";
        default:                  return "?";
    }
}

GmlanFlashEngine& flasherEngine() {
    static GmlanFlashEngine s_engine;
    return s_engine;
}

// =============================================================================
// Framing helpers
// =============================================================================
size_t GmlanFlashEngine::transferDataHeaderBytes() {
    return 2U + kTd36AddrBytes;
}

size_t GmlanFlashEngine::buildRequestDownloadRequest(uint32_t addr, uint32_t size, uint8_t* out, size_t cap) {
    const size_t n = 2U + kRd34AddrBytes + kRd34SizeBytes;
    if (!out || cap < n) return 0;
    out[0] = kSidRequestDownload;
    out[1] = kRd34DataFormat;
    if (kRd34AddrBytes) putBe(&out[2], addr, kRd34AddrBytes);
    putBe(&out[2 + kRd34AddrBytes], size, kRd34SizeBytes);
    return n;
}

size_t GmlanFlashEngine::buildTransferDataRequest(uint32_t addr, const uint8_t* data, size_t len, uint8_t* out, size_t cap) {
    const size_t hdr = transferDataHeaderBytes();
    if (!out || (len && !data) || cap < hdr + len || hdr + len > FLASHER_ISOTP_MAX_PAYLOAD) return 0;
    out[0] = kSidTransferData;
    out[1] = kTd36SubDownload;
    putBe(&out[2], addr, kTd36AddrBytes);
    if (len) memcpy(&out[hdr], data, len);
    return hdr + len;
}

size_t GmlanFlashEngine::buildExecuteRequest(uint32_t addr, uint8_t* out, size_t cap) {
    const size_t hdr = transferDataHeaderBytes();
    if (!out || cap < hdr) return 0;
    out[0] = kSidTransferData;
    out[1] = kTd36SubDownloadExec;
    putBe(&out[2], addr, kTd36AddrBytes);
    return hdr;
}

size_t GmlanFlashEngine::buildReadMemoryRequest(uint32_t addr, uint16_t size, uint8_t* out, size_t cap) {
    const size_t n = 1U + kRm23AddrBytes + 2U;
    if (!out || cap < n || size == 0U || size > kRm23MaxBlock) return 0;
    out[0] = kSidReadMemoryByAddr;
    putBe(&out[1], addr, kRm23AddrBytes);
    out[1 + kRm23AddrBytes]      = 0x00U;
    out[1 + kRm23AddrBytes + 1U] = static_cast<uint8_t>(size & 0xFFU);
    return n;
}

size_t GmlanFlashEngine::stripReadMemoryHeader(uint32_t expectedAddr, const uint8_t* resp, size_t respLen,
                                               size_t expectedDataLen, const uint8_t*& dataOut) {
    dataOut = nullptr;
    const size_t hdrLen = 1U + kRm23AddrBytes;   // 0x63 + 3-byte Big-Endian address echo
    if (!resp || respLen != (hdrLen + expectedDataLen) || resp[0] != 0x63U) return 0U;
    const uint32_t echoedAddr = getBe(resp + 1U, kRm23AddrBytes);
    if (echoedAddr != (expectedAddr & 0x00FFFFFFUL)) return 0U;
    dataOut = resp + hdrLen;
    return expectedDataLen;
}

// =============================================================================
// Snapshot / status
// =============================================================================
void GmlanFlashEngine::getSnapshot(FlashProgressSnapshot& out) const {
    portENTER_CRITICAL(&mux_);
    out = snap_;
    portEXIT_CRITICAL(&mux_);
    if (out.running) out.elapsedMs = millis() - out.startedMs;
}

void GmlanFlashEngine::setState(FlashEngineState st, const char* label) {
    portENTER_CRITICAL(&mux_);
    snap_.state = st;
    strncpy(snap_.stageLabel, label ? label : "", sizeof(snap_.stageLabel) - 1U);
    snap_.stageLabel[sizeof(snap_.stageLabel) - 1U] = '\0';
    snap_.seq++;
    portEXIT_CRITICAL(&mux_);
    log_.log("STATE %s - %s", flasherStateStr(st), label ? label : "");
}

void GmlanFlashEngine::setStatus(const char* fmt, ...) {
    char tmp[sizeof(snap_.statusText)];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(tmp, sizeof(tmp), fmt, ap);
    va_end(ap);
    portENTER_CRITICAL(&mux_);
    memcpy(snap_.statusText, tmp, sizeof(tmp));
    snap_.seq++;
    portEXIT_CRITICAL(&mux_);
}

void GmlanFlashEngine::setProgress(uint32_t done, uint32_t total) {
    portENTER_CRITICAL(&mux_);
    snap_.bytesDone  = done;
    snap_.bytesTotal = total;
    snap_.percent    = total ? static_cast<uint8_t>((static_cast<uint64_t>(done) * 100ULL) / total) : 0U;
    snap_.seq++;
    portEXIT_CRITICAL(&mux_);
}

bool GmlanFlashEngine::fail(const char* fmt, ...) {
    char tmp[sizeof(snap_.statusText)];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(tmp, sizeof(tmp), fmt, ap);
    va_end(ap);
    portENTER_CRITICAL(&mux_);
    memcpy(snap_.statusText, tmp, sizeof(tmp));
    snap_.lastNrc = tp_.lastNrc() ? tp_.lastNrc() : snap_.lastNrc;
    snap_.seq++;
    portEXIT_CRITICAL(&mux_);
    log_.log("FAIL %s", tmp);
    return false;
}

void GmlanFlashEngine::waitHook(void* ctx) {
    GmlanFlashEngine* e = static_cast<GmlanFlashEngine*>(ctx);
    if (e && e->wdtSubscribed_) esp_task_wdt_reset();
}

void GmlanFlashEngine::sleepWithKeepAlive(uint32_t ms) {
    const uint32_t t0 = millis();
    while ((millis() - t0) < ms) {
        if (busOpen_) tp_.serviceKeepAlive();
        waitHook(this);
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

// =============================================================================
// Job control
// =============================================================================
bool GmlanFlashEngine::start(FlashMode mode, size_t pkgIdx, String& err) {
    if (running_) { err = "flasher busy"; return false; }
    if (flasherBusSessionActive()) { err = "bus held by another flasher session"; return false; }
    FlashPackageManager& pm = flasherPkgManager();
    const FlashManifest* m = pm.get(pkgIdx);
    if (!m) { err = "invalid package index (scan first)"; return false; }
    if (mode == FLASH_MODE_READ_BACKUP && !m->protocol.hasBootloaderDump) {
        err = "manifest has no protocol.bootloader_dump_addr/size";
        return false;
    }
    if (!flasherBusIdFromName(m->transport.bus)) { err = String("unsupported transport.bus '") + m->transport.bus + "'"; return false; }
    if (m->security.order[0] &&
        strcasecmp(m->security.order, "PRE_A5") != 0 &&
        strcasecmp(m->security.order, "POST_A5") != 0 &&
        strcasecmp(m->security.order, "NONE") != 0) {
        err = String("unsupported security.order '") + m->security.order + "'";
        return false;
    }
    if (static_cast<size_t>(m->protocol.chunkSize) + transferDataHeaderBytes() > kWorkBufBytes) {
        err = "protocol.chunk_size too large";
        return false;
    }

    memcpy(&m_, m, sizeof(m_));
    mode_            = mode;
    pkgIdx_          = pkgIdx;
    abort_           = false;
    busOpen_         = false;
    progModeEntered_ = false;
    eraseStarted_    = false;
    securityDone_    = false;
    progressBase_    = 0;
    lastResult_      = FLASH_REQ_OK;

    portENTER_CRITICAL(&mux_);
    memset(&snap_, 0, sizeof(snap_));
    snap_.state     = FES_IDLE;
    snap_.mode      = mode;
    snap_.busId     = flasherBusIdFromName(m_.transport.bus);
    snap_.running   = true;
    snap_.startedMs = millis();
    strncpy(snap_.pkgId, m_.id, sizeof(snap_.pkgId) - 1U);
    strncpy(snap_.stageLabel, "Starting", sizeof(snap_.stageLabel) - 1U);
    snap_.seq = 1;
    portEXIT_CRITICAL(&mux_);

    running_ = true;
    if (xTaskCreatePinnedToCore(taskEntry, "Task_Flasher", 8192, this, 10, &task_, 0) != pdPASS) {
        running_ = false;
        portENTER_CRITICAL(&mux_);
        snap_.running = false;
        portEXIT_CRITICAL(&mux_);
        err = "task create failed";
        return false;
    }
    return true;
}

void GmlanFlashEngine::requestAbort() {
    if (!running_) return;
    abort_ = true;
    tp_.requestAbort();
}

void GmlanFlashEngine::taskEntry(void* arg) {
    static_cast<GmlanFlashEngine*>(arg)->run();
    vTaskDelete(nullptr);
}

void GmlanFlashEngine::run() {
    wdtSubscribed_ = (esp_task_wdt_add(nullptr) == ESP_OK);
    log_.open(m_.id);
    log_.log("JOB %s package='%s' (%s) module=%s pn=%s ver=%s dir=%s", flasherModeStr(mode_), m_.id, m_.title,
             m_.module, m_.partNumber, m_.version, m_.dirPath);

    reqBuf_  = static_cast<uint8_t*>(heap_caps_malloc(kWorkBufBytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    respBuf_ = static_cast<uint8_t*>(heap_caps_malloc(kWorkBufBytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    if (!reqBuf_)  reqBuf_  = static_cast<uint8_t*>(heap_caps_malloc(kWorkBufBytes, MALLOC_CAP_8BIT));
    if (!respBuf_) respBuf_ = static_cast<uint8_t*>(heap_caps_malloc(kWorkBufBytes, MALLOC_CAP_8BIT));

    bool ok = false;
    if (!reqBuf_ || !respBuf_) {
        fail("out of memory (work buffers)");
    } else {
        switch (mode_) {
            case FLASH_MODE_READ_BACKUP: ok = runReadBackup(); break;
            case FLASH_MODE_DRY_RUN:     ok = runDryRun();     break;
            case FLASH_MODE_PROGRAM:     ok = runProgram();    break;
        }
    }
    if (!ok && busOpen_ && progModeEntered_) bestEffortRecover();
    closeBus();

    // PSRAM images are released after every job; the UI re-preloads for the next one.
    if (mode_ != FLASH_MODE_READ_BACKUP) flasherPkgManager().releaseBuffers();
    heap_caps_free(reqBuf_);
    heap_caps_free(respBuf_);
    reqBuf_ = respBuf_ = nullptr;

    const bool aborted = !ok && abort_;
    setState(ok ? FES_DONE : (aborted ? FES_ABORTED : FES_FAILED), ok ? "Complete" : (aborted ? "Aborted" : "Failed"));
    if (!ok && !aborted) {
        if (strncmp(snap_.statusText, "bus:", 4) == 0) {
            icm2_notify_error(ERR_SRC_C6_LINK, flasherBusIdFromName(m_.transport.bus), "CAN BRIDGE OFFLINE", true);
        } else if (lastResult_ == FLASH_REQ_TIMEOUT || lastResult_ == FLASH_REQ_TX_FAIL ||
                   strstr(snap_.statusText, "not responding") != nullptr) {
            char msg[40];
            snprintf(msg, sizeof(msg), "NO RESP 0x%03lX (%s)",
                     static_cast<unsigned long>(m_.transport.txId),
                     m_.transport.bus[0] ? m_.transport.bus : "CAN");
            icm2_notify_error(ERR_SRC_CAN_BUS, static_cast<uint16_t>(m_.transport.txId), msg, true);
        }
    }
    log_.log("RESULT %s after %lu ms", ok ? "SUCCESS" : (aborted ? "ABORTED" : "FAILED"),
             static_cast<unsigned long>(millis() - snap_.startedMs));
    const bool logged = log_.close();

    portENTER_CRITICAL(&mux_);
    snap_.success        = ok;
    snap_.finished       = true;
    snap_.running        = false;
    snap_.ecuMayBeInBoot = !ok && mode_ == FLASH_MODE_PROGRAM && (eraseStarted_ || progModeEntered_);
    snap_.elapsedMs      = millis() - snap_.startedMs;
    if (logged) {
        strncpy(snap_.logPath, log_.path(), sizeof(snap_.logPath) - 1U);
    }
    if (snap_.outputPath[0] == '\0' && logged) {
        strncpy(snap_.outputPath, log_.path(), sizeof(snap_.outputPath) - 1U);
    }
    snap_.seq++;
    portEXIT_CRITICAL(&mux_);

    if (wdtSubscribed_) esp_task_wdt_delete(nullptr);
    wdtSubscribed_ = false;
    task_    = nullptr;
    running_ = false;
}

// =============================================================================
// Request helpers
// =============================================================================
FlashReqResult GmlanFlashEngine::doRequest(const uint8_t* req, size_t len, uint32_t p2StarMs,
                                             bool functional, uint32_t p2Ms) {
    respLen_ = 0;
    FlashReqResult r;
    if (functional) {
        r = tp_.requestFunctional(req, static_cast<uint8_t>(len), respBuf_, kWorkBufBytes, respLen_, p2Ms, p2StarMs);
    } else {
        r = tp_.request(req, len, respBuf_, kWorkBufBytes, respLen_, p2Ms, p2StarMs);
    }
    lastResult_ = r;
    if (r == FLASH_REQ_NRC) {
        portENTER_CRITICAL(&mux_);
        snap_.lastNrc = tp_.lastNrc();
        snap_.seq++;
        portEXIT_CRITICAL(&mux_);
    }
    return r;
}

bool GmlanFlashEngine::gmlanRequest(const uint8_t* req, size_t len, const char* what,
                                    uint32_t p2StarMs, bool functional, uint32_t p2Ms) {
    const FlashReqResult r = doRequest(req, len, p2StarMs, functional, p2Ms);
    if (r == FLASH_REQ_OK) return true;
    if (r == FLASH_REQ_ABORTED) return fail("%s: aborted by user", what);
    if (r == FLASH_REQ_NRC) return fail("%s: NRC 0x%02X %s", what, tp_.lastNrc(), flasherNrcStr(tp_.lastNrc()));
    return fail("%s: %s", what, flasherReqResultStr(r));
}

// =============================================================================
// Steps
// =============================================================================
bool GmlanFlashEngine::stepPreload() {
    setState(FES_PRELOAD, "Verifying package");
    FlashPackageManager& pm = flasherPkgManager();
    const FlashManifest* lm = pm.loadedManifest();
    String err;
    if (!lm || strcmp(lm->id, m_.id) != 0) {
        if (!pm.loadPackage(pkgIdx_, err)) return fail("preload: %s", err.c_str());
        lm = pm.loadedManifest();
        if (!lm || strcmp(lm->id, m_.id) != 0) return fail("package list changed - rescan");
    }
    // Hard re-verification of the PSRAM images immediately before touching the bus.
    if (m_.hasLoader && !FlashPackageManager::verifyImage(m_.loader, "loader", pm.loaderBuf(), pm.loaderLen(), err)) {
        return fail("%s", err.c_str());
    }
    if (!FlashPackageManager::verifyImage(m_.app, "app", pm.appBuf(), pm.appLen(), err)) return fail("%s", err.c_str());
    log_.log("PRELOAD OK loader=%lu (crc 0x%08lX) app=%lu (crc 0x%08lX, internal=%s)",
             static_cast<unsigned long>(pm.loaderLen()), static_cast<unsigned long>(m_.loader.crc32),
             static_cast<unsigned long>(pm.appLen()), static_cast<unsigned long>(m_.app.crc32),
             m_.app.internalCrc[0] ? m_.app.internalCrc : "NONE");
    setStatus("Package verified (CRC32%s)", m_.app.internalCrc[0] ? " + internal" : "");
    log_.flush();   // safe point: bus not yet in use
    return true;
}

bool GmlanFlashEngine::stepOpenBus(bool testerPresentPhysical) {
    setState(FES_BUS_OPEN, "Pausing ICM67 bus traffic");
    const uint8_t busId = flasherBusIdFromName(m_.transport.bus);
    const uint32_t nominal = (busId == ICM_BUS_IBUS) ? kIBusNominalBps : kPBusNominalBps;
    if (!rateMatches(m_.transport.bitrate, nominal)) {
        return fail("transport.bitrate %lu != %s nominal %lu", static_cast<unsigned long>(m_.transport.bitrate),
                    m_.transport.bus, static_cast<unsigned long>(nominal));
    }
    FlashTransportConfig cfg;
    cfg.busId           = busId;
    cfg.txId            = static_cast<uint16_t>(m_.transport.txId);
    cfg.rxId            = static_cast<uint16_t>(m_.transport.rxId);
    cfg.funcId          = m_.transport.hasFuncId ? static_cast<uint16_t>(m_.transport.funcId) : 0x101U;
    cfg.hasFuncId       = true;
    cfg.nominalBitrate  = nominal;
    cfg.progBitrate     = m_.transport.progBitrate;
    cfg.testerPresentMs = m_.transport.testerPresentMs;
    cfg.functionalTp    = true;   // GMW3110 sec 8.15: AllNodes 0x101 [FE 01 3E]
    cfg.p2StarMs        = m_.protocol.eraseTimeoutMs ? m_.protocol.eraseTimeoutMs : 5000UL;
    cfg.manageSession   = true;
    tp_.setWaitHook(&GmlanFlashEngine::waitHook, this);
    String err;
    if (!tp_.begin(cfg, &flasherC6Port(), &log_, err)) return fail("bus: %s", err.c_str());
    busOpen_ = true;
    if (testerPresentPhysical && cfg.testerPresentMs > 0U) tp_.setTesterPresentEnabled(true);
    return true;
}

bool GmlanFlashEngine::stepIdent(bool required) {
    setState(FES_IDENT, "Identifying ECU ($1A)");
    bool alive = false;
    bool statusSet = false;
    for (uint8_t did : kIdentDids) {
        const uint8_t req[2] = {kSidReadDataById, did};
        const FlashReqResult r = doRequest(req, sizeof(req));
        if (r == FLASH_REQ_ABORTED) return fail("ident: aborted by user");
        if (r == FLASH_REQ_OK && respLen_ >= 2U) {
            alive = true;
            char txt[96];
            hexAscii(respBuf_ + 2, respLen_ - 2U > 40U ? 40U : respLen_ - 2U, txt, sizeof(txt));
            log_.log("IDENT $1A %02X: %s", did, txt);
            if (!statusSet) {
                char asc[40];
                size_t k = 0;
                for (size_t i = 2; i < respLen_ && k + 1U < sizeof(asc); i++) {
                    const uint8_t c = respBuf_[i];
                    asc[k++] = (c >= 0x20 && c < 0x7F) ? static_cast<char>(c) : '.';
                }
                asc[k] = '\0';
                setStatus("ECU 0x%03lX $1A %02X: %s", static_cast<unsigned long>(m_.transport.txId), did, asc);
                statusSet = true;
            }
        } else if (r == FLASH_REQ_NRC) {
            alive = true;
            log_.log("IDENT $1A %02X: NRC 0x%02X", did, tp_.lastNrc());
        } else {
            log_.log("IDENT $1A %02X: %s", did, flasherReqResultStr(r));
            if (r == FLASH_REQ_TIMEOUT && !alive) break;   // silent ECU: don't burn 3x P2
        }
    }
    if (!alive && required) {
        return fail("ECU 0x%03lX not responding to $1A on %s", static_cast<unsigned long>(m_.transport.txId), m_.transport.bus);
    }
    if (alive && !statusSet) setStatus("ECU 0x%03lX responding", static_cast<unsigned long>(m_.transport.txId));
    return true;
}

bool GmlanFlashEngine::queryProgrammedState(bool failOnNonZero) {
    const uint8_t req[1] = {kSidReportProgState};
    const FlashReqResult r = doRequest(req, sizeof(req));
    if (r == FLASH_REQ_ABORTED) return fail("$A2: aborted by user");
    if (r == FLASH_REQ_OK && respLen_ >= 2U && respBuf_[0] == 0xE2U) {
        const uint8_t st = respBuf_[1];
        log_.log("PROG STATE $A2 -> 0xE2 0x%02X (%s)", st, programmedStateStr(st));
        if (failOnNonZero && st != 0x00U) {
            return fail("$A2 ReportProgrammedState 0x%02X (%s)", st, programmedStateStr(st));
        }
        return true;
    }
    if (r == FLASH_REQ_NRC) {
        log_.log("PROG STATE $A2 -> NRC 0x%02X (%s)", tp_.lastNrc(), flasherNrcStr(tp_.lastNrc()));
    } else {
        log_.log("PROG STATE $A2 -> %s (len=%u)", flasherReqResultStr(r), static_cast<unsigned>(respLen_));
    }
    return !failOnNonZero;
}

bool GmlanFlashEngine::stepDisableComm() {
    if (!m_.transport.disablePeers) {
        tp_.setTesterPresentEnabled(m_.transport.testerPresentMs > 0U);
        return true;
    }
    setState(FES_DISABLE_COMM, "Disabling normal comm ($28)");
    tp_.setTesterPresentEnabled(true);
    const uint8_t r3e = kSidTesterPresent;
    if (!tp_.sendFunctional(&r3e, 1U)) return fail("$3E functional send failed");
    const uint8_t r28 = kSidDisableNormalComm;
    if (!tp_.sendFunctional(&r28, 1U)) return fail("$28 functional send failed");
    sleepWithKeepAlive(50);
    return true;
}

bool GmlanFlashEngine::stepSecurity(bool requireUnlock) {
    if (securityDone_ ||
        (!m_.security.hasSecAlgo && !m_.security.hasStaticKey && flasherSecurityAlgoIsNone(m_.security.algo)) ||
        strcasecmp(m_.security.order, "NONE") == 0) {
        return true;
    }
    setState(FES_SECURITY, "Security access ($27)");
    const uint8_t level = m_.security.level ? m_.security.level : 0x01U;
    if ((level & 0x01U) == 0U) {
        if (requireUnlock) return fail("security.level 0x%02X must be odd (requestSeed)", level);
        log_.log("SEC invalid odd level 0x%02X skipped in READ_BACKUP", level);
        return true;
    }

    const uint8_t seedReq[2] = {kSidSecurityAccess, level};
    const FlashReqResult seedRes = doRequest(seedReq, sizeof(seedReq));
    if (seedRes != FLASH_REQ_OK) {
        if (requireUnlock) {
            if (seedRes == FLASH_REQ_ABORTED) return fail("$27 requestSeed: aborted by user");
            if (seedRes == FLASH_REQ_NRC) {
                return fail("$27 requestSeed: NRC 0x%02X %s", tp_.lastNrc(), flasherNrcStr(tp_.lastNrc()));
            }
            return fail("$27 requestSeed: %s", flasherReqResultStr(seedRes));
        }
        if (seedRes == FLASH_REQ_NRC) {
            log_.log("SEC $27 0x%02X -> NRC 0x%02X %s", level, tp_.lastNrc(), flasherNrcStr(tp_.lastNrc()));
            setStatus("$27 0x%02X NRC 0x%02X %s", level, tp_.lastNrc(), flasherNrcStr(tp_.lastNrc()));
            return true;
        }
        if (seedRes == FLASH_REQ_ABORTED) return fail("$27 requestSeed: aborted by user");
        log_.log("SEC $27 0x%02X -> %s", level, flasherReqResultStr(seedRes));
        return true;
    }

    if (respLen_ < 3U || respBuf_[1] != level) {
        if (requireUnlock) return fail("$27: malformed seed response (%u bytes)", static_cast<unsigned>(respLen_));
        log_.log("SEC $27 malformed response (%u bytes)", static_cast<unsigned>(respLen_));
        return true;
    }

    uint8_t seedCopy[16];
    const size_t seedLen = respLen_ - 2U;
    const size_t sl = seedLen > sizeof(seedCopy) ? sizeof(seedCopy) : seedLen;
    memcpy(seedCopy, respBuf_ + 2U, sl);

    uint8_t key[FLASHER_SEC_MAX_KEY_BYTES];
    size_t  keyLen = sizeof(key);
    String  status;
    flasherSetSecurityContext(m_.module, static_cast<uint16_t>(m_.transport.rxId));
    const FlashSecurityEvalStatus eval = flasherEvaluateSecuritySeed(m_.security, level, seedCopy, sl,
                                                                     key, keyLen, &log_, status);
    flasherSetSecurityContext(nullptr, 0U);
    setStatus("%s", status.c_str());

    if (eval == FLASH_SEC_ALREADY_UNLOCKED) {
        securityDone_ = true;
        return true;
    }
    if (eval == FLASH_SEC_NEED_KEY || eval == FLASH_SEC_ERROR) {
        if (requireUnlock) return fail("%s", status.c_str());
        log_.log("SEC read-only: continuing to $23 (%s)", status.c_str());
        return true;
    }

    const uint8_t keySub = static_cast<uint8_t>(level + 1U);
    uint8_t keyReq[2 + FLASHER_SEC_MAX_KEY_BYTES];
    keyReq[0] = kSidSecurityAccess;
    keyReq[1] = keySub;
    memcpy(&keyReq[2], key, keyLen);
    // Strict NRC compliance: transport never auto-retries $27 <even> on $35/$36/$37.
    const FlashReqResult keyRes = doRequest(keyReq, 2U + keyLen);
    if (keyRes == FLASH_REQ_OK) {
        if (respLen_ < 2U || respBuf_[0] != 0x67U || respBuf_[1] != keySub) {
            log_.log("SEC $27 0x%02X unexpected reply (len=%u b0=0x%02X b1=0x%02X)",
                     static_cast<unsigned>(keySub), static_cast<unsigned>(respLen_),
                     respLen_ > 0U ? respBuf_[0] : 0U, respLen_ > 1U ? respBuf_[1] : 0U);
            if (requireUnlock) {
                return fail("$27 0x%02X: unexpected reply (expected 0x67 0x%02X)",
                            static_cast<unsigned>(keySub), static_cast<unsigned>(keySub));
            }
            return true;
        }
        log_.log("SEC level 0x%02X unlocked (0x67 0x%02X)", level, static_cast<unsigned>(keySub));
        Serial.printf("[FLASHER $27] Unlocked level 0x%02X (0x67 0x%02X)\n", level, static_cast<unsigned>(keySub));
        securityDone_ = true;
        return true;
    }
    if (keyRes == FLASH_REQ_NRC) {
        const uint8_t nrc = tp_.lastNrc();
        const uint8_t k0  = (keyLen >= 1U) ? key[0] : 0U;
        const uint8_t k1  = (keyLen >= 2U) ? key[1] : 0U;
        log_.log("SEC $27 0x%02X rejected (algo=%s sec_algo=0x%04X key=%02X %02X): NRC 0x%02X %s",
                 static_cast<unsigned>(keySub), m_.security.algo,
                 static_cast<unsigned>(m_.security.secAlgo), k0, k1, nrc, flasherNrcStr(nrc));
        Serial.printf("[FLASHER $27] Rejected $27 0x%02X (algo=%s 0x%04X key=%02X %02X): NRC 0x%02X (%s)\n",
                      static_cast<unsigned>(keySub), m_.security.algo,
                      static_cast<unsigned>(m_.security.secAlgo), k0, k1, nrc, flasherNrcStr(nrc));
        if (requireUnlock) {
            return fail("$27 sendKey: NRC 0x%02X %s", nrc, flasherNrcStr(nrc));
        }
        setStatus("$27 sendKey NRC 0x%02X %s", nrc, flasherNrcStr(nrc));
        return true;
    }
    if (keyRes == FLASH_REQ_ABORTED) return fail("$27 sendKey: aborted by user");
    if (requireUnlock) {
        return fail("$27 sendKey: %s", flasherReqResultStr(keyRes));
    }
    log_.log("SEC $27 0x%02X -> %s", static_cast<unsigned>(keySub), flasherReqResultStr(keyRes));
    return true;
}

bool GmlanFlashEngine::stepProgrammingMode() {
    setState(FES_PROG_MODE, "Programming mode ($A5)");
    const bool highSpeed = (m_.transport.progBitrate != m_.transport.bitrate);
    const uint8_t reqSub = highSpeed ? kA5RequestProgModeHS : kA5RequestProgMode;
    const uint8_t a5req[2] = {kSidProgrammingMode, reqSub};
    char what[24];
    snprintf(what, sizeof(what), "$A5 %02X", reqSub);
    if (!gmlanRequest(a5req, sizeof(a5req), what)) return false;
    if (respLen_ < 1U || respBuf_[0] != 0xE5U) {
        return fail("%s: unexpected positive SID 0x%02X", what, respLen_ ? respBuf_[0] : 0U);
    }
    progModeEntered_ = true;

    if (highSpeed) {
        setState(FES_BITRATE, "Switching bus bitrate");
        String err;
        if (!tp_.switchBitrate(m_.transport.progBitrate, err)) {
            return fail("bitrate %lu: %s", static_cast<unsigned long>(m_.transport.progBitrate), err.c_str());
        }
        sleepWithKeepAlive(kBitrateSettleMs);
        setState(FES_PROG_MODE, "Programming mode ($A5)");
    }

    const uint8_t enterSub = m_.protocol.enterProgSub ? m_.protocol.enterProgSub : kA5EnableProgMode;
    const uint8_t a5sub[2] = {kSidProgrammingMode, enterSub};
    // GMW3110 sec 8.17: $A5 $03 enableProgrammingMode is transmit-only (no reply expected).
    if (tp_.sendOnly(a5sub, sizeof(a5sub)) != FLASH_REQ_OK) {
        return fail("$A5 %02X send failed", enterSub);
    }
    vTaskDelay(pdMS_TO_TICKS(kA5EnterSettleMs));
    log_.log("PROG mode entered ($A5 %02X -> 0xE5, $A5 %02X tx-only)", reqSub, enterSub);

    if (strcasecmp(m_.security.order, "POST_A5") == 0) return stepSecurity(!m_.security.securityOptional);
    return true;
}

bool GmlanFlashEngine::stepDownload(const FlashFileSpec& spec, const uint8_t* buf, bool isLoader) {
    const char* label = isLoader ? "loader" : "app";
    if (!buf) return fail("%s: no PSRAM image", label);
    setState(isLoader ? FES_LOADER_DOWNLOAD : FES_APP_ERASE, isLoader ? "Loader: RequestDownload" : "Erasing ($34)");

    size_t n = buildRequestDownloadRequest(spec.addr, spec.size, reqBuf_, kWorkBufBytes);
    if (!isLoader) eraseStarted_ = true;
    char what[48];
    snprintf(what, sizeof(what), "$34 %s", label);
    const uint32_t t34 = millis();
    if (!gmlanRequest(reqBuf_, n, what, m_.protocol.eraseTimeoutMs)) return false;
    log_.log("%s $34 OK in %lu ms (%u pending)", label, static_cast<unsigned long>(millis() - t34), tp_.lastPendingCount());

    setState(isLoader ? FES_LOADER_DOWNLOAD : FES_APP_TRANSFER, isLoader ? "Loader: transfer" : "Programming application");
    const uint32_t chunk = m_.protocol.chunkSize ? m_.protocol.chunkSize : 256U;
    const uint32_t total = (m_.hasLoader ? m_.loader.size : 0U) + m_.app.size;
    uint32_t off = 0;
    uint32_t blk = 0;
    const uint32_t tx0 = millis();
    while (off < spec.size) {
        if (abortRequested()) return fail("%s: aborted by user at 0x%06lX", label, static_cast<unsigned long>(spec.addr + off));
        const uint32_t len = (spec.size - off) > chunk ? chunk : (spec.size - off);
        n = buildTransferDataRequest(spec.addr + off, buf + off, len, reqBuf_, kWorkBufBytes);
        if (n == 0U) return fail("%s: $36 framing error", label);
        FlashReqResult r = FLASH_REQ_TIMEOUT;
        for (uint8_t attempt = 0; attempt <= kTd36Retries; attempt++) {
            r = doRequest(reqBuf_, n, m_.protocol.eraseTimeoutMs);
            if (r == FLASH_REQ_OK || r == FLASH_REQ_NRC || r == FLASH_REQ_ABORTED) break;
            log_.log("%s $36 @0x%06lX attempt %u: %s", label, static_cast<unsigned long>(spec.addr + off), attempt + 1U,
                     flasherReqResultStr(r));
        }
        if (r != FLASH_REQ_OK) {
            if (r == FLASH_REQ_NRC) {
                return fail("%s $36 @0x%06lX: NRC 0x%02X %s", label, static_cast<unsigned long>(spec.addr + off),
                            tp_.lastNrc(), flasherNrcStr(tp_.lastNrc()));
            }
            return fail("%s $36 @0x%06lX: %s", label, static_cast<unsigned long>(spec.addr + off), flasherReqResultStr(r));
        }
        off += len;
        blk++;
        setProgress(progressBase_ + off, total);
        if ((blk & 31U) == 0U) {
            log_.log("%s %lu/%lu bytes (%lu blocks, %lu ms)", label, static_cast<unsigned long>(off),
                     static_cast<unsigned long>(spec.size), static_cast<unsigned long>(blk),
                     static_cast<unsigned long>(millis() - tx0));
        }
        waitHook(this);
    }
    progressBase_ += spec.size;
    log_.log("%s transfer done: %lu bytes, %lu blocks, %lu ms", label, static_cast<unsigned long>(spec.size),
             static_cast<unsigned long>(blk), static_cast<unsigned long>(millis() - tx0));

    if (isLoader && kExecuteLoaderAfterDownload) {
        setState(FES_LOADER_EXEC, "Starting loader ($36 80)");
        n = buildExecuteRequest(spec.addr, reqBuf_, kWorkBufBytes);
        const uint32_t execP2Star = m_.protocol.eraseTimeoutMs > kLoaderExecP2Ms
                                        ? m_.protocol.eraseTimeoutMs
                                        : kLoaderExecP2Ms;
        if (!gmlanRequest(reqBuf_, n, "$36 80 execute loader", execP2Star, false, kLoaderExecP2Ms)) return false;
        sleepWithKeepAlive(kLoaderStartDelayMs);
    }
    return true;
}

bool GmlanFlashEngine::stepFinalize() {
    setState(FES_FINALIZE, "Finalizing ($20/$A2)");
    tp_.setTesterPresentEnabled(false);

    const uint8_t r20[1] = {kSidReturnToNormal};
    const FlashReqResult r20Res = doRequest(r20, sizeof(r20));
    if (r20Res == FLASH_REQ_OK && respLen_ >= 1U && respBuf_[0] == 0x60U) {
        log_.log("$20 ReturnToNormalMode OK (0x60)");
    } else {
        log_.log("$20 ReturnToNormalMode: %s (nrc=0x%02X) - continuing",
                 flasherReqResultStr(r20Res), tp_.lastNrc());
    }
    sleepWithKeepAlive(kPostResetDelayMs);

    setState(FES_RESTORE, "Restoring bus");
    if (tp_.isBitrateSwitched()) {
        String err;
        if (!tp_.restoreNominalBitrate(err)) {
            setStatus("Programmed OK - WARNING bitrate restore failed (%s); C6 auto-restores", err.c_str());
            return true;
        }
    }

    const uint8_t rA2[1] = {kSidReportProgState};
    const FlashReqResult a2Res = doRequest(rA2, sizeof(rA2));
    if (a2Res == FLASH_REQ_OK && respLen_ >= 2U && respBuf_[0] == 0xE2U) {
        const uint8_t st = respBuf_[1];
        log_.log("$A2 ReportProgrammedState: 0xE2 0x%02X (%s)", st, programmedStateStr(st));
        if (st == 0x00U) {
            setStatus("Programmed OK ($A2=0x00 %s): %lu bytes in %lu s", programmedStateStr(st),
                      static_cast<unsigned long>(progressBase_),
                      static_cast<unsigned long>((millis() - snap_.startedMs) / 1000UL));
        } else {
            setStatus("Programmed WARN ($A2=0x%02X %s): %lu bytes", st, programmedStateStr(st),
                      static_cast<unsigned long>(progressBase_));
        }
    } else if (a2Res == FLASH_REQ_NRC) {
        log_.log("$A2 ReportProgrammedState: NRC 0x%02X %s", tp_.lastNrc(), flasherNrcStr(tp_.lastNrc()));
    } else {
        log_.log("$A2 ReportProgrammedState: %s", flasherReqResultStr(a2Res));
    }
    return true;
}

void GmlanFlashEngine::bestEffortRecover() {
    log_.log("RECOVER: returning bus to normal (ecuMayBeInBoot=%d)", eraseStarted_ ? 1 : 0);
    tp_.clearAbort();
    const uint8_t r20 = kSidReturnToNormal;
    tp_.sendOnly(&r20, 1U);
    tp_.setTesterPresentEnabled(false);
    if (tp_.isBitrateSwitched()) {
        String err;
        tp_.restoreNominalBitrate(err);
    }
}

void GmlanFlashEngine::closeBus() {
    if (!busOpen_) return;
    setState(FES_RESTORE, "Resuming ICM67 bus tasks");
    tp_.clearAbort();
    tp_.end();
    busOpen_ = false;
}

// =============================================================================
// Modes
// =============================================================================
bool GmlanFlashEngine::runReadBackup() {
    const uint32_t addr = m_.protocol.bootloaderDumpAddr;
    const uint32_t size = m_.protocol.bootloaderDumpSize;
    if (!stepOpenBus(true)) return false;
    if (!stepIdent(true)) return false;
    if (!queryProgrammedState(false)) return false;
    if (!stepSecurity(!m_.security.securityOptional)) return false;

    uint8_t* dump = static_cast<uint8_t*>(heap_caps_malloc(size, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    if (!dump) return fail("PSRAM alloc %lu for dump failed", static_cast<unsigned long>(size));

    setState(FES_READ_MEMORY, "Reading memory ($23)");
    setProgress(0, size);
    const uint32_t blkMax = kRm23MaxBlock;   // strict 64-byte (0x40) GMW3110 chunks
    uint32_t off = 0;
    bool ok = true;
    while (off < size) {
        if (abortRequested()) { ok = fail("read: aborted by user"); break; }
        const uint16_t len = static_cast<uint16_t>((size - off) > blkMax ? blkMax : (size - off));
        const size_t n = buildReadMemoryRequest(addr + off, len, reqBuf_, kWorkBufBytes);
        if (n == 0U) { ok = fail("$23 framing error"); break; }
        const FlashReqResult r = doRequest(reqBuf_, n);
        if (r != FLASH_REQ_OK) {
            ok = (r == FLASH_REQ_NRC)
                     ? fail("$23 @0x%06lX: NRC 0x%02X %s", static_cast<unsigned long>(addr + off), tp_.lastNrc(), flasherNrcStr(tp_.lastNrc()))
                     : fail("$23 @0x%06lX: %s", static_cast<unsigned long>(addr + off), flasherReqResultStr(r));
            break;
        }
        const uint8_t* data = nullptr;
        if (stripReadMemoryHeader(addr + off, respBuf_, respLen_, len, data) != len) {
            ok = fail("$23 @0x%06lX: unexpected reply (len=%u sid=0x%02X)",
                      static_cast<unsigned long>(addr + off),
                      static_cast<unsigned>(respLen_),
                      respLen_ ? respBuf_[0] : 0U);
            break;
        }
        memcpy(dump + off, data, len);
        off += len;
        setProgress(off, size);
        waitHook(this);
    }
    closeBus();   // resume ICM67 before SD writes
    log_.flush(); // always flush /FLASHER/_LOGS/ on completion or NRC
    if (!ok) {
        heap_caps_free(dump);
        return false;
    }

    setState(FES_SAVE_DUMP, "Saving backup to SD");
    const uint32_t crc = flasherCrc32(dump, size);
    char path[FLASHER_PATH_LEN];
    bool saved = false;
    if (flasherEnsureDirs()) {
        snprintf(path, sizeof(path), "%s/%s_backup.bin", FLASHER_DUMP_DIR, m_.id);
        {
            Spi2Guard guard(true);
            for (uint8_t i = 1; SD.exists(path) && i < 100U; i++) {   // never overwrite an older backup
                snprintf(path, sizeof(path), "%s/%s_backup_%02u.bin", FLASHER_DUMP_DIR, m_.id, static_cast<unsigned>(i));
            }
        }
        File f;
        {
            Spi2Guard guard(true);
            f = SD.open(path, FILE_WRITE);
        }
        if (f) {
            saved = true;
            for (uint32_t w = 0; w < size && saved;) {
                const uint32_t c = (size - w) > FLASHER_SD_READ_CHUNK ? FLASHER_SD_READ_CHUNK : (size - w);
                size_t wr;
                {
                    Spi2Guard guard(true);
                    wr = f.write(dump + w, c);
                }
                saved = (wr == c);
                w += c;
                waitHook(this);
            }
            Spi2Guard guard(true);
            f.close();
        }
    }
    heap_caps_free(dump);
    if (!saved) return fail("SD write failed (%s)", FLASHER_DUMP_DIR);
    portENTER_CRITICAL(&mux_);
    strncpy(snap_.outputPath, path, sizeof(snap_.outputPath) - 1U);
    portEXIT_CRITICAL(&mux_);
    log_.log("DUMP saved %s (%lu bytes @0x%06lX, crc32 0x%08lX)", path, static_cast<unsigned long>(size),
             static_cast<unsigned long>(addr), static_cast<unsigned long>(crc));
    setStatus("Backup saved: %lu bytes, CRC32 %08lX", static_cast<unsigned long>(size), static_cast<unsigned long>(crc));
    return true;
}

bool GmlanFlashEngine::runDryRun() {
    if (!stepPreload()) return false;
    if (!stepOpenBus(false)) return false;
    if (!stepIdent(true)) return false;
    String sec;
    bool secOk = flasherSecuritySpecReady(m_.security, sec);
    // Read-only $27 seed probe: requestSeed ONLY (a key is never sent here, so no attempt is consumed).
    // Any received seed is logged clearly, and a /user_config.json security_keys match marks READY.
    if (!flasherSecurityAlgoIsNone(m_.security.algo) && strcasecmp(m_.security.order, "NONE") != 0) {
        const uint8_t level = m_.security.level ? m_.security.level : 0x01U;
        if ((level & 0x01U) != 0U) {
            const uint8_t seedReq[2] = {kSidSecurityAccess, level};
            const FlashReqResult sr = doRequest(seedReq, sizeof(seedReq));
            if (sr == FLASH_REQ_ABORTED) return fail("$27 seed probe: aborted by user");
            if (sr == FLASH_REQ_OK && respLen_ >= 3U && respBuf_[1] == level) {
                uint8_t seedCopy[16];
                const size_t sl = (respLen_ - 2U) > sizeof(seedCopy) ? sizeof(seedCopy) : (respLen_ - 2U);
                memcpy(seedCopy, respBuf_ + 2U, sl);
                uint8_t key[FLASHER_SEC_MAX_KEY_BYTES];
                size_t  keyLen = sizeof(key);
                String  probe;
                flasherSetSecurityContext(m_.module, static_cast<uint16_t>(m_.transport.rxId));
                const FlashSecurityEvalStatus ev = flasherEvaluateSecuritySeed(m_.security, level, seedCopy, sl,
                                                                               key, keyLen, &log_, probe);
                flasherSetSecurityContext(nullptr, 0U);
                log_.log("DRYRUN $27 seed probe: %s (key NOT sent)", probe.c_str());
                if (ev == FLASH_SEC_KEY_READY || ev == FLASH_SEC_ALREADY_UNLOCKED) {
                    secOk = true;
                    sec   = probe;
                }
            } else if (sr == FLASH_REQ_NRC) {
                log_.log("DRYRUN $27 0x%02X seed probe -> NRC 0x%02X %s", level, tp_.lastNrc(), flasherNrcStr(tp_.lastNrc()));
            } else {
                log_.log("DRYRUN $27 0x%02X seed probe -> %s", level, flasherReqResultStr(sr));
            }
        }
    }
    log_.log("DRYRUN %s", sec.c_str());
    closeBus();
    if (!secOk) return fail("NOT READY - %s", sec.c_str());
    setStatus("READY: package OK, ECU 0x%03lX answers, %s", static_cast<unsigned long>(m_.transport.txId), sec.c_str());
    log_.log("DRYRUN READY (no $A5 / $34 sent)");
    return true;
}

bool GmlanFlashEngine::runProgram() {
    if (!stepPreload()) return false;
    FlashPackageManager& pm = flasherPkgManager();
    setProgress(0, (m_.hasLoader ? m_.loader.size : 0U) + m_.app.size);
    if (!stepOpenBus(false)) return false;
    if (!stepIdent(true)) return false;
    if (!stepDisableComm()) return false;
    if (strcasecmp(m_.security.order, "POST_A5") != 0 && !stepSecurity(!m_.security.securityOptional)) return false;   // PRE_A5 (default)
    if (!stepProgrammingMode()) return false;
    if (m_.hasLoader && !stepDownload(m_.loader, pm.loaderBuf(), true)) return false;
    if (!stepDownload(m_.app, pm.appBuf(), false)) return false;
    if (!stepFinalize()) return false;
    closeBus();
    char keep[sizeof(snap_.statusText)];
    portENTER_CRITICAL(&mux_);
    memcpy(keep, snap_.statusText, sizeof(keep));
    portEXIT_CRITICAL(&mux_);
    if (strncmp(keep, "Programmed OK", 13) != 0) {
        setStatus("Programmed OK: %lu bytes in %lu s", static_cast<unsigned long>(progressBase_),
                  static_cast<unsigned long>((millis() - snap_.startedMs) / 1000UL));
    }
    return true;
}
