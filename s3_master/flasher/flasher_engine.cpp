// =============================================================================
// flasher_engine.cpp - GMLAN service programming state machine
// =============================================================================
#include "flasher_engine.h"

#include <FS.h>
#include <SD.h>
#include <esp_attr.h>
#include <esp_heap_caps.h>
#include <esp_task_wdt.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#include <strings.h>

#include "flasher_pkg.h"
#include "flasher_security.h"
#include "../err_notify.h"     // icm2_notify_error (ERR toast on unreachable bus/ECU)
#include "../icm2_coexist.h"   // icm2CheckFlasherLaunchAllowed (vehicleSpeed == 0 parked interlock)
#include "../shared_state.h"   // Spi2Guard, readSnapshot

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
constexpr uint8_t  kTd36Retries           = 1;     // RETRY_FB: re-send block once after 250 ms on TIMEOUT/TX_FAIL (never on NRC)
constexpr uint32_t kTd36RetryBackoffMs    = 250UL;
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
constexpr uint32_t kA5EnterSettleMs       = 300;   // 300 ms boot-handoff settle after $A5 03 CAN_TX_ACK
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

void hexBytesSpaced(const uint8_t* d, size_t n, char* out, size_t cap) {
    size_t w = 0;
    if (!out || cap == 0U) return;
    out[0] = '\0';
    for (size_t i = 0; i < n && w + 4U < cap; i++) {
        w += static_cast<size_t>(snprintf(out + w, cap - w, i ? " %02X" : "%02X", d[i]));
    }
}

uint32_t parseNumericPartStem(const char* pn) {
    if (!pn || !*pn) return 0UL;
    uint64_t best = 0ULL;
    uint8_t  bestDigits = 0U;
    const char* p = pn;
    while (*p) {
        if (*p >= '0' && *p <= '9') {
            uint64_t val = 0ULL;
            uint8_t  digits = 0U;
            while (*p >= '0' && *p <= '9') {
                val = val * 10ULL + static_cast<uint64_t>(*p - '0');
                if (val > 0xFFFFFFFFULL) { digits = 0U; break; }
                digits++;
                p++;
            }
            if (digits >= 6U && digits > bestDigits) {
                best = val;
                bestDigits = digits;
            }
        } else {
            p++;
        }
    }
    return bestDigits >= 6U ? static_cast<uint32_t>(best) : 0UL;
}

void sanitizeFileToken(const char* src, char* dst, size_t cap) {
    if (!dst || cap == 0U) return;
    size_t w = 0U;
    if (src) {
        for (size_t i = 0U; src[i] != '\0' && w + 1U < cap; i++) {
            const char c = src[i];
            if ((c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') || (c >= '0' && c <= '9') || c == '-' || c == '_') {
                dst[w++] = c;
            }
        }
    }
    if (w == 0U && cap >= 4U) {
        memcpy(dst, "ECU", 4U);
        return;
    }
    dst[w] = '\0';
}

bool checkVehicleParkedInterlock(String& errOut) {
    VehicleStateSnapshot st{};
    readSnapshot(st);
    const char* reason = nullptr;
    if (!icm2CheckFlasherLaunchAllowed(st, millis(), reason)) {
        errOut = reason ? reason : "FLASHER BLOCKED: PARK VEHICLE (SPEED == 0)";
        return false;
    }
    return true;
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
        case FLASH_MODE_PATCH:       return "PATCH";
        case FLASH_MODE_PROGRAM:     return "PROGRAM";
        case FLASH_MODE_DOWNLOAD:    return "DOWNLOAD";
        case FLASH_MODE_IDENT:       return "IDENT";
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
        case FES_VERIFY_TARGET:   return "VERIFY_TARGET";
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

static FlashManifest& engineManifestStorage() {
    static FlashManifest* s_ptr = nullptr;
    if (!s_ptr) {
        s_ptr = static_cast<FlashManifest*>(
            heap_caps_calloc(1U, sizeof(FlashManifest), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
        if (!s_ptr) {
            s_ptr = static_cast<FlashManifest*>(heap_caps_calloc(1U, sizeof(FlashManifest), MALLOC_CAP_8BIT));
        }
    }
    return *s_ptr;
}

GmlanFlashEngine::GmlanFlashEngine() : m_(engineManifestStorage()) {}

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

bool GmlanFlashEngine::isTcmSh7055Profile() const {
    return strcasecmp(m_.protocol.type, "TCM_SH7055_RESIDENT") == 0;
}

bool GmlanFlashEngine::isHcs12GbfStreamProfile() const {
    return strcasecmp(m_.protocol.type, "HCS12_GBF_STREAM") == 0;
}

bool GmlanFlashEngine::usesFunctionalA5() const {
    return m_.protocol.functionalA5 || isTcmSh7055Profile() || isHcs12GbfStreamProfile();
}

size_t GmlanFlashEngine::buildRd34ForProfile(uint32_t addr, uint32_t size, uint8_t* out, size_t cap) const {
    if (isTcmSh7055Profile()) {
        // GM SPS interpreter_type=3 op=0x34 ac=00000023 (and TCM 0x04DF00 exact len=5):
        // [0x34][0x00][sz2][sz1][sz0] (3-byte big-endian size).
        if (!out || cap < 5U) return 0U;
        out[0] = kSidRequestDownload;
        out[1] = kRd34DataFormat;
        putBe(&out[2], size, 3U);
        return 5U;
    }
    if (isHcs12GbfStreamProfile()) {
        // GM SPS interpreter_type=3 op=0xF2(0) + op=0x34 ac=00000024:
        // [0x34][0x00][00][00][00][00] (region table follows in Packet #1 GBF header).
        if (!out || cap < 6U) return 0U;
        out[0] = kSidRequestDownload;
        out[1] = kRd34DataFormat;
        putBe(&out[2], 0UL, 4U);
        return 6U;
    }
    return buildRequestDownloadRequest(addr, size, out, cap);
}

size_t GmlanFlashEngine::buildTd36ForProfile(uint8_t sub, uint32_t addr, const uint8_t* data, size_t len,
                                             uint8_t* out, size_t cap) const {
    const uint8_t addrB = isTcmSh7055Profile() ? 3U : kTd36AddrBytes;
    const size_t  hdr   = 2U + addrB;
    if (!out || (len && !data) || cap < hdr + len || hdr + len > FLASHER_ISOTP_MAX_PAYLOAD) return 0U;
    out[0] = kSidTransferData;
    out[1] = sub;
    putBe(&out[2], addr, addrB);
    if (len) memcpy(&out[hdr], data, len);
    return hdr + len;
}

void GmlanFlashEngine::writePostProgDidsBestEffort() {
    // GM SPS 00_MOD* post-transfer audit DIDs ($3B 98 = 10B tester serial, $3B 99 = 4B BCD YYYY MM DD) + optional $AE reset.
    static const uint8_t kDid98[12] = {0x3BU, 0x98U, 'I', 'C', 'M', '2', 'F', 'L', 'A', 'S', 'H', ' '};
    uint8_t did99[6] = {0x3BU, 0x99U, 0x20U, 0x26U, 0x12U, 0x21U};

    VehicleStateSnapshot st{};
    readSnapshot(st);
    auto toBcd8 = [](uint8_t v) -> uint8_t {
        return static_cast<uint8_t>(((v / 10U) << 4) | (v % 10U));
    };
    if (st.rtcStat == 2U && st.rtcYear >= 2025U && st.rtcYear <= 2099U &&
        st.rtcMonth >= 1U && st.rtcMonth <= 12U && st.rtcDay >= 1U && st.rtcDay <= 31U) {
        did99[2] = toBcd8(static_cast<uint8_t>(st.rtcYear / 100U));
        did99[3] = toBcd8(static_cast<uint8_t>(st.rtcYear % 100U));
        did99[4] = toBcd8(st.rtcMonth);
        did99[5] = toBcd8(st.rtcDay);
    }

    const bool isIbus   = (flasherBusIdFromName(m_.transport.bus) == ICM_BUS_IBUS);
    const uint32_t gapMs = isIbus ? 150UL : 80UL;
    const bool isEcm    = (strcasecmp(m_.module, "ECM") == 0) || (m_.transport.txId == 0x7E0U);
    const bool isTcm    = isTcmSh7055Profile() || (strcasecmp(m_.module, "TCM") == 0) ||
                          (m_.transport.txId == 0x7E1U) || (m_.transport.txId == 0x7E2U);
    const bool isUecRec = (strcasecmp(m_.module, "UEC") == 0) || (strcasecmp(m_.module, "REC") == 0) ||
                          (m_.transport.txId == 0x24FU) || (m_.transport.txId == 0x249U);

    sleepWithKeepAlive(gapMs);
    if (isEcm || isTcm) {
        // 01_ECM (00_MOD1619) & 02_TCM (00_MOD1219): write $3B 98 then $3B 99
        const FlashReqResult r98 = doRequest(kDid98, sizeof(kDid98));
        log_.log("POST DID $3B 98: %s (nrc=0x%02X)", flasherReqResultStr(r98), r98 == FLASH_REQ_NRC ? tp_.lastNrc() : 0U);
        sleepWithKeepAlive(gapMs);
        const FlashReqResult r99 = doRequest(did99, sizeof(did99));
        log_.log("POST DID $3B 99 (%02X%02X-%02X-%02X): %s (nrc=0x%02X)",
                 did99[2], did99[3], did99[4], did99[5],
                 flasherReqResultStr(r99), r99 == FLASH_REQ_NRC ? tp_.lastNrc() : 0U);
    } else {
        // Body / CIM / I-Bus modules (00_MOD1294 / 00_MOD4019): write $3B 99 then $3B 98
        const FlashReqResult r99 = doRequest(did99, sizeof(did99));
        log_.log("POST DID $3B 99 (%02X%02X-%02X-%02X): %s (nrc=0x%02X)",
                 did99[2], did99[3], did99[4], did99[5],
                 flasherReqResultStr(r99), r99 == FLASH_REQ_NRC ? tp_.lastNrc() : 0U);
        sleepWithKeepAlive(gapMs);
        const FlashReqResult r98 = doRequest(kDid98, sizeof(kDid98));
        log_.log("POST DID $3B 98: %s (nrc=0x%02X)", flasherReqResultStr(r98), r98 == FLASH_REQ_NRC ? tp_.lastNrc() : 0U);
    }

    // 00_MOD* post-flash $AE reset before $20 restore:
    //   01_ECM 00_MOD1619 Step 0x14 -> [0xAE, 0x16]
    //   04_UEC 00_MOD4755 Step 0x1B & 05_REC 00_MOD4457 Step 0x1D -> [0xAE, 0xF0]
    if (isEcm || isUecRec) {
        const uint8_t aeSub = isEcm ? 0x16U : 0xF0U;
        sleepWithKeepAlive(gapMs);
        const uint8_t aeReq[2] = {0xAEU, aeSub};
        const FlashReqResult rAe = doRequest(aeReq, sizeof(aeReq), 500UL, false, 500UL);
        log_.log("POST RESET $AE %02X: %s (nrc=0x%02X)",
                 static_cast<unsigned>(aeSub), flasherReqResultStr(rAe),
                 rAe == FLASH_REQ_NRC ? tp_.lastNrc() : 0U);
        sleepWithKeepAlive(150U);
    }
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

bool GmlanFlashEngine::getCachedIdent(uint8_t busId, uint16_t txId, FlashLiveIdent& out) const {
    memset(&out, 0, sizeof(out));
    bool found = false;
    portENTER_CRITICAL(&mux_);
    for (const auto& s : identCache_) {
        if (s.used && s.busId == busId && s.txId == txId) {
            out   = s.ident;
            found = true;
            break;
        }
    }
    portEXIT_CRITICAL(&mux_);
    return found;
}

void GmlanFlashEngine::clearIdentCache() {
    portENTER_CRITICAL(&mux_);
    memset(identCache_, 0, sizeof(identCache_));
    portEXIT_CRITICAL(&mux_);
}

void GmlanFlashEngine::invalidateIdent(uint8_t busId, uint16_t txId) {
    portENTER_CRITICAL(&mux_);
    for (auto& s : identCache_) {
        if (s.used && s.busId == busId && s.txId == txId) {
            s.used = false;
        }
    }
    portEXIT_CRITICAL(&mux_);
}

void GmlanFlashEngine::recordCachedIdent(uint8_t busId, uint16_t txId, bool responded) {
    if (busId == 0U || txId == 0U) return;
    const uint32_t now = millis();
    portENTER_CRITICAL(&mux_);
    IdentCacheSlot* slot = nullptr;
    IdentCacheSlot* oldest = &identCache_[0];
    for (auto& s : identCache_) {
        if (s.used && s.busId == busId && s.txId == txId) {
            slot = &s;
            break;
        }
        if (!s.used && (!slot)) {
            slot = &s;
        }
        if (s.used && oldest->used &&
            static_cast<int32_t>(s.ident.updatedMs - oldest->ident.updatedMs) < 0) {
            oldest = &s;
        }
    }
    if (!slot) slot = oldest;
    slot->used                = true;
    slot->busId               = busId;
    slot->txId                = txId;
    slot->ident.probed        = true;
    slot->ident.responded     = responded;
    slot->ident.hasEndModelPn = hasLiveEndModelPn_;
    slot->ident.hasCalPn      = hasLiveCalPn_;
    slot->ident.endModelPn    = liveEndModelPn_;
    slot->ident.calPn         = liveCalPn_;
    memcpy(slot->ident.vin, liveVin_, sizeof(slot->ident.vin));
    slot->ident.updatedMs     = (now == 0UL) ? 1UL : now;
    portEXIT_CRITICAL(&mux_);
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
bool GmlanFlashEngine::start(FlashMode mode, size_t pkgIdx, String& err, int8_t enforcePartOverride) {
    if (running_) { err = "flasher busy"; return false; }
    if (flasherBusSessionActive()) { err = "bus held by another flasher session"; return false; }
    FlashPackageManager& pm = flasherPkgManager();
    const FlashManifest* m = pm.get(pkgIdx);
    if (!m) { err = "invalid package index (scan first)"; return false; }
    if (mode == FLASH_MODE_READ_BACKUP && !m->protocol.hasBootloaderDump && strcasecmp(m->module, "CIM") != 0) {
        err = "manifest has no protocol.bootloader_dump_addr/size";
        return false;
    }
    if ((mode == FLASH_MODE_PROGRAM || mode == FLASH_MODE_PATCH) &&
        (m->previewOnly || !m->programSupported)) {
        err = "PREVIEW ONLY: programming locked";
        return false;
    }
    if (mode == FLASH_MODE_PROGRAM && m->segCount == 0U && !m->app.present) {
        err = "manifest has no flashable segments/app";
        return false;
    }
    if (mode == FLASH_MODE_PATCH && m->patchSigCount == 0U) {
        err = "manifest defines no patch_signatures for PATCH mode";
        return false;
    }
    if (!checkVehicleParkedInterlock(err)) {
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
    if (enforcePartOverride == 0) {
        m_.enforcePartMatch = false;
        m_.enforceHwMatch   = false;
    } else if (enforcePartOverride > 0 && m_.compatHwCount > 0U) {
        m_.enforceHwMatch = true;
    }
    mode_            = mode;
    pkgIdx_          = pkgIdx;
    abort_           = false;
    busOpen_           = false;
    commDisabled_      = false;
    progModeEntered_   = false;
    ecuMayBeInBoot_    = false;
    needNormalRestore_ = false;
    eraseStarted_      = false;
    securityDone_      = false;
    progressBase_      = 0;
    lastResult_        = FLASH_REQ_OK;
    hasLiveEndModelPn_ = false;
    hasLiveCalPn_      = false;
    liveEndModelPn_    = 0;
    liveCalPn_         = 0;
    liveVin_[0]        = '\0';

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
    const bool useSessionLog = (mode_ != FLASH_MODE_IDENT);
    if (useSessionLog) {
        log_.open(m_.id);
        log_.log("JOB %s package='%s' (%s) module=%s pn=%s ver=%s dir=%s", flasherModeStr(mode_), m_.id, m_.title,
                 m_.module, m_.partNumber, m_.version, m_.dirPath);
    }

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
            case FLASH_MODE_DOWNLOAD:    ok = runDownload();   break;
            case FLASH_MODE_IDENT:       ok = runIdent();      break;
            case FLASH_MODE_DRY_RUN:     ok = runDryRun();     break;
            case FLASH_MODE_PATCH:       ok = runPatch();      break;
            case FLASH_MODE_PROGRAM:     ok = runProgram();    break;
        }
    }
    if (busOpen_ && (needNormalRestore_ || (!ok && (commDisabled_ || progModeEntered_ || ecuMayBeInBoot_)))) {
        bestEffortRecover();
    }
    closeBus();

    // PSRAM images are released after every job; the UI re-preloads for the next one.
    if (mode_ != FLASH_MODE_READ_BACKUP && mode_ != FLASH_MODE_DOWNLOAD && mode_ != FLASH_MODE_IDENT) {
        flasherPkgManager().releaseBuffers();
    }
    heap_caps_free(reqBuf_);
    heap_caps_free(respBuf_);
    reqBuf_ = respBuf_ = nullptr;

    const bool aborted = !ok && abort_;
    setState(ok ? FES_DONE : (aborted ? FES_ABORTED : FES_FAILED), ok ? "Complete" : (aborted ? "Aborted" : "Failed"));
    if (!ok && !aborted && mode_ != FLASH_MODE_IDENT) {
        if (strncmp(snap_.statusText, "bus:", 4) == 0) {
            icm2_notify_error(ERR_SRC_C6_LINK, flasherBusIdFromName(m_.transport.bus), "CAN BRIDGE OFFLINE", true);
        } else if (lastResult_ == FLASH_REQ_TIMEOUT || lastResult_ == FLASH_REQ_TX_FAIL ||
                   strstr(snap_.statusText, "not responding") != nullptr) {
            char msg[40];
            snprintf(msg, sizeof(msg), "NO RESP 0x%03lX (%.16s)",
                     static_cast<unsigned long>(m_.transport.txId),
                     m_.transport.bus[0] ? m_.transport.bus : "CAN");
            icm2_notify_error(ERR_SRC_CAN_BUS, static_cast<uint16_t>(m_.transport.txId), msg, true);
        }
    }
    bool logged = false;
    if (useSessionLog) {
        log_.log("RESULT %s after %lu ms", ok ? "SUCCESS" : (aborted ? "ABORTED" : "FAILED"),
                 static_cast<unsigned long>(millis() - snap_.startedMs));
        logged = log_.close();
    }

    portENTER_CRITICAL(&mux_);
    snap_.success        = ok;
    snap_.finished       = true;
    snap_.running        = false;
    snap_.ecuMayBeInBoot = !ok && ecuMayBeInBoot_;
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
bool GmlanFlashEngine::stepPreload(bool loaderOnly) {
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
    if (!loaderOnly) {
        if (m_.segCount > 0U) {
            uint32_t segTotal = 0UL;
            for (uint8_t i = 0U; i < m_.segCount; i++) {
                FlashFileSpec segSpec{};
                if (!flasherSegmentFileSpec(m_, i, segSpec)) {
                    return fail("segment %u: invalid spec", static_cast<unsigned>(i));
                }
                char lbl[20];
                snprintf(lbl, sizeof(lbl), "segment %u", static_cast<unsigned>(i));
                if (!FlashPackageManager::verifyImage(segSpec, lbl, pm.segBuf(i), pm.segLen(i), err)) {
                    return fail("%s", err.c_str());
                }
                segTotal += segSpec.size;
            }
            log_.log("PRELOAD OK loader=%lu (crc 0x%08lX) segments=%u (%lu bytes)",
                     static_cast<unsigned long>(pm.loaderLen()), static_cast<unsigned long>(m_.loader.crc32),
                     static_cast<unsigned>(m_.segCount), static_cast<unsigned long>(segTotal));
            setStatus("Package verified (%u segments, %lu B)",
                      static_cast<unsigned>(m_.segCount), static_cast<unsigned long>(segTotal));
        } else {
            if (!FlashPackageManager::verifyImage(m_.app, "app", pm.appBuf(), pm.appLen(), err)) {
                return fail("%s", err.c_str());
            }
            log_.log("PRELOAD OK loader=%lu (crc 0x%08lX) app=%lu (crc 0x%08lX, internal=%s)",
                     static_cast<unsigned long>(pm.loaderLen()), static_cast<unsigned long>(m_.loader.crc32),
                     static_cast<unsigned long>(pm.appLen()), static_cast<unsigned long>(m_.app.crc32),
                     m_.app.internalCrc[0] ? m_.app.internalCrc : "NONE");
            setStatus("Package verified (CRC32%s)", m_.app.internalCrc[0] ? " + internal" : "");
        }
    }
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
    if (busId == ICM_BUS_IBUS) {
        log_.log("BUS_OPEN I-BUS -> SW-CAN HVWU + 0x101 [FE 01 3E] + 150 ms settle");
        tp_.sendIbusHvWakeup();
        const uint8_t r3e = kSidTesterPresent;
        if (tp_.sendFunctional(&r3e, 1U)) {
            tp_.flushTx(FLASHER_TX_ACK_TIMEOUT_MS);
        }
        tp_.drainRx(150U);
        tp_.clearAckFails();
    }
    if (testerPresentPhysical && cfg.testerPresentMs > 0U) tp_.setTesterPresentEnabled(true);
    return true;
}

bool GmlanFlashEngine::stepIdent(bool required) {
    setState(FES_IDENT, "Identifying ECU ($1A)");
    hasLiveEndModelPn_ = false;
    hasLiveCalPn_      = false;
    liveEndModelPn_    = 0;
    liveCalPn_         = 0;
    liveVin_[0]        = '\0';
    bool alive = false;
    bool statusSet = false;
    const uint8_t busId = flasherBusIdFromName(m_.transport.bus);
    for (uint8_t did : kIdentDids) {
        const uint8_t req[2] = {kSidReadDataById, did};
        FlashReqResult r = doRequest(req, sizeof(req));
        if (r == FLASH_REQ_TX_FAIL && !alive && did == kIdentDids[0] &&
            busId == ICM_BUS_PBUS && tp_.ackFails() > 0U) {
            log_.log("IDENT P-BUS $1A %02X TX_FAIL (ackFails=%lu) - retrying after 100 ms",
                     did, static_cast<unsigned long>(tp_.ackFails()));
            tp_.clearAckFails();
            sleepWithKeepAlive(100U);
            if (abortRequested()) return fail("ident: aborted by user");
            r = doRequest(req, sizeof(req));
        }
        if (r == FLASH_REQ_ABORTED) return fail("ident: aborted by user");
        if (r == FLASH_REQ_OK && respLen_ >= 2U) {
            alive = true;
            const size_t payLen = respLen_ - 2U;
            const uint8_t* pay  = respBuf_ + 2U;
            char txt[96];
            hexAscii(pay, payLen > 40U ? 40U : payLen, txt, sizeof(txt));
            log_.log("IDENT $1A %02X: %s", did, txt);

            if (did == 0xCBU && payLen == 4U) {
                const uint32_t pn = getBe(pay, 4U);
                if (pn != 0UL && pn != 0xFFFFFFFFUL) {
                    liveEndModelPn_    = pn;
                    hasLiveEndModelPn_ = true;
                    log_.log("IDENT End-Model PN ($1A CB): %lu (0x%08lX)",
                             static_cast<unsigned long>(pn), static_cast<unsigned long>(pn));
                }
            } else if (did == 0xC1U && payLen == 4U) {
                const uint32_t pn = getBe(pay, 4U);
                if (pn != 0UL && pn != 0xFFFFFFFFUL) {
                    liveCalPn_    = pn;
                    hasLiveCalPn_ = true;
                    log_.log("IDENT Calibration PN ($1A C1): %lu (0x%08lX)",
                             static_cast<unsigned long>(pn), static_cast<unsigned long>(pn));
                }
            } else if (did == 0x90U && payLen >= 17U) {
                memcpy(liveVin_, pay, 17U);
                liveVin_[17] = '\0';
            }

            if (!statusSet && (hasLiveEndModelPn_ || hasLiveCalPn_)) {
                setStatus("ECU 0x%03lX PN %lu",
                          static_cast<unsigned long>(m_.transport.txId),
                          static_cast<unsigned long>(hasLiveCalPn_ ? liveCalPn_ : liveEndModelPn_));
                statusSet = true;
            } else if (!statusSet && did == 0x90U && liveVin_[0] != '\0') {
                setStatus("ECU 0x%03lX VIN %s", static_cast<unsigned long>(m_.transport.txId), liveVin_);
                statusSet = true;
            }
        } else if (r == FLASH_REQ_NRC) {
            alive = true;
            log_.log("IDENT $1A %02X: NRC 0x%02X", did, tp_.lastNrc());
        } else {
            log_.log("IDENT $1A %02X: %s", did, flasherReqResultStr(r));
            if ((r == FLASH_REQ_TIMEOUT || r == FLASH_REQ_TX_FAIL) && !alive) break;   // silent / un-ACKed ECU: don't burn 3x P2
        }
    }
    recordCachedIdent(busId,
                      static_cast<uint16_t>(m_.transport.txId),
                      alive);
    if (!alive && busId == ICM_BUS_PBUS && tp_.ackFails() > 0U) {
        log_.log("IDENT P-BUS: NO CAN ACK (CHECK KEY ON / BUS AWAKE) (tx=0x%03lX ackFails=%lu)",
                 static_cast<unsigned long>(m_.transport.txId),
                 static_cast<unsigned long>(tp_.ackFails()));
        if (required) {
            return fail("NO CAN ACK (CHECK KEY ON / BUS AWAKE)");
        }
        setStatus("NO CAN ACK (CHECK KEY ON / BUS AWAKE)");
        return true;
    }
    if (!alive && required) {
        return fail("ECU 0x%03lX not responding to $1A on %s", static_cast<unsigned long>(m_.transport.txId), m_.transport.bus);
    }
    if (hasLiveEndModelPn_ && hasLiveCalPn_) {
        setStatus("ECU PN %lu / Cal %lu",
                  static_cast<unsigned long>(liveEndModelPn_), static_cast<unsigned long>(liveCalPn_));
    } else if (alive && !statusSet) {
        setStatus("ECU 0x%03lX responding", static_cast<unsigned long>(m_.transport.txId));
    }

    // Automatically select/override the right $27 algorithm from live $1A hardware/calibration IDs
    // (e.g. NG 9-3 CIM 12761345 / 12800471 -> 0x0365 instead of 0x0361).
    flasherApplyLiveEcuSecurityOverride(m_.security,
                                        m_.module,
                                        static_cast<uint16_t>(m_.transport.txId),
                                        static_cast<uint16_t>(m_.transport.rxId),
                                        hasLiveEndModelPn_ ? liveEndModelPn_ : 0UL,
                                        hasLiveCalPn_ ? liveCalPn_ : 0UL,
                                        &log_);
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
    tp_.setTesterPresentEnabled(false);
    const uint8_t r3e = kSidTesterPresent;
    if (!tp_.sendFunctional(&r3e, 1U) || !tp_.flushTx(FLASHER_TX_ACK_TIMEOUT_MS)) {
        return fail("$3E functional send failed");
    }
    commDisabled_      = true;
    needNormalRestore_ = true;
    const uint8_t r28 = kSidDisableNormalComm;
    if (!tp_.sendFunctional(&r28, 1U) || !tp_.flushTx(FLASHER_TX_ACK_TIMEOUT_MS)) {
        return fail("$28 functional send failed");
    }
    const uint32_t settleMs = (flasherBusIdFromName(m_.transport.bus) == ICM_BUS_IBUS) ? 120U : 50U;
    tp_.drainRx(settleMs);   // 120 ms I-Bus / 50 ms P-Bus settle + silently drain sibling [01 68] replies
    if (m_.transport.testerPresentMs > 0U) tp_.setTesterPresentEnabled(true);
    return true;
}

bool GmlanFlashEngine::stepSecurity(bool requireUnlock) {
    (void)requireUnlock;   // Hardware safety rule: NEVER fall through to $23/$34/$3D/$3B on $27 failure!
    if (securityDone_ ||
        (!m_.security.hasSecAlgo && !m_.security.hasStaticKey && flasherSecurityAlgoIsNone(m_.security.algo)) ||
        strcasecmp(m_.security.order, "NONE") == 0) {
        return true;
    }
    setState(FES_SECURITY, "Security access ($27)");
    const uint8_t level = m_.security.level ? m_.security.level : 0x01U;
    if ((level & 0x01U) == 0U) {
        return fail("security.level 0x%02X must be odd (requestSeed)", level);
    }

    const uint8_t seedReq[2] = {kSidSecurityAccess, level};
    bool retried37KeyOn = false;
    for (uint8_t algoPass = 0U; algoPass < 2U;) {
        FlashReqResult seedRes = FLASH_REQ_TIMEOUT;
        const bool bootMode = isTcmSh7055Profile() || isHcs12GbfStreamProfile() || progModeEntered_ || (algoPass > 0U);
        const uint8_t max37Retries = bootMode ? 5U : 0U;
        const uint8_t maxToRetries = progModeEntered_ ? 2U : 0U;
        uint8_t cnt37 = 0U, cntTo = 0U;
        for (;;) {
            seedRes = doRequest(seedReq, sizeof(seedReq));
            if (seedRes == FLASH_REQ_NRC && tp_.lastNrc() == 0x37U && cnt37 < max37Retries) {
                cnt37++;
                log_.log("SEC $27 0x%02X NRC 0x37 timeDelayNotExpired (SPS retry %u/%u after 2000 ms)",
                         level, static_cast<unsigned>(cnt37), static_cast<unsigned>(max37Retries));
                setStatus("Security delay (0x37) - waiting (%u/%u)...",
                          static_cast<unsigned>(cnt37), static_cast<unsigned>(max37Retries));
                sleepWithKeepAlive(2000U);
                if (abortRequested()) return fail("$27 requestSeed: aborted by user");
                continue;
            }
            if (seedRes == FLASH_REQ_NRC && tp_.lastNrc() == 0x37U && !retried37KeyOn) {
                retried37KeyOn = true;
                log_.log("SEC $27 NRC 0x37 -> waiting 10.5 s key-ON and retrying once");
                setStatus("Security delay (0x37) - waiting 10.5s key-ON...");
                sleepWithKeepAlive(10500U);
                if (abortRequested()) return fail("$27 requestSeed: aborted by user");
                cnt37 = 0U;
                continue;
            }
            if (seedRes == FLASH_REQ_TIMEOUT && cntTo < maxToRetries) {
                cntTo++;
                log_.log("SEC $27 0x%02X boot wakeup timeout (retry %u/%u after 1000 ms)",
                         level, static_cast<unsigned>(cntTo), static_cast<unsigned>(maxToRetries));
                sleepWithKeepAlive(1000U);
                if (abortRequested()) return fail("$27 requestSeed: aborted by user");
                continue;
            }
            break;
        }
        if (seedRes != FLASH_REQ_OK) {
            if (seedRes == FLASH_REQ_ABORTED) return fail("$27 requestSeed: aborted by user");
            if (seedRes == FLASH_REQ_NRC) {
                const uint8_t nrc = tp_.lastNrc();
                if (nrc == 0x37U) {
                    log_.log("SEC $27 0x%02X LOCKOUT: NRC 0x37 requiredTimeDelayNotExpired (wait >=10s key-ON)", level);
                    icm2_notify_error(ERR_SRC_CAN_BUS, static_cast<uint16_t>(m_.transport.rxId),
                                      "SEC DELAY 0x37: WAIT 10S KEY-ON", true);
                    return fail("SECURITY DELAY (NRC 0x37): Keep ignition ON 10s+ before retry");
                }
                if (nrc == 0x36U) {
                    icm2_notify_error(ERR_SRC_CAN_BUS, static_cast<uint16_t>(m_.transport.rxId),
                                      "SEC LOCKED 0x36: WAIT 10S KEY-ON", true);
                    return fail("SECURITY ATTEMPTS EXCEEDED (NRC 0x36): Wait 10s+ key-ON");
                }
                return fail("$27 requestSeed: NRC 0x%02X %s", nrc, flasherNrcStr(nrc));
            }
            return fail("$27 requestSeed: %s", flasherReqResultStr(seedRes));
        }

        if (respLen_ < 3U || respBuf_[0] != 0x67U || respBuf_[1] != level) {
            return fail("$27: malformed seed response (%u bytes)", static_cast<unsigned>(respLen_));
        }

        uint8_t seedCopy[16];
        const size_t seedLen = respLen_ - 2U;
        const size_t sl = seedLen > sizeof(seedCopy) ? sizeof(seedCopy) : seedLen;
        memcpy(seedCopy, respBuf_ + 2U, sl);

        uint8_t  key[FLASHER_SEC_MAX_KEY_BYTES];
        size_t   keyLen     = sizeof(key);
        uint16_t usedAlgoId = m_.security.hasSecAlgo ? m_.security.secAlgo : 0U;
        String   status;
        flasherSetSecurityContext(m_.module, static_cast<uint16_t>(m_.transport.rxId));
        const FlashSecurityEvalStatus eval = flasherEvaluateSecuritySeed(m_.security, level, seedCopy, sl,
                                                                         key, keyLen, &log_, status, &usedAlgoId);
        flasherSetSecurityContext(nullptr, 0U);
        if (usedAlgoId != 0U) {
            m_.security.hasSecAlgo = true;
            m_.security.secAlgo    = usedAlgoId;
        }
        setStatus("%s", status.c_str());

        if (eval == FLASH_SEC_ALREADY_UNLOCKED) {
            securityDone_ = true;
            return true;
        }
        if (eval == FLASH_SEC_NEED_KEY || eval == FLASH_SEC_ERROR) {
            return fail("%s", status.c_str());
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
                return fail("$27 0x%02X: unexpected reply (expected 0x67 0x%02X)",
                            static_cast<unsigned>(keySub), static_cast<unsigned>(keySub));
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
            if (nrc == 0x35U && algoPass == 0U && m_.security.hasAltSecAlgo &&
                m_.security.altSecAlgo != 0U && m_.security.altSecAlgo != m_.security.secAlgo) {
                log_.log("SEC $27 NRC 0x35 -> switching to SPS alt_sec_algo 0x%04X",
                         static_cast<unsigned>(m_.security.altSecAlgo));
                m_.security.hasSecAlgo = true;
                m_.security.secAlgo    = m_.security.altSecAlgo;
                snprintf(m_.security.algo, sizeof(m_.security.algo), "0x%04X",
                         static_cast<unsigned>(m_.security.altSecAlgo));
                sleepWithKeepAlive(200U);
                if (abortRequested()) return fail("$27 sendKey: aborted by user");
                algoPass++;
                continue;
            }
            if (nrc == 0x37U && !retried37KeyOn) {
                retried37KeyOn = true;
                log_.log("SEC $27 NRC 0x37 -> waiting 10.5 s key-ON and retrying once");
                setStatus("Security delay (0x37) - waiting 10.5s key-ON...");
                sleepWithKeepAlive(10500U);
                if (abortRequested()) return fail("$27 sendKey: aborted by user");
                continue;
            }
            if (nrc == 0x37U) {
                icm2_notify_error(ERR_SRC_CAN_BUS, static_cast<uint16_t>(m_.transport.rxId),
                                  "SEC DELAY 0x37: WAIT 10S KEY-ON", true);
                return fail("SECURITY DELAY (NRC 0x37): Keep ignition ON 10s+ before retry");
            }
            if (nrc == 0x36U) {
                icm2_notify_error(ERR_SRC_CAN_BUS, static_cast<uint16_t>(m_.transport.rxId),
                                  "SEC LOCKED 0x36: WAIT 10S KEY-ON", true);
                return fail("SECURITY ATTEMPTS EXCEEDED (NRC 0x36): Wait 10s+ key-ON");
            }
            if (nrc == 0x35U) {
                icm2_notify_error(ERR_SRC_CAN_BUS, static_cast<uint16_t>(m_.transport.rxId),
                                  "SEC KEY REJECTED (NRC 0x35)", true);
                log_.flush();
                return fail("SECURITY KEY REJECTED (NRC 0x35): Invalid key — aborting");
            }
            return fail("$27 sendKey: NRC 0x%02X %s", nrc, flasherNrcStr(nrc));
        }
        if (keyRes == FLASH_REQ_ABORTED) return fail("$27 sendKey: aborted by user");
        return fail("$27 sendKey: %s", flasherReqResultStr(keyRes));
    }
    return fail("$27 security failed");
}

bool GmlanFlashEngine::readMemoryWindow23(uint32_t addr, uint8_t* out, size_t len, bool updateProgress, String& errOut) {
    if (!out || len == 0U) { errOut = "empty $23 read window"; return false; }
    // Delphi M16C CIM SID 0x23 (0x0DB9CA / 0x0D09CD) TX buffer is 32 B minus 4 B [63 A2 A1 A0] -> max 27 B (< 28).
    const uint16_t maxBlk = (strcasecmp(m_.module, "CIM") == 0) ? 16U : kRm23MaxBlock;
    const uint32_t p3ReadMs = (flasherBusIdFromName(m_.transport.bus) == ICM_BUS_IBUS) ? 18UL : 10UL;
    size_t off = 0U;
    while (off < len) {
        if (abortRequested()) { errOut = "aborted by user"; return false; }
        if (off > 0U) {
            sleepWithKeepAlive(p3ReadMs);
            if (abortRequested()) { errOut = "aborted by user"; return false; }
        }
        const uint16_t chunk = static_cast<uint16_t>((len - off) > maxBlk ? maxBlk : (len - off));
        const uint32_t curAddr = addr + static_cast<uint32_t>(off);
        const size_t n = buildReadMemoryRequest(curAddr, chunk, reqBuf_, kWorkBufBytes);
        if (n == 0U) { errOut = "$23 framing error"; return false; }
        FlashReqResult r = doRequest(reqBuf_, n);
        if (r == FLASH_REQ_TIMEOUT && !abortRequested()) {
            log_.log("$23 @0x%06lX transient TIMEOUT - retry 1/1 after 30 ms",
                     static_cast<unsigned long>(curAddr));
            sleepWithKeepAlive(30U);
            if (!abortRequested()) {
                r = doRequest(reqBuf_, n);
            }
        }
        if (r != FLASH_REQ_OK) {
            char tmp[80];
            if (r == FLASH_REQ_NRC) {
                snprintf(tmp, sizeof(tmp), "$23 @0x%06lX NRC 0x%02X %s",
                         static_cast<unsigned long>(addr + off), tp_.lastNrc(), flasherNrcStr(tp_.lastNrc()));
            } else {
                snprintf(tmp, sizeof(tmp), "$23 @0x%06lX %s",
                         static_cast<unsigned long>(addr + off), flasherReqResultStr(r));
            }
            errOut = tmp;
            return false;
        }
        const uint8_t* data = nullptr;
        if (stripReadMemoryHeader(addr + static_cast<uint32_t>(off), respBuf_, respLen_, chunk, data) != chunk) {
            char tmp[80];
            snprintf(tmp, sizeof(tmp), "$23 @0x%06lX unexpected reply (len=%u)",
                     static_cast<unsigned long>(addr + off), static_cast<unsigned>(respLen_));
            errOut = tmp;
            return false;
        }
        memcpy(out + off, data, chunk);
        off += chunk;
        if (updateProgress) setProgress(static_cast<uint32_t>(off), static_cast<uint32_t>(len));
        waitHook(this);
    }
    return true;
}

void GmlanFlashEngine::logSignatureHexDiff(const FlashPatchSig& sig, const uint8_t* liveBytes, const uint8_t* expBytes) {
    char expHex[FLASHER_MAX_PATCH_SIG_BYTES * 3U + 4U]{};
    char actHex[FLASHER_MAX_PATCH_SIG_BYTES * 3U + 4U]{};
    char patHex[FLASHER_MAX_PATCH_SIG_BYTES * 3U + 4U]{};
    hexBytesSpaced(expBytes, sig.len, expHex, sizeof(expHex));
    hexBytesSpaced(liveBytes, sig.len, actHex, sizeof(actHex));
    hexBytesSpaced(sig.patched, sig.len, patHex, sizeof(patHex));

    log_.log("HEX DIFF [%s] @0x%06lX (%u bytes):", sig.name, static_cast<unsigned long>(sig.addr), static_cast<unsigned>(sig.len));
    log_.log("  EXPECTED : %s", expHex);
    log_.log("  LIVE ECU : %s", actHex);
    log_.log("  PATCHED  : %s", patHex);
    Serial.printf("[FLASHER DIFF] %s @0x%06lX (%uB)\n  EXP : %s\n  LIVE: %s\n  PAT : %s\n",
                  sig.name, static_cast<unsigned long>(sig.addr), static_cast<unsigned>(sig.len),
                  expHex, actHex, patHex);
    for (uint8_t i = 0U; i < sig.len; i++) {
        if (liveBytes[i] != expBytes[i]) {
            log_.log("  BYTE DIFF @0x%06lX (+0x%02X): live=0x%02X != expected=0x%02X",
                     static_cast<unsigned long>(sig.addr + i), static_cast<unsigned>(i),
                     liveBytes[i], expBytes[i]);
        }
    }
}

bool GmlanFlashEngine::stepVerifyTargetAndSignatures(bool allowAlreadyPatched, bool& allAlreadyPatchedOut) {
    allAlreadyPatchedOut = (m_.patchSigCount > 0U);
    if (flasherHwMismatch(m_, hasLiveEndModelPn_, liveEndModelPn_)) {
        allAlreadyPatchedOut = false;
        return fail("REFUSED: ECU HW PN %lu incompatible with package %s",
                    static_cast<unsigned long>(liveEndModelPn_), m_.id);
    }
    const uint32_t targetPn = parseNumericPartStem(m_.partNumber);
    const bool checkPn = m_.enforcePartMatch && (targetPn != 0UL) && (hasLiveEndModelPn_ || hasLiveCalPn_);
    if (!checkPn && m_.patchSigCount == 0U) {
        allAlreadyPatchedOut = false;
        return true;
    }

    setState(FES_VERIFY_TARGET, "Verifying PN & signatures");
    bool pnMatched = true;
    if (checkPn) {
        pnMatched = (hasLiveEndModelPn_ && liveEndModelPn_ == targetPn) ||
                    (hasLiveCalPn_ && liveCalPn_ == targetPn);
        for (uint8_t i = 0U; !pnMatched && i < m_.calPnCount; i++) {
            pnMatched = (hasLiveCalPn_ && liveCalPn_ == m_.calPns[i]);
        }
        for (uint8_t i = 0U; !pnMatched && i < m_.compatHwCount && m_.patchSigCount == 0U; i++) {
            pnMatched = (hasLiveEndModelPn_ && liveEndModelPn_ == m_.compatHw[i]);
        }
        if (pnMatched) {
            log_.log("TARGET PN MATCH: live=%lu/%lu matches package '%s' (%lu)",
                     static_cast<unsigned long>(liveEndModelPn_),
                     static_cast<unsigned long>(liveCalPn_),
                     m_.partNumber, static_cast<unsigned long>(targetPn));
        } else {
            log_.log("TARGET PN MISMATCH: live EndModel=%lu (0x%08lX) Cal=%lu (0x%08lX) != package '%s' (%lu)",
                     static_cast<unsigned long>(liveEndModelPn_), static_cast<unsigned long>(liveEndModelPn_),
                     static_cast<unsigned long>(liveCalPn_), static_cast<unsigned long>(liveCalPn_),
                     m_.partNumber, static_cast<unsigned long>(targetPn));
        }
    }

    bool sigMismatch = false;
    uint32_t firstBadAddr = 0UL;
    char firstBadName[FLASHER_TAG_LEN] = "";
    String readErr;

    if (m_.patchSigCount > 0U && strcasecmp(m_.security.order, "POST_A5") != 0) {
        for (uint8_t i = 0U; i < m_.patchSigCount; i++) {
            const FlashPatchSig& sig = m_.patchSigs[i];
            uint8_t live[FLASHER_MAX_PATCH_SIG_BYTES]{};
            if (!readMemoryWindow23(sig.addr, live, sig.len, false, readErr)) {
                if (mode_ != FLASH_MODE_PATCH && pnMatched &&
                    strcasecmp(m_.module, "CIM") == 0 && tp_.lastNrc() == 0x31U) {
                    log_.log("SIG NOTE [%s] @0x%06lX: flash unmapped in Delphi normal-mode $23 (NRC 0x31); PN match verified",
                             sig.name, static_cast<unsigned long>(sig.addr));
                    allAlreadyPatchedOut = false;
                    break;
                }
                log_.log("SIG READ FAIL [%s] @0x%06lX: %s", sig.name,
                         static_cast<unsigned long>(sig.addr), readErr.c_str());
                allAlreadyPatchedOut = false;
                if (!pnMatched) {
                    return fail("REFUSED: ECU PN %lu != %s (pre-read %s)",
                                static_cast<unsigned long>(hasLiveCalPn_ ? liveCalPn_ : liveEndModelPn_),
                                m_.partNumber, readErr.c_str());
                }
                return fail("REFUSED: Pre-patch $23 check failed (%s)", readErr.c_str());
            }

            char liveHex[FLASHER_MAX_PATCH_SIG_BYTES * 3U + 4U]{};
            hexBytesSpaced(live, sig.len, liveHex, sizeof(liveHex));
            const bool matchExp = (memcmp(live, sig.expected, sig.len) == 0);
            const bool matchPat = (memcmp(live, sig.patched, sig.len) == 0);

            if (matchExp) {
                allAlreadyPatchedOut = false;
                log_.log("SIG PASS [%s] @0x%06lX (%uB): [%s] == EXPECTED",
                         sig.name, static_cast<unsigned long>(sig.addr), static_cast<unsigned>(sig.len), liveHex);
            } else if (allowAlreadyPatched && matchPat) {
                log_.log("SIG PASS [%s] @0x%06lX (%uB): [%s] == ALREADY_PATCHED",
                         sig.name, static_cast<unsigned long>(sig.addr), static_cast<unsigned>(sig.len), liveHex);
            } else {
                allAlreadyPatchedOut = false;
                logSignatureHexDiff(sig, live, sig.expected);
                if (!sigMismatch) {
                    sigMismatch  = true;
                    firstBadAddr = sig.addr;
                    strncpy(firstBadName, sig.name, sizeof(firstBadName) - 1U);
                }
            }
        }
    } else {
        allAlreadyPatchedOut = false;
    }

    log_.flush();
    if (!pnMatched && sigMismatch) {
        return fail("REFUSED: ECU PN %lu/%lu != %s & sig @0x%06lX mismatch (diff logged)",
                    static_cast<unsigned long>(liveEndModelPn_),
                    static_cast<unsigned long>(liveCalPn_),
                    m_.partNumber, static_cast<unsigned long>(firstBadAddr));
    }
    if (!pnMatched) {
        return fail("REFUSED: ECU PN %lu/%lu != package %s (refusing blind write)",
                    static_cast<unsigned long>(liveEndModelPn_),
                    static_cast<unsigned long>(liveCalPn_),
                    m_.partNumber);
    }
    if (sigMismatch) {
        return fail("REFUSED: Signature mismatch @0x%06lX (%s) - hex diff logged",
                    static_cast<unsigned long>(firstBadAddr), firstBadName);
    }
    return true;
}

bool GmlanFlashEngine::stepVerifyPostWrite() {
    if (m_.patchSigCount == 0U || strcasecmp(m_.security.order, "POST_A5") == 0) {
        return true;
    }
    setState(FES_VERIFY_TARGET, "Read-back verifying ($23)");
    // After $20 reset into normal mode, re-unlock $27 so $23 read-back is authorized.
    securityDone_ = false;
    sleepWithKeepAlive(150);
    if (!stepSecurity(true)) return false;

    for (uint8_t i = 0U; i < m_.patchSigCount; i++) {
        const FlashPatchSig& sig = m_.patchSigs[i];
        uint8_t rb[FLASHER_MAX_PATCH_SIG_BYTES]{};
        String readErr;
        if (!readMemoryWindow23(sig.addr, rb, sig.len, false, readErr)) {
            if (mode_ != FLASH_MODE_PATCH && strcasecmp(m_.module, "CIM") == 0 && tp_.lastNrc() == 0x31U) {
                log_.log("POST-WRITE NOTE [%s] @0x%06lX: flash unmapped in Delphi normal-mode $23 (NRC 0x31)",
                         sig.name, static_cast<unsigned long>(sig.addr));
                return true;
            }
            return fail("Post-write read-back failed @0x%06lX: %s",
                        static_cast<unsigned long>(sig.addr), readErr.c_str());
        }
        char rbHex[FLASHER_MAX_PATCH_SIG_BYTES * 3U + 4U]{};
        hexBytesSpaced(rb, sig.len, rbHex, sizeof(rbHex));
        if (memcmp(rb, sig.patched, sig.len) != 0) {
            logSignatureHexDiff(sig, rb, sig.patched);
            return fail("Post-write verify MISMATCH @0x%06lX (%s) - diff logged",
                        static_cast<unsigned long>(sig.addr), sig.name);
        }
        log_.log("POST-WRITE VERIFY OK [%s] @0x%06lX (%uB): [%s]",
                 sig.name, static_cast<unsigned long>(sig.addr), static_cast<unsigned>(sig.len), rbHex);
    }
    return true;
}

bool GmlanFlashEngine::stepProgrammingMode() {
    String parkErr;
    if (!checkVehicleParkedInterlock(parkErr)) {
        return fail("%s", parkErr.c_str());
    }
    setState(FES_PROG_MODE, "Programming mode ($A5)");
    const bool highSpeed = (m_.transport.progBitrate != m_.transport.bitrate);
    const bool funcA5    = usesFunctionalA5();
    const uint8_t reqSub = highSpeed ? kA5RequestProgModeHS : kA5RequestProgMode;
    const uint8_t a5req[2] = {kSidProgrammingMode, reqSub};
    // Latch boot state BEFORE transmitting $A5 01 / $A5 03 so RECOVER always runs 250 ms settle + 3x $20.
    progModeEntered_   = true;
    ecuMayBeInBoot_    = true;
    needNormalRestore_ = true;
    portENTER_CRITICAL(&mux_);
    snap_.ecuMayBeInBoot = true;
    snap_.seq++;
    portEXIT_CRITICAL(&mux_);

    char what[32];
    snprintf(what, sizeof(what), funcA5 ? "$A5 %02X (func 0x101)" : "$A5 %02X", reqSub);
    if (!gmlanRequest(a5req, sizeof(a5req), what, 0UL, funcA5)) return false;
    if (respLen_ < 1U || respBuf_[0] != 0xE5U) {
        return fail("%s: unexpected positive SID 0x%02X", what, respLen_ ? respBuf_[0] : 0U);
    }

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
    // Pause periodic $3E across the boot jump, wait for C6 CAN_TX_ACK on $A5 03, then wait 300 ms boot settle.
    tp_.setTesterPresentEnabled(false);
    if (funcA5) {
        if (!tp_.sendFunctional(a5sub, sizeof(a5sub)) || !tp_.flushTx(FLASHER_TX_ACK_TIMEOUT_MS)) {
            return fail("$A5 %02X functional send failed", enterSub);
        }
    } else {
        if (tp_.sendOnly(a5sub, sizeof(a5sub)) != FLASH_REQ_OK || !tp_.flushTx(FLASHER_TX_ACK_TIMEOUT_MS)) {
            return fail("$A5 %02X send failed", enterSub);
        }
    }
    tp_.drainRx(kA5EnterSettleMs);   // 300 ms boot-handoff settle after $A5 03 CAN_TX_ACK
    if (m_.transport.testerPresentMs > 0U) tp_.setTesterPresentEnabled(true);
    log_.log("PROG mode entered (%s $A5 %02X -> 0xE5, $A5 %02X ACKed + %lu ms boot settle)",
             funcA5 ? "func 0x101" : "phys", reqSub, enterSub, static_cast<unsigned long>(kA5EnterSettleMs));

    if (strcasecmp(m_.security.order, "POST_A5") == 0 ||
        (securityDone_ && strcasecmp(m_.module, "CIM") == 0)) {
        securityDone_ = false;   // Bootloader reset clears RAM $27 state; unlock resident bootloader POST_A5
        return stepSecurity(true);
    }
    return true;
}

bool GmlanFlashEngine::stepDownload(const FlashFileSpec& spec, const uint8_t* buf, bool isLoader) {
    const char* label = isLoader ? "loader" : "app";
    if (!buf) return fail("%s: no PSRAM image", label);
    setState(isLoader ? FES_LOADER_DOWNLOAD : FES_APP_ERASE, isLoader ? "Loader: RequestDownload" : "Erasing ($34)");

    size_t n = 0U;
    if (isHcs12GbfStreamProfile()) {
        const uint8_t szB = (spec.rd34SizeBytes == 2U || spec.rd34SizeBytes == 3U || spec.rd34SizeBytes == 4U)
                                ? spec.rd34SizeBytes
                                : 4U;
        reqBuf_[0] = kSidRequestDownload;
        reqBuf_[1] = kRd34DataFormat;
        putBe(&reqBuf_[2], spec.rd34Size, szB);
        n = 2U + szB;
    } else {
        n = buildRd34ForProfile(spec.addr, spec.size, reqBuf_, kWorkBufBytes);
    }
    if (!isLoader) eraseStarted_ = true;
    char what[48];
    snprintf(what, sizeof(what), "$34 %s", label);
    const uint32_t t34 = millis();
    if (!gmlanRequest(reqBuf_, n, what, m_.protocol.eraseTimeoutMs)) return false;
    log_.log("%s $34 OK in %lu ms (%u pending)", label, static_cast<unsigned long>(millis() - t34), tp_.lastPendingCount());

    setState(isLoader ? FES_LOADER_DOWNLOAD : FES_APP_TRANSFER, isLoader ? "Loader: transfer" : "Programming application");
    const uint32_t chunk = m_.protocol.chunkSize ? m_.protocol.chunkSize : 256U;
    const uint32_t total = flasherManifestFlashBytes(m_);

    if (isHcs12GbfStreamProfile()) {
        // GM SPS GBF-stream transfer ($B0): Packet #1 sends GBF header at F1 (xferBase) with $36 sub (0x80 or 0x00);
        // subsequent packets send chunk-aligned (0xFF-padded) payload blocks at sequential wire offsets.
        const uint8_t sub36 = spec.hasTd36Sub ? spec.td36Sub : kTd36SubDownloadExec;
        uint32_t streamOff  = spec.xferBase;
        if (spec.gbfHdrLen > 0U) {
            n = buildTd36ForProfile(sub36, streamOff, spec.gbfHdr, spec.gbfHdrLen, reqBuf_, kWorkBufBytes);
            if (n == 0U) return fail("%s: GBF header $36 framing error", label);
            if (!gmlanRequest(reqBuf_, n, "$36 GBF header", m_.protocol.eraseTimeoutMs)) return false;
            streamOff += spec.gbfHdrLen;
        } else {
            return fail("%s: HCS12_GBF_STREAM requires gbf_header in manifest", label);
        }

        uint32_t off = 0UL;
        uint32_t blk = 0UL;
        const uint32_t tx0 = millis();
        while (off < spec.size) {
            if (abortRequested()) return fail("%s: aborted by user at +0x%06lX", label, static_cast<unsigned long>(off));
            const uint32_t take = (spec.size - off) > chunk ? chunk : (spec.size - off);
            if (6U + chunk > kWorkBufBytes || 6U + chunk > FLASHER_ISOTP_MAX_PAYLOAD) {
                return fail("%s: $36 chunk_size %lu overflow", label, static_cast<unsigned long>(chunk));
            }
            reqBuf_[0] = kSidTransferData;
            reqBuf_[1] = sub36;
            putBe(&reqBuf_[2], streamOff, 4U);
            memcpy(&reqBuf_[6], buf + off, take);
            if (take < chunk) memset(&reqBuf_[6U + take], 0xFF, chunk - take);
            n = 6U + chunk;
            FlashReqResult r = FLASH_REQ_TIMEOUT;
            for (uint8_t attempt = 0; attempt <= kTd36Retries; attempt++) {
                r = doRequest(reqBuf_, n, m_.protocol.eraseTimeoutMs);
                if (r == FLASH_REQ_OK || r == FLASH_REQ_NRC || r == FLASH_REQ_ABORTED) break;
                if (r != FLASH_REQ_TIMEOUT && r != FLASH_REQ_TX_FAIL) break;
                log_.log("%s $36 @+0x%06lX attempt %u: %s%s", label, static_cast<unsigned long>(streamOff),
                         attempt + 1U, flasherReqResultStr(r),
                         (attempt < kTd36Retries) ? " (retrying after 250 ms)" : "");
                if (attempt < kTd36Retries) {
                    sleepWithKeepAlive(kTd36RetryBackoffMs);
                    if (abortRequested()) { r = FLASH_REQ_ABORTED; break; }
                }
            }
            if (r != FLASH_REQ_OK) {
                if (r == FLASH_REQ_NRC) {
                    return fail("%s $36 80 @+0x%06lX: NRC 0x%02X %s", label, static_cast<unsigned long>(streamOff),
                                tp_.lastNrc(), flasherNrcStr(tp_.lastNrc()));
                }
                return fail("%s $36 80 @+0x%06lX: %s", label, static_cast<unsigned long>(streamOff), flasherReqResultStr(r));
            }
            streamOff += chunk;
            off       += take;
            blk++;
            setProgress(progressBase_ + off, total);
            waitHook(this);
        }
        progressBase_ += spec.size;
        log_.log("%s GBF stream done: %lu bytes (+%u B hdr), %lu blocks, %lu ms",
                 label, static_cast<unsigned long>(spec.size), static_cast<unsigned>(spec.gbfHdrLen),
                 static_cast<unsigned long>(blk), static_cast<unsigned long>(millis() - tx0));
        if (isLoader && m_.segCount == 0U) {
            const bool isT8Profile = (strcasecmp(m_.module, "ECM") == 0) || (m_.transport.txId == 0x7E0U);
            sleepWithKeepAlive(isT8Profile ? 1000U : kLoaderStartDelayMs);
        }
        return true;
    }

    uint32_t off = 0;
    uint32_t blk = 0;
    const uint32_t tx0 = millis();
    while (off < spec.size) {
        if (abortRequested()) return fail("%s: aborted by user at 0x%06lX", label, static_cast<unsigned long>(spec.addr + off));
        const uint32_t len = (spec.size - off) > chunk ? chunk : (spec.size - off);
        n = isTcmSh7055Profile()
                ? buildTd36ForProfile(kTd36SubDownload, spec.addr + off, buf + off, len, reqBuf_, kWorkBufBytes)
                : buildTransferDataRequest(spec.addr + off, buf + off, len, reqBuf_, kWorkBufBytes);
        if (n == 0U) return fail("%s: $36 framing error", label);
        FlashReqResult r = FLASH_REQ_TIMEOUT;
        for (uint8_t attempt = 0; attempt <= kTd36Retries; attempt++) {
            r = doRequest(reqBuf_, n, m_.protocol.eraseTimeoutMs);
            if (r == FLASH_REQ_OK || r == FLASH_REQ_NRC || r == FLASH_REQ_ABORTED) break;
            if (r != FLASH_REQ_TIMEOUT && r != FLASH_REQ_TX_FAIL) break;
            log_.log("%s $36 @0x%06lX attempt %u: %s%s", label, static_cast<unsigned long>(spec.addr + off), attempt + 1U,
                     flasherReqResultStr(r), (attempt < kTd36Retries) ? " (retrying after 250 ms)" : "");
            if (attempt < kTd36Retries) {
                sleepWithKeepAlive(kTd36RetryBackoffMs);
                if (abortRequested()) { r = FLASH_REQ_ABORTED; break; }
            }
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
        if (m_.segCount == 0U) {
            const bool isT8Profile = (strcasecmp(m_.module, "ECM") == 0) || (m_.transport.txId == 0x7E0U);
            sleepWithKeepAlive(isT8Profile ? 1000U : kLoaderStartDelayMs);
        }
    }
    return true;
}

bool GmlanFlashEngine::stepDownloadSegments() {
    FlashPackageManager& pm = flasherPkgManager();
    const uint32_t chunk = m_.protocol.chunkSize ? m_.protocol.chunkSize : 256U;
    const uint32_t total = flasherManifestFlashBytes(m_);

    const bool isT8Profile = (strcasecmp(m_.module, "ECM") == 0) || (m_.transport.txId == 0x7E0U);
    uint8_t prevGroupMid = m_.hasLoader ? 2U : 0U;
    uint8_t i = 0U;
    while (i < m_.segCount) {
        const uint8_t  groupMid  = m_.segs[i].moduleId;
        const uint8_t  groupRole = m_.segs[i].role;
        uint8_t        groupEnd  = static_cast<uint8_t>(i + 1U);
        uint32_t       groupSize = m_.segs[i].size;
        if (groupMid != 0U) {
            while (groupEnd < m_.segCount && m_.segs[groupEnd].moduleId == groupMid) {
                groupSize += m_.segs[groupEnd].size;
                groupEnd++;
            }
        }

        // 00_MOD* DELAY_FC settle when transitioning from RAM loader (module_id == 2, $36 80) to App (module_id == 1, $34):
        // 1000 ms for Trionic 8 (01_ECM 00_MOD1619 Step 0x0A DELAY_FC 01), 250 ms for HCS12 / M16C RAM flash drivers.
        if (prevGroupMid == 2U && (groupMid == 1U || (groupMid == 0U && groupRole == FLASH_SEG_APP))) {
            const uint32_t settleMs = isT8Profile ? 1000U : 250U;
            log_.log("LOADER->APP $34 settle: %lu ms", static_cast<unsigned long>(settleMs));
            sleepWithKeepAlive(settleMs);
        }

        // GM SPS $34 + $B0 rule: issue ONE $34 RequestDownload (erase) per GBF module_id group
        // so subsequent regions of the same module_id never re-erase previously written blocks.
        char eraseLbl[32];
        snprintf(eraseLbl, sizeof(eraseLbl),
                 (groupRole == FLASH_SEG_CAL) ? "Erasing cal M%u ($34)" : "Erasing app M%u ($34)",
                 static_cast<unsigned>(groupMid ? groupMid : (i + 1U)));
        setState(FES_APP_ERASE, eraseLbl);

        size_t n = 0U;
        if (isHcs12GbfStreamProfile()) {
            const uint8_t szB = (m_.segs[i].rd34SizeBytes == 2U || m_.segs[i].rd34SizeBytes == 3U || m_.segs[i].rd34SizeBytes == 4U)
                                    ? m_.segs[i].rd34SizeBytes
                                    : 4U;
            reqBuf_[0] = kSidRequestDownload;
            reqBuf_[1] = kRd34DataFormat;
            putBe(&reqBuf_[2], m_.segs[i].rd34Size, szB);
            n = 2U + szB;
        } else {
            n = buildRd34ForProfile(m_.segs[i].addr, groupSize, reqBuf_, kWorkBufBytes);
        }
        eraseStarted_ = true;
        char what[48];
        snprintf(what, sizeof(what), "$34 module %u (%lu B)",
                 static_cast<unsigned>(groupMid ? groupMid : (i + 1U)),
                 static_cast<unsigned long>(groupSize));
        const uint32_t t34 = millis();
        if (!gmlanRequest(reqBuf_, n, what, m_.protocol.eraseTimeoutMs)) return false;
        log_.log("SEG GROUP M%u (%u..%u, %lu B) $34 OK in %lu ms (%u pending)",
                 static_cast<unsigned>(groupMid), static_cast<unsigned>(i),
                 static_cast<unsigned>(groupEnd - 1U), static_cast<unsigned long>(groupSize),
                 static_cast<unsigned long>(millis() - t34), tp_.lastPendingCount());

        const uint8_t gbfSub36 = m_.segs[i].hasTd36Sub ? m_.segs[i].td36Sub : kTd36SubDownloadExec;
        uint32_t gbfStreamOff  = m_.segs[i].xferBase;
        if (isHcs12GbfStreamProfile()) {
            if (m_.segs[i].gbfHdrLen == 0U) {
                return fail("module %u: HCS12_GBF_STREAM requires gbf_header on first segment",
                            static_cast<unsigned>(groupMid));
            }
            n = buildTd36ForProfile(gbfSub36, gbfStreamOff, m_.segs[i].gbfHdr, m_.segs[i].gbfHdrLen,
                                    reqBuf_, kWorkBufBytes);
            if (n == 0U) return fail("module %u: GBF header $36 framing error", static_cast<unsigned>(groupMid));
            if (!gmlanRequest(reqBuf_, n, "$36 app GBF header", m_.protocol.eraseTimeoutMs)) return false;
            gbfStreamOff += m_.segs[i].gbfHdrLen;
            log_.log("SEG GROUP M%u GBF header (%u B @0x%06lX sub=0x%02X) accepted (%u pending)",
                     static_cast<unsigned>(groupMid), static_cast<unsigned>(m_.segs[i].gbfHdrLen),
                     static_cast<unsigned long>(m_.segs[i].xferBase), static_cast<unsigned>(gbfSub36),
                     tp_.lastPendingCount());
        } else if (isTcmSh7055Profile() && m_.segs[i].gbfHdrLen > 0U) {
            // Tech 2 sps.dwn op=0xF1 (addr - 0x14) + op=0xF3 (0x14) + op=0xB0 (ac=xx000023):
            // Packet #1 sends the 20-byte GBF header at (seg.addr - 0x14) = 0x00FFEC / 0x06FFEC.
            if (m_.segs[i].addr < m_.segs[i].gbfHdrLen) {
                return fail("module %u: invalid GBF header base 0x%06lX",
                            static_cast<unsigned>(groupMid), static_cast<unsigned long>(m_.segs[i].addr));
            }
            const uint32_t hdrAddr = m_.segs[i].addr - m_.segs[i].gbfHdrLen;
            n = buildTd36ForProfile(kTd36SubDownload, hdrAddr, m_.segs[i].gbfHdr, m_.segs[i].gbfHdrLen,
                                    reqBuf_, kWorkBufBytes);
            if (n == 0U) return fail("module %u: TCM GBF header framing error", static_cast<unsigned>(groupMid));
            if (!gmlanRequest(reqBuf_, n, "$36 00 TCM GBF header", m_.protocol.eraseTimeoutMs)) return false;
            log_.log("SEG GROUP M%u TCM GBF header (%u B @0x%06lX) accepted",
                     static_cast<unsigned>(groupMid), static_cast<unsigned>(m_.segs[i].gbfHdrLen),
                     static_cast<unsigned long>(hdrAddr));
        }

        for (uint8_t sIdx = i; sIdx < groupEnd; sIdx++) {
            const FlashSegmentSpec& seg = m_.segs[sIdx];
            const uint8_t* buf = pm.segBuf(sIdx);
            if (!buf || pm.segLen(sIdx) != seg.size) {
                return fail("segment %u (%s): no PSRAM image", static_cast<unsigned>(sIdx), seg.path);
            }
            char stageLbl[32];
            snprintf(stageLbl, sizeof(stageLbl), "%s %u/%u",
                     (seg.role == FLASH_SEG_CAL) ? "Writing cal" : "Programming",
                     static_cast<unsigned>(sIdx + 1U), static_cast<unsigned>(m_.segCount));
            setState(FES_APP_TRANSFER, stageLbl);

            uint32_t off = 0UL;
            uint32_t blk = 0UL;
            const uint32_t tx0 = millis();
            while (off < seg.size) {
                if (abortRequested()) {
                    return fail("seg %u: aborted by user at 0x%06lX",
                                static_cast<unsigned>(sIdx), static_cast<unsigned long>(seg.addr + off));
                }
                const uint32_t len = (seg.size - off) > chunk ? chunk : (seg.size - off);
                uint32_t wireAddr = seg.addr + off;
                if (isHcs12GbfStreamProfile()) {
                    if (6U + chunk > kWorkBufBytes || 6U + chunk > FLASHER_ISOTP_MAX_PAYLOAD) {
                        return fail("seg %u: $36 80 chunk_size %lu overflow",
                                    static_cast<unsigned>(sIdx), static_cast<unsigned long>(chunk));
                    }
                    wireAddr   = gbfStreamOff;
                    reqBuf_[0] = kSidTransferData;
                    reqBuf_[1] = gbfSub36;
                    putBe(&reqBuf_[2], wireAddr, 4U);
                    memcpy(&reqBuf_[6], buf + off, len);
                    if (len < chunk) memset(&reqBuf_[6U + len], 0xFF, chunk - len);
                    n = 6U + chunk;
                } else if (isTcmSh7055Profile()) {
                    n = buildTd36ForProfile(kTd36SubDownload, wireAddr, buf + off, len, reqBuf_, kWorkBufBytes);
                } else {
                    n = buildTransferDataRequest(wireAddr, buf + off, len, reqBuf_, kWorkBufBytes);
                }
                if (n == 0U) return fail("seg %u: $36 framing error", static_cast<unsigned>(sIdx));
                FlashReqResult r = FLASH_REQ_TIMEOUT;
                for (uint8_t attempt = 0; attempt <= kTd36Retries; attempt++) {
                    r = doRequest(reqBuf_, n, m_.protocol.eraseTimeoutMs);
                    if (r == FLASH_REQ_OK || r == FLASH_REQ_NRC || r == FLASH_REQ_ABORTED) break;
                    if (r != FLASH_REQ_TIMEOUT && r != FLASH_REQ_TX_FAIL) break;
                    log_.log("seg[%u] $36 @0x%06lX attempt %u: %s%s",
                             static_cast<unsigned>(sIdx), static_cast<unsigned long>(wireAddr),
                             attempt + 1U, flasherReqResultStr(r),
                             (attempt < kTd36Retries) ? " (retrying after 250 ms)" : "");
                    if (attempt < kTd36Retries) {
                        sleepWithKeepAlive(kTd36RetryBackoffMs);
                        if (abortRequested()) { r = FLASH_REQ_ABORTED; break; }
                    }
                }
                if (r != FLASH_REQ_OK) {
                    if (r == FLASH_REQ_NRC) {
                        return fail("seg %u $36 @0x%06lX: NRC 0x%02X %s",
                                    static_cast<unsigned>(sIdx), static_cast<unsigned long>(wireAddr),
                                    tp_.lastNrc(), flasherNrcStr(tp_.lastNrc()));
                    }
                    return fail("seg %u $36 @0x%06lX: %s",
                                static_cast<unsigned>(sIdx), static_cast<unsigned long>(wireAddr),
                                flasherReqResultStr(r));
                }
                if (isHcs12GbfStreamProfile()) gbfStreamOff += chunk;
                off += len;
                blk++;
                setProgress(progressBase_ + off, total);
                if ((blk & 31U) == 0U) {
                    log_.log("seg[%u/%u] %lu/%lu B (%lu blocks, %lu ms)",
                             static_cast<unsigned>(sIdx + 1U), static_cast<unsigned>(m_.segCount),
                             static_cast<unsigned long>(off), static_cast<unsigned long>(seg.size),
                             static_cast<unsigned long>(blk), static_cast<unsigned long>(millis() - tx0));
                }
                waitHook(this);
            }
            progressBase_ += seg.size;
            log_.log("seg[%u/%u] '%s' @0x%06lX done: %lu B, %lu blocks, %lu ms",
                     static_cast<unsigned>(sIdx + 1U), static_cast<unsigned>(m_.segCount),
                     seg.path, static_cast<unsigned long>(seg.addr),
                     static_cast<unsigned long>(seg.size), static_cast<unsigned long>(blk),
                     static_cast<unsigned long>(millis() - tx0));
        }
        prevGroupMid = groupMid;
        i = groupEnd;
    }
    return true;
}

bool GmlanFlashEngine::stepFinalize() {
    setState(FES_FINALIZE, "Finalizing ($20/$A2)");
    const bool isEcm = (strcasecmp(m_.module, "ECM") == 0) || (m_.transport.txId == 0x7E0U);
    if (isTcmSh7055Profile() || isEcm) {
        // 01_ECM (00_MOD1619 Steps 0x12..0x14) & 02_TCM (00_MOD1219 Steps 0x0F..0x10):
        // write $3B 98, $3B 99 (+ [0xAE, 0x16] on ECM) while still unlocked before $20 exit.
        writePostProgDidsBestEffort();
    } else if (isHcs12GbfStreamProfile()) {
        // Body / CIM / I-Bus SPS utilities: after final $36 80 reset, wait for reboot, best-effort $27 unlock,
        // then write $3B 99, $3B 98 (+ [0xAE, 0xF0] on UEC/REC where 00_MOD4755/00_MOD4457 specify it).
        sleepWithKeepAlive(1500U);
        const uint8_t level = m_.security.level ? m_.security.level : 0x01U;
        const uint8_t seedReq[2] = {kSidSecurityAccess, level};
        bool didsWritten = false;
        for (uint8_t att = 0U; att < 3U; att++) {
            const FlashReqResult sr = doRequest(seedReq, sizeof(seedReq));
            if (sr == FLASH_REQ_OK && respLen_ >= 4U && respBuf_[0] == 0x67U && respBuf_[1] == level) {
                uint8_t key[FLASHER_SEC_MAX_KEY_BYTES];
                size_t  keyLen = sizeof(key);
                String  st;
                flasherSetSecurityContext(m_.module, static_cast<uint16_t>(m_.transport.rxId));
                const FlashSecurityEvalStatus ev = flasherEvaluateSecuritySeed(
                    m_.security, level, respBuf_ + 2U, respLen_ - 2U, key, keyLen, &log_, st);
                flasherSetSecurityContext(nullptr, 0U);
                if (ev == FLASH_SEC_ALREADY_UNLOCKED) {
                    writePostProgDidsBestEffort();
                    didsWritten = true;
                    break;
                }
                if (ev == FLASH_SEC_KEY_READY) {
                    uint8_t keyReq[2 + FLASHER_SEC_MAX_KEY_BYTES];
                    keyReq[0] = kSidSecurityAccess;
                    keyReq[1] = static_cast<uint8_t>(level + 1U);
                    memcpy(&keyReq[2], key, keyLen);
                    (void)doRequest(keyReq, 2U + keyLen);
                    writePostProgDidsBestEffort();
                    didsWritten = true;
                    break;
                }
            } else if (sr == FLASH_REQ_NRC &&
                       (tp_.lastNrc() == 0x11U || tp_.lastNrc() == 0x22U || tp_.lastNrc() == 0x7FU)) {
                // 04_UEC / 14_SPA Part 2 normal-mode app has no $27 step before $3B 99/98 (+ $AE F0 on UEC)
                break;
            }
            sleepWithKeepAlive(2000U);
        }
        if (!didsWritten) {
            writePostProgDidsBestEffort();
        }
    } else {
        writePostProgDidsBestEffort();
    }
    setState(FES_RESTORE, "Restoring bus ($20)");
    sendReturnToNormalSequence(true);
    ecuMayBeInBoot_ = false;
    sleepWithKeepAlive(kPostResetDelayMs);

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

void GmlanFlashEngine::sendReturnToNormalSequence(bool waitBootSettle) {
    if (!busOpen_) return;
    tp_.clearAbort();
    tp_.clearAckFails();
    tp_.setTesterPresentEnabled(false);
    if (tp_.isBitrateSwitched()) {
        String err;
        tp_.restoreNominalBitrate(err);
    }
    if (waitBootSettle && ecuMayBeInBoot_) {
        tp_.drainRx(250U);   // 250 ms settle when ecuMayBeInBoot so ECU is not mid-jump
    }
    const uint8_t r20 = kSidReturnToNormal;
    for (uint8_t k = 0U; k < 3U; k++) {
        if (tp_.sendFunctional(&r20, 1U)) {
            tp_.flushTx(FLASHER_TX_ACK_TIMEOUT_MS);
        }
        tp_.drainRx(60U);    // 3x functional 0x101 [FE 01 20 00 00 00 00 00] spaced 60 ms apart
    }
    tp_.clearAckFails();
    const FlashReqResult r20Res = tp_.request(&r20, 1U, respBuf_, kWorkBufBytes, respLen_, 250U, 0U);
    tp_.flushTx(FLASHER_TX_ACK_TIMEOUT_MS);
    tp_.drainRx(60U);        // Ensure CAN_TX_ACK & [01 60] replies finish before TP end
    log_.log("RESTORE $20: 3x func 0x101 [FE 01 20] + phys 0x%03lX -> %s (nrc=0x%02X)",
             static_cast<unsigned long>(m_.transport.txId),
             flasherReqResultStr(r20Res),
             r20Res == FLASH_REQ_NRC ? tp_.lastNrc() : 0U);
    commDisabled_      = false;
    needNormalRestore_ = false;
}

void GmlanFlashEngine::bestEffortRecover() {
    log_.log("RECOVER: returning bus to normal (ecuMayBeInBoot=%d commDisabled=%d)",
             ecuMayBeInBoot_ ? 1 : 0, commDisabled_ ? 1 : 0);
    sendReturnToNormalSequence(true);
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
bool GmlanFlashEngine::runIdent() {
    if (!stepOpenBus(false)) return false;
    (void)stepIdent(false);
    closeBus();
    return true;
}

void GmlanFlashEngine::formatDownloadStem(char* stem, size_t cap, const char* suffix) const {
    char modTok[20];
    sanitizeFileToken(m_.module[0] ? m_.module : m_.id, modTok, sizeof(modTok));
    const uint32_t pkgPn = parseNumericPartStem(m_.partNumber);
    const uint32_t pn  = hasLiveEndModelPn_ ? liveEndModelPn_ : (hasLiveCalPn_ ? liveCalPn_ : pkgPn);
    const uint32_t cal = hasLiveCalPn_ ? liveCalPn_
                                       : ((m_.calPnCount > 0U) ? m_.calPns[0]
                                                               : (pkgPn ? pkgPn : liveEndModelPn_));
    char pnTok[20];
    char calTok[20];
    if (pn != 0UL) {
        snprintf(pnTok, sizeof(pnTok), "%lu", static_cast<unsigned long>(pn));
    } else {
        sanitizeFileToken(m_.partNumber[0] ? m_.partNumber : "HW", pnTok, sizeof(pnTok));
    }
    if (cal != 0UL) {
        snprintf(calTok, sizeof(calTok), "%lu", static_cast<unsigned long>(cal));
    } else {
        sanitizeFileToken(m_.partNumber[0] ? m_.partNumber : "CAL", calTok, sizeof(calTok));
    }
    if (suffix && suffix[0]) {
        snprintf(stem, cap, "%s_%s_%s_%s", modTok, pnTok, calTok, suffix);
    } else {
        snprintf(stem, cap, "%s_%s_%s", modTok, pnTok, calTok);
    }
}

bool GmlanFlashEngine::saveDumpBufferToSd(const char* dir, const char* stem, const uint8_t* buf, uint32_t size,
                                          char* outPath, size_t outCap) {
    if (!dir || !stem || !buf || size == 0UL || !outPath || outCap == 0U) return false;
    outPath[0] = '\0';
    if (!flasherEnsureDirs()) return false;

    snprintf(outPath, outCap, "%s/%s.bin", dir, stem);
    {
        Spi2Guard guard(true);
        for (uint8_t i = 1U; SD.exists(outPath) && i < 100U; i++) {
            snprintf(outPath, outCap, "%s/%s_%02u.bin", dir, stem, static_cast<unsigned>(i));
        }
    }
    File f;
    {
        Spi2Guard guard(true);
        f = SD.open(outPath, FILE_WRITE);
    }
    if (!f) return false;

    bool ok = true;
    for (uint32_t w = 0UL; w < size && ok;) {
        if (abortRequested()) { ok = false; break; }
        const uint32_t c = (size - w) > FLASHER_SD_READ_CHUNK ? FLASHER_SD_READ_CHUNK : (size - w);
        size_t wr = 0U;
        {
            Spi2Guard guard(true);
            wr = f.write(buf + w, c);
        }
        ok = (wr == c);
        w += c;
        waitHook(this);
    }
    {
        Spi2Guard guard(true);
        f.close();
        if (!ok && SD.exists(outPath)) SD.remove(outPath);
    }
    return ok;
}

bool GmlanFlashEngine::probeRm23Dialect(uint32_t probeAddr, uint16_t probeLen, Rm23Dialect& out, String& errOut,
                                        bool* serviceUnsupportedOut) {
    memset(&out, 0, sizeof(out));
    if (serviceUnsupportedOut) *serviceUnsupportedOut = false;
    const bool isCim = (strcasecmp(m_.module, "CIM") == 0);
    if (probeLen == 0U) probeLen = 16U;
    if (probeLen > 0x40U) probeLen = 0x40U;
    if (isCim && probeLen > 16U) probeLen = 16U;   // Delphi M16C 0x0DB9CA: 32B TX buf - 4B hdr => max 27B (< 28)

    struct Cand { uint8_t addrB; uint8_t sizeB; };
    Cand cands[5];
    uint8_t nCands = 0U;
    const bool prefer32 = (strcasecmp(m_.module, "ECM") == 0) || (m_.transport.txId == 0x7E0U) ||
                          (probeAddr > 0x00FFFFFFUL);
    if (prefer32) {
        cands[nCands++] = {4U, 2U};
        if (probeAddr <= 0x00FFFFFFUL) cands[nCands++] = {3U, 2U};
        cands[nCands++] = {4U, 1U};
    } else {
        if (probeAddr <= 0x00FFFFFFUL) cands[nCands++] = {3U, 2U};
        cands[nCands++] = {4U, 2U};
        cands[nCands++] = {4U, 1U};
        if (probeAddr + probeLen <= 0x10000UL) {
            cands[nCands++] = {2U, 2U};
            cands[nCands++] = {2U, 1U};
        }
    }

    auto build23 = [](uint32_t a, uint16_t sz, uint8_t ab, uint8_t sb, uint8_t* dst) -> size_t {
        dst[0] = kSidReadMemoryByAddr;
        putBe(&dst[1], a, ab);
        putBe(&dst[1U + ab], sz, sb);
        return 1U + ab + sb;
    };

    auto matchEcho = [&](uint32_t a, uint16_t sz, uint8_t ab, uint8_t& echoOut) -> bool {
        if (respLen_ < 1U + sz || respBuf_[0] != 0x63U) return false;
        const size_t extra = respLen_ - 1U - sz;
        if (extra == 0U) {
            echoOut = 0U;
            return true;
        }
        if (extra == ab) {
            const uint32_t mask = (ab >= 4U) ? 0xFFFFFFFFUL : ((1UL << (ab * 8U)) - 1UL);
            if (getBe(respBuf_ + 1U, ab) == (a & mask)) {
                echoOut = ab;
                return true;
            }
        }
        return false;
    };

    FlashReqResult lastR = FLASH_REQ_TIMEOUT;
    uint8_t lastNrc = 0U;
    for (uint8_t i = 0U; i < nCands; i++) {
        if (abortRequested()) { errOut = "aborted by user"; return false; }
        const Cand c = cands[i];
        const size_t rn = build23(probeAddr, probeLen, c.addrB, c.sizeB, reqBuf_);
        FlashReqResult r = doRequest(reqBuf_, rn);
        if (r == FLASH_REQ_ABORTED) { errOut = "aborted by user"; return false; }
        lastR = r;
        if (r == FLASH_REQ_NRC) {
            lastNrc = tp_.lastNrc();
            if (lastNrc == 0x11U || lastNrc == 0x7FU) {
                if (serviceUnsupportedOut) *serviceUnsupportedOut = true;
                char tmp[84];
                snprintf(tmp, sizeof(tmp), "$23 @0x%06lX NRC 0x%02X %s",
                         static_cast<unsigned long>(probeAddr), lastNrc, flasherNrcStr(lastNrc));
                errOut = tmp;
                log_.log("$23 BAILOUT @0x%06lX: NRC 0x%02X (%s) - stopping $23 probes immediately",
                         static_cast<unsigned long>(probeAddr), lastNrc, flasherNrcStr(lastNrc));
                return false;
            }
            if ((lastNrc == 0x31U || lastNrc == 0x13U) && probeLen > 16U) {
                const size_t rn16 = build23(probeAddr, 16U, c.addrB, c.sizeB, reqBuf_);
                const FlashReqResult r16 = doRequest(reqBuf_, rn16);
                if (r16 == FLASH_REQ_OK) {
                    probeLen = 16U;
                    r        = r16;
                    lastR    = r16;
                }
            }
        }
        uint8_t echoB = 0U;
        if (r == FLASH_REQ_OK && matchEcho(probeAddr, probeLen, c.addrB, echoB)) {
            out.addrBytes     = c.addrB;
            out.sizeBytes     = c.sizeB;
            out.chunkBytes    = isCim ? 16U : ((probeLen >= 0x40U) ? 0x40U : 16U);
            out.echoAddrBytes = echoB;

            // Disambiguate {3,2} vs {4,1} when probeAddr == 0 and the ECU omitted an address echo.
            if (probeAddr == 0UL && echoB == 0U && c.addrB == 3U && c.sizeB == 2U) {
                const size_t rn2 = build23(probeLen, probeLen, 3U, 2U, reqBuf_);
                const FlashReqResult r2 = doRequest(reqBuf_, rn2);
                uint8_t echo2 = 0U;
                if (!(r2 == FLASH_REQ_OK && matchEcho(probeLen, probeLen, 3U, echo2))) {
                    const size_t rn41 = build23(probeLen, probeLen, 4U, 1U, reqBuf_);
                    const FlashReqResult r41 = doRequest(reqBuf_, rn41);
                    if (r41 == FLASH_REQ_OK && matchEcho(probeLen, probeLen, 4U, echo2)) {
                        out.addrBytes     = 4U;
                        out.sizeBytes     = 1U;
                        out.echoAddrBytes = echo2;
                    }
                }
            }

            if (!isCim && out.chunkBytes < 0x40U) {
                const size_t rn64 = build23(probeAddr, 0x40U, out.addrBytes, out.sizeBytes, reqBuf_);
                const FlashReqResult r64 = doRequest(reqBuf_, rn64);
                uint8_t echo64 = 0U;
                if (r64 == FLASH_REQ_OK && matchEcho(probeAddr, 0x40U, out.addrBytes, echo64) &&
                    echo64 == out.echoAddrBytes) {
                    out.chunkBytes = 0x40U;
                }
            }
            // On 500 kbps P-Bus (e.g. Trionic 8 1 MB read), upgrade to 128-byte $23 blocks if accepted.
            if (!isCim && out.chunkBytes == 0x40U && flasherBusIdFromName(m_.transport.bus) == ICM_BUS_PBUS) {
                const size_t rn128 = build23(probeAddr, 0x80U, out.addrBytes, out.sizeBytes, reqBuf_);
                const FlashReqResult r128 = doRequest(reqBuf_, rn128);
                uint8_t echo128 = 0U;
                if (r128 == FLASH_REQ_OK && matchEcho(probeAddr, 0x80U, out.addrBytes, echo128) &&
                    echo128 == out.echoAddrBytes) {
                    out.chunkBytes = 0x80U;
                }
            }
            log_.log("$23 DIALECT @0x%06lX: addr=%uB size=%uB echo=%uB chunk=%uB",
                     static_cast<unsigned long>(probeAddr),
                     static_cast<unsigned>(out.addrBytes), static_cast<unsigned>(out.sizeBytes),
                     static_cast<unsigned>(out.echoAddrBytes), static_cast<unsigned>(out.chunkBytes));
            return true;
        }
    }

    char tmp[84];
    if (lastR == FLASH_REQ_NRC || lastNrc != 0U) {
        snprintf(tmp, sizeof(tmp), "$23 @0x%06lX NRC 0x%02X %s",
                 static_cast<unsigned long>(probeAddr), lastNrc, flasherNrcStr(lastNrc));
    } else {
        snprintf(tmp, sizeof(tmp), "$23 @0x%06lX %s",
                 static_cast<unsigned long>(probeAddr), flasherReqResultStr(lastR));
    }
    errOut = tmp;
    return false;
}

bool GmlanFlashEngine::readMemoryWindow23Ex(uint32_t addr, uint8_t* out, size_t len,
                                            const Rm23Dialect& dialect,
                                            uint32_t progBase, uint32_t progTotal,
                                            String& errOut, size_t* partialBytesOut) {
    if (partialBytesOut) *partialBytesOut = 0U;
    if (!out || len == 0U) { errOut = "empty $23 read window"; return false; }
    const uint16_t maxBlk = dialect.chunkBytes ? dialect.chunkBytes : 0x40U;
    const uint32_t addrMask = (dialect.addrBytes >= 4U) ? 0xFFFFFFFFUL
                                                        : ((1UL << (dialect.addrBytes * 8U)) - 1UL);
    const uint32_t p3ReadMs = (flasherBusIdFromName(m_.transport.bus) == ICM_BUS_IBUS) ? 18UL : 10UL;
    size_t off = 0U;
    uint32_t blk = 0UL;
    const uint32_t t0 = millis();
    while (off < len) {
        if (abortRequested()) {
            if (partialBytesOut) *partialBytesOut = off;
            errOut = "aborted by user";
            return false;
        }
        if (off > 0U) {
            sleepWithKeepAlive(p3ReadMs);
            if (abortRequested()) {
                if (partialBytesOut) *partialBytesOut = off;
                errOut = "aborted by user";
                return false;
            }
        }
        const uint16_t chunk = static_cast<uint16_t>((len - off) > maxBlk ? maxBlk : (len - off));
        const uint32_t curAddr = addr + static_cast<uint32_t>(off);
        reqBuf_[0] = kSidReadMemoryByAddr;
        putBe(&reqBuf_[1], curAddr, dialect.addrBytes);
        putBe(&reqBuf_[1U + dialect.addrBytes], chunk, dialect.sizeBytes);
        const size_t reqN = 1U + dialect.addrBytes + dialect.sizeBytes;

        FlashReqResult r = doRequest(reqBuf_, reqN);
        if (r == FLASH_REQ_TIMEOUT && !abortRequested()) {
            log_.log("$23 @0x%06lX transient TIMEOUT - retry 1/1 after 30 ms",
                     static_cast<unsigned long>(curAddr));
            sleepWithKeepAlive(30U);
            if (!abortRequested()) {
                r = doRequest(reqBuf_, reqN);
            }
        }
        if (r != FLASH_REQ_OK) {
            if (partialBytesOut) *partialBytesOut = off;
            char tmp[84];
            if (r == FLASH_REQ_NRC) {
                snprintf(tmp, sizeof(tmp), "$23 @0x%06lX NRC 0x%02X %s",
                         static_cast<unsigned long>(curAddr), tp_.lastNrc(), flasherNrcStr(tp_.lastNrc()));
            } else {
                snprintf(tmp, sizeof(tmp), "$23 @0x%06lX %s",
                         static_cast<unsigned long>(curAddr), flasherReqResultStr(r));
            }
            errOut = tmp;
            return false;
        }
        const size_t expectLen = 1U + dialect.echoAddrBytes + chunk;
        if (respLen_ != expectLen || respBuf_[0] != 0x63U ||
            (dialect.echoAddrBytes > 0U &&
             getBe(respBuf_ + 1U, dialect.echoAddrBytes) != (curAddr & addrMask))) {
            if (partialBytesOut) *partialBytesOut = off;
            char tmp[84];
            snprintf(tmp, sizeof(tmp), "$23 @0x%06lX unexpected reply (len=%u)",
                     static_cast<unsigned long>(curAddr), static_cast<unsigned>(respLen_));
            errOut = tmp;
            return false;
        }
        memcpy(out + off, respBuf_ + 1U + dialect.echoAddrBytes, chunk);
        off += chunk;
        blk++;
        if (progTotal > 0UL) {
            setProgress(progBase + static_cast<uint32_t>(off), progTotal);
        }
        if ((off & 0xFFFFU) == 0U && len >= 0x20000U) {
            log_.log("$23 READ %lu / %lu KB (%lu s)",
                     static_cast<unsigned long>((progBase + off) / 1024UL),
                     static_cast<unsigned long>(progTotal ? (progTotal / 1024UL) : (len / 1024UL)),
                     static_cast<unsigned long>((millis() - t0) / 1000UL));
        }
        waitHook(this);
    }
    if (partialBytesOut) *partialBytesOut = off;
    (void)blk;
    return true;
}

bool GmlanFlashEngine::streamDownloadToSd(const char* dir, const char* stem, uint32_t addr, uint32_t size,
                                          const Rm23Dialect& dialect, char* outPath, size_t outCap,
                                          uint32_t& crcOut, String& errOut) {
    crcOut = 0UL;
    if (!flasherEnsureDirs()) { errOut = "SD card not mounted"; return false; }
    constexpr size_t kStreamWindow = 32768U;
    uint8_t* win = static_cast<uint8_t*>(heap_caps_malloc(kStreamWindow, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    if (!win) win = static_cast<uint8_t*>(heap_caps_malloc(kStreamWindow, MALLOC_CAP_8BIT));
    if (!win) { errOut = "out of memory for stream buffer"; return false; }

    snprintf(outPath, outCap, "%s/%s.bin", dir, stem);
    {
        Spi2Guard guard(true);
        for (uint8_t i = 1U; SD.exists(outPath) && i < 100U; i++) {
            snprintf(outPath, outCap, "%s/%s_%02u.bin", dir, stem, static_cast<unsigned>(i));
        }
    }
    File f;
    {
        Spi2Guard guard(true);
        f = SD.open(outPath, FILE_WRITE);
    }
    if (!f) {
        heap_caps_free(win);
        errOut = "SD open failed";
        return false;
    }

    bool ok = true;
    uint32_t done = 0UL;
    while (done < size && ok) {
        const uint32_t take = (size - done) > kStreamWindow ? static_cast<uint32_t>(kStreamWindow) : (size - done);
        if (!readMemoryWindow23Ex(addr + done, win, take, dialect, done, size, errOut)) {
            ok = false;
            break;
        }
        crcOut = flasherCrc32Update(crcOut, win, take);
        for (uint32_t w = 0UL; w < take && ok;) {
            const uint32_t c = (take - w) > FLASHER_SD_READ_CHUNK ? FLASHER_SD_READ_CHUNK : (take - w);
            size_t wr = 0U;
            {
                Spi2Guard guard(true);
                wr = f.write(win + w, c);
            }
            if (wr != c) { errOut = "SD write failed"; ok = false; break; }
            w += c;
            waitHook(this);
        }
        done += take;
    }
    {
        Spi2Guard guard(true);
        f.close();
        if (!ok && SD.exists(outPath)) SD.remove(outPath);
    }
    heap_caps_free(win);
    return ok;
}

bool GmlanFlashEngine::dumpCimVirtualized23(const char* targetDir) {
    // Public ICM67 CIM $23 ROM backup: reads only the 64 KB virtualized ROM window (0x800000..0x80FFFF)
    // in 16-byte chunks [23 A2 A1 A0 00 10].
    constexpr uint32_t kCimRomAddr = 0x800000UL;
    constexpr uint32_t kCimRomSize = 0x010000UL; // 65,536 B

    const Rm23Dialect cimDialect{3U, 2U, 16U, 3U};
    const bool isBackupDir = (targetDir && strcmp(targetDir, FLASHER_BACKUP_DIR) == 0);
    const char* outDir = (targetDir && targetDir[0]) ? targetDir : FLASHER_DUMP_DIR;

    uint8_t* romBuf = static_cast<uint8_t*>(heap_caps_malloc(kCimRomSize, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    if (!romBuf) romBuf = static_cast<uint8_t*>(heap_caps_malloc(kCimRomSize, MALLOC_CAP_8BIT));
    if (!romBuf) {
        closeBus();
        log_.flush();
        return fail("PSRAM alloc failed for CIM $23 ROM reader");
    }

    String romErr;
    setState(FES_READ_MEMORY, "Reading CIM ROM 64KB ($23)");
    setStatus("Reading 0x%06lX (64 KB, 16B chunks)...", static_cast<unsigned long>(kCimRomAddr));
    setProgress(0UL, kCimRomSize);
    const bool hasRom = readMemoryWindow23Ex(kCimRomAddr, romBuf, kCimRomSize, cimDialect, 0UL, kCimRomSize, romErr);
    closeBus();
    log_.flush();

    if (!hasRom) {
        heap_caps_free(romBuf);
        return fail("%s", romErr.c_str());
    }

    setState(FES_SAVE_DUMP, isBackupDir ? "Saving backup to SD" : "Saving dump to SD");
    char romStem[84];
    formatDownloadStem(romStem, sizeof(romStem), isBackupDir ? "800000" : nullptr);
    char romPath[FLASHER_PATH_LEN]{};
    const uint32_t romCrc = flasherCrc32(romBuf, kCimRomSize);
    const bool savedRom = saveDumpBufferToSd(outDir, romStem, romBuf, kCimRomSize, romPath, sizeof(romPath));
    heap_caps_free(romBuf);

    if (!savedRom) {
        return fail("SD write failed (%s)", outDir);
    }

    portENTER_CRITICAL(&mux_);
    strncpy(snap_.outputPath, romPath, sizeof(snap_.outputPath) - 1U);
    portEXIT_CRITICAL(&mux_);
    setStatus("Saved %s (%lu B @0x%06lX, CRC %08lX)", romPath,
              static_cast<unsigned long>(kCimRomSize), static_cast<unsigned long>(kCimRomAddr),
              static_cast<unsigned long>(romCrc));
    return true;
}

bool GmlanFlashEngine::runDownload() {
    // Release any preloaded package images so full 8 MB PSRAM headroom is free for 1 MB T8 dumps.
    flasherPkgManager().releaseBuffers();

    if (!stepOpenBus(true)) return false;
    if (!stepIdent(true)) return false;

    log_.log("DOWNLOAD FIRMWARE: Non-destructive $1A/$27/$23 dump -> %s ($A5 & RAM loader STRICTLY OFF)",
             FLASHER_DUMP_DIR);
    (void)queryProgrammedState(false);
    if (!stepSecurity(true)) return false;

    const bool isT8Ecm = (strcasecmp(m_.module, "ECM") == 0 && m_.transport.txId == 0x7E0U);
    const bool isTcm   = (strcasecmp(m_.module, "TCM") == 0 &&
                          (m_.transport.txId == 0x7E1U || m_.transport.txId == 0x7E2U));
    const bool isCim   = (strcasecmp(m_.module, "CIM") == 0);

        // ---- 0. CIM virtualized 64 KB ROM $23 reader (0x800000) ----
    if (isCim) {
        return dumpCimVirtualized23(FLASHER_DUMP_DIR);
    }

    char stem[84];
    formatDownloadStem(stem, sizeof(stem));
    char outPath[FLASHER_PATH_LEN]{};
    String readErr;

    // ---- 1. Trionic 8 (1 MB), AF40 SH7055 TCM (full 512 KB 0x000000-0x07FFFF), or manifest download_regions[] ----
    if (isT8Ecm || isTcm || m_.dlRegionCount > 0U) {
        const uint32_t base = (m_.dlRegionCount > 0U) ? m_.dlRegions[0].addr : 0x000000UL;
        const uint32_t size = (m_.dlRegionCount > 0U) ? m_.dlRegions[0].size : (isTcm ? 0x080000UL : 0x100000UL);
        Rm23Dialect dialect{};
        if (!probeRm23Dialect(base, 0x40U, dialect, readErr)) {
            closeBus();
            log_.flush();
            return fail("Download probe failed: %s", readErr.c_str());
        }
        setState(FES_READ_MEMORY,
                 isT8Ecm ? "Reading T8 1MB ($23)" : (isTcm ? "Reading TCM 512KB ($23)" : "Downloading flash ($23)"));
        setStatus("Reading 0x%06lX (%lu KB)...", static_cast<unsigned long>(base),
                  static_cast<unsigned long>(size / 1024UL));
        setProgress(0UL, size);

        uint8_t* dump = static_cast<uint8_t*>(heap_caps_malloc(size, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
        uint32_t crc  = 0UL;
        bool saved    = false;
        if (dump) {
            const bool ok = readMemoryWindow23Ex(base, dump, size, dialect, 0UL, size, readErr);
            closeBus();
            log_.flush();
            if (!ok) {
                heap_caps_free(dump);
                return fail("%s", readErr.c_str());
            }
            setState(FES_SAVE_DUMP, "Saving firmware to SD");
            crc   = flasherCrc32(dump, size);
            saved = saveDumpBufferToSd(FLASHER_DUMP_DIR, stem, dump, size, outPath, sizeof(outPath));
            heap_caps_free(dump);
            if (!saved) return fail("SD write failed (%s)", FLASHER_DUMP_DIR);
        } else {
            // Streaming fallback (32 KB PSRAM window)
            saved = streamDownloadToSd(FLASHER_DUMP_DIR, stem, base, size, dialect,
                                       outPath, sizeof(outPath), crc, readErr);
            closeBus();
            log_.flush();
            if (!saved) return fail("%s", readErr.c_str());
        }
        portENTER_CRITICAL(&mux_);
        strncpy(snap_.outputPath, outPath, sizeof(snap_.outputPath) - 1U);
        portEXIT_CRITICAL(&mux_);
        log_.log("DOWNLOAD SAVED %s (%lu bytes @0x%06lX, crc32 0x%08lX, HW=%lu Cal=%lu)",
                 outPath, static_cast<unsigned long>(size), static_cast<unsigned long>(base),
                 static_cast<unsigned long>(crc),
                 static_cast<unsigned long>(liveEndModelPn_), static_cast<unsigned long>(liveCalPn_));
        setStatus("Saved %s (%lu KB, CRC %08lX)", outPath,
                  static_cast<unsigned long>(size / 1024UL), static_cast<unsigned long>(crc));
        return true;
    }

    // ---- 2. Universal $23 Dumper (all other P-Bus / I-Bus modules) ----
    Rm23Dialect dialect{};
    uint8_t* dump = nullptr;
    uint32_t dumpSize = 0UL;
    uint32_t dumpAddr = 0UL;
    bool     gotDump  = false;
    bool     rm23Unsupported = false;

    // 2a. Probe declared manifest segments[] / app flash & calibration windows first.
    if (m_.segCount > 0U && probeRm23Dialect(m_.segs[0].addr, 0x40U, dialect, readErr, &rm23Unsupported)) {
        uint32_t minAddr = m_.segs[0].addr;
        uint32_t maxEnd  = m_.segs[0].addr + m_.segs[0].size;
        uint32_t sumBytes = 0UL;
        for (uint8_t i = 0U; i < m_.segCount; i++) {
            if (m_.segs[i].addr < minAddr) minAddr = m_.segs[i].addr;
            if (m_.segs[i].addr + m_.segs[i].size > maxEnd) maxEnd = m_.segs[i].addr + m_.segs[i].size;
            sumBytes += m_.segs[i].size;
        }
        const bool flatSpan = (maxEnd > minAddr) && ((maxEnd - minAddr) <= 0x080000UL);
        dumpSize = flatSpan ? (maxEnd - minAddr) : sumBytes;
        dumpAddr = minAddr;
        dump = static_cast<uint8_t*>(heap_caps_malloc(dumpSize, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
        if (!dump) return fail("PSRAM alloc %lu failed", static_cast<unsigned long>(dumpSize));
        memset(dump, 0xFF, dumpSize);

        setState(FES_READ_MEMORY, "Downloading segments ($23)");
        setProgress(0UL, sumBytes);
        uint32_t doneBytes = 0UL;
        uint32_t packOff   = 0UL;
        gotDump = true;
        for (uint8_t i = 0U; i < m_.segCount; i++) {
            const FlashSegmentSpec& s = m_.segs[i];
            uint8_t* dst = flatSpan ? (dump + (s.addr - minAddr)) : (dump + packOff);
            if (!readMemoryWindow23Ex(s.addr, dst, s.size, dialect, doneBytes, sumBytes, readErr)) {
                if (tp_.lastNrc() == 0x11U || tp_.lastNrc() == 0x7FU) rm23Unsupported = true;
                gotDump = false;
                break;
            }
            log_.log("DOWNLOAD seg[%u/%u] @0x%06lX (%lu B) -> file+0x%06lX crc=0x%08lX",
                     static_cast<unsigned>(i + 1U), static_cast<unsigned>(m_.segCount),
                     static_cast<unsigned long>(s.addr), static_cast<unsigned long>(s.size),
                     static_cast<unsigned long>(flatSpan ? (s.addr - minAddr) : packOff),
                     static_cast<unsigned long>(flasherCrc32(dst, s.size)));
            doneBytes += s.size;
            packOff   += s.size;
        }
        if (!gotDump) {
            heap_caps_free(dump);
            dump = nullptr;
        }
    } else if (!rm23Unsupported && m_.app.present && probeRm23Dialect(m_.app.addr, 0x40U, dialect, readErr, &rm23Unsupported)) {
        dumpAddr = m_.app.addr;
        dumpSize = m_.app.size;
        dump = static_cast<uint8_t*>(heap_caps_malloc(dumpSize, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
        if (!dump) return fail("PSRAM alloc %lu failed", static_cast<unsigned long>(dumpSize));
        setState(FES_READ_MEMORY, "Downloading flash ($23)");
        setProgress(0UL, dumpSize);
        gotDump = readMemoryWindow23Ex(dumpAddr, dump, dumpSize, dialect, 0UL, dumpSize, readErr);
        if (!gotDump) {
            if (tp_.lastNrc() == 0x11U || tp_.lastNrc() == 0x7FU) rm23Unsupported = true;
            heap_caps_free(dump);
            dump = nullptr;
        }
    }

    // 2b. If normal-mode $23 restricts flash addresses (and SID $23 is supported), probe accessible RAM / EEPROM windows.
    if (!gotDump && !rm23Unsupported) {
        uint32_t cands[16];
        uint8_t  nC = 0U;
        auto addCand = [&](uint32_t a) {
            for (uint8_t k = 0U; k < nC; k++) { if (cands[k] == a) return; }
            if (nC < 16U) cands[nC++] = a;
        };
        if (m_.protocol.hasBootloaderDump) addCand(m_.protocol.bootloaderDumpAddr);
        if (m_.hasLoader)                  addCand(m_.loader.addr);
        static const uint32_t kStdWindows[] = {
            0x200000UL, 0x100400UL, 0x00F000UL, 0x004000UL, 0x003000UL, 0x002000UL,
            0x001000UL, 0x000A00UL, 0x000800UL, 0x000500UL, 0x000400UL, 0x000200UL,
            0x000100UL, 0x000000UL
        };
        for (uint32_t w : kStdWindows) addCand(w);

        constexpr uint32_t kMaxProbeDump = 65536UL;
        for (uint8_t i = 0U; i < nC && !gotDump; i++) {
            if (abortRequested()) { readErr = "aborted by user"; break; }
            if (!probeRm23Dialect(cands[i], 0x40U, dialect, readErr, &rm23Unsupported)) {
                if (rm23Unsupported) break;
                continue;
            }
            // Probe readable window size by reading until boundary NRC 0x31 (up to 64 KB).
            dump = static_cast<uint8_t*>(heap_caps_malloc(kMaxProbeDump, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
            if (!dump) return fail("PSRAM alloc failed");
            setState(FES_READ_MEMORY, "Dumping $23 memory");
            setStatus("Dumping accessible $23 window @0x%06lX...", static_cast<unsigned long>(cands[i]));
            setProgress(0UL, kMaxProbeDump);
            size_t gotBytes = 0U;
            String winErr;
            const bool fullOk = readMemoryWindow23Ex(cands[i], dump, kMaxProbeDump, dialect,
                                                     0UL, kMaxProbeDump, winErr, &gotBytes);
            if (abortRequested()) {
                heap_caps_free(dump);
                dump = nullptr;
                readErr = "aborted by user";
                break;
            }
            if (fullOk || gotBytes >= 0x40U) {
                dumpAddr = cands[i];
                dumpSize = static_cast<uint32_t>(gotBytes);
                gotDump  = true;
                setProgress(dumpSize, dumpSize);
                log_.log("DOWNLOAD $23 window @0x%06lX captured %lu bytes (stop: %s)",
                         static_cast<unsigned long>(dumpAddr), static_cast<unsigned long>(dumpSize),
                         fullOk ? "64KB cap" : winErr.c_str());
            } else {
                heap_caps_free(dump);
                dump = nullptr;
            }
        }
    }

    closeBus();
    log_.flush();
    if (!gotDump || !dump || dumpSize == 0UL) {
        heap_caps_free(dump);
        return fail("No accessible $23 window (%s)", readErr.c_str());
    }

    setState(FES_SAVE_DUMP, "Saving firmware to SD");
    const uint32_t crc = flasherCrc32(dump, dumpSize);
    const bool saved = saveDumpBufferToSd(FLASHER_DUMP_DIR, stem, dump, dumpSize, outPath, sizeof(outPath));
    heap_caps_free(dump);
    if (!saved) return fail("SD write failed (%s)", FLASHER_DUMP_DIR);

    portENTER_CRITICAL(&mux_);
    strncpy(snap_.outputPath, outPath, sizeof(snap_.outputPath) - 1U);
    portEXIT_CRITICAL(&mux_);
    log_.log("DOWNLOAD SAVED %s (%lu bytes @0x%06lX, crc32 0x%08lX, HW=%lu Cal=%lu)",
             outPath, static_cast<unsigned long>(dumpSize), static_cast<unsigned long>(dumpAddr),
             static_cast<unsigned long>(crc),
             static_cast<unsigned long>(liveEndModelPn_), static_cast<unsigned long>(liveCalPn_));
    setStatus("Saved %s (%lu B @0x%06lX, CRC %08lX)", outPath,
              static_cast<unsigned long>(dumpSize), static_cast<unsigned long>(dumpAddr),
              static_cast<unsigned long>(crc));
    return true;
}

bool GmlanFlashEngine::runReadBackup() {
    uint32_t addr = m_.protocol.bootloaderDumpAddr;
    uint32_t size = m_.protocol.bootloaderDumpSize;
    if (!stepOpenBus(true)) return false;
    if (!stepIdent(true)) return false;

    log_.log("BACKUP SAFE-MODE: Passive read-only ($1A/$A2/$27/$23) - $A5 programming mode & loader.bin NEVER used");
    const uint32_t targetPn = parseNumericPartStem(m_.partNumber);
    if (targetPn != 0UL && (hasLiveEndModelPn_ || hasLiveCalPn_) &&
        liveEndModelPn_ != targetPn && liveCalPn_ != targetPn) {
        log_.log("BACKUP NOTE: Live ECU PN (EndModel=%lu Cal=%lu) differs from package '%s' - non-destructive READ_BACKUP permitted",
                 static_cast<unsigned long>(liveEndModelPn_),
                 static_cast<unsigned long>(liveCalPn_),
                 m_.partNumber);
    }

    if (!queryProgrammedState(false)) return false;
    if (!stepSecurity(true)) return false;

    if (strcasecmp(m_.module, "CIM") == 0) {
        return dumpCimVirtualized23(FLASHER_BACKUP_DIR);
    }

    uint8_t* dump = static_cast<uint8_t*>(heap_caps_malloc(size, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    if (!dump) return fail("PSRAM alloc %lu for dump failed", static_cast<unsigned long>(size));

    setState(FES_READ_MEMORY, "Reading memory ($23)");
    setProgress(0, size);
    String readErr;
    bool ok = readMemoryWindow23(addr, dump, size, true, readErr);
    if (!ok && (tp_.lastNrc() == 0x11U || tp_.lastNrc() == 0x7FU)) {
        log_.log("$23 BAILOUT @0x%06lX: NRC 0x%02X (%s) - stopping $23 backup immediately",
                 static_cast<unsigned long>(addr), tp_.lastNrc(), flasherNrcStr(tp_.lastNrc()));
        closeBus();
        log_.flush();
        heap_caps_free(dump);
        return fail("%s", readErr.c_str());
    }
    if (!ok) {
        fail("%s", readErr.c_str());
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
        char modTok[20];
        sanitizeFileToken(m_.module[0] ? m_.module : m_.id, modTok, sizeof(modTok));

        char stem[84];
        if (hasLiveEndModelPn_ && hasLiveCalPn_) {
            snprintf(stem, sizeof(stem), "%s_%lu_%lu_%06lX",
                     modTok,
                     static_cast<unsigned long>(liveEndModelPn_),
                     static_cast<unsigned long>(liveCalPn_),
                     static_cast<unsigned long>(addr));
        } else if (hasLiveCalPn_ || hasLiveEndModelPn_) {
            const uint32_t pn = hasLiveCalPn_ ? liveCalPn_ : liveEndModelPn_;
            snprintf(stem, sizeof(stem), "%s_%lu_%06lX",
                     modTok, static_cast<unsigned long>(pn), static_cast<unsigned long>(addr));
        } else {
            char idTok[36];
            sanitizeFileToken(m_.id, idTok, sizeof(idTok));
            snprintf(stem, sizeof(stem), "%s_%06lX_backup", idTok, static_cast<unsigned long>(addr));
        }
        snprintf(path, sizeof(path), "%s/%s.bin", FLASHER_BACKUP_DIR, stem);
        {
            Spi2Guard guard(true);
            for (uint8_t i = 1; SD.exists(path) && i < 100U; i++) {   // never overwrite an older backup
                snprintf(path, sizeof(path), "%s/%s_%02u.bin", FLASHER_BACKUP_DIR, stem, static_cast<unsigned>(i));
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
    if (!saved) return fail("SD write failed (%s)", FLASHER_BACKUP_DIR);
    portENTER_CRITICAL(&mux_);
    strncpy(snap_.outputPath, path, sizeof(snap_.outputPath) - 1U);
    portEXIT_CRITICAL(&mux_);
    log_.log("DUMP saved %s (%lu bytes @0x%06lX, crc32 0x%08lX, EndModelPN=%lu CalPN=%lu)",
             path, static_cast<unsigned long>(size), static_cast<unsigned long>(addr),
             static_cast<unsigned long>(crc),
             static_cast<unsigned long>(liveEndModelPn_), static_cast<unsigned long>(liveCalPn_));
    setStatus("Saved %s (%luB, CRC %08lX)", path, static_cast<unsigned long>(size), static_cast<unsigned long>(crc));
    return true;
}

bool GmlanFlashEngine::runDryRun() {
    if (!m_.previewOnly) {
        if (!stepPreload()) return false;
    } else {
        setState(FES_PRELOAD, "Preview-only package");
        log_.log("DRYRUN: preview-only package '%s' - skipping image preload, verifying $1A + $27 only", m_.id);
    }
    if (!stepOpenBus(true)) return false;
    if (!stepIdent(true)) return false;
    String sec;
    const bool secOk = flasherSecuritySpecReady(m_.security, sec);
    if (!secOk) {
        // No provider/key configured: probe requestSeed ONLY so no wrong key attempt is ever sent.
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
                    closeBus();
                    setStatus("READY: package OK, %s", probe.c_str());
                    return true;
                }
            }
        }
        closeBus();
        return fail("NOT READY - %s", sec.c_str());
    }

    // Full non-destructive VERIFY: unlock $27 with real key and verify live ECU PN + $23 byte signatures!
    if ((strcasecmp(m_.security.order, "POST_A5") != 0 || isTcmSh7055Profile() || isHcs12GbfStreamProfile()) &&
        !stepSecurity(true)) {
        return false;
    }
    bool allAlreadyPatched = false;
    if (!stepVerifyTargetAndSignatures(true, allAlreadyPatched)) return false;
    closeBus();
    if (m_.previewOnly) {
        setStatus("PREVIEW OK: ECU 0x%03lX $1A/$27 verified (flash locked)",
                  static_cast<unsigned long>(m_.transport.txId));
    } else if (allAlreadyPatched && m_.patchSigCount > 0U) {
        setStatus("VERIFIED: ECU PN matches & target patch already applied");
    } else if (m_.patchSigCount > 0U) {
        setStatus("READY: ECU PN & %u pre-patch signature(s) verified", static_cast<unsigned>(m_.patchSigCount));
    } else {
        setStatus("READY: package OK, ECU 0x%03lX verified, %s",
                  static_cast<unsigned long>(m_.transport.txId), sec.c_str());
    }
    log_.log("DRYRUN/VERIFY READY (no $A5 / $34 sent)");
    return true;
}

bool GmlanFlashEngine::runPatch() {
    if (m_.patchSigCount == 0U) return fail("manifest defines no patch_signatures");
    if (m_.hasLoader && !stepPreload(true)) return false;
    if (!stepOpenBus(true)) return false;
    if (!stepIdent(true)) return false;
    if (strcasecmp(m_.security.order, "POST_A5") != 0 && !stepSecurity(true)) return false;

    bool allAlreadyPatched = false;
    if (!stepVerifyTargetAndSignatures(true, allAlreadyPatched)) return false;
    if (allAlreadyPatched) {
        closeBus();
        log_.log("PATCH SKIPPED: all %u target signatures already match patched bytes on live ECU",
                 static_cast<unsigned>(m_.patchSigCount));
        setStatus("Already patched: all %u signature(s) verified on ECU", static_cast<unsigned>(m_.patchSigCount));
        return true;
    }

    // Validate all patch addresses lie strictly within m_.app range before reading full live buffer.
    for (uint8_t i = 0U; i < m_.patchSigCount; i++) {
        const FlashPatchSig& sig = m_.patchSigs[i];
        if (sig.addr < m_.app.addr || (sig.addr + sig.len) > (m_.app.addr + m_.app.size)) {
            return fail("patch_signatures[%s] @0x%06lX outside app range 0x%06lX..0x%06lX",
                        sig.name, static_cast<unsigned long>(sig.addr),
                        static_cast<unsigned long>(m_.app.addr),
                        static_cast<unsigned long>(m_.app.addr + m_.app.size));
        }
    }

    uint8_t* liveApp = static_cast<uint8_t*>(heap_caps_malloc(m_.app.size, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    if (!liveApp) return fail("PSRAM alloc %lu for live patch buffer failed", static_cast<unsigned long>(m_.app.size));

    setState(FES_READ_MEMORY, "Reading live image ($23)");
    setProgress(0, m_.app.size);
    String err;
    if (!readMemoryWindow23(m_.app.addr, liveApp, m_.app.size, true, err)) {
        heap_caps_free(liveApp);
        return fail("live read failed: %s", err.c_str());
    }
    if (!FlashPackageManager::verifyInternalChecksum(m_.app.internalCrc, liveApp, m_.app.size, err)) {
        heap_caps_free(liveApp);
        return fail("live ECU checksum invalid before patch: %s", err.c_str());
    }

    // Re-verify expected signatures inside the full live buffer, then apply patch bytes.
    for (uint8_t i = 0U; i < m_.patchSigCount; i++) {
        const FlashPatchSig& sig = m_.patchSigs[i];
        const uint32_t off = sig.addr - m_.app.addr;
        if (memcmp(liveApp + off, sig.expected, sig.len) != 0) {
            logSignatureHexDiff(sig, liveApp + off, sig.expected);
            heap_caps_free(liveApp);
            return fail("live buffer signature mismatch @0x%06lX (%s)",
                        static_cast<unsigned long>(sig.addr), sig.name);
        }
    }
    for (uint8_t i = 0U; i < m_.patchSigCount; i++) {
        const FlashPatchSig& sig = m_.patchSigs[i];
        const uint32_t off = sig.addr - m_.app.addr;
        memcpy(liveApp + off, sig.patched, sig.len);
        log_.log("PATCH APPLIED [%s] @0x%06lX (%u bytes)",
                 sig.name, static_cast<unsigned long>(sig.addr), static_cast<unsigned>(sig.len));
    }
    if (!FlashPackageManager::updateInternalChecksum(m_.app.internalCrc, liveApp, m_.app.size, err)) {
        heap_caps_free(liveApp);
        return fail("patched image checksum update failed: %s", err.c_str());
    }
    log_.log("PATCH BUFFER READY: %lu bytes, new CRC32=0x%08lX",
             static_cast<unsigned long>(m_.app.size),
             static_cast<unsigned long>(flasherCrc32(liveApp, m_.app.size)));

    FlashPackageManager& pm = flasherPkgManager();
    progressBase_ = 0;
    setProgress(0, (m_.hasLoader ? m_.loader.size : 0U) + m_.app.size);

    bool flashOk = stepDisableComm() &&
                   stepProgrammingMode() &&
                   (!m_.hasLoader || stepDownload(m_.loader, pm.loaderBuf(), true)) &&
                   stepDownload(m_.app, liveApp, false) &&
                   stepFinalize() &&
                   stepVerifyPostWrite();
    heap_caps_free(liveApp);
    if (!flashOk) return false;
    invalidateIdent(flasherBusIdFromName(m_.transport.bus), static_cast<uint16_t>(m_.transport.txId));
    closeBus();
    setStatus("Patched & verified OK: %u region(s), %lu bytes",
              static_cast<unsigned>(m_.patchSigCount), static_cast<unsigned long>(progressBase_));
    return true;
}

bool GmlanFlashEngine::runProgram() {
    if (m_.previewOnly || !m_.programSupported) {
        return fail("REFUSED: package '%s' is preview-only", m_.id);
    }
    if (!stepPreload()) return false;
    FlashPackageManager& pm = flasherPkgManager();
    setProgress(0, flasherManifestFlashBytes(m_));
    if (!stepOpenBus(false)) return false;
    if (!stepIdent(true)) return false;
    if (flasherHwMismatch(m_, hasLiveEndModelPn_, liveEndModelPn_)) {
        return fail("REFUSED: ECU HW PN %lu incompatible with package",
                    static_cast<unsigned long>(liveEndModelPn_));
    }
    if (!stepDisableComm()) return false;
    if (strcasecmp(m_.security.order, "POST_A5") != 0 && !stepSecurity(true)) return false;   // PRE_A5 (default)
    bool allAlreadyPatched = false;
    if (!stepVerifyTargetAndSignatures(true, allAlreadyPatched)) return false;
    if (!stepProgrammingMode()) return false;
    if (m_.hasLoader && !stepDownload(m_.loader, pm.loaderBuf(), true)) return false;
    if (m_.segCount > 0U) {
        if (!stepDownloadSegments()) return false;
    } else {
        if (!stepDownload(m_.app, pm.appBuf(), false)) return false;
    }
    if (!stepFinalize()) return false;
    if (!stepVerifyPostWrite()) return false;
    invalidateIdent(flasherBusIdFromName(m_.transport.bus), static_cast<uint16_t>(m_.transport.txId));
    closeBus();
    char keep[sizeof(snap_.statusText)];
    portENTER_CRITICAL(&mux_);
    memcpy(keep, snap_.statusText, sizeof(keep));
    portEXIT_CRITICAL(&mux_);
    if (strncmp(keep, "Programmed OK", 13) != 0) {
        setStatus("Programmed & verified OK: %lu bytes in %lu s", static_cast<unsigned long>(progressBase_),
                  static_cast<unsigned long>((millis() - snap_.startedMs) / 1000UL));
    }
    return true;
}
