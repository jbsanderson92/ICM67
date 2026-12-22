// =============================================================================
// flasher_pkg.cpp - SD-card firmware package discovery, PSRAM preload & integrity
// =============================================================================
#include "flasher_pkg.h"

#include <ArduinoJson.h>
#include <FS.h>
#include <SD.h>
#include <esp_heap_caps.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>

#include "flasher_log.h"
#include "flasher_engine.h"
#include "flasher_security.h"
#include "../shared_state.h"   // Spi2Guard (SD shares SPI2 with the LCD)
#include "../sd_logger.h"      // sdEnsureMounted()

namespace {

// -----------------------------------------------------------------------------
// CRC tables (generated at compile time, live in flash .rodata)
// -----------------------------------------------------------------------------
struct Crc32Table {
    uint32_t t[256];
    constexpr Crc32Table() : t() {
        for (uint32_t i = 0; i < 256U; i++) {
            uint32_t c = i;
            for (int k = 0; k < 8; k++) c = (c & 1U) ? ((c >> 1) ^ 0xEDB88320UL) : (c >> 1);
            t[i] = c;
        }
    }
};

struct Crc16Mcrf4xxTable {
    uint16_t t[256];
    constexpr Crc16Mcrf4xxTable() : t() {
        for (uint32_t i = 0; i < 256U; i++) {
            uint16_t c = static_cast<uint16_t>(i);
            for (int k = 0; k < 8; k++) c = (c & 1U) ? static_cast<uint16_t>((c >> 1) ^ 0x8408U) : static_cast<uint16_t>(c >> 1);
            t[i] = c;
        }
    }
};

constexpr Crc32Table        kCrc32Table{};
constexpr Crc16Mcrf4xxTable kCrc16Table{};

// -----------------------------------------------------------------------------
// Small helpers
// -----------------------------------------------------------------------------
String fmt(const char* f, ...) __attribute__((format(printf, 1, 2)));
String fmt(const char* f, ...) {
    char tmp[192];
    va_list ap;
    va_start(ap, f);
    vsnprintf(tmp, sizeof(tmp), f, ap);
    va_end(ap);
    return String(tmp);
}

void copyBounded(char* dst, size_t cap, const char* src) {
    if (!dst || cap == 0U) return;
    if (!src) src = "";
    strncpy(dst, src, cap - 1U);
    dst[cap - 1U] = '\0';
}

bool isHexDigit(char c, uint32_t& v) {
    if (c >= '0' && c <= '9') { v = static_cast<uint32_t>(c - '0'); return true; }
    if (c >= 'a' && c <= 'f') { v = static_cast<uint32_t>(c - 'a' + 10); return true; }
    if (c >= 'A' && c <= 'F') { v = static_cast<uint32_t>(c - 'A' + 10); return true; }
    return false;
}

// Relative file path inside a package dir: no absolute paths, no "..", no
// backslashes / drive letters / wildcard chars, no empty segments.
bool isSafeRelPath(const char* p) {
    if (!p || !*p || p[0] == '/') return false;
    const size_t n = strlen(p);
    if (n >= FLASHER_FILENAME_LEN) return false;
    const char* seg = p;
    for (size_t i = 0; i <= n; i++) {
        const char c = p[i];
        if (c == '/' || c == '\0') {
            const size_t segLen = static_cast<size_t>(&p[i] - seg);
            if (segLen == 0U) return false;
            if (segLen == 1U && seg[0] == '.') return false;
            if (segLen == 2U && seg[0] == '.' && seg[1] == '.') return false;
            seg = &p[i + 1];
            continue;
        }
        if (static_cast<unsigned char>(c) < 0x20U || c == 0x7F) return false;
        if (strchr("\\:*?\"<>|", c) != nullptr) return false;
    }
    return true;
}

bool isNoneType(const char* t) {
    return t == nullptr || t[0] == '\0' || strcasecmp(t, FLASHER_ICRC_NONE) == 0;
}

bool isCim3BankType(const char* t) {
    return t != nullptr && strcasecmp(t, FLASHER_ICRC_CIM_3BANK) == 0;
}

void* psAlloc(size_t n) {
    return heap_caps_malloc(n, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
}

void* psCalloc(size_t cnt, size_t sz) {
    return heap_caps_calloc(cnt, sz, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
}

// Bounded, chunked SD read: each chunk holds the SPI2 bus only briefly.
bool readFileChunked(File& f, uint8_t* dst, size_t len) {
    size_t off = 0;
    while (off < len) {
        const size_t want = (len - off) > FLASHER_SD_READ_CHUNK ? FLASHER_SD_READ_CHUNK : (len - off);
        size_t got;
        {
            Spi2Guard guard(true);
            got = f.read(dst + off, want);
        }
        if (got != want) return false;
        off += got;
        yield();
    }
    return true;
}

void closeFileGuarded(File& f) {
    if (f) {
        Spi2Guard guard(true);
        f.close();
    }
}

// -----------------------------------------------------------------------------
// ArduinoJson glue (v7 preferred, v6 supported)
// -----------------------------------------------------------------------------
#if ARDUINOJSON_VERSION_MAJOR >= 7
struct FlasherSpiRamAllocator : ArduinoJson::Allocator {
    void* allocate(size_t size) override {
        void* p = heap_caps_malloc(size, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        return p ? p : heap_caps_malloc(size, MALLOC_CAP_8BIT);
    }
    void deallocate(void* ptr) override { heap_caps_free(ptr); }
    void* reallocate(void* ptr, size_t newSize) override {
        void* p = heap_caps_realloc(ptr, newSize, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        return p ? p : heap_caps_realloc(ptr, newSize, MALLOC_CAP_8BIT);
    }
};
FlasherSpiRamAllocator g_jsonAlloc;
#endif

bool jsonIsString(JsonVariantConst v) { return v.is<const char*>(); }

// String field. allowTruncate=true for display-only text (title/description...).
bool getStr(JsonVariantConst v, const char* name, char* dst, size_t cap,
            bool required, bool allowTruncate, const char* def, String& err) {
    if (v.isNull()) {
        if (required) { err = fmt("missing '%s'", name); return false; }
        copyBounded(dst, cap, def);
        return true;
    }
    if (!jsonIsString(v)) { err = fmt("'%s' must be a string", name); return false; }
    const char* s = v.as<const char*>();
    if (!s) s = "";
    if (required && s[0] == '\0') { err = fmt("'%s' is empty", name); return false; }
    if (!allowTruncate && strlen(s) >= cap) {
        err = fmt("'%s' too long (max %u chars)", name, static_cast<unsigned>(cap - 1U));
        return false;
    }
    copyBounded(dst, cap, s);
    return true;
}

// Unsigned field: JSON integer, "0x.." hex string or decimal string.
bool getU32(JsonVariantConst v, const char* name, uint32_t& out, bool required,
            uint32_t def, uint32_t minVal, uint32_t maxVal, String& err) {
    if (v.isNull()) {
        if (required) { err = fmt("missing '%s'", name); return false; }
        out = def;
        return true;
    }
    uint32_t val = 0;
    if (jsonIsString(v)) {
        if (!flasherParseU32(v.as<const char*>(), val)) {
            err = fmt("'%s' bad number \"%s\"", name, v.as<const char*>());
            return false;
        }
    } else if (v.is<bool>()) {
        err = fmt("'%s' must be a number", name);
        return false;
    } else if (v.is<uint32_t>()) {
        val = v.as<uint32_t>();
    } else {
        err = fmt("'%s' must be an unsigned integer or hex string", name);
        return false;
    }
    if (val < minVal || val > maxVal) {
        err = fmt("'%s' out of range (0x%lX not in 0x%lX..0x%lX)", name,
                  static_cast<unsigned long>(val), static_cast<unsigned long>(minVal),
                  static_cast<unsigned long>(maxVal));
        return false;
    }
    out = val;
    return true;
}

bool parseHexByteStr(const char* hexStr, uint8_t* out, size_t cap, uint8_t& lenOut, String& err) {
    lenOut = 0U;
    if (!hexStr || !*hexStr) { err = "empty hex byte string"; return false; }
    const char* p = hexStr;
    if (p[0] == '0' && (p[1] == 'x' || p[1] == 'X')) p += 2;
    size_t count = 0U;
    while (*p) {
        while (*p == ' ' || *p == '\t') p++;
        if (!*p) break;
        uint32_t hi = 0U, lo = 0U;
        if (!isHexDigit(p[0], hi) || !isHexDigit(p[1], lo)) {
            err = fmt("invalid hex byte string \"%s\"", hexStr);
            return false;
        }
        if (count >= cap) {
            err = fmt("hex byte string exceeds max %u bytes", static_cast<unsigned>(cap));
            return false;
        }
        out[count++] = static_cast<uint8_t>((hi << 4) | lo);
        p += 2;
    }
    if (count == 0U) { err = "empty hex byte string"; return false; }
    lenOut = static_cast<uint8_t>(count);
    return true;
}

bool getBool(JsonVariantConst v, const char* name, bool& out, bool def, String& err) {
    if (v.isNull()) { out = def; return true; }
    if (!v.is<bool>()) { err = fmt("'%s' must be true/false", name); return false; }
    out = v.as<bool>();
    return true;
}

bool parseFileSpec(JsonVariantConst v, const char* label, FlashFileSpec& f, String& err) {
    memset(&f, 0, sizeof(f));
    if (!v.is<JsonObjectConst>()) { err = fmt("files.%s must be an object", label); return false; }
    JsonObjectConst o = v.as<JsonObjectConst>();
    String e;
    if (!getStr(o["path"], "path", f.path, sizeof(f.path), true, false, "", e) ||
        !getU32(o["addr"], "addr", f.addr, true, 0, 0, 0xFFFFFFFFUL, e) ||
        !getU32(o["size"], "size", f.size, true, 0, 1, FLASHER_MAX_FILE_BYTES, e) ||
        !getU32(o["crc32"], "crc32", f.crc32, true, 0, 0, 0xFFFFFFFFUL, e) ||
        !getStr(o["internal_crc"], "internal_crc", f.internalCrc, sizeof(f.internalCrc), false, false, "", e)) {
        err = fmt("files.%s: %s", label, e.c_str());
        return false;
    }
    if (!isSafeRelPath(f.path)) {
        err = fmt("files.%s: unsafe path \"%s\"", label, f.path);
        return false;
    }
    if (!isNoneType(f.internalCrc) && !isCim3BankType(f.internalCrc)) {
        err = fmt("files.%s: unsupported internal_crc \"%s\"", label, f.internalCrc);
        return false;
    }
    if (isCim3BankType(f.internalCrc) && f.size != FLASHER_CIM_APP_SIZE) {
        err = fmt("files.%s: %s requires size %lu (manifest %lu)", label, FLASHER_ICRC_CIM_3BANK,
                  static_cast<unsigned long>(FLASHER_CIM_APP_SIZE), static_cast<unsigned long>(f.size));
        return false;
    }

    JsonVariantConst banks = o["bank_crcs"];
    if (!banks.isNull()) {
        if (!banks.is<JsonArrayConst>()) { err = fmt("files.%s: bank_crcs must be an array", label); return false; }
        JsonArrayConst arr = banks.as<JsonArrayConst>();
        if (arr.size() > FLASHER_MAX_BANK_CRCS) {
            err = fmt("files.%s: too many bank_crcs (max %u)", label, static_cast<unsigned>(FLASHER_MAX_BANK_CRCS));
            return false;
        }
        for (JsonVariantConst item : arr) {
            uint32_t b = 0;
            if (!getU32(item, "bank_crcs[]", b, true, 0, 0, 0xFFFFU, e)) {
                err = fmt("files.%s: %s", label, e.c_str());
                return false;
            }
            f.bankCrcs[f.bankCrcCount++] = static_cast<uint16_t>(b);
        }
        if (f.bankCrcCount > 0U) {
            if (!isCim3BankType(f.internalCrc)) {
                err = fmt("files.%s: bank_crcs given but internal_crc \"%s\" defines no banks", label, f.internalCrc);
                return false;
            }
            if (f.bankCrcCount != 3U) {
                err = fmt("files.%s: %s needs exactly 3 bank_crcs (got %u)", label, FLASHER_ICRC_CIM_3BANK,
                          static_cast<unsigned>(f.bankCrcCount));
                return false;
            }
        }
    }
    f.present = true;
    return true;
}

// Verify the CIM 3-bank image: CRC-16/MCRF4XX of each bank vs big-endian header words.
struct CimBank { uint32_t start; uint32_t endEx; uint32_t hdrOff; };
constexpr CimBank kCimBanks[3] = {
    {0x00006UL, 0x10000UL, 0U},
    {0x10000UL, 0x20000UL, 2U},
    {0x20000UL, 0x2BE00UL, 4U},
};

bool verifyCim3Bank(const uint8_t* buf, size_t len, String& err) {
    if (!buf) { err = "CIM_3BANK_MCRF4XX: null buffer"; return false; }
    if (len != FLASHER_CIM_APP_SIZE) {
        err = fmt("CIM_3BANK_MCRF4XX: length 0x%lX != 0x%lX", static_cast<unsigned long>(len),
                  static_cast<unsigned long>(FLASHER_CIM_APP_SIZE));
        return false;
    }
    bool ok = true;
    String detail;
    for (uint8_t i = 0; i < 3U; i++) {
        const CimBank& b = kCimBanks[i];
        const uint16_t calc = flasherCrc16Mcrf4xx(buf + b.start, b.endEx - b.start);
        const uint16_t hdr  = static_cast<uint16_t>((static_cast<uint16_t>(buf[b.hdrOff]) << 8) | buf[b.hdrOff + 1U]);
        if (calc != hdr) {
            ok = false;
            if (detail.length()) detail += "; ";
            detail += fmt("bank %u calc 0x%04X != hdr 0x%04X", static_cast<unsigned>(i + 1U),
                          static_cast<unsigned>(calc), static_cast<unsigned>(hdr));
        }
        yield();
    }
    if (!ok) err = String("CIM_3BANK_MCRF4XX: ") + detail;
    return ok;
}

int compareManifest(const FlashManifest& a, const FlashManifest& b) {
    const int t = strcasecmp(a.title, b.title);
    return t != 0 ? t : strcasecmp(a.dirName, b.dirName);
}

// Leading decimal digits of a part number ("12842079AA" -> 12842079). 0 if none.
uint32_t pkgPnStem(const char* pn) {
    if (!pn) return 0UL;
    uint32_t v = 0UL;
    uint8_t  n = 0U;
    for (const char* p = pn; *p && *p >= '0' && *p <= '9' && n < 9U; ++p, ++n) v = v * 10UL + static_cast<uint32_t>(*p - '0');
    return v;
}

void parsePnArray(JsonVariantConst v, uint32_t* out, uint8_t cap, uint8_t& count) {
    count = 0U;
    if (!v.is<JsonArrayConst>()) return;
    for (JsonVariantConst it : v.as<JsonArrayConst>()) {
        if (count >= cap) break;
        uint32_t pn = 0UL;
        if (it.is<const char*>()) pn = pkgPnStem(it.as<const char*>());
        else if (it.is<uint32_t>()) pn = it.as<uint32_t>();
        if (pn != 0UL) out[count++] = pn;
    }
}

// segments[]: ram_driver -> m.loader; flash_app / flash_calibration -> m.segs[]; undecoded -> preview only.
bool parseSegments(JsonVariantConst sv, FlashManifest& m, String& err) {
    m.segCount = 0U;
    if (sv.isNull()) return true;
    if (!sv.is<JsonArrayConst>()) { err = "'segments' must be an array"; return false; }
    for (JsonVariantConst it : sv.as<JsonArrayConst>()) {
        if (!it.is<JsonObjectConst>()) { err = "segments[] item must be an object"; return false; }
        JsonObjectConst o = it.as<JsonObjectConst>();
        const char* stage = o["stage"] | "";
        if (strcasecmp(stage, "undecoded") == 0) {
            m.previewOnly      = true;
            m.programSupported = false;
            continue;
        }
        const bool isDrv = strcasecmp(stage, "ram_driver") == 0;
        const bool isApp = strcasecmp(stage, "flash_app") == 0;
        const bool isCal = strcasecmp(stage, "flash_calibration") == 0;
        if (!isDrv && !isApp && !isCal) continue;   // host_script (SPS utility) etc. never downloaded
        FlashFileSpec f{};
        String e;
        if (!getStr(o["path"], "path", f.path, sizeof(f.path), true, false, "", e) ||
            !getU32(o["addr"], "addr", f.addr, true, 0, 0, 0xFFFFFFFFUL, e) ||
            !getU32(o["size"], "size", f.size, true, 0, 1, FLASHER_MAX_FILE_BYTES, e) ||
            !getU32(o["crc32"], "crc32", f.crc32, true, 0, 0, 0xFFFFFFFFUL, e)) {
            err = fmt("segments[]: %s", e.c_str());
            return false;
        }
        if (!isSafeRelPath(f.path)) { err = fmt("segments[]: unsafe path \"%s\"", f.path); return false; }
        if (!o["gbf_header"].isNull()) {
            if (!jsonIsString(o["gbf_header"])) { err = "segments[]: gbf_header must be a hex string"; return false; }
            if (!parseHexByteStr(o["gbf_header"].as<const char*>(), f.gbfHdr, sizeof(f.gbfHdr), f.gbfHdrLen, e)) {
                err = fmt("segments[]: gbf_header: %s", e.c_str());
                return false;
            }
        }
        uint32_t rdszB = 0UL, tdSub = 0x80UL;
        if (!getU32(o["xfer_base"], "xfer_base", f.xferBase, false, 0UL, 0UL, 0xFFFFFFFFUL, e) ||
            !getU32(o["rd34_size"], "rd34_size", f.rd34Size, false, 0UL, 0UL, 0xFFFFFFFFUL, e) ||
            !getU32(o["rd34_size_bytes"], "rd34_size_bytes", rdszB, false, 0UL, 0UL, 4UL, e) ||
            !getU32(o["td36_sub"], "td36_sub", tdSub, false, 0x80UL, 0UL, 0xFFUL, e)) {
            err = fmt("segments[]: %s", e.c_str());
            return false;
        }
        f.rd34SizeBytes = (rdszB == 2UL || rdszB == 3UL || rdszB == 4UL) ? static_cast<uint8_t>(rdszB) : 0U;
        f.hasTd36Sub    = !o["td36_sub"].isNull();
        f.td36Sub       = static_cast<uint8_t>(tdSub);
        if (isDrv) {
            if (m.loader.present) { err = "segments[]: more than one ram_driver"; return false; }
            copyBounded(f.internalCrc, sizeof(f.internalCrc), FLASHER_ICRC_NONE);
            f.present   = true;
            m.loader    = f;
            m.hasLoader = true;
            continue;
        }
        if (m.segCount >= FLASHER_MAX_SEGMENTS) {
            err = fmt("segments[]: more than %u flash regions", static_cast<unsigned>(FLASHER_MAX_SEGMENTS));
            return false;
        }
        FlashSegmentSpec& s = m.segs[m.segCount++];
        copyBounded(s.path, sizeof(s.path), f.path);
        s.addr          = f.addr;
        s.size          = f.size;
        s.crc32         = f.crc32;
        s.role          = isApp ? FLASH_SEG_APP : FLASH_SEG_CAL;
        s.moduleId      = static_cast<uint8_t>(o["module_id"] | 0);
        s.gbfHdrLen     = f.gbfHdrLen;
        s.xferBase      = f.xferBase;
        s.rd34Size      = f.rd34Size;
        s.rd34SizeBytes = f.rd34SizeBytes;
        s.td36Sub       = f.td36Sub;
        s.hasTd36Sub    = f.hasTd36Sub;
        if (f.gbfHdrLen > 0U) memcpy(s.gbfHdr, f.gbfHdr, f.gbfHdrLen);
    }
    return true;
}

bool parseRegions(JsonVariantConst v, FlashManifest& m, String& err) {
    m.dlRegionCount = 0U;
    if (v.isNull()) return true;
    if (!v.is<JsonArrayConst>()) { err = "'download_regions' must be an array"; return false; }
    for (JsonVariantConst it : v.as<JsonArrayConst>()) {
        if (m.dlRegionCount >= FLASHER_MAX_DL_REGIONS) break;
        if (!it.is<JsonObjectConst>()) { err = "download_regions[] item must be an object"; return false; }
        JsonObjectConst o = it.as<JsonObjectConst>();
        FlashRegionSpec& r = m.dlRegions[m.dlRegionCount];
        String e;
        if (!getU32(o["addr"], "addr", r.addr, true, 0, 0, 0xFFFFFFFFUL, e) ||
            !getU32(o["size"], "size", r.size, true, 0, 1, 0x01000000UL, e)) {
            err = fmt("download_regions[]: %s", e.c_str());
            return false;
        }
        m.dlRegionCount++;
    }
    return true;
}

} // namespace

// =============================================================================
// Free functions
// =============================================================================
uint32_t flasherCrc32Update(uint32_t crc, const uint8_t* buf, size_t len) {
    crc = ~crc;
    if (buf) {
        for (size_t i = 0; i < len; i++) crc = (crc >> 8) ^ kCrc32Table.t[(crc ^ buf[i]) & 0xFFU];
    }
    return ~crc;
}

uint16_t flasherCrc16Mcrf4xxUpdate(uint16_t crc, const uint8_t* buf, size_t len) {
    if (buf) {
        for (size_t i = 0; i < len; i++) {
            crc = static_cast<uint16_t>((crc >> 8) ^ kCrc16Table.t[(crc ^ buf[i]) & 0xFFU]);
        }
    }
    return crc;
}

bool flasherParseU32(const char* s, uint32_t& out) {
    if (!s || !*s) return false;
    uint64_t acc = 0;
    if (s[0] == '0' && (s[1] == 'x' || s[1] == 'X')) {
        const char* p = s + 2;
        if (!*p) return false;
        for (; *p; p++) {
            uint32_t d;
            if (!isHexDigit(*p, d)) return false;
            acc = (acc << 4) | d;
            if (acc > 0xFFFFFFFFULL) return false;
        }
    } else {
        for (const char* p = s; *p; p++) {
            if (*p < '0' || *p > '9') return false;
            acc = acc * 10ULL + static_cast<uint64_t>(*p - '0');
            if (acc > 0xFFFFFFFFULL) return false;
        }
    }
    out = static_cast<uint32_t>(acc);
    return true;
}

bool flasherEnsureDirs() {
    if (!sdEnsureMounted()) return false;
    Spi2Guard guard(true);
    bool ok = true;
    const char* dirs[] = {FLASHER_ROOT_DIR, FLASHER_LOG_DIR, FLASHER_DUMP_DIR, FLASHER_BACKUP_DIR};
    for (const char* d : dirs) {
        if (!SD.exists(d) && !SD.mkdir(d)) ok = false;
    }
    return ok;
}

FlashPackageManager& flasherPkgManager() {
    static FlashPackageManager s_inst;
    return s_inst;
}

uint32_t flasherManifestFlashBytes(const FlashManifest& m) {
    uint32_t total = m.hasLoader ? m.loader.size : 0UL;
    if (m.segCount > 0U) {
        for (uint8_t i = 0U; i < m.segCount; i++) total += m.segs[i].size;
    } else if (m.app.present) {
        total += m.app.size;
    }
    return total;
}

bool flasherSegmentFileSpec(const FlashManifest& m, size_t i, FlashFileSpec& out) {
    memset(&out, 0, sizeof(out));
    if (i >= m.segCount) return false;
    const FlashSegmentSpec& s = m.segs[i];
    copyBounded(out.path, sizeof(out.path), s.path);
    copyBounded(out.internalCrc, sizeof(out.internalCrc), FLASHER_ICRC_NONE);
    out.addr          = s.addr;
    out.size          = s.size;
    out.crc32         = s.crc32;
    out.gbfHdrLen     = s.gbfHdrLen;
    out.xferBase      = s.xferBase;
    out.rd34Size      = s.rd34Size;
    out.rd34SizeBytes = s.rd34SizeBytes;
    out.td36Sub       = s.td36Sub;
    out.hasTd36Sub    = s.hasTd36Sub;
    if (s.gbfHdrLen > 0U) memcpy(out.gbfHdr, s.gbfHdr, s.gbfHdrLen);
    out.present   = true;
    return true;
}

bool flasherHwMismatch(const FlashManifest& m, bool hasEndModel, uint32_t endModelPn) {
    if (!m.enforceHwMatch || m.compatHwCount == 0U || !hasEndModel) return false;
    for (uint8_t i = 0U; i < m.compatHwCount; i++) {
        if (m.compatHw[i] == endModelPn) return false;
    }
    return true;
}

const char* flasherPackageBadge(const FlashManifest& m, bool hasEndModel, uint32_t endModelPn,
                                bool hasCal, uint32_t calPn) {
    if (m.previewOnly || !m.programSupported) return "PREVIEW ONLY / HW MISMATCH";
    if (!hasEndModel && !hasCal) return "NO ECU RESPONSE";
    if (flasherHwMismatch(m, hasEndModel, endModelPn)) return "PREVIEW ONLY / HW MISMATCH";
    const bool isStockRestore = (strstr(m.id, "stock") != nullptr) || (strstr(m.id, "STOCK") != nullptr);
    if (m.customImage || (m.patchSigCount > 0U && !isStockRestore) || strcasecmp(m.module, "ECM") == 0) {
        return "CUSTOM PATCH WARNING";
    }
    const uint32_t pkgPn = pkgPnStem(m.partNumber);
    bool match = (pkgPn != 0UL) && ((hasCal && calPn == pkgPn) || (hasEndModel && endModelPn == pkgPn));
    for (uint8_t i = 0U; !match && i < m.calPnCount; i++) {
        match = hasCal && calPn == m.calPns[i];
    }
    return match ? "UP TO DATE" : "UPDATE AVAILABLE";
}

// =============================================================================
// FlashPackageManager
// =============================================================================
FlashPackageManager::~FlashPackageManager() {
    releaseBuffers();
    heap_caps_free(pkgs_);
    heap_caps_free(skipped_);
    pkgs_ = nullptr;
    skipped_ = nullptr;
}

bool FlashPackageManager::ensureTables() {
    if (!pkgs_) {
        pkgs_ = static_cast<FlashManifest*>(psCalloc(FLASHER_MAX_PACKAGES, sizeof(FlashManifest)));
        if (!pkgs_) pkgs_ = static_cast<FlashManifest*>(heap_caps_calloc(FLASHER_MAX_PACKAGES, sizeof(FlashManifest), MALLOC_CAP_8BIT));
    }
    if (!skipped_) {
        skipped_ = static_cast<FlashSkippedPkg*>(psCalloc(FLASHER_MAX_SKIPPED, sizeof(FlashSkippedPkg)));
        if (!skipped_) skipped_ = static_cast<FlashSkippedPkg*>(heap_caps_calloc(FLASHER_MAX_SKIPPED, sizeof(FlashSkippedPkg), MALLOC_CAP_8BIT));
    }
    return pkgs_ && skipped_;
}

void FlashPackageManager::clearScan() {
    count_ = 0;
    skippedCount_ = 0;
    skippedOverflow_ = 0;
}

void FlashPackageManager::addSkipped(const char* dirName, const char* reason) {
    if (!skipped_ || skippedCount_ >= FLASHER_MAX_SKIPPED) {
        skippedOverflow_++;
        return;
    }
    FlashSkippedPkg& s = skipped_[skippedCount_++];
    copyBounded(s.dirName, sizeof(s.dirName), dirName);
    copyBounded(s.reason, sizeof(s.reason), reason);
}

const FlashManifest* FlashPackageManager::get(size_t idx) const {
    return (pkgs_ && idx < count_) ? &pkgs_[idx] : nullptr;
}

const FlashSkippedPkg* FlashPackageManager::getSkipped(size_t idx) const {
    return (skipped_ && idx < skippedCount_) ? &skipped_[idx] : nullptr;
}

const FlashManifest* FlashPackageManager::findById(const char* id, size_t* outIdx) const {
    if (!id || !pkgs_) return nullptr;
    for (size_t i = 0; i < count_; i++) {
        if (strcmp(pkgs_[i].id, id) == 0) {
            if (outIdx) *outIdx = i;
            return &pkgs_[i];
        }
    }
    return nullptr;
}

const FlashManifest* FlashPackageManager::loadedManifest() const {
    return (loadedIdx_ >= 0) ? get(static_cast<size_t>(loadedIdx_)) : nullptr;
}

void FlashPackageManager::releaseBuffers() {
    heap_caps_free(loaderBuf_);
    heap_caps_free(appBuf_);
    loaderBuf_ = nullptr;
    appBuf_    = nullptr;
    loaderLen_ = 0;
    appLen_    = 0;
    for (size_t i = 0; i < FLASHER_MAX_SEGMENTS; i++) {
        heap_caps_free(segBuf_[i]);
        segBuf_[i] = nullptr;
        segLen_[i] = 0;
    }
    loadedIdx_ = -1;
}

FlashScanStatus FlashPackageManager::scan() {
    releaseBuffers();
    clearScan();
    if (!ensureTables()) return FLASH_SCAN_NO_MEMORY;
    if (!sdEnsureMounted()) return FLASH_SCAN_NO_SD;

    // ---- Phase 1: enumerate candidate directories (short guard per entry) -------
    constexpr size_t kMaxDirs = FLASHER_MAX_PACKAGES + FLASHER_MAX_SKIPPED;
    typedef char DirName[FLASHER_DIRNAME_LEN];
    DirName* names = static_cast<DirName*>(psCalloc(kMaxDirs, sizeof(DirName)));
    if (!names) names = static_cast<DirName*>(heap_caps_calloc(kMaxDirs, sizeof(DirName), MALLOC_CAP_8BIT));
    char* jsonBuf = static_cast<char*>(psAlloc(FLASHER_MAX_MANIFEST_BYTES + 1U));
    if (!jsonBuf) jsonBuf = static_cast<char*>(heap_caps_malloc(FLASHER_MAX_MANIFEST_BYTES + 1U, MALLOC_CAP_8BIT));
    if (!names || !jsonBuf) {
        heap_caps_free(names);
        heap_caps_free(jsonBuf);
        return FLASH_SCAN_NO_MEMORY;
    }

    size_t nDirs = 0;
    File root;
    {
        Spi2Guard guard(true);
        root = SD.open(FLASHER_ROOT_DIR);
        if (root && !root.isDirectory()) root.close();
    }
    if (!root) {
        heap_caps_free(names);
        heap_caps_free(jsonBuf);
        return FLASH_SCAN_NO_ROOT;
    }
    for (;;) {
        bool isDir = false;
        char nm[FLASHER_DIRNAME_LEN + 8];
        nm[0] = '\0';
        bool tooLong = false;
        {
            Spi2Guard guard(true);
            File e = root.openNextFile();
            if (!e) break;
            isDir = e.isDirectory();
            const char* base = e.name();
            if (base) {
                const char* slash = strrchr(base, '/');   // tolerate cores returning full paths
                if (slash) base = slash + 1;
                tooLong = strlen(base) >= FLASHER_DIRNAME_LEN;
                copyBounded(nm, sizeof(nm), base);
            }
            e.close();
        }
        if (!isDir || nm[0] == '\0' || nm[0] == '_' || nm[0] == '.' ||
            strcasecmp(nm, "BACKUPS") == 0 ||
            strcasecmp(nm, "DUMPS") == 0 ||
            strcasecmp(nm, "LOGS") == 0) continue;  // reserved / hidden / files
        if (tooLong) { addSkipped(nm, "directory name too long"); continue; }
        if (nDirs >= kMaxDirs) { addSkipped(nm, "too many package directories"); continue; }
        copyBounded(names[nDirs++], FLASHER_DIRNAME_LEN, nm);
        yield();
    }
    closeFileGuarded(root);

    // ---- Phase 2: read + parse each manifest -------------------------------------
    for (size_t d = 0; d < nDirs; d++) {
        const char* dn = names[d];
        char mpath[FLASHER_PATH_LEN + 24];
        snprintf(mpath, sizeof(mpath), "%s/%s/%s", FLASHER_ROOT_DIR, dn, FLASHER_MANIFEST_NAME);

        File mf;
        size_t msize = 0;
        {
            Spi2Guard guard(true);
            if (SD.exists(mpath)) mf = SD.open(mpath, FILE_READ);
            if (mf && mf.isDirectory()) mf.close();
            if (mf) msize = mf.size();
        }
        if (!mf) { addSkipped(dn, "no manifest.json"); continue; }
        if (msize == 0U || msize > FLASHER_MAX_MANIFEST_BYTES) {
            closeFileGuarded(mf);
            addSkipped(dn, msize == 0U ? "manifest.json is empty" : "manifest.json too large (>16KB)");
            continue;
        }
        const bool readOk = readFileChunked(mf, reinterpret_cast<uint8_t*>(jsonBuf), msize);
        closeFileGuarded(mf);
        if (!readOk) { addSkipped(dn, "manifest.json read error"); continue; }
        jsonBuf[msize] = '\0';

        if (count_ >= FLASHER_MAX_PACKAGES) { addSkipped(dn, "package table full"); continue; }
        FlashManifest& m = pkgs_[count_];
        String err;
        if (!parseManifest(jsonBuf, msize, m, err)) {
            addSkipped(dn, err.c_str());
            continue;
        }
        if (findById(m.id) != nullptr) {
            addSkipped(dn, (String("duplicate id ") + m.id).c_str());
            continue;
        }
        copyBounded(m.dirName, sizeof(m.dirName), dn);
        snprintf(m.dirPath, sizeof(m.dirPath), "%s/%s", FLASHER_ROOT_DIR, dn);
        count_++;
        yield();
    }
    heap_caps_free(names);
    heap_caps_free(jsonBuf);

    // ---- Stable, user-friendly order (insertion sort, n <= 32) --------------------
    if (count_ > 1U) {
        FlashManifest* tmp = static_cast<FlashManifest*>(heap_caps_malloc(sizeof(FlashManifest), MALLOC_CAP_8BIT));
        if (tmp) {
            for (size_t i = 1; i < count_; i++) {
                memcpy(tmp, &pkgs_[i], sizeof(FlashManifest));
                size_t j = i;
                while (j > 0 && compareManifest(pkgs_[j - 1], *tmp) > 0) {
                    memcpy(&pkgs_[j], &pkgs_[j - 1], sizeof(FlashManifest));
                    j--;
                }
                memcpy(&pkgs_[j], tmp, sizeof(FlashManifest));
            }
            heap_caps_free(tmp);
        }
    }
    return FLASH_SCAN_OK;
}

bool FlashPackageManager::parseManifest(const char* json, size_t len, FlashManifest& m, String& errOut) {
    // Preserve scan-assigned location fields across the reset.
    char dirName[FLASHER_DIRNAME_LEN];
    char dirPath[FLASHER_PATH_LEN];
    memcpy(dirName, m.dirName, sizeof(dirName));
    memcpy(dirPath, m.dirPath, sizeof(dirPath));
    memset(&m, 0, sizeof(m));
    memcpy(m.dirName, dirName, sizeof(dirName));
    memcpy(m.dirPath, dirPath, sizeof(dirPath));
    m.dirName[sizeof(m.dirName) - 1U] = '\0';
    m.dirPath[sizeof(m.dirPath) - 1U] = '\0';

    if (!json || len == 0U) { errOut = "empty manifest"; return false; }

#if ARDUINOJSON_VERSION_MAJOR >= 7
    JsonDocument doc(&g_jsonAlloc);
#else
    DynamicJsonDocument doc(len * 2U + 2048U);
#endif
    const DeserializationError de = deserializeJson(doc, json, len);
    if (de) { errOut = String("JSON: ") + de.c_str(); return false; }
    if (!doc.is<JsonObjectConst>()) { errOut = "JSON root must be an object"; return false; }
    JsonObjectConst root = doc.as<JsonObjectConst>();

    String e;
    uint32_t u = 0;

    // ---- Header -------------------------------------------------------------------
    if (!getU32(root["schema"], "schema", u, true, 0, 0, 0xFFFFFFFFUL, e)) { errOut = e; return false; }
    if (u != FLASHER_SCHEMA_VERSION) { errOut = fmt("unsupported schema %lu", static_cast<unsigned long>(u)); return false; }
    m.schema = static_cast<uint8_t>(u);

    if (!getStr(root["id"], "id", m.id, sizeof(m.id), true, false, "", e) ||
        !getStr(root["title"], "title", m.title, sizeof(m.title), false, true, "", e) ||
        !getStr(root["module"], "module", m.module, sizeof(m.module), false, true, "", e) ||
        !getStr(root["part_number"], "part_number", m.partNumber, sizeof(m.partNumber), false, true, "", e) ||
        !getStr(root["version"], "version", m.version, sizeof(m.version), false, true, "", e) ||
        !getStr(root["description"], "description", m.description, sizeof(m.description), false, true, "", e) ||
        !getStr(root["warning"], "warning", m.warning, sizeof(m.warning), false, true, "", e)) {
        errOut = e;
        return false;
    }
    if (m.title[0] == '\0') copyBounded(m.title, sizeof(m.title), m.id);

    // ---- transport (required) ---------------------------------------------------------
    {
        JsonVariantConst tv = root["transport"];
        if (!tv.is<JsonObjectConst>()) { errOut = "missing 'transport' object"; return false; }
        JsonObjectConst t = tv.as<JsonObjectConst>();
        FlashTransportSpec& ts = m.transport;
        uint32_t tp = 0;
        if (!getStr(t["bus"], "bus", ts.bus, sizeof(ts.bus), false, false, "P-BUS", e) ||
            !getU32(t["bitrate"], "bitrate", ts.bitrate, false, 500000UL, 10000UL, 1000000UL, e) ||
            !getU32(t["prog_bitrate"], "prog_bitrate", ts.progBitrate, false, ts.bitrate, 10000UL, 1000000UL, e) ||
            !getU32(t["tx_id"], "tx_id", ts.txId, true, 0, 0, 0x1FFFFFFFUL, e) ||
            !getU32(t["rx_id"], "rx_id", ts.rxId, true, 0, 0, 0x1FFFFFFFUL, e) ||
            !getU32(t["func_id"], "func_id", ts.funcId, false, 0, 0, 0x1FFFFFFFUL, e) ||
            !getBool(t["disable_peers"], "disable_peers", ts.disablePeers, false, e) ||
            !getU32(t["tester_present_ms"], "tester_present_ms", tp, false, 2000UL, 0, 0xFFFFUL, e)) {
            errOut = String("transport: ") + e;
            return false;
        }
        ts.hasFuncId = !t["func_id"].isNull();
        ts.testerPresentMs = static_cast<uint16_t>(tp);
        if (ts.txId == ts.rxId) { errOut = "transport: tx_id == rx_id"; return false; }
    }

    // ---- security (optional) -----------------------------------------------------------
    {
        JsonVariantConst sv = root["security"];
        FlashSecuritySpec& ss = m.security;
        uint32_t rootSecAlgo = 0;
        bool rootSecOpt = false;
        JsonVariantConst rootSecField = !root["sec_algo"].isNull() ? root["sec_algo"] : root["algo_id"];
        const bool hasRootSecAlgo = !rootSecField.isNull();
        const bool hasRootSecOpt  = !root["security_optional"].isNull();
        if (hasRootSecAlgo && !getU32(rootSecField, "algo_id", rootSecAlgo, false, 0, 0, 0xFFFFUL, e)) {
            errOut = String("security: ") + e;
            return false;
        }
        if (hasRootSecOpt && !getBool(root["security_optional"], "security_optional", rootSecOpt, false, e)) {
            errOut = String("security: ") + e;
            return false;
        }

        if (sv.isNull()) {
            if (hasRootSecAlgo && rootSecAlgo != 0UL) {
                ss.hasSecAlgo = true;
                ss.secAlgo    = static_cast<uint16_t>(rootSecAlgo);
                snprintf(ss.algo, sizeof(ss.algo), "0x%04X", static_cast<unsigned>(ss.secAlgo));
                ss.level      = 0x01U;
                copyBounded(ss.order, sizeof(ss.order), "PRE_A5");
            } else {
                copyBounded(ss.algo, sizeof(ss.algo), "NONE");
                copyBounded(ss.order, sizeof(ss.order), "NONE");
            }
            ss.securityOptional = rootSecOpt;
        } else {
            if (!sv.is<JsonObjectConst>()) { errOut = "'security' must be an object"; return false; }
            JsonObjectConst s = sv.as<JsonObjectConst>();
            uint32_t lvl = 0;
            uint32_t skey = 0;
            uint32_t salgo = 0;
            uint32_t altAlgo = 0;
            bool secOpt = rootSecOpt;
            if (!getStr(s["algo"], "algo", ss.algo, sizeof(ss.algo), false, false, "NONE", e)) {
                errOut = String("security: ") + e;
                return false;
            }
            JsonVariantConst subSecField = !s["sec_algo"].isNull() ? s["sec_algo"] : s["algo_id"];
            const bool hasSubSecAlgo = !subSecField.isNull();
            if (hasSubSecAlgo) {
                if (!getU32(subSecField, "algo_id", salgo, false, 0, 0, 0xFFFFUL, e)) {
                    errOut = String("security: ") + e;
                    return false;
                }
                if (salgo != 0UL) {
                    ss.hasSecAlgo = true;
                    ss.secAlgo    = static_cast<uint16_t>(salgo);
                }
            }
            if (!ss.hasSecAlgo && hasRootSecAlgo && rootSecAlgo != 0UL) {
                ss.hasSecAlgo = true;
                ss.secAlgo    = static_cast<uint16_t>(rootSecAlgo);
            }
            if (strcasecmp(ss.algo, FLASHER_SEC_ALGO_CIM_M16C) == 0 &&
                (!ss.hasSecAlgo || ss.secAlgo == 0x0361U)) {
                ss.hasSecAlgo = true;
                ss.secAlgo    = 0x0365U;
            }
            if (!ss.hasSecAlgo) {
                uint32_t parsedAlgo = 0;
                uint16_t symAlgo    = 0U;
                if (ss.algo[0] != '\0' && strcasecmp(ss.algo, "NONE") != 0) {
                    if (flasherParseU32(ss.algo, parsedAlgo) && parsedAlgo > 0UL && parsedAlgo <= 0xFFFFUL) {
                        ss.hasSecAlgo = true;
                        ss.secAlgo    = static_cast<uint16_t>(parsedAlgo);
                    } else if (flasherResolveSasAlgoByName(ss.algo, symAlgo)) {
                        ss.hasSecAlgo = true;
                        ss.secAlgo    = symAlgo;
                    } else if (m.module[0] != '\0' && flasherResolveSasAlgoByName(m.module, symAlgo)) {
                        ss.hasSecAlgo = true;
                        ss.secAlgo    = symAlgo;
                    }
                }
            }
            if (!s["alt_sec_algo"].isNull()) {
                if (!getU32(s["alt_sec_algo"], "alt_sec_algo", altAlgo, false, 0, 0, 0xFFFFUL, e)) {
                    errOut = String("security: ") + e;
                    return false;
                }
                if (altAlgo != 0UL) {
                    ss.hasAltSecAlgo = true;
                    ss.altSecAlgo    = static_cast<uint16_t>(altAlgo);
                }
            }
            if (ss.hasSecAlgo && (ss.algo[0] == '\0' || strcasecmp(ss.algo, "NONE") == 0)) {
                snprintf(ss.algo, sizeof(ss.algo), "0x%04X", static_cast<unsigned>(ss.secAlgo));
            }
            const char* defaultOrder = (ss.algo[0] == '\0' || strcasecmp(ss.algo, "NONE") == 0) ? "NONE" : "PRE_A5";
            if (!getU32(s["level"], "level", lvl, false, 0, 0, 0xFFUL, e) ||
                !getStr(s["order"], "order", ss.order, sizeof(ss.order), false, false, defaultOrder, e) ||
                !getU32(s["static_key"], "static_key", skey, false, 0, 0, 0xFFFFUL, e) ||
                !getBool(s["security_optional"], "security_optional", secOpt, rootSecOpt, e)) {
                errOut = String("security: ") + e;
                return false;
            }
            if (strcasecmp(ss.order, "PRE_A5") != 0 &&
                strcasecmp(ss.order, "POST_A5") != 0 &&
                strcasecmp(ss.order, "NONE") != 0) {
                errOut = fmt("security: unsupported order \"%s\" (expected PRE_A5, POST_A5, or NONE)", ss.order);
                return false;
            }
            ss.level            = static_cast<uint8_t>(lvl);
            ss.hasStaticKey     = !s["static_key"].isNull();
            ss.staticKey        = static_cast<uint16_t>(skey);
            ss.securityOptional = secOpt;
        }
    }

    // ---- protocol (required) ------------------------------------------------------------
    {
        JsonVariantConst pv = root["protocol"];
        if (!pv.is<JsonObjectConst>()) { errOut = "missing 'protocol' object"; return false; }
        JsonObjectConst p = pv.as<JsonObjectConst>();
        FlashProtocolSpec& ps = m.protocol;
        uint32_t sub = 0, chunk = 0;
        if (!getStr(p["type"], "type", ps.type, sizeof(ps.type), true, false, "", e) ||
            !getU32(p["enter_prog_sub"], "enter_prog_sub", sub, false, 0x03UL, 0, 0xFFUL, e) ||
            !getU32(p["chunk_size"], "chunk_size", chunk, false, 256UL, 1UL, 4095UL, e) ||
            !getU32(p["erase_timeout_ms"], "erase_timeout_ms", ps.eraseTimeoutMs, false, 10000UL, 0, 600000UL, e) ||
            !getBool(p["functional_a5"], "functional_a5", ps.functionalA5, false, e) ||
            !getU32(p["bootloader_dump_addr"], "bootloader_dump_addr", ps.bootloaderDumpAddr, false, 0, 0, 0xFFFFFFFFUL, e) ||
            !getU32(p["bootloader_dump_size"], "bootloader_dump_size", ps.bootloaderDumpSize, false, 0, 0, FLASHER_MAX_FILE_BYTES, e)) {
            errOut = String("protocol: ") + e;
            return false;
        }
        ps.enterProgSub = static_cast<uint8_t>(sub);
        ps.chunkSize    = static_cast<uint16_t>(chunk);
        const bool hasAddr = !p["bootloader_dump_addr"].isNull();
        const bool hasSize = !p["bootloader_dump_size"].isNull();
        if (hasAddr != hasSize) {
            errOut = "protocol: bootloader_dump_addr and bootloader_dump_size must be given together";
            return false;
        }
        ps.hasBootloaderDump = hasAddr && ps.bootloaderDumpSize > 0U;
    }

    // ---- files (legacy loader/app) and/or segments[] (SPS multi-region) -------------------
    {
        bool progSup = true, prev = false;
        if (!getBool(root["program_supported"], "program_supported", progSup, true, e) ||
            !getBool(root["preview_only"], "preview_only", prev, false, e) ||
            !getBool(root["custom"], "custom", m.customImage, false, e) ||
            !getBool(root["enforce_hw_match"], "enforce_hw_match", m.enforceHwMatch, false, e) ||
            !getStr(root["notice"], "notice", m.notice, sizeof(m.notice), false, true, "", e)) {
            errOut = e;
            return false;
        }
        m.programSupported = progSup && !prev;
        m.previewOnly      = !m.programSupported;
        if (!parseSegments(root["segments"], m, errOut)) return false;
        if (!parseRegions(root["download_regions"], m, errOut)) return false;
        parsePnArray(root["compatible_hw"], m.compatHw, FLASHER_MAX_COMPAT_HW, m.compatHwCount);
        parsePnArray(root["calibration_pns"], m.calPns, FLASHER_MAX_CAL_PNS, m.calPnCount);

        JsonVariantConst fv = root["files"];
        if (fv.is<JsonObjectConst>()) {
            JsonObjectConst f = fv.as<JsonObjectConst>();
            const FlashFileSpec segDrv = m.loader;
            const bool hadSegDrv = m.hasLoader;
            memset(&m.loader, 0, sizeof(m.loader));
            if (f["app"].isNull()) { errOut = "missing 'files.app'"; return false; }
            if (!parseFileSpec(f["app"], "app", m.app, errOut)) return false;
            if (!f["loader"].isNull()) {
                if (!parseFileSpec(f["loader"], "loader", m.loader, errOut)) return false;
                if (strcasecmp(m.loader.path, m.app.path) == 0) { errOut = "files: loader and app share a path"; return false; }
            }
            m.hasLoader = m.loader.present;
            if (!m.hasLoader && hadSegDrv) { m.loader = segDrv; m.hasLoader = true; }
            if (m.segCount <= 1U) m.segCount = 0U;   // single region: legacy files.app path (keeps internal_crc)
        } else if (m.segCount > 0U) {
            // segments-only package: mirror region 0 into app for display (present=false keeps legacy paths off)
            copyBounded(m.app.path, sizeof(m.app.path), m.segs[0].path);
            m.app.addr  = m.segs[0].addr;
            m.app.size  = m.segs[0].size;
            m.app.crc32 = m.segs[0].crc32;
            m.app.present = false;
        } else if (!m.previewOnly) {
            errOut = "missing 'files' object or segments[]";
            return false;
        }
    }

    // ---- optional PN match guard + dynamic pre-patch byte signatures --------------------
    {
        if (!getBool(root["enforce_part_match"], "enforce_part_match", m.enforcePartMatch, false, e)) {
            errOut = e;
            return false;
        }
        JsonVariantConst psv = !root["patch_signatures"].isNull() ? root["patch_signatures"] : root["expected_signatures"];
        if (!psv.isNull()) {
            if (!psv.is<JsonArrayConst>()) {
                errOut = "'patch_signatures' must be an array";
                return false;
            }
            JsonArrayConst arr = psv.as<JsonArrayConst>();
            if (arr.size() > FLASHER_MAX_PATCH_SIGS) {
                errOut = fmt("patch_signatures: too many entries (max %u)", static_cast<unsigned>(FLASHER_MAX_PATCH_SIGS));
                return false;
            }
            for (JsonVariantConst item : arr) {
                if (!item.is<JsonObjectConst>()) {
                    errOut = "patch_signatures[] item must be an object";
                    return false;
                }
                JsonObjectConst so = item.as<JsonObjectConst>();
                FlashPatchSig& sig = m.patchSigs[m.patchSigCount];
                memset(&sig, 0, sizeof(sig));
                char expStr[FLASHER_MAX_PATCH_SIG_BYTES * 3U + 8U]{};
                char patStr[FLASHER_MAX_PATCH_SIG_BYTES * 3U + 8U]{};
                char defName[16];
                snprintf(defName, sizeof(defName), "SIG_%u", static_cast<unsigned>(m.patchSigCount));
                if (!getStr(so["name"], "name", sig.name, sizeof(sig.name), false, true, defName, e) ||
                    !getU32(so["addr"], "addr", sig.addr, true, 0, 0, 0x00FFFFFFUL, e) ||
                    !getStr(so["expected"], "expected", expStr, sizeof(expStr), true, false, "", e) ||
                    !getStr(so["patched"], "patched", patStr, sizeof(patStr), false, false, expStr, e)) {
                    errOut = String("patch_signatures: ") + e;
                    return false;
                }
                uint8_t expLen = 0U, patLen = 0U;
                if (!parseHexByteStr(expStr, sig.expected, sizeof(sig.expected), expLen, e) ||
                    !parseHexByteStr(patStr, sig.patched, sizeof(sig.patched), patLen, e)) {
                    errOut = String("patch_signatures: ") + e;
                    return false;
                }
                if (expLen != patLen) {
                    errOut = fmt("patch_signatures[%s]: expected len (%u) != patched len (%u)",
                                 sig.name, static_cast<unsigned>(expLen), static_cast<unsigned>(patLen));
                    return false;
                }
                sig.len = expLen;
                m.patchSigCount++;
            }
        }
    }
    return true;
}

bool FlashPackageManager::updateInternalChecksum(const char* type, uint8_t* buf, size_t len, String& errOut) {
    if (isNoneType(type)) return true;
    if (isCim3BankType(type)) {
        if (!buf || len != FLASHER_CIM_APP_SIZE) {
            errOut = "CIM_3BANK_MCRF4XX: invalid buffer/length for checksum update";
            return false;
        }
        for (uint8_t i = 0; i < 3U; i++) {
            const CimBank& b = kCimBanks[i];
            const uint16_t calc = flasherCrc16Mcrf4xx(buf + b.start, b.endEx - b.start);
            buf[b.hdrOff]      = static_cast<uint8_t>(calc >> 8);
            buf[b.hdrOff + 1U] = static_cast<uint8_t>(calc & 0xFFU);
            yield();
        }
        return verifyCim3Bank(buf, len, errOut);
    }
    errOut = fmt("unsupported internal_crc \"%s\"", type);
    return false;
}

bool FlashPackageManager::verifyInternalChecksum(const char* type, const uint8_t* buf, size_t len, String& errOut) {
    if (isNoneType(type)) return true;
    if (isCim3BankType(type)) return verifyCim3Bank(buf, len, errOut);
    errOut = fmt("unsupported internal_crc \"%s\"", type);
    return false;
}

bool FlashPackageManager::verifyDeclaredBankCrcs(const FlashFileSpec& spec, const uint8_t* buf, size_t len, String& errOut) {
    if (spec.bankCrcCount == 0U) return true;
    if (!isCim3BankType(spec.internalCrc)) {
        errOut = fmt("bank_crcs declared but internal_crc \"%s\" defines no banks", spec.internalCrc);
        return false;
    }
    if (spec.bankCrcCount != 3U || !buf || len < 6U) {
        errOut = "bank_crcs: expected 3 entries and a >=6 byte image";
        return false;
    }
    for (uint8_t i = 0; i < 3U; i++) {
        const uint16_t hdr = static_cast<uint16_t>((static_cast<uint16_t>(buf[i * 2U]) << 8) | buf[i * 2U + 1U]);
        if (hdr != spec.bankCrcs[i]) {
            errOut = fmt("bank %u header 0x%04X != manifest bank_crcs 0x%04X", static_cast<unsigned>(i + 1U),
                         static_cast<unsigned>(hdr), static_cast<unsigned>(spec.bankCrcs[i]));
            return false;
        }
    }
    return true;
}

bool FlashPackageManager::verifyImage(const FlashFileSpec& spec, const char* label,
                                      const uint8_t* buf, size_t len, String& errOut) {
    if (!label) label = "file";
    if (!buf) { errOut = fmt("%s: no buffer", label); return false; }
    if (len != spec.size) {
        errOut = fmt("%s: size mismatch (got %lu, manifest %lu)", label,
                     static_cast<unsigned long>(len), static_cast<unsigned long>(spec.size));
        return false;
    }
    const uint32_t crc = flasherCrc32(buf, len);
    if (crc != spec.crc32) {
        errOut = fmt("%s: CRC32 mismatch (calc 0x%08lX, manifest 0x%08lX)", label,
                     static_cast<unsigned long>(crc), static_cast<unsigned long>(spec.crc32));
        return false;
    }
    String e;
    if (!verifyInternalChecksum(spec.internalCrc, buf, len, e) ||
        !verifyDeclaredBankCrcs(spec, buf, len, e)) {
        errOut = String(label) + ": " + e;
        return false;
    }
    return true;
}

bool FlashPackageManager::loadFile(const FlashManifest& m, const FlashFileSpec& spec, const char* label,
                                   uint8_t*& outBuf, size_t& outLen, String& errOut) {
    outBuf = nullptr;
    outLen = 0;
    char path[FLASHER_PATH_LEN + FLASHER_FILENAME_LEN + 2];
    snprintf(path, sizeof(path), "%s/%s", m.dirPath, spec.path);

    File f;
    size_t fsize = 0;
    {
        Spi2Guard guard(true);
        if (SD.exists(path)) f = SD.open(path, FILE_READ);
        if (f && f.isDirectory()) f.close();
        if (f) fsize = f.size();
    }
    if (!f) { errOut = fmt("%s: cannot open %s", label, path); return false; }
    if (fsize != spec.size) {
        closeFileGuarded(f);
        errOut = fmt("%s: file size %lu != manifest %lu", label,
                     static_cast<unsigned long>(fsize), static_cast<unsigned long>(spec.size));
        return false;
    }
    uint8_t* buf = static_cast<uint8_t*>(psAlloc(spec.size));
    if (!buf) {
        closeFileGuarded(f);
        errOut = fmt("%s: PSRAM alloc %lu failed (largest free %lu)", label, static_cast<unsigned long>(spec.size),
                     static_cast<unsigned long>(heap_caps_get_largest_free_block(MALLOC_CAP_SPIRAM)));
        return false;
    }
    const bool ok = readFileChunked(f, buf, spec.size);
    closeFileGuarded(f);
    if (!ok) {
        heap_caps_free(buf);
        errOut = fmt("%s: SD read error", label);
        return false;
    }
    if (!verifyImage(spec, label, buf, spec.size, errOut)) {
        heap_caps_free(buf);
        return false;
    }
    outBuf = buf;
    outLen = spec.size;
    return true;
}

bool FlashPackageManager::loadPackage(size_t idx, String& errOut) {
    releaseBuffers();
    const FlashManifest* m = get(idx);
    if (!m) { errOut = "invalid package index"; return false; }
    if (!psramFound()) { errOut = "PSRAM not available"; return false; }
    if (!sdEnsureMounted()) { errOut = "SD card not mounted"; return false; }

    if (m->hasLoader && !loadFile(*m, m->loader, "loader", loaderBuf_, loaderLen_, errOut)) {
        releaseBuffers();
        return false;
    }
    if (m->segCount > 0U) {
        for (size_t i = 0; i < m->segCount; i++) {
            FlashFileSpec f;
            flasherSegmentFileSpec(*m, i, f);
            char label[16];
            snprintf(label, sizeof(label), "segment %u", static_cast<unsigned>(i));
            if (!loadFile(*m, f, label, segBuf_[i], segLen_[i], errOut)) {
                releaseBuffers();
                return false;
            }
            yield();
        }
    } else if (m->app.present && !loadFile(*m, m->app, "app", appBuf_, appLen_, errOut)) {
        releaseBuffers();
        return false;
    }
    loadedIdx_ = static_cast<int>(idx);
    return true;
}

// =============================================================================
// Self-test (no SD access)
// =============================================================================
namespace {

const char kSampleManifest[] = R"JSON({
  "schema": 1,
  "id": "ecu_12842079_oem_update",
  "title": "Module 12842079 - OEM Calibration",
  "module": "CIM",
  "part_number": "12842079AA",
  "version": "1.0",
  "description": "Standard OEM service calibration package for part 12842079AA.",
  "warning": "Ensure stable 12.2V+ power supply before starting programming.",
  "transport": {
    "bus": "P-BUS",
    "bitrate": 500000,
    "prog_bitrate": 500000,
    "tx_id": "0x245",
    "rx_id": "0x645",
    "func_id": "0x101",
    "disable_peers": true,
    "tester_present_ms": 2000
  },
  "security": {
    "algo": "CIM_M16C",
    "level": "0x01",
    "order": "PRE_A5"
  },
  "protocol": {
    "type": "GMLAN_LOADER_APP",
    "enter_prog_sub": "0x03",
    "chunk_size": 256,
    "erase_timeout_ms": 15000,
    "bootloader_dump_addr": "0x0FC000",
    "bootloader_dump_size": 16384
  },
  "files": {
    "loader": {
      "path": "loader.bin",
      "addr": "0x0C0000",
      "size": 867,
      "crc32": "0x12345678"
    },
    "app": {
      "path": "app.bin",
      "addr": "0x0D0000",
      "size": 179712,
      "crc32": "0x87654321",
      "internal_crc": "CIM_3BANK_MCRF4XX",
      "bank_crcs": ["0x5CE8", "0xF4EC", "0x5294"]
    }
  }
})JSON";

const char kNoLoaderManifest[] = R"JSON({"schema":1,"id":"noloader","transport":{"tx_id":"0x7E0","rx_id":"0x7E8"},
"protocol":{"type":"UDS"},"files":{"app":{"path":"app.bin","addr":"0x0","size":1024,"crc32":"0xDEADBEEF"}}})JSON";

struct SelfTest {
    Print&   out;
    uint16_t pass = 0;
    uint16_t fail = 0;
    explicit SelfTest(Print& o) : out(o) {}
    void check(bool ok, const char* name, const String& detail = String()) {
        if (ok) pass++; else fail++;
        out.printf("[FLASHER]   %-44s %s%s%s\n", name, ok ? "PASS" : "FAIL",
                   detail.length() ? "  " : "", detail.c_str());
    }
};

// Replace the first occurrence of 'from' with 'to' in the sample manifest.
String mutateSample(const char* from, const char* to) {
    String s(kSampleManifest);
    s.replace(from, to);
    return s;
}

bool parseText(const String& txt, FlashManifest& m, String& err) {
    return FlashPackageManager::parseManifest(txt.c_str(), txt.length(), m, err);
}

} // namespace

bool flasherRunPkgSelfTest(Print& out) {
    SelfTest t(out);
    out.println("\n[FLASHER] ===== Package / integrity self-test =====");

    // ---- 1. Checksum primitives --------------------------------------------------
    static const uint8_t kCheck[] = {'1', '2', '3', '4', '5', '6', '7', '8', '9'};
    const uint32_t c32 = flasherCrc32(kCheck, sizeof(kCheck));
    t.check(c32 == 0xCBF43926UL, "CRC32 IEEE check(\"123456789\")=CBF43926", fmt("got %08lX", static_cast<unsigned long>(c32)));
    const uint32_t c32s = flasherCrc32Update(flasherCrc32Update(0U, kCheck, 4), kCheck + 4, 5);
    t.check(c32s == c32, "CRC32 incremental == one-shot");
    const uint16_t c16 = flasherCrc16Mcrf4xx(kCheck, sizeof(kCheck));
    t.check(c16 == 0x6F91U, "CRC16/MCRF4XX check(\"123456789\")=6F91", fmt("got %04X", static_cast<unsigned>(c16)));

    // ---- 2. Hex / decimal field parsing --------------------------------------------
    uint32_t v = 0;
    t.check(flasherParseU32("0x245", v) && v == 0x245U, "parse \"0x245\"");
    t.check(flasherParseU32("0x0D0000", v) && v == 0xD0000UL, "parse \"0x0D0000\"");
    t.check(flasherParseU32("0XfFfFfFfF", v) && v == 0xFFFFFFFFUL, "parse \"0XfFfFfFfF\"");
    t.check(flasherParseU32("500000", v) && v == 500000UL, "parse \"500000\"");
    const bool rejects = !flasherParseU32("", v) && !flasherParseU32("0x", v) && !flasherParseU32("0xZZ", v) &&
                         !flasherParseU32("12a", v) && !flasherParseU32("-1", v) && !flasherParseU32(" 1", v) &&
                         !flasherParseU32("0x100000000", v) && !flasherParseU32("4294967296", v);
    t.check(rejects, "reject bad/overflowing numbers");

    // ---- 3. Manifest JSON parsing ---------------------------------------------------
    FlashManifest* m = static_cast<FlashManifest*>(heap_caps_calloc(1, sizeof(FlashManifest), MALLOC_CAP_8BIT));
    if (!m) {
        t.check(false, "alloc FlashManifest");
    } else {
        String err;
        const bool ok = FlashPackageManager::parseManifest(kSampleManifest, strlen(kSampleManifest), *m, err);
        t.check(ok, "parse reference manifest", err);
        if (ok) {
            const bool hdr = m->schema == 1U && strcmp(m->id, "ecu_12842079_oem_update") == 0 &&
                             strcmp(m->module, "CIM") == 0 && strcmp(m->partNumber, "12842079AA") == 0 &&
                             strcmp(m->version, "1.0") == 0 && m->warning[0] != '\0';
            t.check(hdr, "  header fields");
            const FlashTransportSpec& ts = m->transport;
            t.check(strcmp(ts.bus, "P-BUS") == 0 && ts.bitrate == 500000UL && ts.progBitrate == 500000UL &&
                    ts.txId == 0x245U && ts.rxId == 0x645U && ts.hasFuncId && ts.funcId == 0x101U &&
                    ts.disablePeers && ts.testerPresentMs == 2000U, "  transport (hex ids)");
            t.check(strcmp(m->security.algo, "CIM_M16C") == 0 && m->security.level == 0x01U &&
                    strcmp(m->security.order, "PRE_A5") == 0 &&
                    m->security.hasSecAlgo && m->security.secAlgo == 0x0365U, "  security (synced sec_algo=0x0365)");
            const FlashProtocolSpec& ps = m->protocol;
            t.check(strcmp(ps.type, "GMLAN_LOADER_APP") == 0 && ps.enterProgSub == 0x03U && ps.chunkSize == 256U &&
                    ps.eraseTimeoutMs == 15000UL && ps.hasBootloaderDump && ps.bootloaderDumpAddr == 0x0FC000UL &&
                    ps.bootloaderDumpSize == 16384UL, "  protocol");
            t.check(m->hasLoader && strcmp(m->loader.path, "loader.bin") == 0 && m->loader.addr == 0x0C0000UL &&
                    m->loader.size == 867UL && m->loader.crc32 == 0x12345678UL && m->loader.bankCrcCount == 0U,
                    "  files.loader");
            t.check(strcmp(m->app.path, "app.bin") == 0 && m->app.addr == 0x0D0000UL && m->app.size == 179712UL &&
                    m->app.crc32 == 0x87654321UL && strcmp(m->app.internalCrc, FLASHER_ICRC_CIM_3BANK) == 0 &&
                    m->app.bankCrcCount == 3U && m->app.bankCrcs[0] == 0x5CE8U && m->app.bankCrcs[1] == 0xF4ECU &&
                    m->app.bankCrcs[2] == 0x5294U, "  files.app + bank_crcs");
        }

        err = "";
        const bool okNoLdr = FlashPackageManager::parseManifest(kNoLoaderManifest, strlen(kNoLoaderManifest), *m, err);
        t.check(okNoLdr && !m->hasLoader && !m->loader.present && m->transport.txId == 0x7E0U &&
                m->protocol.chunkSize == 256U && !m->transport.hasFuncId &&
                strcmp(m->security.order, "NONE") == 0 && !m->security.hasStaticKey,
                "optional loader omitted -> hasLoader=false", err);

        // static_key + POST_A5 + NONE security order variants
        err = "";
        const String withStatic = mutateSample("\"order\": \"PRE_A5\"", "\"order\": \"POST_A5\", \"static_key\": \"0xDB24\"");
        const bool okStatic = parseText(withStatic, *m, err);
        t.check(okStatic && m->security.hasStaticKey && m->security.staticKey == 0xDB24U &&
                strcmp(m->security.order, "POST_A5") == 0, "security.static_key + POST_A5", err);
        err = "";
        const bool okOrderNone = parseText(mutateSample("\"order\": \"PRE_A5\"", "\"order\": \"NONE\""), *m, err);
        t.check(okOrderNone && strcmp(m->security.order, "NONE") == 0, "security.order NONE", err);

        struct BadCase { const char* name; String text; };
        BadCase bad[] = {
            {"reject truncated JSON",          String("{\"schema\":1,\"id\":")},
            {"reject non-object root",         String("[1,2,3]")},
            {"reject schema 2",                mutateSample("\"schema\": 1", "\"schema\": 2")},
            {"reject bad hex tx_id",           mutateSample("\"0x245\"", "\"0x24G\"")},
            {"reject path traversal",          mutateSample("\"loader.bin\"", "\"../loader.bin\"")},
            {"reject absolute path",           mutateSample("\"app.bin\"", "\"/app.bin\"")},
            {"reject missing files.app",       mutateSample("\"app\": {", "\"app_x\": {")},
            {"reject CIM size != 0x2BE00",     mutateSample("179712", "179713")},
            {"reject unknown internal_crc",    mutateSample("\"CIM_3BANK_MCRF4XX\"", "\"FOO\"")},
            {"reject 2 bank_crcs for CIM",     mutateSample(", \"0x5294\"", "")},
            {"reject negative size",           mutateSample("\"size\": 867", "\"size\": -867")},
            {"reject invalid security.order",  mutateSample("\"order\": \"PRE_A5\"", "\"order\": \"MID_A5\"")},
            {"reject overflow static_key",     mutateSample("\"order\": \"PRE_A5\"", "\"order\": \"PRE_A5\", \"static_key\": \"0x10000\"")},
        };
        for (BadCase& bc : bad) {
            String e;
            const bool rejected = !parseText(bc.text, *m, e);
            t.check(rejected && e.length() > 0, bc.name, rejected ? e : String("accepted!"));
        }
        heap_caps_free(m);
    }

    // ---- 4. CIM_3BANK_MCRF4XX + full image verification -----------------------------------
    const size_t n = FLASHER_CIM_APP_SIZE;
    uint8_t* img = static_cast<uint8_t*>(psAlloc(n));
    if (!img) {
        t.check(false, "PSRAM alloc 0x2BE00 test image");
    } else {
        uint32_t x = 0x1234ABCDUL;  // xorshift32 deterministic fill
        for (size_t i = 0; i < n; i++) {
            x ^= x << 13; x ^= x >> 17; x ^= x << 5;
            img[i] = static_cast<uint8_t>(x);
        }
        for (uint8_t b = 0; b < 3U; b++) {
            const uint16_t c = flasherCrc16Mcrf4xx(img + kCimBanks[b].start, kCimBanks[b].endEx - kCimBanks[b].start);
            img[kCimBanks[b].hdrOff]      = static_cast<uint8_t>(c >> 8);
            img[kCimBanks[b].hdrOff + 1U] = static_cast<uint8_t>(c & 0xFFU);
        }
        String e;
        t.check(FlashPackageManager::verifyInternalChecksum(FLASHER_ICRC_CIM_3BANK, img, n, e), "CIM 3-bank valid image passes", e);

        static const uint32_t kFlipOffs[] = {0x00006UL, 0x08000UL, 0x0FFFFUL, 0x10000UL, 0x18000UL,
                                             0x1FFFFUL, 0x20000UL, 0x26000UL, 0x2BDFFUL, 0x00001UL, 0x00004UL};
        bool allFlipsFail = true;
        bool allRestored  = true;
        for (uint32_t off : kFlipOffs) {
            const uint8_t bit = static_cast<uint8_t>(1U << (off & 7U));
            img[off] ^= bit;
            String fe;
            const bool passed = FlashPackageManager::verifyInternalChecksum(FLASHER_ICRC_CIM_3BANK, img, n, fe);
            img[off] ^= bit;
            if (passed) {
                allFlipsFail = false;
                out.printf("[FLASHER]     1-bit flip @0x%05lX NOT detected\n", static_cast<unsigned long>(off));
            }
            String re;
            if (!FlashPackageManager::verifyInternalChecksum(FLASHER_ICRC_CIM_3BANK, img, n, re)) allRestored = false;
        }
        t.check(allFlipsFail, "CIM 3-bank 1-bit flip (banks+hdr) fails");
        t.check(allRestored, "CIM 3-bank restored image passes");
        t.check(!FlashPackageManager::verifyInternalChecksum(FLASHER_ICRC_CIM_3BANK, img, n - 1U, e), "CIM 3-bank wrong length fails");
        t.check(FlashPackageManager::verifyInternalChecksum("", img, 16, e) &&
                FlashPackageManager::verifyInternalChecksum("NONE", img, 16, e) &&
                FlashPackageManager::verifyInternalChecksum(nullptr, img, 16, e), "internal_crc \"\"/NONE pass");
        t.check(!FlashPackageManager::verifyInternalChecksum("BOGUS", img, n, e), "internal_crc unknown type fails");

        // Full verifyImage() path (size + CRC32 + internal + declared bank CRCs).
        FlashFileSpec spec;
        memset(&spec, 0, sizeof(spec));
        spec.present = true;
        copyBounded(spec.path, sizeof(spec.path), "app.bin");
        spec.size  = static_cast<uint32_t>(n);
        spec.crc32 = flasherCrc32(img, n);
        copyBounded(spec.internalCrc, sizeof(spec.internalCrc), FLASHER_ICRC_CIM_3BANK);
        spec.bankCrcCount = 3U;
        for (uint8_t b = 0; b < 3U; b++) {
            spec.bankCrcs[b] = static_cast<uint16_t>((img[b * 2U] << 8) | img[b * 2U + 1U]);
        }
        e = "";
        t.check(FlashPackageManager::verifyImage(spec, "app", img, n, e), "verifyImage valid image passes", e);
        img[0x15555UL] ^= 0x10U;
        e = "";
        const bool flipCaught = !FlashPackageManager::verifyImage(spec, "app", img, n, e) && e.indexOf("CRC32") >= 0;
        img[0x15555UL] ^= 0x10U;
        t.check(flipCaught, "verifyImage 1-bit flip -> CRC32 mismatch", e);
        e = "";
        t.check(!FlashPackageManager::verifyImage(spec, "app", img, n - 1U, e), "verifyImage size mismatch fails", e);
        spec.bankCrcs[1] ^= 0x0001U;
        e = "";
        t.check(!FlashPackageManager::verifyImage(spec, "app", img, n, e), "verifyImage bank_crcs mismatch fails", e);
        heap_caps_free(img);
    }

    out.printf("[FLASHER] OVERALL: %s (%u passed, %u failed)\n", t.fail == 0U ? "PASS" : "FAIL",
               static_cast<unsigned>(t.pass), static_cast<unsigned>(t.fail));
    return t.fail == 0U;
}

// =============================================================================
// Serial CLI glue: "flasher test | scan | verify <n>"
// =============================================================================
void flasherCliCommand(const char* args, Print& out) {
    while (args && *args == ' ') args++;
    if (!args || !*args || strcasecmp(args, "help") == 0) {
        out.println("flasher test              : package/CRC self-test (no SD)");
        out.println("flasher tptest            : ISO-TP/GMLAN mock-ECU loopback test (no CAN)");
        out.println("flasher scan              : list /FLASHER/ packages (+ skipped dirs)");
        out.println("flasher verify <n>        : load package n into PSRAM, verify, log, release");
        out.println("flasher run <mode> <n>    : mode = download | backup | ident | verify | patch | flash");
        out.println("flasher status | abort    : engine progress / request abort");
        return;
    }
    FlashPackageManager& pm = flasherPkgManager();
    GmlanFlashEngine& eng = flasherEngine();
    if (strcasecmp(args, "test") == 0) {
        flasherRunPkgSelfTest(out);
        return;
    }
    if (strcasecmp(args, "tptest") == 0) {
        if (eng.isRunning()) { out.println("[FLASHER] engine busy"); return; }
        flasherRunTransportSelfTest(out);
        return;
    }
    if (strcasecmp(args, "status") == 0) {
        FlashProgressSnapshot s;
        eng.getSnapshot(s);
        out.printf("[FLASHER] %s %s state=%s '%s' %lu/%lu (%u%%) nrc=0x%02X %s%s%s t=%lus\n", flasherModeStr(s.mode),
                   s.pkgId, flasherStateStr(s.state), s.stageLabel, static_cast<unsigned long>(s.bytesDone),
                   static_cast<unsigned long>(s.bytesTotal), static_cast<unsigned>(s.percent), s.lastNrc,
                   s.running ? "RUNNING" : (s.finished ? (s.success ? "SUCCESS" : "FAILED") : "IDLE"),
                   s.ecuMayBeInBoot ? " ECU-IN-BOOT" : "", "", static_cast<unsigned long>(s.elapsedMs / 1000UL));
        out.printf("[FLASHER]   %s\n", s.statusText);
        if (s.outputPath[0]) out.printf("[FLASHER]   file: %s\n", s.outputPath);
        return;
    }
    if (strcasecmp(args, "abort") == 0) {
        eng.requestAbort();
        out.println("[FLASHER] abort requested");
        return;
    }
    if (strncasecmp(args, "run ", 4) == 0) {
        const char* p = args + 4;
        while (*p == ' ') p++;
        FlashMode mode;
        if (strncasecmp(p, "backup", 6) == 0)            { mode = FLASH_MODE_READ_BACKUP; p += 6; }
        else if (strncasecmp(p, "read_backup", 11) == 0) { mode = FLASH_MODE_READ_BACKUP; p += 11; }
        else if (strncasecmp(p, "download", 8) == 0)     { mode = FLASH_MODE_DOWNLOAD;    p += 8; }
        else if (strncasecmp(p, "ident", 5) == 0)        { mode = FLASH_MODE_IDENT;       p += 5; }
        else if (strncasecmp(p, "dryrun", 6) == 0)       { mode = FLASH_MODE_DRY_RUN;     p += 6; }
        else if (strncasecmp(p, "verify", 6) == 0)       { mode = FLASH_MODE_DRY_RUN;     p += 6; }
        else if (strncasecmp(p, "patch", 5) == 0)        { mode = FLASH_MODE_PATCH;       p += 5; }
        else if (strncasecmp(p, "program", 7) == 0)      { mode = FLASH_MODE_PROGRAM;     p += 7; }
        else if (strncasecmp(p, "flash", 5) == 0)        { mode = FLASH_MODE_PROGRAM;     p += 5; }
        else { out.println("usage: flasher run download|backup|ident|verify|patch|flash <n>"); return; }
        while (*p == ' ') p++;
        uint32_t idx = 0;
        if (!flasherParseU32(p, idx)) { out.println("usage: flasher run download|backup|ident|verify|patch|flash <n>"); return; }
        if (!eng.isRunning() && pm.count() == 0U) pm.scan();
        String err;
        if (!eng.start(mode, idx, err)) { out.printf("[FLASHER] start failed: %s\n", err.c_str()); return; }
        out.printf("[FLASHER] %s started for package %lu - use 'flasher status'\n", flasherModeStr(mode),
                   static_cast<unsigned long>(idx));
        return;
    }
    if (eng.isRunning()) {   // scan/verify would release PSRAM images under the running engine
        out.println("[FLASHER] engine busy - 'flasher status' / 'flasher abort'");
        return;
    }
    if (strcasecmp(args, "scan") == 0) {
        const uint32_t t0 = millis();
        const FlashScanStatus st = pm.scan();
        const uint32_t dt = millis() - t0;
        if (st == FLASH_SCAN_NO_SD)     { out.println("[FLASHER] SD card not mounted"); return; }
        if (st == FLASH_SCAN_NO_MEMORY) { out.println("[FLASHER] out of memory"); return; }
        if (st == FLASH_SCAN_NO_ROOT)   { out.println("[FLASHER] " FLASHER_ROOT_DIR " not found (0 packages)"); return; }
        out.printf("[FLASHER] %u package(s), %u skipped, %lu ms\n", static_cast<unsigned>(pm.count()),
                   static_cast<unsigned>(pm.skippedCount() + pm.skippedOverflow()), static_cast<unsigned long>(dt));
        for (size_t i = 0; i < pm.count(); i++) {
            const FlashManifest* p = pm.get(i);
            out.printf("  [%u] %s  (%s, %s v%s) dir=%s tx=0x%03lX rx=0x%03lX flash=%luB segs=%u%s%s\n",
                       static_cast<unsigned>(i), p->title, p->id, p->module, p->version, p->dirName,
                       static_cast<unsigned long>(p->transport.txId), static_cast<unsigned long>(p->transport.rxId),
                       static_cast<unsigned long>(flasherManifestFlashBytes(*p)),
                       static_cast<unsigned>(p->segCount),
                       p->hasLoader ? " +loader" : "",
                       p->previewOnly ? " [PREVIEW]" : "");
        }
        for (size_t i = 0; i < pm.skippedCount(); i++) {
            const FlashSkippedPkg* s = pm.getSkipped(i);
            out.printf("  [skip] %s: %s\n", s->dirName, s->reason);
        }
        return;
    }
    if (strncasecmp(args, "verify", 6) == 0) {
        const char* num = args + 6;
        while (*num == ' ') num++;
        uint32_t idx = 0;
        if (!flasherParseU32(num, idx)) { out.println("usage: flasher verify <n>"); return; }
        if (pm.count() == 0U) pm.scan();
        const FlashManifest* p = pm.get(idx);
        if (!p) { out.printf("[FLASHER] no package %lu (run 'flasher scan')\n", static_cast<unsigned long>(idx)); return; }

        FlashSessionLog log;
        log.open(p->id);
        log.log("VERIFY package '%s' dir=%s", p->id, p->dirPath);
        const uint32_t t0 = millis();
        String err;
        const bool ok = pm.loadPackage(idx, err);
        const uint32_t dt = millis() - t0;
        if (ok) {
            const uint32_t payloadBytes = (p->segCount > 0U)
                                              ? (flasherManifestFlashBytes(*p) - (p->hasLoader ? p->loader.size : 0UL))
                                              : static_cast<uint32_t>(pm.appLen());
            log.log("PASS loader=%lu payload=%lu segs=%u bytes in %lu ms",
                    static_cast<unsigned long>(pm.loaderLen()),
                    static_cast<unsigned long>(payloadBytes),
                    static_cast<unsigned>(p->segCount),
                    static_cast<unsigned long>(dt));
            out.printf("[FLASHER] PASS '%s' loader=%lu payload=%lu segs=%u (%lu ms) - buffers released\n", p->id,
                       static_cast<unsigned long>(pm.loaderLen()),
                       static_cast<unsigned long>(payloadBytes),
                       static_cast<unsigned>(p->segCount),
                       static_cast<unsigned long>(dt));
        } else {
            log.log("FAIL %s", err.c_str());
            out.printf("[FLASHER] FAIL '%s': %s\n", p->id, err.c_str());
        }
        pm.releaseBuffers();
        const bool logged = log.close();
        out.printf("[FLASHER] session log %s: %s\n", logged ? "written" : "NOT written", log.path());
        return;
    }
    out.println("[FLASHER] unknown subcommand (try 'flasher help')");
}
