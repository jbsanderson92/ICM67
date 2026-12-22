// =============================================================================
// flasher_pkg.h - SD-card firmware package discovery, PSRAM preload & integrity
// -----------------------------------------------------------------------------
// Threading: a FlashPackageManager instance is NOT internally locked. Use it
// from a single task (the future flasher/UI task). All SD access is wrapped in
// short Spi2Guard(true) holds (<= FLASHER_SD_READ_CHUNK bytes) so the shared
// SPI2 LCD keeps rendering while packages are scanned or loaded.
// =============================================================================
#ifndef S3_MASTER_FLASHER_PKG_H
#define S3_MASTER_FLASHER_PKG_H

#include <Arduino.h>
#include <stddef.h>
#include <stdint.h>

#include "flasher_types.h"

// ---- Checksum primitives -------------------------------------------------------
// IEEE 802.3 CRC32 (poly 0xEDB88320 reflected, init/xorout 0xFFFFFFFF).
// Incremental use: crc = flasherCrc32Update(0, a, n); crc = flasherCrc32Update(crc, b, m);
uint32_t flasherCrc32Update(uint32_t crc, const uint8_t* buf, size_t len);
inline uint32_t flasherCrc32(const uint8_t* buf, size_t len) { return flasherCrc32Update(0U, buf, len); }

// CRC-16/MCRF4XX (poly 0x1021 reflected = 0x8408, init 0xFFFF, refin/refout, xorout 0x0000).
uint16_t flasherCrc16Mcrf4xxUpdate(uint16_t crc, const uint8_t* buf, size_t len);
inline uint16_t flasherCrc16Mcrf4xx(const uint8_t* buf, size_t len) { return flasherCrc16Mcrf4xxUpdate(0xFFFFU, buf, len); }

// Parse "0x245" / "0X0D0000" (hex) or "500000" (decimal) or a JSON-native integer
// string representation into a uint32_t. Rejects empty, trailing garbage, overflow.
bool flasherParseU32(const char* s, uint32_t& out);

// Create /FLASHER, /FLASHER/_LOGS, /FLASHER/_DUMPS and /FLASHER/BACKUPS if missing. SD must be mounted.
bool flasherEnsureDirs();

// Total bytes written by PROGRAM (loader + app or loader + all segments[]).
uint32_t flasherManifestFlashBytes(const FlashManifest& m);
// Build a legacy FlashFileSpec view of segments[i] (internal_crc NONE) for load/verify/download.
bool flasherSegmentFileSpec(const FlashManifest& m, size_t i, FlashFileSpec& out);
// Live $1A badge: "UPDATE AVAILABLE" / "UP TO DATE" / "CUSTOM PATCH WARNING" /
// "PREVIEW ONLY / HW MISMATCH" / "NO ECU RESPONSE".
const char* flasherPackageBadge(const FlashManifest& m, bool hasEndModel, uint32_t endModelPn,
                                bool hasCal, uint32_t calPn);
// True when the live End-Model PN is outside manifest compatible_hw[] and enforce_hw_match is set.
bool flasherHwMismatch(const FlashManifest& m, bool hasEndModel, uint32_t endModelPn);

// ---- Package manager -------------------------------------------------------------
class FlashPackageManager {
public:
    FlashPackageManager() = default;
    ~FlashPackageManager();
    FlashPackageManager(const FlashPackageManager&) = delete;
    FlashPackageManager& operator=(const FlashPackageManager&) = delete;

    // Discovery -------------------------------------------------------------------
    // Rescans /FLASHER/*/manifest.json. Previously loaded buffers are released.
    FlashScanStatus scan();
    size_t               count() const { return count_; }
    const FlashManifest* get(size_t idx) const;
    const FlashManifest* findById(const char* id, size_t* outIdx = nullptr) const;
    size_t               skippedCount() const { return skippedCount_; }
    const FlashSkippedPkg* getSkipped(size_t idx) const;
    uint32_t             skippedOverflow() const { return skippedOverflow_; } // skips beyond list cap

    // PSRAM preload + verification --------------------------------------------------
    // Loads loader.bin (if present) and app.bin of package idx fully into PSRAM and
    // verifies size, IEEE CRC32, internal checksum and declared bank CRCs.
    // On ANY failure all buffers are released and false is returned.
    bool loadPackage(size_t idx, String& errOut);
    void releaseBuffers();

    bool                 isLoaded() const { return loadedIdx_ >= 0; }
    const FlashManifest* loadedManifest() const;
    const uint8_t*       loaderBuf() const { return loaderBuf_; }
    size_t               loaderLen() const { return loaderLen_; }
    const uint8_t*       appBuf() const { return appBuf_; }
    size_t               appLen() const { return appLen_; }
    const uint8_t*       segBuf(size_t i) const { return i < FLASHER_MAX_SEGMENTS ? segBuf_[i] : nullptr; }
    size_t               segLen(size_t i) const { return i < FLASHER_MAX_SEGMENTS ? segLen_[i] : 0U; }

    // Stateless helpers (exposed for self-test / future transport layer) -------------
    // Parse manifest JSON text into out (dirName/dirPath left untouched).
    static bool parseManifest(const char* json, size_t len, FlashManifest& out, String& errOut);

    // Verify an in-memory image against its manifest entry: exact size, CRC32,
    // internal checksum (spec.internalCrc) and declared bank CRCs. 'label' is used in
    // error messages ("loader"/"app").
    static bool verifyImage(const FlashFileSpec& spec, const char* label,
                            const uint8_t* buf, size_t len, String& errOut);

    // Pluggable internal checksum dispatcher.
    //   ""/"NONE"            -> true
    //   "CIM_3BANK_MCRF4XX"  -> 3-bank CRC-16/MCRF4XX vs. big-endian header buf[0..5]
    //   anything else        -> false ("unsupported internal_crc")
    static bool verifyInternalChecksum(const char* type, const uint8_t* buf, size_t len, String& errOut);

    // Recompute & write internal checksum header in-place (used by FLASH_MODE_PATCH after live buffer patching).
    static bool updateInternalChecksum(const char* type, uint8_t* buf, size_t len, String& errOut);

    // For "CIM_3BANK_MCRF4XX": cross-check the manifest's optional bank_crcs[] against
    // the image header. Other types: declared bank_crcs are not interpretable -> error
    // if present (prevents silently ignoring an author's intent).
    static bool verifyDeclaredBankCrcs(const FlashFileSpec& spec, const uint8_t* buf, size_t len, String& errOut);

private:
    bool ensureTables();
    void clearScan();
    void addSkipped(const char* dirName, const char* reason);
    bool loadFile(const FlashManifest& m, const FlashFileSpec& spec, const char* label,
                  uint8_t*& outBuf, size_t& outLen, String& errOut);

    FlashManifest*   pkgs_            = nullptr;   // PSRAM table [FLASHER_MAX_PACKAGES]
    FlashSkippedPkg* skipped_         = nullptr;   // PSRAM table [FLASHER_MAX_SKIPPED]
    size_t           count_           = 0;
    size_t           skippedCount_    = 0;
    uint32_t         skippedOverflow_ = 0;

    int              loadedIdx_       = -1;
    uint8_t*         loaderBuf_       = nullptr;
    size_t           loaderLen_       = 0;
    uint8_t*         appBuf_          = nullptr;
    size_t           appLen_          = 0;
    uint8_t*         segBuf_[FLASHER_MAX_SEGMENTS] = {};
    size_t           segLen_[FLASHER_MAX_SEGMENTS] = {};
};

// Process-wide instance used by the CLI and (later) the flasher UI/transport.
FlashPackageManager& flasherPkgManager();

// Lightweight self-test (no SD access): JSON parsing, hex parsing, IEEE CRC32,
// CRC-16/MCRF4XX check values and CIM_3BANK_MCRF4XX pass/fail on 1-bit flips.
// Prints a report to 'out' and returns true when every check passes.
bool flasherRunPkgSelfTest(Print& out = Serial);

// Serial CLI glue. 'args' is the text after "flasher": "test" | "scan" | "verify <n>" | "help".
void flasherCliCommand(const char* args, Print& out = Serial);

#endif // S3_MASTER_FLASHER_PKG_H
