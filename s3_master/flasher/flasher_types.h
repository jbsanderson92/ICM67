// =============================================================================
// flasher_types.h - SD-card firmware package manager: shared types & limits
// -----------------------------------------------------------------------------
// Pass 1 scope: storage, manifest model, PSRAM preload & integrity checks.
// Transport (CAN) and UI are intentionally NOT part of this layer.
//
// SD layout:
//   /FLASHER/<package_dir>/manifest.json   (+ loader.bin / app.bin ...)
//   /FLASHER/LOGS/                         (session logs, reserved)
//   /FLASHER/DUMPS/                        (downloaded firmware dumps, reserved)
//   Any directory whose name starts with '_' (or '.') is never a package.
// =============================================================================
#ifndef S3_MASTER_FLASHER_TYPES_H
#define S3_MASTER_FLASHER_TYPES_H

#include <stddef.h>
#include <stdint.h>

// ---- SD paths ---------------------------------------------------------------
#define FLASHER_ROOT_DIR             "/FLASHER"
#define FLASHER_LOG_DIR              "/FLASHER/LOGS"
#define FLASHER_DUMP_DIR             "/FLASHER/DUMPS"
#define FLASHER_BACKUP_DIR           "/FLASHER/BACKUPS"
#define FLASHER_MANIFEST_NAME        "manifest.json"

// ---- Limits -----------------------------------------------------------------
#define FLASHER_SCHEMA_VERSION       1U
#define FLASHER_MAX_PACKAGES         32U
#define FLASHER_MAX_SKIPPED          16U
#define FLASHER_MAX_MANIFEST_BYTES   (16UL * 1024UL)
#define FLASHER_MAX_FILE_BYTES       (4UL * 1024UL * 1024UL)
#define FLASHER_MAX_BANK_CRCS        8U
#define FLASHER_MAX_PATCH_SIGS       4U
#define FLASHER_MAX_PATCH_SIG_BYTES  24U
#define FLASHER_MAX_GBF_HDR_BYTES    140U   // GM GBF header: 12 + 8*N (up to 16 regions = 140 B)
#define FLASHER_SD_READ_CHUNK        4096U   // bytes per Spi2Guard hold during reads
#define FLASHER_MAX_SEGMENTS         16U     // manifest segments[] flash regions (app + calibration)
#define FLASHER_MAX_COMPAT_HW        4U
#define FLASHER_MAX_CAL_PNS          4U
#define FLASHER_MAX_DL_REGIONS       8U      // manifest download_regions[] ($23 DOWNLOAD FIRMWARE)
#define FLASHER_BADGE_LEN            32U

// ---- String field capacities (incl. NUL) -------------------------------------
#define FLASHER_ID_LEN               48U
#define FLASHER_TITLE_LEN            64U
#define FLASHER_MODULE_LEN           16U
#define FLASHER_PART_LEN             24U
#define FLASHER_VERSION_LEN          16U
#define FLASHER_DESC_LEN             160U
#define FLASHER_WARN_LEN             160U
#define FLASHER_DIRNAME_LEN          48U
#define FLASHER_PATH_LEN             128U
#define FLASHER_FILENAME_LEN         64U
#define FLASHER_TAG_LEN              32U   // bus / algo / order / protocol type / crc type
#define FLASHER_REASON_LEN           96U

// Internal checksum type identifiers (manifest files.*.internal_crc)
#define FLASHER_ICRC_NONE            "NONE"
#define FLASHER_ICRC_CIM_3BANK       "CIM_3BANK_MCRF4XX"
#define FLASHER_CIM_APP_SIZE         0x2BE00UL   // 179,712 bytes

// ---- Manifest model -----------------------------------------------------------
struct FlashFileSpec {
    bool     present;                               // false => entry omitted from manifest
    char     path[FLASHER_FILENAME_LEN];            // relative to package dir (sanitized)
    uint32_t addr;
    uint32_t size;
    uint32_t crc32;                                 // IEEE 802.3 (reflected 0xEDB88320)
    char     internalCrc[FLASHER_TAG_LEN];          // "" / "NONE" / "CIM_3BANK_MCRF4XX" ...
    uint16_t bankCrcs[FLASHER_MAX_BANK_CRCS];       // optional declared per-bank checksums
    uint8_t  bankCrcCount;
    uint8_t  gbfHdr[FLASHER_MAX_GBF_HDR_BYTES];     // optional raw GM GBF header for SPS stream profiles
    uint8_t  gbfHdrLen;
    uint32_t xferBase;                              // optional SPS F1 wire base address (default 0)
    uint32_t rd34Size;                              // optional SPS F2 RequestDownload size (default 0 in stream mode)
    uint8_t  rd34SizeBytes;                         // optional $34 size byte width (2, 3 or 4, 0 => profile default)
    uint8_t  td36Sub;                               // optional $36 subfunction (0x80 or 0x00)
    bool     hasTd36Sub;
};

// One ordered $34/$36 flash region from manifest segments[] (stage flash_app / flash_calibration).
enum FlashSegRole : uint8_t {
    FLASH_SEG_APP = 1,
    FLASH_SEG_CAL = 2,
};

struct FlashSegmentSpec {
    char     path[FLASHER_FILENAME_LEN];
    uint32_t addr;
    uint32_t size;
    uint32_t crc32;
    uint8_t  role;       // FlashSegRole
    uint8_t  moduleId;   // GM SPS module id (1 = application, 2+ = calibration)
    uint8_t  gbfHdr[FLASHER_MAX_GBF_HDR_BYTES]; // optional raw GM GBF header (first region of moduleId)
    uint8_t  gbfHdrLen;
    uint32_t xferBase;                          // optional SPS F1 wire base address (default 0)
    uint32_t rd34Size;                          // optional SPS F2 RequestDownload size
    uint8_t  rd34SizeBytes;                     // optional $34 size byte width (2, 3 or 4)
    uint8_t  td36Sub;                           // optional $36 subfunction (0x80 or 0x00)
    bool     hasTd36Sub;
};

struct FlashRegionSpec {
    uint32_t addr;
    uint32_t size;
};

struct FlashTransportSpec {
    char     bus[FLASHER_TAG_LEN];                  // "P-BUS" / "I-BUS" ...
    uint32_t bitrate;
    uint32_t progBitrate;
    uint32_t txId;
    uint32_t rxId;
    uint32_t funcId;
    bool     hasFuncId;
    bool     disablePeers;
    uint16_t testerPresentMs;
};

struct FlashSecuritySpec {
    char     algo[FLASHER_TAG_LEN];
    uint8_t  level;
    char     order[FLASHER_TAG_LEN];
    bool     hasStaticKey;
    uint16_t staticKey;
    bool     hasSecAlgo;
    uint16_t secAlgo;
    bool     hasAltSecAlgo;
    uint16_t altSecAlgo;
    bool     securityOptional;
};

struct FlashProtocolSpec {
    char     type[FLASHER_TAG_LEN];
    uint8_t  enterProgSub;
    uint16_t chunkSize;
    uint32_t eraseTimeoutMs;
    bool     functionalA5;
    bool     hasBootloaderDump;
    uint32_t bootloaderDumpAddr;
    uint32_t bootloaderDumpSize;
};

struct FlashPatchSig {
    char     name[FLASHER_TAG_LEN];
    uint32_t addr;
    uint8_t  expected[FLASHER_MAX_PATCH_SIG_BYTES];
    uint8_t  patched[FLASHER_MAX_PATCH_SIG_BYTES];
    uint8_t  len;
};

struct FlashManifest {
    uint8_t            schema;
    char               id[FLASHER_ID_LEN];
    char               title[FLASHER_TITLE_LEN];
    char               module[FLASHER_MODULE_LEN];
    char               partNumber[FLASHER_PART_LEN];
    char               version[FLASHER_VERSION_LEN];
    char               description[FLASHER_DESC_LEN];
    char               warning[FLASHER_WARN_LEN];

    char               dirName[FLASHER_DIRNAME_LEN]; // e.g. "CIM_12842079"
    char               dirPath[FLASHER_PATH_LEN];    // e.g. "/FLASHER/CIM_12842079"

    FlashTransportSpec transport;
    FlashSecuritySpec  security;
    FlashProtocolSpec  protocol;

    bool               enforcePartMatch;
    uint8_t            patchSigCount;
    FlashPatchSig      patchSigs[FLASHER_MAX_PATCH_SIGS];

    bool               hasLoader;                    // == loader.present
    FlashFileSpec      loader;
    FlashFileSpec      app;                          // legacy single image (present=false for segments-only)

    // ---- SPS multi-region / package metadata (sps_packager.py) ----
    bool               programSupported;             // manifest program_supported (default true)
    bool               previewOnly;                  // preview_only / !program_supported / undecoded segments
    bool               customImage;                  // modified image (custom / patch package)
    bool               enforceHwMatch;               // refuse PROGRAM when live $1A CB not in compatHw[]
    char               notice[FLASHER_WARN_LEN];
    uint8_t            segCount;                     // 0 = legacy files.app path
    FlashSegmentSpec   segs[FLASHER_MAX_SEGMENTS];
    uint8_t            compatHwCount;
    uint32_t           compatHw[FLASHER_MAX_COMPAT_HW];
    uint8_t            calPnCount;
    uint32_t           calPns[FLASHER_MAX_CAL_PNS];
    uint8_t            dlRegionCount;
    FlashRegionSpec    dlRegions[FLASHER_MAX_DL_REGIONS];
};

// A package directory that was found but rejected during scan.
struct FlashSkippedPkg {
    char dirName[FLASHER_DIRNAME_LEN];
    char reason[FLASHER_REASON_LEN];
};

// Result of a scan() call.
enum FlashScanStatus : uint8_t {
    FLASH_SCAN_OK = 0,
    FLASH_SCAN_NO_SD,
    FLASH_SCAN_NO_ROOT,       // /FLASHER missing (not an error: zero packages)
    FLASH_SCAN_NO_MEMORY,
};

#endif // S3_MASTER_FLASHER_TYPES_H
