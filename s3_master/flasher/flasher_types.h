// =============================================================================
// flasher_types.h - SD-card firmware package manager: shared types & limits
// -----------------------------------------------------------------------------
// Pass 1 scope: storage, manifest model, PSRAM preload & integrity checks.
// Transport (CAN) and UI are intentionally NOT part of this layer.
//
// SD layout:
//   /FLASHER/<package_dir>/manifest.json   (+ loader.bin / app.bin ...)
//   /FLASHER/_LOGS/                        (session logs, reserved)
//   /FLASHER/_DUMPS/                       (bootloader dumps, reserved)
//   Any directory whose name starts with '_' (or '.') is never a package.
// =============================================================================
#ifndef S3_MASTER_FLASHER_TYPES_H
#define S3_MASTER_FLASHER_TYPES_H

#include <stddef.h>
#include <stdint.h>

// ---- SD paths ---------------------------------------------------------------
#define FLASHER_ROOT_DIR             "/FLASHER"
#define FLASHER_LOG_DIR              "/FLASHER/_LOGS"
#define FLASHER_DUMP_DIR             "/FLASHER/_DUMPS"
#define FLASHER_MANIFEST_NAME        "manifest.json"

// ---- Limits -----------------------------------------------------------------
#define FLASHER_SCHEMA_VERSION       1U
#define FLASHER_MAX_PACKAGES         32U
#define FLASHER_MAX_SKIPPED          16U
#define FLASHER_MAX_MANIFEST_BYTES   (16UL * 1024UL)
#define FLASHER_MAX_FILE_BYTES       (4UL * 1024UL * 1024UL)
#define FLASHER_MAX_BANK_CRCS        8U
#define FLASHER_SD_READ_CHUNK        4096U   // bytes per Spi2Guard hold during reads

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
    bool     securityOptional;
};

struct FlashProtocolSpec {
    char     type[FLASHER_TAG_LEN];
    uint8_t  enterProgSub;
    uint16_t chunkSize;
    uint32_t eraseTimeoutMs;
    bool     hasBootloaderDump;
    uint32_t bootloaderDumpAddr;
    uint32_t bootloaderDumpSize;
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

    bool               hasLoader;                    // == loader.present
    FlashFileSpec      loader;
    FlashFileSpec      app;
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
