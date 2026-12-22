// =============================================================================
// tcm_mod/tcm_mod_standalone.h - Standalone TCM Mod (AW55-50SN / SH7055) App
// -----------------------------------------------------------------------------
// Hosted inside icm2_ui's standalone shell chrome (ICM_BOOT_TCM_MOD /
// ICM2_SHELL_TCM_MOD). All calibration buffers (base_cal 64 KB, work_cal 64 KB,
// 64 KB+20B verify/readback scratch, file catalog, ECU diag state) are allocated
// dynamically in OPI PSRAM on entry and freed cleanly before esp_restart().
// =============================================================================
#ifndef S3_MASTER_TCM_MOD_STANDALONE_H
#define S3_MASTER_TCM_MOD_STANDALONE_H

#include <stddef.h>
#include <stdint.h>
#include "tcm_aw55_codec.h"

class IcmLinkPort;
class IcmRouter;

static constexpr const char* TCM_MOD_ROOT_DIR   = "/TCM_TUNES";
static constexpr const char* TCM_MOD_BACKUP_DIR = "/TCM_TUNES/BACKUPS";
static constexpr size_t      TCM_MOD_MAX_FILES  = 40U;
static constexpr size_t      TCM_MOD_MAX_DTCS   = 16U;

enum TcmFileSourceKind : uint8_t {
    TCM_FILE_TUNE_DIR   = 0,   // /TCM_TUNES/*.bin or *.gbf
    TCM_FILE_BACKUP_DIR = 1,   // /TCM_TUNES/BACKUPS/*.bin or *.gbf
    TCM_FILE_SPS_IMPORT = 2    // /FLASHER/TCM_*/cal_m03_*.bin (1-tap import)
};

struct TcmFileCatalogEntry {
    TcmFileSourceKind kind;
    bool              isGbf;
    bool              isStockProtected;
    uint32_t          sizeBytes;
    char              displayName[36];
    char              fullPath[96];
};

enum TcmEcuJobKind : uint8_t {
    TCM_JOB_NONE         = 0,
    TCM_JOB_READ_BACKUP  = 1,   // $1A IDs + live 64 KB $23 read -> /TCM_TUNES/BACKUPS/ECU_LIVE_*.bin
    TCM_JOB_READ_DTCS    = 2,   // $A9 81 (UUDT 0x5E9/0x5EA) + OBD $03/$07
    TCM_JOB_CLEAR_DTCS   = 3,   // Physical $04 (fallback $A4/$14) + re-verify
    TCM_JOB_RESET_ADAPT  = 4,   // RPM=0, Speed=0 -> $27 (0x032F) -> $AE 08 33
    TCM_JOB_DRY_RUN      = 5,   // Full pre-flash verification (backup, csum, clamps, live OS PN, Vbat)
    TCM_JOB_FLASH_CAL    = 6    // Module 03 64 KB cal-only flash ($28 -> func $A5 -> $27 -> $34 -> $36 -> $3B -> $20)
};

struct TcmDtcItem {
    uint16_t raw;
    uint8_t  status;
    char     code[8];
    char     desc[44];
};

struct TcmEcuLiveSnapshot {
    TcmEcuJobKind activeJob;
    TcmEcuJobKind lastJob;
    bool          jobRunning;
    bool          flashLocked;          // true between $28/$A5 and $20 restore (EXIT locked)
    bool          lastJobOk;
    uint8_t       progressPct;          // 0..100
    uint16_t      detectedTxId;         // 0x7E1 or 0x7E2 (0 if not yet detected)
    uint16_t      detectedRxId;         // 0x7E9 or 0x7EA
    bool          identValid;
    char          liveVin[18];
    char          liveHwPn[17];
    char          liveOsPn[17];
    char          liveCalPn[17];
    char          liveAlpha[4];
    char          liveProgDate[12];
    bool          rm23Supported;
    bool          dryRunPassed;
    bool          ecmTrafficDetected;   // true if 0x110 or 0x7E8 seen on P-Bus (blocks bench override)
    bool          benchHarnessOverride; // allowed ONLY when !ecmTrafficDetected
    uint8_t       dtcCount;
    TcmDtcItem    dtcs[TCM_MOD_MAX_DTCS];
    char          stageText[44];
    char          statusLine1[64];
    char          statusLine2[64];
    uint32_t      seq;
};

struct TcmModWorkspace {
    uint8_t              baseCal[TCM_AW55_CAL_SIZE];
    uint8_t              workCal[TCM_AW55_CAL_SIZE];
    uint8_t              scratch[TCM_AW55_GBF_TOTAL_SIZE];

    bool                 calLoaded;
    char                 loadedPath[96];
    char                 loadedStem[40];
    TcmCalHeaderInfo     calInfo;
    TcmModParams         params;
    TcmPointOverrides    overrides;
    TcmRebuildStats      stats;

    // Ironclad fail-closed Auto-Backup gate state
    bool                 goldenBackupVerified;
    bool                 sessionBackupVerified;
    bool                 backupFailedLocked;
    char                 lastBackupName[56];
    char                 statusBanner[64];
    uint8_t              saveSlotIdx;    // 0=PRESET NAME, 1..9=MOD1..MOD9

    // File catalog (/TCM_TUNES, /TCM_TUNES/BACKUPS, /FLASHER/TCM_*)
    bool                 filesScanned;
    bool                 allowOver330Nm; // Explicit advanced toggle: false = cap at 330 Nm, true = allow up to 360 Nm
    size_t               fileCount;
    TcmFileCatalogEntry  files[TCM_MOD_MAX_FILES];
};

// ---- Lifecycle ---------------------------------------------------------------
void            tcmModStandaloneRun(IcmLinkPort* c6Port, IcmRouter* router);
TcmModWorkspace* tcmModWs();            // PSRAM workspace pointer (allocated at standalone boot)
void            tcmModFreeWorkspace();

// ---- File Catalog, Load, Save & Pre-Save/Flash Auto-Backup Gate --------------
bool            tcmModScanFiles();
bool            tcmModAutoLoadInitial();
bool            tcmModLoadFile(const char* fullPath, char* msgOut, size_t msgCap);
bool            tcmModRestoreStockBaseline(char* msgOut, size_t msgCap);
bool            tcmModIsModified();
bool            tcmModResetToDefaultInRam(char* msgOut, size_t msgCap);

// Executed ONLY when isModified == true AND user taps [ SAVE ] or [ FLASH TO TCM ].
// Creates <CalPN>_GOLDEN_STOCK.bin (once per Cal PN if missing) and at most ONE pre-save backup per session.
bool            tcmModGateBeforeEditOrFlash(bool* outCreatedNewBackup, char* msgOut, size_t msgCap);

// Saves tuned calibration to /TCM_TUNES/<CalPN>_<PresetOrSlot>.bin AND .gbf (never overwrites *_stock or BACKUPS).
bool            tcmModSaveTunedCalibration(char* msgOut, size_t msgCap);

// ---- Safe Edit Mutators (all gated by tcmModGateBeforeEditOrFlash) -----------
bool            tcmModSelectPreset(TcmModPreset preset, bool* outNewBackup, char* msgOut, size_t msgCap);
bool            tcmModCommitEditedParams(const TcmModParams& nextParams,
                                         const TcmPointOverrides* nextOverrides,
                                         bool* outNewBackup, char* msgOut, size_t msgCap);

// ---- Live P-Bus ECU Diagnostics & Module-03 Cal-Only Flasher -----------------
void            tcmModCopyEcuSnapshot(TcmEcuLiveSnapshot& out);
bool            tcmModJobRunning();
bool            tcmModFlashLocked();
bool            tcmModEcmVehicleTrafficSeen();
bool            tcmModToggleBenchOverride(char* msgOut, size_t msgCap);
bool            tcmModStartEcuJob(TcmEcuJobKind job, char* errOut, size_t errCap);
void            tcmModRequestAbortJob();
void            tcmModFormatGearLabel(uint8_t gearPrndm, char* out, size_t cap);

#endif // S3_MASTER_TCM_MOD_STANDALONE_H
