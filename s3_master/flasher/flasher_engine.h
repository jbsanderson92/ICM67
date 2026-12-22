// =============================================================================
// flasher_engine.h - GMLAN service programming state machine (async FreeRTOS task)
// -----------------------------------------------------------------------------
// Modes:
//   READ_BACKUP : $1A ident, $23 ReadMemoryByAddress of protocol.bootloader_dump_*
//                 -> /FLASHER/_DUMPS/<id>_backup.bin            (no erase / no write)
//   DRY_RUN     : PSRAM preload + CRC32 + internal_crc, $1A ping, security provider
//                 check -> "READY" report                        (no $A5 / no $34)
//   PROGRAM     : full service update ($28/$3E, $27, $A5, $34/$36 loader + app, $37/$20)
//
// The UI (Pass 3) polls getSnapshot(); everything else runs inside "Task_Flasher".
// =============================================================================
#ifndef S3_MASTER_FLASHER_ENGINE_H
#define S3_MASTER_FLASHER_ENGINE_H

#include <Arduino.h>
#include <stddef.h>
#include <stdint.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include "flasher_types.h"
#include "flasher_log.h"
#include "flasher_transport.h"

enum FlashMode : uint8_t {
    FLASH_MODE_READ_BACKUP = 0,
    FLASH_MODE_DRY_RUN     = 1,
    FLASH_MODE_PATCH       = 2,
    FLASH_MODE_PROGRAM     = 3,
    FLASH_MODE_DOWNLOAD    = 4,   // Non-destructive $27 + $23 dump -> /FLASHER/DUMPS/<MOD>_<PN>_<CAL>.bin
    FLASH_MODE_IDENT       = 5,   // Silent live $1A probe (updates UI badge cache, no $A5/$27/$34)
};

struct FlashLiveIdent {
    bool     probed;
    bool     responded;
    bool     hasEndModelPn;
    bool     hasCalPn;
    uint32_t endModelPn;
    uint32_t calPn;
    char     vin[18];
    uint32_t updatedMs;
};

enum FlashEngineState : uint8_t {
    FES_IDLE = 0,
    FES_PRELOAD,          // PSRAM load + CRC32 + internal_crc
    FES_BUS_OPEN,         // pause ICM67 traffic, enable RX stream
    FES_IDENT,            // $1A
    FES_DISABLE_COMM,     // $28 + start $3E
    FES_SECURITY,         // $27
    FES_VERIFY_TARGET,    // PN guard + $23 pre-patch / post-write byte-signature check
    FES_PROG_MODE,        // $A5 01 / 02 / sub
    FES_BITRATE,          // C6 prog bitrate switch
    FES_LOADER_DOWNLOAD,  // $34 + $36 loader
    FES_LOADER_EXEC,      // $36 80 (download-and-execute)
    FES_APP_ERASE,        // $34 app (erase pending)
    FES_APP_TRANSFER,     // $36 app blocks
    FES_FINALIZE,         // $37 / $20
    FES_READ_MEMORY,      // $23 blocks
    FES_SAVE_DUMP,        // SD write
    FES_RESTORE,          // bitrate restore / resume ICM67
    FES_DONE,
    FES_FAILED,
    FES_ABORTED,
};

const char* flasherModeStr(FlashMode m);
const char* flasherStateStr(FlashEngineState s);

struct FlashProgressSnapshot {
    FlashEngineState state;
    FlashMode        mode;
    uint8_t          busId;
    char             stageLabel[32];
    uint32_t         bytesDone;
    uint32_t         bytesTotal;
    uint8_t          percent;        // 0..100
    uint8_t          lastNrc;        // last negative response code (0 = none)
    char             statusText[112];
    bool             running;
    bool             finished;
    bool             success;
    bool             ecuMayBeInBoot; // PROGRAM failed after erase/programming mode entry
    uint32_t         startedMs;
    uint32_t         elapsedMs;
    char             pkgId[FLASHER_ID_LEN];
    char             outputPath[FLASHER_PATH_LEN];   // dump file (READ_BACKUP) or session log
    char             logPath[FLASHER_PATH_LEN];      // session log (always, once written)
    uint32_t         seq;            // increments on every update (cheap UI change detection)
};

class GmlanFlashEngine {
public:
    GmlanFlashEngine();
    // Starts the asynchronous job for package index pkgIdx of flasherPkgManager().
    bool start(FlashMode mode, size_t pkgIdx, String& err, int8_t enforcePartOverride = -1);
    void requestAbort();
    bool isRunning() const { return running_; }
    void getSnapshot(FlashProgressSnapshot& out) const;
    FlashProgressSnapshot getProgress() const { FlashProgressSnapshot s; getSnapshot(s); return s; }

    // ---- Live $1A identification cache (keyed by busId + txId for SD FLASHER badges) ----
    bool getCachedIdent(uint8_t busId, uint16_t txId, FlashLiveIdent& out) const;
    void clearIdentCache();
    void invalidateIdent(uint8_t busId, uint16_t txId);

    // ---- GMLAN framing helpers (constants live at the top of flasher_engine.cpp) ----
    static size_t buildRequestDownloadRequest(uint32_t addr, uint32_t size, uint8_t* out, size_t cap);
    static size_t buildTransferDataRequest(uint32_t addr, const uint8_t* data, size_t len, uint8_t* out, size_t cap);
    static size_t buildExecuteRequest(uint32_t addr, uint8_t* out, size_t cap);
    static size_t buildReadMemoryRequest(uint32_t addr, uint16_t size, uint8_t* out, size_t cap);
    static size_t stripReadMemoryHeader(uint32_t expectedAddr, const uint8_t* resp, size_t respLen,
                                        size_t expectedDataLen, const uint8_t*& dataOut);
    static size_t transferDataHeaderBytes();

private:
    struct Rm23Dialect {
        uint8_t  addrBytes;
        uint8_t  sizeBytes;
        uint16_t chunkBytes;
        uint8_t  echoAddrBytes;
    };

    struct IdentCacheSlot {
        bool           used;
        uint8_t        busId;
        uint16_t       txId;
        FlashLiveIdent ident;
    };

    static void taskEntry(void* arg);
    void run();
    bool runIdent();
    bool runReadBackup();
    bool runDownload();
    bool runDryRun();
    bool runPatch();
    bool runProgram();

    void recordCachedIdent(uint8_t busId, uint16_t txId, bool responded);
    void formatDownloadStem(char* stem, size_t cap, const char* suffix = nullptr) const;
    bool saveDumpBufferToSd(const char* dir, const char* stem, const uint8_t* buf, uint32_t size,
                            char* outPath, size_t outCap);
    bool probeRm23Dialect(uint32_t probeAddr, uint16_t probeLen, Rm23Dialect& out, String& errOut,
                          bool* serviceUnsupportedOut = nullptr);
    bool readMemoryWindow23Ex(uint32_t addr, uint8_t* out, size_t len, const Rm23Dialect& dialect,
                              uint32_t progBase, uint32_t progTotal, String& errOut,
                              size_t* partialBytesOut = nullptr);
    bool dumpCimVirtualized23(const char* targetDir);
    bool streamDownloadToSd(const char* dir, const char* stem, uint32_t addr, uint32_t size,
                            const Rm23Dialect& dialect, char* outPath, size_t outCap,
                            uint32_t& crcOut, String& errOut);

    bool isTcmSh7055Profile() const;
    bool isHcs12GbfStreamProfile() const;
    bool usesFunctionalA5() const;
    size_t buildRd34ForProfile(uint32_t addr, uint32_t size, uint8_t* out, size_t cap) const;
    size_t buildTd36ForProfile(uint8_t sub, uint32_t addr, const uint8_t* data, size_t len,
                               uint8_t* out, size_t cap) const;
    void writePostProgDidsBestEffort();

    bool stepPreload(bool loaderOnly = false);
    bool stepOpenBus(bool testerPresentPhysical);
    bool stepIdent(bool required);
    bool queryProgrammedState(bool failOnNonZero);
    bool stepDisableComm();
    bool stepSecurity(bool requireUnlock = true);
    bool readMemoryWindow23(uint32_t addr, uint8_t* out, size_t len, bool updateProgress, String& errOut);
    void logSignatureHexDiff(const FlashPatchSig& sig, const uint8_t* liveBytes, const uint8_t* expBytes);
    bool stepVerifyTargetAndSignatures(bool allowAlreadyPatched, bool& allAlreadyPatchedOut);
    bool stepVerifyPostWrite();
    bool stepProgrammingMode();
    bool stepDownload(const FlashFileSpec& spec, const uint8_t* buf, bool isLoader);
    bool stepDownloadSegments();
    bool stepFinalize();
    void sendReturnToNormalSequence(bool waitBootSettle);
    void bestEffortRecover();
    void closeBus();

    FlashReqResult doRequest(const uint8_t* req, size_t len, uint32_t p2StarMs = 0,
                             bool functional = false, uint32_t p2Ms = 0);
    bool gmlanRequest(const uint8_t* req, size_t len, const char* what,
                      uint32_t p2StarMs = 0, bool functional = false, uint32_t p2Ms = 0);
    void sleepWithKeepAlive(uint32_t ms);
    bool fail(const char* fmt, ...) __attribute__((format(printf, 2, 3)));
    void setState(FlashEngineState st, const char* label);
    void setStatus(const char* fmt, ...) __attribute__((format(printf, 2, 3)));
    void setProgress(uint32_t done, uint32_t total);
    bool abortRequested() const { return abort_; }
    static void waitHook(void* ctx);

    mutable portMUX_TYPE  mux_       = portMUX_INITIALIZER_UNLOCKED;
    FlashProgressSnapshot snap_{};
    volatile bool         running_   = false;
    volatile bool         abort_     = false;
    TaskHandle_t          task_      = nullptr;
    bool                  wdtSubscribed_ = false;

    FlashMode             mode_      = FLASH_MODE_DRY_RUN;
    size_t                pkgIdx_    = 0;
    FlashManifest&        m_;
    IsoTpFlashTransport   tp_;
    FlashSessionLog       log_;
    bool                  busOpen_   = false;
    bool                  commDisabled_      = false;
    bool                  progModeEntered_   = false;
    bool                  ecuMayBeInBoot_    = false;
    bool                  needNormalRestore_ = false;
    bool                  eraseStarted_      = false;
    bool                  securityDone_      = false;
    uint32_t              progressBase_    = 0;
    FlashReqResult        lastResult_      = FLASH_REQ_OK;

    bool                  hasLiveEndModelPn_ = false;
    bool                  hasLiveCalPn_      = false;
    uint32_t              liveEndModelPn_    = 0;
    uint32_t              liveCalPn_         = 0;
    char                  liveVin_[18]       = "";
    IdentCacheSlot        identCache_[16]{};

    uint8_t*              reqBuf_    = nullptr;   // PSRAM work buffers (allocated per job)
    uint8_t*              respBuf_   = nullptr;
    size_t                respLen_   = 0;
};

GmlanFlashEngine& flasherEngine();

#endif // S3_MASTER_FLASHER_ENGINE_H
