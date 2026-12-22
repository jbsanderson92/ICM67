// =============================================================================
// saab_diag_engine.h - Native Saab Tech 2 Engine (SaabDiagVM + /saab_diag/ Shards)
// -----------------------------------------------------------------------------
// Bridges SaabDiag::SaabDiagVM (GMLAN ISO-TP + KWP2000 stub) over the 1 Mbps
// COBS UART link to c6_pbus_hpd (500 kbps P-Bus) and c6_ibus_rtc (33.333 kbps
// SW-CAN I-Bus + Melexis TH8056 12V HVWU), loads /saab_diag/manifest.json and
// on-demand /saab_diag/modules/<id>.json shards in PSRAM, and runs all blocking
// diagnostic transactions on a background worker task so the 60 FPS StripCanvas
// UI never stalls.
// =============================================================================
#ifndef S3_MASTER_SAAB_DIAG_ENGINE_H
#define S3_MASTER_SAAB_DIAG_ENGINE_H

#include <Arduino.h>
#include <stddef.h>
#include <stdint.h>

#include "../psram_ring.h"     // CanLogRecord + shared_protocol.h
#include "../shared_state.h"
#include "SaabDiagVM.h"
#include "../build_profile.h"

class IcmRouter;

static constexpr size_t SAAB_DIAG_MAX_MODULES  = 56U;
static constexpr size_t SAAB_DIAG_MAX_DTCS     = 48U;
static constexpr size_t SAAB_DIAG_MAX_PIDS     = 36U;
static constexpr size_t SAAB_DIAG_MAX_ACTS     = 24U;
static constexpr size_t SAAB_DIAG_MAX_CFGS     = 72U;
static constexpr size_t SAAB_DIAG_MAX_CFG_OPTS = 60U;
static constexpr size_t SAAB_DIAG_MAX_EEP_FILES = 24U;
static constexpr size_t SAAB_DIAG_MAX_VIN_SYNC  = 24U;

enum SaabDiagKeyWizStage : uint8_t {
    SD_KWIZ_IDLE = 0,
    SD_KWIZ_WAIT_KEY_ON,
    SD_KWIZ_WAIT_REMOTE,
    SD_KWIZ_DONE,
    SD_KWIZ_ERROR
};

enum SaabDiagAddCimChainStage : uint8_t {
    SD_CIM_CHAIN_NONE = 0,
    SD_CIM_CHAIN_PROMPT_SAS,
    SD_CIM_CHAIN_PROMPT_SCL,
    SD_CIM_CHAIN_DONE
};

struct SaabDiagVinSyncTargetInfo {
    char              code[8];
    char              name[28];
    char              moduleId[28];
    SaabDiag::BusType bus;
    uint16_t          reqId;
    uint16_t          respId;
};

struct SaabDiagCimNvmBlockView {
    uint8_t  blockId;
    uint8_t  len;
    uint16_t ramAddr;
    uint16_t ee1;
    uint16_t ee2;
    bool     dualCopy;
    bool     crc1Ok;
    bool     crc2Ok;
    bool     clearedOnVirgin;
    uint16_t storedCrc1;
    uint16_t calcCrc1;
    uint16_t storedCrc2;
    uint16_t calcCrc2;
    char     label[24];
};

struct SaabDiagSecurityView {
    // Live interlock snapshot
    bool     interlockOk;
    bool     keyOn;
    uint16_t rpm;
    uint16_t speedKph10;
    uint16_t batteryMv;
    char     interlockMsg[48];

    // Workflow 1: Body / Audio / Cluster Marriage & VIN Sync ($1A/$3B 4A..4C, $3B 90)
    bool     masksValid;
    uint8_t  mask4A;
    uint8_t  mask4B;
    uint8_t  mask4C;
    uint8_t  edit4A;
    uint8_t  edit4B;
    uint8_t  edit4C;
    uint8_t  liveTargetOnline[SAAB_DIAG_MAX_VIN_SYNC];
    uint8_t  liveTargetVinState[SAAB_DIAG_MAX_VIN_SYNC]; // 0=unknown, 1=match, 2=mismatch, 3=err
    bool     miuOdoValid;
    uint32_t miuOdoKm;
    char     chassisVin[18];
    char     lastVinSyncSummary[64];

    // Workflow 2: Immobilizer Marriage (Add ECM / Virgin CIM + T8 Key Rescue)
    bool                     immoProbed;
    char                     cimVin[18];
    char                     ecmVin[18];
    uint8_t                  cimKeyCount;
    bool                     cimIsVirgin;
    bool                     addEcmOilReminder;
    SaabDiagAddCimChainStage addCimChainStage;
    char                     immoStepLog[4][56];

    // Workflow 3: Guided Hitag2 (PCF7946) Key & Remote Wizard ($1A 44/45, $3B 60/42/67/61, $AE 03)
    bool                 keysValid;
    uint8_t              keyCount;
    uint8_t              keyIds[5][4];
    uint8_t              remoteSlots[5][4];
    uint8_t              pinBytes[4];
    bool                 pinFromSas;
    bool                 pinAuthed;
    SaabDiagKeyWizStage  keyStage;
    uint8_t              currentKeySlot;
    uint8_t              lastNrc;
    char                 keyPrompt[72];

    // Workflow 4: Offline CIM NVM (512-byte) CIM EEPROM Inspector & Provisioner
    uint8_t                  eepFileCount;
    char                     eepFiles[SAAB_DIAG_MAX_EEP_FILES][40];
    bool                     eepLoaded;
    bool                     eepWordSwapped;
    bool                     eepXorMasked;
    uint8_t                  eepValidCrcs24;
    uint8_t                  eepPin4[4];
    char                     loadedEepName[40];
    char                     eepVin[18];
    uint8_t                  eepKeyCount;
    uint8_t                  eepKeyIds[5][4];
    uint8_t                  eepCrcOkCount;
    SaabDiagCimNvmBlockView  blocks[16];
    char                     lastVirginSavedPath[56];

    // Public Mode: In-Vehicle Key-Authenticated CIM Backup & Release
    bool                     inCarKeyAuthed04E5;
    bool                     inCarBackupVerified;
    char                     inCarBackupPath[56];
    char                     inCarReleaseStatus[64];

};

// Era filter values: 0..5 match SaabDiag::VehicleEra; 6 = ALL ERAS
static constexpr uint8_t SAAB_DIAG_ERA_ALL     = 6U;
static constexpr uint8_t SAAB_DIAG_ERA_COUNT   = 7U;

struct SaabDiagModuleSummary {
    char                   moduleId[36];
    char                   code[12];
    char                   name[44];
    char                   shardFile[56];
    SaabDiag::BusType      bus;
    SaabDiag::ProtocolType proto;
    uint8_t                eraMask;    // bit (1 << uint8_t(VehicleEra))
    uint16_t               reqId;
    uint16_t               respId;
    uint16_t               uudtId;
    uint16_t               wakeupId;
    bool                   presentOnCar;
    uint8_t                cntPids;
    uint8_t                cntActs;
    uint8_t                cntCfg3B;
    uint8_t                cntProcs;
};

struct SaabDiagDtcView {
    char     code[8];
    uint16_t rawCode;
    uint8_t  symptomByte;
    uint8_t  statusByte;
    char     stateStr[16];
    char     symptomStr[48];
    char     desc[64];
};

struct SaabDiagPidView {
    char    name[44];
    uint8_t service;
    uint16_t didOrPid;
    char    unit[16];
    bool    hasValue;
    bool    ok;
    char    formatted[64];
};

struct SaabDiagActuatorView {
    char     name[48];
    uint8_t  service;
    uint8_t  cpid;
    char     activateHex[16];
    char     releaseHex[16];
    uint16_t keepAliveMs;
};

struct SaabDiagCfgItemView {
    char    name[48];
    uint8_t did;
    uint8_t didLen;
    uint8_t byteIdx;
    uint8_t bitmask;
    bool    verified;
    bool    readOnlyPreview;
    bool    requiresSec27;
    uint8_t optionCount;
};

struct SaabDiagCfgOptionView {
    char    key[36];
    char    hexStr[8];
    uint8_t maskedVal;
};

struct SaabDiagCfgEditView {
    int                       cfgIdx;
    bool                      readValid;
    bool                      readOk;
    uint8_t                   did;
    uint8_t                   byteIdx;
    uint8_t                   bitmask;
    bool                      verified;
    bool                      readOnlyPreview;
    uint8_t                   rawLen;
    uint8_t                   rawBytes[32];
    uint8_t                   currentMasked;
    char                      currentLabel[64];
    uint8_t                   optionCount;
    int                       matchedOptIdx;
    SaabDiagCfgOptionView     options[SAAB_DIAG_MAX_CFG_OPTS];
    bool                      hasWriteResult;
    SaabDiag::ConfigWriteResult writeResult;
};

struct SaabDiagIdentView {
    bool identRead;
    bool anyOk;
    char vin90[20];
    char systemName97[24];
    char hwPnC1[20];
    char swEndPnCB[20];
    char swPnC2[20];
    char basePnCC[20];
    char alphaCode[16];
    char progDate99[16];
    char shopSerial98[24];
    char ecuAddrB0[12];
    char diagState9A[16];
};

struct SaabDiagActiveModuleView {
    bool                   loaded;
    bool                   commOk;
    char                   moduleId[36];
    char                   code[12];
    char                   name[44];
    SaabDiag::BusType      bus;
    SaabDiag::ProtocolType proto;
    uint32_t               baudRate;
    uint16_t               reqId;
    uint16_t               respId;
    uint16_t               uudtId;
    uint16_t               wakeupId;
    uint16_t               keepAliveMs;
    uint8_t                dtcStatusMask;

    SaabDiagIdentView      ident;

    uint8_t                pidCount;
    SaabDiagPidView        pids[SAAB_DIAG_MAX_PIDS];

    uint8_t                actCount;
    int8_t                 activeActIdx;   // -1 when idle, >=0 while $AE active + $3E running
    SaabDiagActuatorView   acts[SAAB_DIAG_MAX_ACTS];

    uint8_t                cfgCount;
    SaabDiagCfgItemView    cfgs[SAAB_DIAG_MAX_CFGS];

    bool                   dtcScanned;
    uint8_t                dtcCount;
    SaabDiagDtcView        dtcs[SAAB_DIAG_MAX_DTCS];

    SaabDiagCfgEditView    cfgEdit;
};

struct SaabDiagStatusView {
    bool                   manifestLoaded;
    bool                   manifestErr;
    bool                   sdMounted;
    bool                   shardErr;
    bool                   busy;
    bool                   keepAliveActive;
    bool                   vehicleDetected;
    bool                   presenceChecked;
    int16_t                lastOpenModIdx;
    uint32_t               stateSeq;
    char                   statusText[64];
    char                   missingPath[64];
    char                   detectedVin[18];
    uint16_t               detectedYear;
    SaabDiag::VehicleEra   detectedEra;
    uint8_t                selectedEraFilter;   // Locked to detectedEra (0xFF when no vehicle detected)
    uint8_t                totalModules;
    uint8_t                presentModules;
};

// ---- Core 0 UART / CAN hooks (mirrors flasher_transport.h) ------------------
bool saabDiagBusSessionActive();
bool saabDiagBusStreamWanted(uint8_t busId);
void saabDiagOnCanRecord(const CanLogRecord& rec);
void saabDiagOnBroadcastVin(const char* vin17);
void saabDiagOnCanTxAck(const IcmCanTxAckPayload& ack);
void saabDiagOnBitrateReply(const uint8_t* payload, uint8_t len);
void saabDiagServiceUart(IcmRouter& router);

// ---- UI Session & Command API (called from Core 1 UI task) ------------------
bool saabDiagEnterSession(const char* hintVin, bool autoScanModules = true);
void saabDiagExitSession();
void saabDiagRequestLoadManifest(const char* hintVin);
void saabDiagSetEraFilter(uint8_t eraFilter);
void saabDiagRequestAutoDetectVin();
void saabDiagRequestOpenModule(int manifestModIdx);
void saabDiagRequestCloseModule();
void saabDiagRequestReadIdent();
void saabDiagRequestReadDtcs();
void saabDiagRequestClearDtcs();
void saabDiagRequestPollPids(uint8_t startIdx, uint8_t count);
void saabDiagRequestActuator(uint8_t actIdx, bool activate);
void saabDiagRequestReleaseActuator();
void saabDiagRequestReadCfg3B(uint8_t cfgIdx);
void saabDiagRequestWriteCfg3B(uint8_t cfgIdx, uint8_t optIdx, bool forcePreview);

// ---- Security / Marriage / Keys / CIM NVM Wizard API (non-blocking) --------
void   saabDiagCopySecurityView(SaabDiagSecurityView& out);
size_t saabDiagVinSyncTargetCount();
bool   saabDiagGetVinSyncTarget(size_t idx, SaabDiagVinSyncTargetInfo& out);
const char* saabDiagEcuMaskBitLabel(uint8_t didOffset, uint8_t bit);

// Workflow 1: Module Marriage & VIN Sync
bool saabDiagRequestReadMarriageMasks();
bool saabDiagRequestWriteMarriageMasks(uint8_t m4A, uint8_t m4B, uint8_t m4C);
bool saabDiagRequestSyncModuleVin(uint8_t targetIdx);
bool saabDiagRequestSyncSelectedVins(uint32_t targetMask);
bool saabDiagRequestSyncMiuOdometer(uint32_t newKm);

// Workflow 2: Immobilizer Marriage (ECM <-> CIM) + SCL / SAS
bool saabDiagRequestImmoProbe();
bool saabDiagRequestMarryEcmToCim();
bool saabDiagRequestMarryVirginCimFromEcm(bool writeEditedMasks, uint8_t m4A, uint8_t m4B, uint8_t m4C);
bool saabDiagRequestCimSclPair(bool enableLatch);
bool saabDiagRequestCimSasZeroCal();
void saabDiagAdvanceAddCimChain(SaabDiagAddCimChainStage nextStage);

// Workflow 3: Hitag2 (PCF7946) Key & Remote Wizard
bool saabDiagRequestReadKeysAndRemotes();
bool saabDiagRequestAuthCimPin(const uint8_t pin4[4]);
bool saabDiagRequestEraseCimKeys();
bool saabDiagRequestKeyWizStart(bool usePin, const uint8_t pin4[4]);
bool saabDiagRequestKeyWizProgramCurrent();
bool saabDiagRequestKeyWizNextKey();
bool saabDiagRequestKeyWizFinish();
bool saabDiagRequestSyncKeysToT8();

// Workflow 4: CIM NVM Backup, In-Vehicle Release & Offline CIM NVM Codec
bool saabDiagRequestScanCimEepromDir();
bool saabDiagRequestLoadCimEepromFile(uint8_t fileIdx);
bool saabDiagRequestDumpCimShadow23();
bool saabDiagRequestSaveVirginCimEeprom();
bool saabDiagRequestProvisionSdCimEeprom(bool keepVin, bool keepScl);
bool saabDiagRequestInCarCimBackup23();
bool saabDiagRequestInCarCimRelease(bool keepScl);


// ---- Fast Thread-Safe View Readers (PSRAM-backed, non-blocking) -------------
uint32_t    saabDiagStateSeq();
void        saabDiagCopyStatus(SaabDiagStatusView& out);
size_t      saabDiagCopyFilteredModules(uint8_t eraFilter, SaabDiagModuleSummary* out, size_t maxOut, int* outManifestIndices);
bool        saabDiagCopyActiveModule(SaabDiagActiveModuleView& out);
const char* saabDiagEraShortLabel(uint8_t eraFilter);
const char* saabDiagBusShortLabel(SaabDiag::BusType bus);

#endif // S3_MASTER_SAAB_DIAG_ENGINE_H
