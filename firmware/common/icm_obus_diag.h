#ifndef ICM_OBUS_DIAG_H
#define ICM_OBUS_DIAG_H

#include <stdbool.h>
#include <stdint.h>

#include "../../user_config.h"
#include "../../shared_protocol.h"

// Software-only Virtual O-Bus (MOST25) & Tech 2 GMLAN diagnostic responder.
// HARDWARE CLARIFICATION: This build has NO physical audio passthrough and NO
// physical MOST/O-Bus optical hardware; O-Bus remains software-emulated on
// P-Bus (0x251..0x25A -> 0x651..0x65A / 0x551..0x55A) for 1:1 Tech 2 marriage
// and zero car/T8 DTCs.
struct IcmPersistedDiagDids {
    uint8_t testerSerial[10];
    uint8_t progDateBcd[4];
    uint8_t mostRingCfg[9];
    uint8_t marToken5A[4];
    uint8_t marToken5B[4];
};

class IcmObusDiagResponder {
public:
    using TxCanFn = bool (*)(uint16_t canId, const uint8_t data[8], uint8_t dlc, void* ctx);
    using ObusEventFn = void (*)(const IcmObusEventPayload& evt, void* ctx);
    using MarriageSyncFn = void (*)(const IcmMarriageSyncPayload& syncEvt, void* ctx);
    using DidChangedFn = void (*)(void* ctx);

    void init(bool isPbus,
              uint16_t obusMask,
              TxCanFn txFn,
              ObusEventFn evtFn,
              void* ctx,
              MarriageSyncFn marFn = nullptr);

    void setDidChangedCallback(DidChangedFn fn) { didChangedFn_ = fn; }
    void exportDids(IcmPersistedDiagDids& out) const;
    void importDids(const IcmPersistedDiagDids& in);
    void clearMarriageTokens();

    void setVin(const char* vin17);
    void setMarriageState(bool married, uint16_t codeA, uint16_t codeB);
    void setFakeMarriedMode(bool fake) { fakeMarried_ = fake; }
    void setPermissions(bool allowIcm2Diag247, bool allowObusProxy251);
    void setEnabled(bool en);
    bool isEnabled() const { return allowIcm2Diag247_ || allowObusProxy251_; }

    void tick(uint32_t nowMs);
    bool handleRxFrame(uint16_t canId, const uint8_t* data, uint8_t dlc, uint32_t nowMs);

    bool isNormalCommDisabled(uint32_t nowMs) const;
    bool isCommMuted28() const { return commMuted28_; }
    uint32_t queryCount() const { return queryCount_; }
    uint32_t rejectCount() const { return rejectCount_; }

private:
    struct IsoTpTxState {
        bool     active = false;
        uint16_t reqId = 0;
        uint16_t respId = 0;
        uint8_t  buf[64]{};
        uint8_t  totalLen = 0;
        uint8_t  offset = 0;
        uint8_t  seqNum = 1;
        uint32_t startedMs = 0;
    };

    struct IsoTpRxState {
        bool     active = false;
        uint16_t reqId = 0;
        uint16_t respId = 0;
        uint16_t uudtRespId = 0;
        bool     isObus = false;
        uint8_t  slot = 0;
        uint8_t  buf[64]{};
        uint16_t totalLen = 0;
        uint16_t rxLen = 0;
        uint8_t  nextSn = 1;
        uint32_t startedMs = 0;
    };

    bool sendSingleUsdt(uint16_t respId, uint8_t b1, uint8_t b2 = 0, uint8_t b3 = 0, uint8_t b4 = 0, uint8_t sfLen = 0);
    bool sendIsoTpPayload(uint16_t reqId, uint16_t respId, const uint8_t* payload, uint8_t len, uint32_t nowMs);
    void flushConsecutiveFrames();
    void emitObusEvent(uint16_t reqId, uint16_t respId, uint8_t sid, uint8_t subfunc, bool rejected, uint8_t nrc);
    void emitMarriageSync(IcmMarriageSyncAction act);
    void emitMarriageSyncWithCodes(IcmMarriageSyncAction act, uint16_t propA, uint16_t propB);
    void processDiagRequest(uint16_t reqId,
                            uint16_t usdtRespId,
                            uint16_t uudtRespId,
                            bool isObus,
                            uint8_t slot,
                            const uint8_t* req,
                            uint16_t reqLen,
                            uint32_t nowMs);
    void handleDidRead(uint16_t reqId, uint16_t respId, bool isObus, uint8_t slot, uint8_t did, uint32_t nowMs);
    void handleDidWrite(uint16_t respId, bool isObus, const uint8_t* req, uint16_t reqLen);

    bool           isPbus_           = true;
    bool           allowIcm2Diag247_ = false;
    bool           allowObusProxy251_= false;
    uint16_t       obusMask_         = VIRTUAL_OBUS_NODE_MASK;
    TxCanFn        txFn_             = nullptr;
    ObusEventFn    evtFn_            = nullptr;
    MarriageSyncFn marFn_            = nullptr;
    DidChangedFn   didChangedFn_     = nullptr;
    void*          ctx_              = nullptr;

    char           vin_[18]          = USER_VEHICLE_VIN;
    bool           married_          = false;
    bool           fakeMarried_      = false;
    uint16_t       codeA_            = 0;
    uint16_t       codeB_            = 0;
    bool           securityUnlocked_ = false;
    uint8_t        pendingSecLevel_  = 0;

    uint8_t        testerSerial_[10]{ 'T','E','C','H','2','_','9','4','4','0' };
    uint8_t        progDateBcd_[4]{ 0x20U, 0x05U, 0x01U, 0x01U };
    uint8_t        mostRingCfg_[9]{ 0x01U, 0x11U, 0x12U, 0x13U, 0x14U, 0x15U, 0x16U, 0x17U, 0x18U };
    uint8_t        marToken5A_[4]{};
    uint8_t        marToken5B_[4]{};

    bool           commMuted28_      = false;
    uint32_t       lastDiagMs_       = 0;
    uint32_t       queryCount_       = 0;
    uint32_t       rejectCount_      = 0;
    IsoTpTxState   isoTp_{};
    IsoTpRxState   isoTpRx_{};
};

#endif // ICM_OBUS_DIAG_H
