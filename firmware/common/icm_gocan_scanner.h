#ifndef ICM_COMMON_GOCAN_SCANNER_H
#define ICM_COMMON_GOCAN_SCANNER_H

#include <stddef.h>
#include <stdint.h>

#include "../../shared_protocol.h"
#include "icm_link.h"

struct GocanNodeDef {
    const char* tag;
    uint16_t    req_id;
    uint16_t    usdt_id;
    uint16_t    uudt_id;
};

class IcmGocanScanner {
public:
    using CanTxFn = bool (*)(uint16_t canId, const uint8_t data[8], uint8_t dlc, void* ctx);

    void init(uint8_t busId,
              const GocanNodeDef* nodes,
              size_t nodeCount,
              CanTxFn txFn,
              IcmRouter* router,
              void* ctx);

    void startScan(uint8_t statusMask, uint32_t nowMs);
    void startClear(uint16_t currentRpm, uint32_t nowMs);
    void abort() { state_ = ST_IDLE; }
    void onCanRx(uint16_t id, const uint8_t* data, uint8_t dlc, uint32_t nowMs);
    void tick(uint32_t nowMs);

    bool isBusy() const { return state_ != ST_IDLE; }
    uint8_t lastDtcCount() const { return lastDtcCount_; }

private:
    enum State : uint8_t {
        ST_IDLE = 0,
        ST_SCAN_SEND,
        ST_SCAN_WAIT,
        ST_CLEAR_SEND,
        ST_CLEAR_WAIT
    };

    static constexpr size_t MAX_NODE_DTCS = 16;

    struct SeenDtc {
        uint16_t raw;
        uint8_t  ft;
    };

    void advanceOrFinishScan(uint32_t nowMs);
    void advanceOrFinishClear(uint32_t nowMs);
    void emitDone(uint8_t cmd, uint8_t opResult);
    bool isDuplicateInNode(uint16_t raw, uint8_t ft) const;
    void recordInNode(uint16_t raw, uint8_t ft);

    uint8_t             busId_          = ICM_BUS_NONE;
    const GocanNodeDef* nodes_          = nullptr;
    size_t              nodeCount_      = 0;
    CanTxFn             txFn_           = nullptr;
    IcmRouter*          router_         = nullptr;
    void*               ctx_            = nullptr;

    State               state_          = ST_IDLE;
    size_t              nodeIdx_        = 0;
    uint8_t             statusMask_     = 0x1AU;
    uint32_t            deadlineMs_     = 0;
    uint32_t            nextTxMs_       = 0;
    bool                curNodeHeard_   = false;
    uint8_t             ecusHeard_      = 0;
    uint8_t             dtcsFound_      = 0;
    uint8_t             milActive_      = 0;
    uint8_t             lastDtcCount_   = 0;
    SeenDtc             seenNode_[MAX_NODE_DTCS]{};
    uint8_t             seenNodeCount_  = 0;
};

#endif // ICM_COMMON_GOCAN_SCANNER_H
