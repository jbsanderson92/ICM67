#include "icm_gocan_scanner.h"
#include <string.h>

void IcmGocanScanner::init(uint8_t busId,
                           const GocanNodeDef* nodes,
                           size_t nodeCount,
                           CanTxFn txFn,
                           IcmRouter* router,
                           void* ctx) {
    busId_        = busId;
    nodes_        = nodes;
    nodeCount_    = nodeCount;
    txFn_         = txFn;
    router_       = router;
    ctx_          = ctx;
    state_        = ST_IDLE;
    nodeIdx_      = 0;
    lastDtcCount_ = 0;
}

void IcmGocanScanner::startScan(uint8_t statusMask, uint32_t nowMs) {
    if (!nodes_ || nodeCount_ == 0U || !txFn_) {
        emitDone(ICM_DIAG_SCAN_ALL, 2U);
        return;
    }
    statusMask_    = (statusMask == 0U) ? 0x1AU : statusMask;
    state_         = ST_SCAN_SEND;
    nodeIdx_       = 0;
    curNodeHeard_  = false;
    ecusHeard_     = 0;
    dtcsFound_     = 0;
    milActive_     = 0;
    seenNodeCount_ = 0;
    nextTxMs_      = nowMs;
}

void IcmGocanScanner::startClear(uint16_t currentRpm, uint32_t nowMs) {
    if (currentRpm > 0U) {
        emitDone(ICM_DIAG_CLEAR_ALL, 1U); // ABORTED_RPM_GT_0
        return;
    }
    if (!nodes_ || nodeCount_ == 0U || !txFn_) {
        emitDone(ICM_DIAG_CLEAR_ALL, 2U);
        return;
    }
    state_        = ST_CLEAR_SEND;
    nodeIdx_      = 0;
    curNodeHeard_ = false;
    ecusHeard_    = 0;
    dtcsFound_    = 0;
    milActive_    = 0;
    nextTxMs_     = nowMs;
}

bool IcmGocanScanner::isDuplicateInNode(uint16_t raw, uint8_t ft) const {
    for (uint8_t i = 0; i < seenNodeCount_; i++) {
        if (seenNode_[i].raw == raw && seenNode_[i].ft == ft) {
            return true;
        }
    }
    return false;
}

void IcmGocanScanner::recordInNode(uint16_t raw, uint8_t ft) {
    if (seenNodeCount_ < MAX_NODE_DTCS) {
        seenNode_[seenNodeCount_++] = { raw, ft };
    }
}

void IcmGocanScanner::emitDone(uint8_t cmd, uint8_t opResult) {
    if (!router_) return;
    IcmDiagDonePayload done{};
    done.bus_id     = busId_;
    done.op_result  = opResult;
    done.ecus_heard = ecusHeard_;
    done.dtcs_found = dtcsFound_;
    done.mil_active = milActive_;
    done.cmd        = cmd;
    router_->send(ICM_NODE_S3_MASTER, ICM_MSG_DIAG_DONE, ICM_FLAG_HIGH_PRIO, &done, sizeof(done));
}

void IcmGocanScanner::advanceOrFinishScan(uint32_t nowMs) {
    if (curNodeHeard_ && ecusHeard_ < 255U) {
        ecusHeard_++;
    }
    nodeIdx_++;
    curNodeHeard_  = false;
    seenNodeCount_ = 0;
    if (nodeIdx_ >= nodeCount_) {
        state_        = ST_IDLE;
        lastDtcCount_ = dtcsFound_;
        emitDone(ICM_DIAG_SCAN_ALL, 0U);
    } else {
        state_    = ST_SCAN_SEND;
        nextTxMs_ = nowMs + 15UL;
    }
}

void IcmGocanScanner::advanceOrFinishClear(uint32_t nowMs) {
    if (curNodeHeard_ && ecusHeard_ < 255U) {
        ecusHeard_++;
    }
    nodeIdx_++;
    curNodeHeard_ = false;
    if (nodeIdx_ >= nodeCount_) {
        state_        = ST_IDLE;
        lastDtcCount_ = 0U;
        emitDone(ICM_DIAG_CLEAR_ALL, 0U);
    } else {
        state_    = ST_CLEAR_SEND;
        nextTxMs_ = nowMs + 15UL;
    }
}

void IcmGocanScanner::onCanRx(uint16_t id, const uint8_t* data, uint8_t dlc, uint32_t nowMs) {
    if (state_ == ST_IDLE || !data || !nodes_ || nodeIdx_ >= nodeCount_) return;
    const GocanNodeDef& node = nodes_[nodeIdx_];

    if (state_ == ST_SCAN_WAIT) {
        if (id == node.usdt_id && dlc >= 2U) {
            curNodeHeard_ = true;
            const uint8_t pci = data[0];
            if ((pci & 0xF0U) == 0x00U && dlc >= 4U && data[1] == 0x7FU && data[2] == 0xA9U) {
                if (data[3] == 0x78U) {
                    // ResponsePending: keep waiting for UUDT stream
                    deadlineMs_ = nowMs + 1200UL;
                } else {
                    // Negative response (unsupported / conditionsNotCorrect) -> move on
                    advanceOrFinishScan(nowMs);
                }
            }
            return;
        }

        if (id == node.uudt_id && dlc >= 5U) {
            curNodeHeard_ = true;
            // End-of-DTC marker: 81 00 00 00 7E (or any 00 00 DTC bytes)
            if (data[1] == 0x00U && data[2] == 0x00U) {
                advanceOrFinishScan(nowMs);
                return;
            }

            const uint16_t raw = static_cast<uint16_t>((static_cast<uint16_t>(data[1]) << 8) | data[2]);
            const uint8_t  ft  = data[3];
            const uint8_t  st  = data[4];
            if (!isDuplicateInNode(raw, ft)) {
                recordInNode(raw, ft);
                if (dtcsFound_ < 255U) dtcsFound_++;
                if ((st & 0x80U) != 0U) milActive_ = 1U;

                if (router_) {
                    IcmDiagDtcPayload pkt{};
                    pkt.bus_id = busId_;
                    strncpy(pkt.ecu_tag, node.tag, sizeof(pkt.ecu_tag) - 1U);
                    pkt.ecu_tag[sizeof(pkt.ecu_tag) - 1U] = '\0';
                    pkt.req_id       = node.req_id;
                    pkt.dtc_raw      = raw;
                    pkt.failure_type = ft;
                    pkt.status       = st;
                    router_->send(ICM_NODE_S3_MASTER, ICM_MSG_DIAG_DTC, ICM_FLAG_HIGH_PRIO, &pkt, sizeof(pkt));
                }
            }
            deadlineMs_ = nowMs + 320UL;
        }
        return;
    }

    if (state_ == ST_CLEAR_WAIT && id == node.usdt_id && dlc >= 2U) {
        curNodeHeard_ = true;
        if (dlc >= 4U && data[1] == 0x7FU && data[2] == 0x04U && data[3] == 0x78U) {
            deadlineMs_ = nowMs + 1000UL;
            return;
        }
        if (data[1] == 0x44U || (dlc >= 3U && data[1] == 0x7FU && data[2] == 0x04U)) {
            advanceOrFinishClear(nowMs);
        }
    }
}

void IcmGocanScanner::tick(uint32_t nowMs) {
    if (state_ == ST_IDLE || !nodes_ || nodeIdx_ >= nodeCount_ || !txFn_) return;

    if (state_ == ST_SCAN_SEND) {
        if (static_cast<int32_t>(nowMs - nextTxMs_) < 0) return;
        const uint8_t req[8] = { 0x03U, 0xA9U, 0x81U, statusMask_, 0x00U, 0x00U, 0x00U, 0x00U };
        curNodeHeard_  = false;
        seenNodeCount_ = 0;
        if (txFn_(nodes_[nodeIdx_].req_id, req, 8U, ctx_)) {
            state_      = ST_SCAN_WAIT;
            deadlineMs_ = nowMs + 220UL;
        } else {
            advanceOrFinishScan(nowMs);
        }
        return;
    }

    if (state_ == ST_SCAN_WAIT) {
        if (static_cast<int32_t>(nowMs - deadlineMs_) >= 0) {
            advanceOrFinishScan(nowMs);
        }
        return;
    }

    if (state_ == ST_CLEAR_SEND) {
        if (static_cast<int32_t>(nowMs - nextTxMs_) < 0) return;
        const uint8_t req[8] = { 0x01U, 0x04U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U };
        curNodeHeard_ = false;
        if (txFn_(nodes_[nodeIdx_].req_id, req, 8U, ctx_)) {
            state_      = ST_CLEAR_WAIT;
            deadlineMs_ = nowMs + 180UL;
        } else {
            advanceOrFinishClear(nowMs);
        }
        return;
    }

    if (state_ == ST_CLEAR_WAIT) {
        if (static_cast<int32_t>(nowMs - deadlineMs_) >= 0) {
            advanceOrFinishClear(nowMs);
        }
    }
}
