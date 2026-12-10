#include "icm_obus_diag.h"
#include <stdio.h>
#include <string.h>

// Software-only Virtual O-Bus (MOST25) & Tech 2 GMLAN responder:
// NO physical audio passthrough and NO physical MOST/O-Bus optical hardware.
namespace {

const char* obusSlotSystemName(uint8_t slot) {
    switch (slot) {
        case 0: return "EHU";
        case 1: return "CDF";
        case 2: return "AMP1";
        case 3: return "AMP2";
        case 4: return "CDCR";
        case 5: return "DVD";
        case 6: return "CU";
        case 7: return "DAB";
        case 8: return "AUX1";
        case 9: return "AUX2";
        default: return "OBUS";
    }
}

uint32_t obusSlotPartNumber(uint8_t slot) {
    switch (slot) {
        case 0: return 12801089UL; // EHU (US single/changer)
        case 1: return 12802522UL; // CDF
        case 2: return 12757370UL; // AMP1
        case 3: return 12757371UL; // AMP2
        case 4: return 12803982UL; // CDCR
        case 5: return 12802115UL; // DVD
        case 6: return 12805541UL; // CU / PU
        case 7: return 12769718UL; // DAB
        default: return 12798850UL + slot;
    }
}

uint32_t obusSlotBasePartNumber(uint8_t slot) {
    switch (slot) {
        case 0: return 12798853UL; // EHU base
        case 1: return 12798854UL; // CDF base
        case 2: return 12798856UL; // AMP1 base
        case 3: return 12798857UL; // AMP2 base
        case 4: return 12798855UL; // CDCR base
        case 5: return 12792829UL; // DVD base
        case 6: return 12798922UL; // CU / PU base
        case 7: return 12798858UL; // DAB base
        default: return 12798860UL + slot;
    }
}

void obusSlotAlphaCode(uint8_t slot, char out[2], bool base) {
    const char* a = "AA";
    if (!base) {
        switch (slot) {
            case 0: a = "MA"; break; // EHU
            case 1: a = "BA"; break; // CDF
            case 5: a = "BA"; break; // DVD
            case 6: a = "BA"; break; // CU/PU
            default: a = "AA"; break;
        }
    } else {
        switch (slot) {
            case 5: a = "GA"; break; // DVD base
            case 6: a = "03"; break; // CU/PU base
            default: a = "AA"; break;
        }
    }
    out[0] = a[0];
    out[1] = a[1];
}

void writeBe32(uint8_t* dst, uint32_t v) {
    dst[0] = static_cast<uint8_t>((v >> 24) & 0xFFU);
    dst[1] = static_cast<uint8_t>((v >> 16) & 0xFFU);
    dst[2] = static_cast<uint8_t>((v >> 8) & 0xFFU);
    dst[3] = static_cast<uint8_t>(v & 0xFFU);
}

} // namespace

void IcmObusDiagResponder::init(bool isPbus,
                                uint16_t obusMask,
                                TxCanFn txFn,
                                ObusEventFn evtFn,
                                void* ctx,
                                MarriageSyncFn marFn) {
    isPbus_            = isPbus;
    allowIcm2Diag247_  = false;
    allowObusProxy251_ = false;
    obusMask_          = obusMask;
    txFn_              = txFn;
    evtFn_             = evtFn;
    marFn_             = marFn;
    ctx_               = ctx;
    commMuted28_       = false;
    fakeMarried_       = false;
    securityUnlocked_  = false;
    pendingSecLevel_   = 0U;
    lastDiagMs_        = 0;
    queryCount_        = 0;
    rejectCount_       = 0;
    isoTp_             = IsoTpTxState{};
    isoTpRx_           = IsoTpRxState{};
    strncpy(vin_, USER_VEHICLE_VIN, 17);
    vin_[17]           = '\0';
}

void IcmObusDiagResponder::setVin(const char* vin17) {
    if (!vin17 || strlen(vin17) < 11) return;
    strncpy(vin_, vin17, 17);
    vin_[17] = '\0';
}

void IcmObusDiagResponder::setMarriageState(bool married, uint16_t codeA, uint16_t codeB) {
    married_ = married;
    codeA_   = codeA;
    codeB_   = codeB;
}

void IcmObusDiagResponder::exportDids(IcmPersistedDiagDids& out) const {
    memcpy(out.testerSerial, testerSerial_, sizeof(testerSerial_));
    memcpy(out.progDateBcd,  progDateBcd_,  sizeof(progDateBcd_));
    memcpy(out.mostRingCfg,  mostRingCfg_,  sizeof(mostRingCfg_));
    memcpy(out.marToken5A,   marToken5A_,   sizeof(marToken5A_));
    memcpy(out.marToken5B,   marToken5B_,   sizeof(marToken5B_));
}

void IcmObusDiagResponder::importDids(const IcmPersistedDiagDids& in) {
    memcpy(testerSerial_, in.testerSerial, sizeof(testerSerial_));
    memcpy(progDateBcd_,  in.progDateBcd,  sizeof(progDateBcd_));
    memcpy(mostRingCfg_,  in.mostRingCfg,  sizeof(mostRingCfg_));
    memcpy(marToken5A_,   in.marToken5A,   sizeof(marToken5A_));
    memcpy(marToken5B_,   in.marToken5B,   sizeof(marToken5B_));
}

void IcmObusDiagResponder::clearMarriageTokens() {
    memset(marToken5A_, 0, sizeof(marToken5A_));
    memset(marToken5B_, 0, sizeof(marToken5B_));
}

void IcmObusDiagResponder::setPermissions(bool allowIcm2Diag247, bool allowObusProxy251) {
    allowIcm2Diag247_  = allowIcm2Diag247;
    allowObusProxy251_ = isPbus_ && allowObusProxy251;
    if (!isEnabled()) {
        isoTp_.active     = false;
        isoTpRx_.active   = false;
        commMuted28_      = false;
        securityUnlocked_ = false;
    }
}

void IcmObusDiagResponder::setEnabled(bool en) {
    setPermissions(en, en);
}

bool IcmObusDiagResponder::isNormalCommDisabled(uint32_t nowMs) const {
    if (!commMuted28_ || lastDiagMs_ == 0U) return false;
    return icm_elapsed_ms(nowMs, lastDiagMs_) < 15000UL;
}

void IcmObusDiagResponder::tick(uint32_t nowMs) {
    if (!isEnabled()) return;
    if (commMuted28_ && lastDiagMs_ != 0U && (nowMs - lastDiagMs_ >= 15000UL)) {
        commMuted28_      = false;
        securityUnlocked_ = false;
    }
    if (isoTp_.active && (nowMs - isoTp_.startedMs >= 1000UL)) {
        isoTp_.active = false;
    }
    if (isoTpRx_.active && (nowMs - isoTpRx_.startedMs >= 1000UL)) {
        isoTpRx_.active = false;
    }
}

bool IcmObusDiagResponder::sendSingleUsdt(uint16_t respId,
                                          uint8_t b1,
                                          uint8_t b2,
                                          uint8_t b3,
                                          uint8_t b4,
                                          uint8_t sfLen) {
    if (!txFn_) return false;
    uint8_t out[8] = {};
    out[0] = (sfLen > 0U) ? sfLen : 1U;
    out[1] = b1;
    out[2] = b2;
    out[3] = b3;
    out[4] = b4;
    return txFn_(respId, out, 8, ctx_);
}

bool IcmObusDiagResponder::sendIsoTpPayload(uint16_t reqId,
                                            uint16_t respId,
                                            const uint8_t* payload,
                                            uint8_t len,
                                            uint32_t nowMs) {
    if (!txFn_ || len == 0U) return false;
    if (len <= 7U) {
        uint8_t out[8] = {};
        out[0] = len;
        memcpy(&out[1], payload, len);
        return txFn_(respId, out, 8, ctx_);
    }

    if (len > sizeof(isoTp_.buf)) len = sizeof(isoTp_.buf);
    isoTp_.active    = true;
    isoTp_.reqId     = reqId;
    isoTp_.respId    = respId;
    isoTp_.totalLen  = len;
    isoTp_.offset    = 6U;
    isoTp_.seqNum    = 1U;
    isoTp_.startedMs = nowMs;
    memcpy(isoTp_.buf, payload, len);

    uint8_t ff[8] = {};
    ff[0] = static_cast<uint8_t>(0x10U | ((len >> 8) & 0x0FU));
    ff[1] = static_cast<uint8_t>(len & 0xFFU);
    memcpy(&ff[2], payload, 6U);
    return txFn_(respId, ff, 8, ctx_);
}

void IcmObusDiagResponder::flushConsecutiveFrames() {
    if (!isoTp_.active || !txFn_) return;
    while (isoTp_.offset < isoTp_.totalLen) {
        uint8_t cf[8] = {};
        cf[0] = static_cast<uint8_t>(0x20U | (isoTp_.seqNum & 0x0FU));
        uint8_t remain = static_cast<uint8_t>(isoTp_.totalLen - isoTp_.offset);
        uint8_t chunk = (remain > 7U) ? 7U : remain;
        memcpy(&cf[1], &isoTp_.buf[isoTp_.offset], chunk);
        txFn_(isoTp_.respId, cf, 8, ctx_);
        isoTp_.offset = static_cast<uint8_t>(isoTp_.offset + chunk);
        isoTp_.seqNum = static_cast<uint8_t>((isoTp_.seqNum + 1U) & 0x0FU);
    }
    isoTp_.active = false;
}

void IcmObusDiagResponder::emitObusEvent(uint16_t reqId,
                                         uint16_t respId,
                                         uint8_t sid,
                                         uint8_t subfunc,
                                         bool rejected,
                                         uint8_t nrc) {
    if (!evtFn_) return;
    IcmObusEventPayload evt{};
    evt.req_id       = reqId;
    evt.resp_id      = respId;
    evt.sid          = sid;
    evt.subfunc      = subfunc;
    evt.was_rejected = rejected ? 1U : 0U;
    evt.nrc_code     = nrc;
    evtFn_(evt, ctx_);
}

void IcmObusDiagResponder::emitMarriageSyncWithCodes(IcmMarriageSyncAction act,
                                                   uint16_t propA,
                                                   uint16_t propB) {
    if (!marFn_) return;
    IcmMarriageSyncPayload p{};
    p.action  = static_cast<uint8_t>(act);
    p.married = married_ ? 1U : 0U;
    p.code_a  = propA;
    p.code_b  = propB;
    memcpy(p.vin, vin_, 18);
    marFn_(p, ctx_);
}

void IcmObusDiagResponder::emitMarriageSync(IcmMarriageSyncAction act) {
    emitMarriageSyncWithCodes(act, codeA_, codeB_);
}

void IcmObusDiagResponder::handleDidRead(uint16_t reqId,
                                         uint16_t respId,
                                         bool isObus,
                                         uint8_t slot,
                                         uint8_t did,
                                         uint32_t nowMs) {
    uint8_t buf[40] = {};
    buf[0] = 0x5AU;
    buf[1] = did;

    switch (did) {
        case 0x90: // VIN (17 ASCII chars)
            memcpy(&buf[2], vin_, 17);
            sendIsoTpPayload(reqId, respId, buf, 19, nowMs);
            break;

        case 0xCB: { // End-Model Part Number (4B BE)
            const uint32_t pn = isObus ? obusSlotPartNumber(slot) : 12782531UL;
            writeBe32(&buf[2], pn);
            sendIsoTpPayload(reqId, respId, buf, 6, nowMs);
            break;
        }

        case 0xCC: { // Base Part Number (4B BE)
            const uint32_t pn = isObus ? obusSlotBasePartNumber(slot) : 12802400UL;
            writeBe32(&buf[2], pn);
            sendIsoTpPayload(reqId, respId, buf, 6, nowMs);
            break;
        }

        case 0xDB: { // End-Model Alpha Code (2B ASCII)
            if (isObus) {
                char a[2]{};
                obusSlotAlphaCode(slot, a, false);
                buf[2] = static_cast<uint8_t>(a[0]);
                buf[3] = static_cast<uint8_t>(a[1]);
            } else {
                buf[2] = 'A';
                buf[3] = 'A';
            }
            sendIsoTpPayload(reqId, respId, buf, 4, nowMs);
            break;
        }

        case 0xDC: { // Base Alpha Code (2B ASCII)
            if (isObus) {
                char a[2]{};
                obusSlotAlphaCode(slot, a, true);
                buf[2] = static_cast<uint8_t>(a[0]);
                buf[3] = static_cast<uint8_t>(a[1]);
            } else {
                buf[2] = 'B';
                buf[3] = 'A';
            }
            sendIsoTpPayload(reqId, respId, buf, 4, nowMs);
            break;
        }

        case 0x97: { // System Name
            const char* name = isObus ? obusSlotSystemName(slot) : "ICM2";
            size_t n = strlen(name);
            if (n > 16U) n = 16U;
            memcpy(&buf[2], name, n);
            sendIsoTpPayload(reqId, respId, buf, static_cast<uint8_t>(2U + n), nowMs);
            break;
        }

        case 0x98: // Tester Serial / Shop Code (10B)
            memcpy(&buf[2], testerSerial_, 10);
            sendIsoTpPayload(reqId, respId, buf, 12, nowMs);
            break;

        case 0x99: // Programming Date BCD (4B)
            memcpy(&buf[2], progDateBcd_, 4);
            sendIsoTpPayload(reqId, respId, buf, 6, nowMs);
            break;

        case 0x9A: // ECU Configuration ID (2B)
            buf[2] = 0x00U;
            buf[3] = isObus ? static_cast<uint8_t>(0x11U + slot) : 0x47U;
            sendIsoTpPayload(reqId, respId, buf, 4, nowMs);
            break;

        case 0x92: // Supplier Code / Hardware Info (4B)
            buf[2] = 'S';
            buf[3] = 'A';
            buf[4] = 'A';
            buf[5] = 'B';
            sendIsoTpPayload(reqId, respId, buf, 6, nowMs);
            break;

        case 0xB0: // GMLAN Physical ECU Source Address (1B)
            buf[2] = isObus ? static_cast<uint8_t>(0x51U + slot) : 0x47U;
            sendIsoTpPayload(reqId, respId, buf, 3, nowMs);
            break;

        case 0xB2: // MEC / Mfg Traceability (5B)
        case 0xBA: // Calibration / Variant Info (5B)
            sendIsoTpPayload(reqId, respId, buf, 7, nowMs);
            break;

        case 0xB9: // HW/SW Qualifier (2B)
        case 0xD1:
            sendIsoTpPayload(reqId, respId, buf, 4, nowMs);
            break;

        case 0xC1: // SW Version (4B)
            buf[2] = 0x02U;
            buf[3] = 0x01U;
            buf[4] = 0x05U;
            buf[5] = 0x01U;
            sendIsoTpPayload(reqId, respId, buf, 6, nowMs);
            break;

        case 0x01: // Status / Ring Health (8B)
            buf[2] = 0x01U;
            sendIsoTpPayload(reqId, respId, buf, 10, nowMs);
            break;

        case 0x05: // Config Block (4B)
            buf[2] = 0x01U;
            sendIsoTpPayload(reqId, respId, buf, 6, nowMs);
            break;

        case 0x08: // Node / Feature Flags (8B)
            sendIsoTpPayload(reqId, respId, buf, 10, nowMs);
            break;

        case 0x0A: // MOST25 Ring Configuration (9B)
            memcpy(&buf[2], mostRingCfg_, 9);
            sendIsoTpPayload(reqId, respId, buf, 11, nowMs);
            break;

        case 0x5A:
            memcpy(&buf[2], marToken5A_, 4);
            sendIsoTpPayload(reqId, respId, buf, 6, nowMs);
            break;

        case 0x5B:
            memcpy(&buf[2], marToken5B_, 4);
            sendIsoTpPayload(reqId, respId, buf, 6, nowMs);
            break;

        case 0x5F: // Marriage / Security Status Block (30B)
            buf[2] = (fakeMarried_ || married_) ? 0x01U : 0x02U;
            buf[3] = 0x40U;
            buf[4] = static_cast<uint8_t>((codeA_ >> 8) & 0xFFU);
            buf[5] = static_cast<uint8_t>(codeA_ & 0xFFU);
            buf[6] = static_cast<uint8_t>((codeB_ >> 8) & 0xFFU);
            buf[7] = static_cast<uint8_t>(codeB_ & 0xFFU);
            sendIsoTpPayload(reqId, respId, buf, 32, nowMs);
            break;

        default:
            // Clean zero-padded response for optional variant DIDs (0x02..0x7F)
            if (did >= 0x02U && did <= 0x7FU) {
                sendIsoTpPayload(reqId, respId, buf, 6, nowMs);
            } else {
                sendSingleUsdt(respId, 0x7F, 0x1A, 0x31, 0x00, 3);
            }
            break;
    }
}

void IcmObusDiagResponder::handleDidWrite(uint16_t respId,
                                          bool isObus,
                                          const uint8_t* req,
                                          uint16_t reqLen) {
    if (!isPbus_) {
        sendSingleUsdt(respId, 0x7F, 0x3B, 0x33, 0x00, 3);
        return;
    }
    if (reqLen < 2U) {
        sendSingleUsdt(respId, 0x7F, 0x3B, 0x13, 0x00, 3);
        return;
    }

    const uint8_t did = req[1];
    const uint8_t* val = &req[2];
    const uint16_t vLen = static_cast<uint16_t>(reqLen - 2U);

    switch (did) {
        case 0x90: // Write VIN (17 ASCII chars)
            if (vLen < 17U) {
                sendSingleUsdt(respId, 0x7F, 0x3B, 0x13, 0x00, 3);
                return;
            }
            if (!isObus && !fakeMarried_) {
                memcpy(vin_, val, 17);
                vin_[17] = '\0';
                emitMarriageSync(ICM_MAR_ACT_SET_VIN);
                if (didChangedFn_) didChangedFn_(ctx_);
            }
            break;

        case 0x98: // Tester Serial (10B)
            if (!isObus && !fakeMarried_) {
                memset(testerSerial_, 0, sizeof(testerSerial_));
                memcpy(testerSerial_, val, (vLen > 10U) ? 10U : vLen);
                if (didChangedFn_) didChangedFn_(ctx_);
            }
            break;

        case 0x99: // Programming Date BCD (4B)
            if (!isObus && !fakeMarried_ && vLen >= 4U) {
                memcpy(progDateBcd_, val, 4);
                if (didChangedFn_) didChangedFn_(ctx_);
            }
            break;

        case 0x0A: // MOST25 Ring Config (9B)
            if (!isObus && !fakeMarried_ && vLen >= 9U) {
                memcpy(mostRingCfg_, val, 9);
                if (didChangedFn_) didChangedFn_(ctx_);
            }
            break;

        case 0x5B: // Marriage Token Write
            if (!isObus && !fakeMarried_) {
                memset(marToken5B_, 0, sizeof(marToken5B_));
                if (vLen > 0U) {
                    memcpy(marToken5B_, val, (vLen > 4U) ? 4U : vLen);
                }
                if (vLen >= 2U) {
                    const uint16_t w01 = static_cast<uint16_t>((static_cast<uint16_t>(val[0]) << 8) | val[1]);
                    const uint16_t w23 = (vLen >= 4U)
                                             ? static_cast<uint16_t>((static_cast<uint16_t>(val[2]) << 8) | val[3])
                                             : 0U;
                    if (w01 != 0x0000U && w01 != 0xFFFFU) {
                        emitMarriageSyncWithCodes(ICM_MAR_ACT_PROPOSE_CODES, w01, w23);
                    } else {
                        emitMarriageSync(ICM_MAR_ACT_ARM_LEARN);
                    }
                } else {
                    emitMarriageSync(ICM_MAR_ACT_ARM_LEARN);
                }
                if (didChangedFn_) didChangedFn_(ctx_);
            }
            break;

        case 0x5A: // Marriage / Divorce Trigger Write
            if (!isObus && !fakeMarried_) {
                memset(marToken5A_, 0, sizeof(marToken5A_));
                if (vLen > 0U) {
                    memcpy(marToken5A_, val, (vLen > 4U) ? 4U : vLen);
                }
                bool allZero = true;
                bool allFF   = true;
                const uint16_t checkN = (vLen > 4U) ? 4U : vLen;
                for (uint16_t i = 0; i < checkN; i++) {
                    if (marToken5A_[i] != 0x00U) allZero = false;
                    if (marToken5A_[i] != 0xFFU) allFF = false;
                }
                if (checkN >= 1U && (allZero || allFF)) {
                    married_ = false;
                    codeA_   = 0U;
                    codeB_   = 0U;
                    clearMarriageTokens();
                    emitMarriageSync(ICM_MAR_ACT_VIRGINIZE);
                } else if (vLen >= 2U) {
                    const uint16_t w01 = static_cast<uint16_t>((static_cast<uint16_t>(val[0]) << 8) | val[1]);
                    const uint16_t w23 = (vLen >= 4U)
                                             ? static_cast<uint16_t>((static_cast<uint16_t>(val[2]) << 8) | val[3])
                                             : 0U;
                    if (w01 != 0x0000U && w01 != 0xFFFFU) {
                        emitMarriageSyncWithCodes(ICM_MAR_ACT_PROPOSE_CODES, w01, w23);
                    } else {
                        emitMarriageSync(ICM_MAR_ACT_ARM_LEARN);
                    }
                } else {
                    emitMarriageSync(ICM_MAR_ACT_ARM_LEARN);
                }
                if (didChangedFn_) didChangedFn_(ctx_);
            }
            break;

        case 0x5F: // Direct Security / Marriage Status Block Write
            if (!isObus && !fakeMarried_ && vLen >= 4U) {
                if (val[0] == 0x02U) {
                    married_ = false;
                    codeA_   = 0U;
                    codeB_   = 0U;
                    clearMarriageTokens();
                    emitMarriageSync(ICM_MAR_ACT_VIRGINIZE);
                } else {
                    const uint16_t pA = static_cast<uint16_t>((static_cast<uint16_t>(val[2]) << 8) | val[3]);
                    const uint16_t pB = (vLen >= 6U)
                                            ? static_cast<uint16_t>((static_cast<uint16_t>(val[4]) << 8) | val[5])
                                            : 0U;
                    if (pA != 0x0000U && pA != 0xFFFFU) {
                        emitMarriageSyncWithCodes(ICM_MAR_ACT_PROPOSE_CODES, pA, pB);
                    } else {
                        emitMarriageSync(ICM_MAR_ACT_ARM_LEARN);
                    }
                }
                if (didChangedFn_) didChangedFn_(ctx_);
            }
            break;

        default:
            if (did < 0x01U || did > 0x7FU) {
                sendSingleUsdt(respId, 0x7F, 0x3B, 0x31, 0x00, 3);
                return;
            }
            break;
    }

    sendSingleUsdt(respId, 0x7B, did, 0x00, 0x00, 2);
}

void IcmObusDiagResponder::processDiagRequest(uint16_t reqId,
                                                uint16_t usdtRespId,
                                                uint16_t uudtRespId,
                                                bool isObus,
                                                uint8_t slot,
                                                const uint8_t* req,
                                                uint16_t reqLen,
                                                uint32_t nowMs) {
    if (!req || reqLen == 0U) return;

    const uint8_t sid = req[0];
    const uint8_t sub = (reqLen >= 2U) ? req[1] : 0x00U;
    queryCount_++;

    switch (sid) {
        case 0x3EU: // TesterPresent
            if (reqLen < 2U || (sub & 0x80U) == 0U) {
                sendSingleUsdt(usdtRespId, 0x7E, 0x00, 0x00, 0x00, 1);
            }
            if (isObus) emitObusEvent(reqId, usdtRespId, sid, sub, false, 0);
            break;

        case 0x10U: // DiagnosticSessionControl / InitiateDiagnosticOperation
            sendSingleUsdt(usdtRespId, 0x50, (reqLen >= 2U) ? sub : 0x01U, 0x00, 0x00, 2);
            if (isObus) emitObusEvent(reqId, usdtRespId, sid, sub, false, 0);
            break;

        case 0x20U: // ReturnToNormalMode
            commMuted28_      = false;
            securityUnlocked_ = false;
            sendSingleUsdt(usdtRespId, 0x60, 0x00, 0x00, 0x00, 1);
            if (isObus) emitObusEvent(reqId, usdtRespId, sid, sub, false, 0);
            break;

        case 0x28U: // DisableNormalCommunication
            commMuted28_ = true;
            sendSingleUsdt(usdtRespId, 0x68, 0x00, 0x00, 0x00, 1);
            if (isObus) emitObusEvent(reqId, usdtRespId, sid, sub, false, 0);
            break;

        case 0x04U: // ClearDiagnosticInformation
            sendSingleUsdt(usdtRespId, 0x44, 0x00, 0x00, 0x00, 1);
            if (isObus) emitObusEvent(reqId, usdtRespId, sid, sub, false, 0);
            break;

        case 0xA2U: // ReportProgrammingState -> 0x00 Fully Programmed
            sendSingleUsdt(usdtRespId, 0xE2, 0x00, 0x00, 0x00, 2);
            if (isObus) emitObusEvent(reqId, usdtRespId, sid, sub, false, 0);
            break;

        case 0xA5U: // ProgrammingMode
            sendSingleUsdt(usdtRespId, 0xE5, 0x00, 0x00, 0x00, 1);
            if (isObus) emitObusEvent(reqId, usdtRespId, sid, sub, false, 0);
            break;

        case 0xA9U: { // ReadDiagnosticInformation -> 0 DTCs / Ring Healthy
            if (sub == 0x80U || sub == 0x82U) {
                sendSingleUsdt(usdtRespId, 0xE9, sub, 0x00, 0x00, 4);
                if (isObus) emitObusEvent(reqId, usdtRespId, sid, sub, false, 0);
            } else {
                uint8_t out[8] = {};
                out[0] = 0x81U;
                out[4] = 0x7EU; // GMLAN UUDT end-of-DTC-stream terminator (openICM2)
                bool ok = txFn_ ? txFn_(uudtRespId, out, 8, ctx_) : false;
                (void)ok;
                if (isObus) emitObusEvent(reqId, uudtRespId, sid, sub, false, 0);
            }
            break;
        }

        case 0xAAU: // ReadDataByPacketIdentifier
            sendSingleUsdt(usdtRespId, 0xEA, 0x00, 0x00, 0x00, 2);
            if (isObus) emitObusEvent(reqId, usdtRespId, sid, sub, false, 0);
            break;

        case 0x27U: // SecurityAccess (allowed on P-Bus for Tech 2 marriage)
            if (!isPbus_) {
                rejectCount_++;
                sendSingleUsdt(usdtRespId, 0x7F, 0x27, 0x33, 0x00, 3);
                if (isObus) emitObusEvent(reqId, usdtRespId, sid, sub, true, 0x33);
                break;
            }
            if ((sub & 0x01U) != 0U) {
                pendingSecLevel_ = sub;
                if (securityUnlocked_) {
                    sendSingleUsdt(usdtRespId, 0x67, sub, 0x00, 0x00, 4);
                } else {
                    sendSingleUsdt(usdtRespId, 0x67, sub, 0x12, 0x34, 4);
                }
                if (!isObus && !fakeMarried_) emitMarriageSync(ICM_MAR_ACT_ARM_LEARN);
            } else {
                securityUnlocked_ = true;
                sendSingleUsdt(usdtRespId, 0x67, sub, 0x00, 0x00, 2);
                if (!isObus && !fakeMarried_) emitMarriageSync(ICM_MAR_ACT_ARM_LEARN);
            }
            if (isObus) emitObusEvent(reqId, usdtRespId, sid, sub, false, 0);
            break;

        case 0x1AU: // ReadDataByIdentifier
            handleDidRead(reqId, usdtRespId, isObus, slot, sub, nowMs);
            if (isObus) emitObusEvent(reqId, usdtRespId, sid, sub, false, 0);
            break;

        case 0x3BU: // WriteDataByIdentifier (allowed on P-Bus)
            handleDidWrite(usdtRespId, isObus, req, reqLen);
            if (isObus) emitObusEvent(reqId, usdtRespId, sid, sub, !isPbus_, isPbus_ ? 0U : 0x33U);
            break;

        case 0xAEU: // DeviceControl (allowed on P-Bus)
            if (!isPbus_) {
                rejectCount_++;
                sendSingleUsdt(usdtRespId, 0x7F, 0xAE, 0x22, 0x00, 3);
                if (isObus) emitObusEvent(reqId, usdtRespId, sid, sub, true, 0x22);
                break;
            }
            if (!isObus && !fakeMarried_ && securityUnlocked_) {
                emitMarriageSync(ICM_MAR_ACT_ARM_LEARN);
            }
            sendSingleUsdt(usdtRespId, 0xEE, sub, 0x00, 0x00, 2);
            if (isObus) emitObusEvent(reqId, usdtRespId, sid, sub, false, 0);
            break;

        case 0x34U: // RequestDownload (rejected cleanly — firmware flash not over GMLAN)
        case 0x36U: // TransferData
        case 0x37U: {
            const uint8_t nrc = (sid == 0x34U) ? 0x40U : ((sid == 0x36U) ? 0x72U : 0x22U);
            rejectCount_++;
            sendSingleUsdt(usdtRespId, 0x7F, sid, nrc, 0x00, 3);
            if (isObus) emitObusEvent(reqId, usdtRespId, sid, sub, true, nrc);
            break;
        }

        default:
            sendSingleUsdt(usdtRespId, 0x7F, sid, 0x11, 0x00, 3);
            if (isObus) emitObusEvent(reqId, usdtRespId, sid, sub, false, 0x11);
            break;
    }
}

bool IcmObusDiagResponder::handleRxFrame(uint16_t canId,
                                         const uint8_t* data,
                                         uint8_t dlc,
                                         uint32_t nowMs) {
    if (!isEnabled() || !data || dlc < 2U) return false;

    // Functional broadcast 0x101 (both standard PCI and GMLAN 0xFE extended target)
    if (canId == 0x101U) {
        uint8_t sid = 0U;
        if (data[0] == 0xFEU && dlc >= 3U && (data[1] & 0xF0U) == 0x00U && (data[1] & 0x0FU) >= 1U) {
            sid = data[2];
        } else if ((data[0] & 0xF0U) == 0x00U && (data[0] & 0x0FU) >= 1U) {
            sid = data[1];
        }
        if (sid != 0U) {
            lastDiagMs_ = nowMs;
            if (sid == 0x28U) {
                commMuted28_ = true;
            } else if (sid == 0x20U) {
                commMuted28_      = false;
                securityUnlocked_ = false;
            }
        }
        return false;
    }

    const bool isIcm2 = (canId == 0x247U) && allowIcm2Diag247_;
    const bool isObus = isPbus_ && allowObusProxy251_ && (canId >= 0x251U && canId <= 0x25AU);
    if (!isIcm2 && !isObus) return false;

    uint8_t slot = 0;
    uint16_t usdtRespId = 0x647U;
    uint16_t uudtRespId = 0x547U;
    if (isObus) {
        if (!ENABLE_VIRTUAL_OBUS) return false;
        slot = static_cast<uint8_t>(canId - 0x251U);
        if ((obusMask_ & (1U << slot)) == 0U) return false;
        usdtRespId = static_cast<uint16_t>(0x651U + slot);
        uudtRespId = static_cast<uint16_t>(0x551U + slot);
    }

    lastDiagMs_ = nowMs;
    const uint8_t pci = data[0] & 0xF0U;

    // Flow Control (0x30) for queued multi-frame ISO-TP TX response
    if (pci == 0x30U) {
        if (isoTp_.active && isoTp_.reqId == canId) {
            flushConsecutiveFrames();
            return true;
        }
        return false;
    }

    // ISO-TP First Frame (0x10)
    if (pci == 0x10U && dlc >= 4U) {
        const uint16_t totalLen = static_cast<uint16_t>((static_cast<uint16_t>(data[0] & 0x0FU) << 8) | data[1]);
        if (totalLen < 2U || totalLen > sizeof(isoTpRx_.buf)) {
            rejectCount_++;
            sendSingleUsdt(usdtRespId, 0x7F, (dlc >= 3U) ? data[2] : 0x00U, 0x13U, 0x00U, 3);
            return true;
        }
        const uint8_t sid = data[2];
        if (sid == 0x34U || sid == 0x36U || sid == 0x37U) {
            const uint8_t nrc = (sid == 0x34U) ? 0x40U : ((sid == 0x36U) ? 0x72U : 0x22U);
            rejectCount_++;
            sendSingleUsdt(usdtRespId, 0x7F, sid, nrc, 0x00, 3);
            if (isObus) emitObusEvent(canId, usdtRespId, sid, 0x00, true, nrc);
            return true;
        }
        isoTpRx_.active     = true;
        isoTpRx_.reqId      = canId;
        isoTpRx_.respId     = usdtRespId;
        isoTpRx_.uudtRespId = uudtRespId;
        isoTpRx_.isObus     = isObus;
        isoTpRx_.slot       = slot;
        isoTpRx_.totalLen   = totalLen;
        isoTpRx_.nextSn     = 1U;
        isoTpRx_.startedMs  = nowMs;
        const uint16_t firstBytes = (dlc > 2U) ? static_cast<uint16_t>(dlc - 2U) : 0U;
        const uint16_t copyN = (firstBytes > totalLen) ? totalLen : firstBytes;
        memcpy(isoTpRx_.buf, &data[2], copyN);
        isoTpRx_.rxLen = copyN;

        if (isoTpRx_.rxLen < isoTpRx_.totalLen && txFn_) {
            const uint8_t fc[8] = { 0x30U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U };
            txFn_(usdtRespId, fc, 8, ctx_);
        } else if (isoTpRx_.rxLen >= isoTpRx_.totalLen) {
            isoTpRx_.active = false;
            processDiagRequest(canId, usdtRespId, uudtRespId, isObus, slot, isoTpRx_.buf, isoTpRx_.totalLen, nowMs);
        }
        return true;
    }

    // ISO-TP Consecutive Frame (0x20..0x2F)
    if (pci == 0x20U) {
        if (!isoTpRx_.active || isoTpRx_.reqId != canId) return false;
        if ((data[0] & 0x0FU) != (isoTpRx_.nextSn & 0x0FU)) {
            isoTpRx_.active = false;
            return true;
        }
        const uint16_t rem = static_cast<uint16_t>(isoTpRx_.totalLen - isoTpRx_.rxLen);
        const uint16_t avail = (dlc > 1U) ? static_cast<uint16_t>(dlc - 1U) : 0U;
        const uint16_t copyN = (avail > rem) ? rem : avail;
        if (copyN > 0U) {
            memcpy(&isoTpRx_.buf[isoTpRx_.rxLen], &data[1], copyN);
            isoTpRx_.rxLen = static_cast<uint16_t>(isoTpRx_.rxLen + copyN);
        }
        isoTpRx_.nextSn    = static_cast<uint8_t>((isoTpRx_.nextSn + 1U) & 0x0FU);
        isoTpRx_.startedMs = nowMs;
        if (isoTpRx_.rxLen >= isoTpRx_.totalLen) {
            isoTpRx_.active = false;
            processDiagRequest(canId, usdtRespId, uudtRespId, isObus, slot, isoTpRx_.buf, isoTpRx_.totalLen, nowMs);
        }
        return true;
    }

    if (pci != 0x00U) return false;

    const uint8_t sfLen = data[0] & 0x0FU;
    if (sfLen < 1U || static_cast<uint8_t>(sfLen + 1U) > dlc) return false;

    processDiagRequest(canId, usdtRespId, uudtRespId, isObus, slot, &data[1], sfLen, nowMs);
    return true;
}
