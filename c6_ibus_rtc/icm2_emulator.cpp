#include "icm2_emulator.h"
#include "../common/icm_t8_cipher.h"
#include <string.h>

namespace {
// ROM-corrected 14-node I-Bus diagnostic targets (openLAN93ng verified)
const QscanNodeDef kIBusQscanNodes[] = {
    { "CIM",  0x241U, 0x641U, 0x541U },
    { "BCM",  0x242U, 0x642U, 0x542U },
    { "DDM",  0x243U, 0x643U, 0x543U },
    { "DSM",  0x244U, 0x644U, 0x544U },
    { "ACC",  0x245U, 0x645U, 0x545U },
    { "MIU",  0x246U, 0x646U, 0x546U },
    { "PDM",  0x248U, 0x648U, 0x548U },
    { "REC",  0x249U, 0x649U, 0x549U },
    { "RLDM", 0x24AU, 0x64AU, 0x54AU },
    { "RRDM", 0x24BU, 0x64BU, 0x54BU },
    { "SDM",  0x24CU, 0x64CU, 0x54CU },
    { "SRM",  0x24DU, 0x64DU, 0x54DU },
    { "UEC",  0x24FU, 0x64FU, 0x54FU },
    { "SPA",  0x25BU, 0x65BU, 0x55BU }
};

uint16_t doorCanId(uint8_t doorNode) {
    switch (doorNode) {
        case ICM_WIN_DDM:  return 0x243U;
        case ICM_WIN_PDM:  return 0x248U;
        case ICM_WIN_RLDM: return 0x24AU;
        case ICM_WIN_RRDM: return 0x24BU;
        default:           return 0x243U;
    }
}

// ---- Safety constants: Comfort Turn / Extra Turn Fog / 0x310 / speed plausibility ----
constexpr uint32_t kOemMirrorMaxAgeMs    = 1200UL;  // 0x300/0x370/0x091 RMW mirror must be this fresh
constexpr uint32_t k211MirrorMaxAgeMs    = 4000UL;  // 0x211 mirror (event frame) valid for one stalk event
constexpr uint32_t kComfortHardTimeoutMs = 3500UL;
constexpr uint32_t k310MinSpacingMs      = 100UL;
constexpr uint32_t k310PeriodMs          = 3000UL;
constexpr uint32_t kFogAssistMaxMs       = 15000UL; // continuous cornering-fog safety timeout
constexpr uint16_t kFogAssistMaxKph10    = 400U;    // optional low-speed gate (40 km/h) when speed is valid
constexpr uint16_t kSpeedMaxKph10        = 2736U;   // 170 mph
constexpr int      kSpeedJumpMaxKph10    = 402;     // 25 mph per sample
} // namespace

bool Icm2Emulator::diagCanTxCb(uint16_t canId, const uint8_t data[8], uint8_t dlc, void* ctx) {
    Icm2Emulator* self = static_cast<Icm2Emulator*>(ctx);
    return (self && self->ibus_) ? self->ibus_->transmit(canId, data, dlc, true) : false;
}

// Quick DTC SCAN/CLEAR only: temporary user-initiated diagnostic bypass of the Passive TX inhibit.
// Frames exist only while the scanner is actively running; idle Passive stays strictly zero-TX.
bool Icm2Emulator::scannerTxCb(uint16_t canId, const uint8_t data[8], uint8_t dlc, void* ctx) {
    Icm2Emulator* self = static_cast<Icm2Emulator*>(ctx);
    if (!self || !self->ibus_ || !self->scanner_.isBusy()) return false;
    return self->ibus_->transmitDiagBypass(canId, data, dlc);
}

void Icm2Emulator::obusEventCb(const IcmObusEventPayload& evt, void* ctx) {
    Icm2Emulator* self = static_cast<Icm2Emulator*>(ctx);
    if (self && self->router_) {
        self->router_->send(ICM_NODE_S3_MASTER, ICM_MSG_OBUS_EVENT, ICM_FLAG_HIGH_PRIO, &evt, sizeof(evt));
    }
}

void Icm2Emulator::chimeEventCb(const IcmChimePayload& evt, void* ctx) {
    Icm2Emulator* self = static_cast<Icm2Emulator*>(ctx);
    if (self && self->router_) {
        self->router_->send(ICM_NODE_S3_MASTER, ICM_MSG_CHIME_EVENT, ICM_FLAG_NONE, &evt, sizeof(evt));
    }
}

void Icm2Emulator::begin(IcmRouter* router, IBusDriver* ibus, RtcDs1339* rtc, ChimeDriver* chime) {
    router_ = router;
    ibus_   = ibus;
    rtc_    = rtc;
    chime_  = chime;

    if (chime_) {
        chime_->begin(chimeEventCb, this);
    }
    diag_.init(false, VIRTUAL_OBUS_NODE_MASK, diagCanTxCb, obusEventCb, this);
    scanner_.init(ICM_BUS_IBUS, kIBusQscanNodes,
                  sizeof(kIBusQscanNodes) / sizeof(kIBusQscanNodes[0]),
                  scannerTxCb, router_, this);

    memset(vinBuf_, 0, sizeof(vinBuf_));
    strncpy(vinBuf_, USER_VEHICLE_VIN, 17);
    vinBuf_[17] = '\0';

    loadMarriageNvs();
    loadFakeCodesNvs();
    strncpy(lastBroadcastVin_, vinBuf_, 17);
    lastBroadcastVin_[17] = '\0';

    // Diagnostic-safe boot default: ALWAYS start in PASSIVE (zero ICM2 identity or VNMF TX on boot).
    // Manual switch to ACTIVE only takes effect if explicitly commanded by S3 during the live session.
    applyBusModeConfig(ICM_DBG_ON_PASSIVE, 0x00U, millis());
    broadcastMarriageSync(ICM_MAR_ACT_STATUS);
    broadcastFakeCodesSync();
}

void Icm2Emulator::loadSavedBusCfg(uint8_t& outDbgMode, uint8_t& outTxFlags) {
    outDbgMode = ICM_DBG_ON_PASSIVE;
    outTxFlags = 0x00U;
}

void Icm2Emulator::saveBusModeNvs() {
    if (prefs_.begin("icm2_c2", false)) {
        prefs_.putUChar("dbg", debugMode_);
        prefs_.putUChar("txf", busTxFlags_);
        prefs_.end();
    }
}

void Icm2Emulator::loadFakeCodesNvs() {
    fakeCodeA_ = 0U;
    fakeCodeB_ = 0U;
    if (prefs_.begin("icm2_c2", true)) {
        fakeCodeA_ = prefs_.getUShort("fka", 0U);
        fakeCodeB_ = prefs_.getUShort("fkb", 0U);
        prefs_.end();
    }
    if (fakeCodeA_ == 0xFFFFU) fakeCodeA_ = 0U;
    if (fakeCodeB_ == 0xFFFFU) fakeCodeB_ = 0U;
}

void Icm2Emulator::saveFakeCodesNvs() {
    if (prefs_.begin("icm2_c2", false)) {
        prefs_.putUShort("fka", fakeCodeA_);
        prefs_.putUShort("fkb", fakeCodeB_);
        prefs_.end();
    }
}

uint16_t Icm2Emulator::effectiveFakeCodeA() const {
    if (fakeCodeA_ != 0x0000U && fakeCodeA_ != 0xFFFFU) return fakeCodeA_;
    if (married_ && marriageCodeA_ != 0x0000U && marriageCodeA_ != 0xFFFFU) return marriageCodeA_;
    if (ICM2_MARRIAGE_SECRET != 0x0000U && ICM2_MARRIAGE_SECRET != 0xFFFFU) return ICM2_MARRIAGE_SECRET;
    if (fakeCodeB_ != 0x0000U && fakeCodeB_ != 0xFFFFU) return fakeCodeB_;
    return 0xA55AU;
}

uint16_t Icm2Emulator::effectiveFakeCodeB() const {
    if (fakeCodeB_ != 0x0000U && fakeCodeB_ != 0xFFFFU) return fakeCodeB_;
    if (tentativeCodeB_ != 0x0000U && tentativeCodeB_ != 0xFFFFU) return tentativeCodeB_;
    if (married_ && marriageCodeB_ != 0x0000U && marriageCodeB_ != 0xFFFFU) return marriageCodeB_;
    return effectiveFakeCodeA();
}

void Icm2Emulator::syncDiagMarriageState() {
    const bool isFake = (debugMode_ == ICM_DBG_ON_FAKE);
    diag_.setFakeMarriedMode(isFake);
    diag_.setVin(vinBuf_);
    if (isFake) {
        diag_.setMarriageState(true, effectiveFakeCodeA(), effectiveFakeCodeB());
    } else {
        diag_.setMarriageState(married_, marriageCodeA_, marriageCodeB_);
    }
}

void Icm2Emulator::applyBusModeConfig(uint8_t dbgMode, uint8_t txFlags, uint32_t nowMs) {
    if (dbgMode > ICM_DBG_MODE_MAX) dbgMode = ICM_DBG_ON_PASSIVE;
    txFlags &= 0x7FU;
    const bool changed = (dbgMode != debugMode_) || (txFlags != busTxFlags_);
    debugMode_  = dbgMode;
    busTxFlags_ = txFlags;
    if (changed) {
        saveBusModeNvs();
    }

    if (debugMode_ != ICM_DBG_ON_FAKE) {
        pendingFake045_ = false;
    }

    if (!isFullBusMode()) {
        if (rtc_) {
            rtc_->cancelPending0x670();
        }
    }
    // Passive is role-based: ICM2 identity frames are muted at the driver, MORE BLINKS lighting
    // frames stay permitted (each lighting sync still enforces ignition/bus-awake/$28 gates).

    // Force immediate wake-frame sequence when entering ON - ESP Button / ON - FAKE / OFF while bus is awake
    prevBusAwake_ = false;

    if (ibus_) {
        ibus_->setTxInhibit(isPassiveMode());   // DEBUG: ON - PASSIVE => zero ICM2 identity frames (driver level)
        ibus_->setPassiveLightingTx(isPassiveMode() && isSpecialLightingAllowed());
        ibus_->setAllowHvWake(isHvWakeAllowed());
        ibus_->setListenOnly(false); // TWAI_MODE_NORMAL; transmit() itself is role-gated in Passive
    }
    // S3 Icm2Emulator owns 0x247 -> 0x647 / 0x547 exclusively; keep C6 diag_ responder disabled
    diag_.setPermissions(false, false);
    syncDiagMarriageState();

    forceTelemEmit_ = true;
}

namespace {
struct PersistedMarriageV2 {
    uint32_t magic;
    uint8_t  married;
    uint16_t codeA;
    uint16_t codeB;
    char     vin[18];
    uint8_t  crc8;
};
constexpr uint32_t kMarMagicV2 = 0x494D5232UL; // 'IMR2'
} // namespace

void Icm2Emulator::broadcastMarriageSync(IcmMarriageSyncAction act) {
    syncDiagMarriageState();
    if (!router_) return;
    IcmMarriageSyncPayload p{};
    p.action  = static_cast<uint8_t>(act);
    p.married = married_ ? 1U : 0U;
    p.code_a  = marriageCodeA_;
    p.code_b  = marriageCodeB_;
    memcpy(p.vin, vinBuf_, 18);
    router_->send(ICM_NODE_BROADCAST, ICM_MSG_MARRIAGE_SYNC, ICM_FLAG_HIGH_PRIO, &p, sizeof(p));
}

void Icm2Emulator::broadcastFakeCodesSync() {
    if (!router_) return;
    IcmMarriageSyncPayload p{};
    p.action  = ICM_MAR_ACT_FAKE_CODES;
    p.married = 1U;
    p.code_a  = effectiveFakeCodeA();
    p.code_b  = effectiveFakeCodeB();
    memcpy(p.vin, vinBuf_, 18);
    router_->send(ICM_NODE_C6_PBUS_HPD, ICM_MSG_MARRIAGE_SYNC, ICM_FLAG_HIGH_PRIO, &p, sizeof(p));
}

void Icm2Emulator::loadMarriageNvs() {
    married_       = (ICM2_DEFAULT_MARRIED != 0);
    marriageCodeA_ = ICM2_MARRIAGE_SECRET;
    marriageCodeB_ = ICM2_MARRIAGE_RESPONSE;
    if (married_ && marriageCodeA_ == 0U) {
        marriageCodeA_ = 0xA55AU;
    }

    if (prefs_.begin("icm2_mar", true)) {
        PersistedMarriageV2 m{};
        const size_t n = prefs_.getBytes("mar_v2", &m, sizeof(m));
        prefs_.end();
        if (n == sizeof(PersistedMarriageV2) && m.magic == kMarMagicV2) {
            const uint8_t crc = icm_crc8_j1850(reinterpret_cast<const uint8_t*>(&m), sizeof(m) - 1U);
            if (crc == m.crc8) {
                married_       = (m.married != 0U) && (m.codeA != 0x0000U) && (m.codeA != 0xFFFFU);
                marriageCodeA_ = married_ ? m.codeA : 0U;
                marriageCodeB_ = married_ ? m.codeB : 0U;
                m.vin[17]      = '\0';
                if (strlen(m.vin) >= 11U) {
                    strncpy(vinBuf_, m.vin, 17);
                    vinBuf_[17] = '\0';
                }
            }
        }
    }
}

void Icm2Emulator::saveMarriageNvs() {
    PersistedMarriageV2 m{};
    m.magic   = kMarMagicV2;
    m.married = married_ ? 1U : 0U;
    m.codeA   = marriageCodeA_;
    m.codeB   = marriageCodeB_;
    memcpy(m.vin, vinBuf_, 18);
    m.crc8    = icm_crc8_j1850(reinterpret_cast<const uint8_t*>(&m), sizeof(m) - 1U);
    if (prefs_.begin("icm2_mar", false)) {
        prefs_.putBytes("mar_v2", &m, sizeof(m));
        prefs_.end();
    }
}

void Icm2Emulator::transmitFake045Now(uint32_t nowMs) {
    (void)nowMs;
    if (!isMarriageTxAllowed() || flashSafeMode_ || isCommMuted28Now() || !ibus_) return;

    const uint16_t codeA = effectiveFakeCodeA();
    uint8_t tx045[8] = {};
    tx045[0] = 0x01U;
    tx045[1] = 0x40U;
    tx045[2] = static_cast<uint8_t>((codeA >> 8) & 0xFFU);
    tx045[3] = static_cast<uint8_t>(codeA & 0xFFU);
    tx045[5] = 0x00U;

    if (ibus_->transmit(0x045U, tx045, 8U, true)) {
        IcmImmoLogPayload respEvt{};
        respEvt.event_type      = ICM_IMMO_EVT_ICM_MARRY_045;
        respEvt.bus_id          = ICM_BUS_IBUS;
        respEvt.can_id          = 0x045U;
        respEvt.sec_level       = 0xFFU;
        respEvt.cipher_verified = 1U;
        memcpy(respEvt.key_or_resp, tx045, 8U);
        memcpy(respEvt.raw_can, tx045, 8U);
        if (router_) {
            router_->send(ICM_NODE_S3_MASTER, ICM_MSG_IMMO_LOG, ICM_FLAG_HIGH_PRIO, &respEvt, sizeof(respEvt));
        }
    }
}

void Icm2Emulator::handlePeerMarriage0x04x(uint16_t id, const uint8_t* data, uint8_t dlc, uint32_t nowMs) {
    (void)id;
    if (!data || dlc < 4U) return;
    // Sniff CodeA from sibling modules (0x041 BCM, 0x042 DDM, 0x043 MIU, 0x044 PDM)
    // which CIM compares identically to 0x045's response word (01 <mask> <CodeA_Hi> <CodeA_Lo>).
    if (data[0] != 0x01U || (data[1] & 0x0FU) == 0U) return;
    const uint16_t peerA = static_cast<uint16_t>((static_cast<uint16_t>(data[2]) << 8) | data[3]);
    if (peerA == 0x0000U || peerA == 0xFFFFU) return;

    if (peerA != fakeCodeA_) {
        fakeCodeA_ = peerA;
        saveFakeCodesNvs();
        syncDiagMarriageState();
        broadcastFakeCodesSync();
    }

    if (pendingFake045_ && debugMode_ == ICM_DBG_ON_FAKE) {
        pendingFake045_ = false;
        transmitFake045Now(nowMs);
    }
}

void Icm2Emulator::handleMarriage0x040(const uint8_t* data, uint8_t dlc, uint32_t nowMs) {
    if (!data || dlc < 4U || (data[1] & 0x40U) == 0U) return;

    const uint8_t  cmd   = data[0];
    const uint16_t rxW23 = static_cast<uint16_t>((static_cast<uint16_t>(data[2]) << 8) | data[3]);
    const bool learnArmed = (learnArmedUntilMs_ != 0U) && (static_cast<int32_t>(nowMs - learnArmedUntilMs_) < 0);
    const bool isVirgin   = !married_ || (marriageCodeA_ == 0x0000U) || (marriageCodeA_ == 0xFFFFU);

    IcmImmoLogPayload logEvt{};
    logEvt.event_type = ICM_IMMO_EVT_ICM_MARRY_040;
    logEvt.bus_id     = ICM_BUS_IBUS;
    logEvt.can_id     = 0x040U;
    logEvt.sec_level  = 0xFFU;
    memcpy(logEvt.seed_or_chal, data, (dlc > 8U) ? 8U : dlc);
    memcpy(logEvt.raw_can, data, (dlc > 8U) ? 8U : dlc);

    if (rxW23 != 0x0000U && rxW23 != 0xFFFFU) {
        tentativeCodeB_ = rxW23;
    }

    // ON - FAKE mode: convince CIM that original married ICM2 is present while keeping DEBUG:OFF NVS untouched
    if (debugMode_ == ICM_DBG_ON_FAKE) {
        mismatchLockoutUntilMs_ = 0U;
        if (cmd == 0x03U) {
            if (rxW23 != 0x0000U && rxW23 != 0xFFFFU && rxW23 != fakeCodeA_) {
                fakeCodeA_ = rxW23;
                saveFakeCodesNvs();
                syncDiagMarriageState();
                broadcastFakeCodesSync();
            }
            logEvt.cipher_verified = 1U;
            if (router_) {
                router_->send(ICM_NODE_S3_MASTER, ICM_MSG_IMMO_LOG, ICM_FLAG_HIGH_PRIO, &logEvt, sizeof(logEvt));
            }
            return;
        }
        if (cmd != 0x00U && cmd != 0x01U && cmd != 0x02U) return;

        if (rxW23 != 0x0000U && rxW23 != 0xFFFFU && rxW23 != fakeCodeB_) {
            fakeCodeB_ = rxW23;
            saveFakeCodesNvs();
            syncDiagMarriageState();
            broadcastFakeCodesSync();
        }

        logEvt.cipher_verified = 1U;
        forceTelemEmit_ = true;
        if (router_) {
            router_->send(ICM_NODE_S3_MASTER, ICM_MSG_IMMO_LOG, ICM_FLAG_HIGH_PRIO, &logEvt, sizeof(logEvt));
        }
        if (!isMarriageTxAllowed()) return;

        if (fakeCodeA_ != 0x0000U && fakeCodeA_ != 0xFFFFU) {
            transmitFake045Now(nowMs);
        } else {
            // Brief window so 0x041..0x044 (BCM/DDM/MIU/PDM) can reveal CodeA on the first key-ON
            pendingFake045_      = true;
            pendingFake045DueMs_ = (nowMs + 22UL) | 1UL;
        }
        return;
    }

    // 1. CIM Secret Marriage / Divorce Code Write (0x040 b0 == 0x03)
    if (cmd == 0x03U) {
        if (!isMarriageTxAllowed()) return;
        if (rxW23 == 0x0000U || rxW23 == 0xFFFFU) {
            // Unconditional divorce even when currently married (1:1 stock ICM2 behavior)
            married_                = false;
            marriageCodeA_          = 0U;
            marriageCodeB_          = 0U;
            pendingCodeA_           = 0U;
            learnArmedUntilMs_      = 0U;
            mismatchLockoutUntilMs_ = 0U;
            logEvt.cipher_verified  = 0U;
            saveMarriageNvs();
            broadcastMarriageSync(ICM_MAR_ACT_STATUS);
            forceTelemEmit_ = true;
        } else if (isVirgin || learnArmed) {
            marriageCodeA_          = rxW23;
            pendingCodeA_           = 0U;
            mismatchLockoutUntilMs_ = 0U;
            if (marriageCodeB_ == 0x0000U || marriageCodeB_ == 0xFFFFU || learnArmed) {
                if (tentativeCodeB_ != 0x0000U && tentativeCodeB_ != 0xFFFFU) {
                    marriageCodeB_ = tentativeCodeB_;
                } else if (marriageCodeB_ == 0x0000U || marriageCodeB_ == 0xFFFFU) {
                    marriageCodeB_ = rxW23;
                }
            }
            married_                = true;
            logEvt.cipher_verified  = 1U;
            saveMarriageNvs();
            broadcastMarriageSync(ICM_MAR_ACT_STATUS);
            forceTelemEmit_ = true;
        }
        if (router_) {
            router_->send(ICM_NODE_S3_MASTER, ICM_MSG_IMMO_LOG, ICM_FLAG_HIGH_PRIO, &logEvt, sizeof(logEvt));
        }
        return;
    }

    if (cmd != 0x00U && cmd != 0x01U && cmd != 0x02U) return;

    uint8_t tx045[8] = {};
    tx045[1] = 0x40U;
    bool shouldTransmit = false;

    if (learnArmed) {
        if (rxW23 == 0x0000U || rxW23 == 0xFFFFU) {
            if (cmd == 0x01U || cmd == 0x02U) {
                married_                = false;
                marriageCodeA_          = 0U;
                marriageCodeB_          = 0U;
                pendingCodeA_           = 0U;
                learnArmedUntilMs_      = 0U;
                mismatchLockoutUntilMs_ = 0U;
                saveMarriageNvs();
                broadcastMarriageSync(ICM_MAR_ACT_STATUS);
            }
            tx045[0] = 0x02U;
            tx045[5] = 0x03U;
            shouldTransmit = true;
            logEvt.cipher_verified = 0U;
        } else {
            uint16_t effA = marriageCodeA_;
            if (effA == 0x0000U || effA == 0xFFFFU) {
                effA = (pendingCodeA_ != 0x0000U && pendingCodeA_ != 0xFFFFU) ? pendingCodeA_ : rxW23;
            }
            marriageCodeA_          = effA;
            marriageCodeB_          = rxW23;
            pendingCodeA_           = 0U;
            married_                = true;
            learnArmedUntilMs_      = 0U;
            mismatchLockoutUntilMs_ = 0U;
            saveMarriageNvs();
            broadcastMarriageSync(ICM_MAR_ACT_STATUS);
            tx045[0] = 0x01U;
            tx045[2] = static_cast<uint8_t>((marriageCodeA_ >> 8) & 0xFFU);
            tx045[3] = static_cast<uint8_t>(marriageCodeA_ & 0xFFU);
            shouldTransmit = true;
            logEvt.cipher_verified = 1U;
        }
    } else if (isVirgin) {
        tx045[0] = 0x02U;
        tx045[5] = 0x03U; // Exact factory Delivery Blank / Virgin ICM2 0x045 reply
        shouldTransmit = true;
        logEvt.cipher_verified = 0U;
    } else {
        if (mismatchLockoutUntilMs_ != 0U && static_cast<int32_t>(nowMs - mismatchLockoutUntilMs_) < 0) {
            shouldTransmit = false;
            logEvt.cipher_verified = 0U;
        } else {
            if (marriageCodeB_ == 0x0000U || marriageCodeB_ == 0xFFFFU) {
                if (rxW23 != 0x0000U && rxW23 != 0xFFFFU) {
                    marriageCodeB_ = rxW23;
                    saveMarriageNvs();
                    broadcastMarriageSync(ICM_MAR_ACT_STATUS);
                }
            }
            if (rxW23 == 0x0000U || rxW23 == marriageCodeB_) {
                tx045[0] = 0x01U;
                tx045[2] = static_cast<uint8_t>((marriageCodeA_ >> 8) & 0xFFU);
                tx045[3] = static_cast<uint8_t>(marriageCodeA_ & 0xFFU);
                shouldTransmit = true;
                logEvt.cipher_verified = 1U;
            } else {
                // Married to a different CIM -> enter 60s lockout and suppress 0x045
                mismatchLockoutUntilMs_ = (nowMs + 60000UL) | 1UL;
                shouldTransmit = false;
                logEvt.cipher_verified = 0U;
            }
        }
    }

    forceTelemEmit_ = true;
    if (router_) {
        router_->send(ICM_NODE_S3_MASTER, ICM_MSG_IMMO_LOG, ICM_FLAG_HIGH_PRIO, &logEvt, sizeof(logEvt));
    }

    if (shouldTransmit && isMarriageTxAllowed() && !flashSafeMode_ && !isCommMuted28Now() && ibus_ && ibus_->transmit(0x045U, tx045, 8U, true)) {
        IcmImmoLogPayload respEvt{};
        respEvt.event_type      = ICM_IMMO_EVT_ICM_MARRY_045;
        respEvt.bus_id          = ICM_BUS_IBUS;
        respEvt.can_id          = 0x045U;
        respEvt.sec_level       = 0xFFU;
        respEvt.cipher_verified = logEvt.cipher_verified;
        memcpy(respEvt.key_or_resp, tx045, 8U);
        memcpy(respEvt.raw_can, tx045, 8U);
        if (router_) {
            router_->send(ICM_NODE_S3_MASTER, ICM_MSG_IMMO_LOG, ICM_FLAG_HIGH_PRIO, &respEvt, sizeof(respEvt));
        }
    }
}

void Icm2Emulator::onIBusFrame(const twai_message_t& msg, uint32_t nowMs) {
    if (msg.extd) return;
    const uint16_t id  = static_cast<uint16_t>(msg.identifier & 0x7FFU);
    const uint8_t  dlc = (msg.data_length_code > 8U) ? 8U : msg.data_length_code;
    const uint8_t* d   = msg.data;

    if (id == 0x101U || id == 0x247U) {
        noteDiagRequest(id, d, dlc, nowMs);   // external Tech 2 on the I-Bus
    }

    if (!flashSafeMode_) {
        // 0x247 / 0x101 ICM2 ISO-TP diagnostics are now handled 1:1 by S3 Icm2Emulator
        if (id != 0x247U && id != 0x101U && diag_.handleRxFrame(id, d, dlc, nowMs)) {
            return;
        }
        scanner_.onCanRx(id, d, dlc, nowMs);
    }

    if (id >= 0x570U && id <= 0x582U && dlc >= 1U) {
        const uint8_t idx = static_cast<uint8_t>(id - 0x570U);
        if ((d[0] >> 5) == 1U) nodeAliveMask_ |= (1UL << idx);
        else                    nodeAliveMask_ &= ~(1UL << idx);
        return;
    }

    switch (id) {
        case 0x040U:
            if (!flashSafeMode_) {
                handleMarriage0x040(d, dlc, nowMs);
            }
            break;

        case 0x041U:
        case 0x042U:
        case 0x043U:
        case 0x044U:
            if (!flashSafeMode_) {
                handlePeerMarriage0x04x(id, d, dlc, nowMs);
            }
            break;

        case 0x060U: {
            last060Ms_ = nowMs;
            if (dlc >= 2U) {
                uint8_t prevMode = powerMode_;
                key060_[0] = d[0];
                key060_[1] = d[1];
                key060_[2] = (dlc >= 3U) ? d[2] : 0U;
                const uint16_t w = static_cast<uint16_t>((static_cast<uint16_t>(d[0]) << 8) | d[1]);
                if (w == 0x0000U)      powerMode_ = ICM_PWR_SLEEP_OFF;
                else if (w & 0x0080U)  powerMode_ = ICM_PWR_RUN_CRANK;
                else if (w & 0x0040U)  powerMode_ = ICM_PWR_IGN_ON;
                else if (w & 0x0020U)  powerMode_ = ICM_PWR_LOCK_ACC;
                else if (w & 0x4000U)  powerMode_ = ICM_PWR_KEY_IN;
                else                   powerMode_ = ICM_PWR_KEY_IN;

                if (dlc >= 3U && d[2] > 0U) {
                    // Factory CIM (0x060 b2): 3.0 V offset -> V_batt = (b2 + 30) * 0.1 V
                    batteryMv_ = static_cast<uint16_t>((static_cast<uint16_t>(d[2]) + 30U) * 100U);
                }
                if (powerMode_ != prevMode) {
                    if (powerMode_ >= ICM_PWR_IGN_ON && prevMode < ICM_PWR_IGN_ON) {
                        ignOnSinceMs_ = nowMs;
                    } else if (powerMode_ < ICM_PWR_IGN_ON) {
                        ignOnSinceMs_ = 0U;
                        srsFault070_  = false;
                        parkBrake300_ = false;
                    }
                    if (prevMode >= ICM_PWR_IGN_ON && powerMode_ < ICM_PWR_IGN_ON && router_) {
                        IcmCrankCmdPayload stopCmd{};
                        stopCmd.action      = ICM_CRANK_STOP;
                        stopCmd.hold_seq    = 0U;
                        stopCmd.hold_ttl_ms = 0U;
                        router_->send(ICM_NODE_C6_PBUS_HPD, ICM_MSG_CRANK_CMD, ICM_FLAG_HIGH_PRIO,
                                      &stopCmd, sizeof(stopCmd));
                    }
                    if (powerMode_ == ICM_PWR_SLEEP_OFF) {
                        keyOutStartMs_      = nowMs;
                        serviceResetAck_    = false;
                        espUserHeld_        = false;
                        espOffActiveOnBus_  = false;
                        espMinHoldUntilMs_  = 0U;
                        espHardCapUntilMs_  = 0U;
                        espReinforceTxAtMs_ = 0U;
                        clearUserHeld_      = false;
                        clearActiveOnBus_   = false;
                        clearMinHoldUntilMs_= 0U;
                        clearHardCapUntilMs_= 0U;
                        customActiveOnBus_  = false;
                        customHoldUntilMs_  = 0U;
                        stalkPressDir_      = 0U;
                        if (winActive_) {
                            sendWindowAe(winDoorNode_, ICM_WIN_STOP);
                            winActive_ = false;
                        }
                        releaseAllLightingOverrides(nowMs);
                        scanner_.abort();
                        if (rtc_) {
                            rtc_->cancelPending0x670();
                        }
                        busAwake_     = false;
                        prevBusAwake_ = false;
                        emitPowerState(nowMs);
                        emitTelemFull(nowMs);
                    } else {
                        sidSleeping_ = false;
                    }
                    emitLogFlush(1U);
                }
            }
            break;
        }

        case 0x070U:
            if (dlc >= 1U) {
                absFault091_ = (d[0] & 0xA0U) == 0xA0U;
            }
            break;

        case 0x090U:
            last090Ms_ = nowMs;
            if (dlc >= 1U) {
                srsFault070_ = (powerMode_ >= ICM_PWR_IGN_ON) &&
                               (ignOnSinceMs_ > 0U) &&
                               (icm_elapsed_ms(nowMs, ignOnSinceMs_) >= 1200UL) &&
                               ((d[0] & 0x40U) != 0U);
                if (d[0] != ism090_) {
                    ism090_ = d[0];
                    emitLogFlush(1U);
                }
            }
            break;

        case 0x091U:
            if (dlc >= 2U) {
                ibusMil_       = (((d[0] >> 2) & 0x03U) == 1U) && engineRun108_;
                chargeWarn140_ = ((d[1] & 0x10U) != 0U) && engineRun108_;
            }
            if (dlc >= 4U) {
                memcpy(rawCim091_, d, dlc);
                rawCim091Dlc_ = dlc;
                last091RxMs_  = nowMs;
                haveCim091_ = true;
                const bool newBrake = (d[1] & 0x80U) != 0U;
                brake091_ = newBrake;
                if (newBrake && !driverBrake091_) {
                    if (lightingBaseTxAllowed() && (specialFlags_ & ICM_SPEC_CHMSL_3BLINK) != 0U && chmslArmed_) {
                        chmslStrobeActive_ = true;
                        chmslStartMs_      = nowMs;
                        chmslLastStep_     = 0xFFU;
                        chmslArmed_        = false;
                        forceTelemEmit_    = true;
                    }
                } else if (!newBrake && driverBrake091_) {
                    chmslStrobeActive_ = false;
                    chmslLastStep_     = 0xFFU;
                    brakeReleasedMs_   = nowMs;
                    chmslArmed_        = false;
                    forceTelemEmit_    = true;
                }
                driverBrake091_ = newBrake;
                if (!flashSafeMode_) {
                    syncUnified091(nowMs, true);
                }
            } else if (dlc >= 2U) {
                brake091_ = (d[1] & 0x80U) != 0U;
            }
            break;

        case 0x108U: {
            last108Ms_ = nowMs;
            const bool prevRun = engineRun108_;
            if (dlc >= 1U) {
                engineRun108_ = (d[0] & 0x01U) != 0U;
                if (!engineRun108_ && prevRun) {
                    ibusMil_       = false;
                    chargeWarn140_ = false;
                }
            }
            if (dlc >= 3U) {
                const uint16_t rawRpm = static_cast<uint16_t>((static_cast<uint16_t>(d[1]) << 8) | d[2]);
                const uint16_t newRpm = (rawRpm <= 8500U && (engineRun108_ || rawRpm > 0U)) ? rawRpm : 0U;
                const int diffRpm     = static_cast<int>(newRpm) - static_cast<int>(ibusRpm_);
                if ((newRpm > 0U) != (ibusRpm_ > 0U) || diffRpm >= 15 || diffRpm <= -15) {
                    forceTelemEmit_ = true;
                }
                ibusRpm_ = newRpm;
            }
            if (dlc >= 5U) {
                // Plausibility guard: reject impossible (> 170 mph) or single-sample jumps > 25 mph;
                // a genuine step is accepted once 3 consecutive samples agree with each other.
                const uint16_t rawSpd10 = static_cast<uint16_t>((static_cast<uint16_t>(d[3]) << 8) | d[4]);
                if (rawSpd10 <= kSpeedMaxKph10) {
                    const int diff = static_cast<int>(rawSpd10) - static_cast<int>(ibusSpeedKph10_);
                    if (!ibusSpdValid_ || (diff <= kSpeedJumpMaxKph10 && diff >= -kSpeedJumpMaxKph10)) {
                        ibusSpeedKph10_ = rawSpd10;
                        ibusSpdValid_   = true;
                        ibusSpdRejects_ = 0U;
                    } else {
                        const int cd = static_cast<int>(rawSpd10) - static_cast<int>(ibusSpdCandidate_);
                        ibusSpdRejects_ = (ibusSpdRejects_ > 0U && cd <= kSpeedJumpMaxKph10 && cd >= -kSpeedJumpMaxKph10)
                                              ? static_cast<uint8_t>(ibusSpdRejects_ + 1U) : 1U;
                        if (ibusSpdRejects_ >= 3U) {
                            ibusSpeedKph10_ = rawSpd10;
                            ibusSpdRejects_ = 0U;
                        }
                    }
                    ibusSpdCandidate_ = rawSpd10;
                }
            }
            if (dlc >= 6U) {
                if ((d[5] & 0x01U) != 0U && engineRun108_) {
                    ibusMil_ = true;
                }
            }
            break;
        }

        case 0x140U:
            last140Ms_ = nowMs;
            if (dlc >= 1U) {
                if (d[0] != ign140_) {
                    ign140_ = d[0];
                    emitLogFlush(1U);
                }
            }
            break;

        case 0x160U:
            if (dlc >= 1U) {
                gearboxWarn230_ = (d[0] & 0x11U) != 0U;
            }
            break;

        case 0x170U:
            if (dlc >= 2U) {
                oilWarn170_ = (d[0] & 0x01U) != 0U;
                if (d[1] > 0U && d[1] < 240U) {
                    coolantC_ = static_cast<int16_t>(d[1]) - 40;
                }
            }
            if (dlc >= 3U && d[2] == 0xFFU) {
                if (serviceResetReq_) {
                    serviceResetReq_ = false;
                    serviceResetAck_ = true;
                    dirty310_        = true;
                    forceTelemEmit_  = true;
                }
            }
            break;

        case 0x180U:
            if (dlc >= 2U) {
                turboRaw180_ = static_cast<uint16_t>((static_cast<uint16_t>(d[0]) << 8) | d[1]);
            }
            break;

        case 0x183U:
            if (dlc >= 1U && ((d[0] >> 6) == 1U) && (d[0] & 0x20U) && chime_ && !ovr370Active_) {
                chime_->trigger(ICM_CHIME_SPA_BEEP, 90U, d[0], (dlc >= 2U) ? d[1] : 0U);
            }
            break;

        case 0x210U:
            if (dlc >= 1U) {
                const uint8_t newEsp = static_cast<uint8_t>((d[0] >> 5) & 0x03U);
                if (!have210_ || newEsp != espInd210_) {
                    have210_        = true;
                    espInd210_      = newEsp;
                    forceTelemEmit_ = true;
                    if (espOffActiveOnBus_ && espStartInd210_ != 0xFFU && newEsp != espStartInd210_) {
                        espToggledBy210_ = true;
                        if (!espUserHeld_) {
                            espOffActiveOnBus_  = false;
                            espMinHoldUntilMs_  = 0U;
                            espHardCapUntilMs_  = 0U;
                            espReinforceTxAtMs_ = 0U;
                            txEsp310PulseNow(nowMs);
                        }
                    }
                }
            }
            if (dlc >= 5U) {
                lowBrakeFluid440_ = (d[4] & 0x02U) != 0U;
            }
            if (dlc >= 6U) {
                variant210_    = static_cast<uint8_t>((d[4] >> 3) & 0x0FU);
                rhdVehicle_    = (d[5] & 0x80U) != 0U;
                lowCoolant440_ = (d[5] & 0x40U) != 0U;
            }
            break;

        case 0x211U:
            if (dlc >= 4U) {
                memcpy(raw211_, d, dlc);
                raw211Dlc_   = dlc;
                last211RxMs_ = nowMs;
                have211_     = true;
                handleBlink211(d, dlc, nowMs);
            }
            break;

        case 0x230U:
            if (dlc >= 1U) {
                ibusGear230_ = static_cast<uint8_t>((d[0] >> 4) & 0x07U);
            }
            break;

        case 0x290U:
            if (dlc >= 5U) {
                if (d[3] >= 0x10U) {
                    instBrt_ = d[3];
                    dirty460_ = true;
                }
                handleStalk290(d, dlc, nowMs);
            }
            break;

        case 0x300U:
            if (dlc >= 2U) {
                memcpy(rawBcm300_, d, dlc);   // full OEM payload + DLC for read-modify-write
                rawBcm300Dlc_ = dlc;
                last300RxMs_  = nowMs;
                haveBcm300_   = true;
                parkBrake300_ = (d[1] & 0x08U) != 0U;
                syncExtra300(nowMs, true);
            }
            break;

        case 0x310U:
            if (dlc >= 7U) {
                memset(raw310_, 0, sizeof(raw310_));
                memcpy(raw310_, d, (dlc > 8U) ? 8U : dlc);
                raw310_[1]     &= static_cast<uint8_t>(~0x01U); // Never latch transient ESP press bit in mirror
                raw310Dlc_      = (dlc > 8U) ? 8U : dlc;
                last310RxMs_    = nowMs;
                have310_        = true;
                unitCfg_        = d[0] & 0x30U;
                moreAuxOn_      = (d[5] & 0x20U) != 0U;
                doorLockMask_   = d[6] & 0xF0U;
                forceTelemEmit_ = true;
            }
            break;

        case 0x320U:
            if (dlc >= 1U) {
                const bool locked = (d[0] & 0x03U) != 0U;
                if (locked != doorsLocked320_) {
                    if (doorsLocked320_ && !locked && powerMode_ == ICM_PWR_SLEEP_OFF) {
                        noKeyWakeUntilMs_ = (nowMs + 15000UL) | 1UL;
                        keyOutStartMs_    = 0U;
                        sidSleeping_      = false;
                    } else if (!doorsLocked320_ && locked && powerMode_ == ICM_PWR_SLEEP_OFF && doorMask_ == 0U) {
                        noKeyWakeUntilMs_ = 0U;
                        if (keyOutStartMs_ == 0U) {
                            keyOutStartMs_ = nowMs;
                        }
                    }
                    doorsLocked320_ = locked;
                    forceTelemEmit_ = true;
                }
            }
            break;

        case 0x370U:
            if (dlc >= 2U) {
                const bool hl = (d[1] & 0x80U) != 0U;
                if (hl != headlights370On_) {
                    headlights370On_ = hl;
                    dirty460_        = true;
                    forceTelemEmit_  = true;
                }
                if (dlc >= 3U) {
                    memcpy(rawUec370_, d, dlc);   // full OEM payload + DLC (headlight bits live here)
                    rawUec370Dlc_ = dlc;
                    last370RxMs_  = nowMs;
                    haveUec370_   = true;
                    syncExtra370(nowMs, true);
                }
            }
            break;

        case 0x380U:
            if (dlc >= 1U) {
                brake380_ = (d[0] & 0x20U) != 0U;
            }
            break;

        case 0x390U:
            if (dlc >= 1U) {
                hotWarn170_ = (d[0] & 0x02U) != 0U;
            }
            break;

        case 0x400U:
            if (dlc >= 1U && router_ && !uartSleepActive_ && !flashSafeMode_ &&
                (!ibus_ || !ibus_->isRawCanStreamEnabled())) {
                const uint8_t clen = (dlc > 3U) ? 3U : dlc;
                if (memcmp(lastAcc400_, d, clen) != 0 || (nowMs - lastAcc400FwdMs_) >= 750UL) {
                    memset(lastAcc400_, 0, sizeof(lastAcc400_));
                    memcpy(lastAcc400_, d, clen);
                    lastAcc400FwdMs_ = nowMs;
                    IcmCanFramePayload cf{};
                    cf.bus_id = ICM_BUS_IBUS;
                    cf.dlc    = dlc;
                    cf.can_id = 0x400U;
                    cf.ts_ms  = nowMs;
                    memcpy(cf.data, d, min<uint8_t>(dlc, 8U));
                    router_->send(ICM_NODE_S3_MASTER, ICM_MSG_CAN_FRAME, ICM_FLAG_NONE, &cf, sizeof(cf));
                }
            }
            break;

        case 0x440U:
            break;

        case 0x445U:
            if (dlc >= 2U && d[1] > 0U && d[1] < 250U) {
                ambientC_ = static_cast<int16_t>(d[1] / 2) - 40;
            }
            break;

        case 0x460U:
            if (dlc >= 5U) {
                const bool np = (d[0] & 0x40U) != 0U;
                if (np != nightPanelOn_) {
                    nightPanelOn_   = np;
                    forceTelemEmit_ = true;
                }
                if (d[4] >= 0x10U) {
                    instBrt_ = d[4];
                }
            }
            break;

        case 0x490U:
            if (dlc >= 2U) {
                uint8_t m = 0U;
                const bool drvOpen  = ((d[0] & 0x80U) == 0U) && (((d[1] >> 6) & 0x03U) == 2U);
                const bool passOpen = ((d[0] & 0x40U) == 0U) && (((d[1] >> 4) & 0x03U) == 2U);
                const bool rlOpen   = ((d[0] & 0x20U) == 0U) && (((d[1] >> 2) & 0x03U) == 2U);
                const bool rrOpen   = ((d[0] & 0x10U) == 0U) && ((d[1] & 0x03U) == 2U);
                const bool trkOpen  = ((d[0] & 0x08U) == 0U) && ((d[0] & 0x03U) == 2U);
                if (rhdVehicle_) {
                    if (passOpen) m |= 0x01U;
                    if (drvOpen)  m |= 0x02U;
                } else {
                    if (drvOpen)  m |= 0x01U;
                    if (passOpen) m |= 0x02U;
                }
                if (rlOpen)  m |= 0x04U;
                if (rrOpen)  m |= 0x08U;
                if (trkOpen) m |= 0x10U;
                if (m != doorMask_) {
                    if ((m & static_cast<uint8_t>(~doorMask_)) != 0U && chime_) {
                        chime_->trigger(ICM_CHIME_DOOR_KEY, 140U, d[0], d[1]);
                    }
                    doorMask_       = m;
                    forceTelemEmit_ = true;
                }
            }
            break;

        case 0x500U:
            if (dlc >= 1U && (d[0] & 0x02U) && chime_ && !ovr370Active_) {
                chime_->trigger(ICM_CHIME_SPA_BEEP, 90U, d[0], (dlc >= 2U) ? d[1] : 0U);
            }
            break;

        case 0x520U:
            if (!flashSafeMode_ && rtc_) {
                rtc_->observeBcm0x520(d, dlc, nowMs);
            }
            break;

        case 0x545U:
            if (dlc >= 1U && router_ && !uartSleepActive_ && !flashSafeMode_ &&
                (!ibus_ || !ibus_->isRawCanStreamEnabled())) {
                const uint8_t clen = (dlc > 8U) ? 8U : dlc;
                if (memcmp(lastAcc545_, d, clen) != 0 || (nowMs - lastAcc545FwdMs_) >= 750UL) {
                    memset(lastAcc545_, 0, sizeof(lastAcc545_));
                    memcpy(lastAcc545_, d, clen);
                    lastAcc545FwdMs_ = nowMs;
                    IcmCanFramePayload cf{};
                    cf.bus_id = ICM_BUS_IBUS;
                    cf.dlc    = clen;
                    cf.can_id = 0x545U;
                    cf.ts_ms  = nowMs;
                    memcpy(cf.data, d, clen);
                    router_->send(ICM_NODE_S3_MASTER, ICM_MSG_CAN_FRAME, ICM_FLAG_NONE, &cf, sizeof(cf));
                }
            }
            break;

        case 0x575U:
            if (dlc >= 1U && router_ && !uartSleepActive_ && !flashSafeMode_ &&
                (!ibus_ || !ibus_->isRawCanStreamEnabled())) {
                if (d[0] != lastAcc575_ || (nowMs - lastAcc575FwdMs_) >= 750UL) {
                    lastAcc575_      = d[0];
                    lastAcc575FwdMs_ = nowMs;
                    IcmCanFramePayload cf{};
                    cf.bus_id  = ICM_BUS_IBUS;
                    cf.dlc     = 1U;
                    cf.can_id  = 0x575U;
                    cf.ts_ms   = nowMs;
                    cf.data[0] = d[0];
                    router_->send(ICM_NODE_S3_MASTER, ICM_MSG_CAN_FRAME, ICM_FLAG_NONE, &cf, sizeof(cf));
                }
            }
            break;

        case 0x535U:
            if (dlc >= 4U) {
                lowFuel_ = ((d[0] & 0x60U) != 0U);
                const uint16_t usedRaw = static_cast<uint16_t>((static_cast<uint16_t>(d[1]) << 8) | d[2]);
                if (!haveUsedRaw535_) {
                    prevUsedRaw535_ = usedRaw;
                    haveUsedRaw535_ = true;
                } else {
                    const uint16_t dRaw = static_cast<uint16_t>(usedRaw - prevUsedRaw535_);
                    prevUsedRaw535_     = usedRaw;
                    if (dRaw > 0U && dRaw <= 500U) {
                        const uint32_t totTenths = usedFuelSubMlRem_ + static_cast<uint32_t>(dRaw) * 26UL;
                        usedFuelMl_             += (totTenths / 10UL);
                        usedFuelSubMlRem_        = (totTenths % 10UL);
                    }
                }
                remFuelPct_ = static_cast<int8_t>(d[3] <= 100U ? d[3] : 100U);
                if (remFuelPct_ >= 0 && remFuelPct_ <= 12) {
                    lowFuel_ = true;
                }
            } else if (dlc >= 2U) {
                remFuelPct_ = static_cast<int8_t>((static_cast<uint16_t>(d[1]) * 100U + 127U) / 255U);
                lowFuel_    = ((d[0] & 0x60U) != 0U) || (remFuelPct_ <= 12);
            }
            break;

        case 0x690U:
            if (dlc >= 8U) {
                memcpy(&vinBuf_[1], d, 8U);
                haveVin690_ = true;
            }
            break;

        case 0x700U:
            if (dlc >= 8U) {
                memcpy(&vinBuf_[9], d, 8U);
                vinBuf_[17] = '\0';
                haveVin700_ = true;
            }
            break;

        default:
            break;
    }

    if (haveVin690_ && haveVin700_ && (!vinSent_ || strncmp(vinBuf_, lastBroadcastVin_, 17) != 0)) {
        vinSent_ = true;
        strncpy(lastBroadcastVin_, vinBuf_, 17);
        lastBroadcastVin_[17] = '\0';
        diag_.setVin(vinBuf_);
        if (router_) {
            IcmVinPayload vp{};
            memcpy(vp.vin, vinBuf_, 18);
            router_->send(ICM_NODE_BROADCAST, ICM_MSG_VIN, ICM_FLAG_HIGH_PRIO, &vp, sizeof(vp));
        }
    }
}

bool Icm2Emulator::txEsp310PulseNow(uint32_t nowMs) {
    if (!ibus_ || !busAwake_ || (powerMode_ < ICM_PWR_IGN_ON) ||
        flashSafeMode_ || isCommMuted28Now() || !isEspBtnTxAllowed()) {
        return false;
    }
    uint8_t f310[8] = { 0x00U, 0x00U, 0x00U, 0x42U, 0x40U, 0x00U, 0x00U, 0x00U };
    uint8_t dlc = 8U;
    if (have310_) {
        // Mirror live vehicle/head-unit 0x310 frame verbatim so zero climate/unit/lock bits change!
        memcpy(f310, raw310_, sizeof(f310));
        dlc = (raw310Dlc_ >= 7U && raw310Dlc_ <= 8U) ? raw310Dlc_ : 8U;
    } else if (!isPassiveMode()) {
        if (hasCustom310_) {
            memcpy(f310, custom310Image_, sizeof(f310));
        }
        f310[0] = static_cast<uint8_t>((unitCfgExplicit_ ? (unitCfg_ & 0x30U) : (f310[0] & 0x30U)) |
                                       (serviceResetReq_ ? 0x01U : 0x00U));
        f310[5] = static_cast<uint8_t>((clearActiveOnBus_ ? 0x80U : 0x00U) | (moreAuxOn_ ? 0x20U : 0x00U));
        f310[6] = static_cast<uint8_t>((f310[6] & 0x0FU) | (doorLockMask_ & 0xF0U));
    }
    f310[1] = static_cast<uint8_t>((f310[1] & static_cast<uint8_t>(~0x01U)) | (espOffActiveOnBus_ ? 0x01U : 0x00U));
    const bool sent = ibus_->transmitUserButtonFrame(0x310U, f310, dlc);
    if (sent && !isPassiveMode()) {
        last310TxMs_ = nowMs;
    }
    return sent;
}

bool Icm2Emulator::tx310Now(uint32_t nowMs) {
    if (!ibus_ || !busAwake_ || flashSafeMode_ || isCommMuted28Now() || !is310TxAllowed()) {
        dirty310_ = true;
        return false;
    }
    if (last310TxMs_ != 0U && (nowMs - last310TxMs_) < k310MinSpacingMs) {
        dirty310_ = true;   // edge coalesced: servicePeriodicIcm2Tx() sends it once 100 ms spacing elapses
        return false;
    }
    // Saab 9-3 I-Bus 0x310 (DLC 8), factory idle image 00 00 00 42 40 00 00 00
    uint8_t f310[8] = { 0x00U, 0x00U, 0x00U, 0x42U, 0x40U, 0x00U, 0x00U, 0x00U };
    if (hasCustom310_) {
        f310[3] = custom310Image_[3];
        f310[4] = custom310Image_[4];
    }
    // b0: [5:4] UnitConfig (0x10 metric / 0x20 imperial, 0x00 idle) | [0] ServiceResetReq
    f310[0] = static_cast<uint8_t>((unitCfgExplicit_ ? (unitCfg_ & 0x30U) : 0x00U) | (serviceResetReq_ ? 0x01U : 0x00U));
    // b1: [0] EspOffButton (SPA 0x04 / rear defrost 0x10 are never latched by the emulator)
    f310[1] = espOffActiveOnBus_ ? 0x01U : 0x00U;
    f310[2] = 0x00U;
    // b5: [7] CLEAR long press | [5] SID-C spare toggle
    f310[5] = static_cast<uint8_t>((clearActiveOnBus_ ? 0x80U : 0x00U) | (moreAuxOn_ ? 0x20U : 0x00U));
    f310[6] = static_cast<uint8_t>(doorLockMask_ & 0xF0U);
    f310[7] = 0x00U;
    // 0x310 is now packed and transmitted 1:1 by S3 Icm2Emulator (icm2_virtual_eeprom.h)
    (void)f310;
    dirty310_    = false;
    last310TxMs_ = nowMs;
    return true;
}

bool Icm2Emulator::tx460Now(uint32_t nowMs) {
    if (!ibus_ || !busAwake_ || flashSafeMode_ || isCommMuted28Now() || !isIllumSelectTxAllowed()) {
        dirty460_ = true;
        return false;
    }
    uint8_t f460[5] = {};
    f460[0] = nightPanelOn_ ? 0x40U : 0x00U;
    f460[1] = headlights370On_ ? instBrt_ : 0x00U;
    f460[2] = headlights370On_ ? (nightPanelOn_ ? static_cast<uint8_t>(instBrt_ / 2U) : instBrt_) : 0x00U;
    f460[3] = ambientLvl_;
    f460[4] = nightPanelOn_ ? static_cast<uint8_t>(instBrt_ / 2U) : instBrt_;
    const bool sent = ibus_->transmit(0x460U, f460, 5U, true);
    if (sent) {
        dirty460_    = false;
        last460TxMs_ = nowMs;
    } else {
        dirty460_    = true;
    }
    return sent;
}

bool Icm2Emulator::tx740Now(uint32_t nowMs) {
    if (!ibus_ || !busAwake_ || flashSafeMode_ || isCommMuted28Now() || !isIllumSelectTxAllowed()) {
        dirty740_ = true;
        return false;
    }
    uint8_t f740[6] = {};
    const bool sent = ibus_->transmit(0x740U, f740, 6U, true);
    if (sent) {
        dirty740_    = false;
        last740TxMs_ = nowMs;
    } else {
        dirty740_    = true;
    }
    return sent;
}

void Icm2Emulator::handleDashButtonCmd(const IcmDashButtonPayload& cmd, uint32_t nowMs) {
    const uint16_t pulse = (cmd.pulse_ms >= 50U && cmd.pulse_ms <= 5000U) ? cmd.pulse_ms : 250U;
    switch (cmd.button_id) {
        case ICM_BTN_NONE_IDLE:
            espUserHeld_   = false;
            clearUserHeld_ = false;
            if (espOffActiveOnBus_) {
                if (espMinHoldUntilMs_ != 0U && static_cast<int32_t>(nowMs - espMinHoldUntilMs_) < 0 && !espToggledBy210_) {
                    espHardCapUntilMs_ = espMinHoldUntilMs_;
                } else {
                    espOffActiveOnBus_  = false;
                    espMinHoldUntilMs_  = 0U;
                    espHardCapUntilMs_  = 0U;
                    espReinforceTxAtMs_ = 0U;
                    txEsp310PulseNow(nowMs);
                }
            }
            if (clearActiveOnBus_) {
                if (clearMinHoldUntilMs_ != 0U && static_cast<int32_t>(nowMs - clearMinHoldUntilMs_) < 0) {
                    clearHardCapUntilMs_ = clearMinHoldUntilMs_;
                } else {
                    clearActiveOnBus_    = false;
                    clearMinHoldUntilMs_ = 0U;
                    clearHardCapUntilMs_ = 0U;
                    tx310Now(nowMs);
                }
            }
            if (customActiveOnBus_) {
                customActiveOnBus_ = false;
                customHoldUntilMs_ = 0U;
                tx310Now(nowMs);
            }
            forceTelemEmit_ = true;
            break;

        case ICM_BTN_ESP_OFF: {
            if (!isEspBtnTxAllowed() || flashSafeMode_ || isCommMuted28Now()) {
                espUserHeld_        = false;
                espOffActiveOnBus_  = false;
                espMinHoldUntilMs_  = 0U;
                espHardCapUntilMs_  = 0U;
                espReinforceTxAtMs_ = 0U;
                break;
            }
            const uint32_t minDur = (pulse > 320U) ? pulse : 320UL;
            if (cmd.action == ICM_BTN_ACT_MOMENTARY_PULSE) {
                if (!espOffActiveOnBus_) {
                    espStartInd210_  = have210_ ? espInd210_ : 0xFFU;
                    espToggledBy210_ = false;
                }
                espUserHeld_        = false;
                espOffActiveOnBus_  = true;
                espMinHoldUntilMs_  = (nowMs + minDur) | 1UL;
                espHardCapUntilMs_  = espMinHoldUntilMs_;
                espReinforceTxAtMs_ = (nowMs + 150UL) | 1UL;
                txEsp310PulseNow(nowMs);
            } else if (cmd.action == ICM_BTN_ACT_TOGGLE) {
                espUserHeld_        = false;
                espOffActiveOnBus_  = !espOffActiveOnBus_;
                if (espOffActiveOnBus_) {
                    espStartInd210_  = have210_ ? espInd210_ : 0xFFU;
                    espToggledBy210_ = false;
                }
                espMinHoldUntilMs_  = espOffActiveOnBus_ ? ((nowMs + 320UL) | 1UL) : 0U;
                espHardCapUntilMs_  = espOffActiveOnBus_ ? ((nowMs + 4000UL) | 1UL) : 0U;
                espReinforceTxAtMs_ = espOffActiveOnBus_ ? ((nowMs + 150UL) | 1UL) : 0U;
                txEsp310PulseNow(nowMs);
            } else if (cmd.action == ICM_BTN_ACT_PRESS) {
                const bool rising   = !espOffActiveOnBus_;
                espUserHeld_        = true;
                espOffActiveOnBus_  = true;
                if (rising) {
                    espStartInd210_  = have210_ ? espInd210_ : 0xFFU;
                    espToggledBy210_ = false;
                }
                if (rising || espMinHoldUntilMs_ == 0U) {
                    espMinHoldUntilMs_  = (nowMs + 320UL) | 1UL;
                    espReinforceTxAtMs_ = (nowMs + 150UL) | 1UL;
                }
                espHardCapUntilMs_ = (nowMs + 4000UL) | 1UL;
                txEsp310PulseNow(nowMs);
            } else {
                espUserHeld_ = false;
                if (espOffActiveOnBus_ && !espToggledBy210_ &&
                    espMinHoldUntilMs_ != 0U && static_cast<int32_t>(nowMs - espMinHoldUntilMs_) < 0) {
                    espHardCapUntilMs_ = espMinHoldUntilMs_;
                } else {
                    const bool wasActive = espOffActiveOnBus_;
                    espOffActiveOnBus_  = false;
                    espMinHoldUntilMs_  = 0U;
                    espHardCapUntilMs_  = 0U;
                    espReinforceTxAtMs_ = 0U;
                    if (wasActive) txEsp310PulseNow(nowMs);
                }
            }
            forceTelemEmit_ = true;
            break;
        }

        case ICM_BTN_NIGHT_PANEL:
            if (cmd.action == ICM_BTN_ACT_TOGGLE) nightPanelOn_ = !nightPanelOn_;
            else if (cmd.action == ICM_BTN_ACT_PRESS) nightPanelOn_ = true;
            else if (cmd.action == ICM_BTN_ACT_RELEASE) nightPanelOn_ = false;
            if (cmd.manual_dimmer >= 16U) {
                instBrt_ = cmd.manual_dimmer;
            }
            tx460Now(nowMs);
            forceTelemEmit_ = true;
            break;

        case ICM_BTN_BRT_UP:
            if (cmd.action != ICM_BTN_ACT_RELEASE) {
                if (cmd.manual_dimmer >= 16U) {
                    instBrt_ = cmd.manual_dimmer;
                } else {
                    instBrt_ = (instBrt_ <= 239U) ? static_cast<uint8_t>(instBrt_ + 16U) : 255U;
                }
                tx460Now(nowMs);
                forceTelemEmit_ = true;
            }
            break;

        case ICM_BTN_BRT_DOWN:
            if (cmd.action != ICM_BTN_ACT_RELEASE) {
                if (cmd.manual_dimmer >= 16U) {
                    instBrt_ = cmd.manual_dimmer;
                } else {
                    instBrt_ = (instBrt_ >= 51U) ? static_cast<uint8_t>(instBrt_ - 16U) : 35U;
                }
                tx460Now(nowMs);
                forceTelemEmit_ = true;
            }
            break;

        case ICM_BTN_CLEAR: {
            const uint32_t minDur = (pulse > 200U) ? pulse : 200UL;
            if (cmd.action == ICM_BTN_ACT_MOMENTARY_PULSE) {
                clearUserHeld_       = false;
                clearActiveOnBus_    = true;
                clearMinHoldUntilMs_ = (nowMs + minDur) | 1UL;
                clearHardCapUntilMs_ = clearMinHoldUntilMs_;
                tx310Now(nowMs);
            } else if (cmd.action == ICM_BTN_ACT_PRESS) {
                const bool rising    = !clearActiveOnBus_;
                clearUserHeld_       = true;
                clearActiveOnBus_    = true;
                if (rising || clearMinHoldUntilMs_ == 0U) {
                    clearMinHoldUntilMs_ = (nowMs + 200UL) | 1UL;
                }
                clearHardCapUntilMs_ = (nowMs + 4000UL) | 1UL;
                tx310Now(nowMs);
            } else {
                clearUserHeld_ = false;
                if (clearActiveOnBus_ && clearMinHoldUntilMs_ != 0U && static_cast<int32_t>(nowMs - clearMinHoldUntilMs_) < 0) {
                    clearHardCapUntilMs_ = clearMinHoldUntilMs_;
                } else {
                    const bool wasActive = clearActiveOnBus_;
                    clearActiveOnBus_    = false;
                    clearMinHoldUntilMs_ = 0U;
                    clearHardCapUntilMs_ = 0U;
                    if (wasActive) tx310Now(nowMs);
                }
            }
            forceTelemEmit_ = true;
            break;
        }

        case ICM_BTN_SELECT:
            if (cmd.action == ICM_BTN_ACT_PRESS || cmd.action == ICM_BTN_ACT_MOMENTARY_PULSE) {
                tx740Now(nowMs);
            }
            break;

        case ICM_BTN_SERVICE_RESET:
            if (cmd.action == ICM_BTN_ACT_TOGGLE) {
                serviceResetReq_ = !serviceResetReq_;
            } else {
                serviceResetReq_ = (cmd.action != ICM_BTN_ACT_RELEASE);
            }
            if (serviceResetReq_) {
                serviceResetAck_ = false;
            }
            tx310Now(nowMs);
            forceTelemEmit_ = true;
            break;

        case ICM_BTN_CUSTOM_MENU: {
            const uint32_t minDur = (pulse > 200U) ? pulse : 200UL;
            if (cmd.action != ICM_BTN_ACT_RELEASE) {
                customActiveOnBus_ = true;
                customHoldUntilMs_ = (nowMs + minDur) | 1UL;
                tx310Now(nowMs);
                tx740Now(nowMs);
            } else {
                customActiveOnBus_ = false;
                customHoldUntilMs_ = 0U;
                tx310Now(nowMs);
            }
            forceTelemEmit_ = true;
            break;
        }

        case ICM_BTN_MORE:
            if (cmd.action == ICM_BTN_ACT_TOGGLE) {
                moreAuxOn_ = !moreAuxOn_;
            } else {
                moreAuxOn_ = (cmd.action != ICM_BTN_ACT_RELEASE);
            }
            tx310Now(nowMs);
            forceTelemEmit_ = true;
            break;

        default:
            break;
    }
}

void Icm2Emulator::handleCustom310Cmd(const IcmCustom310Payload& cmd, uint32_t nowMs) {
    unitCfg_      = cmd.unit_cfg & 0x30U;
    doorLockMask_ = cmd.door_lock_mask & 0xF0U;
    memcpy(custom310Image_, cmd.frame_0x310, 8U);
    hasCustom310_    = true;
    unitCfgExplicit_ = true;
    tx310Now(nowMs);
    forceTelemEmit_ = true;
}

void Icm2Emulator::sendWindowAe(uint8_t doorNode, uint8_t dir) {
    if (!ibus_) return;
    uint8_t tx[8] = {};
    if (dir == ICM_WIN_STOP) {
        // GMLAN $AE ReturnControlToECU: unconditionally clears override bits mid-travel
        tx[0] = 0x02U;
        tx[1] = 0xAEU;
        tx[2] = 0x00U;
    } else if (doorNode == ICM_WIN_DDM) {
        // ROM-verified DDM (0x243) $AE CPID 0x01 virtual manual-stage switch bits (preserves anti-pinch & stall cutoff)
        tx[0] = 0x06U;
        tx[1] = 0xAEU;
        tx[2] = 0x01U;
        if (!rhdVehicle_) {
            tx[3] = (dir == ICM_WIN_UP) ? 0x20U : 0x80U;
            tx[5] = 0xE0U;
        } else {
            tx[3] = (dir == ICM_WIN_UP) ? 0x04U : 0x10U;
            tx[5] = 0x1CU;
        }
    } else if (doorNode == ICM_WIN_PDM) {
        // ROM-verified PDM (0x248) $AE CPID 0x01 virtual manual-stage switch bits (CAN[4] & CAN[6])
        tx[0] = 0x06U;
        tx[1] = 0xAEU;
        tx[2] = 0x01U;
        tx[4] = (dir == ICM_WIN_UP) ? 0x20U : 0x80U;
        tx[6] = 0xE0U;
    } else {
        const uint8_t mask = (dir == ICM_WIN_UP) ? 0x01U : 0x02U;
        tx[0] = 0x06U;
        tx[1] = 0xAEU;
        tx[2] = 0x01U;
        tx[3] = mask;
        tx[5] = mask;
    }
    ibus_->transmit(doorCanId(doorNode), tx, 8U, true);
}

void Icm2Emulator::sendWindowTesterPresent(uint8_t doorNode) {
    if (!ibus_) return;
    const uint8_t tx[8] = { 0x01U, 0x3EU, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U };
    ibus_->transmit(doorCanId(doorNode), tx, 8U, true);
}

void Icm2Emulator::stopActiveWindow(uint32_t nowMs) {
    if (winActive_) {
        if (ibus_ && !isCommMuted28Now()) {
            sendWindowAe(winDoorNode_, ICM_WIN_STOP);
            winStopDoorNode_   = winDoorNode_;
            winStopRepeatAtMs_ = (nowMs + 25UL) | 1UL;
        } else {
            winStopRepeatAtMs_ = 0U;
        }
        winActive_          = false;
        winDir_             = ICM_WIN_STOP;
        winConfirmAtMs_     = 0U;
        winNextKeepAliveMs_ = 0U;
    }
}

void Icm2Emulator::handleWindowCtrlCmd(const IcmWindowCtrlPayload& cmd, uint32_t nowMs) {
    if (cmd.dir == ICM_WIN_STOP || !busAwake_ || flashSafeMode_ || isCommMuted28Now()) {
        stopActiveWindow(nowMs);
        return;
    }
    if (cmd.dir != ICM_WIN_UP && cmd.dir != ICM_WIN_DOWN) {
        return;
    }
    const uint16_t ttl = (cmd.hold_ttl_ms >= 80U && cmd.hold_ttl_ms <= 500U) ? cmd.hold_ttl_ms : 350U;
    const bool newEdge = !winActive_ || (winDoorNode_ != cmd.door_node) || (winDir_ != cmd.dir);
    if (newEdge) {
        if (winActive_) {
            sendWindowAe(winDoorNode_, ICM_WIN_STOP);
        }
        winActive_          = true;
        winDoorNode_        = cmd.door_node;
        winDir_             = cmd.dir;
        winStopRepeatAtMs_  = 0U;
        sendWindowAe(winDoorNode_, winDir_);
        winConfirmAtMs_     = (nowMs + 20UL) | 1UL;
        winNextKeepAliveMs_ = (nowMs + 450UL) | 1UL;
    }
    winExpiresMs_ = nowMs + ttl;
}

void Icm2Emulator::setFlashSafeActive(bool en, uint32_t nowMs) {
    if (en == flashSafeMode_) {
        return;
    }
    flashSafeMode_ = en;
    if (en) {
        espUserHeld_        = false;
        espOffActiveOnBus_  = false;
        espMinHoldUntilMs_  = 0U;
        espHardCapUntilMs_  = 0U;
        espReinforceTxAtMs_ = 0U;
        stopActiveWindow(nowMs);
        releaseAllLightingOverrides(nowMs);
        scanner_.abort();
        pendingFake045_ = false;
        if (rtc_) {
            rtc_->cancelPending0x670();
        }
        if (ibus_) {
            ibus_->setListenOnly(false);
            ibus_->setFlashSafeMode(true);
        }
        diag_.setPermissions(false, false);
    } else {
        if (ibus_) {
            ibus_->setFlashSafeMode(false);
            if (ibus_->bitrate() != IBusDriver::kNominalBitrate) {
                ibus_->setBitrate(IBusDriver::kNominalBitrate);   // SD flasher session ended / S3 lost
            }
        }
        diag_.setPermissions(isIbusDiagAllowed(), false);
        syncDiagMarriageState();
    }
}

void Icm2Emulator::onUartPacket(const IcmPacketHeader& hdr, const uint8_t* payload) {
    const uint32_t nowMs = millis();
    switch (hdr.msg_type) {
        case ICM_MSG_HEARTBEAT:
            // Accept legacy 25-byte and current 26-byte (link_flags) heartbeats; only the first bytes matter here
            if (hdr.payload_len >= 5U) {
                IcmHeartbeatPayload hb{};
                memcpy(&hb, payload, (hdr.payload_len < sizeof(hb)) ? hdr.payload_len : sizeof(hb));
                if (hdr.src_node == ICM_NODE_S3_MASTER && ibus_) {
                    const bool fs = (hb.status_flags & ICM_HB_FLG_FLASH_SAFE) != 0U;
                    setFlashSafeActive(fs, nowMs);
                    if (fs) {
                        flashSafeLeaseMs_ = nowMs;
                    }
                    // Re-assert every S3 heartbeat so the driver-level Flash-Safe flag can never latch
                    // (e.g. after the driver's raw-stream lease cleared it independently).
                    ibus_->setFlashSafeMode(flashSafeMode_);
                    ibus_->setRawCanStreamEnabled((hb.status_flags & ICM_HB_FLG_STREAM_IBUS) != 0U, nowMs);
                } else if (hdr.src_node == ICM_NODE_C6_PBUS_HPD) {
                    c1HbPbusOk_ = (hb.status_flags & ICM_HB_FLG_BUS_OK) != 0U;
                    lastC1HbMs_ = nowMs;
                }
            }
            break;

        case ICM_MSG_TELEM_PBUS:
            if (hdr.payload_len == sizeof(IcmTelemPbusPayload)) {
                IcmTelemPbusPayload p{};
                memcpy(&p, payload, sizeof(p));
                if (prevPbusRpm_ > 0U && p.rpm == 0U) {
                    emitLogFlush(2U);
                }
                if (p.crank_status != lastPbusCrankSt_) {
                    lastPbusCrankSt_ = p.crank_status;
                    forceTelemEmit_  = true;
                }
                prevPbusRpm_     = p.rpm;
                pbusTelem_       = p;
                lastPbusTelemMs_ = nowMs;
            }
            break;

        case ICM_MSG_SPECIAL_CFG:
            // Legacy 4-byte payload (no blink_count -> 0 = default 3) or current 5-byte payload
            if (hdr.payload_len >= 4U) {
                IcmSpecialCfgPayload sc{};
                memcpy(&sc, payload, (hdr.payload_len < sizeof(sc)) ? hdr.payload_len : sizeof(sc));
                specialFlags_      = sc.special_flags;
                comfortBlinkCount_ = sc.blink_count;
                if ((sc.bus_tx_flags & ICM_BUSTX_CFG_VALID) != 0U) {
                    applyBusModeConfig(sc.debug_mode, sc.bus_tx_flags, nowMs);
                }
                if (ibus_) {
                    ibus_->setPassiveLightingTx(isPassiveMode() && isSpecialLightingAllowed());
                }
                if (!isEspBtnTxAllowed() && espOffActiveOnBus_) {
                    espUserHeld_        = false;
                    espOffActiveOnBus_  = false;
                    espMinHoldUntilMs_  = 0U;
                    espHardCapUntilMs_  = 0U;
                    espReinforceTxAtMs_ = 0U;
                }
                if (!isSpecialLightingAllowed() &&
                    (comfortDir_ != 0U || blinkSessionActive_ || chmslStrobeActive_ || ovr300Active_ || ovr370Active_ || ovr091Active_)) {
                    releaseAllLightingOverrides(nowMs);
                }
                if ((specialFlags_ & ICM_SPEC_COMFORT_BLINKERS) == 0U && comfortDir_ != 0U) {
                    stopComfort(nowMs, true);
                }
                if ((specialFlags_ & ICM_SPEC_CHMSL_3BLINK) == 0U) {
                    chmslStrobeActive_ = false;
                    chmslLastStep_     = 0xFFU;
                }
                // Each sync function enforces its own toggle/ignition/bus-awake/$28/mirror gates
                // (Passive allows only these lighting frames; identity frames stay driver-muted)
                syncExtra300(nowMs, false);
                syncExtra370(nowMs, false);
                syncUnified091(nowMs, false);
                forceTelemEmit_ = true;
            }
            break;

        case ICM_MSG_RTC_SET:
            if (hdr.payload_len == sizeof(IcmRtcSetPayload) && rtc_) {
                IcmRtcSetPayload r{};
                memcpy(&r, payload, sizeof(r));
                if (rtc_->setTime(r.year, r.month, r.day, r.hour, r.minute, r.second)) {
                    if (r.sync_bcm_0x670 != 0U && isFullIcm2CloneTxAllowed()) {
                        if (ibus_ && isHvWakeAllowed() && !flashSafeMode_ && !isCommMuted28Now()) {
                            ibus_->wakeBusIfNeeded(nowMs);
                        }
                        rtc_->requestBcmSync0x670(true);
                    }
                    forceTelemEmit_ = true;
                }
                if (router_) {
                    IcmRtcStatusPayload st{};
                    rtc_->fillStatusPayload(st);
                    router_->send(ICM_NODE_S3_MASTER, ICM_MSG_RTC_STATUS, ICM_FLAG_HIGH_PRIO, &st, sizeof(st));
                }
            }
            break;

        case ICM_MSG_ICM2_BUTTON:
            if (hdr.payload_len == sizeof(IcmDashButtonPayload)) {
                IcmDashButtonPayload btn{};
                memcpy(&btn, payload, sizeof(btn));
                if (btn.action != ICM_BTN_ACT_RELEASE && ibus_ && isHvWakeAllowed() && !flashSafeMode_ && !isCommMuted28Now()) {
                    ibus_->wakeBusIfNeeded(nowMs);
                }
                handleDashButtonCmd(btn, nowMs);
            }
            break;

        case ICM_MSG_ICM2_CUSTOM_310:
            if (hdr.payload_len == sizeof(IcmCustom310Payload)) {
                IcmCustom310Payload c{};
                memcpy(&c, payload, sizeof(c));
                if (ibus_ && isHvWakeAllowed() && !flashSafeMode_ && !isCommMuted28Now()) {
                    ibus_->wakeBusIfNeeded(nowMs);
                }
                handleCustom310Cmd(c, nowMs);
            }
            break;

        case ICM_MSG_WINDOW_CTRL:
            if (hdr.payload_len == sizeof(IcmWindowCtrlPayload)) {
                IcmWindowCtrlPayload w{};
                memcpy(&w, payload, sizeof(w));
                if (w.dir != ICM_WIN_STOP && ibus_ && isHvWakeAllowed() && !flashSafeMode_ && !isCommMuted28Now()) {
                    ibus_->wakeBusIfNeeded(nowMs);
                }
                handleWindowCtrlCmd(w, nowMs);
            }
            break;

        case ICM_MSG_CAN_BITRATE:
            if (hdr.payload_len == sizeof(IcmCanBitratePayload) && ibus_) {
                IcmCanBitratePayload req{};
                memcpy(&req, payload, sizeof(req));
                if (req.bus_id == ICM_BUS_IBUS &&
                    (req.action == ICM_BITRATE_ACT_SET || req.action == ICM_BITRATE_ACT_RESTORE)) {
                    IcmCanBitratePayload rep{};
                    rep.bus_id = ICM_BUS_IBUS;
                    rep.action = ICM_BITRATE_ACT_REPLY;
                    rep.seq    = req.seq;
                    if (req.action == ICM_BITRATE_ACT_RESTORE) {
                        rep.status = ibus_->setBitrate(IBusDriver::kNominalBitrate);
                    } else {
                        rep.status = flashSafeMode_ ? ibus_->setBitrate(req.bitrate)
                                                    : static_cast<uint8_t>(ICM_BITRATE_ST_NOT_SAFE);
                    }
                    rep.bitrate = ibus_->bitrate();
                    if (router_) {
                        router_->send(ICM_NODE_S3_MASTER, ICM_MSG_CAN_BITRATE, ICM_FLAG_HIGH_PRIO, &rep, sizeof(rep));
                    }
                }
            }
            break;

        case ICM_MSG_CAN_FRAME:
            if (hdr.payload_len == sizeof(IcmCanFramePayload) && ibus_) {
                IcmCanFramePayload f{};
                memcpy(&f, payload, sizeof(f));
                if (f.bus_id == ICM_BUS_IBUS) {
                    if (f.can_id == 0x101U || f.can_id == 0x247U) {
                        noteDiagRequest(f.can_id, f.data, f.dlc, nowMs);   // S3 ESP32 Tech 2 requests
                    }
                    if (f.can_id == 0x310U && f.dlc >= 7U) {
                        memset(raw310_, 0, sizeof(raw310_));
                        memcpy(raw310_, f.data, (f.dlc > 8U) ? 8U : f.dlc);
                        raw310_[1]  &= static_cast<uint8_t>(~0x01U);
                        raw310Dlc_   = (f.dlc > 8U) ? 8U : f.dlc;
                        last310RxMs_ = nowMs;
                        have310_     = true;
                        if (espOffActiveOnBus_) {
                            f.data[1] |= 0x01U;
                        }
                    }
                    const bool isNormalIcmInj = (f.can_id == 0x310U || f.can_id == 0x740U);
                    const bool blockedByMute28 = isNormalIcmInj && isCommMuted28Now();
                    const bool isInj = (f.frame_flags & (ICM_CAN_FLAG_SLCAN_INJ | ICM_CAN_FLAG_HV_WAKE)) != 0U;
                    if (isInj && !blockedByMute28 && ibus_->isListenOnly()) {
                        ibus_->setListenOnly(false);
                    }
                    bool txOk = false;
                    if (blockedByMute28) {
                        txOk = false;
                    } else if ((f.frame_flags & ICM_CAN_FLAG_HV_WAKE) != 0U) {
                        const uint16_t wakeId = (f.can_id != 0U) ? f.can_id : 0x100U;
                        const bool skipIfAwake = (f.frame_flags & ICM_CAN_FLAG_HV_SKIP_IF_AWAKE) != 0U;
                        txOk = ibus_->sendSwcanHvWakeup(wakeId, f.data, f.dlc, skipIfAwake);
                    } else {
                        if (!flashSafeMode_ && isHvWakeAllowed() && !isCommMuted28Now()) {
                            ibus_->wakeBusIfNeeded(nowMs);
                        }
                        txOk = ibus_->transmit(f.can_id, f.data, f.dlc, false, !isInj, isInj ? 25U : 0U);
                    }
                    if ((f.frame_flags & ICM_CAN_FLAG_TX_ACK_REQ) != 0U && router_) {
                        IcmCanTxAckPayload ack{};
                        ack.bus_id = ICM_BUS_IBUS;
                        ack.tx_ok  = txOk ? 1U : 0U;
                        ack.can_id = f.can_id;
                        ack.ticket = f.ts_ms;
                        router_->send(ICM_NODE_S3_MASTER, ICM_MSG_CAN_TX_ACK, ICM_FLAG_HIGH_PRIO, &ack, sizeof(ack));
                    }
                }
            }
            break;

        case ICM_MSG_DIAG_CMD:
            if (hdr.payload_len == sizeof(IcmDiagCmdPayload)) {
                IcmDiagCmdPayload cmd{};
                memcpy(&cmd, payload, sizeof(cmd));
                if ((cmd.bus_mask & 0x02U) != 0U) {
                    if (ibus_ && isHvWakeAllowed() && !flashSafeMode_ && !isCommMuted28Now()) {
                        ibus_->wakeBusIfNeeded(nowMs);
                    }
                    const bool pbusFresh = (lastPbusTelemMs_ > 0U) && (icm_elapsed_ms(nowMs, lastPbusTelemMs_) <= 2500UL);
                    const uint16_t curRpm = pbusFresh ? pbusTelem_.rpm : ibusRpm_;
                    if (cmd.cmd == ICM_DIAG_SCAN_ALL) {
                        scanner_.startScan(cmd.status_mask, nowMs);
                    } else if (cmd.cmd == ICM_DIAG_CLEAR_ALL) {
                        scanner_.startClear(curRpm, nowMs);
                    }
                }
            }
            break;

        case ICM_MSG_MARRIAGE_SYNC:
            if (hdr.payload_len == sizeof(IcmMarriageSyncPayload) && hdr.src_node != ICM_NODE_C6_IBUS_RTC) {
                if (debugMode_ == ICM_DBG_ON_FAKE) {
                    break;
                }
                IcmMarriageSyncPayload ms{};
                memcpy(&ms, payload, sizeof(ms));
                if (ms.action == ICM_MAR_ACT_ARM_LEARN) {
                    learnArmedUntilMs_ = (nowMs + 15000UL) | 1UL;
                    forceTelemEmit_    = true;
                } else if (ms.action == ICM_MAR_ACT_PROPOSE_CODES) {
                    learnArmedUntilMs_ = (nowMs + 15000UL) | 1UL;
                    if (ms.code_a != 0U && ms.code_a != 0xFFFFU) {
                        pendingCodeA_ = ms.code_a;
                        if (ms.code_b != 0U && ms.code_b != 0xFFFFU) {
                            marriageCodeA_          = ms.code_a;
                            marriageCodeB_          = ms.code_b;
                            married_                = true;
                            mismatchLockoutUntilMs_ = 0U;
                            saveMarriageNvs();
                            broadcastMarriageSync(ICM_MAR_ACT_STATUS);
                        } else if (tentativeCodeB_ != 0U && tentativeCodeB_ != 0xFFFFU) {
                            marriageCodeA_          = ms.code_a;
                            marriageCodeB_          = tentativeCodeB_;
                            married_                = true;
                            mismatchLockoutUntilMs_ = 0U;
                            saveMarriageNvs();
                            broadcastMarriageSync(ICM_MAR_ACT_STATUS);
                        }
                    }
                    forceTelemEmit_ = true;
                } else if (ms.action == ICM_MAR_ACT_VIRGINIZE) {
                    married_                = false;
                    marriageCodeA_          = 0U;
                    marriageCodeB_          = 0U;
                    pendingCodeA_           = 0U;
                    tentativeCodeB_         = 0U;
                    learnArmedUntilMs_      = 0U;
                    mismatchLockoutUntilMs_ = 0U;
                    diag_.clearMarriageTokens();
                    saveMarriageNvs();
                    broadcastMarriageSync(ICM_MAR_ACT_STATUS);
                    forceTelemEmit_         = true;
                } else if (ms.action == ICM_MAR_ACT_SET_VIN) {
                    ms.vin[17] = '\0';
                    if (strlen(ms.vin) >= 11U) {
                        strncpy(vinBuf_, ms.vin, 17);
                        vinBuf_[17] = '\0';
                        saveMarriageNvs();
                        broadcastMarriageSync(ICM_MAR_ACT_STATUS);
                        if (router_) {
                            IcmVinPayload vp{};
                            memcpy(vp.vin, vinBuf_, 18);
                            router_->send(ICM_NODE_BROADCAST, ICM_MSG_VIN, ICM_FLAG_HIGH_PRIO, &vp, sizeof(vp));
                        }
                        forceTelemEmit_ = true;
                    }
                }
            }
            break;

        default:
            break;
    }
}

void Icm2Emulator::updatePowerState(uint32_t nowMs) {
    if (last060Ms_ > 0U && icm_elapsed_ms(nowMs, last060Ms_) > 2500UL) {
        powerMode_ = ICM_PWR_SLEEP_OFF;
    }
    if (last090Ms_ > 0U && icm_elapsed_ms(nowMs, last090Ms_) > 2500UL) ism090_ = 0U;
    if (last140Ms_ > 0U && icm_elapsed_ms(nowMs, last140Ms_) > 2500UL) ign140_ = 0U;
    if (flashSafeMode_ && icm_elapsed_ms(nowMs, flashSafeLeaseMs_) > 3500UL) {
        setFlashSafeActive(false, nowMs);   // full teardown (driver flag, diag perms, bitrate) - never a bare flag clear
    }

    const bool ibusAlive  = ibus_ && ibus_->isHealthy(nowMs);
    const bool wakeSignal = (powerMode_ != ICM_PWR_SLEEP_OFF);
    const bool wasIbusHealthy = prevIbusHealthy_;   // captured BEFORE the update below (fresh-wake edge)

    if (rtc_) {
        const bool ibusJustWoke = (!prevIbusHealthy_ && ibusAlive);
        const bool keyJustWoke  = (prevPowerModeForRtc_ == ICM_PWR_SLEEP_OFF && powerMode_ != ICM_PWR_SLEEP_OFF);
        if (isFullIcm2CloneTxAllowed() && (ibusJustWoke || keyJustWoke)) {
            rtc_->notifyBusWake(nowMs, powerMode_ != ICM_PWR_SLEEP_OFF);
        }
    }
    prevIbusHealthy_     = ibusAlive;
    prevPowerModeForRtc_ = powerMode_;

    // Unified 3-second key-out Turtle shutdown + 15-second no-key I-Bus wake
    busAwake_ = wakeSignal && ibusAlive && !isCommMuted28Now();

    if (last108Ms_ != 0U && icm_elapsed_ms(nowMs, last108Ms_) > 1500UL) {
        ibusRpm_        = 0U;
        ibusSpeedKph10_ = 0U;
        ibusSpdValid_   = false;
        ibusSpdRejects_ = 0U;
    }

    if (powerMode_ != ICM_PWR_SLEEP_OFF) {
        keyOutStartMs_    = 0U;
        noKeyWakeUntilMs_ = 0U;
        sidSleeping_      = false;
    } else {
        // BUGFIX: prevIbusHealthy_ was already overwritten above, so the fresh I-Bus wake edge never fired
        const bool ibusEdgeWake = ibusAlive && (!wasIbusHealthy || (!sidSleeping_ && noKeyWakeUntilMs_ == 0U && keyOutStartMs_ == 0U));
        if (doorMask_ != 0U || ibusEdgeWake) {
            noKeyWakeUntilMs_ = (nowMs + 15000UL) | 1UL;
            keyOutStartMs_    = 0U;
            sidSleeping_      = false;
        } else if (noKeyWakeUntilMs_ != 0U && static_cast<int32_t>(nowMs - noKeyWakeUntilMs_) < 0) {
            keyOutStartMs_ = 0U;
            sidSleeping_   = false;
        } else {
            noKeyWakeUntilMs_ = 0U;
            if (keyOutStartMs_ == 0U) {
                keyOutStartMs_ = nowMs;
            }
            if ((nowMs - keyOutStartMs_) >= 3000UL) {
                sidSleeping_ = true;
            } else {
                sidSleeping_ = false;
            }
        }
    }
}

void Icm2Emulator::servicePeriodicIcm2Tx(uint32_t nowMs) {
    if (!ibus_) return;

    if (!busAwake_ || flashSafeMode_ || isCommMuted28Now()) {
        if (winActive_) {
            if (!isCommMuted28Now()) {
                sendWindowAe(winDoorNode_, ICM_WIN_STOP);
            }
            winActive_          = false;
            winDir_             = ICM_WIN_STOP;
            winConfirmAtMs_     = 0U;
            winNextKeepAliveMs_ = 0U;
            winStopRepeatAtMs_  = 0U;
        }
    } else if (winActive_) {
        if (static_cast<int32_t>(nowMs - winExpiresMs_) >= 0) {
            // 350 ms deadman watchdog expired without S3 hold refresh -> unconditional stop
            stopActiveWindow(nowMs);
        } else {
            if (winConfirmAtMs_ != 0U && static_cast<int32_t>(nowMs - winConfirmAtMs_) >= 0) {
                winConfirmAtMs_ = 0U;
                sendWindowAe(winDoorNode_, winDir_);
            }
            if (winNextKeepAliveMs_ != 0U && static_cast<int32_t>(nowMs - winNextKeepAliveMs_) >= 0) {
                winNextKeepAliveMs_ = (nowMs + 450UL) | 1UL;
                sendWindowTesterPresent(winDoorNode_);
            }
        }
    } else if (winStopRepeatAtMs_ != 0U && static_cast<int32_t>(nowMs - winStopRepeatAtMs_) >= 0) {
        winStopRepeatAtMs_ = 0U;
        sendWindowAe(winStopDoorNode_, ICM_WIN_STOP);
    }

    // Halt all button & periodic TX immediately if ignition OFF, Flash-Safe, or $28 mute
    if (!busAwake_ || (powerMode_ < ICM_PWR_IGN_ON) || flashSafeMode_ || isCommMuted28Now()) {
        espUserHeld_        = false;
        espOffActiveOnBus_  = false;
        espMinHoldUntilMs_  = 0U;
        espHardCapUntilMs_  = 0U;
        espReinforceTxAtMs_ = 0U;
        clearUserHeld_      = false;
        clearActiveOnBus_   = false;
        clearMinHoldUntilMs_= 0U;
        clearHardCapUntilMs_= 0U;
        customActiveOnBus_  = false;
        customHoldUntilMs_  = 0U;
        prevBusAwake_       = false;
        return;
    }

    // 1. Momentary ESP / Traction 0x310 b1[0] pulse (works in PASSIVE when ESP / Traction Button is ON,
    //    using mirrored live 0x310 frame + ~150/300 ms reinforcement + b1[0]=0 release; NEVER starts periodic 0x310!)
    if (espOffActiveOnBus_) {
        if (!isEspBtnTxAllowed()) {
            espUserHeld_        = false;
            espOffActiveOnBus_  = false;
            espMinHoldUntilMs_  = 0U;
            espHardCapUntilMs_  = 0U;
            espReinforceTxAtMs_ = 0U;
        } else {
            const bool minElapsed = (espMinHoldUntilMs_ == 0U) || (static_cast<int32_t>(nowMs - espMinHoldUntilMs_) >= 0);
            const bool capElapsed = (espHardCapUntilMs_ != 0U) && (static_cast<int32_t>(nowMs - espHardCapUntilMs_) >= 0);
            if ((!espUserHeld_ && (minElapsed || espToggledBy210_)) || capElapsed) {
                espUserHeld_        = false;
                espOffActiveOnBus_  = false;
                espMinHoldUntilMs_  = 0U;
                espHardCapUntilMs_  = 0U;
                espReinforceTxAtMs_ = 0U;
                txEsp310PulseNow(nowMs);
                forceTelemEmit_ = true;
            } else if (espReinforceTxAtMs_ != 0U && static_cast<int32_t>(nowMs - espReinforceTxAtMs_) >= 0) {
                espReinforceTxAtMs_ = (nowMs + 150UL) | 1UL;
                txEsp310PulseNow(nowMs);
            }
        }
    }

    // In PASSIVE mode, NEVER transmit periodic 3000 ms 0x310 or any ICM2 head-unit frames!
    if (!is310TxAllowed()) {
        clearUserHeld_       = false;
        clearActiveOnBus_    = false;
        clearMinHoldUntilMs_ = 0U;
        clearHardCapUntilMs_ = 0U;
        customActiveOnBus_   = false;
        customHoldUntilMs_   = 0U;
        prevBusAwake_        = false;
        return;
    }

    if (clearActiveOnBus_) {
        const bool minElapsed = (clearMinHoldUntilMs_ == 0U) || (static_cast<int32_t>(nowMs - clearMinHoldUntilMs_) >= 0);
        const bool capElapsed = (clearHardCapUntilMs_ != 0U) && (static_cast<int32_t>(nowMs - clearHardCapUntilMs_) >= 0);
        if ((!clearUserHeld_ && minElapsed) || capElapsed) {
            clearUserHeld_       = false;
            clearActiveOnBus_    = false;
            clearMinHoldUntilMs_ = 0U;
            clearHardCapUntilMs_ = 0U;
            tx310Now(nowMs);
            forceTelemEmit_ = true;
        }
    }

    if (customActiveOnBus_ && customHoldUntilMs_ != 0U && static_cast<int32_t>(nowMs - customHoldUntilMs_) >= 0) {
        customActiveOnBus_ = false;
        customHoldUntilMs_ = 0U;
        tx310Now(nowMs);
        forceTelemEmit_ = true;
    }

    const bool justWoke = !prevBusAwake_;
    prevBusAwake_ = true;
    if (justWoke) {
        dirty310_ = true;
        dirty460_ = true;
        dirty740_ = true;
    }

    // Full ICM2 clone frames: DEBUG OFF / ON - FAKE only. "ON - ESP Button" sends 0x310 and nothing else
    // (no 0x627 VNMF that keeps modules awake, no 0x460 illumination, no 0x740, no 0x135, no 0x670).
    if (isFullIcm2CloneTxAllowed()) {
        // 0x670 BCM Master Clock Sync
        if (rtc_) {
            uint8_t f670[8] = {};
            if (rtc_->pollPending0x670(f670, nowMs, busAwake_, isCommMuted28Now())) {
                ibus_->transmit(0x670U, f670, 8U, true);
            }
        }

        // 0x627 GMLAN VNMF Node 0x07 is now driven 1:1 by S3 Icm2Emulator::tick()
        last627TxMs_ = nowMs;

        // 0x740 Dual-Bus Status (3000 ms + event)
        if (dirty740_ || (nowMs - last740TxMs_) >= 3000UL) {
            tx740Now(nowMs);
        }

        // 0x135 Fast Variant Switch (100 ms when 0x210 b4[6:3] == 3)
        if (variant210_ == 3U && (nowMs - last135TxMs_) >= 100UL) {
            uint8_t f135[1] = { 0x00U };
            ibus_->transmit(0x135U, f135, 1U, true);
            last135TxMs_ = nowMs;
        }
    }

    // 0x460 Illumination, Dimmer & Night Panel: OFF / FAKE / "ON - ESP Button" (1000 ms + immediate change)
    if (dirty460_ || (nowMs - last460TxMs_) >= 1000UL) {
        tx460Now(nowMs);
    }
    if (!isFullIcm2CloneTxAllowed()) {
        dirty740_ = false;   // ESP Button: 0x740 only as an immediate SELECT event (handleDashButtonCmd)
    }

    // 0x310 Virtual Dash Buttons: every 3000 ms while awake + edge TX with 100 ms minimum spacing
    if ((dirty310_ && (last310TxMs_ == 0U || (nowMs - last310TxMs_) >= k310MinSpacingMs)) ||
        (nowMs - last310TxMs_) >= k310PeriodMs) {
        tx310Now(nowMs);
    }
}

void Icm2Emulator::emitPowerState(uint32_t nowMs) {
    if (!router_) return;

    uint8_t pFlags = 0U;
    if (powerMode_ != ICM_PWR_SLEEP_OFF) pFlags |= ICM_PWR_FLG_KEY_IN;
    if (powerMode_ >= ICM_PWR_IGN_ON)    pFlags |= ICM_PWR_FLG_IGN_ON;
    if (powerMode_ == ICM_PWR_RUN_CRANK || pbusTelem_.rpm > 0U || ibusRpm_ > 0U) {
        pFlags |= ICM_PWR_FLG_ENGINE_RUN;
    }
    if (powerMode_ == ICM_PWR_SLEEP_OFF && !sidSleeping_ && pbusTelem_.rpm == 0U && ibusRpm_ == 0U &&
        keyOutStartMs_ != 0U) {
        pFlags |= ICM_PWR_FLG_TURTLE_ACTIVE;
    }
    if (sidSleeping_)          pFlags |= ICM_PWR_FLG_SID_SLEEPING;
    if (isCommMuted28Now()) pFlags |= ICM_PWR_FLG_COMM_MUTED_28;

    const bool changed = (powerMode_ != lastPowerModeEmitted_) || (pFlags != lastPowerFlagsEmitted_);
    if (!changed && (nowMs - lastPowerEmitMs_) < 1000UL) return;

    lastPowerModeEmitted_  = powerMode_;
    lastPowerFlagsEmitted_ = pFlags;
    lastPowerEmitMs_       = nowMs;

    IcmPowerStatePayload p{};
    p.power_mode = powerMode_;
    memcpy(p.key_060, key060_, 3U);
    p.ism_090 = ism090_;
    p.ign_140 = ign140_;
    if (powerMode_ == ICM_PWR_SLEEP_OFF) {
        if (sidSleeping_) {
            p.key_out_rem_sec = 0U;
        } else if (keyOutStartMs_ > 0U) {
            const uint32_t elapsedSec = (nowMs - keyOutStartMs_) / 1000UL;
            p.key_out_rem_sec = (elapsedSec >= 3UL) ? 0U : static_cast<uint8_t>(3UL - elapsedSec);
        } else if (noKeyWakeUntilMs_ != 0U && static_cast<int32_t>(nowMs - noKeyWakeUntilMs_) < 0) {
            const uint32_t remS = (noKeyWakeUntilMs_ - nowMs + 999UL) / 1000UL;
            p.key_out_rem_sec   = static_cast<uint8_t>(min<uint32_t>(18UL, remS + 3UL));
        } else {
            p.key_out_rem_sec = 3U;
        }
    } else {
        p.key_out_rem_sec = 3U;
    }
    p.flags = pFlags;
    router_->send(ICM_NODE_BROADCAST, ICM_MSG_POWER_STATE, ICM_FLAG_HIGH_PRIO, &p, sizeof(p));
}

uint16_t Icm2Emulator::computeTelltaleBits(bool ibusOk, bool pbusOk, int16_t coolantC, uint16_t rpm) const {
    uint16_t tt = 0U;
    const bool engRun = engineRun108_ || (rpm > 350U);

    if ((ibusOk && ibusMil_) || (pbusOk && pbusTelem_.mil_on != 0U)) {
        tt |= ICM_TT_CEL;
    }
    if ((ibusOk && gearboxWarn230_) || (pbusOk && pbusTelem_.trans_warn != 0U)) {
        tt |= ICM_TT_TRANS;
    }
    if (ibusOk && srsFault070_) {
        tt |= ICM_TT_SRS;
    }
    if (ibusOk && engRun && oilWarn170_) {
        tt |= ICM_TT_OIL;
    }
    if (ibusOk && absFault091_) {
        tt |= ICM_TT_ABS;
    }
    if (ibusOk && have210_) {
        if (espInd210_ == 1U)      tt |= ICM_TT_ESP_OFF;
        else if (espInd210_ == 2U) tt |= ICM_TT_ESP_FAULT;
    }
    if (ibusOk && engRun &&
        (chargeWarn140_ || (batteryMv_ > 0U && (batteryMv_ < 11800U || batteryMv_ > 15200U)))) {
        tt |= ICM_TT_BATT_CHG;
    }
    if (ibusOk && (powerMode_ >= ICM_PWR_IGN_ON) && parkBrake300_) {
        tt |= ICM_TT_PARK_BRAKE;
    }
    if (ibusOk && lowBrakeFluid440_) {
        tt |= ICM_TT_BRAKE_FLUID;
    }
    if (ibusOk && lowCoolant440_) {
        tt |= ICM_TT_COOLANT_LOW;
    }
    if ((ibusOk && hotWarn170_) || (coolantC >= 115)) {
        tt |= ICM_TT_COOLANT_HOT;
    }
    return tt;
}

void Icm2Emulator::emitTelemFull(uint32_t nowMs) {
    if (!router_) return;
    const uint32_t lastS3RxMs = router_->lastPortARxMs();
    const bool s3Online = (lastS3RxMs > 0U) && (icm_elapsed_ms(nowMs, lastS3RxMs) <= 3500UL);

    const bool blink211Act  = static_cast<int32_t>(nowMs - blink211UntilMs_) < 0;
    const bool leftLampOn   = (blink211Act && leftBlink211_)  || ((comfortDir_ == 1U) && comfortPhaseOn_);
    const bool rightLampOn  = (blink211Act && rightBlink211_) || ((comfortDir_ == 2U) && comfortPhaseOn_);
    const bool blinkChanged = (leftLampOn != prevLeftLampOn_) || (rightLampOn != prevRightLampOn_);
    if (blinkChanged) {
        forceTelemEmit_ = true;
    }

    const bool pbusFresh   = (lastPbusTelemMs_ > 0U) && (icm_elapsed_ms(nowMs, lastPbusTelemMs_) <= 2500UL);
    const bool c1HbFresh   = (lastC1HbMs_ > 0U) && (icm_elapsed_ms(nowMs, lastC1HbMs_) <= 3500UL);
    const bool c1PortFresh = (router_ && router_->lastPortBRxMs() > 0U && icm_elapsed_ms(nowMs, router_->lastPortBRxMs()) <= 3500UL);
    const bool c1Ok        = pbusFresh || c1HbFresh || c1PortFresh;
    const bool ibusOk      = ibus_ && ibus_->isHealthy(nowMs);
    const bool pbusOk      = (pbusFresh && (pbusTelem_.pbus_ok != 0U)) || (c1HbFresh && c1HbPbusOk_);
    if (ibusOk != prevEmitIbusOk_ || pbusOk != prevEmitPbusOk_) {
        prevEmitIbusOk_ = ibusOk;
        prevEmitPbusOk_ = pbusOk;
        forceTelemEmit_ = true;
    }
    if (!ibusOk) {
        have210_          = false;
        espInd210_        = 0U;
        doorsLocked320_   = false;
        serviceDue440_    = false;
        srsFault070_      = false;
        absFault091_      = false;
        engineRun108_     = false;
        ibusMil_          = false;
        parkBrake300_     = false;
        doorMask_         = 0U;
        chargeWarn140_    = false;
        oilWarn170_       = false;
        hotWarn170_       = false;
        gearboxWarn230_   = false;
        lowCoolant440_    = false;
        lowBrakeFluid440_ = false;
    }
    const bool pbusDataFresh   = pbusFresh && (pbusTelem_.pbus_ok != 0U);
    const uint16_t ibusRpmLive = ibusOk ? ibusRpm_ : 0U;
    const uint16_t curRpm      = (pbusDataFresh && pbusTelem_.rpm > 0U) ? pbusTelem_.rpm : ibusRpmLive;
    const int16_t curCoolantC  = (coolantC_ > -60) ? coolantC_ : (pbusDataFresh ? pbusTelem_.coolant_c : -99);
    const uint16_t telltales   = computeTelltaleBits(ibusOk, pbusDataFresh, curCoolantC, curRpm);
    if (telltales != lastTelltales_) {
        lastTelltales_  = telltales;
        forceTelemEmit_ = true;
    }

    const uint32_t baseInterval = flashSafeMode_ ? 250UL : (s3Online ? 50UL : 500UL);
    const uint32_t minInterval  = (!flashSafeMode_ && s3Online && blinkChanged)
                                      ? 0UL
                                      : ((!flashSafeMode_ && s3Online && forceTelemEmit_) ? 10UL : baseInterval);
    if ((nowMs - lastTelemEmitMs_) < minInterval) return; // 20 Hz when S3 online, instant on blinker edge
    lastTelemEmitMs_  = nowMs;
    forceTelemEmit_   = false;
    prevLeftLampOn_   = leftLampOn;
    prevRightLampOn_  = rightLampOn;

    IcmTelemFullPayload t{};
    t.c6_1_link_ok = c1Ok ? 1U : 0U;
    t.pbus_ok      = pbusOk ? 1U : 0U;
    t.ibus_ok      = ibusOk ? 1U : 0U;
    uint8_t dfb = 0U;
    if (ibusOk && have210_ && espInd210_ == 1U) dfb |= ICM_DFB_ESP_210_OFF;
    if (ibusOk && have210_ && espInd210_ == 2U) dfb |= ICM_DFB_ESP_210_FAULT;
    if (serviceResetReq_)                       dfb |= ICM_DFB_SVC_REQ_ACTIVE;
    if (ibusOk && serviceDue440_)               dfb |= ICM_DFB_SVC_DUE_440;
    if ((unitCfg_ & 0x30U) == 0x20U)            dfb |= ICM_DFB_UNIT_IMPERIAL;
    if ((doorLockMask_ & 0xF0U) == 0x10U)       dfb |= ICM_DFB_LOCK_DRV_FIRST;
    if (moreAuxOn_)                             dfb |= ICM_DFB_MORE_AUX_ON;
    if (ibusOk && doorsLocked320_)              dfb |= ICM_DFB_DOORS_LOCKED;
    t.dash_fb_flags = dfb;
    t.rpm           = curRpm;
    // Speed source: P-Bus 0x280 wheel speed whenever the P-Bus summary is fresh (INCLUDING 0 km/h);
    // the I-Bus 0x108 fallback is only used when P-Bus is unavailable (no more 0 -> I-Bus flapping).
    const bool ibusSpdFresh = ibusOk && ibusSpdValid_ && (last108Ms_ != 0U) && (icm_elapsed_ms(nowMs, last108Ms_) <= 1500UL);
    t.speed_kph10   = pbusDataFresh ? pbusTelem_.speed_kph10 : (ibusSpdFresh ? ibusSpeedKph10_ : 0U);
    t.coolant_c     = curCoolantC;
    t.ambient_c     = ibusOk ? ambientC_ : -99;
    t.atf_c         = pbusDataFresh ? pbusTelem_.atf_c : -99;
    if (ibusOk && remFuelPct_ >= 0) {
        t.rem_fuel_pct = remFuelPct_;
    } else if (pbusDataFresh && pbusTelem_.fuel_raw_300 > 0U && pbusTelem_.fuel_raw_300 <= 100U) {
        t.rem_fuel_pct = static_cast<int8_t>(pbusTelem_.fuel_raw_300);
    } else {
        t.rem_fuel_pct = -1;
    }
    t.used_fuel_ml  = usedFuelMl_;

    if (pbusDataFresh && pbusTelem_.boost_pct > 0U) {
        t.boost_pct = pbusTelem_.boost_pct;
    } else if (ibusOk && turboRaw180_ > 0U) {
        if (t.rpm >= 600U && t.rpm <= 950U && (turboIdleBase_ == 0U || turboRaw180_ < turboIdleBase_)) {
            turboIdleBase_ = turboRaw180_;
        }
        int32_t delta = static_cast<int32_t>(turboRaw180_) - static_cast<int32_t>(turboIdleBase_);
        if (delta < 0) delta = 0;
        if (static_cast<uint16_t>(delta) > turboPeakRaw_) turboPeakRaw_ = static_cast<uint16_t>(delta);
        t.boost_pct = (turboPeakRaw_ > 0U) ? static_cast<uint8_t>(constrain((delta * 100L) / turboPeakRaw_, 0L, 100L)) : 0U;
    }

    t.door_mask  = ibusOk ? doorMask_ : 0U;
    t.gear_prndm = pbusDataFresh ? pbusTelem_.gear_prndm : ibusGear230_;
    t.inst_brt   = instBrt_;

    if (rtc_) {
        const RtcDateTime& dt = rtc_->current();
        t.rtc_year  = dt.year;
        t.rtc_month = dt.month;
        t.rtc_day   = dt.day;
        t.rtc_hour  = (rtc_->status() >= 1U) ? static_cast<int8_t>(dt.hour) : -1;
        t.rtc_min   = (rtc_->status() >= 1U) ? static_cast<int8_t>(dt.minute) : -1;
        t.rtc_sec   = (rtc_->status() >= 1U) ? static_cast<int8_t>(dt.second) : -1;
        t.rtc_stat  = rtc_->status();
    } else {
        t.rtc_hour = -1;
        t.rtc_min  = -1;
        t.rtc_sec  = -1;
    }

    t.ign_060_word = static_cast<uint16_t>((static_cast<uint16_t>(key060_[0]) << 8) | key060_[1]);
    t.ign_140_byte = ign140_;
    t.battery_mv   = batteryMv_;
    if (powerMode_ == ICM_PWR_SLEEP_OFF) {
        if (sidSleeping_) {
            t.key_out_rem_sec = 0U;
        } else if (keyOutStartMs_ > 0U) {
            const uint32_t el = (nowMs - keyOutStartMs_) / 1000UL;
            t.key_out_rem_sec = (el >= 3UL) ? 0U : static_cast<uint8_t>(3UL - el);
        } else if (noKeyWakeUntilMs_ != 0U && static_cast<int32_t>(nowMs - noKeyWakeUntilMs_) < 0) {
            const uint32_t remS = (noKeyWakeUntilMs_ - nowMs + 999UL) / 1000UL;
            t.key_out_rem_sec   = static_cast<uint8_t>(min<uint32_t>(18UL, remS + 3UL));
        } else {
            t.key_out_rem_sec = 3U;
        }
    } else {
        t.key_out_rem_sec = 3U;
    }
    t.dtc_count = static_cast<uint8_t>(min<uint16_t>(255U,
                        (c1Ok ? pbusTelem_.pbus_dtc_count : 0U) + scanner_.lastDtcCount()));

    uint16_t sb = 0U;
    if (lowFuel_)                                     sb |= ICM_TEL_LOW_FUEL;
    if (haveCim091_ ? driverBrake091_ : brake380_)    sb |= ICM_TEL_BRAKE;
    if (leftLampOn)                                   sb |= ICM_TEL_LEFT_BLINK;
    if (rightLampOn)                                  sb |= ICM_TEL_RIGHT_BLINK;
    if (comfortDir_ != 0U)                            sb |= ICM_TEL_COMFORT_BLINK;
    if (nightPanelOn_)                                sb |= ICM_TEL_NIGHT_PANEL;
    if (chmslStrobeActive_)                           sb |= ICM_TEL_CHMSL_ACT;
    if (chmslStrobeActive_ ? ((chmslLastStep_ & 1U) == 0U) : ((sb & ICM_TEL_BRAKE) != 0U)) {
        sb |= ICM_TEL_CHMSL_ON;
    }
    if (ibusMil_ || (pbusDataFresh && pbusTelem_.mil_on)) sb |= ICM_TEL_MIL_ON;
    if (headlights370On_)                             sb |= ICM_TEL_HEADLIGHTS_ON;
    if (powerMode_ == ICM_PWR_SLEEP_OFF && !sidSleeping_ && t.rpm == 0U && keyOutStartMs_ != 0U) {
        sb |= ICM_TEL_TURTLE_ACTIVE;
    }
    if (sidSleeping_)                                 sb |= ICM_TEL_SID_SLEEPING;
    if (powerMode_ >= ICM_PWR_IGN_ON)                 sb |= ICM_TEL_IGN_ON;
    if (isMarried())                                  sb |= ICM_TEL_MARRIED_045;
    if ((ibusOk && have210_) ? (espInd210_ == 1U) : espOffActiveOnBus_) sb |= ICM_TEL_ESP_OFF_ACTIVE;
    if (serviceResetAck_)                             sb |= ICM_TEL_SERVICE_ACK;
    t.status_bits = sb;

    t.total_drops = (ibus_ ? ibus_->dropCount() : 0UL) +
                    (pbusFresh ? pbusTelem_.pbus_drops : 0UL) +
                    router_->uartDrops() + router_->seqDrops();
    t.boost_psi_x10 = pbusDataFresh ? pbusTelem_.boost_psi_x10 : 0;
    t.crank_status  = pbusFresh ? pbusTelem_.crank_status : 0U;

    const bool revFrom370 = ibusOk && haveUec370_ && ((rawUec370_[0] & 0x08U) != 0U);
    const bool revFrom230 = (t.gear_prndm == 2U) || (ibusOk && ibusGear230_ == 2U);
    const bool iatValid   = pbusDataFresh && ((pbusTelem_.ext_flags & ICM_EXT_IAT_VALID) != 0U);
    const bool scanBusy   = scanner_.isBusy() || (pbusFresh && ((pbusTelem_.ext_flags & ICM_EXT_SCAN_BUSY) != 0U));
    t.iat_c     = iatValid ? pbusTelem_.iat_c : -99;
    t.ext_flags = ((revFrom370 || revFrom230) ? ICM_EXT_REVERSE_ACTIVE : 0U) |
                  (iatValid ? ICM_EXT_IAT_VALID : 0U) |
                  (scanBusy ? ICM_EXT_SCAN_BUSY : 0U);
    t.telltale_bits = telltales;

    router_->send(ICM_NODE_S3_MASTER, ICM_MSG_TELEM_FULL, ICM_FLAG_HIGH_PRIO, &t, sizeof(t));
}

void Icm2Emulator::emitLogFlush(uint8_t reason) {
    if (!router_) return;
    IcmLogFlushPayload f{ reason, 0U };
    router_->send(ICM_NODE_S3_MASTER, ICM_MSG_LOG_FLUSH, ICM_FLAG_HIGH_PRIO, &f, sizeof(f));
}

void Icm2Emulator::updateUnifiedBlinkPhase(uint8_t dir211, bool phaseOn, uint16_t halfMs, uint32_t nowMs) {
    const bool prevSession = blinkSessionActive_;
    const bool prevPhase   = blinkPhaseOn_;

    if (dir211 == 0xFCU || dir211 == 0xA8U || dir211 == 0x54U) {
        blinkSessionActive_ = true;
        blinkPhaseOn_       = phaseOn;
        blinkDir_           = (dir211 == 0xFCU) ? 3U : ((dir211 == 0xA8U) ? 1U : 2U);
        const uint32_t span = static_cast<uint32_t>(halfMs > 0U ? halfMs : 330U) * 2UL + 220UL;
        blinkSessionExpMs_  = nowMs + span;
    } else {
        blinkPhaseOn_ = false;
        if (blinkSessionActive_) {
            const uint32_t span = static_cast<uint32_t>(halfMs > 0U ? halfMs : 330U) + 180UL;
            blinkSessionExpMs_  = nowMs + span;
            // End immediately if comfort finished and stalk/hazard are idle? Keep short grace for next BCM pulse
        }
    }

    if (blinkSessionActive_ != prevSession || blinkPhaseOn_ != prevPhase) {
        syncExtra300(nowMs, false);
        syncExtra370(nowMs, false);
        syncUnified091(nowMs, false);
    }
}

void Icm2Emulator::noteDiagRequest(uint16_t canId, const uint8_t* data, uint8_t dlc, uint32_t nowMs) {
    if (!data || dlc < 2U) return;
    uint8_t sid = 0U;
    if (canId == 0x101U) {
        // Functional broadcast: GMLAN extended-target (0xFE <len> <sid>) or plain single-frame PCI
        if (data[0] == 0xFEU && dlc >= 3U && (data[1] & 0xF0U) == 0x00U && (data[1] & 0x0FU) >= 1U) {
            sid = data[2];
        } else if ((data[0] & 0xF0U) == 0x00U && (data[0] & 0x0FU) >= 1U) {
            sid = data[1];
        }
    } else if (canId == 0x247U) {
        if ((data[0] & 0xF0U) == 0x00U && (data[0] & 0x0FU) >= 1U) sid = data[1];   // single frame only
    }
    if (sid == 0U) return;
    if (diagMute28_) diagMute28LastMs_ = nowMs;   // any tester traffic ($3E etc.) keeps the session alive
    if (sid == 0x28U) {
        if (!diagMute28_) {
            // Pause MORE BLINKS immediately: restore the exact live OEM payloads once (while TX is
            // still permitted), then mute every lighting frame for the rest of the session.
            releaseAllLightingOverrides(nowMs);
            diagMute28_     = true;
            forceTelemEmit_ = true;
        }
        diagMute28LastMs_ = nowMs;
    } else if (sid == 0x20U || sid == 0x29U) {
        if (diagMute28_) {
            diagMute28_     = false;   // ReturnToNormalMode -> MORE BLINKS resume
            forceTelemEmit_ = true;
        }
    }
}

bool Icm2Emulator::lightingBaseTxAllowed() const {
    // Hard safety gate for every lighting/turn frame: never while the bus is asleep, never with
    // ignition/key OFF, never during Flash-Safe, QuickDtc scan, or a GMLAN $28 comm mute (diag session).
    return ibus_ && busAwake_ && !flashSafeMode_ && !isCommMuted28Now() && !scanner_.isBusy() &&
           isSpecialLightingAllowed() && (powerMode_ >= ICM_PWR_IGN_ON);
}

uint16_t Icm2Emulator::currentSpeedKph10(uint32_t nowMs, bool& valid) const {
    const bool pbusFresh = (lastPbusTelemMs_ > 0U) && (icm_elapsed_ms(nowMs, lastPbusTelemMs_) <= 2500UL) &&
                           (pbusTelem_.pbus_ok != 0U);
    if (pbusFresh) {
        valid = true;
        return pbusTelem_.speed_kph10;
    }
    valid = ibusSpdValid_ && (last108Ms_ != 0U) && (icm_elapsed_ms(nowMs, last108Ms_) <= 1500UL);
    return valid ? ibusSpeedKph10_ : 0U;
}

uint32_t Icm2Emulator::comfortTapMaxMs() const {
    switch (comfortBlinkCount_ & ICM_BLINK_TAP_WIN_MASK) {
        case ICM_BLINK_TAP_SHORT_250:   return 250UL;
        case ICM_BLINK_TAP_RELAXED_450: return 450UL;
        case ICM_BLINK_TAP_NORMAL_350:
        default:                        return 350UL;
    }
}

uint8_t Icm2Emulator::comfortTargetBlinks(uint32_t nowMs) const {
    uint8_t base = 3U;
    switch (comfortBlinkCount_ & ICM_BLINK_CNT_MASK) {
        case ICM_BLINK_CNT_4: base = 4U; break;
        case ICM_BLINK_CNT_5: base = 5U; break;
        case ICM_BLINK_CNT_3:
        default:              base = 3U; break;
    }
    if (comfortHighwayPlus2On()) {
        bool spdValid = false;
        const uint16_t spdKph10 = currentSpeedKph10(nowMs, spdValid);
        if (spdValid && spdKph10 >= 885U) { // > 55 MPH (88.5 km/h)
            base = static_cast<uint8_t>(base + 2U);
        }
    }
    return base;
}

uint32_t Icm2Emulator::comfortHardTimeoutMs() const {
    const uint8_t n = (comfortActiveTarget_ >= 3U) ? comfortActiveTarget_ : 3U;
    return kComfortHardTimeoutMs + ((n > 3U) ? static_cast<uint32_t>(n - 3U) * 1200UL : 0UL);
}

uint32_t Icm2Emulator::comfortMirrorMaxAgeMs() const {
    const uint8_t n = (comfortActiveTarget_ >= 3U) ? comfortActiveTarget_ : 3U;
    return k211MirrorMaxAgeMs + ((n > 3U) ? static_cast<uint32_t>(n - 3U) * 1200UL : 0UL);
}

void Icm2Emulator::stopComfort(uint32_t nowMs, bool sendOff) {
    if (comfortDir_ != 0U && comfortPhaseOn_ && sendOff) {
        sendComfort211(comfortDir_, false, nowMs);   // gated: silently skipped when TX is not allowed
    }
    const bool wasActive = (comfortDir_ != 0U);
    comfortDir_       = 0U;
    comfortPhaseOn_   = false;
    comfortPulsesRem_ = 0U;
    comfortStartMs_   = 0U;
    if (wasActive) {
        updateUnifiedBlinkPhase(0x00U, false, last211HalfMs_, nowMs);
        forceTelemEmit_ = true;
    }
}

void Icm2Emulator::sendComfort211(uint8_t dir, bool phaseOn, uint32_t nowMs) {
    // Read-modify-write: mirror the latest OEM 0x211 payload + DLC and touch ONLY the turn bits (b2 0xFC)
    if (!lightingBaseTxAllowed() || !have211_ || raw211Dlc_ < 4U ||
        !mirrorFresh(last211RxMs_, nowMs, comfortMirrorMaxAgeMs())) {
        return;
    }
    uint8_t f211[8];
    memcpy(f211, raw211_, sizeof(f211));
    const uint8_t turnBits = phaseOn ? ((dir == 1U) ? 0xA8U : 0x54U) : 0x00U;
    f211[2] = static_cast<uint8_t>((raw211_[2] & 0x03U) | turnBits);
    if (phaseOn) {
        f211[3] = last211B3_;   // BCM-observed blink half-period byte
    }
    ibus_->transmit(0x211U, f211, raw211Dlc_, true);

    if (phaseOn) {
        leftBlink211_    = (dir == 1U);
        rightBlink211_   = (dir == 2U);
        blink211UntilMs_ = nowMs + last211HalfMs_;
        if (chime_) {
            chime_->trigger(ICM_CHIME_BLINK_CLICK, last211HalfMs_, f211[2], f211[3]);
        }
    } else {
        leftBlink211_    = false;
        rightBlink211_   = false;
        blink211UntilMs_ = nowMs;
    }
    forceTelemEmit_ = true;
}

void Icm2Emulator::handleBlink211(const uint8_t* data, uint8_t dlc, uint32_t nowMs) {
    (void)dlc;
    const uint8_t  b2     = data[2] & 0xFCU;   // turn bits only (low bits are not part of the turn state)
    const uint8_t  b3     = data[3];
    const uint16_t rawDur = static_cast<uint16_t>((b3 >> 1) * 10U);
    const uint16_t halfMs = (rawDur >= 200U && rawDur <= 600U) ? rawDur : 330U;

    if (b3 >= 0x28U && b3 <= 0x78U) {
        last211B3_     = b3;
        last211HalfMs_ = halfMs;
    }

    if (b2 == 0xFCU) {
        // Hazards activated -> cancel comfort blinkers cleanly and immediately (no further 0x211 TX)
        hazard211Active_ = true;
        if (comfortDir_ != 0U) {
            comfortDir_       = 0U;
            comfortPhaseOn_   = false;
            comfortPulsesRem_ = 0U;
            comfortStartMs_   = 0U;
        }
        leftBlink211_    = true;
        rightBlink211_   = true;
        blink211UntilMs_ = nowMs + halfMs;
        last211OnEdgeMs_ = nowMs;
        forceTelemEmit_  = true;
        if (chime_) {
            chime_->trigger(ICM_CHIME_BLINK_CLICK, halfMs, b2, b3);
        }
        updateUnifiedBlinkPhase(b2, true, halfMs, nowMs);
        return;
    }

    hazard211Active_ = false;

    if (b2 == 0xA8U || b2 == 0x54U) {
        const uint8_t rxDir = (b2 == 0xA8U) ? 1U : 2U;
        if (stalkPressDir_ == rxDir && stalkBcmBlinks_ < 250U) {
            stalkBcmBlinks_++;
        }
        if (comfortDir_ != 0U && comfortDir_ != rxDir) {
            comfortDir_       = 0U;
            comfortPhaseOn_   = false;
            comfortPulsesRem_ = 0U;
        }
        leftBlink211_    = (rxDir == 1U);
        rightBlink211_   = (rxDir == 2U);
        blink211UntilMs_ = nowMs + halfMs;
        last211OnEdgeMs_ = nowMs;
        forceTelemEmit_  = true;
        if (chime_) {
            chime_->trigger(ICM_CHIME_BLINK_CLICK, halfMs, b2, b3);
        }
        updateUnifiedBlinkPhase(b2, true, halfMs, nowMs);
    } else {
        leftBlink211_     = false;
        rightBlink211_    = false;
        blink211UntilMs_  = nowMs;
        last211OffEdgeMs_ = nowMs;
        forceTelemEmit_   = true;
        updateUnifiedBlinkPhase(0x00U, false, halfMs, nowMs);
    }
    forceTelemEmit_ = true;
}

void Icm2Emulator::handleStalk290(const uint8_t* data, uint8_t dlc, uint32_t nowMs) {
    (void)dlc;
    // 0x290 (I-Bus, DLC 5) b4 = turn stalk. Supports both 0x40/0x80 and 0x04/0x08 nibble variants;
    // a frame with BOTH directions set is treated as neutral (never a valid stalk position).
    const bool anyLeft  = (data[4] & 0x44U) != 0U;
    const bool anyRight = (data[4] & 0x88U) != 0U;
    const bool newLeft  = anyLeft && !anyRight;
    const bool newRight = anyRight && !anyLeft;
    leftStalk_  = newLeft;
    rightStalk_ = newRight;

    const uint8_t newDir  = (newLeft && !newRight) ? 1U : ((newRight && !newLeft) ? 2U : 0U);
    const uint8_t prevDir = stalkPressDir_;

    if (newDir != 0U && prevDir == 0U) {
        stalkPressDir_     = newDir;
        stalkPressStartMs_ = nowMs;
        stalkBcmBlinks_    = 0U;
        suppressTapArm_    = false;

        if (comfortDir_ != 0U) {
            if (newDir != comfortDir_) {
                // Opposite turn stalk: when Opposite-Tap Cancel is ON, cancel immediately without firing opposite turn;
                // when OFF, stop old comfort direction and allow this tap to arm opposite comfort normally.
                stopComfort(nowMs, true);
                suppressTapArm_ = comfortOppositeCancelOn();
            } else {
                // Same stalk re-engaged -> yield cleanly back to the BCM (no further 0x211 TX)
                stopComfort(nowMs, false);
            }
        }
    } else if (newDir != 0U && prevDir != 0U && newDir != prevDir) {
        // Direct switch between L and R without center dwell: cancel, and suppress tap when Opposite-Tap Cancel is ON
        if (comfortDir_ != 0U && newDir != comfortDir_) {
            stopComfort(nowMs, true);
        }
        stalkPressDir_     = newDir;
        stalkPressStartMs_ = nowMs;
        stalkBcmBlinks_    = 0U;
        suppressTapArm_    = comfortOppositeCancelOn();
    } else if (newDir == 0U && prevDir != 0U) {
        const uint32_t heldMs   = nowMs - stalkPressStartMs_;
        const uint8_t  tgtCount = comfortTargetBlinks(nowMs);
        // Comfort Turn: ONLY a momentary tap (< comfortTapMaxMs() press-and-release, never a latched stalk hold),
        // feature toggle ON, bus awake, ignition ON, no hazards, and a live OEM 0x211
        // mirror so every injected frame is a read-modify-write copy of the BCM's own payload.
        if ((specialFlags_ & ICM_SPEC_COMFORT_BLINKERS) != 0U &&
            lightingBaseTxAllowed() &&
            !suppressTapArm_ && !hazard211Active_ &&
            heldMs < comfortTapMaxMs() &&
            stalkBcmBlinks_ < tgtCount &&
            have211_ && mirrorFresh(last211RxMs_, nowMs, k211MirrorMaxAgeMs)) {
            comfortDir_          = prevDir;
            comfortActiveTarget_ = tgtCount;
            comfortStartMs_      = nowMs | 1UL;
            comfortPulsesRem_    = static_cast<uint8_t>(tgtCount - stalkBcmBlinks_);

            if (blinkSessionActive_ && blinkPhaseOn_ && blinkDir_ == prevDir) {
                comfortPhaseOn_    = true;
                const uint32_t tgt = last211OnEdgeMs_ + last211HalfMs_;
                nextComfortEdgeMs_ = (static_cast<int32_t>(tgt - nowMs) > 20) ? tgt : (nowMs + 20UL);
            } else if (!blinkPhaseOn_ && last211OffEdgeMs_ != 0U &&
                       (nowMs - last211OffEdgeMs_) < (last211HalfMs_ + 150UL) &&
                       blinkDir_ == prevDir) {
                comfortPhaseOn_    = false;
                const uint32_t tgt = last211OffEdgeMs_ + last211HalfMs_;
                nextComfortEdgeMs_ = (static_cast<int32_t>(tgt - nowMs) > 20) ? tgt : (nowMs + 20UL);
            } else {
                comfortPulsesRem_--;
                comfortPhaseOn_    = true;
                nextComfortEdgeMs_ = nowMs + last211HalfMs_;
                sendComfort211(comfortDir_, true, nowMs);
                updateUnifiedBlinkPhase((comfortDir_ == 1U) ? 0xA8U : 0x54U, true, last211HalfMs_, nowMs);
            }
            forceTelemEmit_ = true;
        }
        stalkPressDir_  = 0U;
        stalkBcmBlinks_ = 0U;
        suppressTapArm_ = false;
    }
}

void Icm2Emulator::syncExtra300(uint32_t nowMs, bool fromRx300) {
    // EXTRA TURN FOG (cornering fog assist) on BCM 0x300 b0: 0x08 = front fog, 0x10 = rear fog.
    if (!ibus_ || !haveBcm300_) return;

    const bool fresh      = mirrorFresh(last300RxMs_, nowMs, kOemMirrorMaxAgeMs);
    const bool turnActive = blinkSessionActive_ && (blinkDir_ == 1U || blinkDir_ == 2U) && !hazard211Active_;
    if (!turnActive) {
        fogTimeoutLatched_ = false;   // re-arm the safety timeout for the next turn
    }
    bool spdValid = false;
    const uint16_t spdKph10 = currentSpeedKph10(nowMs, spdValid);
    const bool frontSpeedOk = !extraFogLowSpeedOnly() || !spdValid || (spdKph10 <= kFogAssistMaxKph10);
    const bool masterEn     = lightingBaseTxAllowed() && fresh && turnActive && !fogTimeoutLatched_ &&
                              isAnyExtraLampEnabled();

    uint8_t wantMask = 0U;
    // Never override a manual fog switch that is already ON (only ever SET bits the OEM frame has clear)
    if (masterEn && frontSpeedOk && (specialFlags_ & ICM_SPEC_EXTRA_FRONT_FOG) != 0U && (rawBcm300_[0] & 0x08U) == 0U) {
        wantMask |= 0x08U;
    }
    if (masterEn && (specialFlags_ & ICM_SPEC_EXTRA_REAR_FOG) != 0U && (rawBcm300_[0] & 0x10U) == 0U) {
        wantMask |= 0x10U;
    }
    if (wantMask != 0U && ovr300Active_ && fogAssistStartMs_ != 0U && (nowMs - fogAssistStartMs_) >= kFogAssistMaxMs) {
        fogTimeoutLatched_ = true;    // hard failsafe timeout -> release until the turn signal stops
        wantMask = 0U;
    }

    if (wantMask != 0U) {
        // Steady assist while the turn signal is active; re-assert right after each live OEM frame.
        if (!ovr300Active_ || fromRx300 || wantMask != ovr300Mask_) {
            uint8_t tx[8];
            memcpy(tx, rawBcm300_, sizeof(tx));            // read-modify-write: full OEM payload + DLC
            tx[0] = static_cast<uint8_t>(tx[0] | wantMask);  // ONLY the fog bit(s) change
            ibus_->transmit(0x300U, tx, rawBcm300Dlc_, true);
            if (!ovr300Active_) {
                fogAssistStartMs_ = nowMs | 1UL;
            }
            ovr300Active_ = true;
            lastOvr300On_ = true;
            ovr300Mask_   = wantMask;
        }
    } else if (ovr300Active_) {
        if (fresh && lightingBaseTxAllowed()) {
            ibus_->transmit(0x300U, rawBcm300_, rawBcm300Dlc_, true);   // exact live OEM copy (release)
        }
        ovr300Active_     = false;
        lastOvr300On_     = false;
        ovr300Mask_       = 0U;
        fogAssistStartMs_ = 0U;
    }
}

void Icm2Emulator::syncExtra370(uint32_t nowMs, bool fromRx370) {
    if (!ibus_ || !haveUec370_) return;

    const bool fresh    = mirrorFresh(last370RxMs_, nowMs, kOemMirrorMaxAgeMs);
    const bool masterEn = lightingBaseTxAllowed() && fresh &&
                          isAnyExtraLampEnabled() && blinkSessionActive_;
    const bool wantRev  = masterEn && ((specialFlags_ & ICM_SPEC_EXTRA_REAR_REVERSE) != 0U) &&
                          ((rawUec370_[0] & 0x08U) == 0U);

    if (wantRev) {
        const bool wantOn = blinkPhaseOn_;
        if (wantOn) {
            if (!ovr370Active_ || !lastOvr370On_ || fromRx370) {
                uint8_t tx[8];
                memcpy(tx, rawUec370_, sizeof(tx));   // headlight bits (b1[7]) mirrored verbatim
                tx[0] |= 0x08U;
                ibus_->transmit(0x370U, tx, rawUec370Dlc_, true);
                ovr370Active_ = true;
                lastOvr370On_ = true;
            }
        } else if (ovr370Active_ && lastOvr370On_) {
            ibus_->transmit(0x370U, rawUec370_, rawUec370Dlc_, true);
            ovr370Active_ = false;
            lastOvr370On_ = false;
        }
    } else if (ovr370Active_) {
        if (fresh && lightingBaseTxAllowed()) {
            ibus_->transmit(0x370U, rawUec370_, rawUec370Dlc_, true);
        }
        ovr370Active_ = false;
        lastOvr370On_ = false;
    }
}

void Icm2Emulator::syncUnified091(uint32_t nowMs, bool fromRx091) {
    if (!ibus_ || !haveCim091_) return;

    const bool fresh = mirrorFresh(last091RxMs_, nowMs, kOemMirrorMaxAgeMs);
    if (!lightingBaseTxAllowed() || !fresh) {
        // No TX without a live mirror / allowed state: drop all CHMSL / EXTRA brake state silently
        chmslStrobeActive_ = false;
        chmslLastStep_     = 0xFFU;
        ovr091Active_      = false;
        lastOvr091On_      = false;
        return;
    }

    uint8_t tx[8];
    memcpy(tx, rawCim091_, sizeof(tx));   // read-modify-write: only b1[7] (brake lamp) is ever changed

    if (driverBrake091_) {
        // Real brake pedal pressed: CHMSL 3-blink only (never fight real pedal with EXTRA brake)
        if (chmslStrobeActive_) {
            const uint32_t step = (nowMs - chmslStartMs_) / CHMSL_3BLINK_PULSE_MS;
            if (step < 6UL) {
                const bool wantOn = ((step & 1UL) == 0UL);
                const bool needTx = (step != chmslLastStep_) || (fromRx091 && !wantOn);
                chmslLastStep_ = static_cast<uint8_t>(step);
                if (needTx) {
                    tx[1] = wantOn ? static_cast<uint8_t>(tx[1] | 0x80U)
                                   : static_cast<uint8_t>(tx[1] & static_cast<uint8_t>(~0x80U));
                    ibus_->transmit(0x091U, tx, rawCim091Dlc_, true);
                    ovr091Active_   = !wantOn;
                    lastOvr091On_   = wantOn;
                    forceTelemEmit_ = true;
                }
                return;
            }
            chmslStrobeActive_ = false;
            chmslLastStep_     = 0xFFU;
            tx[1] |= 0x80U;
            ibus_->transmit(0x091U, tx, rawCim091Dlc_, true);
            ovr091Active_   = false;
            lastOvr091On_   = true;
            forceTelemEmit_ = true;
            return;
        }
        if (ovr091Active_) {
            tx[1] |= 0x80U;
            ibus_->transmit(0x091U, tx, rawCim091Dlc_, true);
            ovr091Active_ = false;
            lastOvr091On_ = true;
        }
        return;
    }

    // Driver NOT pressing brake pedal
    chmslStrobeActive_ = false;
    chmslLastStep_     = 0xFFU;

    const bool masterEn       = isAnyExtraLampEnabled() && blinkSessionActive_;
    const bool wantExtraBrake = masterEn && ((specialFlags_ & ICM_SPEC_EXTRA_REAR_BRAKE) != 0U);

    if (wantExtraBrake) {
        const bool wantOn = blinkPhaseOn_;
        if (wantOn) {
            if (!ovr091Active_ || !lastOvr091On_ || fromRx091) {
                tx[1] |= 0x80U;
                ibus_->transmit(0x091U, tx, rawCim091Dlc_, true);
                ovr091Active_ = true;
                lastOvr091On_ = true;
            }
        } else if (ovr091Active_ && lastOvr091On_) {
            tx[1] &= static_cast<uint8_t>(~0x80U);
            ibus_->transmit(0x091U, tx, rawCim091Dlc_, true);
            ovr091Active_ = false;
            lastOvr091On_ = false;
        }
    } else if (ovr091Active_) {
        tx[1] &= static_cast<uint8_t>(~0x80U);
        ibus_->transmit(0x091U, tx, rawCim091Dlc_, true);
        ovr091Active_ = false;
        lastOvr091On_ = false;
    }
}

void Icm2Emulator::releaseAllLightingOverrides(uint32_t nowMs) {
    comfortDir_         = 0U;
    comfortPhaseOn_     = false;
    comfortPulsesRem_   = 0U;
    comfortStartMs_     = 0U;
    blinkSessionActive_ = false;
    blinkPhaseOn_       = false;
    blinkDir_           = 0U;
    chmslStrobeActive_  = false;
    chmslLastStep_      = 0xFFU;
    // Restore frames are exact copies of the latest LIVE OEM payload (never zeroed / hard-coded bytes),
    // and only when lighting TX is permitted at all; otherwise the OEM module's next frame restores state.
    if (lightingBaseTxAllowed()) {
        if (ovr300Active_ && haveBcm300_ && mirrorFresh(last300RxMs_, nowMs, kOemMirrorMaxAgeMs)) {
            ibus_->transmit(0x300U, rawBcm300_, rawBcm300Dlc_, true);
        }
        if (ovr370Active_ && haveUec370_ && mirrorFresh(last370RxMs_, nowMs, kOemMirrorMaxAgeMs)) {
            ibus_->transmit(0x370U, rawUec370_, rawUec370Dlc_, true);
        }
        if (ovr091Active_ && haveCim091_ && mirrorFresh(last091RxMs_, nowMs, kOemMirrorMaxAgeMs)) {
            uint8_t tx[8];
            memcpy(tx, rawCim091_, sizeof(tx));
            if (!driverBrake091_) tx[1] &= static_cast<uint8_t>(~0x80U);
            ibus_->transmit(0x091U, tx, rawCim091Dlc_, true);
        }
    }
    ovr300Active_ = lastOvr300On_ = false;
    ovr370Active_ = lastOvr370On_ = false;
    ovr091Active_ = lastOvr091On_ = false;
    ovr300Mask_        = 0U;
    fogAssistStartMs_  = 0U;
    fogTimeoutLatched_ = false;
}

void Icm2Emulator::serviceComfortAndLighting(uint32_t nowMs) {
    // 1. Stop-and-go CHMSL re-arm cooldown (~6s off brake OR > 5 mph)
    if (!driverBrake091_ && !chmslArmed_) {
        bool spdValid = false;
        const uint16_t speedKph10 = currentSpeedKph10(nowMs, spdValid);
        const bool timeOk  = (brakeReleasedMs_ != 0U) && ((nowMs - brakeReleasedMs_) >= CHMSL_REARM_OFF_BRAKE_MS);
        const bool speedOk = spdValid && (speedKph10 > CHMSL_REARM_SPEED_KPH10);
        if (timeOk || speedOk) {
            chmslArmed_ = true;
        }
    }

    // Key/ignition OFF, bus asleep, Flash-Safe or $28 mute: never any lighting TX (Passive is allowed)
    if (!lightingBaseTxAllowed()) {
        if (comfortDir_ != 0U || blinkSessionActive_ || chmslStrobeActive_ || ovr300Active_ || ovr370Active_ || ovr091Active_) {
            releaseAllLightingOverrides(nowMs);
        }
        return;
    }

    // 2. Comfort blinkers state machine (operational 0x211)
    if (comfortDir_ != 0U) {
        const bool timedOut = (comfortStartMs_ != 0U) && ((nowMs - comfortStartMs_) >= comfortHardTimeoutMs());
        const bool fullLatchHeld = comfortHazLatchAbortOn() &&
                                   (stalkPressDir_ != 0U) &&
                                   ((nowMs - stalkPressStartMs_) >= comfortTapMaxMs());
        if (hazard211Active_ || fullLatchHeld) {
            if (fullLatchHeld) {
                suppressTapArm_ = true;
            }
            stopComfort(nowMs, false);   // hazards or full stalk latch own 0x211 now: yield cleanly
        } else if ((specialFlags_ & ICM_SPEC_COMFORT_BLINKERS) == 0U || timedOut) {
            stopComfort(nowMs, true);
        } else if (static_cast<int32_t>(nowMs - nextComfortEdgeMs_) >= 0) {
            if (comfortPhaseOn_) {
                comfortPhaseOn_ = false;
                sendComfort211(comfortDir_, false, nowMs);
                updateUnifiedBlinkPhase(0x00U, false, last211HalfMs_, nowMs);
                if (comfortPulsesRem_ == 0U) {
                    comfortDir_     = 0U;   // sequence finished: stop transmitting completely
                    comfortStartMs_ = 0U;
                    forceTelemEmit_ = true;
                } else {
                    nextComfortEdgeMs_ = nowMs + last211HalfMs_;
                }
            } else {
                if (comfortPulsesRem_ > 0U) {
                    comfortPulsesRem_--;
                    comfortPhaseOn_    = true;
                    nextComfortEdgeMs_ = nowMs + last211HalfMs_;
                    sendComfort211(comfortDir_, true, nowMs);
                    updateUnifiedBlinkPhase((comfortDir_ == 1U) ? 0xA8U : 0x54U, true, last211HalfMs_, nowMs);
                } else {
                    comfortDir_     = 0U;
                    comfortStartMs_ = 0U;
                    forceTelemEmit_ = true;
                }
            }
        }
    }

    // 3. Expire blink session cleanly when BCM/comfort stops transmitting 0x211
    if (blinkSessionActive_ && comfortDir_ == 0U &&
        static_cast<int32_t>(nowMs - blinkSessionExpMs_) >= 0) {
        blinkSessionActive_ = false;
        blinkPhaseOn_       = false;
        blinkDir_           = 0U;
        syncExtra300(nowMs, false);
        syncExtra370(nowMs, false);
        syncUnified091(nowMs, false);
    }

    // 4. Extra Turn Fog safety timeout / speed gate re-evaluation while a turn is active
    if (ovr300Active_) {
        syncExtra300(nowMs, false);
    }

    // 5. Advance CHMSL 3-blink strobe steps (110 ms pulses)
    if (chmslStrobeActive_) {
        syncUnified091(nowMs, false);
    }
}

void Icm2Emulator::tick(uint32_t nowMs) {
    if (diagMute28_ && icm_elapsed_ms(nowMs, diagMute28LastMs_) >= 15000UL) {
        diagMute28_ = false;   // diagnostic session timed out -> MORE BLINKS resume automatically
        forceTelemEmit_ = true;
    }
    if (flashSafeMode_ && icm_elapsed_ms(nowMs, flashSafeLeaseMs_) > 3500UL) {
        setFlashSafeActive(false, nowMs);
    }
    if (!flashSafeMode_ && ibus_ && ibus_->bitrate() != IBusDriver::kNominalBitrate) {
        ibus_->setFlashSafeMode(false);
        ibus_->setBitrate(IBusDriver::kNominalBitrate);   // never stay at a programming bitrate
    }
    if (pendingFake045_ && static_cast<int32_t>(nowMs - pendingFake045DueMs_) >= 0) {
        pendingFake045_ = false;
        if (debugMode_ == ICM_DBG_ON_FAKE) {
            transmitFake045Now(nowMs);
        }
    }
    diag_.tick(nowMs);
    scanner_.tick(nowMs);
    if (chime_) {
        chime_->tick(nowMs);
    }
    updatePowerState(nowMs);
    serviceComfortAndLighting(nowMs);
    servicePeriodicIcm2Tx(nowMs);
    if (uartSleepActive_) {
        return; // Silence all periodic COBS UART chatter while coordinated 3-MCU bus sleep is active
    }
    if ((nowMs - lastMarriageSyncMs_) >= 2000UL) {
        lastMarriageSyncMs_ = nowMs;
        broadcastMarriageSync(ICM_MAR_ACT_STATUS);
        if (fakeCodeA_ != 0U || fakeCodeB_ != 0U) {
            broadcastFakeCodesSync();
        }
    }
    emitPowerState(nowMs);
    emitTelemFull(nowMs);
}
