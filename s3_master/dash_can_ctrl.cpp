#include "dash_can_ctrl.h"
#include "err_notify.h"
#include "user_sd_config.h"
#include <atomic>
#include <string.h>

namespace {

constexpr uint32_t kTrunkTicketMask  = 0xFF000000UL;
constexpr uint32_t kTrunkTicketTag   = 0xD5000000UL;
constexpr uint32_t kTrunkAckTimeoutMs = 180UL;

std::atomic<bool>    g_crankActiveUi{false};
std::atomic<uint8_t> g_trunkFeedback{TRUNK_FB_NONE};

// Core-0 Task_UartRxTx owned state
bool            g_cranking         = false;
uint32_t        g_crankStartMs     = 0U;
uint32_t        g_lastHoldMs       = 0U;
uint32_t        g_lastAeTxMs       = 0U;
uint32_t        g_crankMaxMs       = MAX_CRANK_MS;
StarterAeConfig g_aeCfg{};
uint8_t         g_rtnRem           = 0U;
uint32_t        g_nextRtnMs        = 0U;
bool            g_requireRelease   = false;   // latched after any auto-stop: never re-crank while still held

bool     g_trunkReleasePend = false;
uint32_t g_trunkReleaseAtMs = 0U;
bool     g_trunkAckPending  = false;
uint32_t g_trunkAckTicket   = 0U;
uint32_t g_trunkAckSentMs   = 0U;
uint32_t g_trunkTicketSeq   = 0U;

bool sendRawBridgeFrame(IcmRouter& router, uint8_t dstNode, uint8_t busId,
                        uint16_t canId, const uint8_t data[8], uint8_t dlc,
                        bool reqAck = false, uint32_t ticket = 0U) {
    IcmCanFramePayload f{};
    f.bus_id      = busId;
    f.frame_flags = ICM_CAN_FLAG_SLCAN_INJ | (reqAck ? ICM_CAN_FLAG_TX_ACK_REQ : 0U);
    f.can_id      = canId;
    f.ts_ms       = reqAck ? ticket : millis();
    f.dlc         = (dlc > 8U) ? 8U : dlc;
    if (data && f.dlc > 0U) {
        memcpy(f.data, data, f.dlc);
    }
    return router.send(dstNode, ICM_MSG_CAN_FRAME, ICM_FLAG_HIGH_PRIO, &f, sizeof(f));
}

void txStartAeTesterPresent(IcmRouter& router) {
    const uint8_t tp[8] = { 0x01U, 0x3EU, 0U, 0U, 0U, 0U, 0U, 0U };
    sendRawBridgeFrame(router, ICM_NODE_C6_PBUS_HPD, ICM_BUS_PBUS, START_AE_CAN_ID, tp, 8U);
}

void txStartAeAssert(IcmRouter& router, const StarterAeConfig& cfg) {
    const uint8_t ae[8] = {
        0x07U, 0xAEU, cfg.cpid,
        cfg.maskHi, cfg.maskLo,
        cfg.stateHi, cfg.stateLo, 0x00U
    };
    sendRawBridgeFrame(router, ICM_NODE_C6_PBUS_HPD, ICM_BUS_PBUS, START_AE_CAN_ID, ae, 8U);
}

void txStartAeReturnToNormal(IcmRouter& router) {
    const uint8_t rel[8] = { 0x01U, 0x20U, 0U, 0U, 0U, 0U, 0U, 0U };
    sendRawBridgeFrame(router, ICM_NODE_C6_PBUS_HPD, ICM_BUS_PBUS, START_AE_CAN_ID, rel, 8U);
}

void txTrunkAssertFrame(IcmRouter& router, uint32_t ticket) {
#if TRUNK_USE_RAW_IBUS_FRAME
    sendRawBridgeFrame(router, ICM_NODE_C6_IBUS_RTC, ICM_BUS_IBUS,
                       TRUNK_RAW_IBUS_ID, TRUNK_RAW_ASSERT, TRUNK_RAW_IBUS_DLC, true, ticket);
#else
    const uint8_t ae[8] = {
        0x07U, 0xAEU, TRUNK_AE_CPID,
        TRUNK_AE_MASK_HI, TRUNK_AE_MASK_LO,
        TRUNK_AE_STATE_HI, TRUNK_AE_STATE_LO, 0x00U
    };
    sendRawBridgeFrame(router, ICM_NODE_C6_IBUS_RTC, ICM_BUS_IBUS,
                       TRUNK_AE_CAN_ID, ae, 8U, true, ticket);
#endif
}

void txTrunkReleaseFrame(IcmRouter& router) {
#if TRUNK_USE_RAW_IBUS_FRAME
    sendRawBridgeFrame(router, ICM_NODE_C6_IBUS_RTC, ICM_BUS_IBUS,
                       TRUNK_RAW_IBUS_ID, TRUNK_RAW_RELEASE, TRUNK_RAW_IBUS_DLC);
#else
    const uint8_t rel[8] = { 0x01U, 0x20U, 0U, 0U, 0U, 0U, 0U, 0U };
    sendRawBridgeFrame(router, ICM_NODE_C6_IBUS_RTC, ICM_BUS_IBUS,
                       TRUNK_AE_CAN_ID, rel, 8U);
#endif
}

void stopCrank(IcmRouter& router, uint32_t nowMs) {
    const bool wasCranking = g_cranking;
    g_cranking = false;
    g_crankActiveUi.store(false, std::memory_order_release);
    if (wasCranking) {
        // Immediately hand control back to the ECM ($20 ReturnToNormalMode x2, 20 ms apart), then silence
        txStartAeReturnToNormal(router);
        g_rtnRem    = (START_AE_RTN_COUNT > 1U) ? static_cast<uint8_t>(START_AE_RTN_COUNT - 1U) : 0U;
        g_nextRtnMs = nowMs + START_AE_RTN_GAP_MS;
    }
}

} // namespace

StartAeReady dashStartAeReadiness() {
    StarterAeConfig cfg{};
    userSdConfigGetStarterAe(cfg);
    if (cfg.cpid == 0x00U) return START_AE_NEED_CPID;
    if (!cfg.enabled)      return START_AE_DISABLED;
    return START_AE_READY;
}

void dashCanCtrlSetStartHold(IcmRouter& router, const VehicleStateSnapshot& snap, bool holdActive, uint32_t nowMs) {
    if (!holdActive) {
        g_requireRelease = false;
        stopCrank(router, nowMs);
        return;
    }

    if (!snap.c1LinkOk || snap.rpm >= CRANK_RPM_CUTOFF) {
        if (g_cranking) g_requireRelease = true;
        stopCrank(router, nowMs);
        return;
    }

    if (g_requireRelease && (nowMs - g_lastHoldMs) > 500UL) {
        g_requireRelease = false;   // hold refresh gap >= 500 ms == the button was released and re-pressed
    }
    g_lastHoldMs = nowMs;
    if (!g_cranking) {
        if (g_requireRelease) return;   // max_crank_ms / rpm / link auto-stop: user must release first
        // Hard interlocks: only START while the engine is stopped (rpm == 0) and starter_ae is configured
        if (snap.rpm != 0U) return;
        StarterAeConfig cfg{};
        userSdConfigGetStarterAe(cfg);
        if (!cfg.enabled || cfg.cpid == 0x00U) return;   // UI shows "SET AE CPID" / disabled toast
        g_aeCfg         = cfg;
        g_crankMaxMs    = (cfg.maxCrankMs > 0U && cfg.maxCrankMs <= MAX_CRANK_MS) ? cfg.maxCrankMs : MAX_CRANK_MS;
        g_cranking      = true;
        g_crankStartMs  = nowMs;
        g_lastAeTxMs    = nowMs;
        g_rtnRem        = 0U;
        g_crankActiveUi.store(true, std::memory_order_release);
        txStartAeTesterPresent(router);
        txStartAeAssert(router, g_aeCfg);
    }
}

bool dashSendTrunkRelease(IcmRouter& router, const VehicleStateSnapshot& snap, uint32_t nowMs) {
    if (snap.speedMph > TRUNK_MAX_SPEED_MPH || snap.speedKph10 > TRUNK_MAX_SPEED_KPH10) {
        return false;
    }
    if (!snap.c2LinkOk || (snap.c2BusDiagValid && snap.c2BusDiag.twai_state == 2U)) {
        icm2_notify_error(ERR_SRC_C6_LINK, TRUNK_AE_CAN_ID, "C6_2 I-BUS OFFLINE", true);
        g_trunkFeedback.store(TRUNK_FB_ERR_OFFLINE, std::memory_order_release);
        return false;
    }

    g_trunkTicketSeq = (g_trunkTicketSeq + 1U) & 0x00FFFFFFUL;
    const uint32_t ticket = kTrunkTicketTag | g_trunkTicketSeq;
    g_trunkAckTicket   = ticket;
    g_trunkAckPending  = true;
    g_trunkAckSentMs   = nowMs;
    g_trunkReleasePend = true;
    g_trunkReleaseAtMs = nowMs + TRUNK_PULSE_MS;

    txTrunkAssertFrame(router, ticket);
    return true;
}

void dashCanCtrlOnTxAck(const IcmCanTxAckPayload& ack) {
    if (!g_trunkAckPending) return;
    if ((ack.ticket & kTrunkTicketMask) != kTrunkTicketTag || ack.ticket != g_trunkAckTicket) return;
    g_trunkAckPending = false;
    if (ack.tx_ok != 0U) {
        g_trunkFeedback.store(TRUNK_FB_SENT_OK, std::memory_order_release);
    } else {
        icm2_notify_error(ERR_SRC_CAN_BUS, TRUNK_AE_CAN_ID, "I-BUS TX FAILED", true);
        g_trunkFeedback.store(TRUNK_FB_ERR_OFFLINE, std::memory_order_release);
    }
}

void dashCanCtrlTick(IcmRouter& router, const VehicleStateSnapshot& snap, bool flashSafe, uint32_t nowMs) {
    if (g_cranking) {
        const bool rpmExceeded = (snap.rpm >= CRANK_RPM_CUTOFF);
        const bool maxTimedOut = (nowMs - g_crankStartMs) >= g_crankMaxMs;
        const bool holdExpired = (nowMs - g_lastHoldMs) > CRANK_HOLD_TTL_MS;   // release / drift / screen exit
        if (flashSafe || !snap.c1LinkOk || rpmExceeded || maxTimedOut || holdExpired) {
            g_requireRelease = true;
            stopCrank(router, nowMs);
        } else if ((nowMs - g_lastAeTxMs) >= START_AE_TP_PERIOD_MS) {
            g_lastAeTxMs = nowMs;
            txStartAeTesterPresent(router);
            txStartAeAssert(router, g_aeCfg);
        }
    }

    if (g_rtnRem > 0U && static_cast<int32_t>(nowMs - g_nextRtnMs) >= 0) {
        txStartAeReturnToNormal(router);
        g_rtnRem--;
        g_nextRtnMs = nowMs + START_AE_RTN_GAP_MS;
    }

    if (g_trunkAckPending && (nowMs - g_trunkAckSentMs) >= kTrunkAckTimeoutMs) {
        g_trunkAckPending = false;
        icm2_notify_error(ERR_SRC_CAN_BUS, TRUNK_AE_CAN_ID, "I-BUS NO TX ACK", true);
        g_trunkFeedback.store(TRUNK_FB_ERR_OFFLINE, std::memory_order_release);
    }

    if (g_trunkReleasePend && static_cast<int32_t>(nowMs - g_trunkReleaseAtMs) >= 0) {
        g_trunkReleasePend = false;
        if (!flashSafe && snap.c2LinkOk) {
            txTrunkReleaseFrame(router);
        }
    }
}

bool dashCanCtrlIsCranking() {
    return g_crankActiveUi.load(std::memory_order_acquire);
}

TrunkTxFeedback dashCanCtrlConsumeTrunkFeedback() {
    const uint8_t fb = g_trunkFeedback.exchange(TRUNK_FB_NONE, std::memory_order_acq_rel);
    return static_cast<TrunkTxFeedback>(fb);
}
