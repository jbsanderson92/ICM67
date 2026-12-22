#include "dash_can_ctrl.h"
#include "err_notify.h"
#include <atomic>
#include <string.h>

namespace {

constexpr uint32_t kTrunkTicketMask   = 0xFF000000UL;
constexpr uint32_t kTrunkTicketTag    = 0xD5000000UL;
constexpr uint32_t kTrunkAckTimeoutMs = 180UL;

std::atomic<bool>    g_crankActiveUi{false};
std::atomic<uint8_t> g_trunkFeedback{TRUNK_FB_NONE};

// Core-0 Task_UartRxTx owned crank forwarder state (routes through C6_1 ICM_MSG_CRANK_CMD; zero 0x7E0 $AE TX)
bool     g_cranking       = false;
uint32_t g_crankStartMs   = 0U;
uint32_t g_lastHoldMs     = 0U;
uint32_t g_lastCrankTxMs  = 0U;
uint8_t  g_holdSeq        = 0U;
bool     g_requireRelease = false;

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
    f.frame_flags = static_cast<uint8_t>(ICM_CAN_FLAG_SLCAN_INJ) |
                    (reqAck ? static_cast<uint8_t>(ICM_CAN_FLAG_TX_ACK_REQ) : 0U);
    f.can_id      = canId;
    f.ts_ms       = reqAck ? ticket : millis();
    f.dlc         = (dlc > 8U) ? 8U : dlc;
    if (data && f.dlc > 0U) {
        memcpy(f.data, data, f.dlc);
    }
    return router.send(dstNode, ICM_MSG_CAN_FRAME, ICM_FLAG_HIGH_PRIO, &f, sizeof(f));
}

void sendC6CrankCmd(IcmRouter& router, IcmCrankAction action) {
    IcmCrankCmdPayload cmd{};
    cmd.action      = static_cast<uint8_t>(action);
    cmd.hold_seq    = g_holdSeq++;
    cmd.hold_ttl_ms = (action == ICM_CRANK_HOLD) ? static_cast<uint16_t>(PUSH_START_CMD_TTL_MS) : 0U;
    router.send(ICM_NODE_C6_PBUS_HPD, ICM_MSG_CRANK_CMD, ICM_FLAG_HIGH_PRIO, &cmd, sizeof(cmd));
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

bool isSnapParkedForCrank(const VehicleStateSnapshot& snap, uint32_t nowMs) {
    const bool keyOn = (snap.powerMode >= ICM_PWR_IGN_ON) ||
                       ((snap.powerFlags & ICM_PWR_FLG_IGN_ON) != 0U) ||
                       ((snap.statusBits & ICM_TEL_IGN_ON) != 0U);
    const bool speedZeroHeld = (snap.speedKph10 == 0U) && (snap.zeroSpeedSinceMs != 0U) &&
                               (icm_elapsed_ms(nowMs, snap.zeroSpeedSinceMs) >= 500UL);
    const bool gearOk = (!snap.reverseActive) &&
                        (snap.gearPrndm == 0U || snap.gearPrndm == 1U || snap.gearPrndm == 3U);
    return snap.c1LinkOk && snap.c2LinkOk && snap.pbusOk && snap.ibusOk && keyOn && speedZeroHeld && gearOk;
}

void stopCrank(IcmRouter& router) {
    const bool wasCranking = g_cranking;
    g_cranking = false;
    g_crankActiveUi.store(false, std::memory_order_release);
    if (wasCranking) {
        sendC6CrankCmd(router, ICM_CRANK_STOP);
    }
}

} // namespace

void dashCanCtrlSetStartHold(IcmRouter& router, const VehicleStateSnapshot& snap, bool holdActive, uint32_t nowMs) {
    if (!holdActive) {
        g_requireRelease = false;
        stopCrank(router);
        return;
    }

    if (!isSnapParkedForCrank(snap, nowMs) || snap.rpm >= CRANK_RPM_CUTOFF) {
        if (g_cranking) g_requireRelease = true;
        stopCrank(router);
        return;
    }

    if (g_requireRelease && (nowMs - g_lastHoldMs) > 500UL) {
        g_requireRelease = false;
    }
    g_lastHoldMs = nowMs;
    if (!g_cranking) {
        if (g_requireRelease || snap.rpm != 0U) return;
        g_cranking      = true;
        g_crankStartMs  = nowMs;
        g_lastCrankTxMs = nowMs;
        g_crankActiveUi.store(true, std::memory_order_release);
        sendC6CrankCmd(router, ICM_CRANK_HOLD);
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
        const bool maxTimedOut = (nowMs - g_crankStartMs) >= MAX_CRANK_MS;
        const bool holdExpired = (nowMs - g_lastHoldMs) > CRANK_HOLD_TTL_MS;
        if (flashSafe || !isSnapParkedForCrank(snap, nowMs) || rpmExceeded || maxTimedOut || holdExpired) {
            g_requireRelease = true;
            stopCrank(router);
        } else if ((nowMs - g_lastCrankTxMs) >= PUSH_START_CMD_PERIOD_MS) {
            g_lastCrankTxMs = nowMs;
            sendC6CrankCmd(router, ICM_CRANK_HOLD);
        }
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
