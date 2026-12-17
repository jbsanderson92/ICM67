#ifndef S3_MASTER_DASH_CAN_CTRL_H
#define S3_MASTER_DASH_CAN_CTRL_H

#include <Arduino.h>
#include <stdint.h>

#include "../shared_protocol.h"
#include "../common/icm_link.h"
#include "shared_state.h"

// =============================================================================
// Bench-Tunable Constants for DASH CONTROLS: Push-to-Start & Trunk Release
// =============================================================================

// --- Push-to-Start (START): GMLAN Service $AE DeviceControl on P-Bus 0x7E0 (response 0x7E8) ---
// The legacy periodic/idle P-Bus 0x120 starter frame has been REMOVED completely.
// CPID / mask / state bytes and max_crank_ms come from /user_config.json "starter_ae" (no recompiling).
//   While held : 0x7E0 [07 AE cpid mask_hi mask_lo state_hi state_lo 00] + [01 3E 00 ..] every 1500 ms
//   On release : 0x7E0 [01 20 00 00 00 00 00 00] ReturnToNormalMode x2 (20 ms apart), then silence
constexpr uint16_t START_AE_CAN_ID       = 0x7E0U; // T8 / ECM physical diagnostic request ID
constexpr uint16_t CRANK_PBUS_CAN_ID     = START_AE_CAN_ID; // legacy name kept for UI error codes
constexpr uint32_t START_AE_TP_PERIOD_MS = 1500UL; // TesterPresent + $AE re-assert interval while held
constexpr uint8_t  START_AE_RTN_COUNT    = 2U;     // $20 ReturnToNormalMode frames on stop
constexpr uint32_t START_AE_RTN_GAP_MS   = 20UL;   // gap between the two $20 frames
constexpr uint16_t CRANK_RPM_CUTOFF      = 400U;   // Disable/stop cranking when engine_rpm >= 400
constexpr uint32_t MAX_CRANK_MS          = 8000UL; // Hard maximum crank duration ceiling (starter_ae.max_crank_ms <= this)
constexpr uint32_t CRANK_HOLD_TTL_MS     = 160UL;  // Core-0 hold watchdog lease (UI refreshes every 50 ms)

enum StartAeReady : uint8_t {
    START_AE_READY        = 0,
    START_AE_NEED_CPID    = 1,   // starter_ae.cpid == 0x00 -> "SET AE CPID"
    START_AE_DISABLED     = 2    // starter_ae.enabled == false
};
StartAeReady dashStartAeReadiness();   // UI pre-check (toast) before a START press is armed

// --- Trunk Release (TRUNK) I-Bus Helper (0 = GMLAN $AE on REC 0x249, 1 = Raw I-Bus Frame) ---
#ifndef TRUNK_USE_RAW_IBUS_FRAME
#define TRUNK_USE_RAW_IBUS_FRAME 0
#endif
constexpr uint16_t TRUNK_AE_CAN_ID       = 0x249U; // REC = 0x249 (BCM = 0x242) on 33.333 kbps I-Bus
constexpr uint8_t  TRUNK_AE_CPID         = 0x02U;  // Placeholder CPID for trunk solenoid release
constexpr uint8_t  TRUNK_AE_STATE_HI     = 0x01U;
constexpr uint8_t  TRUNK_AE_STATE_LO     = 0x00U;
constexpr uint8_t  TRUNK_AE_MASK_HI      = 0x01U;
constexpr uint8_t  TRUNK_AE_MASK_LO      = 0x00U;
constexpr uint32_t TRUNK_PULSE_MS        = 350UL;  // Duration before sending $20 ReturnToNormalMode / release
constexpr uint16_t TRUNK_RAW_IBUS_ID     = 0x320U; // Alternative raw I-Bus frame ID (if enabled)
constexpr uint8_t  TRUNK_RAW_IBUS_DLC    = 5U;
constexpr uint8_t  TRUNK_RAW_ASSERT[8]   = { 0x00U, 0x04U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U };
constexpr uint8_t  TRUNK_RAW_RELEASE[8]  = { 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U };
constexpr float    TRUNK_MAX_SPEED_MPH   = 5.0f;   // Speed interlock limit (mph)
constexpr uint16_t TRUNK_MAX_SPEED_KPH10 = 80U;    // 8.0 km/h (~5.0 mph) fallback interlock

enum TrunkTxFeedback : uint8_t {
    TRUNK_FB_NONE        = 0,
    TRUNK_FB_SENT_OK     = 1,
    TRUNK_FB_ERR_OFFLINE = 2
};

void            dashCanCtrlSetStartHold(IcmRouter& router, const VehicleStateSnapshot& snap, bool holdActive, uint32_t nowMs);
bool            dashSendTrunkRelease(IcmRouter& router, const VehicleStateSnapshot& snap, uint32_t nowMs);
void            dashCanCtrlOnTxAck(const IcmCanTxAckPayload& ack);
void            dashCanCtrlTick(IcmRouter& router, const VehicleStateSnapshot& snap, bool flashSafe, uint32_t nowMs);
bool            dashCanCtrlIsCranking();
TrunkTxFeedback dashCanCtrlConsumeTrunkFeedback();

#endif // S3_MASTER_DASH_CAN_CTRL_H
