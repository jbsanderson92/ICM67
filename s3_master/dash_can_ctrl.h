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

// --- Push-to-Start (START): Unified on C6_1 verified P-Bus 0x245 ($28/$20) + 0x380 (CRANK) engine ---
// Legacy 0x7E0 Service $AE starter injection is retired (stock Trionic 8 has no $AE CPID for Relay R8).
constexpr uint16_t CRANK_PBUS_CAN_ID     = 0x380U;                 // CIM -> T8 P-Bus SystemPowerMode / Crank ID
constexpr uint16_t CRANK_RPM_CUTOFF      = PUSH_START_RPM_CUTOFF;  // Release starter at >= 650 RPM
constexpr uint32_t MAX_CRANK_MS          = PUSH_START_MAX_CRANK_MS;// 5000 ms hard crank ceiling
constexpr uint32_t CRANK_HOLD_TTL_MS     = PUSH_START_CMD_TTL_MS;  // 240 ms hold watchdog lease (80 ms UI cadence)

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
