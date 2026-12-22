#ifndef SAAB_ICM2_SHARED_PROTOCOL_H
#define SAAB_ICM2_SHARED_PROTOCOL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "user_config.h"

// =============================================================================
// 1. WIRE FRAMING CONSTANTS (COBS + CRC-8/SAE-J1850 @ UART_BRIDGE_BAUD)
//    Wire frame: COBS_ENCODE( IcmPacketHeader[6] + Payload[0..192] + CRC8[1] ) + 0x00
//    CRC-8/SAE-J1850: Poly = 0x1D, Init = 0xFF, XorOut = 0xFF (MSB-first, unreflected)
// =============================================================================
// Shared COBS inter-MCU daisy-chain baud rate (S3 <-> C6_2 [c6_ibus_rtc] <-> C6_1 [c6_pbus_hpd]).
// Single source of truth lives at the top of user_config.h (UART_BRIDGE_BAUD = 1000000UL).
#ifndef UART_BRIDGE_BAUD
#define UART_BRIDGE_BAUD           1000000UL
#endif
#define ICM_PROTO_VERSION          0x01U
#define ICM_COBS_DELIMITER         0x00U
#define ICM_MAX_PAYLOAD_LEN        192U
#define ICM_HEADER_LEN             6U
#define ICM_CRC_LEN                1U
#define ICM_MAX_RAW_FRAME_LEN      (ICM_HEADER_LEN + ICM_MAX_PAYLOAD_LEN + ICM_CRC_LEN) // 199 B
#define ICM_MAX_WIRE_FRAME_LEN     (ICM_MAX_RAW_FRAME_LEN + 2U)                         // 201 B (1 COBS hdr + 1 0x00 delim)

#define ICM_VER_FLAGS(ver, flags)  ((uint8_t)((((ver) & 0x0FU) << 4) | ((flags) & 0x0FU)))
#define ICM_GET_VERSION(vf)        ((uint8_t)(((vf) >> 4) & 0x0FU))
#define ICM_GET_FLAGS(vf)          ((uint8_t)((vf) & 0x0FU))

// =============================================================================
// 2. LOGICAL NODE ADDRESSING, FLAGS & BUS IDENTIFIERS
// =============================================================================
enum IcmNodeId {
    ICM_NODE_S3_MASTER   = 0x00, // Master ESP32-S3 (UI + SD + USB SLCan)
    ICM_NODE_C6_PBUS_HPD = 0x01, // Node 1 ESP32-C6 (500k P-Bus + 115.2k SID-HPD)
    ICM_NODE_C6_IBUS_RTC = 0x02, // Node 2 ESP32-C6 (33.333k I-Bus + DS1339 RTC)
    ICM_NODE_BROADCAST   = 0xFF  // Delivered locally and forwarded downstream
};

enum IcmPktFlags {
    ICM_FLAG_NONE      = 0x00,
    ICM_FLAG_ACK_REQ   = 0x01, // Receiver should reply with ICM_MSG_ACK
    ICM_FLAG_IS_ACK    = 0x02, // Frame is an ACK/NAK response
    ICM_FLAG_HIGH_PRIO = 0x04, // Enqueue ahead of batched log traffic
    ICM_FLAG_RELAYED   = 0x08  // Set by middle-hop node when forwarding
};

enum IcmBusId {
    ICM_BUS_NONE         = 0x00,
    ICM_BUS_PBUS         = 0x01, // 500 kbps P-Bus
    ICM_BUS_IBUS         = 0x02, // 33.333 kbps I-Bus
    ICM_BUS_SID_HPD      = 0x03, // 115.2 kbps SID-HPD differential UART
    ICM_BUS_VIRTUAL_OBUS = 0x04  // Software-emulated O-Bus proxy (NO physical MOST/audio hardware)
};

enum IcmCanFrameFlags {
    ICM_CAN_FLAG_NONE             = 0x00,
    ICM_CAN_FLAG_SELF_TX          = 0x01, // Frame originated from our own ICM2 emulator
    ICM_CAN_FLAG_SLCAN_INJ        = 0x02, // Injected from S3 USB SLCan / QuickDtc / SaabDiagVM
    ICM_CAN_FLAG_EXT_ID           = 0x04, // Reserved (Saab NG9-3 uses 11-bit standard IDs)
    ICM_CAN_FLAG_RTR              = 0x08,
    ICM_CAN_FLAG_SYNTH_TEST       = 0x10, // Synthetic selftest CAN burst frame (never transmitted on vehicle CAN)
    ICM_CAN_FLAG_HV_WAKE          = 0x20, // Force TH8056 12V HV Wake-Up pulse on C6_2 for Tech 2 / SaabDiagVM
    ICM_CAN_FLAG_TX_ACK_REQ       = 0x40, // Request ICM_MSG_CAN_TX_ACK reply echoing ticket in ts_ms
    ICM_CAN_FLAG_HV_SKIP_IF_AWAKE = 0x80  // Skip 12V HV pulse if external I-Bus RX occurred within last 500 ms
};

enum IcmPowerMode {
    ICM_PWR_SLEEP_OFF = 0x00, // 0x060 == 00 00 (bus sleep permitted after 8000 ms)
    ICM_PWR_KEY_IN    = 0x01, // 0x060 == 40 00
    ICM_PWR_LOCK_ACC  = 0x02, // 0x060 == 00 20
    ICM_PWR_IGN_ON    = 0x03, // 0x060 == 00 60 (+15 ON)
    ICM_PWR_RUN_CRANK = 0x04  // 0x060 == 00 A0 (engine running / cranking)
};

enum IcmPowerFlags {
    ICM_PWR_FLG_KEY_IN        = 0x01,
    ICM_PWR_FLG_IGN_ON        = 0x02,
    ICM_PWR_FLG_ENGINE_RUN    = 0x04,
    ICM_PWR_FLG_TURTLE_ACTIVE = 0x08,
    ICM_PWR_FLG_SID_SLEEPING  = 0x10,
    ICM_PWR_FLG_COMM_MUTED_28 = 0x20  // GMLAN $28 DisableNormalCommunication active
};

enum IcmDashButtonId {
    ICM_BTN_NONE_IDLE     = 0x00, // 50% SIDC idle/release ("No button pressed") -> clears momentary 0x310 bits
    ICM_BTN_ESP_OFF       = 0x01, // 20% SIDC -> 0x310 b1[0]
    ICM_BTN_NIGHT_PANEL   = 0x02, // 30% SIDC -> 0x460 b0[6]
    ICM_BTN_CLEAR         = 0x03, // 80% SIDC -> 0x310 b5[7] / SID clear
    ICM_BTN_SERVICE_RESET = 0x04, // 0x310 b0[0] (cleared when 0x170 b2 == 0xFF)
    ICM_BTN_CUSTOM_MENU   = 0x05, // 70% SIDC -> Vehicle Customizations sync (0x310 / 0x740)
    ICM_BTN_MORE          = 0x06, // Auxiliary / MORE latched switch toggle (0x310 b5[5])
    ICM_BTN_BRT_UP        = 0x07, // 40% SIDC ("Brightness control +") -> 0x460 dimmer step up
    ICM_BTN_BRT_DOWN      = 0x08, // 60% SIDC ("Brightness control -") -> 0x460 dimmer step down
    ICM_BTN_SELECT        = 0x09  // SELECT press function -> 0x740 / SID action
};

enum IcmDashButtonAction {
    ICM_BTN_ACT_RELEASE         = 0x00,
    ICM_BTN_ACT_PRESS           = 0x01,
    ICM_BTN_ACT_TOGGLE          = 0x02,
    ICM_BTN_ACT_MOMENTARY_PULSE = 0x03
};

enum IcmWindowDoorNode {
    ICM_WIN_DDM  = 0x00, // Driver Door Module
    ICM_WIN_PDM  = 0x01, // Passenger Door Module
    ICM_WIN_RLDM = 0x02, // Rear Left Door Module
    ICM_WIN_RRDM = 0x03  // Rear Right Door Module
};

enum IcmWindowDir {
    ICM_WIN_STOP = 0x00,
    ICM_WIN_UP   = 0x01,
    ICM_WIN_DOWN = 0x02
};

enum IcmChimeType {
    ICM_CHIME_OFF          = 0x00,
    ICM_CHIME_BLINK_CLICK  = 0x01, // From I-Bus 0x211 (on_duration_ms = (b3 >> 1) * 10)
    ICM_CHIME_DOOR_KEY     = 0x02, // From I-Bus 0x490
    ICM_CHIME_SPA_BEEP     = 0x03, // From I-Bus 0x500 / 0x183
    ICM_CHIME_WARNING_DING = 0x04  // From I-Bus 0x440 / fault alert
};

enum IcmDiagCommand {
    ICM_DIAG_SCAN_ALL   = 0x01, // GMLAN $A9 $81 $1A across P-Bus + I-Bus
    ICM_DIAG_CLEAR_ALL  = 0x02, // GMLAN $04 across P-Bus + I-Bus
    ICM_DIAG_READ_VIN   = 0x03, // GMLAN $1A $90 (T8/CIM) or I-Bus 0x690/0x700
    ICM_DIAG_T8_SEED_27 = 0x04  // T8 $27 Seed/Key check -> /logs/Keyseed
};

enum IcmImmoEventType {
    ICM_IMMO_EVT_T8_CHAL_480   = 0x01, // P-Bus 0x480 challenge observed
    ICM_IMMO_EVT_T8_RESP_488   = 0x02, // P-Bus 0x488 response observed/transmitted
    ICM_IMMO_EVT_T8_SEED_27    = 0x03, // P-Bus 0x7E8 $27 seed/key exchange
    ICM_IMMO_EVT_ICM_MARRY_040 = 0x04, // I-Bus 0x040 challenge / divorce to ICM2
    ICM_IMMO_EVT_ICM_MARRY_045 = 0x05  // I-Bus 0x045 marriage response from ICM2
};

enum IcmSidPageId {
    ICM_SID_PAGE_DTE        = 0x00, // D.T.E. + live MPG side-by-side
    ICM_SID_PAGE_FUEL_AVG   = 0x01,
    ICM_SID_PAGE_AVG_SPEED  = 0x02,
    ICM_SID_PAGE_SPEED_WARN = 0x03,
    ICM_SID_PAGE_TRIP_DIST  = 0x04,
    ICM_SID_PAGE_DATE       = 0x05,
    ICM_SID_PAGE_COUNT      = 0x06
};

enum IcmHeartbeatFlags {
    ICM_HB_FLG_BUS_OK         = (1U << 0),
    ICM_HB_FLG_PEER_OK        = (1U << 1),
    ICM_HB_FLG_PERIPH_OK      = (1U << 2), // DS1339 OK (C6_2) / SID-HPD OK (C6_1) / SD Ready (S3)
    ICM_HB_FLG_BUS_OFF        = (1U << 3),
    ICM_HB_FLG_STREAM_PBUS    = (1U << 4), // C6_1 streams ICM_MSG_CAN_LOG_BATCH only when set
    ICM_HB_FLG_STREAM_IBUS    = (1U << 5), // C6_2 streams ICM_MSG_CAN_LOG_BATCH only when set
    ICM_HB_FLG_FLASH_SAFE     = (1U << 6), // USB Passthrough / Flash-Safe Mode active
    ICM_HB_FLG_STREAM_RAW_CAN = (ICM_HB_FLG_STREAM_PBUS | ICM_HB_FLG_STREAM_IBUS)
};

// Appended as the LAST byte of IcmHeartbeatPayload: `uint8_t link_flags;`
enum IcmHbLinkFlags : uint8_t {
    ICM_HB_LINK_VALID       = (1U << 0), // link_flags populated by a C6 CAN node (S3/tool heartbeats leave 0)
    ICM_HB_LINK_EXT_SEEN    = (1U << 1), // >= 1 external CAN frame (std 11-bit, !msg.extd && !msg.self) since C6 boot
    ICM_HB_LINK_EXT_LIVE    = (1U << 2), // external frame within ICM_LINK_LIVE_WINDOW_MS
    ICM_HB_LINK_TX_FAIL     = (1U << 3), // TWAI_ALERT_TX_FAILED (no ACK) seen within ICM_LINK_LIVE_WINDOW_MS
    ICM_HB_LINK_ERR_PASSIVE = (1U << 4), // TWAI error-passive (TEC or REC >= 128)
    ICM_HB_LINK_BUS_OFF     = (1U << 5), // TWAI_STATE_BUS_OFF or RECOVERING
    ICM_HB_LINK_SLEEP       = (1U << 6)  // node in coordinated sleep (TH8056 0/0 on C6_2) / UART quiet
};
#define ICM_LINK_LIVE_WINDOW_MS 2500UL

enum IcmBusLinkState : uint8_t {
    ICM_LINK_ST_NO_C6  = 0, // C6 UART heartbeat timeout                       (red)
    ICM_LINK_ST_NO_BUS = 1, // C6 online, zero external frames since boot      (gray/amber)
    ICM_LINK_ST_LIVE   = 2, // external frames within 2500 ms                  (green)
    ICM_LINK_ST_QUIET  = 3, // frames seen earlier, quiet > 2500 ms            (dim cyan) - I-Bus label "SLEEP"
    ICM_LINK_ST_NO_ACK = 4, // TX failed with no bus ACK                        (red)
    ICM_LINK_ST_ERR    = 5  // TWAI BUS_OFF                                     (red)
};

// Pure helper (no Arduino deps). Priority: NO_C6 > ERR > LIVE > NO_ACK > QUIET > NO_BUS.
// Legacy peers ((linkFlags & ICM_HB_LINK_VALID) == 0): LIVE when ICM_HB_FLG_BUS_OK else NO_BUS.
static inline uint8_t icm_compute_bus_link_state(bool c6Online, uint8_t hbStatusFlags, uint8_t linkFlags, uint8_t tec) {
    if (!c6Online) return (uint8_t)ICM_LINK_ST_NO_C6;
    if ((linkFlags & ICM_HB_LINK_VALID) == 0U) {
        if ((hbStatusFlags & ICM_HB_FLG_BUS_OFF) != 0U) return (uint8_t)ICM_LINK_ST_ERR;
        return ((hbStatusFlags & ICM_HB_FLG_BUS_OK) != 0U) ? (uint8_t)ICM_LINK_ST_LIVE : (uint8_t)ICM_LINK_ST_NO_BUS;
    }
    if (((hbStatusFlags & ICM_HB_FLG_BUS_OFF) != 0U) || ((linkFlags & ICM_HB_LINK_BUS_OFF) != 0U)) {
        return (uint8_t)ICM_LINK_ST_ERR;
    }
    if ((linkFlags & ICM_HB_LINK_EXT_LIVE) != 0U) return (uint8_t)ICM_LINK_ST_LIVE;
    if (((linkFlags & ICM_HB_LINK_TX_FAIL) != 0U) || (tec >= 128U)) return (uint8_t)ICM_LINK_ST_NO_ACK;
    if ((linkFlags & ICM_HB_LINK_EXT_SEEN) != 0U) return (uint8_t)ICM_LINK_ST_QUIET;
    return (uint8_t)ICM_LINK_ST_NO_BUS;
}

// Returns e.g. "P: LIVE", "P: NO BUS", "P: QUIET", "I: SLEEP", "P: NO ACK", "P: ERR", "P: NO C6".
static inline const char* icm_bus_link_label(bool isPbus, uint8_t state) {
    switch (state) {
        case ICM_LINK_ST_NO_C6:  return isPbus ? "P: NO C6"  : "I: NO C6";
        case ICM_LINK_ST_NO_BUS: return isPbus ? "P: NO BUS" : "I: NO BUS";
        case ICM_LINK_ST_LIVE:   return isPbus ? "P: LIVE"   : "I: LIVE";
        case ICM_LINK_ST_QUIET:  return isPbus ? "P: QUIET"  : "I: SLEEP";
        case ICM_LINK_ST_NO_ACK: return isPbus ? "P: NO ACK" : "I: NO ACK";
        case ICM_LINK_ST_ERR:    return isPbus ? "P: ERR"    : "I: ERR";
        default:                 return isPbus ? "P: ?"      : "I: ?";
    }
}

enum IcmExtTelemFlags {
    ICM_EXT_REVERSE_ACTIVE = (1U << 0), // Reverse gear engaged (UEC 0x370 b0[3] or 0x230/0x320)
    ICM_EXT_IAT_VALID      = (1U << 1), // Passively decoded P-Bus IAT is valid
    ICM_EXT_SCAN_BUSY      = (1U << 2)  // Quick DTC scanner currently active on C6_1 or C6_2
};

enum IcmSidCtrlFlags {
    ICM_SID_CTRL_NONE          = 0x00,
    ICM_SID_CTRL_SLEEP_OFF     = 0x01, // Send 0xC0 standby & mute wake
    ICM_SID_CTRL_NIGHT_PANEL   = 0x02, // Night Panel blanking active (popups still override)
    ICM_SID_CTRL_CHECK_POPUP   = 0x04, // Check Control warning active on green+orange
    ICM_SID_CTRL_FORCE_REINIT  = 0x08, // Force HPD 0x81/0x60 layout rebuild
    ICM_SID_CTRL_RAW_TILE_MODE = 0x10, // Flush dirty 64x8 tiles via HPD opcode 0x32
    ICM_SID_CTRL_CLOCK_24H     = 0x20, // 24H clock formatting
    ICM_SID_CTRL_ORANGE_RAW    = 0x40, // Reserved (legacy raw tile flag; Region 0x02 stays dark when idle)
    ICM_SID_CTRL_TOOL_HOLD     = 0x80  // Tool override hold (TECH2 / static I-Bus Flasher keeps SID awake)
};

enum IcmSidTransMode {
    ICM_SID_TRANS_OFF  = 0x00, // Instant SID hardware backlight step/on/off
    ICM_SID_TRANS_FADE = 0x01  // Smooth ~280 ms (7 x 40 ms) SID hardware brightness ramp (DEFAULT)
};

// Bit 7 of IcmSidCtrlPayload::icon_style carries SID_TRANS_FADE (S3 -> C6_1) while preserving
// sizeof(IcmSidCtrlPayload) == 10; bits 0..1 carry icon style (0=off, 1=solid, 2=blink).
#define ICM_SID_STYLE_MASK        0x03U
#define ICM_SID_STYLE_TRANS_FADE  0x80U

enum IcmTelemStatusBits {
    ICM_TEL_LOW_FUEL      = (1U << 0),
    ICM_TEL_BRAKE         = (1U << 1),
    ICM_TEL_LEFT_BLINK    = (1U << 2),
    ICM_TEL_RIGHT_BLINK   = (1U << 3),
    ICM_TEL_COMFORT_BLINK = (1U << 4),
    ICM_TEL_NIGHT_PANEL   = (1U << 5),
    ICM_TEL_CHMSL_ACT     = (1U << 6),
    ICM_TEL_CHMSL_ON      = (1U << 7),
    ICM_TEL_MIL_ON        = (1U << 8),
    ICM_TEL_HEADLIGHTS_ON = (1U << 9),
    ICM_TEL_TURTLE_ACTIVE = (1U << 10),
    ICM_TEL_SID_SLEEPING  = (1U << 11),
    ICM_TEL_IGN_ON        = (1U << 12),
    ICM_TEL_MARRIED_045   = (1U << 13),
    ICM_TEL_ESP_OFF_ACTIVE= (1U << 14),
    ICM_TEL_SERVICE_ACK   = (1U << 15)
};

enum IcmTelltaleBits : uint16_t {
    ICM_TT_CEL           = (1U << 0),  // I-Bus 0x108 b5[0] or P-Bus 0x301 b0[3]
    ICM_TT_TRANS         = (1U << 1),  // I-Bus 0x230 b0[7] or P-Bus 0x320 b3[0]
    ICM_TT_SRS           = (1U << 2),  // I-Bus 0x070 (b0 & 0xA0)
    ICM_TT_OIL           = (1U << 3),  // I-Bus 0x170 b0[1] (engine running)
    ICM_TT_ABS           = (1U << 4),  // I-Bus 0x091 ((b0 & 0x0C) || (b1 & 0x13))
    ICM_TT_ESP_OFF       = (1U << 5),  // I-Bus 0x210 b0[6:5] == 1
    ICM_TT_ESP_FAULT     = (1U << 6),  // I-Bus 0x210 b0[6:5] == 2
    ICM_TT_BATT_CHG      = (1U << 7),  // I-Bus 0x140 b0[2] (engine running) or out-of-range V
    ICM_TT_PARK_BRAKE    = (1U << 8),  // I-Bus 0x380 b0[5]
    ICM_TT_BRAKE_FLUID   = (1U << 9),  // I-Bus 0x440 b1[4]
    ICM_TT_COOLANT_LOW   = (1U << 10), // I-Bus 0x440 b0[6]
    ICM_TT_COOLANT_HOT   = (1U << 11)  // I-Bus 0x170 b0[0] or >= 115 C
};

enum IcmUiBusModeFlags : uint8_t {
    ICM_UIBUS_SCREEN_AWAKE      = (1U << 0),
    ICM_UIBUS_NEED_PBUS_SUMMARY = (1U << 1), // Passive P-Bus summary needed (~18 Hz vs 0 Hz)
    ICM_UIBUS_POLL_T8_CARD7     = (1U << 2), // Card 7 TRIONIC active on Main Menu -> permit 5-8 Hz 0x7E0 polling
    ICM_UIBUS_OVR_QSCAN_SCR     = (1U << 4), // Quick DTC Scanner screen open on S3
    ICM_UIBUS_OVR_TECH2_MODAL   = (1U << 5), // Tech 2 confirm/reboot modal active on S3
    ICM_UIBUS_OVR_FLASHER_SCR   = (1U << 6)  // Flasher progress screen open on S3
};

enum IcmT8LiveFlags : uint8_t {
    ICM_T8_LIVE_IGN_VALID   = (1U << 0),
    ICM_T8_LIVE_IGN_OBD_FB  = (1U << 1), // 1 = OBD Mode 01 PID 0x0E fallback, 0 = $23 SRAM
    ICM_T8_LIVE_KNK_VALID   = (1U << 2),
    ICM_T8_LIVE_KNK_UNCFG   = (1U << 3), // T8_ADDR_KNKDET_CNT == 0x00000000
    ICM_T8_LIVE_MIS_VALID   = (1U << 4),
    ICM_T8_LIVE_MIS_UNCFG   = (1U << 5), // T8_ADDR_MISSF_CNT == 0x00000000
    ICM_T8_LIVE_POLL_ACTIVE = (1U << 6),
    ICM_T8_LIVE_POLL_ERR    = (1U << 7)  // Timeout streak or NRC error reported
};

enum IcmDashFbBits {
    ICM_DFB_ESP_210_OFF    = (1U << 0), // I-Bus 0x210 b0[6:5] == 1 (vehicle confirmed ESP/TCS OFF)
    ICM_DFB_ESP_210_FAULT  = (1U << 1), // I-Bus 0x210 b0[6:5] == 2 (vehicle ESP/TCS fault)
    ICM_DFB_SVC_REQ_ACTIVE = (1U << 2), // I-Bus 0x310 b0[0] service reset request active
    ICM_DFB_SVC_DUE_440    = (1U << 3), // I-Bus 0x440 b1[3] Time for Service active
    ICM_DFB_UNIT_IMPERIAL  = (1U << 4), // Active I-Bus 0x310 b0[5:4] == 0x20 (US/Imperial)
    ICM_DFB_LOCK_DRV_FIRST = (1U << 5), // Active I-Bus 0x310 b6[7:4] == 0x10 (Driver 1st)
    ICM_DFB_MORE_AUX_ON    = (1U << 6), // Active I-Bus 0x310 b5[5] latched aux switch ON
    ICM_DFB_DOORS_LOCKED   = (1U << 7)  // I-Bus 0x320 b0[1:0] != 0 (DDM/CIM central lock state)
};

enum IcmSpecialFlags {
    ICM_SPEC_COMFORT_BLINKERS   = (1U << 0),
    ICM_SPEC_EXTRA_MASTER       = (1U << 1),
    ICM_SPEC_EXTRA_FRONT_FOG    = (1U << 2),
    ICM_SPEC_EXTRA_REAR_FOG     = (1U << 3),
    ICM_SPEC_EXTRA_REAR_BRAKE   = (1U << 4),
    ICM_SPEC_EXTRA_REAR_REVERSE = (1U << 5),
    ICM_SPEC_CHMSL_3BLINK       = (1U << 6),
    ICM_SPEC_PUSH_START         = (1U << 7)
};

enum IcmCrankAction {
    ICM_CRANK_STOP = 0x00,
    ICM_CRANK_HOLD = 0x01
};

enum IcmCrankStatusBits {
    ICM_CRANK_ST_ACTIVE   = (1U << 0), // Starter cranking currently active on C6_1
    ICM_CRANK_ST_COOLDOWN = (1U << 1), // In post-timeout/post-cutoff cooldown
    ICM_CRANK_ST_IMMO_RDY = (1U << 2), // T8 0x480 challenge captured / 0x488 cipher ready
    ICM_CRANK_ST_SEEN_110 = (1U << 3)  // Live P-Bus 0x110 RPM frame recently valid
};

enum IcmPingNodeFlags {
    ICM_PING_FLG_AUTH_OK      = (1U << 0), // C6_2: married_ | C6_1: 5/5 KEEYSEED self-test
    ICM_PING_FLG_PERIPH_OK    = (1U << 1), // C6_2: rtcStat==2 | C6_1: hpdOk
    ICM_PING_FLG_TRICKLE_ZERO = (1U << 2), // C6_2: live I2C read DS1339 REG_TRICKLE == 0x00
    ICM_PING_FLG_VIN_MATCH    = (1U << 3), // C6_2: 17-char VIN matches USER_VEHICLE_VIN
    ICM_PING_FLG_BUS_OK       = (1U << 4)  // TWAI bus healthy
};

// =============================================================================
// 3. MESSAGE TYPE REGISTRY
// =============================================================================
enum IcmMsgType {
    // System & Link Management (0x01 - 0x0F)
    ICM_MSG_HEARTBEAT        = 0x01, // IcmHeartbeatPayload
    ICM_MSG_ACK              = 0x02, // IcmAckPayload
    ICM_MSG_LOG_FLUSH        = 0x03, // IcmLogFlushPayload
    ICM_MSG_POWER_STATE      = 0x04, // IcmPowerStatePayload
    ICM_MSG_PING_REQ         = 0x05, // IcmPingReqPayload
    ICM_MSG_PING_RESP        = 0x06, // IcmPingRespPayload
    ICM_MSG_SYNTH_BURST_CTRL = 0x07, // IcmSynthBurstCtrlPayload
    ICM_MSG_UI_BUS_MODE      = 0x08, // IcmUiBusModePayload (S3 -> Broadcast: zero-bog P-Bus summary & Card-7 poll gate)
    ICM_MSG_BUS_DIAG         = 0x09, // IcmBusDiagPayload (0-byte S3 poll req -> 32-byte C6_2/C6_1 diag response)

    // CAN Bus Streaming, Batch Logging & SLCan (0x10 - 0x1F)
    ICM_MSG_CAN_FRAME        = 0x10, // IcmCanFramePayload (TX inject or single RX)
    ICM_MSG_CAN_LOG_BATCH    = 0x11, // IcmCanLogBatchPayload (up to 12 packed frames)
    ICM_MSG_SLCAN_CTRL       = 0x12, // IcmSlcanCtrlPayload
    ICM_MSG_CAN_TX_ACK       = 0x13, // IcmCanTxAckPayload (C6_1/C6_2 -> S3 Tech 2 CANdi TX completion)
// <FLASHER_PROTO_ENUM>
    ICM_MSG_CAN_BITRATE      = 0x14, // IcmCanBitratePayload (S3 -> C6 set/restore TWAI bitrate; C6 -> S3 reply)
// </FLASHER_PROTO_ENUM>

    // SID-HPD 115.2k UART Display Bridge (0x20 - 0x2F)
    ICM_MSG_HPD_RAW          = 0x20, // IcmHpdRawPayload
    ICM_MSG_HPD_TEXT         = 0x21, // IcmHpdTextPayload
    ICM_MSG_HPD_ICON_BRT     = 0x22, // IcmHpdIconBrtPayload
    ICM_MSG_HPD_STATUS       = 0x23, // IcmHpdStatusPayload
    ICM_MSG_SID_CTRL         = 0x24, // IcmSidCtrlPayload (state, brightness, 64x64 icon/doors, page)
    ICM_MSG_SID_CELL         = 0x25, // IcmSidCellPayload (dirty stock HPD subregion text cell)
    ICM_MSG_SID_FB_DIRTY     = 0x26, // IcmSidFbDirtyPayload (1..2 dirty 64x8 monochrome tiles)

    // DS1339 RTC & BCM Master Clock / Tech 2 Marriage Sync (0x30 - 0x3F)
    ICM_MSG_RTC_STATUS       = 0x30, // IcmRtcStatusPayload
    ICM_MSG_RTC_SET          = 0x31, // IcmRtcSetPayload
    ICM_MSG_MARRIAGE_SYNC    = 0x3A, // IcmMarriageSyncPayload (C6_2 <-> C6_1 <-> S3)

    // Live Telemetry Snapshots & Coordinated Bus Sleep (0x40 - 0x4F)
    ICM_MSG_TELEM_PBUS       = 0x40, // IcmTelemPbusPayload (Node 1 -> Node 2 / S3)
    ICM_MSG_TELEM_FULL       = 0x41, // IcmTelemFullPayload (Node 2 -> S3)
    ICM_MSG_TELEM_T8_LIVE    = 0x42, // IcmTelemT8LivePayload (Node 1 -> S3 via Node 2, Card 7 active ONLY)
    ICM_MSG_SYS_SLEEP        = 0x45, // IcmSysSleepPayload (coordinated 3-MCU CAN/UART low-power sleep & wake)

    // Virtual ICM2 Dash Buttons, Customizations, Windows, Chimes & Milestone 3 Special (0x50 - 0x5F)
    ICM_MSG_ICM2_BUTTON      = 0x50, // IcmDashButtonPayload
    ICM_MSG_ICM2_CUSTOM_310  = 0x51, // IcmCustom310Payload
    ICM_MSG_WINDOW_CTRL      = 0x52, // IcmWindowCtrlPayload
    ICM_MSG_CHIME_EVENT      = 0x53, // IcmChimePayload
    ICM_MSG_SPECIAL_CFG      = 0x54, // IcmSpecialCfgPayload (S3 -> C6_2 + C6_1 boot/change sync)
    ICM_MSG_CRANK_CMD        = 0x55, // IcmCrankCmdPayload (S3 -> C6_1 press-and-hold crank)

    // QuickDtc Diagnostics, Immobilizer & Virtual O-Bus Events (0x60 - 0x6F)
    ICM_MSG_DIAG_CMD         = 0x60, // IcmDiagCmdPayload
    ICM_MSG_DIAG_DTC         = 0x61, // IcmDiagDtcPayload
    ICM_MSG_DIAG_DONE        = 0x62, // IcmDiagDonePayload
    ICM_MSG_VIN              = 0x63, // IcmVinPayload
    ICM_MSG_IMMO_LOG         = 0x64, // IcmImmoLogPayload
    ICM_MSG_OBUS_EVENT       = 0x65  // IcmObusEventPayload
};

// =============================================================================
// 4. PACKED PAYLOAD DEFINITIONS (LITTLE-ENDIAN ON WIRE, 1-BYTE PACKED)
// =============================================================================
#pragma pack(push, 1)

typedef struct {
    uint8_t ver_flags;   // [7:4] ICM_PROTO_VERSION, [3:0] IcmPktFlags
    uint8_t msg_type;    // enum IcmMsgType
    uint8_t src_node;    // enum IcmNodeId
    uint8_t dst_node;    // enum IcmNodeId
    uint8_t seq;         // Per-source rolling 8-bit sequence number
    uint8_t payload_len; // 0 .. ICM_MAX_PAYLOAD_LEN
} IcmPacketHeader;

// --- 0x01: Node Heartbeat & Health Counters ---
typedef struct {
    uint32_t uptime_ms;
    uint8_t  status_flags; // bit0=bus_ok, bit1=peer_ok, bit2=rtc_ok/hpd_ok, bit3=bus_off
    uint32_t rx_frames;
    uint32_t tx_frames;
    uint32_t can_drops;
    uint32_t uart_drops;
    uint16_t crc_errors;
    uint8_t  twai_tx_err;
    uint8_t  twai_rx_err;
    uint8_t  link_flags;   // enum IcmHbLinkFlags (C6 CAN nodes set ICM_HB_LINK_VALID; S3/tool leave 0)
} IcmHeartbeatPayload;

// --- 0x02: Link ACK / NAK ---
typedef struct {
    uint8_t acked_seq;
    uint8_t acked_type;
    uint8_t status; // 0=OK, 1=CRC_ERR, 2=BUSY, 3=UNSUPPORTED, 4=REJECTED
} IcmAckPayload;

// --- 0x03: Immediate SD Flush Trigger ---
typedef struct {
    uint8_t reason;   // 1=key_transition, 2=rpm_zero, 3=dtc_done, 4=manual
    uint8_t reserved;
} IcmLogFlushPayload;

// --- 0x04: Vehicle Power State & 8-Second Sleep Gate ---
typedef struct {
    uint8_t power_mode;     // enum IcmPowerMode
    uint8_t key_060[3];     // Raw I-Bus 0x060 bytes
    uint8_t ism_090;        // Raw I-Bus 0x090 byte
    uint8_t ign_140;        // Raw I-Bus 0x140 b0
    uint8_t key_out_rem_sec;
    uint8_t flags;          // enum IcmPowerFlags
} IcmPowerStatePayload;

// --- 0x05: Bench Selftest Ping Request ---
typedef struct {
    uint32_t ping_seq;
    uint32_t tx_us;
} IcmPingReqPayload;

// --- 0x06: Bench Selftest Ping Response ---
typedef struct {
    uint32_t ping_seq;
    uint32_t echo_tx_us;
    uint32_t uart_baud;
    uint8_t  node_flags;      // enum IcmPingNodeFlags
    uint8_t  rtc_trickle_reg; // Live DS1339 REG_TRICKLE (0x10) value on C6_2
    uint16_t crc_errors;
    uint32_t uart_drops;
} IcmPingRespPayload;

// --- 0x07: Synthetic UART/SD Burst Test Control (S3 -> C6_1, zero CAN TX) ---
typedef struct {
    uint8_t  enable;           // 1=start synthetic burst, 0=stop
    uint8_t  frames_per_batch; // 1..12 (default 12)
    uint16_t interval_ms;      // e.g. 20 ms (~600 fps)
    uint16_t duration_ms;      // hard auto-stop deadline (e.g. 5000 ms)
    uint16_t magic;            // 0x5354 ("ST")
} IcmSynthBurstCtrlPayload;

// --- 0x08: S3 -> C6_1/C6_2 UI Bus & Card-7 Polling Gate ---
typedef struct {
    uint8_t mode_flags;  // enum IcmUiBusModeFlags
    uint8_t active_card; // 0..6 on Main Menu, 0xFF on submenus
    uint8_t active_scr;
    uint8_t seq;
} IcmUiBusModePayload;

// --- 0x09: Compact Bus & Transceiver Diagnostic Snapshot (C6_2 / C6_1 -> S3) ---
typedef struct {
    uint8_t  twai_state;      // 0=STOPPED, 1=RUNNING, 2=BUS_OFF, 3=RECOVERING, 0xFF=UNINIT
    uint8_t  th8056_mode;     // C6_2: bit0=M0, bit1=M1 (0=SLEEP 0/0, 2=HVWU 0/1, 3=NORMAL 1/1); C6_1: 0
    uint8_t  tec;             // TWAI TX error counter (clamped 0..255)
    uint8_t  rec;             // TWAI RX error counter (clamped 0..255)
    uint32_t bus_err;         // TWAI bus_error_count
    uint32_t can_rx_frames;   // Valid standard 11-bit CAN RX frames
    uint32_t can_tx_frames;   // Transmitted CAN frames
    uint16_t last_rx_ids[4];  // Most recent 4 RX CAN IDs ([0]=newest..[3]=4th, 0xFFFF=none)
    uint32_t hpd_tx_frames;   // C6_1: SID-HPD UART1 TX frames
    uint32_t hpd_rx_frames;   // C6_1: SID-HPD UART1 RX valid reply frames
} IcmBusDiagPayload;

// --- 0x10: Single CAN Frame (TX Injection or Unbatched RX) ---
typedef struct {
    uint8_t  bus_id;      // ICM_BUS_PBUS or ICM_BUS_IBUS
    uint8_t  frame_flags; // enum IcmCanFrameFlags
    uint16_t can_id;      // 11-bit standard CAN ID
    uint32_t ts_ms;       // Source node millis() timestamp
    uint8_t  dlc;         // 0..8
    uint8_t  data[8];
} IcmCanFramePayload;

// --- 0x11: Packed CAN Record + Batched Logger Stream (Up to 12 frames/packet) ---
typedef struct {
    uint16_t dt_ms;        // Delta ms from IcmCanLogBatchPayload.base_ts_ms (clamped 0xFFFF)
    uint16_t id_dlc_flags; // [10:0]=can_id, [14:11]=dlc(0..8), [15]=SELF_TX
    uint8_t  data[8];
} IcmPackedCanRecord;

#define ICM_PACK_CAN_META(id, dlc, self_tx) \
    ((uint16_t)(((uint16_t)(id) & 0x07FFU) | (((uint16_t)(dlc) & 0x0FU) << 11) | ((self_tx) ? 0x8000U : 0U)))
#define ICM_UNPACK_CAN_ID(meta)   ((uint16_t)((meta) & 0x07FFU))
#define ICM_UNPACK_CAN_DLC(meta)  ((uint8_t)(((meta) >> 11) & 0x0FU))
#define ICM_UNPACK_SELF_TX(meta)  (((meta) & 0x8000U) != 0U)

#define ICM_CAN_BATCH_MAX_RECORDS 12U
typedef struct {
    uint8_t            bus_id;     // ICM_BUS_PBUS or ICM_BUS_IBUS
    uint8_t            count;      // 1 .. ICM_CAN_BATCH_MAX_RECORDS
    uint32_t           base_ts_ms; // Base millis() for records[0..count-1]
    IcmPackedCanRecord records[ICM_CAN_BATCH_MAX_RECORDS]; // Variable wire len: 6 + count * 12 bytes
} IcmCanLogBatchPayload;

// --- 0x12: USB Lawicel SLCan Mode Control ---
typedef struct {
    uint8_t open;       // 1=SLCan active, 0=closed
    uint8_t bus_id;     // ICM_BUS_PBUS or ICM_BUS_IBUS
    uint8_t timestamps; // 1=append 16-bit ms timestamps
} IcmSlcanCtrlPayload;

// --- 0x13: Ticketed CAN TX Completion Confirmation (C6_1/C6_2 -> S3 Tech 2 CANdi) ---
typedef struct {
    uint8_t  bus_id;   // ICM_BUS_PBUS or ICM_BUS_IBUS
    uint8_t  tx_ok;    // 1 = TWAI accepted/transmitted, 0 = failed/bus-off
    uint16_t can_id;   // Echoed 11-bit CAN ID
    uint32_t ticket;   // Echoed ticket from IcmCanFramePayload.ts_ms
} IcmCanTxAckPayload;

// <FLASHER_PROTO_STRUCT>
// --- 0x14: SD Flasher CAN Bitrate Switch (S3 -> C6 request, C6 -> S3 reply) ---
// Used by the S3 /FLASHER/ engine for GMLAN high-speed programming (e.g. SWCAN 33.333k <-> 83.333k).
// Safety: a C6 automatically restores its nominal bitrate when Flash-Safe mode ends (heartbeat lease
// expiry / S3 reset), so a crashed session can never leave the vehicle bus at the wrong rate.
enum IcmCanBitrateAction : uint8_t {
    ICM_BITRATE_ACT_SET     = 0x00, // Switch to 'bitrate' (requires Flash-Safe mode active)
    ICM_BITRATE_ACT_RESTORE = 0x01, // Restore the node's nominal bus bitrate
    ICM_BITRATE_ACT_REPLY   = 0x80  // C6 -> S3 confirmation ('status' + active 'bitrate')
};
enum IcmCanBitrateStatus : uint8_t {
    ICM_BITRATE_ST_OK          = 0x00,
    ICM_BITRATE_ST_UNSUPPORTED = 0x01, // No exact TWAI timing for the requested rate
    ICM_BITRATE_ST_TWAI_ERR    = 0x02, // Driver reinstall failed (nominal restored if possible)
    ICM_BITRATE_ST_NOT_SAFE    = 0x03  // Rejected: Flash-Safe mode not active
};
typedef struct {
    uint8_t  bus_id;   // ICM_BUS_PBUS or ICM_BUS_IBUS
    uint8_t  action;   // enum IcmCanBitrateAction
    uint8_t  status;   // enum IcmCanBitrateStatus (reply only)
    uint8_t  seq;      // Echoed in reply
    uint32_t bitrate;  // Requested (SET) / active (REPLY) bitrate in bps
    uint32_t reserved;
} IcmCanBitratePayload;
// </FLASHER_PROTO_STRUCT>
// --- 0x20: Raw SID-HPD Frame Tunnel ---
typedef struct {
    uint8_t dir;     // 0=ICM2->SID, 1=SID->ICM2
    uint8_t len;     // 1..64
    uint8_t raw[64]; // [DLC][Opcode][Args...][Checksum] or ACK/NAK
} IcmHpdRawPayload;

// --- 0x21: High-Level SID-HPD Text Region Command ---
// Region 0x01 = 384x64 green dot-matrix; Region 0x02 = 64x64 orange icon zone (ICON_X = 72)
typedef struct {
    uint8_t  region_id; // 0x01 = Green 384x64 text, 0x02 = Amber 64x64 icons
    uint8_t  sub_id_hi; // e.g. 0x02
    uint8_t  sub_id_lo; // e.g. 0xD1..0xD6
    uint16_t x_pos;
    uint8_t  y_pos;
    uint8_t  width;
    uint8_t  font;     // 0x00=Small, 0x01=Med (p-bus.ino), 0x02=Large (p-bus.ino), 0x04/0x14=Time
    uint8_t  style;    // Bitmask: 0x10=Right, 0x20=Blink, 0x40=Inv, 0x80=Underline
    uint8_t  visible;  // 0x00/0x01/0x03=Hidden, 0x02/0x08=VIS_NORMAL
    char     text[36]; // Null-terminated ASCII text
} IcmHpdTextPayload;

// --- 0x22: SID-HPD Icon & Backlight Control ---
typedef struct {
    uint8_t icon_id;     // Decimal 65..169 (e.g. 78=Car, 79..83=Doors/Boot, 88=Turtle; 0=ignore)
    uint8_t icon_state;  // 0=hide, 1=solid, 2=blink
    uint8_t green_brt;   // 0x00..0x79 (SID_HPD_BRT_GREEN_MAX; scaled from 0..255)
    uint8_t amber_brt;   // 0x00..0x79 (SID_HPD_BRT_ORANGE_MAX)
    uint8_t night_panel; // 0/1
    uint8_t display_off; // 1 sends 0xC0 standby
} IcmHpdIconBrtPayload;

// --- 0x23: SID-HPD Link Status ---
typedef struct {
    uint8_t link_ok;
    uint8_t wake_5v_on;
    uint8_t active_mode;    // 0=Unknown, 1=AUX, 2=FM1, 3=FM2, 4=AM, 5=CD, 6=CDC
    uint8_t last_reply_cmd; // 0xFF=OK, 0xFE=ERR, 0x1C=ACK, 0x1B=NAK
    uint8_t last_err_code;
    uint8_t tx_retries;
} IcmHpdStatusPayload;

// --- 0x24: SID-HPD Master Control, Brightness & 64x64 Orange Icon State ---
typedef struct {
    uint8_t  mode_flags;     // enum IcmSidCtrlFlags
    uint8_t  green_brt;      // 0x00..0x79 (SID_HPD_BRT_GREEN_MAX)
    uint8_t  orange_brt;     // 0x00..0x79 (SID_HPD_BRT_ORANGE_MAX)
    uint8_t  icon_id;        // enum SidHpdIconId (0=clear, 65..169)
    uint8_t  icon_style;     // 0=off, 1=solid, 2=blink (0x20)
    uint8_t  door_mask;      // bits 0..4: FL, FR, RL, RR, Boot
    uint8_t  active_page;    // enum IcmSidPageId
    uint8_t  warn_queue_cnt; // Active unacknowledged Check Control count
    uint16_t frame_gen;      // Incremented on layout/screen state change
} IcmSidCtrlPayload;

// --- 0x25: SID-HPD Dirty Subregion Text Cell (384x64 Region 0x01) ---
typedef struct {
    uint8_t  layout_id;   // Changes force 0x60 clear + 0x10 makeText rebuild
    uint8_t  slot_idx;    // 0..11 logical slot -> sub_id_lo = 0xD0 + slot_idx
    uint16_t x_pos;       // 0..383
    uint8_t  y_pos;       // 0..63
    uint8_t  width;       // Pixel width (0..255; >=255 clamped)
    uint8_t  font;        // 0x00..0x04 (+ 0x10 right-align)
    uint8_t  style;       // 0x00/0x10/0x20/0x40/0x80
    uint8_t  visible;     // 0x08=VIS_NORMAL, 0x01=HIDE
    uint8_t  commit_draw; // 1=issue 0x70 drawRegion(0x01, 0x01) after this cell
    char     text[32];    // Null-terminated Latin-1 / ASCII text
} IcmSidCellPayload;

// --- 0x26: SID-HPD Dirty 64x8 Monochrome Tile Batch (384x64 Green / 64x64 Orange) ---
// Green panel = 6 cols x 8 rows = 48 tiles (tile_idx 0..47: ty=idx/6, tx=idx%6)
// Orange panel = 1 col x 8 rows = 8 tiles (tile_idx 0..7: ty=idx, tx=0)
#define ICM_SID_TILE_BATCH_MAX 2U
typedef struct {
    uint8_t panel;    // 0x01=Green 384x64, 0x02=Orange 64x64
    uint8_t tile_idx; // 0..47 (Green) or 0..7 (Orange)
    uint8_t bits[64]; // 8 bytes/row x 8 rows (MSB = leftmost px)
} IcmSidTile64;

typedef struct {
    uint8_t      tile_count; // 1..ICM_SID_TILE_BATCH_MAX
    uint8_t      flags;      // bit0=commit_draw
    IcmSidTile64 tiles[ICM_SID_TILE_BATCH_MAX]; // Variable wire len: 2 + tile_count * 66 B
} IcmSidFbDirtyPayload;

// --- 0x30: DS1339 RTC Status ---
typedef struct {
    uint16_t year;
    uint8_t  month;
    uint8_t  day;
    uint8_t  dow;
    uint8_t  hour;
    uint8_t  minute;
    uint8_t  second;
    uint8_t  rtc_stat;      // 0=ERR, 1=OSF/NeedsSet, 2=OK
    uint8_t  bcm_520_valid; // 1 if BCM 0x520 b5[7]==0
} IcmRtcStatusPayload;

// --- 0x31: Set DS1339 RTC & Optionally Sync BCM via 0x670 ---
typedef struct {
    uint16_t year;
    uint8_t  month;
    uint8_t  day;
    uint8_t  hour;
    uint8_t  minute;
    uint8_t  second;
    uint8_t  sync_bcm_0x670; // 1=transmit I-Bus 0x670 clock-write frame to BCM
} IcmRtcSetPayload;

// --- 0x3A: Cross-MCU Virginized/Married & VIN State Sync (C6_2 <-> C6_1 <-> S3) ---
typedef enum : uint8_t {
    ICM_MAR_ACT_STATUS        = 0x00, // Broadcast current marriage + VIN state (C6_2 -> S3 & C6_1)
    ICM_MAR_ACT_ARM_LEARN     = 0x01, // Tech 2 unlocked $27 / wrote $3B 5A/5B / $AE on C6_1 -> arm 0x040 learn on C6_2
    ICM_MAR_ACT_VIRGINIZE     = 0x02, // Manual UI "Virginize ICM2" or Tech 2 divorce -> reset to virgin & save NVS
    ICM_MAR_ACT_SET_VIN       = 0x03, // Tech 2 $3B 90 wrote new 17-char VIN on C6_1 -> persist on C6_2 & S3
    ICM_MAR_ACT_PROPOSE_CODES = 0x04, // Tech 2 wrote non-zero $3B 5A/5B/5F security bytes -> propose code_a/code_b & arm learn
    ICM_MAR_ACT_FAKE_CODES    = 0x05  // C6_2 -> C6_1 RAM sync of sniffed ON-FAKE marriage codes (never touches Virgin/Tech2 NVS)
} IcmMarriageSyncAction;

typedef struct {
    uint8_t  action;   // enum IcmMarriageSyncAction
    uint8_t  married;  // 0 = Virgin (0x02), 1 = Married (0x01)
    uint16_t code_a;   // 16-bit Secret Marriage Code A (from 0x040 b0==0x03)
    uint16_t code_b;   // 16-bit Vehicle ID Code B (from 0x040 b0==0x00)
    char     vin[18];  // Null-terminated 17-char VIN
} IcmMarriageSyncPayload;

// --- 0x40: P-Bus Telemetry Snapshot (Node 1 -> Node 2 / S3) ---
typedef struct {
    uint8_t  pbus_ok;
    uint8_t  mil_on;
    uint8_t  gear_prndm;     // From TCM 0x320
    uint8_t  pbus_dtc_count;
    uint16_t rpm;            // From T8 0x110
    uint16_t speed_kph10;    // 0.1 km/h from ESP 0x280
    uint8_t  boost_pct;      // Derived from live boost_psi_x10
    uint8_t  throttle_pct;   // From T8 0x110 / 0x120
    int16_t  coolant_c;      // From T8 0x510 (b1 - 40)
    int16_t  atf_c;          // From TCM 0x518 (b1 - 40)
    uint8_t  fuel_raw_300;   // From T8 0x300 b6
    uint8_t  esp_flags;      // From ESP 0x380
    uint32_t pbus_drops;
    int16_t  boost_psi_x10;  // Signed 0.1 PSI gauge boost relative to baro (OBD 0x0B or 0x301 b1)
    uint8_t  crank_status;   // enum IcmCrankStatusBits
    int16_t  iat_c;          // -99 if invalid (passively snooped P-Bus IAT)
    uint8_t  ext_flags;      // enum IcmExtTelemFlags
    uint8_t  trans_warn;     // P-Bus 0x320 b3[0] transmission warning
} IcmTelemPbusPayload;

// --- 0x41: Unified UI Telemetry Snapshot (Node 2 -> S3) ---
typedef struct {
    uint8_t  c6_1_link_ok;
    uint8_t  pbus_ok;
    uint8_t  ibus_ok;
    uint8_t  dash_fb_flags;   // enum IcmDashFbBits
    uint16_t rpm;
    uint16_t speed_kph10;     // 0.1 km/h
    int16_t  coolant_c;       // -99 if invalid
    int16_t  ambient_c;       // -99 if invalid
    int16_t  atf_c;           // -99 if invalid
    int8_t   rem_fuel_pct;    // -1 if invalid
    uint32_t used_fuel_ml;
    uint8_t  boost_pct;       // 0..100
    uint8_t  door_mask;       // bits 0..4: FL, FR, RL, RR, Trunk (LHD/RHD adjusted)
    uint8_t  gear_prndm;
    uint8_t  inst_brt;        // 0..255
    uint16_t rtc_year;
    uint8_t  rtc_month;
    uint8_t  rtc_day;
    int8_t   rtc_hour;        // -1 if invalid
    int8_t   rtc_min;         // -1 if invalid
    int8_t   rtc_sec;         // -1 if invalid
    uint8_t  rtc_stat;        // 0=ERR, 1=SET, 2=OK
    uint16_t ign_060_word;    // (b0 << 8) | b1
    uint8_t  ign_140_byte;
    uint16_t battery_mv;      // Scaled from 0x060 b2
    uint8_t  key_out_rem_sec; // 0..30
    uint8_t  dtc_count;
    uint16_t status_bits;     // enum IcmTelemStatusBits
    uint32_t total_drops;
    int16_t  boost_psi_x10;   // Signed 0.1 PSI gauge boost relative to barometric pressure
    uint8_t  crank_status;    // enum IcmCrankStatusBits (forwarded from Node 1)
    int16_t  iat_c;           // -99 if invalid
    uint8_t  ext_flags;       // enum IcmExtTelemFlags
    uint16_t telltale_bits;   // enum IcmTelltaleBits (passive I-Bus/P-Bus warning cluster)
} IcmTelemFullPayload;

// --- 0x42: Card-7-Only Trionic 8 Live Tuning Telemetry (Node 1 -> S3 via Node 2) ---
typedef struct {
    uint8_t  flags;          // enum IcmT8LiveFlags
    uint8_t  last_nrc;       // 0x00=timeout/none, else GMLAN 0x7F NRC
    int16_t  ign_deg_x10;    // Signed 0.1 deg (IgnProt.fi_Offset or OBD 01 0E)
    uint16_t knk_cnt[4];     // KnkDet.Cnt Cyl 1..4
    uint16_t missf_cnt[4];   // Missf.Cnt Cyl 1..4
    uint16_t err_seq;        // Incremented on each new poll timeout streak / NRC event
} IcmTelemT8LivePayload;

// --- 0x45: Coordinated 3-MCU Low-Power Bus/UART Sleep & Wake Notification ---
enum IcmSysSleepAction : uint8_t {
    ICM_SYS_WAKE        = 0x00, // External CAN RX or user touch/tool wake -> resume UART & normal transceiver mode
    ICM_SYS_ENTER_SLEEP = 0x01, // Both buses silent >= 10s -> TH8056 0/0 sleep + silence periodic UART chatter
    ICM_SYS_PBUS_QUIET  = 0x02  // Node 1 -> Node 2: P-Bus has had zero external RX frames for >= 10s
};

typedef struct {
    uint8_t  action;      // enum IcmSysSleepAction
    uint8_t  wake_source; // enum IcmBusId (ICM_BUS_IBUS, ICM_BUS_PBUS, or ICM_BUS_NONE = S3 touch/tool)
    uint16_t flags;       // Reserved (0)
} IcmSysSleepPayload;

// --- 0x50: Virtual ICM2 Dash Button Action ---
typedef struct {
    uint8_t  button_id;     // enum IcmDashButtonId
    uint8_t  action;        // enum IcmDashButtonAction
    uint16_t pulse_ms;      // Hold duration for MOMENTARY_PULSE
    uint8_t  manual_dimmer; // 0..255 override when button_id==NIGHT_PANEL or dimmer adjust
} IcmDashButtonPayload;

// --- 0x51: ICM2 0x310 Vehicle Customizations Payload ---
typedef struct {
    uint8_t unit_cfg;       // 0x10=Metric, 0x20=Imperial/US
    uint8_t door_lock_mask; // 0x310 b6[7:4]
    uint8_t frame_0x310[8]; // Complete desired 0x310 customization image
} IcmCustom310Payload;

// --- 0x52: Window Control ($AE DeviceControl) ---
typedef struct {
    uint8_t  door_node;   // enum IcmWindowDoorNode
    uint8_t  dir;         // enum IcmWindowDir
    uint16_t hold_ttl_ms; // Safety auto-release timeout (e.g. 250 ms)
} IcmWindowCtrlPayload;

// --- 0x53: O-Bus Chime / Blinker Click Event ---
typedef struct {
    uint8_t  chime_type;     // enum IcmChimeType
    uint16_t on_duration_ms; // Duration for click/beep
    uint8_t  param_b1;
    uint8_t  param_b2;
} IcmChimePayload;

// --- 0x54: Milestone 3 SPECIAL Feature Config & Car-Safe DEBUG Bus Mode Sync (S3 -> C6_2 + C6_1) ---
typedef enum : uint8_t {
    ICM_DBG_OFF        = 0x00, // Full 1:1 Virginized/Tech2-Marriable ICM2 Clone + Full Virtual O-Bus
    ICM_DBG_ON_PASSIVE = 0x01, // DEFAULT: Passive listen (gauges/SID/DTCs) + explicit user Window/QuickDtc controls ONLY
    ICM_DBG_ON_ESP_BTN = 0x02, // Passive + exact factory SIDC controller broadcasts (0x627, 0x310, 0x460, 0x740)
    ICM_DBG_ON_FAKE    = 0x03, // Fake Married Original ICM2 + Auto CIM 0x040->0x045 Key + Full Virtual O-Bus
    ICM_DBG_MODE_MAX   = 0x03
} IcmDebugBusMode;

typedef enum : uint8_t {
    ICM_BUSTX_VIRTUAL_OBUS    = (1U << 0), // 0x251..0x25A & 0x247 Virtual O-Bus / ICM2 diag responder (default OFF)
    ICM_BUSTX_MARRIAGE_045    = (1U << 1), // 0x040 -> 0x045 Infotainment marriage responder (default OFF)
    ICM_BUSTX_ICM2_PERIODIC   = (1U << 2), // 0x310/0x460/0x627/0x740/0x135 + auto 0x670 BCM sync (default OFF)
    ICM_BUSTX_HV_WAKE_100     = (1U << 3), // TH8056 12V HV Wake-Up pulse + 0x100 frame (default OFF)
    ICM_BUSTX_T8_CARD7_POLL   = (1U << 4), // P-Bus 0x7E0 Card-7 T8 polling (default OFF)
    ICM_BUSTX_ESP_BTN_PASSIVE = (1U << 5), // On-demand PASSIVE momentary 0x310 b1[0] ESP pulse (default ON in NVS)
    ICM_BUSTX_BLINKERS_MASTER = (1U << 6), // Master Blinkers enable (PASSIVE & ACTIVE RMW blinkers)
    ICM_BUSTX_CFG_VALID       = (1U << 7)  // Marks debug_mode + bus_tx_flags valid in IcmSpecialCfgPayload
} IcmBusTxCfgFlags;

// Packed blinker option bitfields inside IcmSpecialCfgPayload::blink_count (consumed by C6_2 only;
// sizeof(IcmSpecialCfgPayload) == 5 preserved 1:1 so C6_1 wire format is untouched):
//   bits [1:0] : Comfort flash count when ICM_SPEC_COMFORT_BLINKERS=1 (0 or 3 => 3, 1 => 4, 2 => 5)
//   bits [3:2] : Stalk tap window (0 => Normal 350ms, 1 => Short 250ms, 2 => Relaxed 450ms)
//   bit  4     : 0 => Opposite-Tap Cancel ON (default), 1 => OFF
//   bit  5     : 0 => Highway Auto +2 (>55 MPH) OFF (default), 1 => ON
//   bit  6     : 0 => Hazard / Full-Latch Abort ON (default), 1 => OFF
//   bit  7     : 0 => Front Fog Low-Speed (<25 MPH / 40.0 km/h) ON (default), 1 => OFF
#define ICM_BLINK_CNT_MASK           0x03U
#define ICM_BLINK_CNT_3              0x00U
#define ICM_BLINK_CNT_4              0x01U
#define ICM_BLINK_CNT_5              0x02U
#define ICM_BLINK_TAP_WIN_SHIFT      2U
#define ICM_BLINK_TAP_WIN_MASK       0x0CU
#define ICM_BLINK_TAP_NORMAL_350     (0U << ICM_BLINK_TAP_WIN_SHIFT)
#define ICM_BLINK_TAP_SHORT_250      (1U << ICM_BLINK_TAP_WIN_SHIFT)
#define ICM_BLINK_TAP_RELAXED_450    (2U << ICM_BLINK_TAP_WIN_SHIFT)
#define ICM_BLINK_OPT_NO_OPP_CANCEL  (1U << 4)
#define ICM_BLINK_OPT_HIGHWAY_PLUS2  (1U << 5)
#define ICM_BLINK_OPT_NO_HAZ_ABORT   (1U << 6)
#define ICM_BLINK_OPT_FOG_ALL_SPEEDS (1U << 7)

static inline uint8_t icm_default_bustx_for_debug(uint8_t dbgMode) {
    switch (dbgMode) {
        case ICM_DBG_OFF:
        case ICM_DBG_ON_FAKE:
            return static_cast<uint8_t>(ICM_BUSTX_VIRTUAL_OBUS | ICM_BUSTX_MARRIAGE_045 |
                                        ICM_BUSTX_ICM2_PERIODIC | ICM_BUSTX_HV_WAKE_100);
        case ICM_DBG_ON_ESP_BTN:
            return static_cast<uint8_t>(ICM_BUSTX_ICM2_PERIODIC);
        case ICM_DBG_ON_PASSIVE:
        default:
            return 0x00U;
    }
}

#define ICM_TWAI_DIAG_LISTEN_ONLY_BIT 0x80U

typedef struct {
    uint8_t special_flags; // enum IcmSpecialFlags (default 0x00 = all OFF)
    uint8_t cfg_seq;
    uint8_t debug_mode;    // enum IcmDebugBusMode
    uint8_t bus_tx_flags;  // enum IcmBusTxCfgFlags | ICM_BUSTX_CFG_VALID
    uint8_t blink_count;   // 0 = legacy/default (3), else 3..5 comfort turn-signal flashes
} IcmSpecialCfgPayload;

// --- 0x55: PUSH START Press-and-Hold Crank Command (S3 -> C6_1) ---
typedef struct {
    uint8_t  action;      // enum IcmCrankAction (0=STOP, 1=HOLD)
    uint8_t  hold_seq;
    uint16_t hold_ttl_ms; // Watchdog release timeout (e.g. PUSH_START_CMD_TTL_MS)
} IcmCrankCmdPayload;

// --- 0x60: QuickDtc Diagnostic Command ---
typedef struct {
    uint8_t cmd;         // enum IcmDiagCommand
    uint8_t bus_mask;    // bit0=P-Bus, bit1=I-Bus
    uint8_t status_mask; // GMLAN $A9 $81 status mask (default 0x1A)
} IcmDiagCmdPayload;

// --- 0x61: Discovered GMLAN DTC Record ---
typedef struct {
    uint8_t  bus_id;      // ICM_BUS_PBUS or ICM_BUS_IBUS
    char     ecu_tag[6];  // e.g. "ECM", "TCM", "ESP", "CIM", "BCM", "MIU"
    uint16_t req_id;      // e.g. 0x7E0, 0x241..0x25B
    uint16_t dtc_raw;
    uint8_t  failure_type;
    uint8_t  status;
} IcmDiagDtcPayload;

// --- 0x62: Diagnostic Scan / Clear Complete ---
typedef struct {
    uint8_t bus_id;
    uint8_t op_result;  // 0=OK, 1=ABORTED_RPM_GT_0, 2=TIMEOUT
    uint8_t ecus_heard;
    uint8_t dtcs_found;
    uint8_t mil_active;
    uint8_t cmd;        // ICM_DIAG_SCAN_ALL or ICM_DIAG_CLEAR_ALL
} IcmDiagDonePayload;

// --- 0x63: Vehicle Identification Number (VIN) ---
typedef struct {
    char vin[18]; // 17-char ASCII VIN + NUL
} IcmVinPayload;

// --- 0x64: Immobilizer & Security Seed/Key Log Event ---
typedef struct {
    uint8_t  event_type;      // enum IcmImmoEventType
    uint8_t  bus_id;          // ICM_BUS_PBUS or ICM_BUS_IBUS
    uint16_t can_id;          // 0x480, 0x488, 0x7E8, 0x040, 0x045
    uint8_t  sec_level;       // $27 level (e.g. 0x01) or 0xFF if N/A
    uint8_t  cipher_verified; // 1 if computed response matched bus 0x488
    uint8_t  seed_or_chal[8];
    uint8_t  key_or_resp[8];
    uint8_t  raw_can[8];
} IcmImmoLogPayload;

// --- 0x65: Virtual O-Bus (MOST25) Diagnostic Spoof Telemetry ---
// NOTE: Strictly software-emulated (NO physical MOST optical ring or audio passthrough).
typedef struct {
    uint16_t req_id;       // 0x251..0x25A
    uint16_t resp_id;      // 0x651..0x65A or 0x551..0x55A
    uint8_t  sid;          // GMLAN Service ID
    uint8_t  subfunc;      // Sub-function / DID
    uint8_t  was_rejected; // 1 if flash/write attempt was cleanly rejected
    uint8_t  nrc_code;     // e.g. 0x22, 0x33, 0x40, 0x72
} IcmObusEventPayload;

#pragma pack(pop)

// =============================================================================
// 5. COMPILE-TIME PACKING VERIFICATION (C++11+)
// =============================================================================
#ifdef __cplusplus
static_assert(sizeof(IcmPacketHeader)      == 6,   "IcmPacketHeader size mismatch");
static_assert(sizeof(IcmHeartbeatPayload)  == 26,  "IcmHeartbeatPayload size mismatch");
static_assert(sizeof(IcmAckPayload)        == 3,   "IcmAckPayload size mismatch");
static_assert(sizeof(IcmLogFlushPayload)   == 2,   "IcmLogFlushPayload size mismatch");
static_assert(sizeof(IcmPowerStatePayload) == 8,   "IcmPowerStatePayload size mismatch");
static_assert(sizeof(IcmPingReqPayload)    == 8,   "IcmPingReqPayload size mismatch");
static_assert(sizeof(IcmPingRespPayload)   == 20,  "IcmPingRespPayload size mismatch");
static_assert(sizeof(IcmSynthBurstCtrlPayload) == 8, "IcmSynthBurstCtrlPayload size mismatch");
static_assert(sizeof(IcmUiBusModePayload)  == 4,   "IcmUiBusModePayload size mismatch");
static_assert(sizeof(IcmBusDiagPayload)    == 32,  "IcmBusDiagPayload size mismatch");
static_assert(sizeof(IcmCanFramePayload)   == 17,  "IcmCanFramePayload size mismatch");
static_assert(sizeof(IcmPackedCanRecord)   == 12,  "IcmPackedCanRecord size mismatch");
static_assert(sizeof(IcmCanLogBatchPayload)== 150, "IcmCanLogBatchPayload size mismatch");
static_assert(sizeof(IcmSlcanCtrlPayload)  == 3,   "IcmSlcanCtrlPayload size mismatch");
static_assert(sizeof(IcmCanTxAckPayload)   == 8,   "IcmCanTxAckPayload size mismatch");
// <FLASHER_PROTO_ASSERT>
static_assert(sizeof(IcmCanBitratePayload) == 12,  "IcmCanBitratePayload size mismatch");
// </FLASHER_PROTO_ASSERT>
static_assert(sizeof(IcmHpdRawPayload)     == 66,  "IcmHpdRawPayload size mismatch");
static_assert(sizeof(IcmHpdTextPayload)    == 46,  "IcmHpdTextPayload size mismatch");
static_assert(sizeof(IcmHpdIconBrtPayload) == 6,   "IcmHpdIconBrtPayload size mismatch");
static_assert(sizeof(IcmHpdStatusPayload)  == 6,   "IcmHpdStatusPayload size mismatch");
static_assert(sizeof(IcmSidCtrlPayload)    == 10,  "IcmSidCtrlPayload size mismatch");
static_assert(sizeof(IcmSidCellPayload)    == 42,  "IcmSidCellPayload size mismatch");
static_assert(sizeof(IcmSidTile64)         == 66,  "IcmSidTile64 size mismatch");
static_assert(sizeof(IcmSidFbDirtyPayload) == 134, "IcmSidFbDirtyPayload size mismatch");
static_assert(sizeof(IcmRtcStatusPayload)  == 10,  "IcmRtcStatusPayload size mismatch");
static_assert(sizeof(IcmRtcSetPayload)     == 8,   "IcmRtcSetPayload size mismatch");
static_assert(sizeof(IcmMarriageSyncPayload)==24,  "IcmMarriageSyncPayload size mismatch");
static_assert(sizeof(IcmTelemPbusPayload)  == 27,  "IcmTelemPbusPayload size mismatch");
static_assert(sizeof(IcmTelemFullPayload)  == 52,  "IcmTelemFullPayload size mismatch");
static_assert(sizeof(IcmTelemT8LivePayload)== 22,  "IcmTelemT8LivePayload size mismatch");
static_assert(sizeof(IcmSysSleepPayload)   == 4,   "IcmSysSleepPayload size mismatch");
static_assert(sizeof(IcmDashButtonPayload) == 5,   "IcmDashButtonPayload size mismatch");
static_assert(sizeof(IcmCustom310Payload)  == 10,  "IcmCustom310Payload size mismatch");
static_assert(sizeof(IcmWindowCtrlPayload) == 4,   "IcmWindowCtrlPayload size mismatch");
static_assert(sizeof(IcmChimePayload)      == 5,   "IcmChimePayload size mismatch");
static_assert(sizeof(IcmSpecialCfgPayload) == 5,   "IcmSpecialCfgPayload size mismatch");
static_assert(sizeof(IcmCrankCmdPayload)   == 4,   "IcmCrankCmdPayload size mismatch");
static_assert(sizeof(IcmDiagCmdPayload)    == 3,   "IcmDiagCmdPayload size mismatch");
static_assert(sizeof(IcmDiagDtcPayload)    == 13,  "IcmDiagDtcPayload size mismatch");
static_assert(sizeof(IcmDiagDonePayload)   == 6,   "IcmDiagDonePayload size mismatch");
static_assert(sizeof(IcmVinPayload)        == 18,  "IcmVinPayload size mismatch");
static_assert(sizeof(IcmImmoLogPayload)    == 30,  "IcmImmoLogPayload size mismatch");
static_assert(sizeof(IcmObusEventPayload)  == 8,   "IcmObusEventPayload size mismatch");
#endif

// =============================================================================
// 6. INLINE TIMING, CRC-8/SAE-J1850 & COBS ENCODE/DECODE PRIMITIVES
// =============================================================================
static inline uint32_t icm_elapsed_ms(uint32_t now_ms, uint32_t ts_ms) {
    const int32_t diff = static_cast<int32_t>(now_ms - ts_ms);
    return (diff > 0) ? static_cast<uint32_t>(diff) : 0UL;
}

static inline uint8_t icm_crc8_j1850(const uint8_t* data, size_t len) {
    uint8_t crc = 0xFFU;
    for (size_t i = 0; i < len; ++i) {
        crc ^= data[i];
        for (uint8_t b = 0; b < 8U; ++b) {
            if (crc & 0x80U) {
                crc = (uint8_t)((crc << 1) ^ 0x1DU);
            } else {
                crc <<= 1;
            }
        }
    }
    return (uint8_t)(crc ^ 0xFFU);
}

// Encodes src[0..len-1] into dst (dst capacity must be >= len + (len/254) + 1).
// Does NOT append the trailing 0x00 delimiter; caller appends 0x00 on wire.
static inline size_t icm_cobs_encode(const uint8_t* src, size_t len, uint8_t* dst) {
    size_t read_idx  = 0;
    size_t write_idx = 1;
    size_t code_idx  = 0;
    uint8_t code     = 1;

    while (read_idx < len) {
        if (src[read_idx] == 0x00U) {
            dst[code_idx] = code;
            code          = 1;
            code_idx      = write_idx++;
            read_idx++;
        } else {
            dst[write_idx++] = src[read_idx++];
            code++;
            if (code == 0xFFU) {
                dst[code_idx] = code;
                code          = 1;
                code_idx      = write_idx++;
            }
        }
    }
    dst[code_idx] = code;
    return write_idx;
}

// Decodes COBS payload (excluding trailing 0x00 delimiter). Returns decoded byte count, or 0 on error.
static inline size_t icm_cobs_decode(const uint8_t* src, size_t len, uint8_t* dst, size_t max_dst) {
    if (len == 0U) return 0U;
    size_t read_idx  = 0;
    size_t write_idx = 0;

    while (read_idx < len) {
        uint8_t code = src[read_idx++];
        if (code == 0x00U) return 0U;

        for (uint8_t i = 1; i < code; ++i) {
            if (read_idx >= len || write_idx >= max_dst) return 0U;
            uint8_t byte = src[read_idx++];
            if (byte == 0x00U) return 0U;
            dst[write_idx++] = byte;
        }
        if (code < 0xFFU && read_idx < len) {
            if (write_idx >= max_dst) return 0U;
            dst[write_idx++] = 0x00U;
        }
    }
    return write_idx;
}

#endif // SAAB_ICM2_SHARED_PROTOCOL_H
