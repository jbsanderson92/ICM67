#include <Arduino.h>
#include <Preferences.h>
#include <SPI.h>
#include <driver/gpio.h>
#include <driver/uart.h>
#include <esp_attr.h>
#include <esp_heap_caps.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <math.h>
#include <string.h>

#include "../user_config.h"
#include "../shared_protocol.h"
#include "../common/icm_link.h"
#include "shared_state.h"
#include "psram_ring.h"
#include "sd_logger.h"
#include "can_log_filter.h"
#include "usb_slcan_cli.h"
#include "display_hw.h"
#include "touch_nav.h"
#include "icm2_ui.h"
#include "sid_renderer.h"
#include "dtc_decoder.h"
#include "err_notify.h"
#include "dash_can_ctrl.h"
#include "tech2_mode.h"
#include "flasher/flasher_transport.h"
#include "saab_diag/saab_diag_engine.h"
#include "boot_handoff.h"
#include "games/game_boot.h"
#include "../icm2_virtual_eeprom.h"
#include "sas_card_helper.h"
#include "sec_vault.h"
#include "icm2_coexist.h"
#include "acc_auto_mgr.h"
#include "saab_diag/saab_diag_standalone.h"
#include "led_enable_app.h"
#include "tcm_mod/tcm_mod_standalone.h"

// =============================================================================
// Honest P-Bus / I-Bus link states (replaces the static "P OK" / "I OK" desk badges).
// Fed by whichever task owns the C6 UART (normal core-0 task, SD FLASHER or SAAB DIAG shell).
// =============================================================================
namespace {
struct IcmBusLinkTrack {
    volatile uint8_t  state       = ICM_LINK_ST_NO_C6;
    volatile uint32_t lastHbMs    = 0U;
    volatile uint8_t  statusFlags = 0U;
    volatile uint8_t  linkFlags   = 0U;
    volatile uint8_t  tec         = 0U;
    volatile bool     seen        = false;
};
IcmBusLinkTrack s_linkP{};   // C6_1 (P-Bus / HPD)
IcmBusLinkTrack s_linkI{};   // C6_2 (I-Bus / RTC)
volatile bool   s_busDiagPollReq = false;

void linkRecompute(IcmBusLinkTrack& t, bool c6Online) {
    t.state = icm_compute_bus_link_state(c6Online && t.seen, t.statusFlags, t.linkFlags, t.tec);
}
} // namespace

void icmS3LinkOnHeartbeat(uint8_t srcNode, const IcmHeartbeatPayload& hb, uint8_t payloadLen, uint32_t nowMs) {
    IcmBusLinkTrack* t = (srcNode == ICM_NODE_C6_PBUS_HPD) ? &s_linkP
                       : (srcNode == ICM_NODE_C6_IBUS_RTC) ? &s_linkI : nullptr;
    if (!t) return;
    t->seen        = true;
    t->lastHbMs    = (nowMs != 0U) ? nowMs : 1U;
    t->statusFlags = hb.status_flags;
    // link_flags is the appended last byte: legacy 25-byte heartbeats report "not valid"
    t->linkFlags   = (payloadLen >= sizeof(IcmHeartbeatPayload)) ? hb.link_flags : 0U;
    t->tec         = hb.twai_tx_err;
    linkRecompute(*t, true);
}

void icmS3LinkService(uint32_t nowMs, bool c1Online, bool c2Online) {
    const bool pFresh = s_linkP.seen && (icm_elapsed_ms(nowMs, s_linkP.lastHbMs) <= VehicleStateSnapshot::ICM_NODE_LINK_TIMEOUT_MS);
    const bool iFresh = s_linkI.seen && (icm_elapsed_ms(nowMs, s_linkI.lastHbMs) <= VehicleStateSnapshot::ICM_NODE_LINK_TIMEOUT_MS);
    linkRecompute(s_linkP, c1Online && pFresh);
    linkRecompute(s_linkI, c2Online && iFresh);
}

uint8_t icmS3BusLinkState(uint8_t busId) {
    return (busId == ICM_BUS_PBUS) ? s_linkP.state : s_linkI.state;
}

void icmS3RequestBusDiagPoll() {
    s_busDiagPollReq = true;
}

// Consumed by the UART owner task: true once per UI request.
bool icmS3TakeBusDiagPollRequest() {
    const bool r = s_busDiagPollReq;
    s_busDiagPollReq = false;
    return r;
}

namespace {

IcmLinkPort          g_c6Port;
IcmRouter            g_router;
IcmRouter*           g_activeIcm2Router   = &g_router;
bool                 g_icm2ToolModeActive = false;
uint8_t              g_s3DebugMode        = DEFAULT_DEBUG_BUS_MODE;
uint8_t              g_s3BusTxFlags       = DEFAULT_BUS_TX_FLAGS;
Icm2Emulator         g_icm2;

struct CoexistTeeFrame {
    uint16_t canId;
    uint8_t  dlc;
    uint8_t  data[8];
};
portMUX_TYPE         g_coexistTeeMux  = portMUX_INITIALIZER_UNLOCKED;
CoexistTeeFrame      g_coexistTeeQ[16]{};
uint8_t              g_coexistTeeHead = 0U;
uint8_t              g_coexistTeeTail = 0U;
uint8_t              g_coexistTeeCnt  = 0U;

// ---- Role-based S3 Icm2Emulator TX gating (identical in normal, Tech 2 and FLASHER sessions) ----
// OFF / ON - Passive with a factory ICM2 still fitted: the S3 emulator must emit ZERO frames on
// 0x647/0x547 (diag responses), 0x627 (VNMF), 0x310 and 0x100 so Tech 2 talks to the real ICM2.
bool s3Icm2PassiveMode() { return g_s3DebugMode == ICM_DBG_ON_PASSIVE; }
bool s3Icm2FullClone()   { return g_s3DebugMode == ICM_DBG_OFF || g_s3DebugMode == ICM_DBG_ON_FAKE; }

void saveS3BusCfgNvs() {
    Preferences p;
    if (p.begin("icm2_s3bus", false)) {
        p.putUChar("dbg", g_s3DebugMode);
        p.putUChar("txf", g_s3BusTxFlags);
        p.end();
    }
}

// Tech 2 / standalone boots never run the ICM2 UI, so they only inherit an active UI bus mode across
// an intentional software reset; every cold boot defaults strictly to PASSIVE (zero ICM2 TX).
void loadS3BusCfgNvs() {
    g_s3DebugMode  = ICM_DBG_ON_PASSIVE;
    g_s3BusTxFlags = 0x00U;
    if (esp_reset_reason() == ESP_RST_SW) {
        Preferences p;
        if (p.begin("icm2_s3bus", true)) {
            if (p.isKey("dbg")) {
                const uint8_t dbg = p.getUChar("dbg", ICM_DBG_ON_PASSIVE);
                g_s3DebugMode  = (dbg <= ICM_DBG_MODE_MAX) ? dbg : static_cast<uint8_t>(ICM_DBG_ON_PASSIVE);
                g_s3BusTxFlags = static_cast<uint8_t>(p.getUChar("txf", icm_default_bustx_for_debug(g_s3DebugMode)) & 0x7FU);
            }
            p.end();
        }
    } else {
        saveS3BusCfgNvs();
    }
    g_icm2.responderEnabled = !s3Icm2PassiveMode() && ((g_s3BusTxFlags & ICM_BUSTX_VIRTUAL_OBUS) != 0U);
}

void updateParkedTelemetryTrack(VehicleStateSnapshot& snap, uint16_t speedKph10, uint32_t nowMs) {
    const uint32_t stamp = (nowMs == 0U) ? 1U : nowMs;
    snap.lastTelemMs = stamp;
    if (speedKph10 == 0U) {
        if (snap.zeroSpeedSinceMs == 0U) {
            snap.zeroSpeedSinceMs = stamp;
        }
    } else {
        snap.zeroSpeedSinceMs = 0U;
    }
}
RuntimeVehicleCfg    g_vehicleCfg;
bool                 g_inTech2Mode = false;
VehicleStateSnapshot g_core0Snap;
SidRenderer          g_sidRenderer;

// GMLAN pairing completeness: forward S3 Icm2Emulator $27/$3B/$AE results to C6_2 (which owns the
// runtime 0x040 -> 0x045 infotainment handshake) and raise the Tech 2 "MARRIED!" / "UNMARRIED!" toast.
void drainIcm2PairingEvents() {
    const uint8_t ev = g_icm2.takePairingEvents();
    if (ev == 0U) return;
    IcmRouter* router = g_activeIcm2Router ? g_activeIcm2Router : &g_router;
    auto sendSync = [&](IcmMarriageSyncAction act) {
        IcmMarriageSyncPayload ms{};
        ms.action  = static_cast<uint8_t>(act);
        ms.married = g_icm2.isMarried() ? 1U : 0U;
        ms.code_a  = g_icm2.eep.pairingWord;
        ms.code_b  = g_icm2.eep.pairingWord2;
        memcpy(ms.vin, g_icm2.eep.vin, 17);
        ms.vin[17] = '\0';
        router->send(ICM_NODE_C6_IBUS_RTC, ICM_MSG_MARRIAGE_SYNC, ICM_FLAG_HIGH_PRIO, &ms, sizeof(ms));
    };
    if ((ev & Icm2Emulator::PAIR_EVT_VIN_SET) != 0U && sasIsValidVin17(g_icm2.eep.vin)) {
        sendSync(ICM_MAR_ACT_SET_VIN);
    }
    if ((ev & Icm2Emulator::PAIR_EVT_DIVORCED) != 0U) {
        sendSync(ICM_MAR_ACT_VIRGINIZE);   // C6_2 answers 0x040 with the virgin 0x045 reply again
        if (g_inTech2Mode) tech2ShowToast("UNMARRIED!", "ICM2 PAIRING REMOVED (SD + NVS)", 4000UL);
    } else if ((ev & (Icm2Emulator::PAIR_EVT_ARM_LEARN | Icm2Emulator::PAIR_EVT_MARRIED)) != 0U) {
        sendSync(ICM_MAR_ACT_ARM_LEARN);   // 15 s window: C6_2 latches the CIM's next 0x040 code
    }
    if ((ev & Icm2Emulator::PAIR_EVT_MARRIED) != 0U && g_inTech2Mode) {
        tech2ShowToast("MARRIED!", "ICM2 PAIRING SAVED (SD + NVS)", 4000UL);
    }
}

// QuickDtc scan/clear tracking (Core 0)
bool                 g_waitDiagP         = false;
bool                 g_waitDiagI         = false;
uint32_t             g_diagStartMs       = 0;
uint8_t              g_diagActiveCmd     = 0;
uint32_t             g_logStartUartDrops = 0;
bool                 g_core0WasCarAwake  = false;
EXT_RAM_BSS_ATTR IcmCanLogBatchPayload s_uartBatchTmp;
SdLoggerStats         s_uartSdStatsTmp{};

// Direct P-Bus / I-Bus RPM trackers so live RPM is never clobbered by stale zeros
uint16_t g_lastDirectPbusRpm   = 0;
uint32_t g_lastDirectPbusRpmMs = 0;
uint16_t g_lastDirectIbusRpm   = 0;
uint32_t g_lastDirectIbusRpmMs = 0;

// Fuel flow, trip persistence & DTE model state (Core 0)
uint32_t g_mpgLastUpdateMs    = 0;
uint32_t g_mpgLastFuelMl      = 0;
bool     g_mpgFuelSynced      = false;
uint32_t g_lastFuelPulseMs    = 0;
float    g_lastPulseGph       = 0.0f;
float    g_fuelFlowGph        = 0.0f;
float    g_instMpgFilt        = 0.0f;
bool     g_instMpgInit        = false;
bool     g_haveRealCanFuelMl  = false;
uint32_t g_rpmRunningSinceMs  = 0;
float    g_recentMiles        = 0.0f;
float    g_recentGal          = 0.0f;
float    g_dampedTankGal      = 0.0f;
bool     g_tankInit           = false;
uint32_t g_refuelHighSinceMs  = 0;
uint32_t g_lastTripSaveMs     = 0;
float    g_lastSavedTripMiles = 0.0f;

struct PersistedTripStateV1 {
    uint32_t magic;
    float    tripMiles;
    float    tripFuelGal;
    float    tripHours;
    float    recentMiles;
    float    recentGal;
    float    dampedTankGal;
    uint8_t  crc8;
};
constexpr uint32_t kTripMagicV1 = 0x53545250UL; // 'STRP'

void loadTripStateNvs(VehicleStateSnapshot& snap, SidRenderer& sid) {
    Preferences p;
    if (!p.begin("icm2_trp", true)) return;
    PersistedTripStateV1 t{};
    const size_t n = p.getBytes("trp", &t, sizeof(t));
    p.end();
    if (n != sizeof(PersistedTripStateV1) || t.magic != kTripMagicV1) return;
    const uint8_t crc = icm_crc8_j1850(reinterpret_cast<const uint8_t*>(&t), sizeof(t) - 1U);
    if (crc != t.crc8) return;
    if (isfinite(t.tripMiles) && t.tripMiles >= 0.0f && t.tripMiles < 100000.0f) {
        snap.tripMiles       = t.tripMiles;
        g_lastSavedTripMiles = t.tripMiles;
    }
    if (isfinite(t.tripFuelGal) && t.tripFuelGal >= 0.0f && t.tripFuelGal < 50000.0f) {
        snap.tripFuelGal = t.tripFuelGal;
    }
    if (isfinite(t.tripHours) && t.tripHours >= 0.0f && t.tripHours < 10000.0f) {
        sid.setTripHours(t.tripHours);
    }
    if (isfinite(t.recentMiles) && t.recentMiles >= 0.0f && isfinite(t.recentGal) && t.recentGal >= 0.0f) {
        g_recentMiles = t.recentMiles;
        g_recentGal   = t.recentGal;
    }
    if (isfinite(t.dampedTankGal) && t.dampedTankGal > 0.0f && t.dampedTankGal <= (SAAB_93_TANK_GAL + 2.0f)) {
        g_dampedTankGal = t.dampedTankGal;
        g_tankInit      = true;
    }
    snap.avgMpg = (snap.tripMiles >= 0.05f && snap.tripFuelGal >= 0.002f)
                      ? constrain(snap.tripMiles / snap.tripFuelGal, 0.0f, 99.9f)
                      : 0.0f;
}

void saveTripStateNvs(const VehicleStateSnapshot& snap, const SidRenderer& sid, uint32_t nowMs) {
    PersistedTripStateV1 t{};
    t.magic         = kTripMagicV1;
    t.tripMiles     = snap.tripMiles;
    t.tripFuelGal   = snap.tripFuelGal;
    t.tripHours     = sid.tripHours();
    t.recentMiles   = g_recentMiles;
    t.recentGal     = g_recentGal;
    t.dampedTankGal = g_tankInit ? g_dampedTankGal : 0.0f;
    t.crc8          = icm_crc8_j1850(reinterpret_cast<const uint8_t*>(&t), sizeof(t) - 1U);
    Preferences p;
    if (p.begin("icm2_trp", false)) {
        p.putBytes("trp", &t, sizeof(t));
        p.end();
        g_lastTripSaveMs     = nowMs;
        g_lastSavedTripMiles = snap.tripMiles;
    }
}

// Last-pull auto-resetting Boost Peak state (Core 0)
bool     g_boostPullActive = false;
uint32_t g_boostLowSinceMs = 0;

// Boot-settle UART CRC baseline & subsystem ERR trackers (Core 0)
bool     g_crcArmed           = false;
bool     g_c2BaselineSet      = false;
bool     g_c1BaselineSet      = false;
uint32_t g_crcBaseS3          = 0;
uint32_t g_crcBaseC2          = 0;
uint32_t g_crcBaseC1          = 0;
uint32_t g_lastAckS3Crc       = 0;
uint32_t g_lastAckC2Crc       = 0;
uint32_t g_lastAckC1Crc       = 0;
uint32_t g_lastAckSimCrc      = 0;
bool     g_prevC2BusOff       = false;
bool     g_prevC1BusOff       = false;
uint16_t g_lastT8ErrSeq       = 0;
IcmUiBusModePayload g_uiBusMode{ ICM_UIBUS_SCREEN_AWAKE | ICM_UIBUS_NEED_PBUS_SUMMARY, 0U, 0U, 0U };
uint32_t g_lastBusModeTxMs    = 0;
uint32_t g_lastIbusRxActMs    = 0;
uint32_t g_lastPbusRxActMs    = 0;
uint32_t g_prevC2HbRxFrames   = 0;
uint32_t g_prevC1HbRxFrames   = 0;
uint32_t g_prevC2UptimeMs     = 0;
uint32_t g_prevC1UptimeMs     = 0;
bool     g_sysSleeping        = false;
volatile bool g_uartQuiescingForReboot = false;

void sendS3Uart1WakeResync(uint32_t nowMs, uint8_t streamMask) {
    g_c6Port.sendSyncDelimiter();
    IcmSysSleepPayload wake{};
    wake.action      = ICM_SYS_WAKE;
    wake.wake_source = ICM_BUS_NONE;
    wake.flags       = 0U;
    g_router.send(ICM_NODE_BROADCAST, ICM_MSG_SYS_SLEEP, ICM_FLAG_HIGH_PRIO, &wake, sizeof(wake));
    IcmHeartbeatPayload hb{};
    hb.uptime_ms    = nowMs;
    hb.status_flags = static_cast<uint8_t>((g_core0Snap.sdReady ? static_cast<uint8_t>(ICM_HB_FLG_BUS_OK) : 0x00U) |
                                           static_cast<uint8_t>(ICM_HB_FLG_PEER_OK) |
                                           streamMask);
    hb.uart_drops   = g_router.uartDrops() + g_router.seqDrops();
    hb.crc_errors   = static_cast<uint16_t>(g_router.crcErrors() > 0xFFFFU ? 0xFFFFU : g_router.crcErrors());
    g_router.send(ICM_NODE_BROADCAST, ICM_MSG_HEARTBEAT, ICM_FLAG_HIGH_PRIO, &hb, sizeof(hb));
    g_router.serviceTx();
}

void prepareUart1ForAppRestartImpl() {
    setUsbPassthroughMode(PT_OFF);
    g_waitDiagP = false;
    g_waitDiagI = false;
    g_uartQuiescingForReboot = true;
    if (g_taskHandleUart != nullptr) {
        vTaskDelay(pdMS_TO_TICKS(15));
    }
    if (uart_is_driver_installed(UART_NUM_1)) {
        sendS3Uart1WakeResync(millis(), 0U);
        g_router.serviceTx();
        g_c6Port.sendSyncDelimiter();
        (void)uart_wait_tx_done(UART_NUM_1, pdMS_TO_TICKS(80));
        delay(30);
    }
}

void wakeS3CobsLinkIfSleeping(uint32_t nowMs) {
    if (!g_sysSleeping) return;
    g_sysSleeping           = false;
    g_core0Snap.sysSleeping = false;
    g_core0Snap.c2LastRxMs  = nowMs;
    g_core0Snap.c1LastRxMs  = nowMs;
    IcmSysSleepPayload sp{};
    sp.action      = ICM_SYS_WAKE;
    sp.wake_source = ICM_BUS_NONE;
    sp.flags       = 0U;
    g_router.send(ICM_NODE_BROADCAST, ICM_MSG_SYS_SLEEP, ICM_FLAG_HIGH_PRIO, &sp, sizeof(sp));
}

// Speed plausibility filter state (feeds st.speedMph -> SID Speed Warn, trip, MPG)
uint16_t g_spdAcceptedKph10   = 0;
uint16_t g_spdCandKph10       = 0;
uint8_t  g_spdRejectStreak    = 0;
uint32_t g_spdLastSampleMs    = 0;

// Rejects single-frame impossible values (> 170 mph) and > 25 mph jumps within one sample; a genuine
// step is accepted once 3 consecutive samples agree. No live bus => 0 (never a stale/uninit value).
uint16_t filterSpeedKph10(uint16_t raw, bool busLive, uint32_t nowMs) {
    constexpr uint16_t kMaxKph10  = 2736U;   // 170 mph
    constexpr int      kJumpKph10 = 402;     // 25 mph
    if (!busLive) {
        g_spdAcceptedKph10 = 0U;
        g_spdRejectStreak  = 0U;
        g_spdLastSampleMs  = 0U;
        return 0U;
    }
    const bool stale = (g_spdLastSampleMs == 0U) || ((nowMs - g_spdLastSampleMs) > 1500UL);
    g_spdLastSampleMs = nowMs;
    if (raw > kMaxKph10) {
        return stale ? 0U : g_spdAcceptedKph10;   // impossible sample: hold last plausible value
    }
    const int diff = static_cast<int>(raw) - static_cast<int>(g_spdAcceptedKph10);
    if (stale || (diff <= kJumpKph10 && diff >= -kJumpKph10)) {
        g_spdAcceptedKph10 = raw;
        g_spdRejectStreak  = 0U;
    } else {
        const int cd = static_cast<int>(raw) - static_cast<int>(g_spdCandKph10);
        g_spdRejectStreak = (g_spdRejectStreak > 0U && cd <= kJumpKph10 && cd >= -kJumpKph10)
                                ? static_cast<uint8_t>(g_spdRejectStreak + 1U) : 1U;
        if (g_spdRejectStreak >= 3U) {
            g_spdAcceptedKph10 = raw;
            g_spdRejectStreak  = 0U;
        }
    }
    g_spdCandKph10 = raw;
    return g_spdAcceptedKph10;
}

void updateMpgModel(VehicleStateSnapshot& st, uint32_t nowMs) {
    if (g_mpgLastUpdateMs == 0U) {
        g_mpgLastUpdateMs = nowMs;
        g_mpgLastFuelMl   = st.usedFuelMl;
        g_mpgFuelSynced   = true;
        return;
    }
    const uint32_t dtMs = nowMs - g_mpgLastUpdateMs;
    if (dtMs == 0U) return;
    g_mpgLastUpdateMs = nowMs;

    st.speedKph10 = filterSpeedKph10(st.speedKph10, st.pbusOk || st.ibusOk, nowMs);
    st.speedMph   = static_cast<float>(st.speedKph10) * 0.0621371f;

    // Ignore bogus/huge dt spikes after sleep/wake transitions
    if (dtMs > 1500UL) {
        g_mpgLastFuelMl   = st.usedFuelMl;
        g_mpgFuelSynced   = true;
        g_lastFuelPulseMs = nowMs;
        return;
    }

    const float dtSec = static_cast<float>(dtMs) * 0.001f;
    float dMiles = 0.0f;
    if (st.speedMph >= 0.5f) {
        dMiles = (st.speedMph * dtSec) / 3600.0f;
        st.tripMiles += dMiles;
    }

    if (st.rpm > 450U) {
        if (g_rpmRunningSinceMs == 0U) g_rpmRunningSinceMs = nowMs;
    } else {
        g_rpmRunningSinceMs = 0U;
    }

    float dGal = 0.0f;
    if (!g_mpgFuelSynced || st.usedFuelMl < g_mpgLastFuelMl) {
        g_mpgLastFuelMl   = st.usedFuelMl;
        g_mpgFuelSynced   = true;
        g_lastFuelPulseMs = nowMs;
    } else {
        const uint32_t dMl = st.usedFuelMl - g_mpgLastFuelMl;
        g_mpgLastFuelMl = st.usedFuelMl;
        if (dMl > 0U && dMl <= 80U) {
            g_haveRealCanFuelMl = true;
            dGal = static_cast<float>(dMl) / 3785.411784f;
            st.tripFuelGal += dGal;

            const uint32_t pulseMs = (g_lastFuelPulseMs != 0U) ? (nowMs - g_lastFuelPulseMs) : dtMs;
            g_lastFuelPulseMs = nowMs;
            const float dtPulseSec = max(0.05f, static_cast<float>(pulseMs) * 0.001f);
            g_lastPulseGph = (dGal * 3600.0f) / dtPulseSec;
            g_fuelFlowGph  = g_lastPulseGph;
        } else if (g_haveRealCanFuelMl) {
            // Smooth inter-pulse upper bound + coasting fuel-cut (DFCO) detection
            const uint32_t elapsedSincePulseMs = (g_lastFuelPulseMs != 0U) ? (nowMs - g_lastFuelPulseMs) : 0U;
            if (st.rpm == 0U || (st.speedMph > 3.0f && elapsedSincePulseMs >= 3000UL) ||
                (st.speedMph > 4.0f && st.boostPsi <= -8.5f && st.rpm > 1250U && elapsedSincePulseMs >= 800UL)) {
                g_fuelFlowGph = 0.0f;
            } else if (elapsedSincePulseMs > 100UL) {
                constexpr float kOneTickGal = 2.6f / 3785.411784f;
                const float boundGph = (kOneTickGal * 3600.0f) / (static_cast<float>(elapsedSincePulseMs) * 0.001f);
                g_fuelFlowGph = min(g_lastPulseGph, boundGph);
            }
        }
    }

    // Engine speed/load estimator ONLY when car has been running >10s with no 0x535 dMl increments
    if (!g_haveRealCanFuelMl) {
        if (st.rpm == 0U) {
            g_fuelFlowGph = 0.0f;
        } else if (st.speedMph > 5.0f && st.boostPsi < -8.8f && st.rpm > 1300U) {
            // Coasts in DFCO (deceleration fuel cut-off)
            g_fuelFlowGph = 0.0f;
        } else if (g_rpmRunningSinceMs != 0U && (nowMs - g_rpmRunningSinceMs) >= 10000UL) {
            const float absPsi = constrain(14.7f + st.boostPsi, 3.0f, 38.0f);
            g_fuelFlowGph = constrain(0.18f + (static_cast<float>(st.rpm) * absPsi) / 14500.0f, 0.20f, 18.0f);
            dGal = (g_fuelFlowGph * dtSec) / 3600.0f;
            st.tripFuelGal += dGal;
        }
    }

    // Rolling ~25-mile exponential economy window for DTE
    if (dMiles > 0.0f || dGal > 0.0f) {
        const float decay = expf(-dMiles / 25.0f);
        g_recentMiles = g_recentMiles * decay + dMiles;
        g_recentGal   = g_recentGal * decay + dGal;
    }

    // Instant MPG: 0.0 when stopped, 99.9 during coasting fuel-cut, ~0.75 s EMA filter otherwise
    if (st.rpm == 0U || st.speedMph < 1.5f) {
        st.instMpg    = 0.0f;
        g_instMpgInit = false;
    } else if (st.speedMph > 3.0f && g_fuelFlowGph <= 0.015f) {
        st.instMpg    = 99.9f;
        g_instMpgFilt = 99.9f;
        g_instMpgInit = true;
    } else if (g_fuelFlowGph > 0.015f) {
        const float rawInst = constrain(st.speedMph / g_fuelFlowGph, 0.0f, 99.9f);
        const float alpha   = 1.0f - expf(-dtSec / 0.75f);
        g_instMpgFilt = g_instMpgInit ? (g_instMpgFilt + alpha * (rawInst - g_instMpgFilt)) : rawInst;
        g_instMpgInit = true;
        st.instMpg    = constrain(g_instMpgFilt, 0.0f, 99.9f);
    }

    // Average MPG: true accumulated tripMiles / tripFuelGal
    st.avgMpg = (st.tripMiles >= 0.05f && st.tripFuelGal >= 0.002f)
                    ? constrain(st.tripMiles / st.tripFuelGal, 0.0f, 99.9f)
                    : 0.0f;

    // DTE: heavily damped tank gallons (eliminating cornering/hill slosh, instant step-up on >1.5 gal refuel)
    //      multiplied by rolling ~25-mile recent MPG blended with avgMpg
    if (st.remFuelPct >= 0) {
        const float rawTankGal = (static_cast<float>(constrain(static_cast<int>(st.remFuelPct), 0, 100)) * 0.01f) * SAAB_93_TANK_GAL;
        if (!g_tankInit) {
            g_dampedTankGal = rawTankGal;
            g_tankInit      = true;
        } else if ((rawTankGal - g_dampedTankGal) > 1.5f) {
            if (g_refuelHighSinceMs == 0U) g_refuelHighSinceMs = nowMs;
            if ((nowMs - g_refuelHighSinceMs) >= 1500UL) {
                g_dampedTankGal     = rawTankGal;
                g_refuelHighSinceMs = 0U;
            }
        } else {
            g_refuelHighSinceMs = 0U;
            const float alphaTank = 1.0f - expf(-dtSec / 90.0f);
            g_dampedTankGal += alphaTank * (rawTankGal - g_dampedTankGal);
        }

        const float baseAvg    = (st.avgMpg > 6.0f) ? st.avgMpg : 23.5f;
        const float recentMpg  = (g_recentMiles >= 0.3f && g_recentGal >= 0.01f)
                                     ? constrain(g_recentMiles / g_recentGal, 6.0f, 55.0f)
                                     : baseAvg;
        const float wRecent    = constrain((g_recentMiles - 0.5f) / 4.5f, 0.0f, 0.65f);
        const float estMpg     = baseAvg * (1.0f - wRecent) + recentMpg * wRecent;
        st.rangeMiles = constrain(g_dampedTankGal * estMpg, 0.0f, 999.0f);
    } else {
        st.rangeMiles = -1.0f;
    }

    if ((st.tripMiles - g_lastSavedTripMiles) >= 0.25f &&
        (g_lastTripSaveMs == 0U || (nowMs - g_lastTripSaveMs) >= 60000UL)) {
        saveTripStateNvs(st, g_sidRenderer, nowMs);
    }
}

struct PersistedS3MarriageV1 {
    uint32_t magic;
    uint8_t  married;
    uint16_t codeA;
    char     vin[18];
    uint8_t  crc8;
};
constexpr uint32_t kS3MarMagic = 0x53334D52UL; // 'S3MR'
PersistedS3MarriageV1 g_lastSavedS3Mar{};
bool                  g_hasSavedS3Mar = false;

void loadS3MarriageNvs(VehicleStateSnapshot& snap) {
    Preferences prefs;
    if (prefs.begin("icm2_mar", true)) {
        PersistedS3MarriageV1 m{};
        const size_t n = prefs.getBytes("mar_s3", &m, sizeof(m));
        prefs.end();
        if (n == sizeof(PersistedS3MarriageV1) && m.magic == kS3MarMagic) {
            const uint8_t crc = icm_crc8_j1850(reinterpret_cast<const uint8_t*>(&m), sizeof(m) - 1U);
            if (crc == m.crc8) {
                if (m.married != 0U) {
                    snap.statusBits |= ICM_TEL_MARRIED_045;
                } else {
                    snap.statusBits &= static_cast<uint16_t>(~ICM_TEL_MARRIED_045);
                }
                snap.marriageCodeA = m.codeA;
                m.vin[17]          = '\0';
                if (strlen(m.vin) >= 11U) {
                    strncpy(snap.vin, m.vin, 17);
                    snap.vin[17] = '\0';
                }
                g_lastSavedS3Mar = m;
                g_hasSavedS3Mar  = true;
            }
        }
    }
}

void saveS3MarriageNvsIfChanged(bool married, uint16_t codeA, const char* vin) {
    PersistedS3MarriageV1 m{};
    m.magic   = kS3MarMagic;
    m.married = married ? 1U : 0U;
    m.codeA   = married ? codeA : 0U;
    strncpy(m.vin, (vin && vin[0]) ? vin : USER_VEHICLE_VIN, 17);
    m.vin[17] = '\0';
    m.crc8    = icm_crc8_j1850(reinterpret_cast<const uint8_t*>(&m), sizeof(m) - 1U);
    if (g_hasSavedS3Mar && memcmp(&m, &g_lastSavedS3Mar, sizeof(m)) == 0) {
        return;
    }
    Preferences prefs;
    if (prefs.begin("icm2_mar", false)) {
        prefs.putBytes("mar_s3", &m, sizeof(m));
        prefs.end();
        g_lastSavedS3Mar = m;
        g_hasSavedS3Mar  = true;
    }
}

// Virgin ICM67 Auto-Provisioning state (CIM 0x245/0x645 GMLAN $1A 90 + /SAS_SD lookup)
struct VirginAutoProvisioner {
    bool     active       = false;
    bool     done         = false;
    bool     fromBus      = false;
    bool     codesFound   = false;
    uint8_t  attempts     = 0U;
    uint8_t  rxGot        = 0U;
    uint8_t  rxNextSn     = 1U;
    uint32_t bootMs       = 0U;
    uint32_t lastReqMs    = 0U;
    char     fallback[18] = USER_VEHICLE_VIN;
    char     vin[18]      = "";
    char     immo[5]      = "----";
    char     info[5]      = "----";
} g_autoProv;

void syncSnapFromIcm2(VehicleStateSnapshot& snap) {
    if (sasIsValidVin17(g_icm2.eep.vin)) {
        memcpy(snap.vin, g_icm2.eep.vin, 17);
        snap.vin[17] = '\0';
    } else if (sasIsValidVin17(g_autoProv.vin)) {
        memcpy(snap.vin, g_autoProv.vin, 17);
        snap.vin[17] = '\0';
    }
    if (g_icm2.isMarried()) {
        snap.statusBits |= ICM_TEL_MARRIED_045;
    }
}

void persistIcm2Eeprom(Icm2VirtualEeprom& eep) {
    const uint8_t* p = reinterpret_cast<const uint8_t*>(&eep) + 8U;
    uint32_t sum = 0U;
    for (size_t i = 0U; i < sizeof(eep) - 8U; i++) sum += p[i];
    eep.checksum = sum;
    File f = SD.open(Icm2Emulator::EEPROM_PATH, FILE_WRITE);
    if (!f) return;
    f.seek(0);
    f.write(reinterpret_cast<const uint8_t*>(&eep), sizeof(eep));
    f.close();
}

void finalizeVirginProvision(const char vin17[17], bool cameFromCim) {
    memcpy(g_autoProv.vin, vin17, 17);
    g_autoProv.vin[17]  = '\0';
    g_autoProv.fromBus  = cameFromCim;
    g_autoProv.active   = false;
    g_autoProv.done     = true;

    char immo4[4] = {'-', '-', '-', '-'};
    char info4[4] = {'-', '-', '-', '-'};
    bool found = false;
    {
        Spi2Guard guard(true);
        found = secVaultLookupVinPins(g_autoProv.vin, immo4, info4);
        if (cameFromCim) {
            // Cache live vehicle VIN into virtual EEPROM while preserving virgin marriage state (0)
            memcpy(g_icm2.eep.vin, g_autoProv.vin, 17);
            g_icm2.eep.vin_magic55 = 0x55U;
            if (!g_icm2.isMarried()) {
                g_icm2.eep.cfdc_marriageState = 0x00U;
            }
            persistIcm2Eeprom(g_icm2.eep);
        }
    }
    g_autoProv.codesFound = found;
    if (found) {
        memcpy(g_autoProv.immo, immo4, 4); g_autoProv.immo[4] = '\0';
        memcpy(g_autoProv.info, info4, 4); g_autoProv.info[4] = '\0';
    } else {
        strcpy(g_autoProv.immo, "----");
        strcpy(g_autoProv.info, "----");
    }

    memcpy(g_core0Snap.vin, g_autoProv.vin, 17);
    g_core0Snap.vin[17] = '\0';

    if (!isFlashSafeActive()) {
        Serial.printf("[ICM2 PROV] src=%s VIN=%s codes=%s/%s (%s) marriageState=%u\n",
                      cameFromCim ? "CIM_0x645" : "FALLBACK",
                      g_autoProv.vin, g_autoProv.immo, g_autoProv.info,
                      found ? "FOUND" : "NO_SHARD",
                      static_cast<unsigned>(g_icm2.eep.cfdc_marriageState));
    }
}

void onAutoProvCan645(const uint8_t d[8], uint8_t dlc) {
    if (!g_autoProv.active || dlc < 4U) return;
    const uint8_t pci = d[0] & 0xF0U;
    if (pci == 0x10U && d[1] >= 19U && d[2] == 0x5AU && d[3] == 0x90U && dlc >= 8U) {
        memcpy(g_autoProv.vin, &d[4], 4U);
        g_autoProv.rxGot    = 4U;
        g_autoProv.rxNextSn = 1U;
        const uint8_t fc[8] = { 0x30U, 0x00U, 0x0AU, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U };
        sendIbusFrame(0x245U, 8U, fc);
    } else if (pci == 0x20U && g_autoProv.rxGot > 0U && (d[0] & 0x0FU) == (g_autoProv.rxNextSn & 0x0FU)) {
        const uint8_t rem  = 17U - g_autoProv.rxGot;
        const uint8_t copy = (rem > 7U) ? 7U : rem;
        if (dlc >= static_cast<uint8_t>(1U + copy)) {
            memcpy(g_autoProv.vin + g_autoProv.rxGot, &d[1], copy);
            g_autoProv.rxGot = static_cast<uint8_t>(g_autoProv.rxGot + copy);
            g_autoProv.rxNextSn++;
            if (g_autoProv.rxGot >= 17U) {
                g_autoProv.vin[17] = '\0';
                if (sasIsValidVin17(g_autoProv.vin)) {
                    finalizeVirginProvision(g_autoProv.vin, true);
                } else {
                    g_autoProv.rxGot = 0U;
                }
            }
        }
    }
}

void tickVirginAutoProvision(uint32_t nowMs, bool flashSafe) {
    if (!g_autoProv.active || flashSafe) return;
    // Diagnostic-safe PASSIVE mode: NEVER transmit 0x245 $1A 90 on the vehicle bus at boot; resolve offline from /SAS_SD
    if (s3Icm2PassiveMode()) {
        finalizeVirginProvision(g_autoProv.fallback, false);
        return;
    }
    if (!g_core0Snap.c2LinkOk) {
        if ((nowMs - g_autoProv.bootMs) >= 2500UL) {
            finalizeVirginProvision(g_autoProv.fallback, false);
        }
        return;
    }
    if (g_autoProv.attempts == 0U || (nowMs - g_autoProv.lastReqMs) >= 750UL) {
        if (g_autoProv.attempts >= 2U) {
            finalizeVirginProvision(g_autoProv.fallback, false);
            return;
        }
        g_autoProv.attempts++;
        g_autoProv.lastReqMs = nowMs;
        g_autoProv.rxGot     = 0U;
        const uint8_t req[8] = { 0x02U, 0x1AU, 0x90U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U };
        sendIbusFrame(0x245U, 8U, req);
    }
}

void pushCanRecord(uint8_t busId, const CanLogRecord& rec) {
    if (busId == ICM_BUS_IBUS) {
        g_ibusRing.push(rec);
    } else {
        g_pbusRing.push(rec);
    }
    if ((rec.flags & ICM_CAN_FLAG_SYNTH_TEST) == 0U) {
        const uint32_t nowMs = millis();
        if (busId == ICM_BUS_PBUS && rec.can_id == 0x110U && rec.dlc >= 3U && (rec.data[0] & 0x80U) != 0U) {
            const uint16_t r = static_cast<uint16_t>((static_cast<uint16_t>(rec.data[1]) << 8) | rec.data[2]);
            if (r <= 8500U) {
                g_lastDirectPbusRpm   = r;
                g_lastDirectPbusRpmMs = nowMs;
            }
        } else if (rec.can_id == 0x108U && rec.dlc >= 3U) {
            const uint16_t r = static_cast<uint16_t>((static_cast<uint16_t>(rec.data[1]) << 8) | rec.data[2]);
            if (r <= 8500U) {
                if (busId == ICM_BUS_PBUS) {
                    g_lastDirectPbusRpm   = r;
                    g_lastDirectPbusRpmMs = nowMs;
                } else {
                    g_lastDirectIbusRpm   = r;
                    g_lastDirectIbusRpmMs = nowMs;
                }
            }
        }
        g_sidRenderer.onCanRecord(rec, nowMs);
        canLogFilterTapLiveFrame(rec);
        usbSlcanOnCanRecord(rec);
        flasherOnCanRecord(rec);   // SD flasher ISO-TP RX (no-op unless a session is active)
        saabDiagOnCanRecord(rec);  // Native SAAB DIAG ISO-TP/UUDT RX + I-Bus external activity tracker

        if (busId == ICM_BUS_IBUS && (rec.flags & ICM_CAN_FLAG_SELF_TX) == 0U &&
            !isFlashSafeActive()) {
            accAutoOnCanFrame(busId, rec.can_id, rec.dlc, rec.data, millis());
            if ((rec.can_id == 0x247U || rec.can_id == 0x101U) && icm2S3ResponderActive()) {
                const bool wasMar = g_icm2.isMarried();
                {
                    Spi2Guard guard(true);
                    g_icm2.onCanRx(rec.can_id, rec.dlc, rec.data);
                }
                drainIcm2PairingEvents();
                syncSnapFromIcm2(g_core0Snap);
                if (g_icm2.isMarried() != wasMar) {
                    IcmMarriageSyncPayload ms{};
                    ms.action  = ICM_MAR_ACT_STATUS;
                    ms.married = g_icm2.isMarried() ? 1U : 0U;
                    ms.code_a  = g_icm2.eep.pairingWord;
                    ms.code_b  = g_icm2.eep.pairingWord2;
                    memcpy(ms.vin, g_core0Snap.vin, 18);
                    g_router.send(ICM_NODE_BROADCAST, ICM_MSG_MARRIAGE_SYNC, ICM_FLAG_HIGH_PRIO, &ms, sizeof(ms));
                }
            } else if (rec.can_id == 0x645U && !flasherBusSessionActive() && !saabDiagBusSessionActive() && !s3Icm2PassiveMode()) {
                onAutoProvCan645(rec.data, rec.dlc);
            }
        }
    }
}

void onLocalPacket(const IcmPacketHeader& hdr, const uint8_t* payload, void* ctx) {
    (void)ctx;
    const uint32_t nowMs = millis();
    const bool wasC2     = g_core0Snap.c2LinkOk;
    const bool wasC1     = g_core0Snap.c1LinkOk;
    const bool relayed   = (ICM_GET_FLAGS(hdr.ver_flags) & ICM_FLAG_RELAYED) != 0U;

    if (hdr.src_node == ICM_NODE_C6_IBUS_RTC) {
        g_core0Snap.c2LinkOk   = true;
        g_core0Snap.c2LastRxMs = nowMs;
    } else if (hdr.src_node == ICM_NODE_C6_PBUS_HPD) {
        g_core0Snap.c1LinkOk   = true;
        g_core0Snap.c1LastRxMs = nowMs;
        if (relayed) {
            g_core0Snap.c2LinkOk   = true;
            g_core0Snap.c2LastRxMs = nowMs;
        }
    }

    if (hdr.msg_type != ICM_MSG_SYS_SLEEP && g_sysSleeping) {
        wakeS3CobsLinkIfSleeping(nowMs);
    }

    switch (hdr.msg_type) {
        case ICM_MSG_SYS_SLEEP:
            if (hdr.payload_len == sizeof(IcmSysSleepPayload)) {
                IcmSysSleepPayload sp{};
                memcpy(&sp, payload, sizeof(sp));
                if (sp.action == ICM_SYS_ENTER_SLEEP) {
                    if (isFlashSafeActive() || flasherBusSessionActive() || saabDiagBusSessionActive() || isUsbCanStreamActive()) {
                        // Active diagnostic/passthrough session on S3: keep C6 bridge awake
                        IcmSysSleepPayload wakeReply{ ICM_SYS_WAKE, ICM_BUS_NONE, 0U };
                        g_router.send(ICM_NODE_BROADCAST, ICM_MSG_SYS_SLEEP, ICM_FLAG_HIGH_PRIO, &wakeReply, sizeof(wakeReply));
                    } else {
                        g_sysSleeping           = true;
                        g_core0Snap.sysSleeping = true;
                        g_core0Snap.ibusOk      = false;
                        g_core0Snap.pbusOk      = false;
                        g_core0Snap.rpm         = 0U;
                        g_core0Snap.speedKph10  = 0U;
                        g_core0Snap.speedMph    = 0.0f;
                        if (g_core0WasCarAwake) {
                            g_core0WasCarAwake = false;
                            saveTripStateNvs(g_core0Snap, g_sidRenderer, nowMs);
                        }
                        requestSdSleepClose();
                        writeSnapshot(g_core0Snap);
                    }
                } else if (sp.action == ICM_SYS_WAKE) {
                    g_sysSleeping           = false;
                    g_core0Snap.sysSleeping = false;
                    g_core0Snap.c2LastRxMs  = nowMs;
                    g_core0Snap.c1LastRxMs  = nowMs;
                }
            }
            break;

        case ICM_MSG_HEARTBEAT:
            if (hdr.payload_len >= 5U) {
                IcmHeartbeatPayload hb{};
                const size_t copyLen = min<size_t>(hdr.payload_len, sizeof(hb));
                memcpy(&hb, payload, copyLen);
                icmS3LinkOnHeartbeat(hdr.src_node, hb, hdr.payload_len, nowMs);
                const bool busOffNow = (hb.status_flags & ICM_HB_FLG_BUS_OFF) != 0U;
                if (hdr.src_node == ICM_NODE_C6_IBUS_RTC) {
                    if (!g_c2BaselineSet || hb.uptime_ms < 3000UL || !g_crcArmed) {
                        g_crcBaseC2     = hb.crc_errors;
                        g_lastAckC2Crc  = hb.crc_errors;
                        g_c2BaselineSet = true;
                    }
                    if (hb.uptime_ms < g_prevC2UptimeMs || !wasC2) {
                        g_core0Snap.c2BootSeq++;
                    }
                    g_prevC2UptimeMs = hb.uptime_ms;
                    if (busOffNow && !g_prevC2BusOff) {
                        icm2_notify_error(ERR_SRC_CAN_BUS, 2U, "C6_2 I-BUS TWAI BUS-OFF");
                    }
                    g_prevC2BusOff          = busOffNow;
                    g_core0Snap.c2LinkOk    = true;
                    g_core0Snap.c2LastRxMs  = nowMs;
                    if (hb.rx_frames > g_prevC2HbRxFrames) {
                        g_lastIbusRxActMs = nowMs;
                    }
                    g_prevC2HbRxFrames      = hb.rx_frames;
                    g_core0Snap.c2RxFrames  = hb.rx_frames;
                    g_core0Snap.c2CrcErrors = hb.crc_errors;
                    if ((hb.status_flags & ICM_HB_FLG_BUS_OK) != 0U) {
                        g_lastIbusRxActMs  = nowMs;
                        g_core0Snap.ibusOk = true;
                    } else if (!busOffNow && g_lastIbusRxActMs != 0U && icm_elapsed_ms(nowMs, g_lastIbusRxActMs) <= 2500UL) {
                        g_core0Snap.ibusOk = true;
                    } else {
                        g_core0Snap.ibusOk = false;
                    }
                } else if (hdr.src_node == ICM_NODE_C6_PBUS_HPD) {
                    if (!g_c1BaselineSet || hb.uptime_ms < 3000UL || !g_crcArmed) {
                        g_crcBaseC1     = hb.crc_errors;
                        g_lastAckC1Crc  = hb.crc_errors;
                        g_c1BaselineSet = true;
                    }
                    if (hb.uptime_ms < g_prevC1UptimeMs || !wasC1) {
                        g_core0Snap.c1BootSeq++;
                        g_sidRenderer.onPeerReconnect();
                    }
                    g_prevC1UptimeMs = hb.uptime_ms;
                    if (busOffNow && !g_prevC1BusOff) {
                        icm2_notify_error(ERR_SRC_CAN_BUS, 1U, "C6_1 P-BUS TWAI BUS-OFF");
                    }
                    g_prevC1BusOff          = busOffNow;
                    g_core0Snap.c1LinkOk    = true;
                    g_core0Snap.c1LastRxMs  = nowMs;
                    if (hb.rx_frames > g_prevC1HbRxFrames) {
                        g_lastPbusRxActMs = nowMs;
                    }
                    g_prevC1HbRxFrames      = hb.rx_frames;
                    g_core0Snap.c1RxFrames  = hb.rx_frames;
                    g_core0Snap.c1CrcErrors = hb.crc_errors;
                    if ((hb.status_flags & ICM_HB_FLG_BUS_OK) != 0U) {
                        g_lastPbusRxActMs  = nowMs;
                        g_core0Snap.pbusOk = true;
                    } else if (!busOffNow && g_lastPbusRxActMs != 0U && icm_elapsed_ms(nowMs, g_lastPbusRxActMs) <= 2500UL) {
                        g_core0Snap.pbusOk = true;
                    } else {
                        g_core0Snap.pbusOk = false;
                    }
                    g_core0Snap.hpdOk       = (hb.status_flags & ICM_HB_FLG_PERIPH_OK) != 0U;
                }
            }
            break;

        case ICM_MSG_BUS_DIAG:
            if (hdr.payload_len == sizeof(IcmBusDiagPayload)) {
                IcmBusDiagPayload bd{};
                memcpy(&bd, payload, sizeof(bd));
                if (hdr.src_node == ICM_NODE_C6_IBUS_RTC) {
                    if (bd.can_rx_frames > g_core0Snap.c2BusDiag.can_rx_frames) {
                        g_lastIbusRxActMs  = nowMs;
                        g_core0Snap.ibusOk = true;
                    }
                    g_core0Snap.c2BusDiag      = bd;
                    g_core0Snap.c2BusDiagValid = true;
                    g_core0Snap.c2RxFrames     = bd.can_rx_frames;
                } else if (hdr.src_node == ICM_NODE_C6_PBUS_HPD) {
                    if (bd.can_rx_frames > g_core0Snap.c1BusDiag.can_rx_frames) {
                        g_lastPbusRxActMs  = nowMs;
                        g_core0Snap.pbusOk = true;
                    }
                    g_core0Snap.c1BusDiag      = bd;
                    g_core0Snap.c1BusDiagValid = true;
                    g_core0Snap.c1RxFrames     = bd.can_rx_frames;
                }
                usbSlcanOnBusDiag(hdr.src_node, bd);
            }
            break;
        case ICM_MSG_CAN_TX_ACK:
            if (hdr.payload_len == sizeof(IcmCanTxAckPayload)) {
                IcmCanTxAckPayload ack{};
                memcpy(&ack, payload, sizeof(ack));
                flasherOnCanTxAck(ack);
                saabDiagOnCanTxAck(ack);
                dashCanCtrlOnTxAck(ack);
            }
            break;

        case ICM_MSG_CAN_BITRATE:
            flasherOnBitrateReply(payload, hdr.payload_len);
            saabDiagOnBitrateReply(payload, hdr.payload_len);
            break;

        case ICM_MSG_PING_RESP:
            if (hdr.payload_len >= 12U) {
                IcmPingRespPayload pr{};
                const size_t copyLen = min<size_t>(hdr.payload_len, sizeof(pr));
                memcpy(&pr, payload, copyLen);
                usbSlcanOnPingResp(hdr.src_node, pr);
            }
            break;

        case ICM_MSG_CAN_LOG_BATCH:
            if (hdr.payload_len >= 6U) {
                memcpy(&s_uartBatchTmp, payload, hdr.payload_len > sizeof(s_uartBatchTmp) ? sizeof(s_uartBatchTmp) : hdr.payload_len);
                const uint8_t cnt = (s_uartBatchTmp.count > ICM_CAN_BATCH_MAX_RECORDS) ? ICM_CAN_BATCH_MAX_RECORDS : s_uartBatchTmp.count;
                uint16_t synthCount = 0U;
                uint16_t realRxCount = 0U;
                for (uint8_t i = 0; i < cnt; i++) {
                    CanLogRecord rec{};
                    rec.ts_ms  = s_uartBatchTmp.base_ts_ms + s_uartBatchTmp.records[i].dt_ms;
                    rec.can_id = ICM_UNPACK_CAN_ID(s_uartBatchTmp.records[i].id_dlc_flags);
                    rec.bus_id = s_uartBatchTmp.bus_id;
                    rec.dlc    = ICM_UNPACK_CAN_DLC(s_uartBatchTmp.records[i].id_dlc_flags);
                    if (rec.dlc > 8U) rec.dlc = 8U;
                    rec.flags  = ICM_UNPACK_SELF_TX(s_uartBatchTmp.records[i].id_dlc_flags) ? ICM_CAN_FLAG_SELF_TX : ICM_CAN_FLAG_NONE;
                    memcpy(rec.data, s_uartBatchTmp.records[i].data, 8U);
                    if (rec.can_id == 0x7FEU && rec.dlc == 8U &&
                        rec.data[0] == 'S' && rec.data[1] == 'E' && rec.data[2] == 'L' && rec.data[3] == 'F') {
                        rec.flags |= ICM_CAN_FLAG_SYNTH_TEST;
                        synthCount++;
                    } else if ((rec.flags & ICM_CAN_FLAG_SELF_TX) == 0U) {
                        realRxCount++;
                    }
                    pushCanRecord(s_uartBatchTmp.bus_id, rec);
                }
                if (realRxCount > 0U) {
                    if (s_uartBatchTmp.bus_id == ICM_BUS_IBUS) {
                        g_lastIbusRxActMs  = nowMs;
                        g_core0Snap.ibusOk = true;
                    } else if (s_uartBatchTmp.bus_id == ICM_BUS_PBUS) {
                        g_lastPbusRxActMs  = nowMs;
                        g_core0Snap.pbusOk = true;
                    }
                }
                if (synthCount > 0U) {
                    usbSlcanOnSynthFrame(synthCount);
                }
            }
            break;

        case ICM_MSG_CAN_FRAME:
            if (hdr.payload_len == sizeof(IcmCanFramePayload)) {
                IcmCanFramePayload f{};
                memcpy(&f, payload, sizeof(f));
                CanLogRecord rec{};
                rec.ts_ms  = f.ts_ms;
                rec.can_id = f.can_id;
                rec.bus_id = f.bus_id;
                rec.dlc    = (f.dlc > 8U) ? 8U : f.dlc;
                rec.flags  = f.frame_flags;
                memcpy(rec.data, f.data, 8U);
                pushCanRecord(f.bus_id, rec);
                if ((rec.flags & (ICM_CAN_FLAG_SELF_TX | ICM_CAN_FLAG_SYNTH_TEST)) == 0U) {
                    if (f.bus_id == ICM_BUS_IBUS) {
                        g_lastIbusRxActMs  = nowMs;
                        g_core0Snap.ibusOk = true;
                    } else if (f.bus_id == ICM_BUS_PBUS) {
                        g_lastPbusRxActMs  = nowMs;
                        g_core0Snap.pbusOk = true;
                    }
                }
            }
            break;

        case ICM_MSG_POWER_STATE:
            if (hdr.payload_len == sizeof(IcmPowerStatePayload)) {
                IcmPowerStatePayload p{};
                memcpy(&p, payload, sizeof(p));
                g_core0Snap.powerMode    = p.power_mode;
                g_core0Snap.powerFlags   = p.flags;
                g_core0Snap.keyOutRemSec = p.key_out_rem_sec;
                const bool awake = (p.power_mode != ICM_PWR_SLEEP_OFF) || (p.key_060[0] != 0U) || (p.key_060[1] != 0U);
                if (awake) {
                    if (!g_core0WasCarAwake && !isFlashSafeActive()) {
                        g_icm2.requestWake();
                    }
                    g_core0WasCarAwake = true;
                    notifySdBusAwake();
                } else if (g_core0WasCarAwake) {
                    g_core0WasCarAwake = false;
                    saveTripStateNvs(g_core0Snap, g_sidRenderer, nowMs);
                    requestSdSleepClose();
                }
            }
            break;

        case ICM_MSG_RTC_STATUS:
            if (hdr.payload_len == sizeof(IcmRtcStatusPayload)) {
                IcmRtcStatusPayload r{};
                memcpy(&r, payload, sizeof(r));
                g_core0Snap.rtcYear  = r.year;
                g_core0Snap.rtcMonth = r.month;
                g_core0Snap.rtcDay   = r.day;
                g_core0Snap.rtcHour  = (r.rtc_stat >= 1U) ? static_cast<int8_t>(r.hour) : -1;
                g_core0Snap.rtcMin   = (r.rtc_stat >= 1U) ? static_cast<int8_t>(r.minute) : -1;
                g_core0Snap.rtcSec   = (r.rtc_stat >= 1U) ? static_cast<int8_t>(r.second) : -1;
                g_core0Snap.rtcStat  = r.rtc_stat;
                updateSdRtcStamp(r.year, r.month, r.day, g_core0Snap.rtcHour, g_core0Snap.rtcMin, g_core0Snap.rtcSec);
                // POSIX clock -> FatFS get_fattime(): valid create/modify dates on every SD write
                icmClockApplyRtc(r.year, r.month, r.day, r.hour, r.minute, r.second, r.rtc_stat);
            }
            break;

        case ICM_MSG_TELEM_PBUS:
            if (hdr.payload_len >= 19U) {
                IcmTelemPbusPayload tp{};
                tp.iat_c = -99;
                const size_t copyLen = min<size_t>(hdr.payload_len, sizeof(tp));
                memcpy(&tp, payload, copyLen);
                g_core0Snap.pbusOk = (tp.pbus_ok != 0U) ||
                                     (g_lastPbusRxActMs != 0U && icm_elapsed_ms(nowMs, g_lastPbusRxActMs) <= 2500UL);
                if (tp.pbus_ok != 0U) {
                    g_lastPbusRxActMs     = nowMs;
                    g_lastDirectPbusRpm   = tp.rpm;
                    g_lastDirectPbusRpmMs = nowMs;
                    if (tp.rpm > 0U || !g_core0Snap.ibusOk) {
                        g_core0Snap.rpm = tp.rpm;
                    }
                    updateParkedTelemetryTrack(g_core0Snap, tp.speed_kph10, nowMs);
                }
                const bool c2Stale = !g_core0Snap.c2LinkOk ||
                                     (g_core0Snap.c2LastRxMs == 0U) ||
                                     (icm_elapsed_ms(nowMs, g_core0Snap.c2LastRxMs) > VehicleStateSnapshot::ICM_NODE_LINK_TIMEOUT_MS);
                if (c2Stale) {
                    g_core0Snap.rpm         = tp.rpm;
                    g_core0Snap.speedKph10  = tp.speed_kph10;
                    g_core0Snap.coolantC    = tp.coolant_c;
                    g_core0Snap.atfC        = tp.atf_c;
                    g_core0Snap.gearPrndm   = tp.gear_prndm;
                    g_core0Snap.boostPct    = tp.boost_pct;
                    g_core0Snap.boostPsi    = (hdr.payload_len >= 22U)
                                                  ? (static_cast<float>(tp.boost_psi_x10) * 0.1f)
                                                  : (static_cast<float>(tp.boost_pct) * 0.25f);
                    g_core0Snap.crankStatus = tp.crank_status;
                    g_core0Snap.iatC        = tp.iat_c;
                    g_core0Snap.iatValid    = (tp.ext_flags & ICM_EXT_IAT_VALID) != 0U;
                }
            }
            break;

        case ICM_MSG_TELEM_FULL:
            if (hdr.payload_len >= 44U) {
                IcmTelemFullPayload t{};
                t.iat_c = -99;
                const size_t copyLen = min<size_t>(hdr.payload_len, sizeof(t));
                memcpy(&t, payload, copyLen);
                const bool directC1Fresh = (g_core0Snap.c1LastRxMs != 0U) &&
                                           (icm_elapsed_ms(nowMs, g_core0Snap.c1LastRxMs) <= VehicleStateSnapshot::ICM_NODE_LINK_TIMEOUT_MS);
                g_core0Snap.c2LinkOk     = true;
                g_core0Snap.c2LastRxMs   = nowMs;
                g_core0Snap.c1LinkOk     = (t.c6_1_link_ok != 0U) || directC1Fresh;
                if (t.c6_1_link_ok != 0U) g_core0Snap.c1LastRxMs = nowMs;
                if (t.pbus_ok != 0U) g_lastPbusRxActMs = nowMs;
                if (t.ibus_ok != 0U) g_lastIbusRxActMs = nowMs;
                g_core0Snap.pbusOk       = g_core0Snap.c1LinkOk &&
                                           ((t.pbus_ok != 0U) ||
                                            (g_lastPbusRxActMs != 0U && icm_elapsed_ms(nowMs, g_lastPbusRxActMs) <= 2500UL));
                g_core0Snap.ibusOk       = g_core0Snap.c2LinkOk &&
                                           ((t.ibus_ok != 0U) ||
                                            (g_lastIbusRxActMs != 0U && icm_elapsed_ms(nowMs, g_lastIbusRxActMs) <= 2500UL));
                if (t.rpm > 0U) {
                    g_core0Snap.rpm = t.rpm;
                } else if (g_lastDirectPbusRpmMs != 0U && icm_elapsed_ms(nowMs, g_lastDirectPbusRpmMs) <= 600UL) {
                    g_core0Snap.rpm = g_lastDirectPbusRpm;
                } else if (g_lastDirectIbusRpmMs != 0U && icm_elapsed_ms(nowMs, g_lastDirectIbusRpmMs) <= 1000UL) {
                    g_core0Snap.rpm = g_lastDirectIbusRpm;
                } else {
                    g_core0Snap.rpm = 0U;
                }
                g_core0Snap.speedKph10   = t.speed_kph10;
                if (t.pbus_ok != 0U || t.ibus_ok != 0U) {
                    updateParkedTelemetryTrack(g_core0Snap, t.speed_kph10, nowMs);
                }
                g_core0Snap.coolantC     = t.coolant_c;
                g_core0Snap.ambientC     = t.ambient_c;
                g_core0Snap.atfC         = t.atf_c;
                g_core0Snap.iatC         = t.iat_c;
                g_core0Snap.iatValid     = (t.ext_flags & ICM_EXT_IAT_VALID) != 0U;
                g_core0Snap.reverseActive= (t.ext_flags & ICM_EXT_REVERSE_ACTIVE) != 0U;
                g_core0Snap.scanBusy     = (t.ext_flags & ICM_EXT_SCAN_BUSY) != 0U;
                g_core0Snap.remFuelPct   = t.rem_fuel_pct;
                g_core0Snap.usedFuelMl   = t.used_fuel_ml;
                g_core0Snap.boostPct     = t.boost_pct;
                if (t.boost_pct > g_core0Snap.peakBoostPct) {
                    g_core0Snap.peakBoostPct = t.boost_pct;
                }
                g_core0Snap.boostPsi = (hdr.payload_len >= 46U)
                                           ? (static_cast<float>(t.boost_psi_x10) * 0.1f)
                                           : (static_cast<float>(t.boost_pct) * 0.25f);
                // Last-pull auto-resetting Peak Boost state machine:
                // - Rising >= BOOST_PULL_START_PSI (1.5 PSI) from idle begins a new pull
                // - Dropping <= BOOST_PULL_END_PSI (0.5 PSI) continuously for BOOST_PULL_HOLD_MS (1.5 s) latches pull peak
                if (!g_boostPullActive) {
                    if (g_core0Snap.boostPsi >= BOOST_PULL_START_PSI) {
                        g_boostPullActive        = true;
                        g_boostLowSinceMs        = 0U;
                        g_core0Snap.peakBoostPsi = g_core0Snap.boostPsi;
                    }
                } else {
                    if (g_core0Snap.boostPsi > g_core0Snap.peakBoostPsi) {
                        g_core0Snap.peakBoostPsi = g_core0Snap.boostPsi;
                    }
                    if (g_core0Snap.boostPsi <= BOOST_PULL_END_PSI) {
                        if (g_boostLowSinceMs == 0U) {
                            g_boostLowSinceMs = nowMs;
                        } else if ((nowMs - g_boostLowSinceMs) >= BOOST_PULL_HOLD_MS) {
                            g_boostPullActive = false;
                            g_boostLowSinceMs = 0U;
                        }
                    } else {
                        g_boostLowSinceMs = 0U;
                    }
                }
                g_core0Snap.doorMask     = t.door_mask;
                g_core0Snap.gearPrndm    = t.gear_prndm;
                g_core0Snap.instBrt      = t.inst_brt;
                g_core0Snap.rtcYear      = t.rtc_year;
                g_core0Snap.rtcMonth     = t.rtc_month;
                g_core0Snap.rtcDay       = t.rtc_day;
                g_core0Snap.rtcHour      = t.rtc_hour;
                g_core0Snap.rtcMin       = t.rtc_min;
                g_core0Snap.rtcSec       = t.rtc_sec;
                g_core0Snap.rtcStat      = t.rtc_stat;
                g_core0Snap.ign060Word   = t.ign_060_word;
                g_core0Snap.batteryMv    = t.battery_mv;
#ifdef BATT_VOLT_ADC_PIN
                if (g_core0Snap.batteryMv == 0U) {
                    const uint32_t mv = static_cast<uint32_t>(analogReadMilliVolts(BATT_VOLT_ADC_PIN));
                    g_core0Snap.batteryMv = static_cast<uint16_t>(lroundf(static_cast<float>(mv) * BATT_VOLT_ADC_SCALE));
                }
#endif
                g_core0Snap.keyOutRemSec = t.key_out_rem_sec;
                g_core0Snap.dtcCount     = (dtcStoreCount() > 0U)
                                               ? static_cast<uint8_t>(min<size_t>(255U, dtcStoreCount()))
                                               : t.dtc_count;
                g_core0Snap.statusBits   = t.status_bits;
                g_core0Snap.telltaleBits = t.telltale_bits;
                g_core0Snap.dashFbFlags  = t.dash_fb_flags;
                g_core0Snap.crankStatus  = t.crank_status;
                g_core0Snap.nightPanel   = (t.status_bits & ICM_TEL_NIGHT_PANEL) != 0U;
                g_core0Snap.espOffActive = (t.status_bits & ICM_TEL_ESP_OFF_ACTIVE) != 0U;
                g_core0Snap.unitCfg      = (t.dash_fb_flags & ICM_DFB_UNIT_IMPERIAL) ? 0x20U : 0x10U;
                g_core0Snap.doorLockMask = (t.dash_fb_flags & ICM_DFB_LOCK_DRV_FIRST) ? 0x10U : 0x00U;
                g_core0Snap.ptMode = getUsbPassthroughMode();
                updateSdRtcStamp(t.rtc_year, t.rtc_month, t.rtc_day, t.rtc_hour, t.rtc_min, t.rtc_sec);
                updateMpgModel(g_core0Snap, nowMs);
                const bool awake = (g_core0Snap.powerMode != ICM_PWR_SLEEP_OFF) || (t.ign_060_word != 0U);
                if (awake) {
                    g_core0WasCarAwake = true;
                    notifySdBusAwake();
                } else if (g_core0WasCarAwake && ((t.status_bits & ICM_TEL_SID_SLEEPING) != 0U)) {
                    g_core0WasCarAwake = false;
                    requestSdSleepClose();
                }
            }
            break;

        case ICM_MSG_TELEM_T8_LIVE:
            if (hdr.payload_len == sizeof(IcmTelemT8LivePayload)) {
                IcmTelemT8LivePayload t8{};
                memcpy(&t8, payload, sizeof(t8));
                g_core0Snap.t8LiveFlags = t8.flags;
                g_core0Snap.t8IgnDegX10 = t8.ign_deg_x10;
                memcpy(g_core0Snap.t8KnkCnt, t8.knk_cnt, sizeof(t8.knk_cnt));
                memcpy(g_core0Snap.t8MissfCnt, t8.missf_cnt, sizeof(t8.missf_cnt));
                if ((t8.flags & ICM_T8_LIVE_POLL_ERR) != 0U && t8.err_seq != g_lastT8ErrSeq) {
                    g_lastT8ErrSeq = t8.err_seq;
                    char errTxt[36];
                    if (t8.last_nrc != 0U) {
                        snprintf(errTxt, sizeof(errTxt), "0x7E8 NRC 0x%02X", static_cast<unsigned>(t8.last_nrc));
                    } else {
                        snprintf(errTxt, sizeof(errTxt), "0x7E8 TIMEOUT");
                    }
                    icm2_notify_error(ERR_SRC_T8_POLL, t8.last_nrc, errTxt);
                }
            }
            break;

        case ICM_MSG_VIN:
            if (hdr.payload_len == sizeof(IcmVinPayload)) {
                IcmVinPayload v{};
                memcpy(&v, payload, sizeof(v));
                memcpy(g_core0Snap.vin, v.vin, 18U);
                saabDiagOnBroadcastVin(v.vin);
            }
            break;

        case ICM_MSG_MARRIAGE_SYNC:
            if (hdr.payload_len == sizeof(IcmMarriageSyncPayload)) {
                IcmMarriageSyncPayload ms{};
                memcpy(&ms, payload, sizeof(ms));
                if (ms.married != 0U) {
                    g_core0Snap.statusBits |= ICM_TEL_MARRIED_045;
                } else {
                    g_core0Snap.statusBits &= static_cast<uint16_t>(~ICM_TEL_MARRIED_045);
                }
                g_core0Snap.marriageCodeA = ms.code_a;
                if (ms.vin[0] != '\0') {
                    memcpy(g_core0Snap.vin, ms.vin, 18U);
                    g_core0Snap.vin[17] = '\0';
                }
                saveS3MarriageNvsIfChanged(ms.married != 0U, ms.code_a, g_core0Snap.vin);
            }
            break;

        case ICM_MSG_HPD_STATUS:
            if (hdr.payload_len == sizeof(IcmHpdStatusPayload)) {
                IcmHpdStatusPayload hs{};
                memcpy(&hs, payload, sizeof(hs));
                g_core0Snap.hpdOk = (hs.link_ok != 0U);
            }
            break;

        case ICM_MSG_LOG_FLUSH:
            requestSdFlush();
            break;

        case ICM_MSG_IMMO_LOG:
            if (hdr.payload_len == sizeof(IcmImmoLogPayload)) {
                DiagLogRecord d{};
                d.kind  = DIAG_REC_IMMO;
                d.ts_ms = nowMs;
                memcpy(&d.u.immo, payload, sizeof(IcmImmoLogPayload));
                g_diagRing.push(d);
            }
            break;

        case ICM_MSG_OBUS_EVENT:
            if (hdr.payload_len == sizeof(IcmObusEventPayload)) {
                IcmObusEventPayload oe{};
                memcpy(&oe, payload, sizeof(oe));
                g_core0Snap.obusQueries++;
                if (oe.was_rejected != 0U) g_core0Snap.obusRejects++;
                g_core0Snap.obusLastReqId = oe.req_id;
                g_core0Snap.obusLastSid   = oe.sid;
                g_core0Snap.obusLastNrc   = oe.nrc_code;
                DiagLogRecord d{};
                d.kind   = DIAG_REC_OBUS;
                d.ts_ms  = nowMs;
                d.u.obus = oe;
                g_diagRing.push(d);
            }
            break;

        case ICM_MSG_DIAG_DTC:
            if (hdr.payload_len == sizeof(IcmDiagDtcPayload)) {
                IcmDiagDtcPayload d{};
                memcpy(&d, payload, sizeof(d));
                dtcStoreAdd(d);
                g_core0Snap.dtcCount = static_cast<uint8_t>(min<size_t>(255U, dtcStoreCount()));
            }
            break;

        case ICM_MSG_DIAG_DONE:
            if (hdr.payload_len == sizeof(IcmDiagDonePayload)) {
                IcmDiagDonePayload done{};
                memcpy(&done, payload, sizeof(done));
                if (done.bus_id == ICM_BUS_PBUS) {
                    g_waitDiagP               = false;
                    g_core0Snap.dtcEcusHeardP = done.ecus_heard;
                    if (done.op_result != 0U) g_core0Snap.dtcLastOpResult = done.op_result;
                } else if (done.bus_id == ICM_BUS_IBUS) {
                    g_waitDiagI               = false;
                    g_core0Snap.dtcEcusHeardI = done.ecus_heard;
                    if (done.op_result != 0U) g_core0Snap.dtcLastOpResult = done.op_result;
                }
                if (!g_waitDiagP && !g_waitDiagI) {
                    g_core0Snap.dtcScanRunning  = false;
                    g_core0Snap.dtcClearRunning = false;
                    g_core0Snap.dtcOpEndMs      = 0U;
                    if (done.cmd == ICM_DIAG_CLEAR_ALL && done.op_result == 0U) {
                        dtcStoreClearAll();
                        g_core0Snap.dtcCount = 0U;
                    } else if (done.cmd == ICM_DIAG_SCAN_ALL) {
                        const uint16_t totalHeard = static_cast<uint16_t>(g_core0Snap.dtcEcusHeardP) +
                                                    static_cast<uint16_t>(g_core0Snap.dtcEcusHeardI);
                        if (totalHeard > 0U) {
                            // Auto-export timestamped CSV whenever the scan heard from at least one ECU (0 or N DTCs)
                            requestDtcCsvExport();
                        } else {
                            icm2_notify_error(ERR_SRC_CAN_BUS, 0xA9U, "NO ECU RESPONSE", true);
                        }
                    }
                }
            }
            break;

        default:
            break;
    }

    if (!wasC1 && g_core0Snap.c1LinkOk) {
        g_sidRenderer.onPeerReconnect();
    }
    if ((!wasC2 && g_core0Snap.c2LinkOk) || (!wasC1 && g_core0Snap.c1LinkOk)) {
        writeSnapshot(g_core0Snap);
    }
}

void drainUiCommands() {
    UiOutboundCmd cmd{};
    while (g_uiCmdQueue && xQueueReceive(g_uiCmdQueue, &cmd, 0) == pdTRUE) {
        switch (cmd.type) {
            case UI_CMD_DASH_BTN:
                if (cmd.data.dashBtn.button_id == ICM_BTN_CLEAR) {
                    g_sidRenderer.onClearPressed(millis());
                }
                g_router.send(ICM_NODE_C6_IBUS_RTC, ICM_MSG_ICM2_BUTTON, ICM_FLAG_HIGH_PRIO,
                              &cmd.data.dashBtn, sizeof(cmd.data.dashBtn));
                break;

            case UI_CMD_CUSTOM_310: {
                g_core0Snap.unitCfg      = cmd.data.custom310.unit_cfg;
                g_core0Snap.doorLockMask = cmd.data.custom310.door_lock_mask;
                const bool hasTempOvr    = (cmd.data.custom310.frame_0x310[7] & 0x80U) != 0U;
                if (hasTempOvr) {
                    g_core0Snap.tempUnitF = (cmd.data.custom310.frame_0x310[7] & 0x01U) != 0U;
                }
                if (!isFlashSafeActive() && !flasherBusSessionActive() && !saabDiagBusSessionActive()) {
                    const uint8_t mIdx = cmd.data.custom310.frame_0x310[1];
                    const Icm2Market mkt = (mIdx == 0U) ? Icm2Market::EU_METRIC
                                         : (mIdx == 1U) ? Icm2Market::UK_MIXED
                                                        : Icm2Market::US_2006;
                    const uint8_t accMode = cmd.data.custom310.frame_0x310[2] & 0x03U;
                    {
                        Spi2Guard guard(true);
                        if (hasTempOvr) {
                            g_icm2.setGlobalTempUnitF(g_core0Snap.tempUnitF, false);
                        }
                        g_icm2.setMarketAndAcc(mkt, g_vehicleCfg.accFan, g_vehicleCfg.accTempNibble,
                                               accMode, g_vehicleCfg.accAirDist, false);
                    }
                    // When Bus Mode is ACTIVE, transmit normal-mode 0x310 with the updated °F / °C unit bits
                    // so the physical 12758248CA ACC LCD syncs immediately; remain 100% silent in PASSIVE.
                    if (!s3Icm2PassiveMode()) {
                        (void)accNormalIbusTxCb(0x310U, 8U, g_icm2.tx310);
                    }
                }
                if (!s3Icm2PassiveMode()) {
                    g_router.send(ICM_NODE_C6_IBUS_RTC, ICM_MSG_ICM2_CUSTOM_310, ICM_FLAG_HIGH_PRIO,
                                  &cmd.data.custom310, sizeof(cmd.data.custom310));
                }
                break;
            }

            case UI_CMD_RTC_SET: {
                const uint32_t nowMs = millis();
                g_router.send(ICM_NODE_C6_IBUS_RTC, ICM_MSG_RTC_SET, ICM_FLAG_HIGH_PRIO,
                              &cmd.data.rtcSet, sizeof(cmd.data.rtcSet));
                g_core0Snap.rtcYear  = cmd.data.rtcSet.year;
                g_core0Snap.rtcMonth = cmd.data.rtcSet.month;
                g_core0Snap.rtcDay   = cmd.data.rtcSet.day;
                g_core0Snap.rtcHour  = static_cast<int8_t>(cmd.data.rtcSet.hour);
                g_core0Snap.rtcMin   = static_cast<int8_t>(cmd.data.rtcSet.minute);
                g_core0Snap.rtcSec   = static_cast<int8_t>(cmd.data.rtcSet.second);
                g_core0Snap.rtcStat  = 2U;
                updateSdRtcStamp(g_core0Snap.rtcYear, g_core0Snap.rtcMonth, g_core0Snap.rtcDay,
                                 g_core0Snap.rtcHour, g_core0Snap.rtcMin, g_core0Snap.rtcSec);
                g_sidRenderer.forceImmediateRefresh(g_core0Snap, &g_router, nowMs);
                writeSnapshot(g_core0Snap);
                break;
            }

            case UI_CMD_HPD_BRT:
                if (g_core0Snap.c2LinkOk && g_core0Snap.c1LinkOk) {
                    g_router.send(ICM_NODE_C6_PBUS_HPD, ICM_MSG_HPD_ICON_BRT, ICM_FLAG_HIGH_PRIO,
                                  &cmd.data.hpdBrt, sizeof(cmd.data.hpdBrt));
                }
                break;

            case UI_CMD_LOG_FLUSH:
                requestSdFlush();
                break;

            case UI_CMD_SD_TOGGLE:
                toggleSdLogging();
                g_logStartUartDrops = g_router.uartDrops() + g_router.seqDrops();
                break;

            case UI_CMD_SD_SET_MODE:
                setSdLoggingMode(static_cast<SdLoggingMode>(cmd.data.u8Val));
                g_logStartUartDrops = g_router.uartDrops() + g_router.seqDrops();
                break;

            case UI_CMD_RESET_TRIP:
                g_core0Snap.tripMiles    = 0.0f;
                g_core0Snap.tripFuelGal  = 0.0f;
                g_core0Snap.avgMpg       = 0.0f;
                g_core0Snap.peakBoostPct = 0U;
                g_core0Snap.peakBoostPsi = 0.0f;
                g_boostPullActive        = false;
                g_boostLowSinceMs        = 0U;
                g_recentMiles            = 0.0f;
                g_recentGal              = 0.0f;
                g_sidRenderer.onTripReset(millis());
                saveTripStateNvs(g_core0Snap, g_sidRenderer, millis());
                break;

            case UI_CMD_RESET_PEAK_BOOST:
                g_core0Snap.peakBoostPct = 0U;
                g_core0Snap.peakBoostPsi = 0.0f;
                g_boostPullActive        = false;
                g_boostLowSinceMs        = 0U;
                break;

            case UI_CMD_SID_ACTION: {
                const SidUiActionPayload& sa = cmd.data.sidAct;
                if (sa.action == SID_ACT_NEXT_PAGE) {
                    g_sidRenderer.nextPage();
                } else if (sa.action == SID_ACT_PREV_PAGE) {
                    g_sidRenderer.prevPage();
                } else if (sa.action == SID_ACT_SET_PAGE) {
                    g_sidRenderer.setPage(sa.pageIdx);
                } else if (sa.action == SID_ACT_CLEAR) {
                    g_sidRenderer.onClearPressed(millis());
                } else if (sa.action == SID_ACT_CLEAR_ALL) {
                    g_sidRenderer.onClearAllPressed(millis());
                } else if (sa.action == SID_ACT_SELECT) {
                    g_sidRenderer.onSelectPressed(millis());
                } else if (sa.action == SID_ACT_SPEED_WARN_DELTA) {
                    g_sidRenderer.adjustSpeedWarn(sa.deltaVal);
                } else if (sa.action == SID_ACT_SET_SPEED_WARN) {
                    g_sidRenderer.setSpeedWarn(sa.pageIdx);
                } else if (sa.action == SID_ACT_SET_SPEED_WARN_EN) {
                    g_sidRenderer.setSpeedWarnEnabled(sa.speedWarnEnabled != 0U);
                } else if (sa.action == SID_ACT_TOGGLE_SPEED_WARN) {
                    g_sidRenderer.toggleSpeedWarnEnabled();
                } else if (sa.action == SID_ACT_WAKE) {
                    g_sidRenderer.onWakeRequest(millis());
                } else if (sa.action == SID_ACT_SYNC_PREFS) {
                    const bool useTempF   = (sa.tempUnitF != 0U);
                    g_core0Snap.tempUnitF = useTempF;
                    g_icm2.setGlobalTempUnitF(useTempF, false);
                    g_sidRenderer.syncUiPrefs(sa.audioSrc, sa.clock24h != 0U,
                                              sa.nightPanel != 0U, sa.manualBrt, sa.unitModeIdx,
                                              sa.sidTransMode != 0U, useTempF);
                } else if (sa.action == SID_ACT_SET_OVERTEMP) {
                    g_sidRenderer.setVehicleAlertFlags(sa.overTempFlags, sa.coolantF, sa.iatF, sa.atfF);
                }
                break;
            }

            case UI_CMD_SPECIAL_CFG: {
                const uint8_t newDbg = cmd.data.specialCfg.debug_mode;
                const uint8_t newTxf = static_cast<uint8_t>(cmd.data.specialCfg.bus_tx_flags & 0x7FU);
                const bool changed   = (newDbg != g_s3DebugMode) || (newTxf != g_s3BusTxFlags);
                g_s3DebugMode  = newDbg;
                g_s3BusTxFlags = newTxf;
                g_icm2.responderEnabled = !s3Icm2PassiveMode() && ((g_s3BusTxFlags & ICM_BUSTX_VIRTUAL_OBUS) != 0U);
                if (changed) saveS3BusCfgNvs();   // Tech 2 / FLASHER soft-reboots reuse the live session role gating
                if (!g_sysSleeping || changed) {
                    wakeS3CobsLinkIfSleeping(millis());
                    g_router.send(ICM_NODE_BROADCAST, ICM_MSG_SPECIAL_CFG, ICM_FLAG_HIGH_PRIO,
                                  &cmd.data.specialCfg, sizeof(cmd.data.specialCfg));
                }
                break;
            }

            case UI_CMD_CRANK: {
                const uint32_t nowMs = millis();
                if (cmd.data.crankCmd.action == ICM_CRANK_STOP) {
                    if (g_core0Snap.c2LinkOk || g_core0Snap.c1LinkOk) {
                        g_router.send(ICM_NODE_C6_PBUS_HPD, ICM_MSG_CRANK_CMD, ICM_FLAG_HIGH_PRIO,
                                      &cmd.data.crankCmd, sizeof(cmd.data.crankCmd));
                    }
                    break;
                }
                const bool linksOk       = g_core0Snap.c2LinkOk && g_core0Snap.c1LinkOk &&
                                           g_core0Snap.pbusOk && g_core0Snap.ibusOk;
                const bool busIdle       = !isFlashSafeActive() && !flasherBusSessionActive() && !saabDiagBusSessionActive();
                const bool keyOn         = (g_core0Snap.powerMode >= ICM_PWR_IGN_ON) ||
                                           ((g_core0Snap.powerFlags & ICM_PWR_FLG_IGN_ON) != 0U) ||
                                           ((g_core0Snap.statusBits & ICM_TEL_IGN_ON) != 0U);
                const bool speedZeroHeld = (g_core0Snap.speedKph10 == 0U) && (g_core0Snap.zeroSpeedSinceMs != 0U) &&
                                           (icm_elapsed_ms(nowMs, g_core0Snap.zeroSpeedSinceMs) >= 500UL);
                const bool gearParked    = (!g_core0Snap.reverseActive) &&
                                           (g_core0Snap.gearPrndm == 0U || g_core0Snap.gearPrndm == 1U || g_core0Snap.gearPrndm == 3U);
                const bool rpmBelowCut   = (g_core0Snap.rpm < PUSH_START_RPM_CUTOFF);
                if (linksOk && busIdle && keyOn && speedZeroHeld && gearParked && rpmBelowCut) {
                    wakeS3CobsLinkIfSleeping(nowMs);
                    g_router.send(ICM_NODE_C6_PBUS_HPD, ICM_MSG_CRANK_CMD, ICM_FLAG_HIGH_PRIO,
                                  &cmd.data.crankCmd, sizeof(cmd.data.crankCmd));
                } else if ((g_core0Snap.c2LinkOk || g_core0Snap.c1LinkOk) &&
                           ((g_core0Snap.crankStatus & ICM_CRANK_ST_ACTIVE) != 0U)) {
                    IcmCrankCmdPayload stopCmd{ ICM_CRANK_STOP, cmd.data.crankCmd.hold_seq, 0U };
                    g_router.send(ICM_NODE_C6_PBUS_HPD, ICM_MSG_CRANK_CMD, ICM_FLAG_HIGH_PRIO,
                                  &stopCmd, sizeof(stopCmd));
                }
                break;
            }

            case UI_CMD_DIAG_CMD: {
                if (flasherBusSessionActive() || saabDiagBusSessionActive()) {   // SD flasher or SAAB DIAG owns the bus
                    g_core0Snap.dtcScanRunning  = false;
                    g_core0Snap.dtcClearRunning = false;
                    g_core0Snap.dtcLastOpResult = 2U;
                    break;
                }
                if (cmd.data.diagCmd.cmd == ICM_DIAG_CLEAR_ALL && g_core0Snap.rpm != 0U) {
                    g_core0Snap.dtcScanRunning  = false;
                    g_core0Snap.dtcClearRunning = false;
                    g_core0Snap.dtcOpEndMs      = 0U;
                    g_core0Snap.dtcLastOpResult = 1U;
                    break;
                }
                const uint32_t nowMs = millis();
                wakeS3CobsLinkIfSleeping(nowMs);
                g_diagActiveCmd = cmd.data.diagCmd.cmd;
                g_diagStartMs   = nowMs;
                g_core0Snap.dtcOpEndMs      = nowMs + 8000UL;
                g_core0Snap.dtcLastOpResult = 0U;
                if (cmd.data.diagCmd.cmd == ICM_DIAG_SCAN_ALL) {
                    dtcStoreBeginScan();
                    g_core0Snap.dtcCount        = 0U;
                    g_core0Snap.dtcEcusHeardP   = 0U;
                    g_core0Snap.dtcEcusHeardI   = 0U;
                    g_core0Snap.dtcScanRunning  = true;
                    g_core0Snap.dtcClearRunning = false;
                } else if (cmd.data.diagCmd.cmd == ICM_DIAG_CLEAR_ALL) {
                    g_core0Snap.dtcClearRunning = true;
                    g_core0Snap.dtcScanRunning  = false;
                }
                g_waitDiagP = ((cmd.data.diagCmd.bus_mask & 0x01U) != 0U) && g_core0Snap.c1LinkOk;
                g_waitDiagI = ((cmd.data.diagCmd.bus_mask & 0x02U) != 0U) && g_core0Snap.c2LinkOk;
                if (g_waitDiagP) {
                    g_router.send(ICM_NODE_C6_PBUS_HPD, ICM_MSG_DIAG_CMD, ICM_FLAG_HIGH_PRIO,
                                  &cmd.data.diagCmd, sizeof(cmd.data.diagCmd));
                }
                if (g_waitDiagI) {
                    g_router.send(ICM_NODE_C6_IBUS_RTC, ICM_MSG_DIAG_CMD, ICM_FLAG_HIGH_PRIO,
                                  &cmd.data.diagCmd, sizeof(cmd.data.diagCmd));
                }
                if (!g_waitDiagP && !g_waitDiagI) {
                    g_core0Snap.dtcScanRunning  = false;
                    g_core0Snap.dtcClearRunning = false;
                    g_core0Snap.dtcOpEndMs      = 0U;
                    g_core0Snap.dtcLastOpResult = 2U;
                    icm2_notify_error(ERR_SRC_C6_LINK, 0xA9U, "C6 CAN BRIDGE OFFLINE", true);
                }
                break;
            }

            case UI_CMD_DTC_SAVE_CSV:
                requestDtcCsvExport();
                break;

            case UI_CMD_PASSTHROUGH_SET: {
                const UsbPassthroughMode pt = static_cast<UsbPassthroughMode>(cmd.data.u8Val);
                if (pt != PT_OFF && (flasherBusSessionActive() || saabDiagBusSessionActive())) break;   // never share the bus
                const uint32_t nowMs = millis();
                if (pt != PT_OFF) {
                    wakeS3CobsLinkIfSleeping(nowMs);
                }
                setUsbPassthroughMode(pt);
                if (pt != PT_OFF) {
                    // Flash-Safe Mode: stop SD logging, stop cranking, stop windows & pause SID-HPD stream
                    if (g_core0Snap.c2LinkOk) {
                        IcmWindowCtrlPayload stopWin{ ICM_WIN_DDM, ICM_WIN_STOP, 0U };
                        g_router.send(ICM_NODE_C6_IBUS_RTC, ICM_MSG_WINDOW_CTRL, ICM_FLAG_HIGH_PRIO,
                                      &stopWin, sizeof(stopWin));
                    }
                    if (g_core0Snap.c2LinkOk && g_core0Snap.c1LinkOk) {
                        IcmCrankCmdPayload stopCmd{ ICM_CRANK_STOP, 0U, 0U };
                        g_router.send(ICM_NODE_C6_PBUS_HPD, ICM_MSG_CRANK_CMD, ICM_FLAG_HIGH_PRIO,
                                      &stopCmd, sizeof(stopCmd));
                    }
                    dashCanCtrlSetStartHold(g_router, g_core0Snap, false, nowMs);
                    setSdLoggingMode(LOG_OFF);
                    g_sidRenderer.setPaused(true);
                } else {
                    g_sidRenderer.setPaused(false);
                    const bool carActuallyAwake = (g_core0Snap.powerMode != ICM_PWR_SLEEP_OFF) ||
                                                  (g_core0Snap.ign060Word != 0U) ||
                                                  g_core0Snap.ibusOk || g_core0Snap.pbusOk;
                    if (carActuallyAwake && !g_sysSleeping) {
                        g_sidRenderer.forceImmediateRefresh(g_core0Snap, &g_router, nowMs);
                    } else {
                        g_sidRenderer.restoreAfterStandalone(false, ICM_PWR_SLEEP_OFF, nowMs);
                    }
                }
                break;
            }

            case UI_CMD_BUS_MODE: {
                g_uiBusMode = cmd.data.busMode;
                g_sidRenderer.setUiOverrides(
                    (g_uiBusMode.mode_flags & ICM_UIBUS_OVR_QSCAN_SCR) != 0U,
                    (g_uiBusMode.mode_flags & ICM_UIBUS_OVR_TECH2_MODAL) != 0U,
                    (g_uiBusMode.mode_flags & ICM_UIBUS_OVR_FLASHER_SCR) != 0U);
                if (getUsbPassthroughMode() != PT_OFF || g_waitDiagP || g_waitDiagI ||
                    flasherBusSessionActive() || saabDiagBusSessionActive()) {
                    g_uiBusMode.mode_flags &= static_cast<uint8_t>(~ICM_UIBUS_POLL_T8_CARD7);
                }
                g_uiBusMode.seq++;
                const uint32_t nowMs = millis();
                g_lastBusModeTxMs = nowMs;
                if ((g_uiBusMode.mode_flags & ICM_UIBUS_SCREEN_AWAKE) != 0U && g_sysSleeping) {
                    wakeS3CobsLinkIfSleeping(nowMs);
                }
                if (!isFlashSafeActive() && !g_sysSleeping) {
                    g_router.send(ICM_NODE_BROADCAST, ICM_MSG_UI_BUS_MODE, ICM_FLAG_HIGH_PRIO,
                                  &g_uiBusMode, sizeof(g_uiBusMode));
                }
                break;
            }

            case UI_CMD_WINDOW_CTRL:
                if ((getUsbPassthroughMode() == PT_OFF && !flasherBusSessionActive() && !saabDiagBusSessionActive()) ||
                    cmd.data.winCtrl.dir == ICM_WIN_STOP) {
                    g_router.send(ICM_NODE_C6_IBUS_RTC, ICM_MSG_WINDOW_CTRL, ICM_FLAG_HIGH_PRIO,
                                  &cmd.data.winCtrl, sizeof(cmd.data.winCtrl));
                }
                break;

            case UI_CMD_MARRIAGE_SYNC:
                if (!isFlashSafeActive()) {
                    if (cmd.data.marSync.action == ICM_MAR_ACT_VIRGINIZE) {
                        Spi2Guard guard(true);
                        g_icm2.resetToVirgin(g_vehicleCfg.market);
                        persistIcm2Eeprom(g_icm2.eep);
                    }
                    g_router.send(ICM_NODE_BROADCAST, ICM_MSG_MARRIAGE_SYNC, ICM_FLAG_HIGH_PRIO,
                                  &cmd.data.marSync, sizeof(cmd.data.marSync));
                }
                break;

            case UI_CMD_DASH_START: {
                const bool hold = (cmd.data.u8Val != 0U) && !isFlashSafeActive() &&
                                  !flasherBusSessionActive() && !saabDiagBusSessionActive();
                dashCanCtrlSetStartHold(g_router, g_core0Snap, hold, millis());
                break;
            }

            case UI_CMD_TRUNK_RELEASE:
                if (!isFlashSafeActive() && !flasherBusSessionActive() && !saabDiagBusSessionActive()) {
                    dashSendTrunkRelease(g_router, g_core0Snap, millis());
                }
                break;

            case UI_CMD_AUDIO_TICK:
                if (cmd.data.u8Val == 2U) {
                    if (g_core0Snap.c2LinkOk && !flasherBusSessionActive() && !saabDiagBusSessionActive() && !isFlashSafeActive()) {
                        IcmChimePayload ch{};
                        ch.chime_type     = ICM_CHIME_WARNING_DING;
                        ch.on_duration_ms = 240U;
                        g_router.send(ICM_NODE_C6_IBUS_RTC, ICM_MSG_CHIME_EVENT, ICM_FLAG_HIGH_PRIO, &ch, sizeof(ch));
                    }
                    break;
                }
#if ENABLE_CHIME_SPEAKER
                if (g_core0Snap.c2LinkOk && !flasherBusSessionActive() && !saabDiagBusSessionActive() && !isFlashSafeActive()) {
                    IcmChimePayload ch{};
                    ch.chime_type     = ICM_CHIME_BLINK_CLICK;
                    ch.on_duration_ms = (cmd.data.u8Val != 0U) ? 14U : 8U;
                    g_router.send(ICM_NODE_C6_IBUS_RTC, ICM_MSG_CHIME_EVENT, ICM_FLAG_NONE, &ch, sizeof(ch));
                }
#else
                (void)cmd;
#endif
                break;
        }
    }
}

void taskUartRxTx(void* param) {
    (void)param;
    uint32_t lastHbMs       = 0;
    uint32_t lastSnapMs     = 0;
    uint32_t lastDiagMs     = 0;
    uint32_t lastC1ResyncMs = 0;
    uint8_t  prevStreamMask = 0xFFU;

    while (true) {
        if (g_uartQuiescingForReboot) {
            vTaskDelay(pdMS_TO_TICKS(10));
            continue;
        }
        g_router.poll(onLocalPacket, nullptr);
        drainUiCommands();
        const uint32_t nowMs = millis();

        const bool busyFlash = isFlashSafeActive() || flasherBusSessionActive() || saabDiagBusSessionActive();
        if (g_sysSleeping && (busyFlash || isUsbCanStreamActive())) {
            wakeS3CobsLinkIfSleeping(nowMs);
        }
        if (!g_sysSleeping) {
            g_sidRenderer.tick(g_core0Snap, &g_router, nowMs);
        }
        flasherServiceUart(g_router);   // SD flasher CAN/bitrate packets (this task owns g_router)
        saabDiagServiceUart(g_router);  // Native SAAB DIAG CAN/HVWU/bitrate packets
        dashCanCtrlTick(g_router, g_core0Snap, busyFlash, nowMs);
        if (!isFlashSafeActive()) {
            const bool ignActive = !busyFlash &&
                                   ((g_core0Snap.powerMode >= ICM_PWR_IGN_ON) ||
                                    ((g_core0Snap.powerFlags & ICM_PWR_FLG_IGN_ON) != 0U));
            icm2CoexistTick(ignActive, true);
            if (!busyFlash && !g_sysSleeping) {
                tickVirginAutoProvision(nowMs, busyFlash);
            }
        }
        g_router.serviceTx();

        if ((g_waitDiagP || g_waitDiagI) && icm_elapsed_ms(nowMs, g_diagStartMs) >= 8000UL) {
            g_waitDiagP                 = false;
            g_waitDiagI                 = false;
            g_core0Snap.dtcScanRunning  = false;
            g_core0Snap.dtcClearRunning = false;
            g_core0Snap.dtcLastOpResult = 2U;
            g_core0Snap.dtcOpEndMs      = 0U;
            if ((g_core0Snap.dtcEcusHeardP + g_core0Snap.dtcEcusHeardI) == 0U) {
                icm2_notify_error(ERR_SRC_CAN_BUS, 0xA9U, "DTC SCAN TIMEOUT", true);
            }
        }

        if (!g_sysSleeping) {
            if (g_core0Snap.c2LinkOk && icm_elapsed_ms(nowMs, g_core0Snap.c2LastRxMs) > VehicleStateSnapshot::ICM_NODE_LINK_TIMEOUT_MS) {
                g_core0Snap.c2LinkOk = false;
                g_core0Snap.ibusOk   = false;
                icm2_notify_error(ERR_SRC_C6_LINK, 2U, "C6_2 I-BUS LINK LOST");
            }
            if (g_core0Snap.c1LinkOk && icm_elapsed_ms(nowMs, g_core0Snap.c1LastRxMs) > VehicleStateSnapshot::ICM_NODE_LINK_TIMEOUT_MS) {
                g_core0Snap.c1LinkOk    = false;
                g_core0Snap.pbusOk      = false;
                g_core0Snap.rpm         = 0U;
                g_core0Snap.boostPsi    = 0.0f;
                g_core0Snap.crankStatus = 0U;
                g_core0Snap.iatValid    = false;
                g_core0Snap.iatC        = -99;
                icm2_notify_error(ERR_SRC_C6_LINK, 1U, "C6_1 P-BUS LINK LOST");
            }
            // Honest link states: heartbeat freshness + TWAI flags (not updated during coordinated sleep)
            icmS3LinkService(nowMs, g_core0Snap.c1LinkOk, g_core0Snap.c2LinkOk);
            if (icmS3TakeBusDiagPollRequest()) {
                g_router.send(ICM_NODE_BROADCAST, ICM_MSG_BUS_DIAG, ICM_FLAG_HIGH_PRIO, nullptr, 0U);
            }
        }

        // Boot-settle CRC gate: ignore cold-boot UART noise until 3000 ms elapsed AND >= 5 consecutive valid COBS packets
        const uint32_t rawS3Crc = g_router.crcErrors();
        const uint32_t rawC2Crc = g_c2BaselineSet ? g_core0Snap.c2CrcErrors : 0U;
        const uint32_t rawC1Crc = g_c1BaselineSet ? g_core0Snap.c1CrcErrors : 0U;
        const uint32_t simCrc   = getSimCrcErrors();
        if (!g_crcArmed) {
            g_crcBaseS3     = rawS3Crc;
            g_lastAckS3Crc  = rawS3Crc;
            if (g_c2BaselineSet) {
                g_crcBaseC2    = rawC2Crc;
                g_lastAckC2Crc = rawC2Crc;
            }
            if (g_c1BaselineSet) {
                g_crcBaseC1    = rawC1Crc;
                g_lastAckC1Crc = rawC1Crc;
            }
            g_core0Snap.bootCrcIgnored = g_crcBaseS3 + g_crcBaseC2 + g_crcBaseC1;
            if (nowMs >= 3000UL && g_c6Port.consecValidPackets() >= 5U) {
                g_crcArmed = true;
            }
        } else {
            if (rawS3Crc < g_lastAckS3Crc) g_lastAckS3Crc = rawS3Crc;
            if (rawC2Crc < g_lastAckC2Crc) g_lastAckC2Crc = rawC2Crc;
            if (rawC1Crc < g_lastAckC1Crc) g_lastAckC1Crc = rawC1Crc;
            const uint32_t dS3  = rawS3Crc - g_lastAckS3Crc;
            const uint32_t dC2  = rawC2Crc - g_lastAckC2Crc;
            const uint32_t dC1  = rawC1Crc - g_lastAckC1Crc;
            if (dS3 > 0U || dC2 > 0U || dC1 > 0U) {
                g_lastAckS3Crc = rawS3Crc;
                g_lastAckC2Crc = rawC2Crc;
                g_lastAckC1Crc = rawC1Crc;
                const uint32_t dTot = dS3 + dC2 + dC1;
                const uint32_t postTot = (rawS3Crc - g_crcBaseS3) +
                                         (rawC2Crc >= g_crcBaseC2 ? (rawC2Crc - g_crcBaseC2) : rawC2Crc) +
                                         (rawC1Crc >= g_crcBaseC1 ? (rawC1Crc - g_crcBaseC1) : rawC1Crc) +
                                         simCrc;
                uint16_t hopMask = 0U;
                if (dS3 > 0U) hopMask |= 0x01U;
                if (dC2 > 0U) hopMask |= 0x02U;
                if (dC1 > 0U) hopMask |= 0x04U;
                const char* hopStr = (hopMask == 0x01U) ? "S3"
                                   : (hopMask == 0x02U) ? "C6_2"
                                   : (hopMask == 0x04U) ? "C6_1"
                                                        : "MULTI";
                char msg[40];
                snprintf(msg, sizeof(msg), "%s +%lu (TOT:%lu)",
                         hopStr, static_cast<unsigned long>(dTot), static_cast<unsigned long>(postTot));
                icm2_notify_error(ERR_SRC_UART_CRC, hopMask, msg, false);
            }
        }
        if (simCrc > g_lastAckSimCrc) {
            const uint32_t dSim = simCrc - g_lastAckSimCrc;
            g_lastAckSimCrc = simCrc;
            const uint32_t postS3 = (rawS3Crc >= g_crcBaseS3) ? (rawS3Crc - g_crcBaseS3) : 0U;
            const uint32_t postC2 = (rawC2Crc >= g_crcBaseC2) ? (rawC2Crc - g_crcBaseC2) : 0U;
            const uint32_t postC1 = (rawC1Crc >= g_crcBaseC1) ? (rawC1Crc - g_crcBaseC1) : 0U;
            const uint32_t postTot = postS3 + postC2 + postC1 + simCrc;
            char msg[40];
            snprintf(msg, sizeof(msg), "SIM +%lu (TOT:%lu)",
                     static_cast<unsigned long>(dSim), static_cast<unsigned long>(postTot));
            icm2_notify_error(ERR_SRC_UART_CRC, 0x0010U, msg, true);
        }

        const SdLoggingMode lm = getSdLoggingMode();
        const bool sdOpen      = (lm != LOG_OFF) && !isSdSleepClosed();
        const bool wantPbus    = (sdOpen && (lm == LOG_PBUS || lm == LOG_BOTH)) || isUsbPbusStreamWanted() ||
                                 canLogFilterLiveStreamWanted(ICM_BUS_PBUS) ||
                                 flasherBusStreamWanted(ICM_BUS_PBUS) || saabDiagBusStreamWanted(ICM_BUS_PBUS);
        const bool wantIbus    = (sdOpen && (lm == LOG_IBUS || lm == LOG_BOTH)) || isUsbIbusStreamWanted() ||
                                 canLogFilterLiveStreamWanted(ICM_BUS_IBUS) ||
                                 flasherBusStreamWanted(ICM_BUS_IBUS) || saabDiagBusStreamWanted(ICM_BUS_IBUS);
        // SD flasher or SAAB DIAG session => Flash-Safe on both C6s (pauses ICM2 emulation TX, O-Bus responder,
        // T8 Card-7 polling, QuickDtc scanner, crank/windows) until the session ends.
        const bool flashSafe   = isFlashSafeActive() || flasherBusSessionActive() || saabDiagBusSessionActive();
        const bool accBusBusy  = flashSafe || g_sysSleeping || g_waitDiagP || g_waitDiagI ||
                                 (getUsbPassthroughMode() != PT_OFF);
        accAutoTick(g_core0Snap, s3Icm2PassiveMode(), accBusBusy, nowMs);

        const uint8_t streamMask = static_cast<uint8_t>(
            (wantPbus ? static_cast<uint8_t>(ICM_HB_FLG_STREAM_PBUS) : 0U) |
            (wantIbus ? static_cast<uint8_t>(ICM_HB_FLG_STREAM_IBUS) : 0U) |
            (flashSafe ? static_cast<uint8_t>(ICM_HB_FLG_FLASH_SAFE) : 0U));

        if (!g_sysSleeping) {
            const bool anyPeerOnline = g_core0Snap.c2LinkOk || g_core0Snap.c1LinkOk;
            if ((anyPeerOnline && streamMask != prevStreamMask) || icm_elapsed_ms(nowMs, lastHbMs) >= 500UL) {
                prevStreamMask = streamMask;
                lastHbMs       = nowMs;
                IcmHeartbeatPayload hb{};
                hb.uptime_ms    = nowMs;
                hb.status_flags = (g_core0Snap.sdReady ? static_cast<uint8_t>(ICM_HB_FLG_BUS_OK) : 0x00U) |
                                  static_cast<uint8_t>(ICM_HB_FLG_PEER_OK) |
                                  streamMask;
                hb.uart_drops   = g_router.uartDrops() + g_router.seqDrops();
                hb.crc_errors   = static_cast<uint16_t>(g_router.crcErrors() > 0xFFFFU ? 0xFFFFU : g_router.crcErrors());
                g_router.send(ICM_NODE_BROADCAST, ICM_MSG_HEARTBEAT, ICM_FLAG_HIGH_PRIO, &hb, sizeof(hb));
            }

            if (g_core0Snap.c1LinkOk) {
                lastC1ResyncMs = 0U;
            } else if (g_core0Snap.c2LinkOk &&
                       (lastC1ResyncMs == 0U || icm_elapsed_ms(nowMs, lastC1ResyncMs) >= 2500UL)) {
                lastC1ResyncMs = nowMs;
                sendS3Uart1WakeResync(nowMs, streamMask);
            }

            if (anyPeerOnline && icm_elapsed_ms(nowMs, g_lastBusModeTxMs) >= 500UL) {
                g_lastBusModeTxMs = nowMs;
                IcmUiBusModePayload bm = g_uiBusMode;
                if (flashSafe || g_waitDiagP || g_waitDiagI) {
                    bm.mode_flags &= static_cast<uint8_t>(~ICM_UIBUS_POLL_T8_CARD7);
                }
                g_router.send(ICM_NODE_BROADCAST, ICM_MSG_UI_BUS_MODE, ICM_FLAG_HIGH_PRIO, &bm, sizeof(bm));
            }

            if (!isFlashSafeActive() && !isUsbCanStreamActive() && icm_elapsed_ms(nowMs, lastDiagMs) >= 3000UL) {
                lastDiagMs = nowMs;
                Icm2UiAliveDiag ud{};
                icm2UiGetAliveDiag(ud);
                Serial.printf("[LINK S3] BAUD=%lu RX_BYTES=%lu RX_VALID_PKTS=%lu CRC_ERR=%lu SEQ_DROP=%lu TX_Q_DROP=%lu | C6_2=%s C6_1=%s\n",
                              static_cast<unsigned long>(g_c6Port.baud()),
                              static_cast<unsigned long>(g_c6Port.rxBytes()),
                              static_cast<unsigned long>(g_c6Port.rxPackets()),
                              static_cast<unsigned long>(g_c6Port.crcErrors()),
                              static_cast<unsigned long>(g_c6Port.seqDrops()),
                              static_cast<unsigned long>(g_c6Port.uartDrops()),
                              g_core0Snap.c2LinkOk ? "ONLINE" : "OFFLINE",
                              g_core0Snap.c1LinkOk ? "ONLINE" : "OFFLINE");
                Serial.printf("[UI_ALIVE] uiTask=%p touchTask=%p beats=%lu sprite=%u scr=%u sleep=%u/%u/%u rev=%u/%u bl=%u/%u heapInt=%lu maxBlk=%u\n",
                              static_cast<void*>(g_taskHandleUi),
                              static_cast<void*>(g_taskHandleTouch),
                              static_cast<unsigned long>(ud.beats),
                              ud.spriteReady ? 1U : 0U,
                              static_cast<unsigned>(ud.screen),
                              ud.standbySleeping ? 1U : 0U,
                              ud.screenBlanked ? 1U : 0U,
                              ud.panelSleeping ? 1U : 0U,
                              ud.bootRevealDone ? 1U : 0U,
                              ud.revealPending ? 1U : 0U,
                              static_cast<unsigned>(ud.liveBl),
                              static_cast<unsigned>(ud.targetBl),
                              static_cast<unsigned long>(heap_caps_get_free_size(MALLOC_CAP_INTERNAL)),
                              static_cast<unsigned>(heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT)));
            }
        }

        if (icm_elapsed_ms(nowMs, lastSnapMs) >= 20UL) {
            lastSnapMs = nowMs;
            getSdLoggerStats(s_uartSdStatsTmp);
            g_core0Snap.uartDrops      = g_router.uartDrops() + g_router.seqDrops();
            const uint32_t postS3      = g_crcArmed && (g_router.crcErrors() >= g_crcBaseS3)
                                             ? (g_router.crcErrors() - g_crcBaseS3)
                                             : 0U;
            g_core0Snap.crcErrors      = postS3 + getSimCrcErrors();
            g_core0Snap.sdReady        = s_uartSdStatsTmp.sdReady;
            g_core0Snap.logEnabled     = s_uartSdStatsTmp.logEnabled;
            g_core0Snap.loggingMode    = s_uartSdStatsTmp.loggingMode;
            g_core0Snap.sdAlert        = s_uartSdStatsTmp.sdAlert;
            if (s_uartSdStatsTmp.loggingMode != LOG_OFF && g_core0Snap.sdAlert == SD_ALERT_NONE &&
                g_core0Snap.uartDrops > g_logStartUartDrops) {
                g_core0Snap.sdAlert = SD_ALERT_DROPS;
            }
            strncpy(g_core0Snap.sdActivePath, s_uartSdStatsTmp.sdActivePath, sizeof(g_core0Snap.sdActivePath) - 1U);
            g_core0Snap.sdActivePath[sizeof(g_core0Snap.sdActivePath) - 1U] = '\0';
            g_core0Snap.loggedIBus     = s_uartSdStatsTmp.loggedIBus;
            g_core0Snap.loggedPBus     = s_uartSdStatsTmp.loggedPBus;
            g_core0Snap.ibusBytes      = s_uartSdStatsTmp.ibusBytes;
            g_core0Snap.pbusBytes      = s_uartSdStatsTmp.pbusBytes;
            g_core0Snap.sdDrops        = s_uartSdStatsTmp.sdDrops;
            g_core0Snap.dtcSaveSeq     = s_uartSdStatsTmp.dtcSaveSeq;
            g_core0Snap.dtcLastSavedOk = s_uartSdStatsTmp.dtcLastSavedOk;
            strncpy(g_core0Snap.dtcLastFile, s_uartSdStatsTmp.dtcLastFile, sizeof(g_core0Snap.dtcLastFile) - 1U);
            g_core0Snap.dtcLastFile[sizeof(g_core0Snap.dtcLastFile) - 1U] = '\0';

            g_core0Snap.ptMode = getUsbPassthroughMode();
            getUsbPassthroughStats(g_core0Snap.ptChannelOpen, g_core0Snap.ptTxFrames, g_core0Snap.ptRxFrames);
            writeSnapshot(g_core0Snap);
        }

        vTaskDelay(pdMS_TO_TICKS(1));
    }
}

// Static INTERNAL DRAM stack + TCB for Task_UiRender (never PSRAM: Preferences/NVS flash writes disable cache).
// Reserving 16 KB at link time guarantees a contiguous stack regardless of runtime internal heap fragmentation.
constexpr uint32_t kUiRenderStackBytes = 16384U;
constexpr uint32_t kUiRenderStackDepth = kUiRenderStackBytes / sizeof(StackType_t);
alignas(16) static StackType_t s_uiRenderStack[kUiRenderStackDepth];
static StaticTask_t            s_uiRenderTcb;

} // namespace

void icmPrepareUart1ForAppRestart() {
    prepareUart1ForAppRestartImpl();
}

bool icmSpawnStaticUiRenderTask(const char* taskName) {
    g_taskHandleUi = xTaskCreateStaticPinnedToCore(
        taskUiRender,
        (taskName && taskName[0]) ? taskName : "Task_UiRender",
        kUiRenderStackDepth,
        nullptr,
        12,
        s_uiRenderStack,
        &s_uiRenderTcb,
        1);
    return g_taskHandleUi != nullptr;
}

// Global I-Bus TX hook required by icm2_virtual_eeprom.h (Icm2Emulator)
bool icm2S3ResponderActive() {
    return !s3Icm2PassiveMode() && ((g_s3BusTxFlags & ICM_BUSTX_VIRTUAL_OBUS) != 0U);
}

void sendIbusFrame(uint32_t id, uint8_t dlc, const uint8_t* data) {
    if (isFlashSafeActive()) return;
    // Role-based identity gating. NO tool-mode bypass: an ESP32 Tech 2 / FLASHER session in
    // OFF-equivalent or Passive mode must never collide with a factory ICM2 still on the bus.
    const bool passive = s3Icm2PassiveMode();
    if (id == 0x647U || id == 0x547U) {
        if (!icm2S3ResponderActive()) return;                                    // diag responder role
    } else if (id == 0x627U) {
        if (!s3Icm2FullClone() || (g_s3BusTxFlags & ICM_BUSTX_ICM2_PERIODIC) == 0U) return;   // VNMF role
    } else if (id == 0x310U) {
        if (passive || (g_s3BusTxFlags & ICM_BUSTX_ICM2_PERIODIC) == 0U) return; // SIDC controller role
    } else if (id == 0x100U) {
        if (passive || (g_s3BusTxFlags & ICM_BUSTX_HV_WAKE_100) == 0U) return;   // HV wake role
    } else if (passive || g_s3DebugMode == ICM_DBG_ON_ESP_BTN) {
        return;
    }

    const uint8_t clampedDlc = (dlc > 8U) ? 8U : dlc;
    if (id == 0x647U || id == 0x547U) {
        if (g_inTech2Mode) {
            tech2InjectLocalIbusRx(static_cast<uint16_t>(id), clampedDlc, data);
            return;
        }
        if (flasherBusSessionActive() || saabDiagBusSessionActive()) {
            CanLogRecord rec{};
            rec.ts_ms  = millis();
            rec.can_id = static_cast<uint16_t>(id);
            rec.bus_id = ICM_BUS_IBUS;
            rec.dlc    = clampedDlc;
            rec.flags  = ICM_CAN_FLAG_NONE;
            if (data && clampedDlc > 0U) memcpy(rec.data, data, clampedDlc);
            flasherOnCanRecord(rec);
            saabDiagOnCanRecord(rec);
            return;
        }
    }

    IcmRouter* router = g_activeIcm2Router ? g_activeIcm2Router : &g_router;
    IcmCanFramePayload f{};
    f.bus_id = ICM_BUS_IBUS;
    if (id == 0x100U && dlc == 0U) {
        f.frame_flags = ICM_CAN_FLAG_HV_WAKE;
        f.can_id      = 0x100U;
        f.dlc         = 0U;
    } else {
        f.frame_flags = ICM_CAN_FLAG_SLCAN_INJ;
        f.can_id      = static_cast<uint16_t>(id & 0x7FFU);
        f.dlc         = clampedDlc;
        if (data && f.dlc > 0U) {
            memcpy(f.data, data, f.dlc);
        }
    }
    f.ts_ms = millis();
    router->send(ICM_NODE_C6_IBUS_RTC, ICM_MSG_CAN_FRAME, ICM_FLAG_HIGH_PRIO, &f, sizeof(f));
}

bool accNormalIbusTxCb(uint16_t canId, uint8_t dlc, const uint8_t* data) {
    if ((canId != 0x310U && canId != 0x740U) || !data || (canId == 0x310U ? (dlc < 7U) : (dlc < 6U))) return false;
    if (isFlashSafeActive() || flasherBusSessionActive() || saabDiagBusSessionActive() ||
        g_sysSleeping || g_waitDiagP || g_waitDiagI || (getUsbPassthroughMode() != PT_OFF) ||
        ((g_core0Snap.powerFlags & ICM_PWR_FLG_COMM_MUTED_28) != 0U)) {
        return false; // Strictly block ACC START TX during flash/diag/sleep/passthrough/$28 mute
    }
    const uint8_t  clampedDlc = (dlc > 8U) ? 8U : dlc;
    const uint32_t nowMs      = millis();
    if (canId == 0x310U) {
        memcpy(g_icm2.tx310, data, clampedDlc);
        g_icm2.last310Ms = nowMs;

        // Only update C6_2 periodic 3000 ms 0x310 mirror when NOT in PASSIVE so PASSIVE stays periodic-silent
        if (!s3Icm2PassiveMode()) {
            IcmCustom310Payload c310{};
            c310.unit_cfg       = data[0] & 0x30U;
            c310.door_lock_mask = data[6] & 0xF0U;
            memcpy(c310.frame_0x310, data, clampedDlc);
            g_router.send(ICM_NODE_C6_IBUS_RTC, ICM_MSG_ICM2_CUSTOM_310, ICM_FLAG_HIGH_PRIO, &c310, sizeof(c310));
        }
    }

    IcmCanFramePayload f{};
    f.bus_id      = ICM_BUS_IBUS;
    f.frame_flags = ICM_CAN_FLAG_SLCAN_INJ;
    f.can_id      = canId;
    f.dlc         = clampedDlc;
    f.ts_ms       = nowMs;
    memcpy(f.data, data, clampedDlc);
    return g_router.send(ICM_NODE_C6_IBUS_RTC, ICM_MSG_CAN_FRAME, ICM_FLAG_HIGH_PRIO, &f, sizeof(f));
}

void icm2CoexistAttachRouter(IcmRouter* router, bool toolModeActive) {
    g_activeIcm2Router   = router ? router : &g_router;
    g_icm2ToolModeActive = toolModeActive;
}

void icm2CoexistInitOnSdReady(IcmRouter* router, bool forceWake, bool lockSpi) {
    icm2CoexistAttachRouter(router, forceWake);
    g_icm2.responderEnabled = icm2S3ResponderActive();
    if (lockSpi) {
        Spi2Guard guard(true);
        g_icm2.begin(Icm2Market::US_2006);
    } else {
        g_icm2.begin(Icm2Market::US_2006);
    }
    if (forceWake && g_icm2.responderEnabled) {
        const uint32_t nowMs     = millis();
        g_icm2.vnmfAwake         = true;
        g_icm2.vnmfNeedInit627   = true;
        g_icm2.lastWakeMs        = nowMs;
        g_icm2.lastBusActMs      = nowMs;
    }
}

void icm2CoexistTeeToolIbusTx(uint16_t canId, uint8_t dlc, const uint8_t* data) {
    if (!icm2S3ResponderActive()) return;
    if (canId != 0x247U && canId != 0x101U) return;
    CoexistTeeFrame tf{};
    tf.canId = canId;
    tf.dlc   = (dlc > 8U) ? 8U : dlc;
    if (data && tf.dlc > 0U) {
        memcpy(tf.data, data, tf.dlc);
    }
    taskENTER_CRITICAL(&g_coexistTeeMux);
    if (g_coexistTeeCnt < 16U) {
        g_coexistTeeQ[g_coexistTeeHead] = tf;
        g_coexistTeeHead = static_cast<uint8_t>((g_coexistTeeHead + 1U) & 0x0FU);
        g_coexistTeeCnt++;
    }
    taskEXIT_CRITICAL(&g_coexistTeeMux);
}

void icm2CoexistTick(bool ignOrToolActive, bool lockSpi) {
    for (uint8_t n = 0U; n < 16U; n++) {
        CoexistTeeFrame tf{};
        bool got = false;
        taskENTER_CRITICAL(&g_coexistTeeMux);
        if (g_coexistTeeCnt > 0U) {
            tf = g_coexistTeeQ[g_coexistTeeTail];
            g_coexistTeeTail = static_cast<uint8_t>((g_coexistTeeTail + 1U) & 0x0FU);
            g_coexistTeeCnt--;
            got = true;
        }
        taskEXIT_CRITICAL(&g_coexistTeeMux);
        if (!got) break;
        if (lockSpi) {
            Spi2Guard guard(true);
            g_icm2.onCanRx(tf.canId, tf.dlc, tf.data);
        } else {
            g_icm2.onCanRx(tf.canId, tf.dlc, tf.data);
        }
        drainIcm2PairingEvents();
    }
    g_icm2.tick(ignOrToolActive);
}

void icm2CoexistSetSwcanHighSpeed(bool highSpeed83k) {
    g_icm2.setSwcanHighSpeedMute(highSpeed83k);
}

bool icm2CheckTech2LaunchAllowed(const VehicleStateSnapshot& st, uint32_t nowMs, const char*& reasonOut) {
    const bool busLive = (st.lastTelemMs != 0U) && ((nowMs - st.lastTelemMs) < 2000UL);
    if (!busLive) {
        reasonOut = nullptr;
        return true; // Bench bypass (>= 2000 ms without live bus telemetry)
    }
    if (st.speedKph10 > 0U) {
        reasonOut = "TECH 2 BLOCKED: PARK VEHICLE";
        return false;
    }
    if (st.zeroSpeedSinceMs == 0U || (nowMs - st.zeroSpeedSinceMs) < 1000UL) {
        reasonOut = "TECH 2 BLOCKED: HOLD STOP 1S";
        return false;
    }
    reasonOut = nullptr;
    return true;
}

bool icm2CheckFlasherLaunchAllowed(const VehicleStateSnapshot& st, uint32_t nowMs, const char*& reasonOut) {
    const bool busLive = (st.lastTelemMs != 0U) && ((nowMs - st.lastTelemMs) < 2000UL);
    if (!busLive) {
        reasonOut = nullptr;
        return true; // Bench bypass (>= 2000 ms without live bus telemetry)
    }
    if (st.speedKph10 > 0U) {
        reasonOut = "FLASHER BLOCKED: CAR MOVING";
        return false;
    }
    if (st.rpm > 0U) {
        reasonOut = "FLASHER BLOCKED: ENGINE ON";
        return false;
    }
    reasonOut = nullptr;
    return true;
}

void setup() {
#if defined(PIN_LCD_BL) && (PIN_LCD_BL >= 0)
    // Release any reboot pad-hold BEFORE LovyanGFX tft.init() attaches LEDC PWM, and hold BL
    // dark during early SD mount so cold power-up never flashes white then goes dark.
    gpio_hold_dis(static_cast<gpio_num_t>(PIN_LCD_BL));
    pinMode(PIN_LCD_BL, OUTPUT);
    digitalWrite(PIN_LCD_BL, LOW);
#endif
    // Unified soft-reboot handoff: MUST run before CAN/UART tasks, sd_logger, SID renderer,
    // Tech 2, QuickDtc or the ICM2 UI. targetMode is cleared (and returningFromStandalone set)
    // before the standalone mode starts, so any crash / WDT / key-off recovers into ICM67.
    const uint8_t standaloneTarget = icmHandoffConsumeStandaloneTarget();
    if (standaloneTarget != ICM_BOOT_NORMAL) {
        Serial.begin(115200);
#if ARDUINO_USB_CDC_ON_BOOT
        Serial.setTxTimeoutMs(0);
#endif
        const bool isSaabDiagRole =
            (standaloneTarget == ICM_BOOT_SAAB_DIAG) ||
            (standaloneTarget == ICM_BOOT_MARRIAGE) ||
            (standaloneTarget == ICM_BOOT_KEYS)
            ;
        if (standaloneTarget == ICM_BOOT_FLASHER || isSaabDiagRole ||
            standaloneTarget == ICM_BOOT_LED_ENABLE || standaloneTarget == ICM_BOOT_TCM_MOD) {
            // Standalone diagnostic/flasher apps: minimal S3 <-> C6 UART router (Flash-Safe heartbeat, no ICM2 traffic)
            loadS3BusCfgNvs();   // S3 Icm2Emulator role gating survives the standalone reboot
            digitalWrite(PIN_S3_UART_TX, HIGH);
            pinMode(PIN_S3_UART_TX, OUTPUT);
            pinMode(PIN_S3_UART_RX, INPUT_PULLUP);
            Serial1.setRxBufferSize(8192);
            Serial1.setTxBufferSize(4096);
            g_c6Port.begin(&Serial1, PIN_S3_UART_RX, PIN_S3_UART_TX, UART_BRIDGE_BAUD, 8192, 4096);
            g_router.init(ICM_NODE_S3_MASTER, &g_c6Port, nullptr);
            sendS3Uart1WakeResync(millis(), 0U);
        }
        icmClockSeedEarlyBoot();   // games / WIS / FLASHER saves get valid FatFS dates (handoff DS1339 time)
        if (isSaabDiagRole) {
            // Shared PSRAM SaabDiagWorkspace routed by launch role (zero flash duplication). Never returns.
            SaabDiagLaunchRole role = SAAB_ROLE_DIAG;
            if (standaloneTarget == ICM_BOOT_MARRIAGE) role = SAAB_ROLE_MARRIAGE;
            else if (standaloneTarget == ICM_BOOT_KEYS) role = SAAB_ROLE_KEYS;
            saabDiagStandaloneRun(&g_c6Port, &g_router, role);
        }
        if (standaloneTarget == ICM_BOOT_LED_ENABLE) {
                        // Standalone LED ENABLE (openUEC 0x24F / openREC 0x249). Never returns.
            ledEnableAppRun(&g_c6Port, &g_router);
        }
        if (standaloneTarget == ICM_BOOT_TCM_MOD) {
            // Standalone TCM ADJUSTMENTS (AW55-50SN / FA57 SH7055 Calibration Editor & P-Bus Flasher). Never returns.
            tcmModStandaloneRun(&g_c6Port, &g_router);
        }
        standaloneDispatch(standaloneTarget, &g_c6Port, &g_router);   // never returns
    }
    // Keep S3 -> C6_2 UART1 TX recessive at t=0ms and configure large RX/TX ring buffers
    digitalWrite(PIN_S3_UART_TX, HIGH);
    pinMode(PIN_S3_UART_TX, OUTPUT);
    pinMode(PIN_S3_UART_RX, INPUT_PULLUP);
    Serial1.setRxBufferSize(8192);
    Serial1.setTxBufferSize(4096);

    Serial.begin(115200);
#if ARDUINO_USB_CDC_ON_BOOT
    Serial.setTxTimeoutMs(0);
#endif
    if (consumeTech2BootFlag()) {
        icmHandoffPreserveForTech2Boot();
        icmClockSeedEarlyBoot();
        g_inTech2Mode = true;
        loadS3BusCfgNvs();   // OFF / Passive / Active role gating for the local Icm2Emulator loopback
        initSharedState();
        pinMode(PIN_LCD_CS, OUTPUT);
        digitalWrite(PIN_LCD_CS, HIGH);
        pinMode(PIN_SD_CS, OUTPUT);
        digitalWrite(PIN_SD_CS, HIGH);
        SPI.begin(PIN_SPI_SCK, PIN_SPI_MISO, PIN_SPI_MOSI, PIN_SD_CS);
        g_displayHw.init();
        g_displayHw.configureRevealVisual(icmHandoffTransitionStyle(),
                                          max<uint8_t>(35U, icmHandoffTargetPwm(200U)),
                                          icmHandoffAccentRgb());
        g_c6Port.begin(&Serial1, PIN_S3_UART_RX, PIN_S3_UART_TX, UART_BRIDGE_BAUD, 8192, 4096);
        g_router.init(ICM_NODE_S3_MASTER, &g_c6Port, nullptr);
        sendS3Uart1WakeResync(millis(), 0U);
        g_router.send(ICM_NODE_C6_IBUS_RTC, ICM_MSG_RTC_STATUS, ICM_FLAG_HIGH_PRIO, nullptr, 0U);   // RTC sync request
        tech2ModeSetup(&g_c6Port, &g_router);
        return;
    }

    bool     handoffWasCarAwake = false;
    uint8_t  handoffPowerMode   = ICM_PWR_SLEEP_OFF;
    uint16_t handoffMenuScr     = 0U;
    int16_t  handoffMenuScroll  = 0;
    int16_t  handoffMenuSel     = 0;
    bool     handoffMenuValid   = false;
    const bool softReturn = icmHandoffConsumeReturn(handoffWasCarAwake, handoffPowerMode,
                                                    &handoffMenuScr, &handoffMenuScroll,
                                                    &handoffMenuSel, &handoffMenuValid);
    // Valid POSIX time BEFORE any SD file is opened (resolves the early-boot FatFS date race);
    // the DS1339 packet requested right after the UART link starts replaces it within ~1 s.
    icmClockSeedEarlyBoot();

    auto bootLog = [](const char* msg) {
        if (!isFlashSafeActive()) {
            Serial.println(msg);
        }
    };

    bootLog("[BOOT] 1/8 Shared state & spi2Mutex");
    initSharedState();
    loadS3BusCfgNvs();
    initErrorSystem();
    initDtcStore();

    // Deselect both SPI2 devices before initializing shared SPI2 bus
    bootLog("[BOOT] 2/8 SPI2 bus init (LCD+SD CS HIGH)");
    pinMode(PIN_LCD_CS, OUTPUT);
    digitalWrite(PIN_LCD_CS, HIGH);
    pinMode(PIN_SD_CS, OUTPUT);
    digitalWrite(PIN_SD_CS, HIGH);
    SPI.begin(PIN_SPI_SCK, PIN_SPI_MISO, PIN_SPI_MOSI, PIN_SD_CS);

    bootLog("[BOOT] 3/8 PSRAM SPSC rings");
    initPsramRings();

    bootLog("[BOOT] 4/8 SD logger init");
    initSdLogger();
    sasLoadRuntimeVehicleCfg(g_vehicleCfg, true);
    strncpy(g_core0Snap.vin, g_vehicleCfg.vin, 17);
    g_core0Snap.vin[17] = '\0';
    {
        Spi2Guard guard(true);
        g_icm2.responderEnabled = icm2S3ResponderActive();
        g_icm2.begin(Icm2Market::US_2006);
        if (g_vehicleCfg.loaded && g_vehicleCfg.market != Icm2Market::US_2006) {
            g_icm2.setMarketAndAcc(g_vehicleCfg.market, g_vehicleCfg.accFan,
                                   g_vehicleCfg.accTempNibble, g_vehicleCfg.accMode, g_vehicleCfg.accAirDist, false);
        }
        g_core0Snap.tempUnitF = icmLoadGlobalTempUnitF();
        g_icm2.setGlobalTempUnitF(g_core0Snap.tempUnitF, false);
    }
    if (!sasIsValidVin17(g_icm2.eep.vin)) {
        g_autoProv.active = true;
        g_autoProv.done   = false;
        g_autoProv.bootMs = millis();
        strncpy(g_autoProv.fallback, g_vehicleCfg.vin, 17);
        g_autoProv.fallback[17] = '\0';
    } else {
        syncSnapFromIcm2(g_core0Snap);
    }
    g_sidRenderer.init();
    accAutoInit(&accNormalIbusTxCb);
    if (softReturn) {
        // Back from FLASHER / WIS / games: keep the car's sleep/wake context (no false wake
        // pulse, no premature forced sleep). Live powerMode re-syncs from C6 telemetry.
        g_sidRenderer.restoreAfterStandalone(handoffWasCarAwake, handoffPowerMode, millis());
        g_core0WasCarAwake    = handoffWasCarAwake;
        g_core0Snap.powerMode = handoffPowerMode;
        bootLog(handoffWasCarAwake ? "[BOOT] Soft return from standalone (car awake)"
                                   : "[BOOT] Soft return from standalone (car asleep)");
    }

    bootLog("[BOOT] 5/8 ST7796 IPS + FT5x06 touch init");
    const bool dispOk = g_displayHw.init();      // LEDC PWM held at 0 through tft.init()
    if (!dispOk && !isFlashSafeActive()) {
        Serial.printf("[UI_ERR] DisplayHw::init DMA sprite alloc failed (heapInt=%lu)\n",
                      static_cast<unsigned long>(heap_caps_get_free_size(MALLOC_CAP_INTERNAL)));
    }
    g_displayHw.setAutoRevealOnFirstFrame(false); // UI runs Transition-ON after the first full frame
    g_displayHw.configureRevealVisual(icmHandoffTransitionStyle(),
                                      max<uint8_t>(35U, icmHandoffTargetPwm(200U)),
                                      icmHandoffAccentRgb());
    // Anytime the user exits a standalone app (or cold-boots), reveal the Main Screen via Transition-ON;
    // when no I-Bus is active, the UI's 15 s bench/standby idle timer handles Comfort Shut-Off cleanly.
    icm2UiSetBootAsleep(false);

    bootLog("[BOOT] 6/8 Touch nav & VLW UI/NVS init");
    initTouchNav();
    initIcm2Ui();
    if (softReturn && handoffMenuValid) {
        icm2UiRestoreReturnMenu(handoffMenuScr, handoffMenuScroll, handoffMenuSel);
    }
    initUsbSlcanCli(&g_router);

    // Start COBS UART1 link to Node 2 AFTER LCD reset delay so RX ring never overflows during boot
    if (!isFlashSafeActive()) {
        Serial.printf("[BOOT] 7/8 COBS UART1 bridge (%lu)\n", static_cast<unsigned long>(UART_BRIDGE_BAUD));
    }
    g_c6Port.begin(&Serial1, PIN_S3_UART_RX, PIN_S3_UART_TX, UART_BRIDGE_BAUD, 8192, 4096);
    g_router.init(ICM_NODE_S3_MASTER, &g_c6Port, nullptr);
    sendS3Uart1WakeResync(millis(), 0U);
    g_router.send(ICM_NODE_C6_IBUS_RTC, ICM_MSG_RTC_STATUS, ICM_FLAG_HIGH_PRIO, nullptr, 0U);   // on-demand RTC sync

    loadS3MarriageNvs(g_core0Snap);
    syncSnapFromIcm2(g_core0Snap);
    if (handoffWasCarAwake && icm2S3ResponderActive()) {
        g_icm2.requestWake();
    }
    loadTripStateNvs(g_core0Snap, g_sidRenderer);
    writeSnapshot(g_core0Snap);

    // Core 0 (PRO_CPU): Real-time UART, USB SLCan/CLI, and SD Logger (sizes in bytes)
    bootLog("[BOOT] 8/8 Starting FreeRTOS tasks");
    xTaskCreatePinnedToCore(taskUartRxTx,    "Task_UartRxTx",    10240, nullptr, 22, &g_taskHandleUart,  0);
    xTaskCreatePinnedToCore(taskUsbSlcanCli, "Task_UsbSlcanCli",  8192, nullptr, 14, &g_taskHandleUsb,   0);
    xTaskCreatePinnedToCore(taskSdLogger,    "Task_SdLogger",    10240, nullptr,  8, &g_taskHandleSd,    0);

    // Core 1 (APP_CPU): Capacitive Touch + Buttons + Saab ICM2 UI Renderer (sizes in bytes)
    const BaseType_t okTouch = xTaskCreatePinnedToCore(taskInputTouch, "Task_InputTouch",  8192, nullptr, 16, &g_taskHandleTouch, 1);
    const BaseType_t okUi    = icmSpawnStaticUiRenderTask("Task_UiRender") ? pdPASS : errCOULD_NOT_ALLOCATE_REQUIRED_MEMORY;
    if (okTouch != pdPASS || okUi != pdPASS || !g_displayHw.spriteReady()) {
        Serial.printf("[UI_ERR] spawn/sprite fault: okTouch=%d okUi=%d sprite=%u heapInt=%lu maxBlk=%u\n",
                      static_cast<int>(okTouch), static_cast<int>(okUi),
                      g_displayHw.spriteReady() ? 1U : 0U,
                      static_cast<unsigned long>(heap_caps_get_free_size(MALLOC_CAP_INTERNAL)),
                      static_cast<unsigned>(heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT)));
        g_displayHw.cancelReveal();
        g_displayHw.setBacklight(220U);
    }

    bootLog("[S3] Master ICM2 3-MCU Ready (Type '?' or 'selftest')");
}

void loop() {
    if (g_inTech2Mode) {
        tech2ModeLoop();
        return;
    }
    vTaskDelay(pdMS_TO_TICKS(1000));
}
