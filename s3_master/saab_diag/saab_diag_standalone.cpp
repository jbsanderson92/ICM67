// =============================================================================
// saab_diag/saab_diag_standalone.cpp - Standalone soft-reboot SAAB DIAG (BOOT_MODE_SAAB_DIAG)
// -----------------------------------------------------------------------------
// Compiled through saab_diag_bridge.cpp. Core 0 owns the C6 UART (router RX/TX, SAAB DIAG
// CAN/HVWU/bitrate service, Flash-Safe heartbeats, telemetry snapshot); core 1 runs touch + the
// shared ICM67 renderer in shell mode (root = SAAB DIAG module browser, top-left EXIT).
// =============================================================================
#include <Arduino.h>
#include <SD.h>
#include <driver/uart.h>
#include <esp_attr.h>
#include <esp_heap_caps.h>

#include "../user_config.h"
#include "../shared_protocol.h"
#include "../common/icm_link.h"
#include "../shared_state.h"
#include "../boot_handoff.h"
#include "../games/game_boot.h"
#include "../icm2_coexist.h"
#include "../icm2_ui.h"
#include "../display_hw.h"
#include "../err_notify.h"
#include "../dtc_decoder.h"
#include "saab_diag_engine.h"
#include "saab_diag_standalone.h"

namespace {

IcmRouter*            s_sdsRouter      = nullptr;
volatile uint32_t     s_sdsC2LastMs    = 0;     // C6_2 I-Bus node
volatile uint32_t     s_sdsC1LastMs    = 0;     // C6_1 P-Bus/HPD node
volatile bool         s_sdsC2Seen      = false;
volatile bool         s_sdsC1Seen      = false;
volatile bool         s_sdsReleaseSafe = false; // true -> heartbeats WITHOUT Flash-Safe
volatile bool         s_sdsUartQuiesce = false; // true -> Core 0 UART task parked for clean restart
EXT_RAM_BSS_ATTR IcmCanLogBatchPayload s_sdsBatch;
VehicleStateSnapshot  s_sdsSnap{};

void sdsOnPacket(const IcmPacketHeader& hdr, const uint8_t* payload, void* ctx) {
    (void)ctx;
    const uint32_t now = millis();
    const bool relayed = (ICM_GET_FLAGS(hdr.ver_flags) & ICM_FLAG_RELAYED) != 0U;
    if (hdr.src_node == ICM_NODE_C6_IBUS_RTC) {
        s_sdsC2LastMs = now;
        s_sdsC2Seen   = true;
    } else if (hdr.src_node == ICM_NODE_C6_PBUS_HPD) {
        s_sdsC1LastMs = now;
        s_sdsC1Seen   = true;
        if (relayed) {
            s_sdsC2LastMs = now;
            s_sdsC2Seen   = true;
        }
    }
    switch (hdr.msg_type) {
        case ICM_MSG_HEARTBEAT:
            if (hdr.payload_len >= 5U) {
                IcmHeartbeatPayload hb{};
                memcpy(&hb, payload, min<size_t>(hdr.payload_len, sizeof(hb)));
                icmS3LinkOnHeartbeat(hdr.src_node, hb, hdr.payload_len, now);   // honest P / I badges
            }
            break;
        case ICM_MSG_BUS_DIAG:
            if (hdr.payload_len == sizeof(IcmBusDiagPayload)) {
                IcmBusDiagPayload bd{};
                memcpy(&bd, payload, sizeof(bd));
                if (hdr.src_node == ICM_NODE_C6_IBUS_RTC) { s_sdsSnap.c2BusDiag = bd; s_sdsSnap.c2BusDiagValid = true; }
                if (hdr.src_node == ICM_NODE_C6_PBUS_HPD) { s_sdsSnap.c1BusDiag = bd; s_sdsSnap.c1BusDiagValid = true; }
            }
            break;
        case ICM_MSG_CAN_TX_ACK:
            if (hdr.payload_len == sizeof(IcmCanTxAckPayload)) {
                IcmCanTxAckPayload ack{};
                memcpy(&ack, payload, sizeof(ack));
                saabDiagOnCanTxAck(ack);
            }
            break;
        case ICM_MSG_CAN_BITRATE:
            saabDiagOnBitrateReply(payload, hdr.payload_len);
            break;
        case ICM_MSG_CAN_LOG_BATCH:
            if (hdr.payload_len >= 6U) {
                memcpy(&s_sdsBatch, payload, hdr.payload_len > sizeof(s_sdsBatch) ? sizeof(s_sdsBatch) : hdr.payload_len);
                const uint8_t cnt = (s_sdsBatch.count > ICM_CAN_BATCH_MAX_RECORDS) ? ICM_CAN_BATCH_MAX_RECORDS : s_sdsBatch.count;
                for (uint8_t i = 0; i < cnt; i++) {
                    CanLogRecord rec{};
                    rec.ts_ms  = s_sdsBatch.base_ts_ms + s_sdsBatch.records[i].dt_ms;
                    rec.can_id = ICM_UNPACK_CAN_ID(s_sdsBatch.records[i].id_dlc_flags);
                    rec.bus_id = s_sdsBatch.bus_id;
                    rec.dlc    = ICM_UNPACK_CAN_DLC(s_sdsBatch.records[i].id_dlc_flags);
                    if (rec.dlc > 8U) rec.dlc = 8U;
                    rec.flags  = ICM_UNPACK_SELF_TX(s_sdsBatch.records[i].id_dlc_flags) ? ICM_CAN_FLAG_SELF_TX : ICM_CAN_FLAG_NONE;
                    memcpy(rec.data, s_sdsBatch.records[i].data, 8U);
                    saabDiagOnCanRecord(rec);
                    if (rec.bus_id == ICM_BUS_IBUS && (rec.flags & ICM_CAN_FLAG_SELF_TX) == 0U &&
                        (rec.can_id == 0x247U || rec.can_id == 0x101U)) {
                        icm2CoexistTeeToolIbusTx(rec.can_id, rec.dlc, rec.data);
                    }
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
                saabDiagOnCanRecord(rec);
                if (rec.bus_id == ICM_BUS_IBUS && (rec.flags & ICM_CAN_FLAG_SELF_TX) == 0U &&
                    (rec.can_id == 0x247U || rec.can_id == 0x101U)) {
                    icm2CoexistTeeToolIbusTx(rec.can_id, rec.dlc, rec.data);
                }
            }
            break;
        case ICM_MSG_VIN:
            if (hdr.payload_len == sizeof(IcmVinPayload)) {
                IcmVinPayload v{};
                memcpy(&v, payload, sizeof(v));
                memcpy(s_sdsSnap.vin, v.vin, 18U);
                saabDiagOnBroadcastVin(v.vin);
            }
            break;
        case ICM_MSG_POWER_STATE:   // live 0x060 power mode (passively forwarded under Flash-Safe)
            if (hdr.payload_len == sizeof(IcmPowerStatePayload)) {
                IcmPowerStatePayload ps{};
                memcpy(&ps, payload, sizeof(ps));
                s_sdsSnap.powerMode  = ps.power_mode;
                s_sdsSnap.powerFlags = ps.flags;
                s_sdsSnap.ign060Word = static_cast<uint16_t>((static_cast<uint16_t>(ps.key_060[0]) << 8) | ps.key_060[1]);
                if (ps.key_060[2] > 0U) {
                    s_sdsSnap.batteryMv = static_cast<uint16_t>((static_cast<uint16_t>(ps.key_060[2]) + 30U) * 100U);
                }
            }
            break;
        case ICM_MSG_TELEM_PBUS:
            if (hdr.payload_len >= 19U) {
                IcmTelemPbusPayload tp{};
                memcpy(&tp, payload, min<size_t>(hdr.payload_len, sizeof(tp)));
                s_sdsSnap.pbusOk = (tp.pbus_ok != 0U);
                if (tp.pbus_ok != 0U) {
                    s_sdsSnap.rpm         = tp.rpm;
                    s_sdsSnap.speedKph10  = tp.speed_kph10;
                    s_sdsSnap.speedMph    = static_cast<float>(tp.speed_kph10) * 0.0621371f;
                    s_sdsSnap.lastTelemMs = (now == 0U) ? 1U : now;
                }
            }
            break;
        case ICM_MSG_TELEM_FULL:
            if (hdr.payload_len >= 44U) {
                IcmTelemFullPayload tf{};
                memcpy(&tf, payload, min<size_t>(hdr.payload_len, sizeof(tf)));
                s_sdsSnap.pbusOk     = (tf.pbus_ok != 0U);
                s_sdsSnap.ibusOk     = (tf.ibus_ok != 0U);
                s_sdsSnap.ign060Word = tf.ign_060_word;
                s_sdsSnap.batteryMv  = tf.battery_mv;
                if (tf.pbus_ok != 0U || tf.ibus_ok != 0U) {
                    s_sdsSnap.rpm         = tf.rpm;
                    s_sdsSnap.speedKph10  = tf.speed_kph10;
                    s_sdsSnap.speedMph    = static_cast<float>(tf.speed_kph10) * 0.0621371f;
                    s_sdsSnap.lastTelemMs = (now == 0U) ? 1U : now;
                }
            }
            break;
        default:
            break;
    }
}

// Core 0 UART owner: router, SAAB DIAG transport, Flash-Safe heartbeat, live snapshot.
void sdsUartTask(void* arg) {
    (void)arg;
    uint32_t lastHbMs   = 0;
    uint32_t lastSnapMs = 0;
    uint8_t  prevMask   = 0xFFU;
    for (;;) {
        if (s_sdsUartQuiesce) {
            vTaskDelay(pdMS_TO_TICKS(10));
            continue;
        }
        s_sdsRouter->poll(sdsOnPacket, nullptr);
        saabDiagServiceUart(*s_sdsRouter);
        if (!s_sdsReleaseSafe && sa::sdReady()) {
            // Diagnostic-safe isolation: no periodic 0x627/0x310 VNMF frames during SAAB DIAG.
            icm2CoexistTick(false, true);
        }
        s_sdsRouter->serviceTx();

        const uint32_t now     = millis();
        const bool flashSafe   = !s_sdsReleaseSafe;   // asserted from entry until EXIT
        const uint8_t mask     = static_cast<uint8_t>(
            (saabDiagBusStreamWanted(ICM_BUS_PBUS) ? static_cast<uint8_t>(ICM_HB_FLG_STREAM_PBUS) : 0U) |
            (saabDiagBusStreamWanted(ICM_BUS_IBUS) ? static_cast<uint8_t>(ICM_HB_FLG_STREAM_IBUS) : 0U) |
            (flashSafe ? static_cast<uint8_t>(ICM_HB_FLG_FLASH_SAFE) : 0U));
        if (mask != prevMask || (now - lastHbMs) >= 250UL) {
            prevMask = mask;
            lastHbMs = now;
            IcmHeartbeatPayload hb{};
            hb.uptime_ms    = now;
            hb.status_flags = static_cast<uint8_t>((sa::sdReady() ? static_cast<uint8_t>(ICM_HB_FLG_BUS_OK) : 0U) |
                                                   static_cast<uint8_t>(ICM_HB_FLG_PEER_OK) | mask);
            hb.uart_drops   = s_sdsRouter->uartDrops() + s_sdsRouter->seqDrops();
            hb.crc_errors   = static_cast<uint16_t>(s_sdsRouter->crcErrors() > 0xFFFFU ? 0xFFFFU : s_sdsRouter->crcErrors());
            s_sdsRouter->send(ICM_NODE_BROADCAST, ICM_MSG_HEARTBEAT, ICM_FLAG_HIGH_PRIO, &hb, sizeof(hb));
        }
        if ((now - lastSnapMs) >= 50UL) {
            lastSnapMs = now;
            s_sdsSnap.c2LinkOk   = s_sdsC2Seen && (now - s_sdsC2LastMs) <= VehicleStateSnapshot::ICM_NODE_LINK_TIMEOUT_MS;
            s_sdsSnap.c1LinkOk   = s_sdsC1Seen && (now - s_sdsC1LastMs) <= VehicleStateSnapshot::ICM_NODE_LINK_TIMEOUT_MS;
            s_sdsSnap.c2LastRxMs = s_sdsC2LastMs;
            s_sdsSnap.c1LastRxMs = s_sdsC1LastMs;
            s_sdsSnap.sdReady    = sa::sdReady();
            writeSnapshot(s_sdsSnap);
            icmS3LinkService(now, s_sdsSnap.c1LinkOk, s_sdsSnap.c2LinkOk);
            if (icmS3TakeBusDiagPollRequest()) {
                s_sdsRouter->send(ICM_NODE_BROADCAST, ICM_MSG_BUS_DIAG, ICM_FLAG_HIGH_PRIO, nullptr, 0U);
            }
        }
        // Shell UI dashboard commands have no consumer in SAAB DIAG mode: drain them.
        {
            UiOutboundCmd dropCmd{};
            while (g_uiCmdQueue && xQueueReceive(g_uiCmdQueue, &dropCmd, 0) == pdTRUE) {
            }
        }
        vTaskDelay(pdMS_TO_TICKS(1));
    }
}

void sdsPrepareCleanShutdown() {
    saabDiagExitSession();          // $AE release / $20 return-to-normal / worker shutdown
    s_sdsReleaseSafe = true;        // heartbeats WITHOUT ICM_HB_FLG_FLASH_SAFE
    delay(350);
    s_sdsUartQuiesce = true;
    delay(15);
    if (s_sdsRouter) {
        IcmSysSleepPayload wake{};
        wake.action      = ICM_SYS_WAKE;
        wake.wake_source = ICM_BUS_NONE;
        wake.flags       = 0U;
        s_sdsRouter->send(ICM_NODE_BROADCAST, ICM_MSG_SYS_SLEEP, ICM_FLAG_HIGH_PRIO, &wake, sizeof(wake));
        IcmHeartbeatPayload hb{};
        hb.uptime_ms    = millis();
        hb.status_flags = static_cast<uint8_t>((sa::sdReady() ? static_cast<uint8_t>(ICM_HB_FLG_BUS_OK) : 0U) |
                                               static_cast<uint8_t>(ICM_HB_FLG_PEER_OK));
        hb.uart_drops   = s_sdsRouter->uartDrops() + s_sdsRouter->seqDrops();
        hb.crc_errors   = static_cast<uint16_t>(s_sdsRouter->crcErrors() > 0xFFFFU ? 0xFFFFU : s_sdsRouter->crcErrors());
        s_sdsRouter->send(ICM_NODE_BROADCAST, ICM_MSG_HEARTBEAT, ICM_FLAG_HIGH_PRIO, &hb, sizeof(hb));
        s_sdsRouter->serviceTx();
        s_sdsRouter->serviceTx();
    }
    icmPrepareUart1ForAppRestart();
    VehicleStateSnapshot liveSnap{};
    readSnapshot(liveSnap);
    const bool liveCarAwake = (liveSnap.powerMode != ICM_PWR_SLEEP_OFF) || (liveSnap.ign060Word != 0U);
    icmHandoffUpdateLivePower(liveCarAwake, liveSnap.powerMode);
    {
        Spi2Guard guard(true);
        SD.end();
    }
}

// EXIT confirmed (dialog already dismissed): session cleanup -> Flash-Safe release -> live 0x060
// -> silent exit transition -> esp_restart(). No status text is drawn.
void sdsShellExit() {
    sdsPrepareCleanShutdown();
    icmExitStandaloneToIcm67();
}

} // namespace

static SaabDiagLaunchRole s_sdsLaunchRole = SAAB_ROLE_DIAG;

void saabDiagUiSetLaunchRole(SaabDiagLaunchRole role) {
    if (role > SAAB_ROLE_KEYS) role = SAAB_ROLE_DIAG;
    s_sdsLaunchRole = role;
}

SaabDiagLaunchRole saabDiagUiGetLaunchRole() {
    return s_sdsLaunchRole;
}

const char* saabDiagUiShellHeaderTitle() {
    switch (s_sdsLaunchRole) {
        case SAAB_ROLE_MARRIAGE:
        case SAAB_ROLE_KEYS:        return "CIM ADJUSTMENT";
        case SAAB_ROLE_DIAG:
        default:                    return "GUNK DIAGNOSTICS";
    }
}

void saabDiagStandaloneLaunchFlasher() {
    sdsPrepareCleanShutdown();
    icmLaunchStandalone(ICM_BOOT_FLASHER);
}

void saabDiagStandaloneRun(IcmLinkPort* c6Port, IcmRouter* router, SaabDiagLaunchRole role) {
    (void)c6Port;
    saabDiagUiSetLaunchRole(role);
    (void)icmHandoffApplySavedTime();               // preserve DS1339 wall clock for /SAAB_DIAG/saab_diag_master.txt
    sa::initHardware(true);                         // display (PWM held at 0) + touch + exclusive SD
    g_displayHw.setAutoRevealOnFirstFrame(false);   // the shell UI ramps 0 -> target after frame 1
    initErrorSystem();
    initDtcStore();
    s_sdsRouter = router;
    if (!s_sdsRouter) {
        sa::fatalMessage(saabDiagUiShellHeaderTitle(), "UART router unavailable");
    }
    if (sa::sdReady()) {
        icm2CoexistInitOnSdReady(s_sdsRouter, false, true);
    } else {
        icm2CoexistAttachRouter(s_sdsRouter, false);
    }
    xTaskCreatePinnedToCore(sdsUartTask, "SA_DiagUart", 8192, nullptr, 22, &g_taskHandleUart, 0);

    // Wait for initial touch release so the LAUNCH confirmation tap cannot bounce into EXIT
    sa::waitRelease(500UL);
    initTouchNav();
    initIcm2UiShell(ICM2_SHELL_SAAB_DIAG);
    icm2UiSetShellExitHandler(sdsShellExit);
    const BaseType_t okTouch = xTaskCreatePinnedToCore(taskInputTouch, "SA_Touch", 8192, nullptr, 16, &g_taskHandleTouch, 1);
    const bool okUi          = icmSpawnStaticUiRenderTask("SA_DiagUi");
    if (okTouch != pdPASS || !okUi || !g_displayHw.spriteReady()) {
        Serial.printf("[SAAB_DIAG] spawn/sprite fault: okTouch=%d okUi=%u sprite=%u heapInt=%lu\n",
                      static_cast<int>(okTouch), okUi ? 1U : 0U,
                      g_displayHw.spriteReady() ? 1U : 0U,
                      static_cast<unsigned long>(heap_caps_get_free_size(MALLOC_CAP_INTERNAL)));
        g_displayHw.cancelReveal();
        g_displayHw.setBacklight(220U);
    }
    for (;;) {
        vTaskDelay(portMAX_DELAY);
    }
}
