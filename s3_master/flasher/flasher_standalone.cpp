// =============================================================================
// flasher/flasher_standalone.cpp - Standalone soft-reboot SD FLASHER (targetMode 1)
// -----------------------------------------------------------------------------
// Boots ONLY: display + backlight, FT5x06 touch, exclusive microSD (no sd_logger),
// and a minimal S3 <-> C6 UART router that keeps Flash-Safe asserted on both C6
// nodes (works even when the user had DEBUG: ON - PASSIVE MODE selected, because
// the flasher's raw diagnostic TX path is gated by Flash-Safe, not by the ICM
// emulation mode). On exit Flash-Safe is released, logs/dumps are already closed
// by the engine, SD is unmounted and the S3 soft-reboots back into ICM67.
// =============================================================================
#include <Arduino.h>
#include <SD.h>
#include <driver/uart.h>
#include <esp_attr.h>

#include "../user_config.h"
#include "../shared_protocol.h"
#include "../common/icm_link.h"
#include "../shared_state.h"
#include "../user_sd_config.h"
#include "../boot_handoff.h"
#include "../games/game_boot.h"
#include "../icm2_coexist.h"
#include "../icm2_ui.h"
#include "../display_hw.h"
#include "../err_notify.h"
#include "flasher_engine.h"
#include "flasher_pkg.h"
#include "flasher_transport.h"

namespace {

using sa::kW;
using sa::kH;

IcmRouter*            s_fsRouter        = nullptr;
volatile uint32_t     s_fsC2LastMs      = 0;    // C6_2 I-Bus node
volatile uint32_t     s_fsC1LastMs      = 0;    // C6_1 P-Bus/HPD node
volatile uint32_t     s_fsLastIbusRxMs  = 0;    // Last external I-Bus CAN frame / live heartbeat
volatile bool         s_fsC2Seen        = false;
volatile bool         s_fsC1Seen        = false;
volatile bool         s_fsReleaseSafe   = false;  // true -> heartbeats WITHOUT Flash-Safe
volatile bool         s_fsUartQuiesce   = false;  // true -> Core 0 UART task parked for clean restart
EXT_RAM_BSS_ATTR IcmCanLogBatchPayload s_fsBatch;
VehicleStateSnapshot  s_fsSnap{};

void fsOnPacket(const IcmPacketHeader& hdr, const uint8_t* payload, void* ctx) {
    (void)ctx;
    const uint32_t now   = millis();
    const bool relayed   = (ICM_GET_FLAGS(hdr.ver_flags) & ICM_FLAG_RELAYED) != 0U;
    if (hdr.src_node == ICM_NODE_C6_IBUS_RTC) {
        s_fsC2LastMs = now;
        s_fsC2Seen   = true;
    } else if (hdr.src_node == ICM_NODE_C6_PBUS_HPD) {
        s_fsC1LastMs = now;
        s_fsC1Seen   = true;
        if (relayed) {
            s_fsC2LastMs = now;
            s_fsC2Seen   = true;
        }
    }
    switch (hdr.msg_type) {
        case ICM_MSG_HEARTBEAT:
            if (hdr.payload_len >= 5U) {
                IcmHeartbeatPayload hb{};
                memcpy(&hb, payload, min<size_t>(hdr.payload_len, sizeof(hb)));
                icmS3LinkOnHeartbeat(hdr.src_node, hb, hdr.payload_len, now);   // honest P / I badges
                if (hdr.src_node == ICM_NODE_C6_IBUS_RTC) {
                    const bool ibusLive = (hdr.payload_len >= 6U && (hb.link_flags & ICM_HB_LINK_VALID) != 0U)
                                              ? ((hb.link_flags & ICM_HB_LINK_EXT_LIVE) != 0U)
                                              : ((hb.status_flags & ICM_HB_FLG_BUS_OK) != 0U);
                    s_fsSnap.ibusOk = ibusLive;
                    if (ibusLive) s_fsLastIbusRxMs = (now == 0U) ? 1U : now;
                }
            }
            break;
        case ICM_MSG_BUS_DIAG:
            if (hdr.payload_len == sizeof(IcmBusDiagPayload)) {
                IcmBusDiagPayload bd{};
                memcpy(&bd, payload, sizeof(bd));
                if (hdr.src_node == ICM_NODE_C6_IBUS_RTC) { s_fsSnap.c2BusDiag = bd; s_fsSnap.c2BusDiagValid = true; }
                if (hdr.src_node == ICM_NODE_C6_PBUS_HPD) { s_fsSnap.c1BusDiag = bd; s_fsSnap.c1BusDiagValid = true; }
            }
            break;
        case ICM_MSG_CAN_TX_ACK:
            if (hdr.payload_len == sizeof(IcmCanTxAckPayload)) {
                IcmCanTxAckPayload ack{};
                memcpy(&ack, payload, sizeof(ack));
                flasherOnCanTxAck(ack);
            }
            break;
        case ICM_MSG_CAN_BITRATE:
            flasherOnBitrateReply(payload, hdr.payload_len);
            break;
        case ICM_MSG_CAN_LOG_BATCH:
            if (hdr.payload_len >= 6U) {
                memcpy(&s_fsBatch, payload, hdr.payload_len > sizeof(s_fsBatch) ? sizeof(s_fsBatch) : hdr.payload_len);
                const uint8_t cnt = (s_fsBatch.count > ICM_CAN_BATCH_MAX_RECORDS) ? ICM_CAN_BATCH_MAX_RECORDS : s_fsBatch.count;
                for (uint8_t i = 0; i < cnt; i++) {
                    CanLogRecord rec{};
                    rec.ts_ms  = s_fsBatch.base_ts_ms + s_fsBatch.records[i].dt_ms;
                    rec.can_id = ICM_UNPACK_CAN_ID(s_fsBatch.records[i].id_dlc_flags);
                    rec.bus_id = s_fsBatch.bus_id;
                    rec.dlc    = ICM_UNPACK_CAN_DLC(s_fsBatch.records[i].id_dlc_flags);
                    if (rec.dlc > 8U) rec.dlc = 8U;
                    rec.flags  = ICM_UNPACK_SELF_TX(s_fsBatch.records[i].id_dlc_flags) ? ICM_CAN_FLAG_SELF_TX : ICM_CAN_FLAG_NONE;
                    memcpy(rec.data, s_fsBatch.records[i].data, 8U);
                    flasherOnCanRecord(rec);
                    if (rec.bus_id == ICM_BUS_IBUS && (rec.flags & ICM_CAN_FLAG_SELF_TX) == 0U) {
                        s_fsSnap.ibusOk  = true;
                        s_fsLastIbusRxMs = (now == 0U) ? 1U : now;
                        if (rec.can_id == 0x247U || rec.can_id == 0x101U) {
                            icm2CoexistTeeToolIbusTx(rec.can_id, rec.dlc, rec.data);
                        }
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
                flasherOnCanRecord(rec);
                if (rec.bus_id == ICM_BUS_IBUS && (rec.flags & ICM_CAN_FLAG_SELF_TX) == 0U) {
                    s_fsSnap.ibusOk  = true;
                    s_fsLastIbusRxMs = (now == 0U) ? 1U : now;
                    if (rec.can_id == 0x247U || rec.can_id == 0x101U) {
                        icm2CoexistTeeToolIbusTx(rec.can_id, rec.dlc, rec.data);
                    }
                }
            }
            break;
        case ICM_MSG_POWER_STATE:
            if (hdr.payload_len == sizeof(IcmPowerStatePayload)) {
                IcmPowerStatePayload ps{};
                memcpy(&ps, payload, sizeof(ps));
                s_fsSnap.powerMode  = ps.power_mode;
                s_fsSnap.powerFlags = ps.flags;
                s_fsSnap.ign060Word = static_cast<uint16_t>((static_cast<uint16_t>(ps.key_060[0]) << 8) | ps.key_060[1]);
            }
            break;
        case ICM_MSG_TELEM_PBUS:
            if (hdr.payload_len >= 19U) {
                IcmTelemPbusPayload tp{};
                memcpy(&tp, payload, min<size_t>(hdr.payload_len, sizeof(tp)));
                if (tp.pbus_ok != 0U) {
                    s_fsSnap.pbusOk      = true;
                    s_fsSnap.rpm         = tp.rpm;
                    s_fsSnap.speedKph10  = tp.speed_kph10;
                    s_fsSnap.lastTelemMs = (now == 0U) ? 1U : now;
                } else {
                    s_fsSnap.pbusOk = false;
                }
            }
            break;
        case ICM_MSG_TELEM_FULL:
            if (hdr.payload_len >= 44U) {
                IcmTelemFullPayload tf{};
                memcpy(&tf, payload, min<size_t>(hdr.payload_len, sizeof(tf)));
                s_fsSnap.pbusOk     = (tf.pbus_ok != 0U);
                s_fsSnap.ibusOk     = (tf.ibus_ok != 0U);
                s_fsSnap.ign060Word = tf.ign_060_word;
                if (tf.pbus_ok != 0U || tf.ibus_ok != 0U) {
                    s_fsSnap.rpm         = tf.rpm;
                    s_fsSnap.speedKph10  = tf.speed_kph10;
                    s_fsSnap.lastTelemMs = (now == 0U) ? 1U : now;
                }
            }
            break;
        default:
            break;
    }
}

// Core 0 UART owner: router RX/TX, flasher UART service, Flash-Safe heartbeat, link snapshot.
void fsUartTask(void* arg) {
    (void)arg;
    uint32_t lastHbMs     = 0;
    uint32_t lastSnapMs   = 0;
    uint8_t  prevMask     = 0xFFU;
    bool     wasJobActive = false;
    for (;;) {
        if (s_fsUartQuiesce) {
            vTaskDelay(pdMS_TO_TICKS(10));
            continue;
        }
        s_fsRouter->poll(fsOnPacket, nullptr);
        flasherServiceUart(*s_fsRouter);
        const bool jobActive = !s_fsReleaseSafe && flasherBusSessionActive();
        // Diagnostic-safe isolation: silence periodic 0x627/0x310 VNMF frames only while a job holds the bus;
        // once DONE/FAILED/idle, allow normal I-Bus keepalive so modules do not sleep on the results screen.
        const bool ignActive = !s_fsReleaseSafe && !jobActive &&
                               ((s_fsSnap.powerMode >= ICM_PWR_IGN_ON) ||
                                ((s_fsSnap.powerFlags & ICM_PWR_FLG_IGN_ON) != 0U) ||
                                (s_fsSnap.ign060Word != 0U));
        icm2CoexistTick(ignActive, true);
        s_fsRouter->serviceTx();

        const uint32_t now = millis();
        const bool flashSafe = jobActive;
        const uint8_t mask = static_cast<uint8_t>(
            (flasherBusStreamWanted(ICM_BUS_PBUS) ? static_cast<uint8_t>(ICM_HB_FLG_STREAM_PBUS) : 0U) |
            (flasherBusStreamWanted(ICM_BUS_IBUS) ? static_cast<uint8_t>(ICM_HB_FLG_STREAM_IBUS) : 0U) |
            (flashSafe ? static_cast<uint8_t>(ICM_HB_FLG_FLASH_SAFE) : 0U));
        if (mask != prevMask || (now - lastHbMs) >= 250UL) {
            prevMask = mask;
            lastHbMs = now;
            IcmHeartbeatPayload hb{};
            hb.uptime_ms    = now;
            hb.status_flags = static_cast<uint8_t>((sa::sdReady() ? static_cast<uint8_t>(ICM_HB_FLG_BUS_OK) : 0U) |
                                                   static_cast<uint8_t>(ICM_HB_FLG_PEER_OK) | mask);
            hb.uart_drops   = s_fsRouter->uartDrops() + s_fsRouter->seqDrops();
            hb.crc_errors   = static_cast<uint16_t>(s_fsRouter->crcErrors() > 0xFFFFU ? 0xFFFFU : s_fsRouter->crcErrors());
            s_fsRouter->send(ICM_NODE_BROADCAST, ICM_MSG_HEARTBEAT, ICM_FLAG_HIGH_PRIO, &hb, sizeof(hb));
        }
        if (wasJobActive && !jobActive && !s_fsReleaseSafe) {
            // Release FLASH_SAFE immediately & pulse SW-CAN wakeup so C6_2 / vehicle modules keep I-Bus awake on results screen.
            IcmSysSleepPayload wake{};
            wake.action      = ICM_SYS_WAKE;
            wake.wake_source = ICM_BUS_NONE;
            wake.flags       = 0U;
            s_fsRouter->send(ICM_NODE_BROADCAST, ICM_MSG_SYS_SLEEP, ICM_FLAG_HIGH_PRIO, &wake, sizeof(wake));
            IcmCanFramePayload hv{};
            hv.bus_id      = ICM_BUS_IBUS;
            hv.frame_flags = static_cast<uint8_t>(ICM_CAN_FLAG_SLCAN_INJ | ICM_CAN_FLAG_HV_WAKE | ICM_CAN_FLAG_HV_SKIP_IF_AWAKE);
            hv.can_id      = 0x100U;
            hv.dlc         = 0U;
            s_fsRouter->send(ICM_NODE_C6_IBUS_RTC, ICM_MSG_CAN_FRAME, ICM_FLAG_HIGH_PRIO, &hv, sizeof(hv));
            s_fsRouter->serviceTx();
        }
        wasJobActive = jobActive;
        if ((now - lastSnapMs) >= 50UL) {
            lastSnapMs = now;
            if (s_fsLastIbusRxMs != 0U && (now - s_fsLastIbusRxMs) > 4000UL) {
                s_fsSnap.ibusOk = false;
            }
            s_fsSnap.c2LinkOk   = s_fsC2Seen && (now - s_fsC2LastMs) <= VehicleStateSnapshot::ICM_NODE_LINK_TIMEOUT_MS;
            s_fsSnap.c1LinkOk   = s_fsC1Seen && (now - s_fsC1LastMs) <= VehicleStateSnapshot::ICM_NODE_LINK_TIMEOUT_MS;
            s_fsSnap.c2LastRxMs = s_fsC2LastMs;
            s_fsSnap.c1LastRxMs = s_fsC1LastMs;
            s_fsSnap.sdReady    = sa::sdReady();
            writeSnapshot(s_fsSnap);
            icmS3LinkService(now, s_fsSnap.c1LinkOk, s_fsSnap.c2LinkOk);
            if (icmS3TakeBusDiagPollRequest()) {
                s_fsRouter->send(ICM_NODE_BROADCAST, ICM_MSG_BUS_DIAG, ICM_FLAG_HIGH_PRIO, nullptr, 0U);
            }
        }
        // The shell UI may queue dashboard commands: nothing to forward in FLASHER mode, drain them.
        {
            UiOutboundCmd dropCmd{};
            while (g_uiCmdQueue && xQueueReceive(g_uiCmdQueue, &dropCmd, 0) == pdTRUE) {
            }
        }
        vTaskDelay(pdMS_TO_TICKS(1));
    }
}

// ---- UI: hosted by the shared ICM67 renderer in shell mode ------------------------------------
// The SD FLASHER screens (flasher/flasher_ui.cpp) run inside icm2_ui's standalone shell so the app
// gets the exact dashboard chrome: theme palette, header with top-left EXIT + SETTINGS button,
// honest P / I link badges, the unified "Are you sure you want to exit?" modal and silent
// transitions. This file keeps only the core-0 UART owner + the exit handler.

// Called by the UI task after EXIT is confirmed and the dialog has been dismissed.
void fsShellExit() {
    // 1. Release Flash-Safe on both C6s (heartbeats WITHOUT the flag) - screen stays on the app.
    s_fsReleaseSafe = true;
    delay(350);
    s_fsUartQuiesce = true;
    delay(15);
    if (s_fsRouter) {
        IcmSysSleepPayload wake{};
        wake.action      = ICM_SYS_WAKE;
        wake.wake_source = ICM_BUS_NONE;
        wake.flags       = 0U;
        s_fsRouter->send(ICM_NODE_BROADCAST, ICM_MSG_SYS_SLEEP, ICM_FLAG_HIGH_PRIO, &wake, sizeof(wake));
        IcmHeartbeatPayload hb{};
        hb.uptime_ms    = millis();
        hb.status_flags = static_cast<uint8_t>((sa::sdReady() ? static_cast<uint8_t>(ICM_HB_FLG_BUS_OK) : 0U) |
                                               static_cast<uint8_t>(ICM_HB_FLG_PEER_OK));
        hb.uart_drops   = s_fsRouter->uartDrops() + s_fsRouter->seqDrops();
        hb.crc_errors   = static_cast<uint16_t>(s_fsRouter->crcErrors() > 0xFFFFU ? 0xFFFFU : s_fsRouter->crcErrors());
        s_fsRouter->send(ICM_NODE_BROADCAST, ICM_MSG_HEARTBEAT, ICM_FLAG_HIGH_PRIO, &hb, sizeof(hb));
        s_fsRouter->serviceTx();
        s_fsRouter->serviceTx();
    }
    icmPrepareUart1ForAppRestart();
    flasherPkgManager().releaseBuffers();
    // 2. Record the LIVE 0x060 power state so a key-OFF exit returns straight into panel sleep.
    VehicleStateSnapshot liveSnap{};
    readSnapshot(liveSnap);
    const bool liveCarAwake = (liveSnap.powerMode != ICM_PWR_SLEEP_OFF) || (liveSnap.ign060Word != 0U);
    icmHandoffUpdateLivePower(liveCarAwake, liveSnap.powerMode);
    {
        Spi2Guard guard(true);
        SD.end();
    }
    // 3. Silent exit transition -> GRAM 0x0000 -> PWM 0 -> esp_restart() (no status text)
    icmExitStandaloneToIcm67();
}

} // namespace

void standaloneFlasherRun(IcmLinkPort* c6Port, IcmRouter* router) {
    (void)c6Port;
    sa::initHardware(true);                         // display (PWM held at 0) + touch + exclusive SD
    g_displayHw.setAutoRevealOnFirstFrame(false);   // the shell UI ramps 0 -> target after frame 1
    s_fsRouter = router;
    if (!s_fsRouter) {
        sa::fatalMessage("MODULE FLASHER", "UART router unavailable");
    }
    initErrorSystem();
    icm2CoexistInitOnSdReady(s_fsRouter, false, true);
    if (sa::sdReady()) {
        userSdConfigLoadOrCreate();   // /user_config.json security_keys table (before the package scan)
    }
    xTaskCreatePinnedToCore(fsUartTask, "SA_FlashUart", 8192, nullptr, 22, nullptr, 0);

    initTouchNav();
    initIcm2UiShell(ICM2_SHELL_FLASHER);
    icm2UiSetShellExitHandler(fsShellExit);
    xTaskCreatePinnedToCore(taskInputTouch, "SA_Touch", 8192, nullptr, 16, nullptr, 1);
    xTaskCreatePinnedToCore(taskUiRender, "SA_FlashUi", 16384, nullptr, 12, nullptr, 1);
    for (;;) {
        vTaskDelay(portMAX_DELAY);
    }
}
