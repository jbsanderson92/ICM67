#include <Arduino.h>
#include <string.h>

#include "../user_config.h"
#include "../shared_protocol.h"
#include "../common/icm_link.h"
#include "rtc_ds1339.h"
#include "ibus_driver.h"
#include "chime_driver.h"
#include "icm2_emulator.h"

namespace {

IcmLinkPort  g_s3Port;
IcmLinkPort  g_c6Port;
IcmRouter    g_router;
RtcDs1339    g_rtc;
IBusDriver   g_ibus;
ChimeDriver  g_chime;
Icm2Emulator g_icm2;

uint32_t g_lastHbMs      = 0;
uint32_t g_lastLedMs     = 0;
uint32_t g_lastRtcEmitMs = 0;
uint32_t g_lastDiagMs    = 0;
uint32_t g_lastBusDiagMs = 0;
bool     g_ledState      = false;
bool     g_prevIbusHealthy = false;

// Coordinated 3-MCU CAN + COBS UART sleep tracking (~10 s external CAN silence after key-OFF)
constexpr uint32_t kBusSleepSilenceMs  = 10000UL;
constexpr uint32_t kBootSleepGraceMs   = 12000UL;
bool     g_sysSleeping        = false;
bool     g_c1EverSeen         = false;
bool     g_c1PbusQuiet        = false;
uint32_t g_lastC1PbusActiveMs = 0;
uint32_t g_s3WakeHoldUntilMs  = 0;
bool     g_s3ScreenAwakeFlag  = true;
uint32_t g_lastS3UiModeMs     = 0;
uint32_t g_lastS3HbRxMs       = 0;
bool     g_prevS3FlashSafe    = false;
uint32_t g_lastC1ResyncMs     = 0;

void wakeSystemFromSleep(uint8_t wakeSource, bool broadcastToPeers, uint32_t nowMs) {
    if (!g_sysSleeping && !g_ibus.isSleepOrVerifying()) {
        return;
    }
    g_sysSleeping = false;
    if (wakeSource == ICM_BUS_PBUS) {
        g_c1PbusQuiet        = false;
        g_lastC1PbusActiveMs = nowMs;
    }
    g_ibus.exitTransceiverSleep();
    g_icm2.setUartSleepActive(false);
    if (broadcastToPeers) {
        IcmSysSleepPayload sp{};
        sp.action      = ICM_SYS_WAKE;
        sp.wake_source = wakeSource;
        sp.flags       = 0U;
        g_router.send(ICM_NODE_BROADCAST, ICM_MSG_SYS_SLEEP, ICM_FLAG_HIGH_PRIO, &sp, sizeof(sp));
    }
    g_lastHbMs      = 0U;
    g_lastBusDiagMs = 0U;
    g_lastRtcEmitMs = 0U;
}

void sendBusDiag() {
    IcmBusDiagPayload bd{};
    g_ibus.fillBusDiag(bd);
    g_router.send(ICM_NODE_S3_MASTER, ICM_MSG_BUS_DIAG, ICM_FLAG_HIGH_PRIO, &bd, sizeof(bd));
}

// DS1339 -> S3 wall-clock sync (S3 calls settimeofday() so FatFS stamps valid file dates).
// Sent immediately at boot, every second while the RTC poll runs, and on S3 request
// (ICM_MSG_RTC_STATUS with an empty payload).
void sendRtcStatus(bool forceRead) {
    const uint32_t nowMs = millis();
    if (forceRead) {
        g_rtc.refreshNow(nowMs);
    }
    IcmRtcStatusPayload rs{};
    g_rtc.fillStatusPayload(rs);
    g_router.send(ICM_NODE_S3_MASTER, ICM_MSG_RTC_STATUS, ICM_FLAG_HIGH_PRIO, &rs, sizeof(rs));
    g_lastRtcEmitMs = nowMs;
}

void onIBusRx(const twai_message_t& msg, uint32_t nowMs, void* ctx) {
    (void)ctx;
    g_icm2.onIBusFrame(msg, nowMs);
}

void onLocalPacket(const IcmPacketHeader& hdr, const uint8_t* payload, void* ctx) {
    (void)ctx;
    const uint32_t nowMs = millis();

    if (hdr.src_node == ICM_NODE_C6_PBUS_HPD) {
        g_c1EverSeen = true;
    }

    if (hdr.msg_type == ICM_MSG_SYS_SLEEP && hdr.payload_len == sizeof(IcmSysSleepPayload)) {
        IcmSysSleepPayload sp{};
        memcpy(&sp, payload, sizeof(sp));
        if (sp.action == ICM_SYS_PBUS_QUIET) {
            g_c1PbusQuiet = true;
        } else if (sp.action == ICM_SYS_WAKE) {
            if (sp.wake_source == ICM_BUS_NONE) {
                g_s3WakeHoldUntilMs = (nowMs + 16000UL) | 1UL;
            } else if (sp.wake_source == ICM_BUS_PBUS) {
                g_c1PbusQuiet        = false;
                g_lastC1PbusActiveMs = nowMs;
            }
            // Broadcasts from S3 or C6_1 are already relayed by IcmRouter; only originate broadcast if addressed locally
            wakeSystemFromSleep(sp.wake_source, hdr.dst_node != ICM_NODE_BROADCAST, nowMs);
        }
        return;
    }

    if (hdr.msg_type == ICM_MSG_UI_BUS_MODE && hdr.payload_len == sizeof(IcmUiBusModePayload)) {
        IcmUiBusModePayload bm{};
        memcpy(&bm, payload, sizeof(bm));
        g_s3ScreenAwakeFlag = (bm.mode_flags & ICM_UIBUS_SCREEN_AWAKE) != 0U;
        g_lastS3UiModeMs    = nowMs;
        if (g_s3ScreenAwakeFlag && g_sysSleeping) {
            g_s3WakeHoldUntilMs = (nowMs + 16000UL) | 1UL;
            wakeSystemFromSleep(ICM_BUS_NONE, true, nowMs);
        }
        return;
    }

    if (hdr.msg_type == ICM_MSG_HEARTBEAT && hdr.payload_len >= 5U) {
        IcmHeartbeatPayload hb{};
        memcpy(&hb, payload, min<size_t>(hdr.payload_len, sizeof(hb)));
        if (hdr.src_node == ICM_NODE_C6_PBUS_HPD && (hb.status_flags & ICM_HB_FLG_BUS_OK) != 0U) {
            g_c1PbusQuiet        = false;
            g_lastC1PbusActiveMs = nowMs;
            if (g_sysSleeping) {
                wakeSystemFromSleep(ICM_BUS_PBUS, true, nowMs);
            }
        } else if (hdr.src_node == ICM_NODE_S3_MASTER) {
            g_lastS3HbRxMs = nowMs;
            const bool nowFlashSafe = (hb.status_flags & ICM_HB_FLG_FLASH_SAFE) != 0U;
            if (nowFlashSafe || (g_prevS3FlashSafe && !nowFlashSafe)) {
                g_s3WakeHoldUntilMs = (nowMs + 16000UL) | 1UL;
            }
            g_prevS3FlashSafe = nowFlashSafe;
            if (g_sysSleeping) {
                g_s3WakeHoldUntilMs = (nowMs + 16000UL) | 1UL;
                wakeSystemFromSleep(ICM_BUS_NONE, true, nowMs);
            }
            if (hdr.dst_node == ICM_NODE_C6_IBUS_RTC) {
                // Unicast S3 heartbeat (broadcasts are already relayed by IcmRouter) -> forward to C6_1.
                IcmPacketHeader fwd = hdr;
                fwd.dst_node  = ICM_NODE_C6_PBUS_HPD;
                fwd.ver_flags = ICM_VER_FLAGS(
                    ICM_GET_VERSION(hdr.ver_flags),
                    static_cast<uint8_t>(ICM_GET_FLAGS(hdr.ver_flags) | ICM_FLAG_RELAYED));
                g_c6Port.enqueueRaw(fwd, payload, hdr.payload_len);
            }
        }
    } else if (hdr.msg_type == ICM_MSG_TELEM_PBUS && hdr.payload_len >= 1U) {
        if (payload[0] != 0U) { // pbus_ok != 0
            g_c1PbusQuiet        = false;
            g_lastC1PbusActiveMs = nowMs;
            if (g_sysSleeping) {
                wakeSystemFromSleep(ICM_BUS_PBUS, true, nowMs);
            }
        }
    } else if (hdr.src_node == ICM_NODE_S3_MASTER &&
               (hdr.msg_type == ICM_MSG_CAN_FRAME || hdr.msg_type == ICM_MSG_CAN_BITRATE ||
                hdr.msg_type == ICM_MSG_DIAG_CMD || hdr.msg_type == ICM_MSG_PING_REQ) &&
               g_sysSleeping) {
        g_s3WakeHoldUntilMs = (nowMs + 16000UL) | 1UL;
        wakeSystemFromSleep(ICM_BUS_NONE, true, nowMs);
    }

    if (hdr.msg_type == ICM_MSG_BUS_DIAG && hdr.payload_len == 0U) {
        sendBusDiag();
        return;
    }
    if (hdr.msg_type == ICM_MSG_RTC_STATUS && hdr.payload_len == 0U) {
        sendRtcStatus(true);   // S3 on-demand RTC sync request
        return;
    }
    if (hdr.msg_type == ICM_MSG_CHIME_EVENT && hdr.payload_len == sizeof(IcmChimePayload)) {
        IcmChimePayload ch{};
        memcpy(&ch, payload, sizeof(ch));
        g_chime.trigger(static_cast<IcmChimeType>(ch.chime_type), ch.on_duration_ms, ch.param_b1, ch.param_b2);
        return;
    }
    if (hdr.msg_type == ICM_MSG_PING_REQ && hdr.payload_len == sizeof(IcmPingReqPayload)) {
        IcmPingReqPayload req{};
        memcpy(&req, payload, sizeof(req));
        IcmPingRespPayload resp{};
        resp.ping_seq   = req.ping_seq;
        resp.echo_tx_us = req.tx_us;
        resp.uart_baud  = UART_BRIDGE_BAUD;
        uint8_t trickleReg = 0xFFU;
        const bool trickleOk = g_rtc.readTrickleReg(trickleReg);
        resp.rtc_trickle_reg = trickleReg;
        uint8_t flg = 0U;
        if (g_icm2.isMarried())                             flg |= ICM_PING_FLG_AUTH_OK;
        if (g_rtc.status() == 2U)                           flg |= ICM_PING_FLG_PERIPH_OK;
        if (trickleOk && trickleReg == 0x00U)               flg |= ICM_PING_FLG_TRICKLE_ZERO;
        if (strcmp(g_icm2.vin(), USER_VEHICLE_VIN) == 0)    flg |= ICM_PING_FLG_VIN_MATCH;
        if (g_ibus.isHealthy(millis()))                     flg |= ICM_PING_FLG_BUS_OK;
        resp.node_flags = flg;
        const uint32_t crcs = g_router.crcErrors();
        resp.crc_errors = static_cast<uint16_t>(crcs > 0xFFFFU ? 0xFFFFU : crcs);
        resp.uart_drops = g_router.uartDrops() + g_router.seqDrops();
        g_router.send(hdr.src_node, ICM_MSG_PING_RESP, ICM_FLAG_HIGH_PRIO, &resp, sizeof(resp));
        return;
    }
    g_icm2.onUartPacket(hdr, payload);
}

void sendHeartbeat(uint32_t nowMs) {
    IcmHeartbeatPayload hb{};
    hb.uptime_ms = nowMs;
    const bool busOk  = g_ibus.isHealthy(nowMs);
    const bool s3Ok   = (g_s3Port.lastRxMs() > 0U) && (icm_elapsed_ms(nowMs, g_s3Port.lastRxMs()) <= 2500UL);
    const bool peerOk = (g_c6Port.lastRxMs() > 0U) && (icm_elapsed_ms(nowMs, g_c6Port.lastRxMs()) <= 3500UL);
    const bool rtcOk  = (g_rtc.status() >= 1U);
    if (busOk)          hb.status_flags |= ICM_HB_FLG_BUS_OK;
    if (s3Ok || peerOk) hb.status_flags |= ICM_HB_FLG_PEER_OK;
    if (rtcOk)          hb.status_flags |= ICM_HB_FLG_PERIPH_OK;
    if (g_ibus.isBusOff()) hb.status_flags |= ICM_HB_FLG_BUS_OFF;

    hb.rx_frames   = g_ibus.rxFrames();
    hb.tx_frames   = g_ibus.txFrames();
    hb.can_drops   = g_ibus.dropCount();
    hb.uart_drops  = g_router.uartDrops() + g_router.seqDrops();
    hb.crc_errors  = static_cast<uint16_t>(g_router.crcErrors() > 0xFFFFU ? 0xFFFFU : g_router.crcErrors());
    hb.twai_tx_err = g_ibus.twaiTxErr();
    hb.twai_rx_err = g_ibus.twaiRxErr();
    // Honest link state: external-frame activity / no-ACK / error-passive / bus-off / coordinated sleep
    uint8_t lf = g_ibus.linkFlags(nowMs);
    if (g_sysSleeping) lf |= static_cast<uint8_t>(ICM_HB_LINK_SLEEP);
    hb.link_flags  = lf;

    g_router.send(ICM_NODE_S3_MASTER, ICM_MSG_HEARTBEAT, ICM_FLAG_HIGH_PRIO, &hb, sizeof(hb));
}

} // namespace

void setup() {
    digitalWrite(PIN_C6_2_IBUS_TX, HIGH);
    pinMode(PIN_C6_2_IBUS_TX, OUTPUT);
    pinMode(TH8056_MODE0_PIN, OUTPUT);
    pinMode(TH8056_MODE1_PIN, OUTPUT);
    digitalWrite(TH8056_MODE0_PIN, LOW);
    digitalWrite(TH8056_MODE1_PIN, LOW);

    pinMode(PIN_C6_2_HB_LED, OUTPUT);
    digitalWrite(PIN_C6_2_HB_LED, HIGH);

    // Initialize both COBS UART links at t=0ms before USB-CDC delay so TX lines never float
    digitalWrite(PIN_C6_2_S3_TX, HIGH);
    pinMode(PIN_C6_2_S3_TX, OUTPUT);
    digitalWrite(PIN_C6_2_LINK_TX, HIGH);
    pinMode(PIN_C6_2_LINK_TX, OUTPUT);
    g_s3Port.begin(&Serial1, PIN_C6_2_S3_RX, PIN_C6_2_S3_TX, UART_BRIDGE_BAUD, 8192, 8192);
    g_c6Port.begin(&Serial0, PIN_C6_2_LINK_RX, PIN_C6_2_LINK_TX, UART_BRIDGE_BAUD, 8192, 4096);
    g_router.init(ICM_NODE_C6_IBUS_RTC, &g_s3Port, &g_c6Port);

#if ARDUINO_USB_CDC_ON_BOOT
    Serial.begin(115200);
    Serial.setTxTimeoutMs(0);
    delay(1200);
    Serial.printf("[C6_2] 1/5 USB-CDC ready (UART_BRIDGE_BAUD=%lu)\n",
                  static_cast<unsigned long>(UART_BRIDGE_BAUD));
    Serial.printf("[C6_2] 2/5 Serial1->S3 (RX=%d TX=%d) & Serial0->C6_1 (RX=%d TX=%d) ready\n",
                  PIN_C6_2_S3_RX, PIN_C6_2_S3_TX, PIN_C6_2_LINK_RX, PIN_C6_2_LINK_TX);
#endif

#if ARDUINO_USB_CDC_ON_BOOT
    Serial.printf("[C6_2] 3/5 Init DS1339 RTC (SDA=%d SCL=%d)\n",
                  PIN_C6_2_RTC_SDA, PIN_C6_2_RTC_SCL);
#endif
    g_rtc.begin();
    sendRtcStatus(true);   // immediate boot RTC sync packet (queued; drained by the first serviceTx)

#if ARDUINO_USB_CDC_ON_BOOT
    Serial.printf("[C6_2] 3/5 DS1339 RTC status=%u\n", static_cast<unsigned>(g_rtc.status()));
    Serial.printf("[C6_2] 4/5 Init TWAI0 I-Bus 33.3k (TX=%d RX=%d)\n",
                  PIN_C6_2_IBUS_TX, PIN_C6_2_IBUS_RX);
#endif
    // Diagnostic-safe PASSIVE boot default: zero ICM2 identity or HV wake frames on boot
    g_ibus.setTxInhibit(true);  // applied BEFORE TWAI install so boot can never emit 0x100 / any frame
    const bool ibusOk = g_ibus.begin(&g_router, false, false);
    g_icm2.begin(&g_router, &g_ibus, &g_rtc, &g_chime);

#if ARDUINO_USB_CDC_ON_BOOT
    Serial.printf("[C6_2] 4/5 TWAI0 I-Bus -> %s\n", ibusOk ? "OK" : "FAIL");
    Serial.println("[C6_2] 5/5 [C6_2] I-Bus + DS1339 RTC + Middle-Hop Router Ready");
#else
    (void)ibusOk;
#endif
}

void loop() {
    g_router.poll(onLocalPacket, nullptr);
    const uint32_t nowMs = millis();

    g_ibus.poll(nowMs, onIBusRx, nullptr);
    if (g_ibus.consumeWakeEdge() ||
        (!g_ibus.isSleepOrVerifying() && g_sysSleeping && g_ibus.hasExternalActivityWithin(nowMs, 250UL))) {
        wakeSystemFromSleep(ICM_BUS_IBUS, true, nowMs);
    }
    g_router.serviceTx();

    if (g_rtc.poll1Hz(nowMs)) {
        if (!g_sysSleeping && (nowMs - g_lastRtcEmitMs) >= 1000UL) {
            sendRtcStatus(false);   // periodic 1 Hz RTC sync (silenced in coordinated bus sleep)
        }
    }

    g_icm2.tick(nowMs);
    g_router.serviceTx();

    if (g_s3WakeHoldUntilMs != 0U && static_cast<int32_t>(nowMs - g_s3WakeHoldUntilMs) >= 0) {
        g_s3WakeHoldUntilMs = 0U;
    }

    if (!g_sysSleeping) {
        const bool s3UiFresh    = (g_lastS3UiModeMs != 0U) && (icm_elapsed_ms(nowMs, g_lastS3UiModeMs) <= 2500UL);
        const bool s3HbFresh    = (g_lastS3HbRxMs != 0U) && (icm_elapsed_ms(nowMs, g_lastS3HbRxMs) <= 2500UL);
        const bool s3ScreenHold = (g_s3WakeHoldUntilMs != 0U) ||
                                  (s3UiFresh ? g_s3ScreenAwakeFlag : s3HbFresh);
        const bool ibusSilent10s = g_ibus.externalSilenceMs(nowMs) >= kBusSleepSilenceMs;
        const bool pbusSilent10s = g_c1PbusQuiet || !g_c1EverSeen ||
                                   (g_lastC1PbusActiveMs == 0U && nowMs >= kBootSleepGraceMs) ||
                                   (g_lastC1PbusActiveMs != 0U && icm_elapsed_ms(nowMs, g_lastC1PbusActiveMs) >= (kBusSleepSilenceMs + 500UL));
        const bool canSleepNow = (nowMs >= kBootSleepGraceMs) &&
                                 (g_icm2.powerMode() == ICM_PWR_SLEEP_OFF) &&
                                 !g_ibus.isFlashSafeMode() &&
                                 !g_ibus.isRawCanStreamEnabled() &&
                                 !g_icm2.isBusyForSleep() &&
                                 !s3ScreenHold &&
                                 ibusSilent10s &&
                                 pbusSilent10s;
        if (canSleepNow) {
            // Put Melexis TH8056 into <60 uA Sleep Mode (MODE0=LOW, MODE1=LOW; wakeup receiver stays active)
            g_ibus.enterTransceiverSleep();
            g_sysSleeping = true;
            g_icm2.setUartSleepActive(true);
            IcmSysSleepPayload sp{};
            sp.action      = ICM_SYS_ENTER_SLEEP;
            sp.wake_source = ICM_BUS_NONE;
            sp.flags       = 0U;
            g_router.send(ICM_NODE_BROADCAST, ICM_MSG_SYS_SLEEP, ICM_FLAG_HIGH_PRIO, &sp, sizeof(sp));
            g_router.serviceTx();
            if (PIN_C6_2_HB_LED >= 0) {
                g_ledState = false;
                digitalWrite(PIN_C6_2_HB_LED, LOW);
            }
#if ARDUINO_USB_CDC_ON_BOOT
            Serial.println("[C6_2] Bus silent >=10s -> TH8056 SLEEP (0/0) & COBS UART quiet");
#endif
            return;
        }
    } else {
        // Coordinated low-power sleep active: keep 1 Mbps COBS UART completely silent until
        // 2-stage OEM HVW RXD wake + 400 ms Listen-Only frame verification passes (or S3/P-Bus wakes).
        if (!g_ibus.isVerifyingWake()) {
            delay(2);
        }
        return;
    }

    const bool ibusHealthyNow = g_ibus.isHealthy(nowMs);
    if (ibusHealthyNow != g_prevIbusHealthy || (nowMs - g_lastHbMs) >= 500UL) {
        g_prevIbusHealthy = ibusHealthyNow;
        g_lastHbMs        = nowMs;
        sendHeartbeat(nowMs);
    }

    const bool c1TimedOut = (g_c6Port.lastRxMs() == 0U)
                                ? (nowMs >= 1500UL)
                                : (icm_elapsed_ms(nowMs, g_c6Port.lastRxMs()) > 2000UL);
    if (c1TimedOut && (g_lastC1ResyncMs == 0U || icm_elapsed_ms(nowMs, g_lastC1ResyncMs) >= 1500UL)) {
        g_lastC1ResyncMs = nowMs;
        g_c6Port.sendSyncDelimiter();
        IcmSysSleepPayload wake{};
        wake.action      = ICM_SYS_WAKE;
        wake.wake_source = ICM_BUS_NONE;
        wake.flags       = 0U;
        g_router.send(ICM_NODE_C6_PBUS_HPD, ICM_MSG_SYS_SLEEP, ICM_FLAG_HIGH_PRIO, &wake, sizeof(wake));
        IcmHeartbeatPayload hb{};
        hb.uptime_ms    = nowMs;
        hb.status_flags = ICM_HB_FLG_PEER_OK | (ibusHealthyNow ? ICM_HB_FLG_BUS_OK : 0U);
        hb.uart_drops   = g_router.uartDrops() + g_router.seqDrops();
        hb.crc_errors   = static_cast<uint16_t>(g_router.crcErrors() > 0xFFFFU ? 0xFFFFU : g_router.crcErrors());
        hb.link_flags   = g_ibus.linkFlags(nowMs);
        g_router.send(ICM_NODE_C6_PBUS_HPD, ICM_MSG_HEARTBEAT, ICM_FLAG_HIGH_PRIO, &hb, sizeof(hb));
        g_router.serviceTx();
    }

    if (!g_ibus.isFlashSafeMode() && (nowMs - g_lastBusDiagMs) >= 1000UL) {
        g_lastBusDiagMs = nowMs;
        sendBusDiag();
    }

    if (PIN_C6_2_HB_LED >= 0 && (nowMs - g_lastLedMs) >= 500UL) {
        g_lastLedMs = nowMs;
        g_ledState  = !g_ledState;
        digitalWrite(PIN_C6_2_HB_LED, g_ledState ? HIGH : LOW);
    }

#if ARDUINO_USB_CDC_ON_BOOT
    if (!g_ibus.isFlashSafeMode() && (nowMs - g_lastDiagMs) >= 3000UL) {
        g_lastDiagMs = nowMs;
        const bool s3Ok = (g_s3Port.lastRxMs() > 0U) && (icm_elapsed_ms(nowMs, g_s3Port.lastRxMs()) <= 3500UL);
        const bool c1Ok = (g_c6Port.lastRxMs() > 0U) && (icm_elapsed_ms(nowMs, g_c6Port.lastRxMs()) <= 3500UL);
        Serial.printf("[LINK C6_2] BAUD=%lu RX_BYTES=%lu(S3:%lu,C1:%lu) RX_VALID_PKTS=%lu CRC_ERR=%lu SEQ_DROP=%lu TX_Q_DROP=%lu | S3=%s C6_1=%s\n",
                      static_cast<unsigned long>(g_s3Port.baud()),
                      static_cast<unsigned long>(g_router.rxBytes()),
                      static_cast<unsigned long>(g_s3Port.rxBytes()),
                      static_cast<unsigned long>(g_c6Port.rxBytes()),
                      static_cast<unsigned long>(g_router.rxPackets()),
                      static_cast<unsigned long>(g_router.crcErrors()),
                      static_cast<unsigned long>(g_router.seqDrops()),
                      static_cast<unsigned long>(g_router.uartDrops()),
                      s3Ok ? "ONLINE" : "OFFLINE",
                      c1Ok ? "ONLINE" : "OFFLINE");
    }
#endif
}
