#include <Arduino.h>
#include <string.h>

#include "../user_config.h"
#include "../shared_protocol.h"
#include "../common/icm_link.h"
#include "pbus_driver.h"
#include "sid_hpd_driver.h"

#if defined(PIN_C6_1_ALT_S3_RX) && defined(PIN_C6_1_ALT_S3_TX)
#error "PIN_C6_1_ALT_S3_* collides with Serial1 (SID-HPD) on ESP32-C6"
#endif

namespace {

IcmLinkPort  g_c6LinkPort;
IcmRouter    g_router;
PBusDriver   g_pbus;
SidHpdDriver g_sidHpd;

uint32_t g_lastHbMs      = 0;
uint32_t g_lastLedMs     = 0;
uint32_t g_lastDiagMs    = 0;
uint32_t g_lastBusDiagMs = 0;
bool     g_ledState      = false;
bool     g_prevPbusHealthy = false;

// Coordinated 3-MCU CAN + COBS UART low-power sleep tracking
constexpr uint32_t kPbusSleepSilenceMs = 10000UL;
bool     g_sysSleeping        = false;
bool     g_pbusQuietReported  = false;
uint32_t g_sleepEnteredMs     = 0;
uint32_t g_lastUartRxWakeMs   = 0;
// Safety ceiling while SID-HPD finishes any in-flight FADE_OUT + 0xC0 standby on UART1 after ENTER_SLEEP.
// All periodic status / keepalive / fallback timers are gated immediately upon sleep entry (zero leak),
// and ticking stops the instant g_sidHpd.isStrictSleeping() locks true.
constexpr uint32_t kSidSleepMaxDrainMs = 750UL;

void wakePbusNodeFromSleep(bool notifyPeers) {
    if (!g_sysSleeping) return;
    g_sysSleeping = false;
    g_pbus.setUartSleepActive(false);
    g_sidHpd.setCoordinatedBusSleep(false);
    g_lastHbMs      = 0U;
    g_lastBusDiagMs = 0U;
    if (notifyPeers) {
        IcmSysSleepPayload sp{};
        sp.action      = ICM_SYS_WAKE;
        sp.wake_source = ICM_BUS_PBUS;
        sp.flags       = 0U;
        g_router.send(ICM_NODE_BROADCAST, ICM_MSG_SYS_SLEEP, ICM_FLAG_HIGH_PRIO, &sp, sizeof(sp));
    }
}

void sendBusDiag() {
    IcmBusDiagPayload bd{};
    g_pbus.fillBusDiag(bd);
    bd.hpd_tx_frames = g_sidHpd.txFrames();
    bd.hpd_rx_frames = g_sidHpd.rxFrames();
    g_router.send(ICM_NODE_S3_MASTER, ICM_MSG_BUS_DIAG, ICM_FLAG_HIGH_PRIO, &bd, sizeof(bd));
}

void onLocalPacket(const IcmPacketHeader& hdr, const uint8_t* payload, void* ctx) {
    (void)ctx;
    const uint32_t nowMs = millis();

    if (hdr.msg_type == ICM_MSG_SYS_SLEEP && hdr.payload_len == sizeof(IcmSysSleepPayload)) {
        IcmSysSleepPayload sp{};
        memcpy(&sp, payload, sizeof(sp));
        if (sp.action == ICM_SYS_ENTER_SLEEP) {
            g_sysSleeping      = true;
            g_sleepEnteredMs   = nowMs;
            g_lastUartRxWakeMs = 0U;
            g_pbus.setUartSleepActive(true);
            g_sidHpd.setCoordinatedBusSleep(true);
            g_sidHpd.enterSidSleep(nowMs, false);
            if (PIN_C6_1_HB_LED >= 0) {
                g_ledState = false;
                digitalWrite(PIN_C6_1_HB_LED, LOW);
            }
#if ARDUINO_USB_CDC_ON_BOOT
            Serial.println("[C6_1] Enter coordinated bus sleep -> COBS UART quiet");
#endif
        } else if (sp.action == ICM_SYS_WAKE) {
            g_lastUartRxWakeMs  = nowMs;
            g_pbusQuietReported = false;
            wakePbusNodeFromSleep(false);
        }
        return;
    }

    // Any valid non-ENTER_SLEEP packet/heartbeat from C6_2 or S3 keeps C6_1 awake and polling.
    g_lastUartRxWakeMs  = nowMs;
    g_pbusQuietReported = false;
    if (g_sysSleeping) {
        wakePbusNodeFromSleep(false);
    }

    if (hdr.msg_type == ICM_MSG_BUS_DIAG && hdr.payload_len == 0U) {
        sendBusDiag();
        return;
    }
    if (hdr.msg_type == ICM_MSG_PING_REQ && hdr.payload_len == sizeof(IcmPingReqPayload)) {
        IcmPingReqPayload req{};
        memcpy(&req, payload, sizeof(req));
        IcmPingRespPayload resp{};
        resp.ping_seq   = req.ping_seq;
        resp.echo_tx_us = req.tx_us;
        resp.uart_baud  = UART_BRIDGE_BAUD;
        resp.rtc_trickle_reg = 0x00U;
        uint8_t passed = 0U;
        const bool immoOk = icm_t8_immo_self_test(&passed);
        uint8_t flg = 0U;
        if (immoOk && passed == 5U)      flg |= ICM_PING_FLG_AUTH_OK;
        if (g_sidHpd.isLinkOk())         flg |= ICM_PING_FLG_PERIPH_OK;
        if (g_pbus.isHealthy(millis()))  flg |= ICM_PING_FLG_BUS_OK;
        resp.node_flags = flg;
        const uint32_t crcs = g_router.crcErrors();
        resp.crc_errors = static_cast<uint16_t>(crcs > 0xFFFFU ? 0xFFFFU : crcs);
        resp.uart_drops = g_router.uartDrops() + g_router.seqDrops();
        g_router.send(hdr.src_node, ICM_MSG_PING_RESP, ICM_FLAG_HIGH_PRIO, &resp, sizeof(resp));
        return;
    }
    if (hdr.msg_type == ICM_MSG_HEARTBEAT &&
        hdr.payload_len >= 5U &&   // legacy 25-byte or current 26-byte (link_flags) heartbeat
        hdr.src_node == ICM_NODE_S3_MASTER) {
        IcmHeartbeatPayload hb{};
        memcpy(&hb, payload, (hdr.payload_len < sizeof(hb)) ? hdr.payload_len : sizeof(hb));
        const uint32_t nowMs = millis();
        const bool wantStream = (hb.status_flags & ICM_HB_FLG_STREAM_PBUS) != 0U;
        const bool wantSafe   = (hb.status_flags & ICM_HB_FLG_FLASH_SAFE) != 0U;
        if (g_sysSleeping && (wantStream || wantSafe)) {
            wakePbusNodeFromSleep(false);
        }
        g_pbus.notifyS3Heartbeat(nowMs);
        g_pbus.setRawCanStreamEnabled(wantStream, nowMs);
        g_pbus.setFlashSafeMode(wantSafe, nowMs);
        return;
    }
    g_pbus.onUartPacket(hdr, payload);
    g_sidHpd.onUartPacket(hdr, payload);
}

void sendHeartbeat(uint32_t nowMs) {
    IcmHeartbeatPayload hb{};
    hb.uptime_ms = nowMs;
    const bool busOk  = g_pbus.isHealthy(nowMs);
    const bool peerOk = (g_c6LinkPort.lastRxMs() > 0U) && (icm_elapsed_ms(nowMs, g_c6LinkPort.lastRxMs()) <= 3500UL);
    const bool hpdOk  = g_sidHpd.isLinkOk();
    if (busOk)             hb.status_flags |= ICM_HB_FLG_BUS_OK;
    if (peerOk)            hb.status_flags |= ICM_HB_FLG_PEER_OK;
    if (hpdOk)             hb.status_flags |= ICM_HB_FLG_PERIPH_OK;
    if (g_pbus.isBusOff()) hb.status_flags |= ICM_HB_FLG_BUS_OFF;

    hb.rx_frames   = g_pbus.rxFrames();
    hb.tx_frames   = g_pbus.txFrames();
    hb.can_drops   = g_pbus.dropCount();
    hb.uart_drops  = g_router.uartDrops() + g_router.seqDrops();
    hb.crc_errors  = static_cast<uint16_t>(g_router.crcErrors() > 0xFFFFU ? 0xFFFFU : g_router.crcErrors());
    hb.twai_tx_err = g_pbus.twaiTxErr();
    hb.twai_rx_err = g_pbus.twaiRxErr();
    // Honest link state: external-frame activity / no-ACK / error-passive / bus-off / coordinated sleep
    uint8_t lf = g_pbus.linkFlags(nowMs);
    if (g_sysSleeping) lf |= static_cast<uint8_t>(ICM_HB_LINK_SLEEP);
    hb.link_flags  = lf;

    g_router.send(ICM_NODE_BROADCAST, ICM_MSG_HEARTBEAT, ICM_FLAG_HIGH_PRIO, &hb, sizeof(hb));
}

} // namespace

void setup() {
    // Recessive boot safety at t=0ms (removes legacy 5000 ms POWER_SETTLE_MS blind spot)
#ifdef PIN_OPT_C6_1_STARTER_RELAY
    digitalWrite(PIN_OPT_C6_1_STARTER_RELAY, LOW);
    pinMode(PIN_OPT_C6_1_STARTER_RELAY, OUTPUT);
#endif
    digitalWrite(PIN_C6_1_PBUS_TX, HIGH);
    pinMode(PIN_C6_1_PBUS_TX, OUTPUT);
    digitalWrite(PIN_C6_1_HPD_TX, HIGH);
    pinMode(PIN_C6_1_HPD_TX, OUTPUT);

    pinMode(PIN_C6_1_HB_LED, OUTPUT);
    digitalWrite(PIN_C6_1_HB_LED, HIGH);

    // Initialize Serial0 COBS daisy-chain link at t=0ms before USB-CDC delay so TX line never floats
    digitalWrite(PIN_C6_1_LINK_TX, HIGH);
    pinMode(PIN_C6_1_LINK_TX, OUTPUT);
    g_c6LinkPort.begin(&Serial0, PIN_C6_1_LINK_RX, PIN_C6_1_LINK_TX, UART_BRIDGE_BAUD, 8192, 8192);
    g_router.init(ICM_NODE_C6_PBUS_HPD, &g_c6LinkPort, nullptr);

#if ARDUINO_USB_CDC_ON_BOOT
    Serial.begin(115200);
    Serial.setTxTimeoutMs(0);
    delay(1200);
    Serial.printf("[C6_1] 1/5 USB-CDC ready (UART_BRIDGE_BAUD=%lu)\n",
                  static_cast<unsigned long>(UART_BRIDGE_BAUD));
    Serial.printf("[C6_1] 2/5 Serial0 daisy-chain link ready (RX=%d TX=%d rxBuf=8192)\n",
                  PIN_C6_1_LINK_RX, PIN_C6_1_LINK_TX);
#endif

#if ARDUINO_USB_CDC_ON_BOOT
    Serial.printf("[C6_1] 3/5 Init TWAI0 P-Bus 500k (TX=%d RX=%d)\n",
                  PIN_C6_1_PBUS_TX, PIN_C6_1_PBUS_RX);
#endif
    const bool twaiOk = g_pbus.begin(&g_router);

#if ARDUINO_USB_CDC_ON_BOOT
    Serial.printf("[C6_1] 3/5 TWAI0 P-Bus -> %s\n", twaiOk ? "OK" : "FAIL");
    Serial.printf("[C6_1] 4/5 Init Serial1 SID-HPD 115.2k (TX=%d RX=%d)\n",
                  PIN_C6_1_HPD_TX, PIN_C6_1_HPD_RX);
#else
    (void)twaiOk;
#endif
    g_sidHpd.begin(&g_router, &Serial1);

#if ARDUINO_USB_CDC_ON_BOOT
    uint8_t immoPassed = 0;
    const bool immoOk = icm_t8_immo_self_test(&immoPassed);
    Serial.printf("[C6_1] 5/5 P-Bus + SID-HPD Ready | Immo Self-Test: %u/5 (%s)\n",
                  static_cast<unsigned>(immoPassed), immoOk ? "PASS" : "FAIL");
#endif
}

void loop() {
    g_router.poll(onLocalPacket, nullptr);
    const uint32_t nowMs = millis();

    g_pbus.poll(nowMs);
    if (g_pbus.hasExternalActivityWithin(nowMs, 250UL)) {
        g_pbusQuietReported = false;
    }
    if (g_pbus.consumeWakeEdge() || (g_sysSleeping && g_pbus.hasExternalActivityWithin(nowMs, 250UL))) {
        g_pbusQuietReported = false;
        wakePbusNodeFromSleep(true);
    }

    g_pbus.tick(nowMs);
    if (!g_sysSleeping) {
        g_sidHpd.tick(nowMs);
    } else if (!g_sidHpd.isStrictSleeping()) {
        if (icm_elapsed_ms(nowMs, g_sleepEnteredMs) < kSidSleepMaxDrainMs) {
            g_sidHpd.tick(nowMs);
        } else {
            g_sidHpd.forceStrictSleepNow();
        }
    }
    g_router.serviceTx();

    if (!g_sysSleeping && !g_pbusQuietReported &&
        nowMs >= kPbusSleepSilenceMs &&
        !g_pbus.isBusyForSleep() &&
        !g_pbus.isRawCanStreamEnabled() &&
        g_pbus.externalSilenceMs(nowMs) >= kPbusSleepSilenceMs &&
        (g_lastUartRxWakeMs == 0U || icm_elapsed_ms(nowMs, g_lastUartRxWakeMs) >= 15000UL)) {
        g_pbusQuietReported = true;
        IcmSysSleepPayload sp{};
        sp.action      = ICM_SYS_PBUS_QUIET;
        sp.wake_source = ICM_BUS_PBUS;
        sp.flags       = 0U;
        g_router.send(ICM_NODE_C6_IBUS_RTC, ICM_MSG_SYS_SLEEP, ICM_FLAG_HIGH_PRIO, &sp, sizeof(sp));
        g_router.serviceTx();
    }

    if (g_sysSleeping && g_lastUartRxWakeMs != 0U && icm_elapsed_ms(nowMs, g_lastUartRxWakeMs) <= 3500UL) {
        wakePbusNodeFromSleep(false);
    }

    if (g_sysSleeping) {
        delay(2);
        return;
    }

    const bool pbusHealthyNow = g_pbus.isHealthy(nowMs);
    if (pbusHealthyNow != g_prevPbusHealthy || (nowMs - g_lastHbMs) >= 500UL) {
        g_prevPbusHealthy = pbusHealthyNow;
        g_lastHbMs        = nowMs;
        sendHeartbeat(nowMs);
    }

    if (!g_pbus.isFlashSafeMode() && (nowMs - g_lastBusDiagMs) >= 1000UL) {
        g_lastBusDiagMs = nowMs;
        sendBusDiag();
    }

    if (PIN_C6_1_HB_LED >= 0 && (nowMs - g_lastLedMs) >= 500UL) {
        g_lastLedMs = nowMs;
        g_ledState  = !g_ledState;
        digitalWrite(PIN_C6_1_HB_LED, g_ledState ? HIGH : LOW);
    }

#if ARDUINO_USB_CDC_ON_BOOT
    if (!g_pbus.isFlashSafeMode() && (nowMs - g_lastDiagMs) >= 3000UL) {
        g_lastDiagMs = nowMs;
        const bool peerOk = (g_c6LinkPort.lastRxMs() > 0U) && (icm_elapsed_ms(nowMs, g_c6LinkPort.lastRxMs()) <= 3500UL);
        Serial.printf("[LINK C6_1] BAUD=%lu RX_BYTES=%lu RX_VALID_PKTS=%lu CRC_ERR=%lu SEQ_DROP=%lu TX_Q_DROP=%lu | PEER_C6_2=%s\n",
                      static_cast<unsigned long>(g_c6LinkPort.baud()),
                      static_cast<unsigned long>(g_c6LinkPort.rxBytes()),
                      static_cast<unsigned long>(g_c6LinkPort.rxPackets()),
                      static_cast<unsigned long>(g_c6LinkPort.crcErrors()),
                      static_cast<unsigned long>(g_c6LinkPort.seqDrops()),
                      static_cast<unsigned long>(g_c6LinkPort.uartDrops()),
                      peerOk ? "ONLINE" : "OFFLINE");
    }
#endif
}
