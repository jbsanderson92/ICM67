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

void sendBusDiag() {
    IcmBusDiagPayload bd{};
    g_ibus.fillBusDiag(bd);
    g_router.send(ICM_NODE_S3_MASTER, ICM_MSG_BUS_DIAG, ICM_FLAG_HIGH_PRIO, &bd, sizeof(bd));
}

void onIBusRx(const twai_message_t& msg, uint32_t nowMs, void* ctx) {
    (void)ctx;
    g_icm2.onIBusFrame(msg, nowMs);
}

void onLocalPacket(const IcmPacketHeader& hdr, const uint8_t* payload, void* ctx) {
    (void)ctx;
    if (hdr.msg_type == ICM_MSG_BUS_DIAG && hdr.payload_len == 0U) {
        sendBusDiag();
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

#if ARDUINO_USB_CDC_ON_BOOT
    Serial.printf("[C6_2] 3/5 DS1339 RTC status=%u\n", static_cast<unsigned>(g_rtc.status()));
    Serial.printf("[C6_2] 4/5 Init TWAI0 I-Bus 33.3k (TX=%d RX=%d)\n",
                  PIN_C6_2_IBUS_TX, PIN_C6_2_IBUS_RX);
#endif
    uint8_t initDbgMode = DEFAULT_DEBUG_BUS_MODE;
    uint8_t initTxFlags = DEFAULT_BUS_TX_FLAGS;
    Icm2Emulator::loadSavedBusCfg(initDbgMode, initTxFlags);
    const bool initListenOnly = false; // TWAI_MODE_NORMAL; DEBUG: ON - PASSIVE is enforced by the driver TX inhibit
    const bool initPassive    = (initDbgMode == ICM_DBG_ON_PASSIVE);
    const bool initAllowHv    = !initPassive && ((initTxFlags & ICM_BUSTX_HV_WAKE_100) != 0U);
    g_ibus.setTxInhibit(initPassive);  // applied BEFORE TWAI install so boot can never emit 0x100 / any frame
    const bool ibusOk = g_ibus.begin(&g_router, initListenOnly, initAllowHv);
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
    g_router.serviceTx();

    if (g_rtc.poll1Hz(nowMs)) {
        if ((nowMs - g_lastRtcEmitMs) >= 1000UL) {
            g_lastRtcEmitMs = nowMs;
            IcmRtcStatusPayload rs{};
            g_rtc.fillStatusPayload(rs);
            g_router.send(ICM_NODE_S3_MASTER, ICM_MSG_RTC_STATUS, ICM_FLAG_HIGH_PRIO, &rs, sizeof(rs));
        }
    }

    g_icm2.tick(nowMs);
    g_router.serviceTx();

    const bool ibusHealthyNow = g_ibus.isHealthy(nowMs);
    if (ibusHealthyNow != g_prevIbusHealthy || (nowMs - g_lastHbMs) >= 500UL) {
        g_prevIbusHealthy = ibusHealthyNow;
        g_lastHbMs        = nowMs;
        sendHeartbeat(nowMs);
    }

    if (!g_ibus.isFlashSafeMode() && (nowMs - g_lastBusDiagMs) >= 1000UL) {
        g_lastBusDiagMs = nowMs;
        sendBusDiag();
    }

    if ((nowMs - g_lastLedMs) >= 500UL) {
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
