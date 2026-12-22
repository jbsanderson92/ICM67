// =============================================================================
// flasher_transport.h - ISO 15765-2 (ISO-TP) client over the S3 <-> C6 UART bridge
// -----------------------------------------------------------------------------
// Data path (reuses the existing ICM67 bridge, no new CAN plumbing):
//   TX : engine task -> FlashCanPort::sendFrame() -> flasher UART TX queue ->
//        Task_UartRxTx (single owner of g_router) -> ICM_MSG_CAN_FRAME
//        (ICM_CAN_FLAG_SLCAN_INJ | ICM_CAN_FLAG_TX_ACK_REQ) -> C6 TWAI
//   ACK: C6 ICM_MSG_CAN_TX_ACK (ticket echo) -> flasherOnCanTxAck() -> TX window credit
//   RX : C6 raw stream (heartbeat STREAM_* + FLASH_SAFE => diag IDs flushed immediately)
//        -> pushCanRecord() -> flasherOnCanRecord() -> transport RX queue
//
// Bus routing (by manifest transport.bus):
//   "P-BUS" -> ICM_BUS_PBUS -> ICM_NODE_C6_PBUS_HPD (c6_pbus_hpd, 500k HS-CAN)
//   "I-BUS" -> ICM_BUS_IBUS -> ICM_NODE_C6_IBUS_RTC (c6_ibus_rtc, 33.333k SWCAN)
// The bridge carries 11-bit identifiers only.
// =============================================================================
#ifndef S3_MASTER_FLASHER_TRANSPORT_H
#define S3_MASTER_FLASHER_TRANSPORT_H

#include <Arduino.h>
#include <stddef.h>
#include <stdint.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>

#include "flasher_types.h"
#include "../psram_ring.h"     // CanLogRecord + shared_protocol.h (same include chain as the sketch)

class FlashSessionLog;
class IcmRouter;

// ---- Limits / defaults ---------------------------------------------------------
#define FLASHER_ISOTP_MAX_PAYLOAD     4095U   // 12-bit ISO-TP length
#define FLASHER_RX_QUEUE_DEPTH        128U
#define FLASHER_TX_WINDOW_DEFAULT     8U      // outstanding (un-ACKed) CAN frames when STmin == 0
#define FLASHER_TX_ACK_TIMEOUT_MS     500U
#define FLASHER_N_BS_TIMEOUT_MS       1000U   // wait for FlowControl
#define FLASHER_N_CR_TIMEOUT_MS       1000U   // wait between ConsecutiveFrames
#define FLASHER_P2_DEFAULT_MS         1500U   // first response (UART bridge latency included)
#define FLASHER_FC_WAIT_MAX           16U     // max FC.WAIT frames before abort
#define FLASHER_P2_STAR_STEP_MS       5000UL  // per-0x78 ResponsePending P2* extension step
#define FLASHER_BUSY_REPEAT_RETRIES   3U      // max NRC 0x21 (busyRepeatRequest) retries
#define FLASHER_BUSY_REPEAT_DELAY_MS  100U    // delay between NRC 0x21 retries
#define FLASHER_BUS_SETTLE_MS         700U    // after pausing peers / enabling RX stream

// ---- Results ------------------------------------------------------------------------
enum FlashReqResult : uint8_t {
    FLASH_REQ_OK = 0,
    FLASH_REQ_NRC,          // negative response; see lastNrc()
    FLASH_REQ_TIMEOUT,      // no (final) response within P2 / P2* window
    FLASH_REQ_TX_FAIL,      // CAN TX / bridge / flow-control failure
    FLASH_REQ_PROTOCOL,     // malformed ISO-TP / buffer overflow
    FLASH_REQ_ABORTED,
};
const char* flasherReqResultStr(FlashReqResult r);
const char* flasherNrcStr(uint8_t nrc);
uint8_t     flasherBusIdFromName(const char* bus);   // "P-BUS"/"I-BUS" -> ICM_BUS_*, 0 if unknown

struct FlashCanFrame {
    uint16_t id;
    uint8_t  dlc;
    uint8_t  data[8];
};

// ---- Link abstraction (real C6 bridge or mock ECU) ----------------------------------------
class FlashCanPort {
public:
    virtual ~FlashCanPort() = default;
    // Pause non-essential ICM67 bus traffic on busId and enable raw RX streaming for it.
    virtual bool beginSession(uint8_t busId, String& err) = 0;
    virtual void endSession() = 0;
    // Queue one CAN frame. 'ticket' must later be acknowledged via IsoTpFlashTransport::onTxAck().
    virtual bool sendFrame(uint8_t busId, uint16_t canId, const uint8_t* data, uint8_t dlc, uint32_t ticket) = 0;
    virtual bool sendFrameEx(uint8_t busId, uint16_t canId, const uint8_t* data, uint8_t dlc,
                             uint32_t ticket, uint8_t extraFlags) {
        (void)extraFlags;
        return sendFrame(busId, canId, data, dlc, ticket);
    }
    // Switch / restore the C6 TWAI bitrate. Blocks up to timeoutMs for the C6 reply.
    virtual bool setBitrate(uint8_t busId, uint32_t bps, bool restoreNominal, uint32_t timeoutMs, String& err) = 0;
    // Called from transport wait loops (the mock ECU uses it to emit delayed responses).
    virtual void idle() {}
};

// ---- Transport configuration -------------------------------------------------------------
struct FlashTransportConfig {
    uint8_t  busId           = ICM_BUS_PBUS;
    uint16_t txId            = 0;
    uint16_t rxId            = 0;
    uint16_t funcId          = 0;
    bool     hasFuncId       = false;
    uint32_t nominalBitrate  = 500000UL;
    uint32_t progBitrate     = 500000UL;
    uint16_t testerPresentMs = 2000U;     // 0 = disabled
    bool     functionalTp    = false;     // TesterPresent on funcId (FE 01 3E) instead of physical 01 3E
    uint32_t p2Ms            = FLASHER_P2_DEFAULT_MS;
    uint32_t p2StarMs        = 5000UL;    // ResponsePending window (manifest erase_timeout_ms)
    uint8_t  txWindow        = FLASHER_TX_WINDOW_DEFAULT;
    bool     manageSession   = true;      // call port->beginSession()/endSession() + settle delay
};

// ---- ISO-TP client -------------------------------------------------------------------------
class IsoTpFlashTransport {
public:
    IsoTpFlashTransport() = default;
    IsoTpFlashTransport(const IsoTpFlashTransport&) = delete;
    IsoTpFlashTransport& operator=(const IsoTpFlashTransport&) = delete;

    bool begin(const FlashTransportConfig& cfg, FlashCanPort* port, FlashSessionLog* log, String& err);
    // Stops TesterPresent, restores nominal bitrate (if switched), resumes ICM67 bus tasks.
    void end();
    bool isActive() const { return active_; }

    // Physical request / response with GMLAN 0x7F <sid> 0x78 ResponsePending handling.
    // p2Ms / p2StarMs == 0 -> config defaults. resp includes the response SID byte.
    FlashReqResult request(const uint8_t* req, size_t reqLen, uint8_t* resp, size_t respCap, size_t& respLen,
                           uint32_t p2Ms = 0, uint32_t p2StarMs = 0);
    // Functional request (funcId, ext. addr 0xFE, single frame) whose answer arrives physically on rxId.
    FlashReqResult requestFunctional(const uint8_t* req, uint8_t reqLen, uint8_t* resp, size_t respCap,
                                     size_t& respLen, uint32_t p2Ms = 0, uint32_t p2StarMs = 0);
    // Physical send without waiting for a response (e.g. A5 03, which has no reply).
    FlashReqResult sendOnly(const uint8_t* req, size_t reqLen);
    // Functional single frame on funcId with GMLAN AllNodes extended address (0xFE). len <= 6.
    bool sendFunctional(const uint8_t* data, uint8_t len);
    // Wait until all queued frames have received their C6 CAN_TX_ACK.
    bool flushTx(uint32_t timeoutMs = FLASHER_TX_ACK_TIMEOUT_MS);
    // Drain RX queue for durationMs (feeding watchdog / idle hook) and clear residual frames.
    void drainRx(uint32_t durationMs);
    // Issue SW-CAN 12V HV Wake-Up pulse on I-Bus (skipped on C6_2 if bus already awake).
    bool sendIbusHvWakeup();
    // Waits windowMs for an unsolicited 0x7F <sid> NRC (used after no-reply requests).
    FlashReqResult checkNoNegative(uint8_t sid, uint32_t windowMs);

    // Bitrate control through the C6.
    bool switchBitrate(uint32_t bps, String& err);
    bool restoreNominalBitrate(String& err);
    bool isBitrateSwitched() const { return bitrateSwitched_; }

    // TesterPresent keep-alive (serviced automatically inside every wait loop).
    void setTesterPresentEnabled(bool en);
    void serviceKeepAlive();

    void     requestAbort() { abort_ = true; }
    void     clearAbort() { abort_ = false; }
    uint8_t  lastNrc() const { return lastNrc_; }
    uint16_t lastPendingCount() const { return lastPending_; }
    uint8_t  lastRetryCount() const { return lastBusyRetries_; }
    uint32_t txFrames() const { return txFrames_; }
    uint32_t rxFrames() const { return rxFrames_; }
    uint32_t rxDrops() const { return rxDrops_; }
    uint32_t ackFails() const { return txAckFails_; }
    void     clearAckFails() { txAckFails_ = 0U; }
    uint32_t busTrafficSeen() const { return busTrafficSeen_; }
    const FlashTransportConfig& config() const { return cfg_; }

    // Optional hook called from long waits (engine feeds the task watchdog here).
    void setWaitHook(void (*fn)(void*), void* ctx) { waitHook_ = fn; waitHookCtx_ = ctx; }

    // ---- Feed paths (UART task / mock) ----
    void onRxFrame(uint8_t busId, uint16_t canId, const uint8_t* data, uint8_t dlc);
    void onTxAck(uint32_t ticket, bool ok);

private:
    FlashReqResult sendPayload(const uint8_t* data, size_t len);
    FlashReqResult receivePayload(uint8_t* buf, size_t cap, size_t& outLen, uint32_t deadlineMs);
    FlashReqResult awaitResponse(uint8_t sid, uint8_t* resp, size_t respCap, size_t& respLen,
                                 uint32_t p2Ms, uint32_t p2StarMs);
    bool sendRaw(uint16_t canId, const uint8_t* data, uint8_t dlc);
    bool waitTxCredit(uint32_t maxOutstanding, uint32_t timeoutMs);
    bool popFrame(FlashCanFrame& f, uint32_t timeoutMs);
    void sendFlowControl(uint8_t fs, uint8_t bs, uint8_t stmin);
    bool enforceP3ClientGap();
    void waitTick();
    void flushRx();
    static uint32_t stminToUs(uint8_t st);
    void noteForeignResponder(uint16_t canId);
    void logForeignResponders(const char* when);

    FlashTransportConfig cfg_{};
    FlashCanPort*        port_            = nullptr;
    FlashSessionLog*     log_             = nullptr;
    QueueHandle_t        rxQ_             = nullptr;
    volatile bool        active_          = false;
    volatile bool        abort_           = false;
    bool                 bitrateSwitched_ = false;
    bool                 tpEnabled_       = false;
    bool                 inMultiFrame_    = false;   // physical TP suppressed while true
    uint32_t             tpLastMs_        = 0;
    uint32_t             lastRxDoneMs_    = 0;       // P3_client turnaround anchor (12 ms P-Bus / 20 ms I-Bus)
    uint8_t              lastNrc_         = 0;
    uint16_t             lastPending_     = 0;
    uint8_t              lastBusyRetries_ = 0;
    uint32_t             txFrames_        = 0;
    uint32_t             rxFrames_        = 0;
    volatile uint32_t    rxDrops_         = 0;
    volatile uint32_t    busTrafficSeen_  = 0;
    // Diagnostic responses seen from IDs other than cfg_.rxId (wrong manifest rx_id / bus diagnosis)
    volatile uint16_t    foreignIds_[4]   = {0, 0, 0, 0};
    volatile uint16_t    foreignCnt_[4]   = {0, 0, 0, 0};

    // TX credit window (tickets ACKed by the C6 TWAI driver)
    uint32_t             ticketSeq_       = 0;
    volatile uint8_t     epoch_           = 0;     // ticket generation (rejects stale ACKs)
    volatile uint32_t    txSent_          = 0;
    volatile uint32_t    txAcked_         = 0;
    volatile uint32_t    txAckFails_      = 0;

    void (*waitHook_)(void*) = nullptr;
    void*  waitHookCtx_      = nullptr;
};

// ---- Real C6 bridge port (singleton) -------------------------------------------------------
class C6BridgeCanPort : public FlashCanPort {
public:
    bool beginSession(uint8_t busId, String& err) override;
    void endSession() override;
    bool sendFrame(uint8_t busId, uint16_t canId, const uint8_t* data, uint8_t dlc, uint32_t ticket) override;
    bool sendFrameEx(uint8_t busId, uint16_t canId, const uint8_t* data, uint8_t dlc,
                     uint32_t ticket, uint8_t extraFlags) override;
    bool setBitrate(uint8_t busId, uint32_t bps, bool restoreNominal, uint32_t timeoutMs, String& err) override;
};
C6BridgeCanPort& flasherC6Port();

// ---- ICM67 integration hooks (called from s3_master.ino / CLI) -----------------------------
// "Pause non-essential S3 CAN polling" gate: while a session holds a bus, s3_master.ino sets the
// heartbeat FLASH_SAFE flag (C6s stop ICM2 emulation TX, O-Bus responder, T8 Card-7 polling,
// QuickDtc scanner, crank/windows) and blocks UI QuickDtc/window/crank commands + SLCAN injection.
bool flasherBusSessionActive();               // any flasher session holding a bus
bool flasherBusStreamWanted(uint8_t busId);   // heartbeat STREAM_* request for that bus
// Feed: call from pushCanRecord() (UART task) for every received CAN record.
void flasherOnCanRecord(const CanLogRecord& rec);
// Feed: call from onLocalPacket() for ICM_MSG_CAN_TX_ACK and ICM_MSG_CAN_BITRATE.
void flasherOnCanTxAck(const IcmCanTxAckPayload& ack);
void flasherOnBitrateReply(const uint8_t* payload, uint8_t len);
// Drain queued flasher UART packets. Call from Task_UartRxTx (owner of g_router) every loop.
void flasherServiceUart(IcmRouter& router);

// Mock-ECU loopback self-test (no CAN / no SD). Prints a report, returns true on PASS.
bool flasherRunTransportSelfTest(Print& out = Serial);

#endif // S3_MASTER_FLASHER_TRANSPORT_H
