#ifndef C6_PBUS_HPD_SID_HPD_DRIVER_H
#define C6_PBUS_HPD_SID_HPD_DRIVER_H

#include <Arduino.h>
#include <HardwareSerial.h>
#include <stdint.h>

#include "../user_config.h"
#include "../shared_protocol.h"
#include "../common/icm_link.h"
#include "../common/sid_fonts.h"
#include "../common/sid_icons.h"

class SidHpdDriver {
public:
    static constexpr size_t   HPD_CMD_QUEUE_SLOTS = 64U;
    static constexpr size_t   HPD_MAX_FRAME_BYTES = 80U; // Max 0x32 raw tile = DLC 0x45 + 2 = 71 B
    static constexpr uint8_t  MAX_CELLS           = 12U;
    static constexpr uint8_t  GREEN_TILES         = 48U;
    static constexpr uint8_t  ORANGE_TILES        = 8U;
    static constexpr uint8_t  HPD_FADE_STEPS      = 7U;
    static constexpr uint32_t HPD_FADE_STEP_MS    = 40UL; // 7 * 40 ms = 280 ms smooth hardware ramp

    enum PowerState : uint8_t {
        HPD_PWR_AWAKE         = 0, // Active operation (instant or fading illumination)
        HPD_PWR_FADE_TO_SLEEP = 1, // Non-blocking FADE_OUT brightness ramp down to 0
        HPD_PWR_DRAIN_STANDBY = 2, // Final 0x80(0,0) + 0xC0 standby draining on UART1
        HPD_PWR_STRICT_SLEEP  = 3  // Strictly silent: +5V wake LOW, zero HPD TX, zero COBS status TX
    };

    void begin(IcmRouter* router, HardwareSerial* serial);
    void onUartPacket(const IcmPacketHeader& hdr, const uint8_t* payload);
    void tick(uint32_t nowMs);

    // Non-blocking enqueue helpers (Saab 9-3 SID-HPD protocol)
    bool enqueueFrame(uint8_t cmd, const uint8_t* data, size_t len, bool highPrio = false);
    bool enqueueRawBytes(const uint8_t* raw, size_t len);
    bool initLink();
    bool setBacklight(uint8_t green, uint8_t amber);
    bool clearRegion(uint8_t regionId);
    bool drawRegion(uint8_t regionId, uint8_t drawFlag);
    bool makeText(uint8_t regionId, uint8_t sub0, uint8_t sub1,
                  uint16_t x, uint8_t y, uint8_t width, uint8_t font, uint8_t style, const char* txt);
    bool setText(uint8_t regionId, uint8_t sub0, uint8_t sub1,
                 uint8_t visible, uint8_t style, const char* txt);
    bool makeIcon(uint8_t regionId, uint8_t sub0, uint8_t sub1, uint8_t iconId, uint8_t style = 0x00U);
    bool writeRawTile(uint8_t regionId, uint8_t tileX, uint8_t tileY, const uint8_t bits64[64]);
    bool standbyOff();
    void enterSidSleep(uint32_t nowMs, bool immediateCutoff = false);
    void setCoordinatedBusSleep(bool sleeping) { coordinatedBusSleep_ = sleeping; }
    void forceStrictSleepNow();

    PowerState powerState() const { return pwrState_; }
    bool isStrictSleeping() const { return pwrState_ == HPD_PWR_STRICT_SLEEP; }
    bool isSleepInProgress() const { return pwrState_ != HPD_PWR_AWAKE; }
    bool isLinkOk() const { return linkOk_; }
    uint32_t txFrames() const { return txFrames_; }
    uint32_t rxFrames() const { return rxFrames_; }

private:
    enum TxState : uint8_t {
        HPD_TX_BOOT_SETTLE = 0,
        HPD_TX_IDLE        = 1,
        HPD_TX_WAIT_ECHO   = 2,
        HPD_TX_WAIT_REPLY  = 3,
        HPD_TX_PACE_GAP    = 4
    };

    struct QueuedFrame {
        uint8_t len;
        uint8_t cmd;
        uint8_t retriesLeft;
        uint8_t bytes[HPD_MAX_FRAME_BYTES];
    };

    struct ShadowCell {
        bool     created;
        uint16_t x;
        uint8_t  y;
        uint8_t  width;
        uint8_t  font;
        uint8_t  style;
        uint8_t  visible;
        char     text[32];
    };

    bool s3CtrlAlive(uint32_t nowMs) const {
        return s3RendererActive_ &&
               (toolHoldActive_ || (lastSidCtrlRxMs_ != 0U && icm_elapsed_ms(nowMs, lastSidCtrlRxMs_) <= 4000UL));
    }
    static uint8_t computeRawChecksum(const uint8_t* frameBytes, size_t nonCsumLen);
    void setWake5v(bool on);
    bool setBacklightHw(uint8_t green, uint8_t amber);
    void setTargetBacklight(uint8_t green, uint8_t amber, uint32_t nowMs);
    void serviceBrightnessFade(uint32_t nowMs);
    void beginStandbyDrain(uint32_t nowMs);
    void exitSidSleep(uint32_t nowMs, uint32_t settleMs);
    bool sleepHoldoffActive(uint32_t nowMs) const {
        return sleepHoldoffUntilMs_ != 0U && static_cast<int32_t>(nowMs - sleepHoldoffUntilMs_) < 0;
    }
    void pumpTxStateMachine(uint32_t nowMs);
    void finishTransaction(bool ok, uint32_t nowMs);
    void enqueueBootHandshake();
    void handleSidCtrl(const IcmSidCtrlPayload& ctrl, uint32_t nowMs);
    void handleSidCell(const IcmSidCellPayload& cell);
    void handleSidFbDirty(const IcmSidFbDirtyPayload& fb);
    void flushNextDirtyTile();
    void applyOrangeZone(uint8_t iconId, uint8_t iconStyle, uint8_t doorMask);
    void sendStatusToS3();
    void renderFallbackTelem(uint32_t nowMs);

    IcmRouter*      router_           = nullptr;
    HardwareSerial* serial_           = nullptr;

    // Non-blocking TX ring queue & async echo/reply state machine
    QueuedFrame     txQ_[HPD_CMD_QUEUE_SLOTS]{};
    uint8_t         qHead_            = 0U;
    uint8_t         qTail_            = 0U;
    uint8_t         qCount_           = 0U;

    TxState         txState_          = HPD_TX_BOOT_SETTLE;
    PowerState      pwrState_         = HPD_PWR_AWAKE;
    QueuedFrame     curTx_{};
    size_t          echoIdx_          = 0U;
    uint8_t         rxBuf_[HPD_MAX_FRAME_BYTES]{};
    size_t          rxLen_            = 0U;
    uint32_t        stateStartMs_     = 0U;
    uint32_t        lastRxByteMs_     = 0U;
    uint32_t        bootWakeMs_       = 0U;
    uint32_t        bootSettleMs_     = 50U;
    bool            wakeOffPending_   = false;  // 5V wake drops only after the 0xC0 standby frame drained
    uint32_t        wakeOffDeadlineMs_= 0U;
    uint32_t        sleepHoldoffUntilMs_ = 0U;  // 1.5 s: trailing frames / fallback cannot bounce SID awake
    bool            coordinatedBusSleep_ = false;

    // Link, brightness & non-blocking FADE engine state
    bool            linkOk_           = false;
    bool            wake5vOn_         = false;
    bool            displayOff_       = false;
    bool            powerSleeping_    = false;
    bool            s3RendererActive_ = false;
    bool            s3OverrideActive_ = false;
    bool            rawTileMode_      = (SID_HPD_USE_RAW_TILES != 0);
    bool            orangeRawMode_    = false;
    bool            toolHoldActive_   = false;
    bool            haveOrangeFbData_ = false;
    bool            fallbackBuilt_    = false;
    bool            fadeEnabled_      = true;   // Defaults to ICM_SID_TRANS_FADE
    bool            fadeActive_       = false;
    uint8_t         fadeStep_         = 0U;
    uint32_t        lastFadeStepMs_   = 0U;
    uint8_t         curGreenBrt_      = 0U;
    uint8_t         curAmberBrt_      = 0U;
    uint8_t         fadeStartGreen_   = 0U;
    uint8_t         fadeStartAmber_   = 0U;
    uint8_t         targetGreenBrt_   = 0x50U;
    uint8_t         targetAmberBrt_   = 0x00U;
    uint32_t        lastSidCtrlRxMs_  = 0U;
    uint8_t         consecTimeouts_   = 0U;
    uint8_t         lastReplyCmd_     = 0U;
    uint8_t         lastErrCode_      = 0U;
    uint8_t         txRetries_        = 0U;
    uint8_t         lastGreenBrt_     = 0xFFU;
    uint8_t         lastAmberBrt_     = 0xFFU;
    uint32_t        txFrames_         = 0U;
    uint32_t        rxFrames_         = 0U;

    // Region 0x02 orange zone shadow (strictly 0 / hidden unless a real orange alert is active)
    uint8_t         curIconId_        = SID_ICON_NONE;
    uint8_t         curIconStyle_     = 0U;
    uint8_t         curDoorMask_      = 0U;

    // Region 0x01 logical cell shadow
    uint8_t         curLayoutId_      = 0U;
    bool            needLayoutClear_  = true;
    ShadowCell      cells_[MAX_CELLS]{};

    // Local 1-bit framebuffer mirror + dirty tile flags (for 0x32 raw tile mode)
    uint8_t         greenFb_[SID_PANEL_GREEN_BYTES]{};
    uint8_t         orangeFb_[SID_PANEL_ORANGE_BYTES]{};
    uint64_t        dirtyGreenTiles_  = 0ULL;
    uint8_t         dirtyOrangeTiles_ = 0U;
    bool            pendingTileDraw_  = false;

    // Fallback telemetry state (used before S3 SidRenderer comes online)
    IcmTelemFullPayload telem_{};
    bool            haveTelem_        = false;
    uint32_t        lastRenderMs_     = 0U;
    uint32_t        lastStatusMs_     = 0U;
    uint32_t        lastKeepaliveMs_  = 0U;
    char            prevLine1_[36]{};
    char            prevLine2_[36]{};
};

#endif // C6_PBUS_HPD_SID_HPD_DRIVER_H
