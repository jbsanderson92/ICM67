#ifndef S3_MASTER_SHARED_STATE_H
#define S3_MASTER_SHARED_STATE_H

#include <Arduino.h>
#include <atomic>
#include <stdint.h>
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"

#include "../user_config.h"
#include "../shared_protocol.h"

enum UiCmdType : uint8_t {
    UI_CMD_DASH_BTN         = 1,
    UI_CMD_CUSTOM_310       = 2,
    UI_CMD_RTC_SET          = 3,
    UI_CMD_HPD_BRT          = 4,
    UI_CMD_LOG_FLUSH        = 5,
    UI_CMD_SD_TOGGLE        = 6,
    UI_CMD_RESET_TRIP       = 7,
    UI_CMD_SID_ACTION       = 8,
    UI_CMD_SPECIAL_CFG      = 9,
    UI_CMD_CRANK            = 10,
    UI_CMD_SD_SET_MODE      = 11,
    UI_CMD_RESET_PEAK_BOOST = 12,
    UI_CMD_DIAG_CMD         = 13,
    UI_CMD_DTC_SAVE_CSV     = 14,
    UI_CMD_PASSTHROUGH_SET  = 15,
    UI_CMD_BUS_MODE         = 16,
    UI_CMD_WINDOW_CTRL      = 17,
    UI_CMD_MARRIAGE_SYNC    = 18,
    UI_CMD_DASH_START       = 19,
    UI_CMD_TRUNK_RELEASE    = 20,
    UI_CMD_AUDIO_TICK       = 21
};

enum SdLoggingMode : uint8_t {
    LOG_OFF  = 0,
    LOG_IBUS = 1,
    LOG_PBUS = 2,
    LOG_BOTH = 3
};

enum UsbPassthroughMode : uint8_t {
    PT_OFF  = 0,
    PT_PBUS = 1,
    PT_IBUS = 2,
    PT_DUAL = 3
};

enum SdAlertCode : uint8_t {
    SD_ALERT_NONE       = 0,
    SD_ALERT_MISSING    = 1,
    SD_ALERT_WRITE_FAIL = 2,
    SD_ALERT_FULL       = 3,
    SD_ALERT_DROPS      = 4
};

enum SidUiAction : uint8_t {
    SID_ACT_NEXT_PAGE        = 1,
    SID_ACT_SET_PAGE         = 2,
    SID_ACT_CLEAR            = 3,
    SID_ACT_SYNC_PREFS       = 4,
    SID_ACT_SPEED_WARN_DELTA = 5,
    SID_ACT_PREV_PAGE        = 6,
    SID_ACT_SET_SPEED_WARN   = 7,
    SID_ACT_SET_OVERTEMP     = 8,
    SID_ACT_SELECT           = 9,
    SID_ACT_CLEAR_ALL        = 10,
    SID_ACT_SET_SPEED_WARN_EN= 11,
    SID_ACT_TOGGLE_SPEED_WARN= 12,
    SID_ACT_WAKE             = 13
};

enum SidOverTempAlertFlags : uint8_t {
    SID_OT_FLG_COOLANT     = (1U << 0), // CC_HOT_ENGINE (Coolant °F)
    SID_OT_FLG_IAT         = (1U << 1), // CC_HOT_ENGINE (IAT °F)
    SID_OT_FLG_OIL_PRESS   = (1U << 2), // CC_OIL_PRESS_LOW
    SID_OT_FLG_COOLANT_LVL = (1U << 3), // CC_COOLANT_LOW
    SID_OT_FLG_ATF         = (1U << 4)  // CC_GEARBOX_HOT (ATF °F)
};

struct SidUiActionPayload {
    uint8_t action;
    uint8_t pageIdx;
    uint8_t audioSrc;
    uint8_t clock24h;
    uint8_t nightPanel;
    uint8_t manualBrt;
    uint8_t unitModeIdx;
    int8_t  deltaVal;
    uint8_t overTempFlags;
    int16_t coolantF;
    int16_t iatF;
    int16_t atfF;
    uint8_t speedWarnEnabled;
    uint8_t sidTransMode;
    uint8_t tempUnitF;
};

struct UiOutboundCmd {
    UiCmdType type;
    union {
        IcmDashButtonPayload dashBtn;
        IcmCustom310Payload  custom310;
        IcmRtcSetPayload     rtcSet;
        IcmHpdIconBrtPayload hpdBrt;
        SidUiActionPayload   sidAct;
        IcmSpecialCfgPayload specialCfg;
        IcmCrankCmdPayload   crankCmd;
        IcmDiagCmdPayload    diagCmd;
        IcmUiBusModePayload  busMode;
        IcmWindowCtrlPayload   winCtrl;
        IcmMarriageSyncPayload marSync;
        uint8_t                u8Val;
    } data;
};

struct VehicleStateSnapshot {
    // Link & Node Health
    static constexpr uint32_t ICM_NODE_LINK_TIMEOUT_MS = 3500UL;
    bool     c2LinkOk        = false;
    bool     c1LinkOk        = false;
    bool     pbusOk          = false;
    bool     ibusOk          = false;
    bool     hpdOk           = false;
    uint32_t c2LastRxMs      = 0;
    uint32_t c1LastRxMs      = 0;
    uint16_t c2BootSeq       = 0;
    uint16_t c1BootSeq       = 0;
    uint32_t c2RxFrames      = 0;
    uint32_t c1RxFrames      = 0;
    uint32_t uartDrops       = 0;
    uint32_t crcErrors       = 0;
    uint32_t c2CrcErrors     = 0;
    uint32_t c1CrcErrors     = 0;
    uint32_t bootCrcIgnored  = 0;
    IcmBusDiagPayload c2BusDiag{
        0xFFU, 0U, 0U, 0U, 0U, 0U, 0U, { 0xFFFFU, 0xFFFFU, 0xFFFFU, 0xFFFFU }, 0U, 0U
    };
    IcmBusDiagPayload c1BusDiag{
        0xFFU, 0U, 0U, 0U, 0U, 0U, 0U, { 0xFFFFU, 0xFFFFU, 0xFFFFU, 0xFFFFU }, 0U, 0U
    };
    bool     c2BusDiagValid  = false;
    bool     c1BusDiagValid  = false;

    // Power & Telemetry
    uint8_t  powerMode       = ICM_PWR_SLEEP_OFF;
    uint8_t  powerFlags      = 0;
    bool     sysSleeping     = false;
    uint8_t  keyOutRemSec    = 30;
    uint16_t rpm             = 0;
    uint16_t speedKph10      = 0;
    uint32_t lastTelemMs     = 0;
    uint32_t zeroSpeedSinceMs= 0;
    int16_t  coolantC        = -99;
    int16_t  ambientC        = -99;
    int16_t  atfC            = -99;
    int16_t  iatC            = -99;
    bool     iatValid        = false;
    bool     reverseActive   = false;
    bool     scanBusy        = false;
    int8_t   remFuelPct      = -1;
    uint32_t usedFuelMl      = 0;
    uint8_t  boostPct        = 0;
    uint8_t  peakBoostPct    = 0;
    float    boostPsi        = 0.0f;
    float    peakBoostPsi    = 0.0f;
    uint8_t  doorMask        = 0;
    uint8_t  gearPrndm       = 0;
    uint8_t  instBrt         = 255;
    uint16_t batteryMv       = 0;
    uint8_t  dtcCount        = 0;
    uint16_t statusBits      = (ICM2_DEFAULT_MARRIED ? static_cast<uint16_t>(ICM_TEL_MARRIED_045) : 0U);
    uint16_t marriageCodeA   = 0U;
    uint16_t telltaleBits    = 0U;
    uint8_t  dashFbFlags     = 0;
    uint16_t ign060Word      = 0;
    uint8_t  crankStatus     = 0;

    // Card-7 ("TRIONIC") Live T8 Tuning Telemetry
    uint8_t  t8LiveFlags     = (ICM_T8_LIVE_KNK_UNCFG | ICM_T8_LIVE_MIS_UNCFG);
    int16_t  t8IgnDegX10     = 0;
    uint16_t t8KnkCnt[4]{};
    uint16_t t8MissfCnt[4]{};

    // RTC & VIN
    uint16_t rtcYear         = 2026;
    uint8_t  rtcMonth        = 12;
    uint8_t  rtcDay          = 7;
    int8_t   rtcHour         = -1;
    int8_t   rtcMin          = -1;
    int8_t   rtcSec          = -1;
    uint8_t  rtcStat         = 0;
    char     vin[18]         = USER_VEHICLE_VIN;

    // MPG / Trip (computed on Core 0 telemetry arrival)
    float    speedMph        = 0.0f;
    float    instMpg         = 0.0f;
    float    avgMpg          = 0.0f;
    float    tripMiles       = 0.0f;
    float    tripFuelGal     = 0.0f;
    float    rangeMiles      = -1.0f;

    // Virtual O-Bus & SD Logger Stats
    uint32_t obusQueries     = 0;
    uint32_t obusRejects     = 0;
    uint16_t obusLastReqId   = 0;
    uint8_t  obusLastSid     = 0;
    uint8_t  obusLastNrc     = 0;

    bool          sdReady         = false;
    bool          logEnabled      = false;
    SdLoggingMode loggingMode     = LOG_OFF;
    SdAlertCode   sdAlert         = SD_ALERT_NONE;
    char          sdActivePath[48]= "";
    uint32_t      loggedIBus      = 0;
    uint32_t      loggedPBus      = 0;
    uint32_t      ibusBytes       = 0;
    uint32_t      pbusBytes       = 0;
    uint32_t      sdDrops         = 0;

    // USB Passthrough & Quick DTC Scanner Status
    UsbPassthroughMode ptMode          = PT_OFF;
    bool               ptChannelOpen   = false;
    uint32_t           ptTxFrames      = 0;
    uint32_t           ptRxFrames      = 0;
    bool               dtcScanRunning  = false;
    bool               dtcClearRunning = false;
    uint8_t            dtcEcusHeardP   = 0;
    uint8_t            dtcEcusHeardI   = 0;
    uint8_t            dtcLastOpResult = 0;
    uint32_t           dtcOpEndMs      = 0;
    uint32_t           dtcSaveSeq      = 0;
    bool               dtcLastSavedOk  = false;
    char               dtcLastFile[48] = "";

    // Local UI-synced customization mirror & SID-HPD state
    uint8_t  unitCfg         = UI_USE_IMPERIAL_MPG ? 0x20U : 0x10U;
    bool     tempUnitF       = true; // Persistent global °F / °C (defaults to °F)
    uint8_t  doorLockMask    = 0x00U;
    bool     nightPanel      = false;
    bool     espOffActive    = false;
    uint8_t  sidPage             = SID_DEFAULT_PAGE;
    uint8_t  sidSpeedWarnMph     = SID_SPEED_WARN_MPH_DEF;
    bool     sidSpeedWarnEnabled = (SID_SPEED_WARN_ENABLED_DEF != 0);
    uint8_t  sidWarnCount        = 0;
    uint8_t  sidIconId       = 0;
    char     sidSummary[28]  = "D.T.E.";
};

struct UiPerfStats {
    uint16_t measuredFpsX10     = 0;
    uint8_t  targetFps          = 60;
    bool     backpressurePaused = false;
    uint32_t avgDrawUs          = 0;
    uint32_t avgDmaWaitUs       = 0;
    uint32_t avgMutexUs         = 0;
    uint16_t avgStripsSentX10   = 0;
    uint8_t  totalStrips        = 0;
    uint32_t spiHz              = LCD_SPI_WRITE_FREQ;
    uint32_t freeIntHeapBytes   = 0;
};

class Spi2Guard {
public:
    explicit Spi2Guard(bool forSd, uint32_t* outWaitUs = nullptr);
    ~Spi2Guard();
    Spi2Guard(const Spi2Guard&) = delete;
    Spi2Guard& operator=(const Spi2Guard&) = delete;
};

extern SemaphoreHandle_t g_spi2Mutex;
extern QueueHandle_t     g_uiCmdQueue;
extern TaskHandle_t      g_taskHandleUart;
extern TaskHandle_t      g_taskHandleUsb;
extern TaskHandle_t      g_taskHandleSd;
extern TaskHandle_t      g_taskHandleTouch;
extern TaskHandle_t      g_taskHandleUi;

void initSharedState();
void writeSnapshot(const VehicleStateSnapshot& src);
void readSnapshot(VehicleStateSnapshot& dst);
bool pushUiCommand(const UiOutboundCmd& cmd);
void setUiPerfStats(const UiPerfStats& src);
void getUiPerfStats(UiPerfStats& dst);
void setUiFpsStats(uint16_t measuredFpsX10, uint8_t targetFps, bool backpressurePaused);
void getUiFpsStats(uint16_t& measuredFpsX10, uint8_t& targetFps, bool& backpressurePaused);
void injectSimCrcError(uint32_t count = 1U);
uint32_t getSimCrcErrors();
void setGaugeTestMode(bool enabled);
bool toggleGaugeTestMode();
bool isGaugeTestMode();

#endif // S3_MASTER_SHARED_STATE_H
