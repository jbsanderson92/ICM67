#ifndef S3_MASTER_SID_RENDERER_H
#define S3_MASTER_SID_RENDERER_H

#include <Arduino.h>
#include <stdint.h>

#include "../user_config.h"
#include "../shared_protocol.h"
#include "../common/icm_link.h"
#include "../common/sid_fonts.h"
#include "../common/sid_icons.h"
#include "../common/sid_strings.h"
#include "psram_ring.h"
#include "shared_state.h"

// Extended S3-rendered SID pages. 0..5 = classic ICM_SID_PAGE_* pages; 6..9 = focus pages selected
// directly from THEME > SID & Speed Warning; 10 = exclusive CUSTOM user-configured SID screen.
constexpr uint8_t SID_PAGE_CLOCK_TEMP   = 6U;   // Clock & Temp
constexpr uint8_t SID_PAGE_BOOST_ENGINE = 7U;   // Boost & Engine
constexpr uint8_t SID_PAGE_BATT_BUS     = 8U;   // Battery & Bus Health
constexpr uint8_t SID_PAGE_SPEED_TRIP   = 9U;   // Speed & Trip
constexpr uint8_t SID_PAGE_STD_COUNT    = 10U;  // Normal multi-page cycling pool (0..9)
constexpr uint8_t SID_PAGE_CUSTOM       = 10U;  // Exclusive CUSTOM lock screen (bypasses cycling)
constexpr uint8_t SID_PAGE_TOTAL        = 11U;  // Total valid page IDs (0..10)

enum CustomSidTokenId : uint8_t {
    CSID_TOK_NONE        = 0,  // NONE (BLANK)
    CSID_TOK_BOOST       = 1,  // BOOST
    CSID_TOK_COOLANT     = 2,  // COOLANT
    CSID_TOK_RPM         = 3,  // RPM
    CSID_TOK_VOLTAGE     = 4,  // VOLTAGE
    CSID_TOK_SPEED       = 5,  // SPEED
    CSID_TOK_MPG         = 6,  // MPG
    CSID_TOK_FUEL        = 7,  // FUEL %
    CSID_TOK_IAT_AMB     = 8,  // IAT / AMBIENT
    CSID_TOK_CEL_DTC     = 9,  // CEL / DTC CNT
    CSID_TOK_TRIONIC     = 10, // TRIONIC
    CSID_TOK_CUSTOM_TEXT = 11, // Short safe uppercase ASCII tag
    CSID_TOK_COUNT       = 12
};

constexpr uint8_t CSID_SLOT_COUNT   = 6U; // [0..2] Top L/C/R, [3..5] Row2 L/C/R
constexpr uint8_t CSID_CELL_CHARS   = 9U; // Fixed 9-char space-padded ASCII cell (0x20..0x7E only)
constexpr uint8_t CSID_TAG_MAX_LEN  = 8U; // Restricted to A-Z, 0-9, -, :, /, space

struct __attribute__((packed)) CustomSidConfig {
    uint32_t magic;                  // 'CS01' = 0x43533031UL
    uint8_t  slots[CSID_SLOT_COUNT]; // CSID_TOK_* per slot
    uint8_t  labeledFormat;          // 0 = COMPACT ("14.2V"), 1 = LABELED ("BAT 14.2")
    char     customTag[CSID_TAG_MAX_LEN + 1U];
    uint8_t  crc8;
};

const char* customSidTokenName(uint8_t tok);
void        customSidSetDefaults(CustomSidConfig& cfg);
void        customSidSanitize(CustomSidConfig& cfg);
void        customSidLoadNvs();
void        customSidSaveNvs(const CustomSidConfig& cfg);
void        customSidGetConfig(CustomSidConfig& out, uint32_t* outGen = nullptr);
void        customSidSetConfig(const CustomSidConfig& cfg, bool saveToNvs = true);
// Formats one slot strictly into a fixed 9-char space-padded printable ASCII buffer (0x20..0x7E only).
// Returns false when token == CSID_TOK_NONE (buffer still filled with 9 spaces + '\0').
bool        customSidFormatSlotSafe(uint8_t tok, bool labeled, const char* customTag,
                                    const VehicleStateSnapshot& st, bool useImp,
                                    char outFixed10[CSID_CELL_CHARS + 1U],
                                    int8_t tempUnitFOverride = -1);
// Renders a pixel-accurate 384x64 1-bit green SID preview bitmap for the active CustomSidConfig.
void        customSidRenderPreviewFb(const CustomSidConfig& cfg,
                                     const VehicleStateSnapshot& st,
                                     bool useImp, bool clock24h,
                                     uint8_t outGreenFb[SID_PANEL_GREEN_BYTES],
                                     int8_t tempUnitFOverride = -1);
// Renders a pixel-accurate 384x64 1-bit green SID preview bitmap for ANY SID DISPLAY preset/page
// (CLOCK & TEMP, BOOST & ENG, BATT & BUS, SPEED & TRIP, CUSTOM, and classic pages 0..5), sharing
// SidRenderer's exact formatting logic and substituting clean bench sample telemetry when offline.
void        sidRenderPagePreviewFb(uint8_t pageId,
                                   const CustomSidConfig& cfg,
                                   const VehicleStateSnapshot& st,
                                   bool useImpDist, bool useTempF, bool clock24h,
                                   uint8_t outGreenFb[SID_PANEL_GREEN_BYTES],
                                   uint8_t speedWarnMph = SID_SPEED_WARN_MPH_DEF,
                                   bool speedWarnEnabled = false);

class SidRenderer {
public:
    static constexpr uint8_t GREEN_TILE_COLS = 6U;  // 6 * 64 = 384 px
    static constexpr uint8_t GREEN_TILE_ROWS = 8U;  // 8 * 8  = 64 px
    static constexpr uint8_t GREEN_TILES     = 48U;
    static constexpr uint8_t ORANGE_TILES    = 8U;
    static constexpr uint8_t MAX_CELLS       = 12U;

    enum SidPowerState : uint8_t {
        SID_PWR_ACTIVE = 0,
        SID_PWR_TURTLE_COUNTDOWN,
        SID_PWR_SLEEP_HOLDOFF,
        SID_PWR_SLEEPING
    };

    void init();

    // Feeds live I-Bus / P-Bus frames to decode Check Control warnings
    void onCanRecord(const CanLogRecord& rec, uint32_t nowMs);

    // UI / Dash Button / CLI actions
    void setPage(uint8_t pageIdx);
    void nextPage();
    void prevPage();
    void setSpeedWarn(uint8_t mph);
    void setSpeedWarnEnabled(bool enabled);
    void toggleSpeedWarnEnabled();
    void adjustSpeedWarn(int8_t deltaMph);
    void forceImmediateRefresh(VehicleStateSnapshot& st, IcmRouter* router, uint32_t nowMs);
    void onClearPressed(uint32_t nowMs);
    void onClearAllPressed(uint32_t nowMs);
    void onSelectPressed(uint32_t nowMs);
    void onWakeRequest(uint32_t nowMs);
    void onTripReset(uint32_t nowMs);
    void setTripHours(float hours) { tripHours_ = (hours > 0.0f) ? hours : 0.0f; }
    float tripHours() const { return tripHours_; }
    void syncUiPrefs(uint8_t audioSrc, bool clock24h, bool nightPanel,
                     uint8_t manualBrt, uint8_t unitModeIdx, bool sidFade = true,
                     bool tempUnitF = true);
    void setOverTempAlert(bool coolantHot, bool iatHot, int16_t coolantF, int16_t iatF);
    void setVehicleAlertFlags(uint8_t alertFlags, int16_t coolantF, int16_t iatF, int16_t atfF);
    void setUiOverrides(bool gocanOpen, bool tech2Modal, bool flasherOpen);
    void setPaused(bool paused);
    void onPeerReconnect();
    // Soft return from a standalone mode (IcmBootHandoff): restore the sleep/wake context so the
    // reboot never fakes a cold-boot wake pulse nor forces a premature key-out turtle shutdown.
    void restoreAfterStandalone(bool wasCarAwake, uint8_t powerMode, uint32_t nowMs);

    // Renders 384x64 + 64x64 framebuffers + logical cells and paces UART TX to C6_PBUS_SID
    void tick(VehicleStateSnapshot& st, IcmRouter* router, uint32_t nowMs);

    uint8_t activePage() const { return activePage_; }
    uint8_t speedWarnMph() const { return speedWarnMph_; }
    bool speedWarnEnabled() const { return speedWarnEnabled_; }
    uint8_t activeIconId() const { return ctrl_.icon_id; }
    uint8_t activeWarnCount() const { return activeWarnCount_; }
    const uint8_t* greenFb() const { return greenFb_; }
    const uint8_t* orangeFb() const { return orangeFb_; }
    void formatSummary(char* out, size_t len) const;

private:
    struct LogicalCell {
        bool     active;
        uint16_t x;
        uint8_t  y;
        uint8_t  width;
        uint8_t  font;
        uint8_t  style;
        char     text[32];
    };

    void setFault(uint8_t warnId, bool active);
    void clearAllFaultsOnSleep();
    void refreshGatedFaults(uint32_t nowMs);
    void updateCheckQueue();
    void invalidateAllSidState();
    void updatePowerStateMachine(const VehicleStateSnapshot& st, uint8_t effDoorMask, bool toolOverride, uint32_t nowMs);
    void renderOrangeDate(const VehicleStateSnapshot& st, const char* customFmt, bool useImp);
    void renderClockLeft(const VehicleStateSnapshot& st);
    void rebuildScene(const VehicleStateSnapshot& st, uint32_t nowMs);
    void setCell(uint8_t slot, uint16_t x, uint8_t y, uint8_t w,
                 uint8_t font, uint8_t style, const char* txt);
    void drawCellToFb(const LogicalCell& c);
    void diffFramebuffers();
    void serviceTx(IcmRouter* router, uint32_t nowMs);
    uint8_t computeGreenBrt(const VehicleStateSnapshot& st) const;
    uint8_t computeOrangeIdleBrt(uint8_t greenBrt) const;
    static uint8_t dayOfWeek(uint16_t year, uint8_t month, uint8_t day);

    // 1-bit framebuffers (384x64 green + 64x64 orange) + previous diff shadows
    uint8_t greenFb_[SID_PANEL_GREEN_BYTES]{};
    uint8_t prevGreenFb_[SID_PANEL_GREEN_BYTES]{};
    uint8_t orangeFb_[SID_PANEL_ORANGE_BYTES]{};
    uint8_t prevOrangeFb_[SID_PANEL_ORANGE_BYTES]{};

    uint64_t dirtyGreenMask_  = 0ULL;
    uint8_t  dirtyOrangeMask_ = 0U;

    LogicalCell cells_[MAX_CELLS]{};
    LogicalCell sentCells_[MAX_CELLS]{};
    uint16_t    cellDirtyMask_ = 0U;
    uint8_t     layoutId_      = 1U;
    uint8_t     lastLayoutTag_ = 0xFFU;

    IcmSidCtrlPayload ctrl_{};
    IcmSidCtrlPayload sentCtrl_{};
    bool              ctrlDirty_         = true;
    bool              prevPeerOnline_    = false;
    uint32_t          lastCtrlTxMs_      = 0;
    uint32_t          lastCtrlAttemptMs_ = 0;
    uint32_t          lastRenderMs_      = 0;
    uint32_t          lastPktTxMs_       = 0;

    // UI preferences synced from S3 UI
    uint8_t activePage_       = SID_DEFAULT_PAGE;
    uint8_t audioSrc_         = 0U;
    bool    clock24h_         = false;
    bool    uiNightPanel_     = false;
    uint8_t uiManualBrt_      = 230U;
    uint8_t unitModeIdx_      = UI_USE_IMPERIAL_MPG ? 2U : 0U;
    bool    tempUnitF_        = true; // Persistent global °F / °C (defaults to °F)
    uint8_t speedWarnMph_     = SID_SPEED_WARN_MPH_DEF;
    bool    speedWarnEnabled_ = (SID_SPEED_WARN_ENABLED_DEF != 0);
    bool    sidFadeEnabled_   = true; // Default: ICM_SID_TRANS_FADE

    // Deterministic Wake/Sleep & 3-Second Turtle Power State Machine
    SidPowerState pwrState_              = SID_PWR_ACTIVE;
    uint32_t      pwrStateStartMs_       = 0U;
    uint32_t      noKeyAwakeUntilMs_     = 0U;
    uint32_t      sleepHoldoffUntilMs_   = 0U;
    uint32_t      postWakeSettleAtMs_    = 0U;
    bool          pendingForceReinit_    = false;
    bool          prevKeyPresent_        = false;
    bool          prevToolOverride_      = false;
    bool          prevDoorsLocked_       = false;
    bool          prevIbusOk_            = false;
    uint32_t      lastC2RxFramesSeen_    = 0U;
    uint32_t      lastIbusTrafficMs_     = 0U;
    bool          ibusQuietWhileSleep_   = false;
    bool          userWakePulseReq_      = false;

    // Mode Override State (FLASHER / TECH2 / GoCAN DTC / Speed Warn)
    bool          uiGocanOpen_           = false;
    bool          uiTech2Modal_          = false;
    bool          uiFlasherOpen_         = false;
    bool          ibusFlashFrozen_       = false;
    uint8_t       lastFlashState_        = 0xFFU;
    uint8_t       lastFlashPct5_         = 0xFFU;
    int16_t       lastTech2SentTemp_     = -999;
    uint32_t      lastTech2TempTxMs_     = 0U;
    bool          prevDtcActiveOp_       = false;
    uint32_t      gocanResultUntilMs_    = 0U;
    uint32_t      gocanPostStartMs_      = 0U;
    uint32_t      speedBelowWarnSinceMs_ = 0U;
    uint32_t      speedAboveWarnSinceMs_ = 0U;
    uint32_t      ibusDownSinceMs_       = 0U;
    uint8_t       prevEffDoorMask_       = 0U;
    uint8_t       prevRenderedIconId_    = 0xFFU;
    uint8_t       prevRenderedDoorMask_  = 0xFFU;
    uint32_t      lastUserCfgGen_        = 0U;
    uint32_t      lastCustomSidGen_      = 0U;

    // Check Control fault & CLEAR state
    bool     faultActive_[SID_CC_COUNT]{};
    bool     faultAcked_[SID_CC_COUNT]{};
    uint8_t  warnQueue_[SID_CC_COUNT]{};
    uint8_t  activeWarnCount_ = 0U;
    uint8_t  displayedWarnId_ = 0xFFU;
    bool     rhdMode_         = false;
    bool     ignWasOn_        = false;
    bool     seenCarAwake_    = false;
    bool     engineRunning_   = false;
    bool     cltHot170_       = false;
    bool     hotWarn390_      = false;
    bool     oilLow170_       = false;
    bool     airbagWarn090_   = false;
    bool     engMalf091_      = false;
    bool     limPerf091_      = false;
    bool     battNoChg091_    = false;
    bool     parkBrake300_    = false;
    bool     espFault210_     = false;
    bool     espFault2F0_     = false;
    bool     keyNotAcc060_    = false;
    bool     keyNotAcc480_    = false;
    uint8_t  localDoorMask490_= 0U;
    uint32_t startupCheckMs_  = 0;
    uint32_t tripClearedMs_   = 0;
    uint32_t lastSpeedCalcMs_ = 0;
    float    tripHours_       = 0.0f;
    bool     speedWarnTripped_= false;
    bool     paused_          = false;
    bool     overTempCoolant_ = false;
    bool     overTempIat_     = false;
    bool     uiOilPressAlert_ = false;
    bool     uiCoolantLow_    = false;
    bool     overTempAtf_     = false;
    bool     transHot320_     = false;
    int16_t  overTempCoolantF_= 0;
    int16_t  overTempIatF_    = 0;
    int16_t  overTempAtfF_    = 0;
};

#endif // S3_MASTER_SID_RENDERER_H
