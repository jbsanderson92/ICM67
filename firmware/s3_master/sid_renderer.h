#ifndef S3_MASTER_SID_RENDERER_H
#define S3_MASTER_SID_RENDERER_H

#include <Arduino.h>
#include <stdint.h>

#include "../../user_config.h"
#include "../../shared_protocol.h"
#include "../common/icm_link.h"
#include "../common/sid_fonts.h"
#include "../common/sid_icons.h"
#include "../common/sid_strings.h"
#include "psram_ring.h"
#include "shared_state.h"

class SidRenderer {
public:
    static constexpr uint8_t GREEN_TILE_COLS = 6U;  // 6 * 64 = 384 px
    static constexpr uint8_t GREEN_TILE_ROWS = 8U;  // 8 * 8  = 64 px
    static constexpr uint8_t GREEN_TILES     = 48U;
    static constexpr uint8_t ORANGE_TILES    = 8U;
    static constexpr uint8_t MAX_CELLS       = 12U;

    void init();

    // Feeds live I-Bus / P-Bus frames to decode Check Control warnings
    void onCanRecord(const CanLogRecord& rec, uint32_t nowMs);

    // UI / Dash Button / CLI actions
    void setPage(uint8_t pageIdx);
    void nextPage();
    void prevPage();
    void setSpeedWarn(uint8_t mph);
    void adjustSpeedWarn(int8_t deltaMph);
    void forceImmediateRefresh(VehicleStateSnapshot& st, IcmRouter* router, uint32_t nowMs);
    void onClearPressed(uint32_t nowMs);
    void onSelectPressed(uint32_t nowMs);
    void onTripReset(uint32_t nowMs);
    void syncUiPrefs(uint8_t audioSrc, bool clock24h, bool nightPanel,
                     uint8_t manualBrt, uint8_t unitModeIdx);
    void setOverTempAlert(bool coolantHot, bool iatHot, int16_t coolantF, int16_t iatF);
    void setPaused(bool paused);
    void onPeerReconnect();

    // Renders 384x64 + 64x64 framebuffers + logical cells and paces UART TX to C6_PBUS_SID
    void tick(VehicleStateSnapshot& st, IcmRouter* router, uint32_t nowMs);

    uint8_t activePage() const { return activePage_; }
    uint8_t speedWarnMph() const { return speedWarnMph_; }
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
    void rebuildScene(const VehicleStateSnapshot& st, uint32_t nowMs);
    void setCell(uint8_t slot, uint16_t x, uint8_t y, uint8_t w,
                 uint8_t font, uint8_t style, const char* txt);
    void drawCellToFb(const LogicalCell& c);
    void diffFramebuffers();
    void serviceTx(IcmRouter* router, uint32_t nowMs);
    uint8_t computeGreenBrt(const VehicleStateSnapshot& st) const;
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
    uint8_t activePage_    = SID_DEFAULT_PAGE;
    uint8_t audioSrc_      = 0U;
    bool    clock24h_      = false;
    bool    uiNightPanel_  = false;
    uint8_t uiManualBrt_   = 230U;
    uint8_t unitModeIdx_   = UI_USE_IMPERIAL_MPG ? 2U : 0U;
    uint8_t speedWarnMph_  = SID_SPEED_WARN_MPH_DEF;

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
    int16_t  overTempCoolantF_= 0;
    int16_t  overTempIatF_    = 0;
};

#endif // S3_MASTER_SID_RENDERER_H
