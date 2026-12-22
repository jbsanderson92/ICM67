#pragma GCC optimize("O3")

#include "tech2_mode.h"

#include <Arduino.h>
#include <Preferences.h>
#include <SD.h>
#include <SPI.h>
#include <esp_attr.h>
#include <esp_heap_caps.h>
#include <esp_system.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <freertos/task.h>
#if __has_include(<rom/miniz.h>)
#include <rom/miniz.h>
#else
#include <miniz.h>
#endif
#include <math.h>
#include <new>
#include <stdio.h>
#include <string.h>

#include "../user_config.h"
#include "../shared_protocol.h"
#include "../common/icm_link.h"
#include "../common/sid_fonts.h"
#include "../common/sid_icons.h"
#include "shared_state.h"
#include "display_hw.h"
#include "sas_card_helper.h"
#include "icm2_coexist.h"
#include "boot_handoff.h"
#include "tech2_psos_repair.h"

extern "C" {
#include "src/musashi/m68k.h"
}

// =============================================================================
// One-Shot NVS Boot Flag (Safe Recovery on Power Cycle / Reset)
// =============================================================================
bool consumeTech2BootFlag() {
    Preferences prefs;
    uint8_t flag = 0U;
    if (prefs.begin("icm2_boot", false)) {
        flag = prefs.getUChar("t2_mode", 0U);
        if (flag != 0U) {
            prefs.putUChar("t2_mode", 0U);
        }
        prefs.end();
    }
    return (flag != 0U);
}

void requestTech2Reboot() {
    Preferences prefs;
    if (prefs.begin("icm2_boot", false)) {
        prefs.putUChar("t2_mode", 1U);
        prefs.end();
    }
    delay(60);
    ESP.restart();
}

namespace {

// =============================================================================
// Display Geometry & Button Overlay Constants (480x320 w/ TOP_CROP_PIXELS = 15)
// =============================================================================
static constexpr int      T2_VIEW_W          = ICM_LCD_WIDTH;                     // 480
static constexpr int      T2_VIEW_H          = ICM_LCD_HEIGHT - TOP_CROP_PIXELS;  // 305
static constexpr int      T2_SCALED_LCD_H    = 300;                               // 240 * 5 / 4 = 300 px
static constexpr int      T2_SCALED_LCD_Y0   = 2;                                 // Centered inside 305 px
static constexpr uint32_t LCD_FRAME_MS       = 80UL;
static constexpr uint32_t TOUCH_REL_DEB_MS   = 75UL;
static constexpr uint32_t SAME_KEY_LOCKOUT   = 260UL;
static constexpr uint32_t BTN_FLASH_MS       = 130UL;
static constexpr uint32_t REPEAT_INIT_MS     = 550UL;
static constexpr uint32_t REPEAT_CADENCE_MS  = 180UL;
static constexpr uint32_t EXIT_HOLD_MODAL_MS = 5000UL;

static constexpr uint16_t T2_BG_565          = 0x001FU; // Tech 2 Blue
static constexpr uint16_t T2_FG_565          = 0xFFFFU; // Tech 2 White
static constexpr uint16_t BTN_FILL_IDLE_565  = 0x0882U;
static constexpr uint16_t BTN_FILL_PRESS_565 = 0x04DFU;
static constexpr uint16_t BTN_BD_IDLE_565    = 0x67E0U;
static constexpr uint16_t BTN_BD_ALT_565     = 0xFD20U; // Amber border for EXIT/ICM2 actions
static constexpr uint16_t BTN_BD_PRESS_565   = 0xFFFFU;
static constexpr uint16_t BTN_TXT_IDLE_565   = 0xE7FFU;
static constexpr uint16_t BTN_TXT_PRESS_565  = 0xFFFFU;

static inline uint16_t bswap16(uint16_t v) {
    return static_cast<uint16_t>((v << 8) | (v >> 8));
}

static inline uint16_t blend565(uint16_t bg, uint16_t fg, uint8_t alpha) {
    if (alpha == 0U) return bg;
    if (alpha == 255U) return fg;
    const uint32_t inv = 255U - alpha;
    const uint32_t r = (((fg >> 11) & 0x1FU) * alpha + ((bg >> 11) & 0x1FU) * inv) >> 8;
    const uint32_t g = (((fg >> 5)  & 0x3FU) * alpha + ((bg >> 5)  & 0x3FU) * inv) >> 8;
    const uint32_t b = (( fg        & 0x1FU) * alpha + ( bg        & 0x1FU) * inv) >> 8;
    return static_cast<uint16_t>((r << 11) | (g << 5) | b);
}

// =============================================================================
// Tech 2 Main CPU (68332) Constants & Dynamically Allocated Buffers
// =============================================================================
static constexpr uint32_t A24             = 0x00FFFFFFUL;
static constexpr uint32_t FLASH_SIZE      = 0x00040000UL; // 256 KB EPROM
static constexpr uint32_t RAM_BASE        = 0x00100000UL;
static constexpr uint32_t RAM_SIZE        = 0x00100000UL; // 1 MB RAM
static constexpr uint32_t CARD_BASE       = 0x00200000UL;
static constexpr uint32_t CARD_WIN        = 0x00100000UL;
static constexpr uint32_t BANK_SIZE       = 0x00100000UL;
static constexpr uint32_t ERAM_BASE       = 0x00300000UL;
static constexpr uint32_t ERAM_SIZE       = 0x00100000UL; // 1 MB ERAM
static constexpr uint32_t RTC_BASE        = 0x00500000UL;
static constexpr uint32_t RTC_SIZE        = 0x00000800UL;
static constexpr uint32_t CS6_BASE        = 0x00600000UL;
static constexpr uint32_t CS6_SIZE        = 0x00100000UL; // 1 MB CS6 decoded aperture
static constexpr uint32_t CS6_BUF_SIZE    = 0x00010000UL; // 64 KB backing (frees 960 KB PSRAM for 4 MB PCMCIA cache)
static constexpr uint32_t KEY_BASE        = 0x00700000UL;
static constexpr uint32_t KEY_SIZE        = 0x00010000UL; // 64 KB IRAM
static constexpr uint32_t KEYPAD_REG      = 0x00600500UL;
static constexpr uint32_t PCMCIA_BANK_REG = 0x00600600UL;
static constexpr uint32_t SIM7            = 0x007FF000UL;
static constexpr uint32_t SIM_HI          = 0x00FFF000UL;
static constexpr uint32_t SIM_MASK        = 0x00000FFFUL;

static constexpr uint16_t OFF_PICR        = 0x0A22U;
static constexpr uint16_t OFF_PITR        = 0x0A24U;
static constexpr uint16_t OFF_SCSR        = 0x0C0CU;
static constexpr uint16_t OFF_SPCR0       = 0x0C18U;
static constexpr uint16_t OFF_SPCR1       = 0x0C1AU;
static constexpr uint16_t OFF_SPCR2       = 0x0C1CU;
static constexpr uint16_t OFF_SPCR3       = 0x0C1EU;
static constexpr uint16_t OFF_SPSR        = 0x0C1FU;
static constexpr uint16_t OFF_HSRR0       = 0x0E18U;
static constexpr uint16_t OFF_HSRR1       = 0x0E1AU;
static constexpr uint16_t OFF_TICR        = 0x0E08U;
static constexpr uint16_t OFF_CIER        = 0x0E0AU;
static constexpr uint16_t OFF_CISR        = 0x0E20U;

static constexpr uint32_t PAGE_SHIFT        = 13U; // 8 KB 2-way PCMCIA cache page
static constexpr uint32_t PAGE_SIZE         = (1UL << PAGE_SHIFT);
static constexpr uint32_t PAGE_MASK         = (PAGE_SIZE - 1UL);
static constexpr uint32_t MAX_CACHE_SLOTS   = 512U; // 512 * 8 KB = 4 MB
static constexpr uint32_t MAX_CACHE_SETS    = (MAX_CACHE_SLOTS >> 1);

static constexpr uint32_t SSA_BANK_BASE     = 0x00F00000UL;
static constexpr uint32_t SSA_BANK_END      = 0x01000000UL;
static constexpr uint32_t SSA_SECTOR_OFFSET = (15UL << 20U) | (14UL << 16U); // Upper PCMCIA 28F016S5 NVRAM erase block
static constexpr size_t   SSA_SECTOR_SIZE   = 0x00010000UL; // Full 64 KB SSA erase sector (backward-compatible w/ 714 B saves)
static constexpr size_t   SSA_LEGACY_SIZE   = 714U;

// =============================================================================
// CANdi CPU 1 (MC68331 + 3x SJA1000) Constants
// =============================================================================
static constexpr uint32_t CANDI_ROM_BASE  = 0x00010000UL;
static constexpr size_t   CANDI_ROM_SIZE  = 0x00010000UL; // 64 KB
static constexpr uint32_t CANDI_RAM_BASE  = 0x00100000UL;
static constexpr size_t   CANDI_RAM_SIZE  = 0x00040000UL; // 256 KB
static constexpr uint32_t CANDI_ENTRY_PC  = 0x00010040UL;
static constexpr uint32_t CANDI_INV_BASE  = 0x00004000UL;
static constexpr size_t   CANDI_INV_SIZE  = 203U;

// =============================================================================
// Dynamic Runtime State (Allocated ONLY in tech2ModeSetup)
// =============================================================================
IcmLinkPort* g_t2Port   = nullptr;
IcmRouter*   g_t2Router = nullptr;

File         g_cardFile;
uint32_t     g_cardLen     = 0U;
uint32_t     g_cardFilePos = 0xFFFFFFFFUL;
char         g_cardPath[64] = "";

uint8_t*     t2_flash       = nullptr;
uint8_t*     t2_ram         = nullptr;
uint8_t*     t2_eram        = nullptr;
uint8_t*     t2_cs6         = nullptr;
uint8_t*     t2_iram        = nullptr;
uint8_t*     pcmcia_cache   = nullptr;
uint16_t*    page_tags      = nullptr;
uint8_t*     pcmcia_set_lru = nullptr;
uint32_t     pcmcia_set_mask= 127U;
uint32_t     g_mruCardPage  = 0xFFFFFFFFUL;
const uint8_t* g_mruCardPtr = nullptr;
uint8_t*     t2_sim         = nullptr;
uint8_t*     t2_rtc         = nullptr;
uint8_t*     t2_attr_mem    = nullptr;
uint8_t*     ssa_nvram      = nullptr;

uint8_t*     candi_rom      = nullptr;
uint8_t*     candi_ram      = nullptr;
uint8_t*     candi_inv      = nullptr;
bool         g_candiLoaded  = false;

void*        g_ctxTech2     = nullptr;
void*        g_ctxCandi     = nullptr;
volatile uint8_t g_activeCpu = 0U; // 0 = Tech2 (MC68332), 1 = CANdi (MC68331)
volatile int16_t  g_t2AmbientC        = -99;
volatile bool     g_t2UseImperial     = (UI_USE_IMPERIAL_MPG != 0);
volatile bool     g_t2TempUnitF       = true;
volatile uint8_t  g_t2PowerMode       = ICM_PWR_SLEEP_OFF;
volatile uint16_t g_t2Ign060Word      = 0U;
volatile uint32_t g_t2LastIbusExtRxMs = 0U;
uint16_t          g_t2LastIbusDiagId  = 0U;

LGFX_Sprite* g_canvas       = nullptr;
uint8_t*     g_t2Mono       = nullptr; // 240 x 40 bytes packed 1bpp SED1335 frame
uint8_t*     g_prevMono     = nullptr; // Previous rendered 1bpp frame for SPI2 skip
bool         g_lcdFrameValid= false;
bool         g_prevLinkC2Ok = false;
bool         g_prevLinkC1Ok = false;
uint8_t      g_prevOverlay  = 0xFFU;
bool         g_prevQuitOpen = false;
uint8_t      g_prevBtnScale = 0xFFU;
uint8_t      g_prevBrtPct   = 0xFFU;
bool         g_prevSasOpen  = false;
uint16_t     g_mixLutBe[5]{};

bool         g_bootFailed   = false;
char         g_failMsg1[64] = "";
char         g_failMsg2[64] = "";

portMUX_TYPE g_keyMux       = portMUX_INITIALIZER_UNLOCKED;
portMUX_TYPE g_canMux       = portMUX_INITIALIZER_UNLOCKED;

volatile uint32_t dbg_pc       = 0U;
volatile uint32_t dbg_sp       = 0U;
volatile uint32_t dbg_sr       = 0U;
volatile uint64_t total_cycles = 0ULL;
volatile uint32_t cache_misses = 0U;
volatile uint32_t pit_ticks    = 0U;
volatile bool     cpu_running  = false;
volatile bool     c2_link_ok   = false;
volatile bool     c1_link_ok   = false;
volatile uint32_t g_c2LastRxMs = 0U;
volatile uint32_t g_c1LastRxMs = 0U;
volatile uint64_t g_sdStallUs  = 0ULL;
volatile uint32_t c2_rx_frames = 0U;
volatile uint32_t c1_rx_frames = 0U;
volatile uint32_t can_tx_cnt   = 0U;
volatile uint32_t can_rx_cnt   = 0U;
volatile uint32_t u2c_frames   = 0U;
volatile uint32_t c2u_bytes    = 0U;
uint64_t          g_candiInitCycles   = 0ULL;
volatile bool     g_bootSplashReached = false;
volatile bool     g_candiActive       = false;
volatile uint32_t g_candiFastUntilMs  = 0U;
volatile bool     g_inIdleLongSlice   = false;
bool              g_inCpuExecute      = false;
int               g_lastT2Irq         = 0;
int               g_lastCandiIrq      = 0;

// =============================================================================
// SED1335 Controller
// =============================================================================
static constexpr uint32_t VRAM_SIZE = 65536UL;

struct Sed1335 {
    uint8_t* vram            = nullptr;
    uint32_t cursor          = 0U;
    uint8_t  cmd             = 0U;
    uint8_t  params[16]{};
    uint8_t  param_len       = 0U;
    uint8_t  params_left     = 0U;
    uint8_t  status          = 0x00U;
    volatile uint32_t data_wr = 0U;
    volatile uint32_t cmd_wr  = 0U;
    uint32_t sad1            = 0x0000U;
    uint32_t sad2            = 0x1000U;
    uint32_t ap              = 40U;
    uint8_t  fx              = 8U;
    uint8_t  fy              = 8U;
    uint8_t  system_set      = 0x30U;
    uint16_t cgram_addr      = 0U;
    uint8_t  overlay_mode    = 0U;
    uint8_t  cursor_dir      = 0U;
    bool     display_on      = true;
    uint8_t  display_mode    = 0x14U;
    uint8_t  read_phase      = 0U;
    volatile bool dirty      = true;

    inline void advance_cursor() {
        int32_t delta = 1;
        switch (cursor_dir) {
            case 0:  delta =  1; break;
            case 1:  delta = -1; break;
            case 2:  delta = -static_cast<int32_t>(ap); break;
            default: delta =  static_cast<int32_t>(ap); break;
        }
        cursor = static_cast<uint32_t>(static_cast<int32_t>(cursor) + delta) & 0xFFFFU;
    }

    void write_cmd(uint8_t v) {
        if (cmd == 0x44U && param_len > 0U && params_left > 0U) {
            if (param_len >= 2U) sad1 = static_cast<uint32_t>(params[0]) | (static_cast<uint32_t>(params[1]) << 8);
            if (param_len == 3U) sad2 = sad1;
            else if (param_len >= 5U) sad2 = static_cast<uint32_t>(params[3]) | (static_cast<uint32_t>(params[4]) << 8);
            dirty = true;
        }
        if (v >= 0x4CU && v <= 0x4FU) cursor_dir = v & 3U;
        if (v == 0x58U) { display_on = false; dirty = true; }
        if (v == 0x59U) { display_on = true;  dirty = true; }

        cmd_wr = cmd_wr + 1U;
        cmd         = v;
        param_len   = 0U;
        read_phase  = 0U;
        switch (v) {
            case 0x40U: params_left = 8U; break;
            case 0x44U: params_left = 6U; break;
            case 0x46U: params_left = 2U; break;
            case 0x58U: case 0x59U: case 0x5AU: case 0x5BU: params_left = 1U; break;
            case 0x5CU: case 0x5DU: params_left = 2U; break;
            default:    params_left = 0U; break;
        }
    }

    uint8_t read_data() {
        if (cmd == 0x47U) {
            if (read_phase == 0U) { read_phase = 1U; return static_cast<uint8_t>(cursor & 0xFFU); }
            read_phase = 0U;
            return static_cast<uint8_t>((cursor >> 8) & 0xFFU);
        }
        if (cmd == 0x43U) {
            const uint8_t val = vram[cursor & 0xFFFFU];
            advance_cursor();
            return val;
        }
        return 0x00U;
    }

    inline void write_data(uint8_t v) {
        data_wr = data_wr + 1U;
        if (__builtin_expect(params_left > 0U, 0)) {
            if (param_len < sizeof(params)) params[param_len++] = v;
            params_left--;
            if (cmd == 0x40U && param_len == 8U) {
                system_set = params[0];
                fx = (params[1] & 0x07U) + 1U;
                fy = (params[2] & 0x1FU) + 1U;
                ap = static_cast<uint32_t>(params[6]) | (static_cast<uint32_t>(params[7]) << 8);
                if (ap == 0U) ap = 40U;
                dirty = true;
            } else if (cmd == 0x44U) {
                if (param_len == 2U) { sad1 = static_cast<uint32_t>(params[0]) | (static_cast<uint32_t>(params[1]) << 8); dirty = true; }
                if (param_len == 5U) { sad2 = static_cast<uint32_t>(params[3]) | (static_cast<uint32_t>(params[4]) << 8); dirty = true; }
            } else if (cmd == 0x5BU) {
                overlay_mode = params[0]; dirty = true;
            } else if (cmd == 0x5CU && param_len == 2U) {
                cgram_addr = static_cast<uint16_t>(params[0]) | (static_cast<uint16_t>(params[1]) << 8); dirty = true;
            } else if (cmd == 0x59U && param_len >= 1U) {
                display_mode = params[0]; dirty = true;
            } else if (cmd == 0x46U && param_len == 2U) {
                cursor = static_cast<uint32_t>(params[0]) | (static_cast<uint32_t>(params[1]) << 8);
            }
            return;
        }
        if (cmd != 0x42U) return;
        vram[cursor & 0xFFFFU] = v;
        advance_cursor();
        dirty = true;
    }
} sed;

static inline uint8_t get_font_row(uint8_t c, uint8_t row) {
    if (row >= 8U) return 0U;
    switch (c) {
        case 'A': { static const uint8_t g[8]={0,0x18,0x3c,0x66,0x7e,0x66,0x66,0}; return g[row]; }
        case 'B': { static const uint8_t g[8]={0,0x7c,0x66,0x7c,0x66,0x66,0x7c,0}; return g[row]; }
        case 'C': { static const uint8_t g[8]={0,0x3c,0x66,0x60,0x60,0x66,0x3c,0}; return g[row]; }
        case 'D': { static const uint8_t g[8]={0,0x78,0x6c,0x66,0x66,0x6c,0x78,0}; return g[row]; }
        case 'E': { static const uint8_t g[8]={0,0x7e,0x60,0x7c,0x60,0x60,0x7e,0}; return g[row]; }
        case 'F': { static const uint8_t g[8]={0,0x7e,0x60,0x7c,0x60,0x60,0x60,0}; return g[row]; }
        case 'G': { static const uint8_t g[8]={0,0x3c,0x66,0x60,0x6e,0x66,0x3c,0}; return g[row]; }
        case 'H': { static const uint8_t g[8]={0,0x66,0x66,0x7e,0x66,0x66,0x66,0}; return g[row]; }
        case 'I': { static const uint8_t g[8]={0,0x3c,0x18,0x18,0x18,0x18,0x3c,0}; return g[row]; }
        case 'J': { static const uint8_t g[8]={0,0x1e,0x0c,0x0c,0x0c,0x6c,0x38,0}; return g[row]; }
        case 'K': { static const uint8_t g[8]={0,0x66,0x6c,0x78,0x78,0x6c,0x66,0}; return g[row]; }
        case 'L': { static const uint8_t g[8]={0,0x60,0x60,0x60,0x60,0x60,0x7e,0}; return g[row]; }
        case 'M': { static const uint8_t g[8]={0,0x63,0x77,0x7f,0x6b,0x63,0x63,0}; return g[row]; }
        case 'N': { static const uint8_t g[8]={0,0x66,0x76,0x7e,0x6e,0x66,0x66,0}; return g[row]; }
        case 'O': { static const uint8_t g[8]={0,0x3c,0x66,0x66,0x66,0x66,0x3c,0}; return g[row]; }
        case 'P': { static const uint8_t g[8]={0,0x7c,0x66,0x66,0x7c,0x60,0x60,0}; return g[row]; }
        case 'Q': { static const uint8_t g[8]={0,0x3c,0x66,0x66,0x66,0x6c,0x36,0}; return g[row]; }
        case 'R': { static const uint8_t g[8]={0,0x7c,0x66,0x66,0x7c,0x6c,0x66,0}; return g[row]; }
        case 'S': { static const uint8_t g[8]={0,0x3c,0x66,0x30,0x0c,0x66,0x3c,0}; return g[row]; }
        case 'T': { static const uint8_t g[8]={0,0x7e,0x18,0x18,0x18,0x18,0x18,0}; return g[row]; }
        case 'U': { static const uint8_t g[8]={0,0x66,0x66,0x66,0x66,0x66,0x3c,0}; return g[row]; }
        case 'V': { static const uint8_t g[8]={0,0x66,0x66,0x66,0x66,0x3c,0x18,0}; return g[row]; }
        case 'W': { static const uint8_t g[8]={0,0x63,0x63,0x6b,0x7f,0x77,0x63,0}; return g[row]; }
        case 'X': { static const uint8_t g[8]={0,0x66,0x66,0x3c,0x18,0x3c,0x66,0}; return g[row]; }
        case 'Y': { static const uint8_t g[8]={0,0x66,0x66,0x3c,0x18,0x18,0x18,0}; return g[row]; }
        case 'Z': { static const uint8_t g[8]={0,0x7e,0x0c,0x18,0x30,0x60,0x7e,0}; return g[row]; }
        case 'a': { static const uint8_t g[8]={0,0,0x3c,0x06,0x3e,0x66,0x3e,0}; return g[row]; }
        case 'b': { static const uint8_t g[8]={0,0x60,0x60,0x7c,0x66,0x66,0x7c,0}; return g[row]; }
        case 'c': { static const uint8_t g[8]={0,0,0x3c,0x60,0x60,0x60,0x3c,0}; return g[row]; }
        case 'd': { static const uint8_t g[8]={0,0x06,0x06,0x3e,0x66,0x66,0x3e,0}; return g[row]; }
        case 'e': { static const uint8_t g[8]={0,0,0x3c,0x66,0x7e,0x60,0x3c,0}; return g[row]; }
        case 'f': { static const uint8_t g[8]={0,0x1c,0x30,0x7c,0x30,0x30,0x30,0}; return g[row]; }
        case 'g': { static const uint8_t g[8]={0,0,0x3e,0x66,0x66,0x3e,0x06,0x7c}; return g[row]; }
        case 'h': { static const uint8_t g[8]={0,0x60,0x60,0x7c,0x66,0x66,0x66,0}; return g[row]; }
        case 'i': { static const uint8_t g[8]={0,0x18,0,0x38,0x18,0x18,0x3c,0}; return g[row]; }
        case 'j': { static const uint8_t g[8]={0,0x0c,0,0x0c,0x0c,0x0c,0x4c,0x38}; return g[row]; }
        case 'k': { static const uint8_t g[8]={0,0x60,0x60,0x66,0x6c,0x78,0x66,0}; return g[row]; }
        case 'l': { static const uint8_t g[8]={0,0x38,0x18,0x18,0x18,0x18,0x3c,0}; return g[row]; }
        case 'm': { static const uint8_t g[8]={0,0,0x66,0x7f,0x7f,0x6b,0x63,0}; return g[row]; }
        case 'n': { static const uint8_t g[8]={0,0,0x7c,0x66,0x66,0x66,0x66,0}; return g[row]; }
        case 'o': { static const uint8_t g[8]={0,0,0x3c,0x66,0x66,0x66,0x3c,0}; return g[row]; }
        case 'p': { static const uint8_t g[8]={0,0,0x7c,0x66,0x66,0x7c,0x60,0x60}; return g[row]; }
        case 'q': { static const uint8_t g[8]={0,0,0x3e,0x66,0x66,0x3e,0x06,0x06}; return g[row]; }
        case 'r': { static const uint8_t g[8]={0,0,0x3c,0x66,0x60,0x60,0x60,0}; return g[row]; }
        case 's': { static const uint8_t g[8]={0,0,0x3e,0x60,0x3c,0x06,0x7c,0}; return g[row]; }
        case 't': { static const uint8_t g[8]={0,0x18,0x7c,0x18,0x18,0x18,0x0c,0}; return g[row]; }
        case 'u': { static const uint8_t g[8]={0,0,0x66,0x66,0x66,0x66,0x3e,0}; return g[row]; }
        case 'v': { static const uint8_t g[8]={0,0,0x66,0x66,0x66,0x3c,0x18,0}; return g[row]; }
        case 'w': { static const uint8_t g[8]={0,0,0x63,0x6b,0x7f,0x3e,0x1c,0}; return g[row]; }
        case 'x': { static const uint8_t g[8]={0,0,0x66,0x3c,0x18,0x3c,0x66,0}; return g[row]; }
        case 'y': { static const uint8_t g[8]={0,0,0x66,0x66,0x66,0x3e,0x06,0x7c}; return g[row]; }
        case 'z': { static const uint8_t g[8]={0,0,0x7e,0x0c,0x18,0x30,0x7e,0}; return g[row]; }
        case '0': { static const uint8_t g[8]={0,0x3c,0x66,0x6e,0x76,0x66,0x3c,0}; return g[row]; }
        case '1': { static const uint8_t g[8]={0,0x18,0x38,0x18,0x18,0x18,0x7e,0}; return g[row]; }
        case '2': { static const uint8_t g[8]={0,0x3c,0x66,0x0c,0x18,0x30,0x7e,0}; return g[row]; }
        case '3': { static const uint8_t g[8]={0,0x7e,0x0c,0x18,0x0c,0x66,0x3c,0}; return g[row]; }
        case '4': { static const uint8_t g[8]={0,0x0c,0x1c,0x3c,0x6c,0x7e,0x0c,0}; return g[row]; }
        case '5': { static const uint8_t g[8]={0,0x7e,0x60,0x7c,0x06,0x66,0x3c,0}; return g[row]; }
        case '6': { static const uint8_t g[8]={0,0x3c,0x60,0x7c,0x66,0x66,0x3c,0}; return g[row]; }
        case '7': { static const uint8_t g[8]={0,0x7e,0x06,0x0c,0x18,0x30,0x30,0}; return g[row]; }
        case '8': { static const uint8_t g[8]={0,0x3c,0x66,0x3c,0x66,0x66,0x3c,0}; return g[row]; }
        case '9': { static const uint8_t g[8]={0,0x3c,0x66,0x3e,0x06,0x0c,0x38,0}; return g[row]; }
        case '*': { static const uint8_t g[8]={0,0,0x28,0x10,0x28,0,0,0}; return g[row]; }
        case '.': { static const uint8_t g[8]={0,0,0,0,0,0,0x18,0}; return g[row]; }
        case ':': { static const uint8_t g[8]={0,0,0x18,0,0x18,0,0,0}; return g[row]; }
        case '\'':{ static const uint8_t g[8]={0x0c,0x0c,0x18,0,0,0,0,0}; return g[row]; }
        case '[': { static const uint8_t g[8]={0,0x1c,0x10,0x10,0x10,0x10,0x1c,0}; return g[row]; }
        case ']': { static const uint8_t g[8]={0,0x38,0x08,0x08,0x08,0x08,0x38,0}; return g[row]; }
        case '-': { static const uint8_t g[8]={0,0,0,0x7e,0,0,0,0}; return g[row]; }
        case '>': { static const uint8_t g[8]={0,0x60,0x30,0x18,0x30,0x60,0,0}; return g[row]; }
        case '<': { static const uint8_t g[8]={0,0x06,0x0c,0x18,0x0c,0x06,0,0}; return g[row]; }
        case '/': { static const uint8_t g[8]={0,0x06,0x0c,0x18,0x30,0x60,0,0}; return g[row]; }
        case '(': { static const uint8_t g[8]={0,0x0c,0x18,0x18,0x18,0x0c,0,0}; return g[row]; }
        case ')': { static const uint8_t g[8]={0,0x30,0x18,0x18,0x18,0x30,0,0}; return g[row]; }
        case ',': { static const uint8_t g[8]={0,0,0,0,0,0x18,0x18,0x30}; return g[row]; }
        case '!': { static const uint8_t g[8]={0,0x18,0x18,0x18,0x18,0,0x18,0}; return g[row]; }
        case '=': { static const uint8_t g[8]={0,0,0x7e,0,0x7e,0,0,0}; return g[row]; }
        case '_': { static const uint8_t g[8]={0,0,0,0,0,0,0x7e,0}; return g[row]; }
        case '&': { static const uint8_t g[8]={0,0x38,0x6c,0x38,0x76,0xcc,0x7b,0}; return g[row]; }
        case '+': { static const uint8_t g[8]={0,0x18,0x18,0x7e,0x18,0x18,0,0}; return g[row]; }
        case '?': { static const uint8_t g[8]={0,0x3c,0x66,0x0c,0x18,0,0x18,0}; return g[row]; }
        case '%': { static const uint8_t g[8]={0,0x62,0x64,0x08,0x10,0x26,0x46,0}; return g[row]; }
        case '@': { static const uint8_t g[8]={0,0x3c,0x42,0x99,0xa5,0x9e,0x40,0x3c}; return g[row]; }
        case '#': { static const uint8_t g[8]={0,0x24,0x7e,0x24,0x7e,0x24,0,0}; return g[row]; }
        case '$': { static const uint8_t g[8]={0,0x18,0x3e,0x60,0x3c,0x06,0x7c,0x18}; return g[row]; }
        case '"': { static const uint8_t g[8]={0,0x66,0x66,0x44,0,0,0,0}; return g[row]; }
        default:  return 0U;
    }
}

// =============================================================================
// Tech 2 16550 UART (0x400800) <-> CANdi SCI (0xFFFC08)
// =============================================================================
static constexpr uint16_t BREAK_MARKER = 0x100U;

template <size_t CAP>
struct RingU16 {
    uint16_t buf[CAP]{};
    size_t   head  = 0U;
    size_t   tail  = 0U;
    size_t   count = 0U;

    void clear() { head = tail = count = 0U; }
    bool empty() const { return count == 0U; }
    bool full() const { return count >= CAP; }
    bool push(uint16_t v) {
        if (count >= CAP) return false;
        buf[tail] = v;
        tail = (tail + 1U) % CAP;
        count++;
        return true;
    }
    bool pop(uint16_t& out) {
        if (count == 0U) return false;
        out = buf[head];
        head = (head + 1U) % CAP;
        count--;
        return true;
    }
    uint16_t front() const { return (count > 0U) ? buf[head] : 0U; }
};

struct Uart16550 {
    uint8_t       regs[8]{};
    uint8_t       divisor[2]{};
    uint8_t       tx[1024]{};
    size_t        txLen     = 0U;
    RingU16<1024> rx{};
    bool          txIrq     = false;
    bool          lineAck   = false;
    bool          activity  = false;
    bool          stopped   = false;

    bool receiveIdle() const {
        return (txLen == 0U) && (rx.empty() || (activity && rx.front() == BREAK_MARKER));
    }

    bool isThrWrite(uint32_t address) const {
        return (((address >> 1) & 7U) == 0U) && ((regs[3] & 0x80U) == 0U);
    }

    bool needsProcessor(uint32_t address, uint8_t value) const {
        const size_t idx = static_cast<size_t>((address >> 1) & 7U);
        if ((regs[3] & 0x80U) != 0U && idx < 2U) return false;
        return (idx == 0U && ((regs[4] & 0x10U) == 0U || ((regs[3] & 0x3FU) == 0x3FU && value == 0U))) ||
               (idx == 3U && (value & 0x40U) != 0U && (regs[3] & 0x40U) == 0U);
    }

    uint8_t interruptId() const {
        const uint8_t ier = regs[1];
        if ((ier & 4U) != 0U && !rx.empty() && rx.front() == BREAK_MARKER && !lineAck) return 6U;
        if ((ier & 1U) != 0U && !rx.empty()) return 4U;
        if ((ier & 2U) != 0U && txIrq) return 2U;
        return 1U;
    }

    bool irq() const { return (interruptId() & 1U) == 0U; }

    uint8_t read(uint32_t address) {
        const size_t idx = static_cast<size_t>((address >> 1) & 7U);
        if ((regs[3] & 0x80U) != 0U && idx < 2U) {
            return divisor[idx];
        }
        switch (idx) {
            case 0: {
                lineAck = false;
                uint16_t ev = 0U;
                const bool had = rx.pop(ev);
                if (had && ev != BREAK_MARKER && txLen == 0U && (rx.empty() || rx.front() == BREAK_MARKER)) {
                    activity = true;
                }
                return (had && ev != BREAK_MARKER) ? static_cast<uint8_t>(ev & 0xFFU) : 0U;
            }
            case 2: {
                const uint8_t id = interruptId();
                if (id == 2U) txIrq = false;
                return id;
            }
            case 5: {
                const uint8_t line = (!rx.empty() && rx.front() == BREAK_MARKER && !lineAck) ? 0x18U : 0U;
                lineAck = true;
                return static_cast<uint8_t>(0x60U | (rx.empty() ? 0U : 1U) | line);
            }
            default:
                return regs[idx];
        }
    }

    // Returns true if a complete Tech 2 -> CANdi frame is ready in outFrame[outLen]
    bool write(uint32_t address, uint8_t value, uint8_t* outFrame, size_t maxOut, size_t& outLen) {
        outLen = 0U;
        const size_t idx = static_cast<size_t>((address >> 1) & 7U);
        if ((regs[3] & 0x80U) != 0U && idx < 2U) {
            divisor[idx] = value;
            return false;
        }
        bool hasFrame = false;
        switch (idx) {
            case 0:
                if ((regs[3] & 0x3FU) == 0x3FU && value == 0U) {
                    activity = true;
                    outLen   = (txLen <= maxOut) ? txLen : maxOut;
                    if (outLen > 0U) memcpy(outFrame, tx, outLen);
                    txLen    = 0U;
                    hasFrame = true;
                } else if ((regs[4] & 0x10U) != 0U) {
                    rx.push(value);
                } else if (txLen < sizeof(tx)) {
                    if (txLen == 0U) activity = false;
                    tx[txLen++] = value;
                } else {
                    stopped = true;
                }
                txIrq = true;
                break;

            case 1:
                if ((value & 2U) != 0U && (regs[1] & 2U) == 0U) {
                    txIrq = true;
                }
                regs[1] = value;
                break;

            case 2:
                rx.clear();
                txLen    = 0U;
                lineAck  = false;
                activity = true;
                break;

            case 3:
                if ((value & 0x40U) != 0U && (regs[3] & 0x40U) == 0U) {
                    activity = true;
                    outLen   = (txLen <= maxOut) ? txLen : maxOut;
                    if (outLen > 0U) memcpy(outFrame, tx, outLen);
                    txLen    = 0U;
                    hasFrame = true;
                }
                regs[3] = value;
                break;

            default:
                regs[idx] = value;
                break;
        }
        return hasFrame;
    }
};

// =============================================================================
// Tech 2 Crosspoint Switch, QSPI Cable ADC & TPU Countdown (tpu.rs)
// =============================================================================
uint8_t  g_switchRows[16]{};
uint16_t g_switchCols[8]{};
bool     g_switchConfigured = false;
uint8_t  g_adcChannel       = 0U;
bool     g_presenceAnnounced= false;

static void t2_write_switch(uint32_t address, uint8_t value) {
    g_switchConfigured = true;
    const size_t row = (address >> 1) & 15U;
    const size_t col = (address >> 5) & 7U;
    if ((value & 3U) == 3U) {
        memset(g_switchRows, 0, sizeof(g_switchRows));
        memset(g_switchCols, 0, sizeof(g_switchCols));
    } else if ((value & 1U) != 0U) {
        g_switchRows[row] |= static_cast<uint8_t>(1U << col);
        g_switchCols[col] |= static_cast<uint16_t>(1U << row);
    } else {
        g_switchRows[row] &= static_cast<uint8_t>(~(1U << col));
        g_switchCols[col] &= static_cast<uint16_t>(~(1U << row));
    }
}

static inline bool t2_uartb_connected() {
    return !g_switchConfigured || g_switchCols[6] != 0U || g_switchCols[7] != 0U;
}

static inline uint16_t cable_adc_transfer(uint8_t& ch, uint8_t mux, uint16_t cmd) {
    if (cmd == 0x0180U)      ch = mux & 15U;
    else if (cmd == 0x01C0U) ch = mux >> 4;
    if (ch == 15U) return 0x0225U;
    if (ch == 13U) return 0x07FEU;
    return 0xFFFFU;
}

static inline uint16_t sim_word(uint16_t off) {
    return static_cast<uint16_t>((static_cast<uint16_t>(t2_sim[off]) << 8) | t2_sim[off + 1U]);
}

static inline void sim_put(uint16_t off, uint16_t v) {
    t2_sim[off]      = static_cast<uint8_t>((v >> 8) & 0xFFU);
    t2_sim[off + 1U] = static_cast<uint8_t>(v & 0xFFU);
}

struct TpuCountdown {
    uint64_t wallLastUs     = 0ULL;
    bool     hasWall        = false;
    uint64_t wallRemainder  = 0ULL;
    uint16_t wallDivider    = 0U;
    uint64_t lastSdStallUs  = 0ULL;

    bool     uartService    = false;
    bool     uartHasRem     = false;
    uint64_t uartRemaining  = 0ULL;
    uint64_t uartHalfPeriod = 0ULL;
    uint64_t uartLastClock  = 0ULL;
    bool     uartIdlePrev   = false;

    void uartHostService(uint8_t value) {
        if (((value >> 2) & 3U) == 1U) {
            uartService = true;
        }
    }

    void advanceUart(uint64_t nowClock, bool idle) {
        const uint64_t elapsed = (nowClock >= uartLastClock) ? (nowClock - uartLastClock) : 0ULL;
        uartLastClock = nowClock;
        if ((sim_word(0xE00U) & 0x8000U) != 0U) return;
        if (((sim_word(0xE10U) >> 4) & 15U) != 13U || ((sim_word(0xE1EU) >> 10) & 3U) == 0U) {
            uartHasRem = false;
            return;
        }
        if (uartService || (idle && !uartIdlePrev)) {
            const uint16_t p0 = sim_word(0xF50U);
            const uint16_t p1 = sim_word(0xF52U);
            if ((p1 & 0x8000U) != 0U) {
                const uint64_t half  = max<uint64_t>(1ULL, p1 & 0x7FFFU);
                const uint64_t count = max<uint64_t>(1ULL, p0);
                uartHalfPeriod = half;
                uartRemaining  = count * 2ULL * half;
            } else {
                uartHalfPeriod = 0ULL;
                const uint64_t interval = (static_cast<uint64_t>(p0) << 16) | p1;
                uartRemaining  = max<uint64_t>(1ULL, interval);
            }
            uartHasRem  = true;
            uartService = false;
            sim_put(0xF54U, idle ? 1U : 0U);
            sim_put(0xF56U, p0);
            sim_put(0xF58U, p1 & 0x8000U);
        } else if (idle && uartHasRem) {
            uartRemaining = (uartRemaining > elapsed) ? (uartRemaining - elapsed) : 0ULL;
            if (uartHalfPeriod != 0ULL) {
                const uint64_t halves = (uartRemaining + uartHalfPeriod - 1ULL) / uartHalfPeriod;
                sim_put(0xF58U, ((halves & 1ULL) == 0ULL) ? 0x8000U : 0U);
                sim_put(0xF56U, static_cast<uint16_t>((halves + 1ULL) / 2ULL));
            } else {
                sim_put(0xF56U, static_cast<uint16_t>(uartRemaining >> 16));
            }
            if (uartRemaining == 0ULL) {
                uartHasRem = false;
                sim_put(0xF54U, 1U);
                sim_put(0xF56U, 0U);
                sim_put(0xF58U, 0x8000U);
                sim_put(OFF_CISR, sim_word(OFF_CISR) | 0x20U);
            }
        }
        uartIdlePrev = idle;
    }

    void advanceWall(uint64_t nowUs, uint64_t sdStallTotalUs, bool serialInFlight, uint32_t virtualCyclesExecuted) {
        const uint16_t mcr     = sim_word(0xE00U);
        const uint16_t divider = static_cast<uint16_t>(((mcr & 0x40U) ? 4U : 32U) << ((mcr >> 13) & 3U));
        if (!hasWall || nowUs < wallLastUs || wallDivider != divider) {
            wallLastUs    = nowUs;
            lastSdStallUs = sdStallTotalUs;
            hasWall       = true;
            wallDivider   = divider;
            wallRemainder = 0ULL;
            return;
        }
        uint64_t dtUs = nowUs - wallLastUs;
        wallLastUs = nowUs;

        const uint64_t sdDelta = (sdStallTotalUs >= lastSdStallUs) ? (sdStallTotalUs - lastSdStallUs) : 0ULL;
        lastSdStallUs = sdStallTotalUs;
        dtUs = (dtUs > sdDelta) ? (dtUs - sdDelta) : 0ULL;

        if (serialInFlight) {
            const uint64_t virtUs = max<uint64_t>(50ULL, (static_cast<uint64_t>(virtualCyclesExecuted) * 1000000ULL) / 16777216ULL);
            if (dtUs > virtUs) dtUs = virtUs;
        } else if (dtUs > 25000ULL) {
            dtUs = 25000ULL;
        }

        if ((mcr & 0x8000U) != 0U || dtUs == 0ULL) return;

        // 16.777216 MHz * dtUs / (1e6 * divider * 0x1062)
        static constexpr uint64_t kSysHz = 16777216ULL;
        static constexpr uint64_t kTcr1  = 0x1062ULL;
        const uint64_t denom     = 1000000ULL * static_cast<uint64_t>(divider) * kTcr1;
        const uint64_t num       = dtUs * kSysHz + wallRemainder;
        const uint64_t elapsed   = num / denom;
        wallRemainder            = num % denom;
        if (elapsed == 0ULL) return;

        uint16_t cisrMask = 0U;
        for (uint8_t ch = 0U; ch < 16U; ch++) {
            const uint16_t cfsr = static_cast<uint16_t>(0xE12U - (ch / 4U) * 2U);
            const uint8_t fn    = (sim_word(cfsr) >> ((ch % 4U) * 4U)) & 15U;
            const uint16_t cpr  = (ch < 8U) ? 0xE1EU : 0xE1CU;
            const uint16_t hsq  = (ch < 8U) ? 0xE16U : 0xE14U;
            const uint8_t shift = static_cast<uint8_t>((ch % 8U) * 2U);
            const uint8_t prio  = (sim_word(cpr) >> shift) & 3U;
            const uint8_t seq   = (sim_word(hsq) >> shift) & 3U;
            if (fn != 15U || prio == 0U || (seq & 2U) == 0U) continue;

            const uint16_t base = static_cast<uint16_t>(0xF00U + ch * 16U);
            sim_put(base, static_cast<uint16_t>(sim_word(base) + elapsed));
            for (uint8_t idx = 1U; idx <= 5U; idx++) {
                const uint16_t off    = static_cast<uint16_t>(base + idx * 2U);
                const uint16_t before = sim_word(off);
                if (before != 0U) {
                    const uint16_t after = (elapsed >= before) ? 0U : static_cast<uint16_t>(before - elapsed);
                    sim_put(off, after);
                    if (after == 0U && (seq & 1U) == 0U) {
                        cisrMask |= static_cast<uint16_t>(1U << ch);
                    }
                }
            }
        }
        if (cisrMask != 0U) {
            sim_put(OFF_CISR, sim_word(OFF_CISR) | cisrMask);
        }
    }
};

static bool tpu_interrupt(uint8_t& outLevel, uint32_t& outVec) {
    const uint16_t pending = sim_word(OFF_CIER) & sim_word(OFF_CISR);
    const uint8_t  level   = static_cast<uint8_t>((sim_word(OFF_TICR) >> 8) & 7U);
    if (pending == 0U || level == 0U) return false;
    for (uint8_t ch = 0U; ch < 16U; ch++) {
        const uint16_t cpr = (ch < 8U) ? 0xE1EU : 0xE1CU;
        const uint8_t prio = (sim_word(cpr) >> ((ch % 8U) * 2U)) & 3U;
        if ((pending & (1U << ch)) != 0U && prio != 0U) {
            outLevel = level;
            outVec   = static_cast<uint32_t>((sim_word(OFF_TICR) & 0xF0U) | ch);
            return true;
        }
    }
    return false;
}

// =============================================================================
// CANdi MC68331 Peripherals, SCI Serial Link & 3x SJA1000
// =============================================================================
struct CandiSerial {
    RingU16<2048> input{};
    uint8_t       rxReg      = 0U;
    uint16_t      flags      = 0U;
    uint16_t      readFlags  = 0U;
    uint64_t      nextRxCyc  = 0ULL;
    bool          txBusy     = false;
    uint8_t       txByte     = 0U;
    uint64_t      txDeadline = 0ULL;
    RingU16<2048> events{};
    bool          pendingBrk = false;

    bool queueFrame(const uint8_t* bytes, size_t len) {
        if (input.count + len + 1U > 2048U) return false;
        for (size_t i = 0; i < len; i++) input.push(bytes[i]);
        input.push(BREAK_MARKER);
        return true;
    }

    uint16_t status() const {
        return static_cast<uint16_t>(flags | (txBusy ? 0U : 0x180U));
    }

    uint16_t readStatus() {
        readFlags = flags;
        return status();
    }

    uint8_t readData() {
        flags &= static_cast<uint16_t>(~readFlags);
        readFlags = 0U;
        return rxReg;
    }

    bool writeData(uint8_t val, uint64_t nowCyc, uint64_t charCyc) {
        if (txBusy || events.count >= 2047U) return false;
        txBusy     = true;
        txByte     = val;
        txDeadline = nowCyc + charCyc;
        return true;
    }

    void sendBreak() { pendingBrk = true; }

    void advance(uint64_t nowCyc, uint16_t control, uint64_t charCyc) {
        if (txBusy && nowCyc >= txDeadline) {
            txBusy = false;
            events.push(txByte);
        }
        if (pendingBrk && !txBusy && !events.full()) {
            events.push(BREAK_MARKER);
            pendingBrk = false;
        }
        if ((control & 4U) == 0U || nowCyc < nextRxCyc || (flags & 0x40U) != 0U) {
            return;
        }
        uint16_t ev = 0U;
        if (input.pop(ev)) {
            const bool isBrk = (ev == BREAK_MARKER);
            rxReg = isBrk ? 0U : static_cast<uint8_t>(ev & 0xFFU);
            flags |= static_cast<uint16_t>(0x40U | (isBrk ? 2U : 0U));
            nextRxCyc = nowCyc + charCyc;
        }
    }

    bool interrupt(uint16_t control) const {
        const uint16_t st = status();
        return (((control & 0x20U) != 0U) && ((st & 0x48U) != 0U)) ||
               (((control & 0x80U) != 0U) && ((st & 0x100U) != 0U)) ||
               (((control & 0x40U) != 0U) && ((st & 0x80U) != 0U));
    }
};

struct CandiPeripherals {
    uint8_t     regs[0x700]{};
    CandiSerial serial{};
    uint64_t    nowCyc           = 0ULL;
    bool        pitHasDeadline   = false;
    uint64_t    pitDeadline      = 0ULL;
    bool        pitPending       = false;
    uint16_t    gptCounter       = 0U;
    uint16_t    gptPrescaler     = 0U;
    bool        gptCprWritten    = false;
    uint64_t    gptOverflowEpoch = 0ULL;
    bool        gptOverflowReadValid = false;
    uint64_t    gptOverflowReadEpoch = 0ULL;

    void reset() {
        memset(regs, 0, sizeof(regs));
        regs[0x305] = 0x0FU;
        regs[0x309] = 4U;
        serial = CandiSerial{};
        nowCyc = 0ULL;
        pitHasDeadline = pitPending = false;
        pitDeadline = 0ULL;
        gptCounter = gptPrescaler = 0U;
        gptCprWritten = false;
        gptOverflowEpoch = 0ULL;
        gptOverflowReadValid = false;
    }

    inline uint16_t word(size_t off) const {
        return static_cast<uint16_t>((static_cast<uint16_t>(regs[off]) << 8) | regs[off + 1U]);
    }

    inline uint64_t charCycles() const {
        const uint16_t br = max<uint16_t>(1U, word(0x308U) & 0x1FFFU);
        return 320ULL * br;
    }

    bool externalIrqEnabled(uint8_t level) const {
        return (level >= 2U && level <= 4U) && ((regs[0x11FU] & (1U << level)) != 0U);
    }

    bool wakeControlSelected() const {
        return (regs[0x316U] == 0U) && ((regs[0x315U] & 3U) == 2U) && ((regs[0x317U] & 3U) == 3U);
    }

    void advance(uint64_t now) {
        const uint64_t elapsed = (now >= nowCyc) ? (now - nowCyc) : 0ULL;
        if ((word(0U) & 0x9000U) == 0U) {
            const uint8_t cpr = regs[0x21U] & 7U;
            if (cpr < 7U) {
                const uint64_t divisor = 4ULL << cpr;
                const uint64_t ticks   = ((gptPrescaler % divisor) + elapsed) / divisor;
                const uint64_t total   = gptCounter + ticks;
                if ((total >> 16) != 0ULL) {
                    regs[0x23U] |= 0x80U;
                    gptOverflowEpoch += (total >> 16);
                }
                gptCounter = static_cast<uint16_t>(total);
            }
            gptPrescaler = static_cast<uint16_t>((gptPrescaler + elapsed) & 511U);
        }
        nowCyc = now;
        if ((word(0x300U) & 0x8000U) == 0U && (word(0x308U) & 0x1FFFU) != 0U) {
            serial.advance(now, word(0x30AU), charCycles());
        }
        const uint16_t pitr = word(0x124U);
        if ((pitr & 255U) == 0U) {
            pitHasDeadline = false;
            pitPending     = false;
        } else {
            const uint64_t period = static_cast<uint64_t>(pitr & 255U) * 2048ULL * ((pitr & 0x100U) ? 512ULL : 1ULL);
            if (!pitHasDeadline) {
                pitHasDeadline = true;
                pitDeadline    = now + period;
            } else if (now >= pitDeadline) {
                pitPending  = true;
                pitDeadline = now + period;
            }
        }
    }

    bool interrupt(uint8_t& outLevel, uint32_t& outVec) const {
        outLevel = 0U;
        outVec   = 0xFFFFFFFFUL;
        const uint8_t sciLvl = regs[0x304U] & 7U;
        if (sciLvl != 0U && (word(0x300U) & 0x8000U) == 0U && serial.interrupt(word(0x30AU))) {
            outLevel = sciLvl;
            outVec   = static_cast<uint32_t>(regs[0x305U] & 0xFEU);
        }
        const uint16_t picr = word(0x122U);
        const uint8_t pitLvl = static_cast<uint8_t>((picr >> 8) & 7U);
        if (pitPending && pitLvl > outLevel) {
            outLevel = pitLvl;
            outVec   = static_cast<uint32_t>(picr & 255U);
        }
        const uint16_t icr = word(4U);
        const uint8_t gptLvl = static_cast<uint8_t>((icr >> 8) & 7U);
        if ((regs[0x23U] & regs[0x21U] & 0x80U) != 0U &&
            (word(0U) & 0x8000U) == 0U && (word(0U) & 15U) != 0U && gptLvl > outLevel) {
            outLevel = gptLvl;
            outVec   = static_cast<uint32_t>((icr & 0xF0U) | (((icr >> 12) == 9U) ? 0U : 9U));
        }
        return (outLevel != 0U);
    }

    uint32_t acknowledge(uint8_t level) {
        uint8_t prio = 0U;
        uint32_t vec = 0xFFFFFFFFUL;
        if (interrupt(prio, vec) && prio == level) {
            if (pitPending && (word(0x122U) & 0x7FFU) == ((static_cast<uint16_t>(level) << 8) | static_cast<uint16_t>(vec))) {
                pitPending = false;
            }
            return vec;
        }
        return 0xFFFFFFFFUL;
    }

    bool transmit(uint8_t val) {
        return ((word(0x30AU) & 8U) != 0U) &&
               ((word(0x308U) & 0x1FFFU) != 0U) &&
               serial.writeData(val, nowCyc, charCycles());
    }

    bool bootRomSelected(uint32_t addr, uint8_t width) const {
        return (regs[0x148U] == 0U && regs[0x149U] == 5U && regs[0x14AU] == 0x78U && regs[0x14BU] == 0x70U) &&
               (addr + width <= 0x40000UL);
    }

    static bool isCfgReg(uint32_t a) {
        return (a >= 0xFFF900UL && a <= 0xFFF901UL) || (a >= 0xFFF904UL && a <= 0xFFF906UL) ||
               (a >= 0xFFF91EUL && a <= 0xFFF921UL) || (a >= 0xFFFA00UL && a <= 0xFFFA01UL) ||
               (a >= 0xFFFA14UL && a <= 0xFFFA17UL) || (a >= 0xFFFA1CUL && a <= 0xFFFA1FUL) ||
               (a >= 0xFFFA22UL && a <= 0xFFFA25UL) || (a >= 0xFFFA44UL && a <= 0xFFFA73UL) ||
               (a >= 0xFFFC00UL && a <= 0xFFFC01UL) || (a >= 0xFFFC04UL && a <= 0xFFFC05UL) ||
               (a >= 0xFFFC08UL && a <= 0xFFFC0BUL) || (a >= 0xFFFC16UL && a <= 0xFFFC17UL);
    }

    uint8_t read8(uint32_t addr) {
        if (isCfgReg(addr)) return regs[addr - 0xFFF900UL];
        switch (addr) {
            case 0xFFF90AUL: return static_cast<uint8_t>(gptCounter >> 8);
            case 0xFFF90BUL: return static_cast<uint8_t>(gptCounter);
            case 0xFFF92CUL: return static_cast<uint8_t>(gptPrescaler >> 8);
            case 0xFFF92DUL: return static_cast<uint8_t>(gptPrescaler);
            case 0xFFFC0CUL: return static_cast<uint8_t>(serial.readStatus() >> 8);
            case 0xFFFC0DUL: return static_cast<uint8_t>(serial.readStatus());
            case 0xFFFC0EUL: return 0U;
            case 0xFFFC0FUL: return serial.readData();
            case 0xFFFC15UL: return (regs[0x316U] == 0U) ? (regs[0x315U] & regs[0x317U]) : 0U;
            case 0xFFF907UL: return (regs[0x1EU] == 0U)  ? (regs[7U] & regs[6U]) : 0U;
            case 0xFFFA19UL:
            case 0xFFFA1BUL: return (regs[0x11FU] == 0U) ? (regs[0x119U] & regs[0x11DU]) : 0U;
            case 0xFFF90EUL: case 0xFFF90FUL: case 0xFFF910UL:
            case 0xFFF911UL: case 0xFFF912UL: case 0xFFF913UL: return 0U;
            case 0xFFF922UL: return regs[0x22U];
            case 0xFFF923UL:
                gptOverflowReadValid = (regs[0x23U] & 0x80U) != 0U;
                gptOverflowReadEpoch = gptOverflowEpoch;
                return regs[0x23U];
            default: return 0U;
        }
    }

    void write8(uint32_t addr, uint8_t value) {
        if (addr == 0xFFFC0BUL && (value & 1U) != 0U && (regs[0x30BU] & 1U) == 0U) {
            serial.sendBreak();
        }
        if (addr == 0xFFFC05UL) {
            regs[0x305U] = value | 1U;
        } else if (addr == 0xFFF921UL) {
            const uint8_t cpr = gptCprWritten ? (regs[0x21U] & 7U) : (value & 7U);
            gptCprWritten = true;
            regs[0x21U] = (value & 0xF8U) | cpr;
        } else if (isCfgReg(addr) || addr == 0xFFF907UL || addr == 0xFFFC15UL) {
            regs[addr - 0xFFF900UL] = value;
        } else if (addr == 0xFFFA19UL || addr == 0xFFFA1BUL) {
            regs[0x119U] = value;
        } else if (addr == 0xFFF923UL) {
            if ((value & 0x80U) == 0U && gptOverflowReadValid && gptOverflowReadEpoch == gptOverflowEpoch) {
                regs[0x23U] &= static_cast<uint8_t>(~0x80U);
                gptOverflowReadValid = false;
            }
            regs[0x23U] &= static_cast<uint8_t>(value | 0x80U);
        } else if (addr == 0xFFF922UL) {
            regs[0x22U] &= value;
        }
    }
};

struct CandiCanTxReq {
    uint8_t  controller = 0U; // 0=PBUS, 1=Mid, 2=IBUS
    uint32_t ticket     = 0U;
    uint16_t canId      = 0U;
    uint8_t  dlc        = 0U;
    bool     hvWake     = false;
    uint8_t  data[8]{};
};

struct Sja1000 {
    uint8_t  regs[32]{};
    uint8_t  filter[8]{};
    uint8_t  ram[80]{};
    uint8_t  txBuf[13]{};
    uint8_t  rxLens[32]{};
    uint8_t  rxData[32][16]{};
    uint8_t  rxHead     = 0U;
    uint8_t  rxCount    = 0U;
    uint8_t  rxBytes    = 0U;
    uint32_t nextTicket = 1U;
    bool     hasPending = false;
    bool     dispatched = false;
    bool     hvWakeCap  = false;
    uint32_t pendTicket = 0U;
    uint32_t dispatchMs = 0U;
    uint16_t pendId     = 0U;
    uint8_t  pendDlc    = 0U;
    uint8_t  pendData[8]{};
    uint32_t cancel[16]{};
    uint8_t  cancelCnt  = 0U;

    void reset() {
        memset(this, 0, sizeof(*this));
        regs[0]  = 1U;
        regs[2]  = 0x3CU;
        regs[13] = 96U;
        regs[31] = 5U;
        nextTicket = 1U;
    }

    inline bool pelican() const { return (regs[31] & 0x80U) != 0U; }
    inline bool inReset() const { return (regs[0] & 1U) != 0U; }

    void cancelPending() {
        if (hasPending && dispatched) {
            if (cancelCnt < 16U) {
                cancel[cancelCnt++] = pendTicket;
            } else {
                memmove(&cancel[0], &cancel[1], 15U * sizeof(uint32_t));
                cancel[15] = pendTicket;
            }
        }
        hasPending = false;
        dispatched = false;
    }

    uint8_t read(uint8_t off) {
        if (off == 0U) return regs[0] | (pelican() ? 0U : 0xE0U);
        if (!pelican()) {
            if (off == 1U) return 0xFFU;
            if (off >= 6U && off <= 8U && !inReset()) return 0xFFU;
            if ((off >= 2U && off <= 8U) || off == 31U) return regs[off];
            return 0U;
        }
        if (off == 9U) return 0U;
        if (off == 3U) {
            const uint8_t flags = regs[3] | ((rxCount > 0U && (regs[4] & 1U) != 0U) ? 1U : 0U);
            regs[3] = 0U;
            return flags;
        }
        if (off == 29U) return rxCount;
        if (off == 1U || off == 5U || off == 10U || off == 11U || off == 12U || off >= 112U) return 0U;
        if (off == 2U || off == 4U || (off >= 6U && off <= 8U) || (off >= 13U && off <= 15U) || off == 30U || off == 31U) {
            return regs[off];
        }
        if (off >= 16U && off <= 23U && inReset()) return filter[off - 16U];
        if (off >= 24U && off <= 28U && inReset()) return 0U;
        if (off >= 16U && off <= 28U) {
            if (rxCount == 0U) return 0U;
            const uint8_t i = static_cast<uint8_t>(off - 16U);
            return (i < rxLens[rxHead]) ? rxData[rxHead][i] : 0U;
        }
        if (off >= 32U && off <= 111U) return ram[off - 32U];
        return 0U;
    }

    void write(uint8_t off, uint8_t val, bool wakeSelected) {
        switch (off) {
            case 0: {
                const bool wasReset = inReset();
                regs[0] = val & 0x1FU;
                if (inReset()) {
                    cancelPending();
                    rxHead = rxCount = rxBytes = 0U;
                    regs[3] = 0U;
                    regs[2] = 0x3CU;
                } else if (wasReset) {
                    regs[2] = 0x0CU;
                }
                break;
            }
            case 31:
                if (inReset()) regs[31] = val & static_cast<uint8_t>(~0x10U);
                break;
            case 1:
                if ((val & 1U) != 0U) {
                    if (pelican() && !inReset() && (regs[0] & 0x16U) == 0U && !hasPending) {
                        const bool ext = (txBuf[0] & 0x80U) != 0U;
                        const bool rtr = (txBuf[0] & 0x40U) != 0U;
                        const uint8_t dlc = min<uint8_t>(8U, txBuf[0] & 15U);
                        if (!ext && !rtr) {
                            pendId     = static_cast<uint16_t>((static_cast<uint16_t>(txBuf[1]) << 3) | (txBuf[2] >> 5));
                            pendDlc    = dlc;
                            memset(pendData, 0, sizeof(pendData));
                            if (dlc > 0U) memcpy(pendData, &txBuf[3], dlc);
                            pendTicket = nextTicket++;
                            hvWakeCap  = wakeSelected;
                            hasPending = true;
                            dispatched = false;
                            regs[2]    = static_cast<uint8_t>((regs[2] & ~0x0CU) | 0x20U);
                        }
                    }
                }
                if ((val & 2U) != 0U && hasPending) {
                    cancelPending();
                    regs[2] = static_cast<uint8_t>((regs[2] & ~0x28U) | 4U);
                    regs[3] |= regs[4] & 2U;
                }
                if ((val & 4U) != 0U && rxCount > 0U) {
                    const uint8_t fl = rxLens[rxHead];
                    rxHead  = static_cast<uint8_t>((rxHead + 1U) & 31U);
                    rxCount--;
                    rxBytes = (rxBytes >= fl) ? static_cast<uint8_t>(rxBytes - fl) : 0U;
                    regs[30] = (regs[30] + fl) & 63U;
                    if (rxCount == 0U) regs[2] &= static_cast<uint8_t>(~1U);
                }
                if ((val & 8U) != 0U) {
                    regs[2] &= static_cast<uint8_t>(~2U);
                }
                break;
            case 4:
                if (pelican() || inReset()) regs[4] = val;
                break;
            case 5: case 6: case 7: case 8:
                if (inReset()) regs[off] = val;
                break;
            case 13: case 14: case 15:
                if (pelican() && inReset()) regs[off] = val;
                break;
            case 30:
                if (pelican() && inReset()) regs[30] = val & 63U;
                break;
            default:
                if (off >= 16U && off <= 23U && pelican() && inReset()) {
                    filter[off - 16U] = val;
                } else if (off >= 16U && off <= 28U && pelican() && !inReset()) {
                    if (!hasPending) {
                        txBuf[off - 16U]    = val;
                        ram[64 + off - 16U] = val;
                    }
                } else if (off >= 32U && off <= 111U && pelican() && inReset()) {
                    ram[off - 32U] = val;
                }
                break;
        }
    }

    bool takeTransmission(uint8_t chip, CandiCanTxReq& out) {
        if (!hasPending || dispatched) return false;
        dispatched     = true;
        dispatchMs     = millis();
        out.controller = chip;
        out.ticket     = pendTicket;
        out.canId      = pendId;
        out.dlc        = pendDlc;
        out.hvWake     = hvWakeCap;
        memcpy(out.data, pendData, 8);
        return true;
    }

    // txOk=true  -> TX buffer released, transmission complete (SR: TBS=1 TCS=1 TS=0) + TI
    // txOk=false -> TX buffer released, transmission NOT completed (SR: TBS=1 TCS=0 TS=0) + TI
    //              (same SR pattern the emulator already uses for an aborted transmission)
    void complete(uint32_t ticket, bool txOk = true) {
        for (uint8_t i = 0U; i < cancelCnt; i++) {
            if (cancel[i] == ticket) {
                if (i + 1U < cancelCnt) memmove(&cancel[i], &cancel[i + 1U], (cancelCnt - 1U - i) * sizeof(uint32_t));
                cancelCnt--;
                return;
            }
        }
        if (!dispatched || !hasPending || pendTicket != ticket) return;
        hasPending = false;
        dispatched = false;
        regs[2]    = txOk ? static_cast<uint8_t>((regs[2] & ~0x20U) | 0x0CU)
                          : static_cast<uint8_t>((regs[2] & ~0x28U) | 0x04U);
        regs[3]   |= regs[4] & 2U;
    }

    bool accepts(uint16_t id, const uint8_t* data, uint8_t dlc, uint8_t btr0, uint8_t btr1) const {
        // Match prescaler + TSEG (ignore SJW bits 7..6 in BTR0); also permit 83.3k SW-CAN high-speed (0x07/0x36) on I-Bus chip
        const uint8_t presc = regs[6] & 0x3FU;
        const bool btrMatch = ((presc == (btr0 & 0x3FU)) && (regs[7] == btr1)) ||
                              ((btr0 == 0xDDU) && (presc == 0x07U) && (regs[7] == 0x36U));
        if (!btrMatch) return false;
        if (!pelican() || inReset() || (regs[0] & 0x14U) != 0U) return false;

        const uint8_t idHi = static_cast<uint8_t>(id >> 3);
        const uint8_t idLo = static_cast<uint8_t>(id << 5); // RTR=0 in bit 4 for standard data frames
        const uint8_t d0   = (dlc >= 1U && data) ? data[0] : 0U;
        const uint8_t d1   = (dlc >= 2U && data) ? data[1] : 0U;

        if ((regs[0] & 0x08U) != 0U) {
            // Single-Filter Mode (AFM = 1): 11-bit ID + data[0] + data[1]
            const uint8_t key[4]   = { idHi, idLo, d0, d1 };
            const uint8_t valid[4] = {
                0xFFU,
                0xF0U,
                static_cast<uint8_t>((dlc >= 1U) ? 0xFFU : 0x00U),
                static_cast<uint8_t>((dlc >= 2U) ? 0xFFU : 0x00U)
            };
            for (uint8_t i = 0U; i < 4U; i++) {
                if (((key[i] ^ filter[i]) & (~filter[i + 4U]) & valid[i]) != 0U) return false;
            }
            return true;
        }

        // Dual-Filter Mode (AFM = 0): used by candiapp.blk (0x1420C) to receive USDT resp_can_id
        // (CPID 0x900001BB, Filter 1) AND UUDT uudt_can_id (CPID 0x900001BA, e.g. 0x541/0x5E8, Filter 2)!
        const uint8_t d0HiMask = (dlc >= 1U) ? 0x0FU : 0x00U;
        const bool f1Match =
            (((idHi ^ filter[0]) & (~filter[4])) == 0U) &&
            (((idLo ^ filter[1]) & (~filter[5]) & 0xF0U) == 0U) &&
            ((((d0 >> 4) ^ filter[1]) & (~filter[5]) & d0HiMask) == 0U) &&
            ((((d0 & 0x0FU) ^ filter[3]) & (~filter[7]) & d0HiMask) == 0U);
        if (f1Match) return true;

        const bool f2Match =
            (((idHi ^ filter[2]) & (~filter[6])) == 0U) &&
            (((idLo ^ filter[3]) & (~filter[7]) & 0xF0U) == 0U);
        return f2Match;
    }

    // Frames arrive from the C6s in bursts (COBS batches of up to 12), not at real bus pace.
    // Whenever the 64-byte RX FIFO has no room, keep the frame waiting in candiRxQ instead of
    // forcing a data overrun - regardless of IRQ routing (the CANdi masks IRQ2/IRQ4 via PFPAR
    // while busy, which previously turned every burst into overruns: ~1000 lost I-Bus frames/run).
    bool shouldDefer(uint16_t id, const uint8_t* data, uint8_t dlc, uint8_t btr0, uint8_t btr1, bool irqRouted) const {
        (void)irqRouted;
        if (!accepts(id, data, dlc, btr0, btr1)) return false;
        const uint8_t encLen = static_cast<uint8_t>(3U + dlc);
        return rxCount >= 32U || (rxBytes + encLen) > 64U;
    }

    bool receive(uint16_t id, const uint8_t* data, uint8_t dlc, uint8_t btr0, uint8_t btr1) {
        const uint8_t n = (dlc > 8U) ? 8U : dlc;
        if (!accepts(id, data, n, btr0, btr1)) return false;
        const uint8_t encLen = static_cast<uint8_t>(3U + n);
        if (rxCount >= 32U || (rxBytes + encLen) > 64U) {
            if ((regs[2] & 2U) == 0U) regs[3] |= regs[4] & 8U;
            regs[2] |= 2U;
            return false;
        }
        const uint8_t slot = static_cast<uint8_t>((rxHead + rxCount) & 31U);
        rxLens[slot]    = encLen;
        rxData[slot][0] = n;
        rxData[slot][1] = static_cast<uint8_t>(id >> 3);
        rxData[slot][2] = static_cast<uint8_t>(id << 5);
        for (uint8_t i = 0U; i < n; i++) rxData[slot][3U + i] = data[i];
        for (uint8_t i = 0U; i < encLen; i++) {
            ram[(regs[30] + rxBytes + i) & 63U] = rxData[slot][i];
        }
        rxBytes = static_cast<uint8_t>(rxBytes + encLen);
        rxCount++;
        regs[2] |= 1U;
        return true;
    }

    bool interrupt() const {
        return (regs[3] != 0U) || (rxCount > 0U && (regs[4] & 1U) != 0U);
    }
};

// =============================================================================
// Cross-Core CANdi Bridges (Core 0 Emulation <-> Core 1 COBS UART Router)
// =============================================================================
struct CanTxAckEvt {
    uint8_t  controller = 0U;
    uint32_t ticket     = 0U;
    uint8_t  txOk       = 0U;
};

struct CanRxEvt {
    uint8_t  controller = 0U;
    uint16_t canId      = 0U;
    uint8_t  dlc        = 0U;
    uint8_t  data[8]{};
    uint32_t rxMs       = 0U; // S3 arrival time (stale deferred frames are dropped after 1 s)
};

template <typename T, size_t CAP>
struct SafeQueue {
    T      buf[CAP]{};
    size_t head  = 0U;
    size_t tail  = 0U;
    size_t count = 0U;

    bool push(const T& item) {
        if (count >= CAP) return false;
        buf[tail] = item;
        tail = (tail + 1U) % CAP;
        count++;
        return true;
    }
    bool pop(T& out) {
        if (count == 0U) return false;
        out = buf[head];
        head = (head + 1U) % CAP;
        count--;
        return true;
    }
    const T* frontPtr() const {
        return (count == 0U) ? nullptr : &buf[head];
    }
    void popHead() {
        if (count == 0U) return;
        head = (head + 1U) % CAP;
        count--;
    }
};

// =============================================================================
// SSA PCMCIA Security/SPS Flash Overlay (full 64 KB sector at UPPER_NVRAM)
// =============================================================================
struct SsaFlash {
    bool     hasPending = false;
    uint32_t pendOff    = 0U;
    uint8_t  pendHi     = 0U;
    bool     hasProg    = false;
    uint32_t progOff    = 0U;
    bool     eraseArmed = false;
    bool     statusValid= false;
    bool     idMode     = false;
    uint8_t  status     = 0x80U;
    volatile bool     dirty      = false;
    volatile uint32_t lastWriteMs= 0U;

    void writeWord(uint32_t off, uint16_t word) {
        if (hasProg) {
            hasProg = false;
            if (progOff != off || off < SSA_SECTOR_OFFSET || (off + 1U) >= (SSA_SECTOR_OFFSET + SSA_SECTOR_SIZE)) {
                status = 0x90U; statusValid = true;
                return;
            }
            const size_t rel = static_cast<size_t>(off - SSA_SECTOR_OFFSET);
            const uint8_t hi = static_cast<uint8_t>(word >> 8);
            const uint8_t lo = static_cast<uint8_t>(word & 0xFFU);
            if (((ssa_nvram[rel] & hi) != hi) || ((ssa_nvram[rel + 1U] & lo) != lo)) {
                status = 0x90U; statusValid = true;
                return;
            }
            ssa_nvram[rel]      &= hi;
            ssa_nvram[rel + 1U] &= lo;
            dirty       = true;
            lastWriteMs = millis();
            status      = 0x80U;
            statusValid = true;
            idMode      = false;
            return;
        }
        if ((word == 0x2020U || word == 0x0020U) && off >= SSA_SECTOR_OFFSET && off < (SSA_SECTOR_OFFSET + SSA_SECTOR_SIZE)) {
            eraseArmed = true;
            idMode     = false;
        } else if ((word == 0xD0D0U || word == 0x00D0U) && eraseArmed && off >= SSA_SECTOR_OFFSET && off < (SSA_SECTOR_OFFSET + SSA_SECTOR_SIZE)) {
            eraseArmed = false;
            idMode     = false;
            memset(ssa_nvram, 0xFF, SSA_SECTOR_SIZE);
            dirty       = true;
            lastWriteMs = millis();
            status      = 0x80U;
            statusValid = true;
        } else if ((word == 0x4040U || word == 0x1010U || word == 0x0040U || word == 0x0010U) &&
                   off >= SSA_SECTOR_OFFSET && off < (SSA_SECTOR_OFFSET + SSA_SECTOR_SIZE - 1U)) {
            hasProg = true;
            progOff = off;
            idMode  = false;
        } else if (word == 0x5050U || word == 0x0050U) {
            status = 0x80U; statusValid = true; idMode = false;
        } else if (word == 0x7070U || word == 0x0070U) {
            statusValid = true; idMode = false;
        } else if (word == 0x9090U || word == 0x9898U || word == 0x0090U || word == 0x0098U) {
            eraseArmed = false; statusValid = false; idMode = true;
        } else if (word == 0xFFFFU || word == 0x00FFU) {
            eraseArmed = false; statusValid = false; idMode = false;
        } else {
            eraseArmed = false; status = 0xB0U; statusValid = true; idMode = false;
        }
    }

    void writeByte(uint32_t off, uint8_t val) {
        if (hasPending) {
            hasPending = false;
            if ((pendOff & 1U) == 0U && off == (pendOff + 1U)) {
                writeWord(pendOff, static_cast<uint16_t>((static_cast<uint16_t>(pendHi) << 8) | val));
                return;
            }
            hasProg = false; eraseArmed = false; idMode = false; status = 0xB0U; statusValid = true;
        }
        if (!hasProg && (val == 0xFFU || val == 0x70U || val == 0x50U)) {
            writeWord(off & ~1UL, val);
            return;
        }
        if ((off & 1U) == 0U) {
            hasPending = true; pendOff = off; pendHi = val;
        } else {
            status = 0xB0U; statusValid = true; idMode = false;
        }
    }
};

struct Tech2IoState {
    Uart16550                    t2Uart{};
    TpuCountdown                 tpuCountdown{};
    CandiPeripherals             candiPeriph{};
    Sja1000                      candiCan[3]{};
    SafeQueue<CandiCanTxReq, 32> candiTxQ{};
    SafeQueue<CanTxAckEvt,   32> candiAckQ{};
    SafeQueue<CanRxEvt,     256> candiRxQ[3]{};
    SsaFlash                     ssa{};
};
Tech2IoState* g_io = nullptr;

static bool candi_can_irq(uint8_t& outLevel, uint32_t& outVec) {
    if (!g_io) return false;
    static constexpr uint8_t  kLevels[3] = { 4U, 3U, 2U };
    static constexpr uint32_t kVecs[3]   = { 28U, 27U, 26U };
    outLevel = 0U;
    outVec   = 0xFFFFFFFFUL;
    for (uint8_t c = 0U; c < 3U; c++) {
        if (g_io->candiCan[c].interrupt() && g_io->candiPeriph.externalIrqEnabled(kLevels[c])) {
            if (kLevels[c] > outLevel) {
                outLevel = kLevels[c];
                outVec   = kVecs[c];
            }
        }
    }
    return (outLevel != 0U);
}

// =============================================================================
// Tech 2 Hardware State & PCMCIA Cache
// =============================================================================
uint32_t pcmcia_bank           = 0U;
bool     cfi_status            = false;
bool     cfi_erase_armed       = false;
bool     eprom_cfi_status      = false;
bool     eprom_cfi_erase_armed = false;
bool     eprom_cfi_prog_armed  = false;
bool     eprom_pending_valid   = false;
uint32_t eprom_pending_addr    = 0U;
uint8_t  eprom_pending_val     = 0U;
bool     qspi_pending          = false;
volatile bool pit_pending      = false;

static constexpr int KQ_CAP = 32;
uint8_t  key_byte_queue[KQ_CAP]{};
int      kq_head         = 0;
int      kq_tail         = 0;
bool     key_active      = false;
uint8_t  key_reg_val     = 0x00U;
uint32_t key_latched_ms  = 0U;
uint8_t  key_hold_count  = 0U;
volatile bool     key_irq      = false;
volatile uint32_t key_reads    = 0U;
volatile uint32_t key_consumed = 0U;

static inline bool card_keymap_active() {
    // Wait until Saab 148.000 opsys installs its live RAM translation table ($100CD0 + $0E == $01 = ENTER)
    return t2_ram && (t2_ram[0x0CD0U + 0x0EU] == 0x01U);
}

static void latch_next_key_locked(uint32_t now_ms) {
    if (kq_head != kq_tail) {
        key_reg_val    = key_byte_queue[kq_head];
        kq_head        = (kq_head + 1) % KQ_CAP;
        key_active     = true;
        key_hold_count = 6U;
        key_latched_ms = now_ms;
        key_irq        = true;
    } else {
        key_active     = false;
        key_reg_val    = 0x00U;
        key_hold_count = 0U;
        key_irq        = false;
    }
}

static void push_tech2_key(uint8_t code5) {
    if (total_cycles < 2500000ULL) return; // Ignore keys during early EPROM POST
    code5 &= 0x1FU;
    const uint8_t  downByte = static_cast<uint8_t>((code5 << 3) | 0x04U);
    const uint8_t  upByte   = static_cast<uint8_t>(code5 << 3);
    const uint32_t now_ms   = millis();
    taskENTER_CRITICAL(&g_keyMux);
    const int n1 = (kq_tail + 1) % KQ_CAP;
    if (n1 != kq_head) {
        key_byte_queue[kq_tail] = downByte;
        kq_tail = n1;
        const int n2 = (kq_tail + 1) % KQ_CAP;
        if (n2 != kq_head) {
            key_byte_queue[kq_tail] = upByte;
            kq_tail = n2;
        }
    }
    if (!key_active) {
        latch_next_key_locked(now_ms);
    }
    taskEXIT_CRITICAL(&g_keyMux);
}

static inline void update_keypad_state() {
    if (!key_active && kq_head == kq_tail) return;
    const uint32_t now_ms = millis();
    taskENTER_CRITICAL(&g_keyMux);
    if (key_active) {
        if ((now_ms - key_latched_ms) >= 2500UL) {
            key_consumed = key_consumed + 1U;
            key_irq      = false;
            latch_next_key_locked(now_ms);
        }
    } else if (kq_head != kq_tail) {
        latch_next_key_locked(now_ms);
    }
    taskEXIT_CRITICAL(&g_keyMux);
}

static uint8_t IRAM_ATTR keypad_read() {
    uint8_t out = 0x00U;
    taskENTER_CRITICAL(&g_keyMux);
    key_reads = key_reads + 1U;
    out       = key_reg_val;
    if (key_active) {
        if (key_hold_count > 0U) {
            key_hold_count--;
        }
        if (key_hold_count == 0U) {
            key_consumed = key_consumed + 1U;
            key_irq      = false;
            latch_next_key_locked(millis());
        }
    }
    taskEXIT_CRITICAL(&g_keyMux);
    return out;
}

static void flushDirtyCardCache() {
    if (!g_io || !g_io->ssa.dirty || !ssa_nvram) return;
    Spi2Guard guard(false);
    if (!g_cardFile && g_cardPath[0] != '\0') {
        g_cardFile = SD.open(g_cardPath, "r+");
    }
    if (g_cardFile && g_cardLen >= (SSA_SECTOR_OFFSET + SSA_LEGACY_SIZE)) {
        const size_t writeLen = min<size_t>(SSA_SECTOR_SIZE, static_cast<size_t>(g_cardLen - SSA_SECTOR_OFFSET));
        g_cardFile.seek(SSA_SECTOR_OFFSET);
        const size_t wr = g_cardFile.write(ssa_nvram, writeLen);
        g_cardFile.flush();
        g_cardFilePos = 0xFFFFFFFFUL;
        const uint32_t pStart = SSA_SECTOR_OFFSET >> PAGE_SHIFT;
        const uint32_t pEnd   = (SSA_SECTOR_OFFSET + SSA_SECTOR_SIZE - 1UL) >> PAGE_SHIFT;
        if (g_mruCardPage >= pStart && g_mruCardPage <= pEnd) {
            g_mruCardPage = 0xFFFFFFFFUL;
            g_mruCardPtr  = nullptr;
        }
        if (page_tags) {
            for (uint32_t s = 0U; s < MAX_CACHE_SLOTS; s++) {
                if (page_tags[s] >= pStart && page_tags[s] <= pEnd) page_tags[s] = 0xFFFFU;
            }
        }
        if (wr == writeLen) {
            g_io->ssa.dirty = false;
            Serial.printf("[T2 SAS] Flushed %u B SSA flash sector -> %s @ 0x%06lX\n",
                          static_cast<unsigned>(wr), g_cardPath, static_cast<unsigned long>(SSA_SECTOR_OFFSET));
        }
    }
}

static void invalidateCardCache() {
    g_mruCardPage = 0xFFFFFFFFUL;
    g_mruCardPtr  = nullptr;
    g_cardFilePos = 0xFFFFFFFFUL;
    if (page_tags) {
        memset(page_tags, 0xFF, MAX_CACHE_SLOTS * sizeof(uint16_t));
    }
    if (g_io) {
        g_io->ssa.hasPending  = false;
        g_io->ssa.hasProg     = false;
        g_io->ssa.eraseArmed  = false;
        g_io->ssa.statusValid = false;
        g_io->ssa.idMode      = false;
        g_io->ssa.status      = 0x80U;
        g_io->ssa.dirty       = false;
    }
    if (ssa_nvram && g_cardFile && g_cardLen >= (SSA_SECTOR_OFFSET + SSA_LEGACY_SIZE)) {
        Spi2Guard guard(false);
        const size_t readLen = min<size_t>(SSA_SECTOR_SIZE, static_cast<size_t>(g_cardLen - SSA_SECTOR_OFFSET));
        g_cardFile.seek(SSA_SECTOR_OFFSET);
        g_cardFile.read(ssa_nvram, readLen);
        g_cardFilePos = 0xFFFFFFFFUL;
    }
}

static __attribute__((noinline)) void pcmcia_fill_slot(uint32_t page_num, uint32_t slot) {
    cache_misses = cache_misses + 1U;
    uint8_t* slot_ptr = pcmcia_cache + (slot << PAGE_SHIFT);
    const uint32_t byteOff = page_num << PAGE_SHIFT;
    const uint64_t t0 = static_cast<uint64_t>(esp_timer_get_time());
    {
        Spi2Guard guard(false);
        if (g_cardFile) {
            if (g_cardFilePos != byteOff) {
                g_cardFile.seek(byteOff);
            }
            const size_t got = g_cardFile.read(slot_ptr, PAGE_SIZE);
            g_cardFilePos = (got == PAGE_SIZE) ? (byteOff + PAGE_SIZE) : 0xFFFFFFFFUL;
        }
    }
    const uint64_t dt = static_cast<uint64_t>(esp_timer_get_time()) - t0;
    g_sdStallUs = g_sdStallUs + dt;
    page_tags[slot] = static_cast<uint16_t>(page_num);
}

static inline const uint8_t* pcmcia_get_ptr(uint32_t addr) {
    const uint32_t page_num = addr >> PAGE_SHIFT;
    if (__builtin_expect(page_num == g_mruCardPage, 1)) {
        return g_mruCardPtr + (addr & PAGE_MASK);
    }
    const uint32_t set   = (page_num ^ ((page_num >> 7) * 17U)) & pcmcia_set_mask;
    const uint32_t slot0 = set << 1;
    const uint32_t slot1 = slot0 | 1U;
    uint32_t hitSlot;
    if (__builtin_expect(page_tags[slot0] == page_num, 1)) {
        pcmcia_set_lru[set] = 1U;
        hitSlot = slot0;
    } else if (__builtin_expect(page_tags[slot1] == page_num, 1)) {
        pcmcia_set_lru[set] = 0U;
        hitSlot = slot1;
    } else {
        const uint8_t way = pcmcia_set_lru[set];
        hitSlot = slot0 | way;
        pcmcia_set_lru[set] = way ^ 1U;
        pcmcia_fill_slot(page_num, hitSlot);
    }
    const uint8_t* base = pcmcia_cache + (hitSlot << PAGE_SHIFT);
    g_mruCardPage = page_num;
    g_mruCardPtr  = base;
    return base + (addr & PAGE_MASK);
}

static inline uint8_t pcmcia_read_8(uint32_t addr) {
    if (__builtin_expect(addr >= g_cardLen, 0)) return 0xFFU;
    if (ssa_nvram && addr >= SSA_BANK_BASE && addr < SSA_BANK_END) {
        if (g_io->ssa.statusValid) return g_io->ssa.status;
        if (g_io->ssa.idMode) {
            static constexpr uint8_t kIdBytes[4] = { 0x00U, 0x89U, 0x66U, 0xA0U };
            return kIdBytes[addr & 3U];
        }
        if (addr >= SSA_SECTOR_OFFSET && addr < (SSA_SECTOR_OFFSET + SSA_SECTOR_SIZE)) {
            return ssa_nvram[addr - SSA_SECTOR_OFFSET];
        }
    }
    return *pcmcia_get_ptr(addr);
}

static void write_eprom_word(uint32_t addr, uint8_t hi, uint8_t lo) {
    const uint16_t word = static_cast<uint16_t>((static_cast<uint16_t>(hi) << 8) | lo);
    if (eprom_cfi_prog_armed) {
        eprom_cfi_prog_armed = false;
        eprom_cfi_status     = true;
        if (addr >= 0x8018UL && (addr + 1UL) < FLASH_SIZE) {
            t2_flash[addr]      = hi;
            t2_flash[addr + 1U] = lo;
        }
        return;
    }
    switch (word) {
        case 0x5050U: eprom_cfi_status = false; break;
        case 0x2020U: eprom_cfi_erase_armed = true; break;
        case 0xD0D0U:
            if (eprom_cfi_erase_armed) {
                eprom_cfi_erase_armed = false;
                eprom_cfi_status      = true;
                const uint32_t blk = addr & ~0xFFFFUL;
                const uint32_t st  = (blk > 0x8018UL) ? blk : 0x8018UL;
                uint32_t en        = blk + 0x10000UL;
                if (en > FLASH_SIZE) en = FLASH_SIZE;
                if (st < en) memset(t2_flash + st, 0xFF, en - st);
            }
            break;
        case 0x4040U:
        case 0x1010U: eprom_cfi_prog_armed = true; break;
        case 0x7070U: eprom_cfi_status     = true; break;
        case 0xFFFFU: eprom_cfi_status     = false; break;
        default: break;
    }
}

static void write_eprom_byte(uint32_t addr, uint8_t val) {
    if (eprom_pending_valid) {
        eprom_pending_valid = false;
        if ((eprom_pending_addr + 1U) == addr && (eprom_pending_addr & 1U) == 0U) {
            write_eprom_word(eprom_pending_addr, eprom_pending_val, val);
            return;
        }
        write_eprom_word(eprom_pending_addr & ~1UL, eprom_pending_val, eprom_pending_val);
    }
    if ((addr & 1U) == 0U) {
        eprom_pending_valid = true;
        eprom_pending_addr  = addr;
        eprom_pending_val   = val;
    } else {
        write_eprom_word(addr & ~1UL, val, val);
    }
}

static void qspi_transfer() {
    qspi_pending = true;
    t2_sim[OFF_SPSR] &= 0x7FU;

    const uint8_t endqp = t2_sim[OFF_SPCR2] & 0x0FU;
    const uint8_t newqp = t2_sim[OFF_SPCR2 + 1U] & 0x0FU;
    const bool    loopq = (t2_sim[OFF_SPCR3] & 0x04U) != 0U;

    uint8_t qp = newqp;
    for (int guard = 0; guard < 16; guard++) {
        const uint8_t slot  = qp & 0x0FU;
        const uint8_t cmd   = t2_sim[0x0D40U + slot];
        const uint8_t tx_hi = t2_sim[0x0D20U + slot * 2U];
        const uint8_t tx_lo = t2_sim[0x0D20U + slot * 2U + 1U];

        if (loopq) {
            t2_sim[0x0D00U + slot * 2U]     = tx_hi;
            t2_sim[0x0D00U + slot * 2U + 1U]= tx_lo;
        } else {
            const uint8_t pcs = cmd & 0x0FU;
            if (pcs == 0x0EU || pcs == 0x0AU) {
                uint8_t rx_val = 0x00U;
                switch (slot) {
                    case 5:  rx_val = 0xC0U; break;
                    case 6:  rx_val = 0x90U; break;
                    case 7:  rx_val = 0x20U; break;
                    case 8:  rx_val = 0x48U; break;
                    case 9:  rx_val = 0x0CU; break;
                    case 11: rx_val = 0xA5U; break;
                    default: rx_val = 0x00U; break;
                }
                t2_sim[0x0D00U + slot * 2U]      = 0x00U;
                t2_sim[0x0D00U + slot * 2U + 1U] = rx_val;
            } else if ((pcs & 0x0EU) == 2U && g_candiLoaded) {
                const uint16_t cmd16 = static_cast<uint16_t>((static_cast<uint16_t>(tx_hi) << 8) | tx_lo);
                const uint16_t rx16  = cable_adc_transfer(g_adcChannel, t2_cs6[0], cmd16);
                t2_sim[0x0D00U + slot * 2U]      = static_cast<uint8_t>(rx16 >> 8);
                t2_sim[0x0D00U + slot * 2U + 1U] = static_cast<uint8_t>(rx16 & 0xFFU);
            } else {
                t2_sim[0x0D00U + slot * 2U]      = tx_hi;
                t2_sim[0x0D00U + slot * 2U + 1U] = tx_lo;
            }
        }
        if (qp == endqp) break;
        qp = (qp + 1U) & 0x0FU;
    }

    t2_sim[OFF_SPSR] = endqp & 0x0FU;
    qspi_pending     = true;
    t2_sim[OFF_SPCR1] &= 0x7FU;
}

static inline bool is_sim_addr(uint32_t a, uint16_t& off) {
    if ((a >= SIM7 && a < SIM7 + 0x1000UL) || a >= SIM_HI) {
        off = static_cast<uint16_t>(a & SIM_MASK);
        return true;
    }
    return false;
}

static inline bool is_lcd_addr(uint32_t a, bool& is_cmd) {
    if (a >= 0x00700000UL && a < 0x00700800UL) { is_cmd = (a & 2U) != 0U; return true; }
    if (a >= 0x00400800UL && a < 0x00401800UL) return false; // Reserved for 16550 UART + crosspoint switch
    if (a >= 0x00400000UL && a < 0x00400800UL) { is_cmd = (a & 1U) != 0U; return true; }
    return false;
}

// =============================================================================
// Dual-CPU Musashi Bus Callbacks (Tech 2 + CANdi)
// =============================================================================
static inline int t2_compute_irq() {
    int maxLvl = 0;
    if (pit_pending) {
        const uint16_t picr = sim_word(OFF_PICR);
        maxLvl = max(maxLvl, static_cast<int>((picr >> 8) & 7U));
    }
    if (g_candiLoaded) {
        uint8_t tpuLvl = 0U;
        uint32_t tpuVec = 0U;
        if (tpu_interrupt(tpuLvl, tpuVec)) {
            maxLvl = max(maxLvl, static_cast<int>(tpuLvl));
        }
    }
    if (g_io && g_io->t2Uart.irq()) {
        maxLvl = max(maxLvl, 5);
    }
    if (key_irq && maxLvl < 1) {
        maxLvl = 1;
    }
    return maxLvl;
}

static inline void t2_sync_irq() {
    const int lvl = t2_compute_irq();
    m68k_set_irq(lvl);
    if (g_inCpuExecute && g_activeCpu == 0U && lvl > g_lastT2Irq && m68k_cycles_remaining() > 0) {
        m68k_end_timeslice();
    }
    g_lastT2Irq = lvl;
}

static inline int candi_compute_irq() {
    if (!g_io) return 0;
    uint8_t lvl = 0U, canLvl = 0U;
    uint32_t vec = 0U, canVec = 0U;
    g_io->candiPeriph.interrupt(lvl, vec);
    if (candi_can_irq(canLvl, canVec) && canLvl > lvl) {
        lvl = canLvl;
    }
    return static_cast<int>(lvl);
}

static inline void candi_sync_irq() {
    const int lvl = candi_compute_irq();
    m68k_set_irq(lvl);
    if (g_inCpuExecute && g_activeCpu == 1U && lvl > g_lastCandiIrq && m68k_cycles_remaining() > 0) {
        m68k_end_timeslice();
    }
    g_lastCandiIrq = lvl;
}

} // namespace

extern "C" {

int IRAM_ATTR t2_int_ack_callback(int int_level) {
    if (g_activeCpu == 1U) {
        uint8_t canLvl = 0U;
        uint32_t canVec = 0xFFFFFFFFUL;
        if (candi_can_irq(canLvl, canVec) && static_cast<int>(canLvl) == int_level) {
            candi_sync_irq();
            return static_cast<int>(canVec);
        }
        const uint32_t vec = g_io->candiPeriph.acknowledge(static_cast<uint8_t>(int_level));
        candi_sync_irq();
        return (vec != 0xFFFFFFFFUL) ? static_cast<int>(vec) : M68K_INT_ACK_SPURIOUS;
    }

    if (int_level == 5 && g_io->t2Uart.irq()) {
        t2_sync_irq();
        return 0x1D;
    }

    if (g_candiLoaded) {
        uint8_t tpuLvl = 0U;
        uint32_t tpuVec = 0U;
        if (tpu_interrupt(tpuLvl, tpuVec) && static_cast<int>(tpuLvl) == int_level) {
            t2_sync_irq();
            return static_cast<int>(tpuVec);
        }
    }

    const uint16_t picr = sim_word(OFF_PICR);
    const int picrLvl   = static_cast<int>((picr >> 8) & 7U);
    if (pit_pending && int_level == picrLvl) {
        pit_pending = false;
        pit_ticks   = pit_ticks + 1U;
        t2_sync_irq();
        return static_cast<int>(picr & 0xFFU);
    }

    if (int_level == 1 && key_irq) {
        t2_sync_irq();
        return M68K_INT_ACK_AUTOVECTOR;
    }
    t2_sync_irq();
    return M68K_INT_ACK_SPURIOUS;
}

unsigned int IRAM_ATTR m68k_read_memory_8(unsigned int address) {
    const uint32_t a = address & A24;

    if (g_activeCpu == 1U) {
        if (a >= 0x200000UL && a < 0x203000UL) {
            const uint32_t off = a - 0x200000UL;
            if ((off & 0xFFFUL) < 128UL) {
                const uint8_t v = g_io->candiCan[off >> 12].read(static_cast<uint8_t>(off & 0x7FUL));
                candi_sync_irq();
                return v;
            }
        }
        if (a >= 0xFFF900UL && a <= 0xFFFFFFUL) {
            const uint8_t v = g_io->candiPeriph.read8(a);
            candi_sync_irq();
            return v;
        }
        if (candi_inv && a >= CANDI_INV_BASE && a < (CANDI_INV_BASE + CANDI_INV_SIZE)) {
            return candi_inv[a - CANDI_INV_BASE];
        }
        if (a >= CANDI_ROM_BASE && a < (CANDI_ROM_BASE + CANDI_ROM_SIZE)) {
            return candi_rom[a - CANDI_ROM_BASE];
        }
        if (a >= CANDI_RAM_BASE && a < (CANDI_RAM_BASE + CANDI_RAM_SIZE)) {
            return candi_ram[a - CANDI_RAM_BASE];
        }
        return 0U;
    }

    if (__builtin_expect(a >= RAM_BASE && a < RAM_BASE + RAM_SIZE, 1)) {
        return t2_ram[a - RAM_BASE];
    }
    if (a < FLASH_SIZE) {
        if (__builtin_expect(eprom_cfi_status && (a < 2U || a == 0x8000U || a == 0x8001U), 0)) return 0x80U;
        return t2_flash[a];
    }
    if (a >= CARD_BASE && a < CARD_BASE + CARD_WIN) {
        const uint32_t win_off = a - CARD_BASE;
        if (__builtin_expect((pcmcia_bank & 3U) == 0U, 0)) return t2_attr_mem[win_off & 0xFFU];
        if (__builtin_expect(cfi_status, 0)) return 0x80U;
        return pcmcia_read_8((((pcmcia_bank >> 2) & 0x1FU) * BANK_SIZE) + win_off);
    }
    if (a >= ERAM_BASE && a < ERAM_BASE + ERAM_SIZE) {
        return t2_eram[a - ERAM_BASE];
    }
    if (a >= 0x00400800UL && a < 0x00400810UL) {
        const uint8_t v = g_io->t2Uart.read(a);
        t2_sync_irq();
        return v;
    }
    if (a >= 0x00401000UL && a < 0x00401800UL) {
        return 0xFFU;
    }
    bool is_cmd = false;
    if (is_lcd_addr(a, is_cmd)) {
        if (sed.cmd == 0x47U || sed.cmd == 0x43U) return sed.read_data();
        return is_cmd ? sed.status : sed.read_data();
    }
    if (a >= 0x007C0000UL && a < 0x007FF000UL) return pcmcia_read_8(a);
    if (a >= KEY_BASE && a < KEY_BASE + KEY_SIZE) return t2_iram[a - KEY_BASE];
    if (a == KEYPAD_REG) return keypad_read();
    if (a >= CS6_BASE && a < CS6_BASE + CS6_SIZE) return t2_cs6[(a - CS6_BASE) & (CS6_BUF_SIZE - 1U)];
    if (a >= RTC_BASE && a < RTC_BASE + RTC_SIZE) {
        const uint32_t off = a - RTC_BASE;
        uint8_t v = t2_rtc[off];
        if (off == 0x0AU) v |= 0x20U;
        return v;
    }
    uint16_t sim_off = 0U;
    if (is_sim_addr(a, sim_off)) {
        // MC68332 QSM SCI SCSR (0x7FFC0C..0x7FFC0D): bit 8 = TDRE (0x01 in 0x0C0C), bit 7 = TC (0x80 in 0x0C0D)
        if (sim_off == OFF_SCSR)      return 0xC1U;
        if (sim_off == OFF_SCSR + 1U) return static_cast<uint8_t>((t2_sim[OFF_SCSR + 1U] & 0x3FU) | 0x80U);
        if (sim_off == OFF_SPSR) {
            if (qspi_pending) { qspi_pending = false; t2_sim[OFF_SPSR] |= 0x80U; }
            return t2_sim[OFF_SPSR];
        }
        if (g_candiLoaded && (g_candiActive || card_keymap_active())) {
            if (sim_off == 0x0E00U) {
                return static_cast<uint8_t>(t2_sim[0x0E00U] | 0x04U);
            }
            if (sim_off == 0x0FF2U) {
                t2_sim[0x0FF2U] |= 0x80U;
                return t2_sim[0x0FF2U];
            }
        }
        return t2_sim[sim_off];
    }
    return 0xFFU;
}

unsigned int IRAM_ATTR m68k_read_memory_16(unsigned int address) {
    const uint32_t a = address & A24;

    if (g_activeCpu == 1U) {
        if (a >= CANDI_ROM_BASE && a <= CANDI_ROM_BASE + CANDI_ROM_SIZE - 2U) {
            const uint8_t* p = candi_rom + (a - CANDI_ROM_BASE);
            return (static_cast<unsigned int>(p[0]) << 8) | p[1];
        }
        if (a >= CANDI_RAM_BASE && a <= CANDI_RAM_BASE + CANDI_RAM_SIZE - 2U) {
            const uint8_t* p = candi_ram + (a - CANDI_RAM_BASE);
            return (static_cast<unsigned int>(p[0]) << 8) | p[1];
        }
        return (m68k_read_memory_8(address) << 8) | m68k_read_memory_8(address + 1U);
    }

    if (__builtin_expect(a >= RAM_BASE && a <= RAM_BASE + RAM_SIZE - 2U, 1)) {
        const uint8_t* p = t2_ram + (a - RAM_BASE);
        return (static_cast<unsigned int>(p[0]) << 8) | p[1];
    }
    if (a <= FLASH_SIZE - 2U && __builtin_expect(!eprom_cfi_status, 1)) {
        const uint8_t* p = t2_flash + a;
        return (static_cast<unsigned int>(p[0]) << 8) | p[1];
    }
    if (a >= CARD_BASE && a <= CARD_BASE + CARD_WIN - 2U) {
        if (__builtin_expect((pcmcia_bank & 3U) != 0U && !cfi_status, 1)) {
            const uint32_t off = (((pcmcia_bank >> 2) & 0x1FU) * BANK_SIZE) + (a - CARD_BASE);
            if (__builtin_expect(off + 2U <= g_cardLen && (off & PAGE_MASK) <= PAGE_SIZE - 2U &&
                                 !(off >= SSA_BANK_BASE && off < SSA_BANK_END && (g_io->ssa.statusValid || g_io->ssa.idMode || (off + 2U > SSA_SECTOR_OFFSET && off < SSA_SECTOR_OFFSET + SSA_SECTOR_SIZE))), 1)) {
                const uint8_t* p = pcmcia_get_ptr(off);
                return (static_cast<unsigned int>(p[0]) << 8) | p[1];
            }
        }
    } else if (a >= 0x007C0000UL && a <= 0x007FF000UL - 2U) {
        if (__builtin_expect(a + 2U <= g_cardLen && (a & PAGE_MASK) <= PAGE_SIZE - 2U, 1)) {
            const uint8_t* p = pcmcia_get_ptr(a);
            return (static_cast<unsigned int>(p[0]) << 8) | p[1];
        }
    } else if (a >= ERAM_BASE && a <= ERAM_BASE + ERAM_SIZE - 2U) {
        const uint8_t* p = t2_eram + (a - ERAM_BASE);
        return (static_cast<unsigned int>(p[0]) << 8) | p[1];
    } else if (a >= 0x00700800UL && a <= KEY_BASE + KEY_SIZE - 2U) {
        const uint8_t* p = t2_iram + (a - KEY_BASE);
        return (static_cast<unsigned int>(p[0]) << 8) | p[1];
    } else if (a >= 0x00401000UL && a < 0x00401800UL) {
        return 0x0000U;
    }

    return (m68k_read_memory_8(address) << 8) | m68k_read_memory_8(address + 1U);
}

unsigned int IRAM_ATTR m68k_read_memory_32(unsigned int address) {
    const uint32_t a = address & A24;

    if (g_activeCpu == 1U) {
        if (a >= CANDI_ROM_BASE && a <= CANDI_ROM_BASE + CANDI_ROM_SIZE - 4U) {
            const uint8_t* p = candi_rom + (a - CANDI_ROM_BASE);
            return (static_cast<unsigned int>(p[0]) << 24) | (static_cast<unsigned int>(p[1]) << 16) |
                   (static_cast<unsigned int>(p[2]) << 8)  | p[3];
        }
        if (a >= CANDI_RAM_BASE && a <= CANDI_RAM_BASE + CANDI_RAM_SIZE - 4U) {
            const uint8_t* p = candi_ram + (a - CANDI_RAM_BASE);
            return (static_cast<unsigned int>(p[0]) << 24) | (static_cast<unsigned int>(p[1]) << 16) |
                   (static_cast<unsigned int>(p[2]) << 8)  | p[3];
        }
        return (m68k_read_memory_16(address) << 16) | m68k_read_memory_16(address + 2U);
    }

    if (__builtin_expect(a >= RAM_BASE && a <= RAM_BASE + RAM_SIZE - 4U, 1)) {
        const uint8_t* p = t2_ram + (a - RAM_BASE);
        return (static_cast<unsigned int>(p[0]) << 24) | (static_cast<unsigned int>(p[1]) << 16) |
               (static_cast<unsigned int>(p[2]) << 8)  | p[3];
    }
    if (a <= FLASH_SIZE - 4U && __builtin_expect(!eprom_cfi_status, 1)) {
        const uint8_t* p = t2_flash + a;
        return (static_cast<unsigned int>(p[0]) << 24) | (static_cast<unsigned int>(p[1]) << 16) |
               (static_cast<unsigned int>(p[2]) << 8)  | p[3];
    }
    if (a >= CARD_BASE && a <= CARD_BASE + CARD_WIN - 4U) {
        if (__builtin_expect((pcmcia_bank & 3U) != 0U && !cfi_status, 1)) {
            const uint32_t off = (((pcmcia_bank >> 2) & 0x1FU) * BANK_SIZE) + (a - CARD_BASE);
            if (__builtin_expect(off + 4U <= g_cardLen && (off & PAGE_MASK) <= PAGE_SIZE - 4U &&
                                 !(off >= SSA_BANK_BASE && off < SSA_BANK_END && (g_io->ssa.statusValid || g_io->ssa.idMode || (off + 4U > SSA_SECTOR_OFFSET && off < SSA_SECTOR_OFFSET + SSA_SECTOR_SIZE))), 1)) {
                const uint8_t* p = pcmcia_get_ptr(off);
                return (static_cast<unsigned int>(p[0]) << 24) | (static_cast<unsigned int>(p[1]) << 16) |
                       (static_cast<unsigned int>(p[2]) << 8)  | p[3];
            }
        }
    } else if (a >= 0x007C0000UL && a <= 0x007FF000UL - 4U) {
        if (__builtin_expect(a + 4U <= g_cardLen && (a & PAGE_MASK) <= PAGE_SIZE - 4U, 1)) {
            const uint8_t* p = pcmcia_get_ptr(a);
            return (static_cast<unsigned int>(p[0]) << 24) | (static_cast<unsigned int>(p[1]) << 16) |
                   (static_cast<unsigned int>(p[2]) << 8)  | p[3];
        }
    } else if (a >= ERAM_BASE && a <= ERAM_BASE + ERAM_SIZE - 4U) {
        const uint8_t* p = t2_eram + (a - ERAM_BASE);
        return (static_cast<unsigned int>(p[0]) << 24) | (static_cast<unsigned int>(p[1]) << 16) |
               (static_cast<unsigned int>(p[2]) << 8)  | p[3];
    } else if (a >= 0x00700800UL && a <= KEY_BASE + KEY_SIZE - 4U) {
        const uint8_t* p = t2_iram + (a - KEY_BASE);
        return (static_cast<unsigned int>(p[0]) << 24) | (static_cast<unsigned int>(p[1]) << 16) |
               (static_cast<unsigned int>(p[2]) << 8)  | p[3];
    }

    return (m68k_read_memory_16(address) << 16) | m68k_read_memory_16(address + 2U);
}

void IRAM_ATTR m68k_write_memory_8(unsigned int address, unsigned int value) {
    const uint32_t a = address & A24;
    const uint8_t  v = static_cast<uint8_t>(value);

    if (g_activeCpu == 1U) {
        if (a >= 0x200000UL && a < 0x203000UL) {
            const uint32_t off = a - 0x200000UL;
            if ((off & 0xFFFUL) < 128UL) {
                const uint8_t chip = static_cast<uint8_t>(off >> 12);
                g_io->candiCan[chip].write(static_cast<uint8_t>(off & 0x7FUL), v,
                                           (chip == 2U) ? g_io->candiPeriph.wakeControlSelected() : false);
                candi_sync_irq();
            }
            return;
        }
        if (a == 0xFFFC0FUL) {
            g_io->candiPeriph.transmit(v);
            candi_sync_irq();
            return;
        }
        if (a >= CANDI_RAM_BASE && a < (CANDI_RAM_BASE + CANDI_RAM_SIZE)) {
            candi_ram[a - CANDI_RAM_BASE] = v;
            return;
        }
        if (a >= 0xFFF900UL && a <= 0xFFFFFFUL) {
            g_io->candiPeriph.write8(a, v);
            candi_sync_irq();
            return;
        }
        return;
    }

    if (__builtin_expect(a >= RAM_BASE && a < RAM_BASE + RAM_SIZE, 1)) {
        t2_ram[a - RAM_BASE] = v;
        return;
    }
    if (a >= ERAM_BASE && a < ERAM_BASE + ERAM_SIZE) {
        t2_eram[a - ERAM_BASE] = v;
        return;
    }
    if (a >= 0x00400800UL && a < 0x00400810UL) {
        if (g_io->t2Uart.isThrWrite(a) && !t2_uartb_connected()) {
            return;
        }
        if (g_candiLoaded && t2_uartb_connected() && g_io->t2Uart.needsProcessor(a, v)) {
            g_candiFastUntilMs = millis() + 300UL;
            if (!g_candiActive || g_inIdleLongSlice) {
                g_candiActive = true;
                m68k_end_timeslice();
            }
        }
        uint8_t frame[1024];
        size_t frameLen = 0U;
        if (g_io->t2Uart.write(a, v, frame, sizeof(frame), frameLen) && t2_uartb_connected() && g_candiLoaded) {
            if (g_io->candiPeriph.serial.queueFrame(frame, frameLen)) {
                u2c_frames = u2c_frames + 1U;
            }
        }
        t2_sync_irq();
        return;
    }
    if (a >= 0x00401000UL && a < 0x00401800UL) {
        t2_write_switch(a, v);
        return;
    }
    bool is_cmd = false;
    if (is_lcd_addr(a, is_cmd)) {
        if (is_cmd) sed.write_cmd(v);
        else        sed.write_data(v);
        return;
    }
    if (a < FLASH_SIZE) {
        if (a < 2U || a >= 0x8000UL) write_eprom_byte(a, v);
        return;
    }
    if (a >= CARD_BASE && a < CARD_BASE + CARD_WIN) {
        if ((pcmcia_bank & 3U) != 0U) {
            const uint32_t cardOff = (((pcmcia_bank >> 2) & 0x1FU) * BANK_SIZE) + (a - CARD_BASE);
            if (ssa_nvram && cardOff >= SSA_BANK_BASE && cardOff < SSA_BANK_END) {
                g_io->ssa.writeByte(cardOff, v);
                return;
            }
        }
        if (v == 0x50U)      { cfi_status = false; g_io->ssa.status = 0x80U; g_io->ssa.statusValid = true; g_io->ssa.idMode = false; }
        else if (v == 0x20U) cfi_erase_armed = true;
        else if (v == 0xD0U && cfi_erase_armed) { cfi_erase_armed = false; cfi_status = true; }
        else if (v == 0x70U) cfi_status = true;
        else if (v == 0xFFU) { cfi_status = false; g_io->ssa.eraseArmed = false; g_io->ssa.statusValid = false; g_io->ssa.idMode = false; }
        return;
    }
    if (a >= KEY_BASE && a < KEY_BASE + KEY_SIZE) { t2_iram[a - KEY_BASE] = v; return; }
    if (a >= RTC_BASE && a < RTC_BASE + RTC_SIZE) { t2_rtc[a - RTC_BASE]  = v; return; }
    if (a >= CS6_BASE && a < CS6_BASE + CS6_SIZE) {
        t2_cs6[(a - CS6_BASE) & (CS6_BUF_SIZE - 1U)] = v;
        if (a == PCMCIA_BANK_REG) pcmcia_bank = v;
        return;
    }
    uint16_t sim_off = 0U;
    if (is_sim_addr(a, sim_off)) {
        if (sim_off == 0x0E20U || sim_off == 0x0E21U) t2_sim[sim_off] &= v;
        else                                          t2_sim[sim_off]  = v;
        if (g_candiLoaded && (g_candiActive || card_keymap_active())) {
            if (sim_off == 0x0FF2U) {
                t2_sim[0x0FF2U] |= 0x80U;
            }
            if (sim_off == OFF_CIER) {
                if ((t2_sim[OFF_CIER] & 0x80U) == 0U) {
                    g_presenceAnnounced = false;
                } else if (!g_presenceAnnounced) {
                    t2_sim[0x0FF2U] |= 0x80U;
                    t2_sim[OFF_CISR] |= 0x80U;
                    g_presenceAnnounced = true;
                    g_candiFastUntilMs  = millis() + 500UL;
                    if (!g_candiActive || g_inIdleLongSlice) {
                        g_candiActive = true;
                        if (g_inCpuExecute && m68k_cycles_remaining() > 0) m68k_end_timeslice();
                    }
                }
            }
            if (sim_off == OFF_HSRR0 && ((v & 3U) == 1U || (v & 0xC0U) != 0U)) {
                g_candiFastUntilMs  = millis() + 500UL;
                g_presenceAnnounced = false;
                t2_sim[0x0FF2U]     = 0xFFU;
                t2_sim[0x0FF3U]     = 0xFFU;
                if ((t2_sim[OFF_CIER] & 0x80U) != 0U) {
                    t2_sim[OFF_CISR] |= 0x80U;
                    g_presenceAnnounced = true;
                }
                if (!g_candiActive || g_inIdleLongSlice) {
                    g_candiActive = true;
                    if (g_inCpuExecute && m68k_cycles_remaining() > 0) m68k_end_timeslice();
                }
            }
        }
        if (sim_off == OFF_HSRR1 && g_candiLoaded) {
            g_io->tpuCountdown.uartHostService(v);
            g_candiFastUntilMs = millis() + 300UL;
            if (g_inIdleLongSlice) {
                m68k_end_timeslice();
            }
        }
        if (sim_off >= OFF_HSRR0 && sim_off <= OFF_HSRR1 + 1U) t2_sim[sim_off] = 0U;
        if (sim_off == OFF_SPCR1 && (v & 0x80U) != 0U) qspi_transfer();
        t2_sync_irq();
    }
}

void IRAM_ATTR m68k_write_memory_16(unsigned int address, unsigned int value) {
    const uint32_t a = address & A24;

    if (g_activeCpu == 1U) {
        if (a >= CANDI_RAM_BASE && a <= CANDI_RAM_BASE + CANDI_RAM_SIZE - 2U) {
            uint8_t* p = candi_ram + (a - CANDI_RAM_BASE);
            p[0] = static_cast<uint8_t>(value >> 8);
            p[1] = static_cast<uint8_t>(value & 0xFFU);
            return;
        }
        m68k_write_memory_8(address, (value >> 8) & 0xFFU);
        m68k_write_memory_8(address + 1U, value & 0xFFU);
        return;
    }

    if (a >= 0x00401000UL && a < 0x00401800UL) {
        if ((a & 1U) == 0U) {
            t2_write_switch(a, static_cast<uint8_t>(value & 0xFFU));
        }
        return;
    }
    if (__builtin_expect(a >= RAM_BASE && a <= RAM_BASE + RAM_SIZE - 2U, 1)) {
        uint8_t* p = t2_ram + (a - RAM_BASE);
        p[0] = static_cast<uint8_t>(value >> 8);
        p[1] = static_cast<uint8_t>(value & 0xFFU);
        return;
    }
    if (a >= ERAM_BASE && a <= ERAM_BASE + ERAM_SIZE - 2U) {
        uint8_t* p = t2_eram + (a - ERAM_BASE);
        p[0] = static_cast<uint8_t>(value >> 8);
        p[1] = static_cast<uint8_t>(value & 0xFFU);
        return;
    }
    if (a >= 0x00700800UL && a <= KEY_BASE + KEY_SIZE - 2U) {
        uint8_t* p = t2_iram + (a - KEY_BASE);
        p[0] = static_cast<uint8_t>(value >> 8);
        p[1] = static_cast<uint8_t>(value & 0xFFU);
        return;
    }
    if (a >= CARD_BASE && a <= CARD_BASE + CARD_WIN - 2U && (a & 1U) == 0U && (pcmcia_bank & 3U) != 0U) {
        const uint32_t cardOff = (((pcmcia_bank >> 2) & 0x1FU) * BANK_SIZE) + (a - CARD_BASE);
        if (ssa_nvram && cardOff >= SSA_BANK_BASE && cardOff <= SSA_BANK_END - 2U) {
            g_io->ssa.hasPending = false;
            g_io->ssa.writeWord(cardOff, static_cast<uint16_t>(value & 0xFFFFU));
            return;
        }
    }
    m68k_write_memory_8(address, (value >> 8) & 0xFFU);
    m68k_write_memory_8(address + 1U, value & 0xFFU);
}

void IRAM_ATTR m68k_write_memory_32(unsigned int address, unsigned int value) {
    const uint32_t a = address & A24;

    if (g_activeCpu == 1U) {
        if (a >= CANDI_RAM_BASE && a <= CANDI_RAM_BASE + CANDI_RAM_SIZE - 4U) {
            uint8_t* p = candi_ram + (a - CANDI_RAM_BASE);
            p[0] = static_cast<uint8_t>(value >> 24);
            p[1] = static_cast<uint8_t>(value >> 16);
            p[2] = static_cast<uint8_t>(value >> 8);
            p[3] = static_cast<uint8_t>(value & 0xFFU);
            return;
        }
        m68k_write_memory_16(address, (value >> 16) & 0xFFFFU);
        m68k_write_memory_16(address + 2U, value & 0xFFFFU);
        return;
    }

    if (__builtin_expect(a >= RAM_BASE && a <= RAM_BASE + RAM_SIZE - 4U, 1)) {
        uint8_t* p = t2_ram + (a - RAM_BASE);
        p[0] = static_cast<uint8_t>(value >> 24);
        p[1] = static_cast<uint8_t>(value >> 16);
        p[2] = static_cast<uint8_t>(value >> 8);
        p[3] = static_cast<uint8_t>(value & 0xFFU);
        return;
    }
    if (a >= ERAM_BASE && a <= ERAM_BASE + ERAM_SIZE - 4U) {
        uint8_t* p = t2_eram + (a - ERAM_BASE);
        p[0] = static_cast<uint8_t>(value >> 24);
        p[1] = static_cast<uint8_t>(value >> 16);
        p[2] = static_cast<uint8_t>(value >> 8);
        p[3] = static_cast<uint8_t>(value & 0xFFU);
        return;
    }
    if (a >= 0x00700800UL && a <= KEY_BASE + KEY_SIZE - 4U) {
        uint8_t* p = t2_iram + (a - KEY_BASE);
        p[0] = static_cast<uint8_t>(value >> 24);
        p[1] = static_cast<uint8_t>(value >> 16);
        p[2] = static_cast<uint8_t>(value >> 8);
        p[3] = static_cast<uint8_t>(value & 0xFFU);
        return;
    }
    m68k_write_memory_16(address, (value >> 16) & 0xFFFFU);
    m68k_write_memory_16(address + 2U, value & 0xFFFFU);
}

} // extern "C"

namespace {

// =============================================================================
// Core 0: Dual-CPU Emulation Task (Tech 2 MC68332 + Deferred CANdi MC68331)
// =============================================================================
static bool pumpCandiSerialSlice(bool candiBusy, uint64_t& candiCycles) {
    if (!g_candiLoaded) return false;
    g_activeCpu = 1U;
    m68k_set_context(g_ctxCandi);

    uint64_t budget = candiBusy ? 1920ULL : 1280ULL;
    // CAN RX backlog boost: while received frames are waiting for the CANdi, give it 4 slices
    // instead of 3 so it drains the SJA1000 FIFOs faster (the emulated 68331 only gets ~7% of a
    // real chip's speed). Costs the Tech 2 CPU ~15% only while a backlog exists.
    if (g_io->candiCan[0].rxCount > 0U || g_io->candiCan[2].rxCount > 0U ||
        g_io->candiRxQ[0].count > 0U || g_io->candiRxQ[2].count > 0U) {
        budget = 2560ULL;
    }
    while (budget > 0ULL) {
        const int slice = (budget > 640ULL) ? 640 : static_cast<int>(budget);
        g_io->candiPeriph.advance(candiCycles);
        m68k_set_irq(candi_compute_irq());

        g_inCpuExecute = true;
        const int ran = m68k_execute(slice);
        g_inCpuExecute = false;
        const uint64_t step = (ran > 0) ? static_cast<uint64_t>(ran) : static_cast<uint64_t>(slice);
        candiCycles += step;
        budget = (budget > step) ? (budget - step) : 0ULL;
    }

    g_io->candiPeriph.advance(candiCycles);
    m68k_get_context(g_ctxCandi);

    // Drain CANdi SCI -> Tech 2 16550 UART RX
    if (!g_io->candiPeriph.serial.events.empty()) {
        g_candiFastUntilMs = millis() + 300UL;
        const bool wasEmpty = g_io->t2Uart.rx.empty();
        bool pushedByte = false;
        uint16_t ev = 0U;
        while (!g_io->t2Uart.rx.full() && g_io->candiPeriph.serial.events.pop(ev)) {
            if (ev != BREAK_MARKER) {
                pushedByte = true;
                c2u_bytes = c2u_bytes + 1U;
            }
            g_io->t2Uart.rx.push(ev);
        }
        if (wasEmpty) g_io->t2Uart.lineAck = false;
        if (pushedByte) g_io->t2Uart.activity = false;
    }
    return true;
}

static void serviceCandiCanQueues() {
    const uint32_t nowMs = millis();
    taskENTER_CRITICAL(&g_canMux);
    CanTxAckEvt ack{};
    while (g_io->candiAckQ.pop(ack)) {
        if (ack.controller < 3U) {
            // Report the real C6 result to the CANdi (tx_ok=0 -> SR.TCS=0) instead of always "success"
            g_io->candiCan[ack.controller].complete(ack.ticket, ack.txOk != 0U);
        }
    }

    for (uint8_t c = 0U; c < 3U; c++) {
        Sja1000& can = g_io->candiCan[c];
        // No CAN_TX_ACK within 1 s (link drop / queue full / C6 down): release the TX buffer but
        // report the transmission as NOT completed, so the CANdi doesn't think the frame went out.
        if (can.hasPending && can.dispatched && icm_elapsed_ms(nowMs, can.dispatchMs) > 1000UL) {
            can.complete(can.pendTicket, false);
        }
    }

    for (uint8_t c = 0U; c < 3U; c += 2U) {
        const uint8_t btr0  = (c == 0U) ? 0xC1U : 0xDDU;
        const uint8_t lvl   = (c == 0U) ? 4U : 2U;
        const bool    irqEn = g_io->candiPeriph.externalIrqEnabled(lvl);
        uint8_t acceptedCnt = 0U;
        const CanRxEvt* rxPtr = nullptr;
        while ((rxPtr = g_io->candiRxQ[c].frontPtr()) != nullptr) {
            if (!g_io->candiCan[c].accepts(rxPtr->canId, rxPtr->data, rxPtr->dlc, btr0, 0x36U)) {
                g_io->candiRxQ[c].popHead();
                continue;
            }
            if (acceptedCnt >= 3U) {
                break;
            }
            if (g_io->candiCan[c].shouldDefer(rxPtr->canId, rxPtr->data, rxPtr->dlc, btr0, 0x36U, irqEn)) {
                // FIFO full: wait for the CANdi to read. Only drop a frame if it has been
                // waiting > 1 s (the CANdi has stopped reading; don't hand it ancient data).
                if (icm_elapsed_ms(nowMs, rxPtr->rxMs) > 1000UL) {
                    g_io->candiRxQ[c].popHead();
                    continue;
                }
                break;
            }
            g_io->candiCan[c].receive(rxPtr->canId, rxPtr->data, rxPtr->dlc, btr0, 0x36U);
            g_io->candiRxQ[c].popHead();
            acceptedCnt++;
        }
    }

    CandiCanTxReq txReq{};
    for (uint8_t c = 0U; c < 3U; c++) {
        if (g_io->candiCan[c].takeTransmission(c, txReq)) {
            if (c == 1U) {
                g_io->candiCan[1].complete(txReq.ticket);
                continue;
            }
            g_io->candiTxQ.push(txReq);
        }
    }
    taskEXIT_CRITICAL(&g_canMux);
}

volatile bool g_cpuPausedAck     = false;
volatile bool g_cpuResetCounters = false;

void tech2CpuTask(void* param) {
    (void)param;
    uint32_t pitCycleAccum = 0U;
    uint32_t lastYieldMs   = millis();
    uint64_t candiCycles   = g_candiInitCycles;
    uint64_t t2InsnsApprox = 0ULL;

    while (true) {
        if (!cpu_running) {
            g_cpuPausedAck = true;
            vTaskDelay(pdMS_TO_TICKS(10));
            continue;
        }
        g_cpuPausedAck = false;
        if (g_cpuResetCounters) {
            g_cpuResetCounters = false;
            pitCycleAccum      = 0U;
            lastYieldMs        = millis();
            candiCycles        = g_candiInitCycles;
            t2InsnsApprox      = 0ULL;
        }

        if (!g_candiActive) {
            // Turbo boot path: single CPU in internal m68ki_cpu (no context copies!)
            g_activeCpu = 0U;
            g_inCpuExecute = true;
            const int executed = m68k_execute(24000);
            g_inCpuExecute = false;
            const uint32_t execPos = (executed > 0) ? static_cast<uint32_t>(executed) : 0U;
            total_cycles = total_cycles + static_cast<uint64_t>(execPos);
            t2InsnsApprox += static_cast<uint64_t>(execPos / 8U);

            dbg_pc = m68k_get_reg(nullptr, M68K_REG_PC);
            dbg_sp = m68k_get_reg(nullptr, M68K_REG_SP);
            dbg_sr = m68k_get_reg(nullptr, M68K_REG_SR) & 0xFFFFU;

            update_keypad_state();

            const uint16_t pitr = sim_word(OFF_PITR);
            if (pitr > 0U) {
                pitCycleAccum += execPos;
                if (pitCycleAccum >= 60000UL) {
                    pitCycleAccum -= 60000UL;
                    pit_pending = true;
                }
            } else {
                pit_pending   = false;
                pitCycleAccum = 0U;
            }

            t2_sync_irq();

            if (g_candiLoaded && (g_candiActive || card_keymap_active() || g_bootSplashReached)) {
                m68k_get_context(g_ctxTech2);
                g_candiActive = true;
                Serial.println("[T2] CANdi link activated -> Dual-CPU lockstep ACTIVE");
                continue;
            }

            const uint32_t nowMs = millis();
            if ((nowMs - lastYieldMs) >= 40UL) {
                lastYieldMs = nowMs;
                vTaskDelay(1);
            }
            continue;
        }

        // Adaptive Dual-CPU Lockstep Mode:
        //  - Fast lockstep (8 x 2,048-cycle Tech 2 <-> 1,920-cycle CANdi) whenever CANdi I/O is active or within 300ms holdoff
        //  - Idle cruise (1 x 16,384-cycle Tech 2 <-> 1,280-cycle CANdi) with instant m68k_end_timeslice() preemption
        const bool candiBusy =
            !g_io->candiPeriph.serial.input.empty() ||
            !g_io->candiPeriph.serial.events.empty() ||
            g_io->candiPeriph.serial.txBusy ||
            g_io->candiPeriph.serial.pendingBrk ||
            (g_io->t2Uart.txLen > 0U) ||
            !g_io->t2Uart.rx.empty() ||
            g_io->candiCan[0].hasPending || (g_io->candiCan[0].rxCount > 0U) ||
            g_io->candiCan[2].hasPending || (g_io->candiCan[2].rxCount > 0U) ||
            (g_io->candiRxQ[0].count > 0U) || (g_io->candiRxQ[2].count > 0U) || (g_io->candiAckQ.count > 0U);
        const bool fastLockstep = candiBusy || (static_cast<int32_t>(millis() - g_candiFastUntilMs) < 0);
        const int  subCount     = fastLockstep ? 8 : 1;
        const int  sliceCycles  = fastLockstep ? 2048 : 16384;

        for (int sub = 0; sub < subCount; sub++) {
            g_activeCpu = 0U;
            m68k_set_context(g_ctxTech2);

            // Drive TPU ch15 CANdi presence once active
            if ((t2_sim[OFF_CIER] & 0x80U) == 0U) {
                g_presenceAnnounced = false;
            }
            t2_sim[0x0FF2U] |= 0x80U;
            if (!g_presenceAnnounced && (t2_sim[OFF_CIER] & 0x80U) != 0U) {
                t2_sim[OFF_CISR] |= 0x80U;
                g_presenceAnnounced = true;
            }

            t2_sync_irq();
            g_inCpuExecute = true;
            g_inIdleLongSlice = !fastLockstep;
            const int executed = m68k_execute(sliceCycles);
            g_inIdleLongSlice = false;
            g_inCpuExecute = false;
            const uint32_t execPos = (executed > 0) ? static_cast<uint32_t>(executed) : 0U;
            total_cycles = total_cycles + static_cast<uint64_t>(execPos);
            t2InsnsApprox += static_cast<uint64_t>(max<uint32_t>(1U, execPos / 8U));

            const uint16_t pitr = sim_word(OFF_PITR);
            if (pitr > 0U) {
                pitCycleAccum += execPos;
                if (pitCycleAccum >= 60000UL) {
                    pitCycleAccum -= 60000UL;
                    pit_pending = true;
                }
            } else {
                pit_pending   = false;
                pitCycleAccum = 0U;
            }

            // Always advance TPU ch5 UART idle timeout (advanceUart checks sim_word(0xE10) ch13 internally)
            g_io->tpuCountdown.advanceUart(t2InsnsApprox, g_io->t2Uart.receiveIdle());

            // Advance downloaded Tech 2 TPU timer with SD stall exclusion and SCI lockstep sync
            if (card_keymap_active()) {
                const bool serialInFlight =
                    !g_io->candiPeriph.serial.input.empty() ||
                    !g_io->candiPeriph.serial.events.empty() ||
                    g_io->candiPeriph.serial.txBusy ||
                    (g_io->t2Uart.txLen > 0U) ||
                    !g_io->t2Uart.rx.empty();
                const uint64_t nowUs = static_cast<uint64_t>(esp_timer_get_time());
                g_io->tpuCountdown.advanceWall(nowUs, g_sdStallUs, serialInFlight, execPos);
            }

            if (sub == (subCount - 1)) {
                dbg_pc = m68k_get_reg(nullptr, M68K_REG_PC);
                dbg_sp = m68k_get_reg(nullptr, M68K_REG_SP);
                dbg_sr = m68k_get_reg(nullptr, M68K_REG_SR) & 0xFFFFU;
            }
            m68k_get_context(g_ctxTech2);

            serviceCandiCanQueues();

            const bool pumpBusy = fastLockstep ||
                (static_cast<int32_t>(millis() - g_candiFastUntilMs) < 0) ||
                !g_io->candiPeriph.serial.input.empty() ||
                !g_io->candiPeriph.serial.events.empty() ||
                g_io->candiPeriph.serial.txBusy ||
                g_io->candiPeriph.serial.pendingBrk ||
                (g_io->t2Uart.txLen > 0U) ||
                !g_io->t2Uart.rx.empty() ||
                g_io->candiCan[0].hasPending || (g_io->candiCan[0].rxCount > 0U) ||
                g_io->candiCan[2].hasPending || (g_io->candiCan[2].rxCount > 0U);

            pumpCandiSerialSlice(pumpBusy, candiCycles);
        }

        update_keypad_state();

        const uint32_t nowMs = millis();
        if ((nowMs - lastYieldMs) >= 30UL) {
            lastYieldMs = nowMs;
            vTaskDelay(1);
        }
    }
}

// =============================================================================
// 3-Mode Touch Overlay (NAV -> OTHER -> HIDDEN) on 480x305 Viewport
// =============================================================================
enum OverlayMode : uint8_t {
    MODE_NAV    = 0U,
    MODE_OTHER  = 1U,
    MODE_HIDDEN = 2U
};

enum Tech2ViewMode : uint8_t {
    T2_VMODE_NORMAL     = 0U,
    T2_VMODE_TINY_TECH2 = 1U,
    T2_VMODE_COUNT      = 2U
};

static constexpr uint8_t KEY_V_TOGGLE    = 0xFFU;
static constexpr uint8_t KEY_V_SMART_ENT = 0xFEU;
static constexpr uint8_t KEY_V_EXIT_ICM2 = 0xFDU;
static constexpr uint8_t KEY_V_SAS_AUTH  = 0xFCU;
static constexpr uint8_t KEY_V_SETTINGS  = 0xFBU;

static constexpr uint8_t T2_BTN_SCALE_MIN_PCT = 80U;
static constexpr uint8_t T2_BTN_SCALE_DEF_PCT = 100U;
static constexpr uint8_t T2_BTN_SCALE_MAX_PCT = 135U;
static constexpr uint8_t T2_BRT_MIN_PCT       = 5U;
static constexpr uint8_t T2_BRT_MAX_PCT       = 100U;

struct TouchButton {
    int16_t     x, y, w, h;
    const char* label;
    uint8_t     t2Code;
    bool        amber;
    bool        repeatable;
};

// Persistent bottom SF1-SF4 bar (38 px tall = 20 px shorter, anchored flush to bottom = 320 / local y+h = 305)
#define T2_BOTTOM_SF_BAR_NORM \
    {   5, 267, 113, 38, "SF1", 0x0AU, false, false }, \
    { 124, 267, 113, 38, "SF2", 0x06U, false, false }, \
    { 243, 267, 113, 38, "SF3", 0x07U, false, false }, \
    { 362, 267, 113, 38, "SF4", 0x08U, false, false }

// Page 1 (NAV): compact arrow pad + left action column + persistent bottom SF1-SF4
static const TouchButton kNavBtns[] = {
    {   5,   4,  56, 54, "YES",   0x0EU,           false, false },
    {   5,  63,  56, 54, "NO",    0x14U,           false, false },
    {   5, 122,  56, 54, "EXIT",  0x01U,           true,  false },
    {   5, 181,  56, 54, "HELP",  0x19U,           false, false },
    { 423,   4,  52, 34, "OTHER", KEY_V_TOGGLE,    false, false },
    { 366,  42,  52, 54, "^",     0x09U,           false, true  },
    { 309, 101,  52, 54, "<",     0x0BU,           false, false },
    { 366, 101,  52, 54, "ENT",   KEY_V_SMART_ENT, false, false },
    { 423, 101,  52, 54, ">",     0x0DU,           false, false },
    { 366, 160,  52, 54, "v",     0x0CU,           false, true  },
    T2_BOTTOM_SF_BAR_NORM
};

// Page 2 (OTHER): left column SETTINGS + SAS AUTH + single EXIT; right HIDE + 3x4 keypad above bottom SF1-SF4 bar
static const TouchButton kOtherBtns[] = {
    {   5,   4,  78, 36, "SETTINGS", KEY_V_SETTINGS,  false, false },
    {   5,  46,  56, 44, "SAS AUTH", KEY_V_SAS_AUTH,  true,  false },
    {   5,  96,  56, 48, "EXIT",     KEY_V_EXIT_ICM2, true,  false },
    { 306,  20,  39, 48, "1",        0x04U,           false, false },
    { 347,  20,  39, 48, "2",        0x13U,           false, false },
    { 388,  20,  39, 48, "3",        0x17U,           false, false },
    { 306,  72,  39, 48, "4",        0x03U,           false, false },
    { 347,  72,  39, 48, "5",        0x12U,           false, false },
    { 388,  72,  39, 48, "6",        0x16U,           false, false },
    { 306, 124,  39, 48, "7",        0x02U,           false, false },
    { 347, 124,  39, 48, "8",        0x11U,           false, false },
    { 388, 124,  39, 48, "9",        0x15U,           false, false },
    { 306, 176,  80, 48, "0",        0x18U,           false, false },
    { 388, 176,  39, 48, "ENT",      KEY_V_SMART_ENT, false, false },
    { 429,   4,  46, 36, "HIDE",     KEY_V_TOGGLE,    false, false },
    T2_BOTTOM_SF_BAR_NORM
};

// Page 3 (HIDDEN): top-right NAV toggle + persistent bottom SF1-SF4 bar
static const TouchButton kHideBtns[] = {
    { 423,   4,  52, 38, "NAV",      KEY_V_TOGGLE,    false, false },
    T2_BOTTOM_SF_BAR_NORM
};

OverlayMode   overlay_mode         = MODE_NAV;
Tech2ViewMode g_viewMode           = T2_VMODE_NORMAL;
uint8_t       g_overlayAlphaPct    = 50U;  // 10..95% persisted overlay opacity
uint8_t       g_overlayBtnScalePct = T2_BTN_SCALE_DEF_PCT; // 80..135% dynamic NORMAL button scale
uint8_t       g_overlayBrtPct      = 85U;  // 5..100% perceptual gamma backlight brightness
uint8_t       g_prevAlphaPct       = 0xFFU;
uint8_t       g_prevViewMode       = 0xFFU;
bool          g_prevSettingsOpen   = false;
bool          g_settingsModalOpen  = false;
bool          g_settingsWaitRel    = false;
uint8_t       g_settingsSliderDrag = 0U;   // 0=none, 1=btnSize, 2=opacity, 3=brightness
bool          g_settingsNvsDirty   = false;
bool          g_sasSubMenuOpen     = false;
uint32_t      g_sasVirginArmUntilMs= 0U;
SasCardInfo   g_sasPanelInfo{};
char          g_sasStatusMsg[56]   = "";
int           held_btn_idx         = -1;
int           flash_btn_idx        = -1;
uint32_t      flash_until_ms       = 0U;
uint32_t      repeat_at_ms         = 0U;
bool          ui_dirty             = true;
bool          g_quitModalOpen      = false;
bool          g_quitModalWaitRel   = false;
int8_t        g_quitHeldBtn        = -1;
uint32_t      g_exitHoldMs         = 0U; // Active EXIT touch hold duration for progress bar

static uint8_t tech2PwmToBrtPct(uint8_t pwm) {
    if (pwm <= 2U) return T2_BRT_MIN_PCT;
    if (pwm >= 254U) return T2_BRT_MAX_PCT;
    const float lin = powf(static_cast<float>(pwm) / 255.0f, 1.0f / 2.2f);
    const int pct   = static_cast<int>(lroundf(lin * 100.0f));
    return static_cast<uint8_t>(constrain(pct, static_cast<int>(T2_BRT_MIN_PCT), static_cast<int>(T2_BRT_MAX_PCT)));
}

static uint8_t tech2BrtPctToPwm(uint8_t pct) {
    const int clamped = constrain(static_cast<int>(pct), static_cast<int>(T2_BRT_MIN_PCT), static_cast<int>(T2_BRT_MAX_PCT));
    const float norm  = static_cast<float>(clamped) / 100.0f;
    return max<uint8_t>(2U, icmGammaRampUp(255U, norm));
}

static void applyTech2BrightnessLive(uint8_t pct) {
    g_displayHw.setBacklight(tech2BrtPctToPwm(pct));
}

static void loadTech2OverlayPrefsNvs() {
    const uint8_t fallbackBrt = tech2PwmToBrtPct(icmHandoffTargetPwm(200U));
    g_overlayBrtPct = fallbackBrt;

    Preferences p;
    bool migrateLegacyBig = false;
    if (p.begin("icm2_t2ui", true)) {
        const uint8_t a   = p.getUChar("alpha", 50U);
        const uint8_t m   = p.getUChar("vmode", static_cast<uint8_t>(T2_VMODE_NORMAL));
        const uint8_t bsz = p.getUChar("btn_sz", T2_BTN_SCALE_DEF_PCT);
        const uint8_t brt = p.getUChar("brt_pct", 0U);
        p.end();

        g_overlayAlphaPct = static_cast<uint8_t>(constrain(static_cast<int>(a), 10, 95));
        if (m == 2U) {
            // Gracefully migrate legacy saved BIG BUTTONS enum (2) to NORMAL at max button size (135%)
            g_viewMode           = T2_VMODE_NORMAL;
            g_overlayBtnScalePct = T2_BTN_SCALE_MAX_PCT;
            migrateLegacyBig     = true;
        } else {
            g_viewMode           = (m == static_cast<uint8_t>(T2_VMODE_TINY_TECH2)) ? T2_VMODE_TINY_TECH2 : T2_VMODE_NORMAL;
            g_overlayBtnScalePct = static_cast<uint8_t>(constrain(static_cast<int>(bsz),
                                                                  static_cast<int>(T2_BTN_SCALE_MIN_PCT),
                                                                  static_cast<int>(T2_BTN_SCALE_MAX_PCT)));
        }
        g_overlayBrtPct = (brt >= T2_BRT_MIN_PCT && brt <= T2_BRT_MAX_PCT) ? brt : fallbackBrt;
    }

    if (migrateLegacyBig) {
        Preferences wp;
        if (wp.begin("icm2_t2ui", false)) {
            wp.putUChar("vmode", static_cast<uint8_t>(T2_VMODE_NORMAL));
            wp.putUChar("btn_sz", g_overlayBtnScalePct);
            wp.end();
        }
    }
}

static void saveTech2OverlayPrefsNvs() {
    Preferences p;
    if (p.begin("icm2_t2ui", false)) {
        p.putUChar("alpha",   g_overlayAlphaPct);
        p.putUChar("vmode",   static_cast<uint8_t>(g_viewMode));
        p.putUChar("btn_sz",  g_overlayBtnScalePct);
        p.putUChar("brt_pct", g_overlayBrtPct);
        p.end();
    }
    g_settingsNvsDirty = false;
}

static const TouchButton kQuitBtns[2] = {
    {  64, 176, 164, 52, "CANCEL", 0x00U, false, false },
    { 252, 176, 164, 52, "EXIT",   0x01U, true,  false }
};

static TouchButton g_scaledBtns[22]{};
static int         g_scaledBtnCount  = 0;
static uint8_t     g_scaledCacheMode = 0xFFU;
static uint8_t     g_scaledCacheScale= 0xFFU;

static void buildScaledNormalButtons(OverlayMode mode, uint8_t scalePct) {
    const int s = constrain(static_cast<int>(scalePct),
                            static_cast<int>(T2_BTN_SCALE_MIN_PCT),
                            static_cast<int>(T2_BTN_SCALE_MAX_PCT));
    auto scaleDim = [&](int base, int lo, int hi) -> int16_t {
        return static_cast<int16_t>(constrain((base * s + 50) / 100, lo, hi));
    };

    const int16_t lEdge = (s >= 120) ? 4 : 5;
    const int16_t rEdge = (s >= 120) ? 476 : 475;

    // Bottom SF1..SF4 bar: anchored flush to screen bottom = 320 (local y + h = T2_VIEW_H = 305), 20 px shorter
    const int16_t sfW = scaleDim(113, 88, 115);
    const int16_t sfH = static_cast<int16_t>(scaleDim(58, 45, 63) - 20);
    const int16_t sfY = static_cast<int16_t>(T2_VIEW_H - sfH);
    static constexpr int16_t kSfColBase[4] = { 5, 124, 243, 362 };
    auto appendSfBar = [&](int idx) -> int {
        static const char* const kSfLbl[4]  = { "SF1", "SF2", "SF3", "SF4" };
        static constexpr uint8_t kSfCode[4] = { 0x0AU, 0x06U, 0x07U, 0x08U };
        for (int i = 0; i < 4; i++) {
            const int16_t bx = static_cast<int16_t>(kSfColBase[i] + (113 - sfW) / 2);
            g_scaledBtns[idx++] = { bx, sfY, sfW, sfH, kSfLbl[i], kSfCode[i], false, false };
        }
        return idx;
    };

    int n = 0;
    if (mode == MODE_NAV) {
        // Left 4-row column (YES, NO, EXIT, HELP) clamped strictly above sfY - 3
        const int16_t lGap  = (s >= 115) ? 3 : 5;
        const int16_t lhMax = static_cast<int16_t>(max(38, ((sfY - 3) - 4 - 3 * lGap) / 4));
        const int16_t lw    = scaleDim(56, 45, 82);
        const int16_t lh    = scaleDim(54, 42, lhMax);
        static const char* const kLeftLbl[4]  = { "YES", "NO", "EXIT", "HELP" };
        static constexpr uint8_t kLeftCode[4] = { 0x0EU, 0x14U, 0x01U, 0x19U };
        for (int i = 0; i < 4; i++) {
            const int16_t by = static_cast<int16_t>(4 + i * (lh + lGap));
            g_scaledBtns[n++] = { lEdge, by, lw, lh, kLeftLbl[i], kLeftCode[i], (i == 2), false };
        }

        // Top-right OTHER toggle + 3x3 cross arrow pad clamped strictly above sfY - 3
        const int16_t otherW = scaleDim(52, 46, 78);
        const int16_t otherH = scaleDim(34, 28, 38);
        g_scaledBtns[n++] = { static_cast<int16_t>(rEdge - otherW), 4, otherW, otherH, "OTHER", KEY_V_TOGGLE, false, false };

        const int16_t aGap   = (s >= 115) ? 3 : 5;
        const int16_t ay0    = static_cast<int16_t>(4 + otherH + ((s >= 115) ? 3 : 4));
        const int16_t ahMax  = static_cast<int16_t>(max(40, ((sfY - 3) - ay0 - 2 * aGap) / 3));
        const int16_t aw     = scaleDim(52, 42, 71);
        const int16_t ah     = scaleDim(54, 42, min<int16_t>(60, ahMax));
        const int16_t ax2    = static_cast<int16_t>(rEdge - aw);
        const int16_t ax1    = static_cast<int16_t>(ax2 - aGap - aw);
        const int16_t ax0    = static_cast<int16_t>(ax1 - aGap - aw);
        const int16_t ay1    = static_cast<int16_t>(ay0 + ah + aGap);
        const int16_t ay2    = static_cast<int16_t>(ay1 + ah + aGap);

        g_scaledBtns[n++] = { ax1, ay0, aw, ah, "^",   0x09U,           false, true  };
        g_scaledBtns[n++] = { ax0, ay1, aw, ah, "<",   0x0BU,           false, false };
        g_scaledBtns[n++] = { ax1, ay1, aw, ah, "ENT", KEY_V_SMART_ENT, false, false };
        g_scaledBtns[n++] = { ax2, ay1, aw, ah, ">",   0x0DU,           false, false };
        g_scaledBtns[n++] = { ax1, ay2, aw, ah, "v",   0x0CU,           false, true  };
        n = appendSfBar(n);
    } else if (mode == MODE_OTHER) {
        // Left column: SETTINGS + SAS AUTH + single EXIT positioned on the left
        const int16_t setW  = scaleDim(78, 68, 104);
        const int16_t setH  = scaleDim(36, 30,  48);
        const int16_t sasW  = scaleDim(56, 48,  80);
        const int16_t sasH  = scaleDim(44, 38,  56);
        const int16_t exitY = static_cast<int16_t>(4 + setH + 6 + sasH + 6);
        const int16_t exitH = static_cast<int16_t>(min<int>(scaleDim(48, 38, 60), max(34, (sfY - 4) - exitY)));
        g_scaledBtns[n++] = { lEdge, 4, setW, setH, "SETTINGS", KEY_V_SETTINGS, false, false };
        g_scaledBtns[n++] = { lEdge, static_cast<int16_t>(4 + setH + 6), sasW, sasH, "SAS AUTH", KEY_V_SAS_AUTH, true, false };
        g_scaledBtns[n++] = { lEdge, exitY, sasW, exitH, "EXIT", KEY_V_EXIT_ICM2, true, false };

        // Rightmost utility column (HIDE top only) + 3x4 numeric keypad immediately left of it (zero duplicate EXIT)
        const int16_t utilW = scaleDim(46, 40, 62);
        const int16_t utilX = static_cast<int16_t>(rEdge - utilW);
        const int16_t hideH = scaleDim(36, 30, 46);

        const int16_t kGapX = (s >= 115) ? 3 : 2;
        const int16_t kGapY = (s >= 115) ? 3 : 4;
        const int16_t ky0   = static_cast<int16_t>((s <= 100) ? 20 : max(8, 20 - ((s - 100) * 12) / 35));
        const int16_t khMax = static_cast<int16_t>(max(36, ((sfY - 4) - ky0 - 3 * kGapY) / 4));
        const int16_t kw    = scaleDim(39, 32, 53);
        const int16_t kh    = scaleDim(48, 38, khMax);
        const int16_t kx2   = static_cast<int16_t>(utilX - kGapX - kw);
        const int16_t kx1   = static_cast<int16_t>(kx2 - kGapX - kw);
        const int16_t kx0   = static_cast<int16_t>(kx1 - kGapX - kw);
        const int16_t kx[3] = { kx0, kx1, kx2 };

        static const char* const kPadLbl[9] = {
            "1", "2", "3", "4", "5", "6", "7", "8", "9"
        };
        static constexpr uint8_t kPadCode[9] = {
            0x04U, 0x13U, 0x17U, 0x03U, 0x12U, 0x16U, 0x02U, 0x11U, 0x15U
        };
        for (int r = 0; r < 3; r++) {
            const int16_t by = static_cast<int16_t>(ky0 + r * (kh + kGapY));
            for (int c = 0; c < 3; c++) {
                const int k = r * 3 + c;
                g_scaledBtns[n++] = { kx[c], by, kw, kh, kPadLbl[k], kPadCode[k], false, false };
            }
        }
        const int16_t ky3   = static_cast<int16_t>(ky0 + 3 * (kh + kGapY));
        const int16_t zeroW = static_cast<int16_t>(kw * 2 + kGapX);
        g_scaledBtns[n++] = { kx[0], ky3, zeroW, kh, "0",    0x18U,           false, false };
        g_scaledBtns[n++] = { kx[2], ky3, kw,    kh, "ENT",  KEY_V_SMART_ENT, false, false };
        g_scaledBtns[n++] = { utilX, 4,   utilW, hideH, "HIDE", KEY_V_TOGGLE, false, false };
        n = appendSfBar(n);
    } else {
        const int16_t navW = scaleDim(52, 44, 76);
        const int16_t navH = scaleDim(38, 30, 50);
        g_scaledBtns[n++] = { static_cast<int16_t>(rEdge - navW), 4, navW, navH, "NAV", KEY_V_TOGGLE, false, false };
        n = appendSfBar(n);
    }

    g_scaledBtnCount   = n;
    g_scaledCacheMode  = static_cast<uint8_t>(mode);
    g_scaledCacheScale = scalePct;
}

static const TouchButton* activeButtons(int& count) {
    if (g_viewMode == T2_VMODE_TINY_TECH2) {
        if (overlay_mode == MODE_NAV) {
            count = static_cast<int>(sizeof(kNavBtns) / sizeof(kNavBtns[0]));
            return kNavBtns;
        }
        if (overlay_mode == MODE_OTHER) {
            count = static_cast<int>(sizeof(kOtherBtns) / sizeof(kOtherBtns[0]));
            return kOtherBtns;
        }
        count = static_cast<int>(sizeof(kHideBtns) / sizeof(kHideBtns[0]));
        return kHideBtns;
    }

    if (g_scaledCacheMode != static_cast<uint8_t>(overlay_mode) ||
        g_scaledCacheScale != g_overlayBtnScalePct) {
        buildScaledNormalButtons(overlay_mode, g_overlayBtnScalePct);
    }
    count = g_scaledBtnCount;
    return g_scaledBtns;
}

static bool isOnWelcomeSplash() {
    if (!sed.vram || !sed.display_on || sed.data_wr == 0U || (sed.overlay_mode & 0x04U) != 0U) {
        return false;
    }
    const uint32_t ap = (sed.ap > 0U) ? sed.ap : 40U;
    bool hasId    = false;
    bool hasEnter = false;
    char rowBuf[41]{};
    for (int r = 0; r < 30; r++) {
        const uint32_t base = sed.sad1 + static_cast<uint32_t>(r) * ap;
        int lastNonSpace = -1;
        for (int c = 0; c < 40; c++) {
            const uint8_t ch = sed.vram[(base + static_cast<uint32_t>(c)) & 0xFFFFU];
            const char outCh = (ch >= 0x20U && ch <= 0x7EU) ? static_cast<char>(ch) : ' ';
            rowBuf[c] = outCh;
            if (outCh != ' ') lastNonSpace = c;
        }
        rowBuf[lastNonSpace + 1] = '\0';
        if (lastNonSpace >= 0) {
            if (strstr(rowBuf, "148.") != nullptr ||
                strstr(rowBuf, "Software Version") != nullptr ||
                strstr(rowBuf, "North American Operations") != nullptr) {
                hasId = true;
            }
            if (strstr(rowBuf, "ENTER") != nullptr || strstr(rowBuf, "Enter") != nullptr) {
                hasEnter = true;
            }
        }
    }
    return hasId && hasEnter;
}

static inline uint16_t readGuestMenuIdx() {
    if (!t2_ram) return 0xFFFFU;
    return static_cast<uint16_t>((static_cast<uint16_t>(t2_ram[0x0CBCU]) << 8) | t2_ram[0x0CBDU]);
}

static uint8_t resolveTech2Key(uint8_t vcode) {
    if (vcode == KEY_V_SMART_ENT) {
        return isOnWelcomeSplash() ? 0x0EU : 0x10U;
    }
    return vcode;
}

static void drawTransparentButton(const TouchButton& b, bool pressed, bool opaqueFill = false) {
    if (!g_canvas) return;
    uint16_t* fb = static_cast<uint16_t*>(g_canvas->getBuffer());
    if (!fb) return;

    auto blendPx = [&](int px, int py, uint16_t fg, uint8_t alpha) {
        if (px < 0 || px >= T2_VIEW_W || py < 0 || py >= T2_VIEW_H) return;
        uint16_t& cell = fb[py * T2_VIEW_W + px];
        cell = bswap16(blend565(bswap16(cell), fg, alpha));
    };

    const uint16_t baseCol = b.amber ? BTN_BD_ALT_565 : BTN_BD_IDLE_565;

    // Rounded-corner tinted fill shared by idle, pressed and modal buttons
    auto fillBody = [&](uint16_t fillCol, uint8_t alpha) {
        const int x0 = max(0, static_cast<int>(b.x));
        const int y0 = max(0, static_cast<int>(b.y));
        const int x1 = min(T2_VIEW_W, static_cast<int>(b.x + b.w));
        const int y1 = min(T2_VIEW_H, static_cast<int>(b.y + b.h));
        for (int y = y0; y < y1; y++) {
            const int ry = y - b.y;
            int skip = 0;
            if (ry < 2 || ry >= b.h - 2) skip = 2;
            else if (ry < 4 || ry >= b.h - 4) skip = 1;
            const int rxStart = max(x0, b.x + skip);
            const int rxEnd   = min(x1, b.x + b.w - skip);
            uint16_t* row = fb + y * T2_VIEW_W;
            for (int x = rxStart; x < rxEnd; x++) {
                row[x] = bswap16(blend565(bswap16(row[x]), fillCol, alpha));
            }
        }
    };

    const uint8_t cfgAlpha = static_cast<uint8_t>((static_cast<uint32_t>(g_overlayAlphaPct) * 255U) / 100U);

    if (pressed || opaqueFill) {
        const uint8_t  alpha   = opaqueFill ? 210U : static_cast<uint8_t>(min<uint32_t>(240U, cfgAlpha + 60U));
        const uint16_t fillCol = pressed ? baseCol : BTN_FILL_IDLE_565;
        const uint16_t bdCol   = pressed ? BTN_BD_PRESS_565 : baseCol;

        fillBody(fillCol, alpha);

        g_canvas->drawRoundRect(b.x, b.y, b.w, b.h, 6, bdCol);
        if (pressed) {
            g_canvas->drawRoundRect(b.x + 1, b.y + 1, b.w - 2, b.h - 2, 5, bdCol);
        }
        g_canvas->setTextColor(pressed ? BTN_TXT_PRESS_565 : (b.amber ? BTN_BD_ALT_565 : BTN_TXT_IDLE_565));
    } else {
        const bool    hiddenToggle = (overlay_mode == MODE_HIDDEN) && (b.t2Code == KEY_V_TOGGLE);
        const uint8_t fillAlpha    = hiddenToggle ? static_cast<uint8_t>(cfgAlpha / 2U) : cfgAlpha;
        const uint8_t bdAlpha      = hiddenToggle ? static_cast<uint8_t>(min<uint32_t>(220U, fillAlpha + 55U))
                                                  : static_cast<uint8_t>(min<uint32_t>(245U, fillAlpha + 85U));
        fillBody(BTN_FILL_IDLE_565, fillAlpha);
        for (int rx = 2; rx <= b.w - 3; rx++) {
            blendPx(b.x + rx, b.y,            baseCol, bdAlpha);
            blendPx(b.x + rx, b.y + b.h - 1,  baseCol, bdAlpha);
        }
        blendPx(b.x + 1,       b.y + 1,       baseCol, bdAlpha);
        blendPx(b.x + b.w - 2, b.y + 1,       baseCol, bdAlpha);
        blendPx(b.x + 1,       b.y + b.h - 2, baseCol, bdAlpha);
        blendPx(b.x + b.w - 2, b.y + b.h - 2, baseCol, bdAlpha);
        for (int ry = 2; ry <= b.h - 3; ry++) {
            blendPx(b.x,           b.y + ry, baseCol, bdAlpha);
            blendPx(b.x + b.w - 1, b.y + ry, baseCol, bdAlpha);
        }
        g_canvas->setTextColor(b.amber ? BTN_BD_ALT_565 : BTN_TXT_IDLE_565);
    }

    g_canvas->setTextDatum(MC_DATUM);
    if (strcmp(b.label, "SAS AUTH") == 0) {
        g_canvas->drawString("SAS",  b.x + b.w / 2, b.y + b.h / 2 - 8, &fonts::Font2);
        g_canvas->drawString("AUTH", b.x + b.w / 2, b.y + b.h / 2 + 8, &fonts::Font2);
    } else if (g_viewMode == T2_VMODE_NORMAL && g_overlayBtnScalePct >= 120U &&
               b.label[0] != '\0' && b.label[1] == '\0') {
        g_canvas->drawString(b.label, b.x + b.w / 2, b.y + b.h / 2, &fonts::Font4);
    } else {
        g_canvas->drawString(b.label, b.x + b.w / 2, b.y + b.h / 2, &fonts::Font2);
    }
}

static void renderSed1335ToMono() {
    if (!g_t2Mono || !sed.vram || !sed.display_on || sed.data_wr == 0U) {
        if (g_t2Mono) memset(g_t2Mono, 0, 240U * 40U);
        return;
    }

    const uint8_t* vram    = sed.vram;
    const uint32_t sad1    = sed.sad1;
    const uint32_t sad2    = sed.sad2;
    const uint32_t ap      = (sed.ap > 0U) ? sed.ap : 40U;
    const uint8_t  fx      = (sed.fx >= 1U && sed.fx <= 8U) ? sed.fx : 8U;
    const uint8_t  fy      = (sed.fy >= 1U) ? sed.fy : 8U;
    const uint8_t  dmode   = sed.display_mode;
    const uint8_t  omode   = sed.overlay_mode;
    const bool     l1_on   = (dmode & 0x0CU) != 0U;
    const bool     l1_gfx  = (omode & 0x04U) != 0U;
    const bool     l2_on   = ((dmode & 0x30U) != 0U) && (sad2 != sad1);
    const bool     use_cg  = (sed.system_set & 1U) != 0U;
    const uint32_t cg_base = sed.cgram_addr;
    const uint32_t cg_str  = (fy <= 8U) ? 8U : 16U;
    const uint8_t  comb    = (l1_on && l2_on) ? (omode & 3U) : 0U;

    for (int y = 0; y < 240; y++) {
        uint8_t* dstRow        = g_t2Mono + y * 40;
        const uint32_t l1_base = l1_gfx ? (sad1 + static_cast<uint32_t>(y) * ap)
                                        : (sad1 + static_cast<uint32_t>(y / fy) * ap);
        const uint32_t l2_base = sad2 + static_cast<uint32_t>(y) * ap;
        const uint8_t  glyph_y = static_cast<uint8_t>(y % fy);

        if (__builtin_expect(fx == 8U, 1)) {
            for (int col = 0; col < 40; col++) {
                uint8_t b1 = 0U;
                if (l1_on) {
                    if (l1_gfx) {
                        b1 = vram[(l1_base + col) & 0xFFFFU];
                    } else {
                        const uint8_t c = vram[(l1_base + col) & 0xFFFFU];
                        if (use_cg) {
                            if (glyph_y < cg_str) b1 = vram[(cg_base + static_cast<uint32_t>(c) * cg_str + glyph_y) & 0xFFFFU];
                        } else if (glyph_y < 8U) {
                            b1 = get_font_row(c, glyph_y);
                        }
                    }
                }
                const uint8_t b2 = l2_on ? vram[(l2_base + col) & 0xFFFFU] : 0U;
                if (!l1_on || !l2_on) dstRow[col] = b1 | b2;
                else if (comb == 1U)   dstRow[col] = b1 ^ b2;
                else if (comb == 2U)   dstRow[col] = b1 & b2;
                else                   dstRow[col] = b1 | b2;
            }
        } else {
            for (int col = 0; col < 40; col++) {
                uint8_t outByte = 0U;
                for (int bit = 0; bit < 8; bit++) {
                    const int x = col * 8 + bit;
                    bool first = false;
                    if (l1_on) {
                        if (l1_gfx) {
                            first = ((vram[(l1_base + (x >> 3)) & 0xFFFFU] & (0x80U >> (x & 7))) != 0U);
                        } else {
                            const uint8_t c = vram[(l1_base + (x / fx)) & 0xFFFFU];
                            const uint8_t b = static_cast<uint8_t>(7U - (x % fx));
                            if (use_cg) {
                                if (glyph_y < cg_str) {
                                    first = ((vram[(cg_base + static_cast<uint32_t>(c) * cg_str + glyph_y) & 0xFFFFU] >> b) & 1U) != 0U;
                                }
                            } else if (glyph_y < 8U) {
                                first = ((get_font_row(c, glyph_y) >> b) & 1U) != 0U;
                            }
                        }
                    }
                    bool second = false;
                    if (l2_on) {
                        second = ((vram[(l2_base + (x >> 3)) & 0xFFFFU] & (0x80U >> (x & 7))) != 0U);
                    }
                    bool px = false;
                    if (!l1_on || !l2_on) px = first || second;
                    else if (comb == 1U)   px = first ^ second;
                    else if (comb == 2U)   px = first && second;
                    else                   px = first || second;
                    if (px) outByte |= static_cast<uint8_t>(0x80U >> bit);
                }
                dstRow[col] = outByte;
            }
        }
    }
}

static void renderScaledLcdToCanvas(bool monoAlreadyRendered = false) {
    if (!g_canvas) return;
    if (g_bootFailed) {
        g_canvas->fillScreen(0x0000U);
        g_canvas->drawRoundRect(16, 16, T2_VIEW_W - 32, T2_VIEW_H - 32, 8, 0xF800U);
        g_canvas->setTextDatum(MC_DATUM);
        g_canvas->setTextColor(0xF800U);
        g_canvas->drawString("ESP32 TECH 2 BOOT ERROR", T2_VIEW_W / 2, 54, &fonts::Font4);
        g_canvas->setTextColor(0xFFFFU);
        g_canvas->drawString(g_failMsg1, T2_VIEW_W / 2, 110, &fonts::Font2);
        g_canvas->drawString(g_failMsg2, T2_VIEW_W / 2, 138, &fonts::Font2);
        g_canvas->drawString("Expected: /tech2/eprom.bin & /tech2/Saab 148.bin", T2_VIEW_W / 2, 174, &fonts::Font2);
        g_canvas->fillRoundRect(110, 224, 260, 52, 8, 0x18E3U);
        g_canvas->drawRoundRect(110, 224, 260, 52, 8, 0xFD20U);
        g_canvas->setTextColor(0xFFFFU);
        g_canvas->drawString("EXIT TECH 2", T2_VIEW_W / 2, 250, &fonts::Font2);
        return;
    }

    if (sed.data_wr == 0U) {
        if (g_viewMode == T2_VMODE_TINY_TECH2) {
            g_canvas->fillScreen(0x0841U);
            g_canvas->fillRect(64, 44, 240, 180, T2_BG_565);
            g_canvas->drawRect(63, 43, 242, 182, 0x3B9FU);
            g_canvas->setTextDatum(MC_DATUM);
            g_canvas->setTextColor(T2_FG_565, T2_BG_565);
            g_canvas->drawString("BOOTING TECH 2...", 184, 120, &fonts::Font2);
        } else {
            g_canvas->fillScreen(T2_BG_565);
            g_canvas->setTextDatum(MC_DATUM);
            g_canvas->setTextColor(T2_FG_565, T2_BG_565);
            g_canvas->drawString("BOOTING TECH 2 EPROM...", T2_VIEW_W / 2, 128, &fonts::Font4);
        }
        char buf[64];
        snprintf(buf, sizeof(buf), "PC:%08lX | CANdi:%s",
                 static_cast<unsigned long>(dbg_pc),
                 g_candiLoaded ? "READY" : "OFF");
        g_canvas->drawString(buf, (g_viewMode == T2_VMODE_TINY_TECH2) ? 184 : (T2_VIEW_W / 2),
                             (g_viewMode == T2_VMODE_TINY_TECH2) ? 148 : 166, &fonts::Font2);
        return;
    }

    uint16_t* fb = static_cast<uint16_t*>(g_canvas->getBuffer());
    const uint16_t bgBe = g_mixLutBe[0];
    const uint16_t fgBe = g_mixLutBe[4];

    if (!sed.display_on) {
        const uint16_t fillBe = (g_viewMode == T2_VMODE_TINY_TECH2) ? bswap16(0x0841U) : bgBe;
        for (int i = 0; i < T2_VIEW_W * T2_VIEW_H; i++) fb[i] = fillBe;
        if (g_viewMode == T2_VMODE_TINY_TECH2) {
            for (int y = 44; y < 44 + 180; y++) {
                uint16_t* r = fb + y * T2_VIEW_W + 64;
                for (int x = 0; x < 240; x++) r[x] = bgBe;
            }
            g_canvas->drawRect(63, 43, 242, 182, 0x3B9FU);
        }
        return;
    }

    if (!monoAlreadyRendered) {
        renderSed1335ToMono();
    }

    if (g_viewMode == T2_VMODE_TINY_TECH2) {
        // TINY TECH2 mode: compact 240x180 (exact 3:4 of 320x240) framed at (64, 44) so surrounding keys stay 100% clear
        const uint16_t outerBe = bswap16(0x0841U);
        for (int i = 0; i < T2_VIEW_W * T2_VIEW_H; i++) fb[i] = outerBe;
        auto monoPx = [&](int sx, int sy) -> uint32_t {
            return (g_t2Mono[sy * 40 + (sx >> 3)] & (0x80U >> (sx & 7))) ? 1U : 0U;
        };
        constexpr int kTinyX0 = 64;
        constexpr int kTinyY0 = 44;
        for (int by = 0; by < 60; by++) {
            const int sy = by * 4;
            const int dy = kTinyY0 + by * 3;
            for (int bx = 0; bx < 80; bx++) {
                const int sx = bx * 4;
                const int dx = kTinyX0 + bx * 3;
                for (int oy = 0; oy < 3; oy++) {
                    const int sRowA = sy + oy;
                    const int sRowB = sy + oy + 1;
                    uint16_t* dst = fb + (dy + oy) * T2_VIEW_W + dx;
                    for (int ox = 0; ox < 3; ox++) {
                        const int sColA = sx + ox;
                        const int sColB = sx + ox + 1;
                        const uint32_t sum = monoPx(sColA, sRowA) + monoPx(sColB, sRowA) +
                                             monoPx(sColA, sRowB) + monoPx(sColB, sRowB);
                        dst[ox] = g_mixLutBe[sum]; // sum in 0..4 maps directly to 5-step ramp!
                    }
                }
            }
        }
        g_canvas->drawRect(kTinyX0 - 1, kTinyY0 - 1, 242, 182, 0x3B9FU);
        return;
    }

    // Fill top/bottom border margins (2 px top + 3 px bottom) with Tech 2 Blue
    for (int y = 0; y < T2_SCALED_LCD_Y0; y++) {
        uint16_t* row = fb + y * T2_VIEW_W;
        for (int x = 0; x < T2_VIEW_W; x++) row[x] = bgBe;
    }
    for (int y = T2_SCALED_LCD_Y0 + T2_SCALED_LCD_H; y < T2_VIEW_H; y++) {
        uint16_t* row = fb + y * T2_VIEW_W;
        for (int x = 0; x < T2_VIEW_W; x++) row[x] = bgBe;
    }

    // Crisp 3:2 X (320 -> 480) x 5:4 Y (240 -> 300) scaler
    auto expandRow = [&](int srcY, uint16_t* dstRow) {
        const uint8_t* srcBytes = g_t2Mono + srcY * 40;
        for (int g = 0; g < 40; g++) {
            const uint8_t b = srcBytes[g];
            uint16_t* p = dstRow + g * 12;
            if (b == 0x00U) {
                for (int k = 0; k < 12; k++) p[k] = bgBe;
            } else if (b == 0xFFU) {
                for (int k = 0; k < 12; k++) p[k] = fgBe;
            } else {
                const uint8_t px[8] = {
                    static_cast<uint8_t>((b >> 7) & 1U), static_cast<uint8_t>((b >> 6) & 1U),
                    static_cast<uint8_t>((b >> 5) & 1U), static_cast<uint8_t>((b >> 4) & 1U),
                    static_cast<uint8_t>((b >> 3) & 1U), static_cast<uint8_t>((b >> 2) & 1U),
                    static_cast<uint8_t>((b >> 1) & 1U), static_cast<uint8_t>( b       & 1U)
                };
                p[0]  = px[0] ? fgBe : bgBe;
                p[1]  = g_mixLutBe[(px[0] + px[1]) * 2];
                p[2]  = px[1] ? fgBe : bgBe;
                p[3]  = px[2] ? fgBe : bgBe;
                p[4]  = g_mixLutBe[(px[2] + px[3]) * 2];
                p[5]  = px[3] ? fgBe : bgBe;
                p[6]  = px[4] ? fgBe : bgBe;
                p[7]  = g_mixLutBe[(px[4] + px[5]) * 2];
                p[8]  = px[5] ? fgBe : bgBe;
                p[9]  = px[6] ? fgBe : bgBe;
                p[10] = g_mixLutBe[(px[6] + px[7]) * 2];
                p[11] = px[7] ? fgBe : bgBe;
            }
        }
    };

    for (int blk = 0; blk < 60; blk++) {
        const int sy = blk * 4;
        const int dy = T2_SCALED_LCD_Y0 + blk * 5;
        uint16_t* r0 = fb + (dy + 0) * T2_VIEW_W;
        uint16_t* r1 = fb + (dy + 1) * T2_VIEW_W;
        uint16_t* r2 = fb + (dy + 2) * T2_VIEW_W;
        uint16_t* r3 = fb + (dy + 3) * T2_VIEW_W;
        uint16_t* r4 = fb + (dy + 4) * T2_VIEW_W;
        expandRow(sy + 0, r0);
        expandRow(sy + 1, r1);
        expandRow(sy + 2, r3);
        expandRow(sy + 3, r4);
        // Middle row blends r1 & r3 where edges differ cleanly
        for (int x = 0; x < T2_VIEW_W; x++) {
            const uint16_t a = r1[x];
            const uint16_t b = r3[x];
            r2[x] = (a == b) ? a : bswap16(blend565(bswap16(a), bswap16(b), 128U));
        }
    }
}

static bool pauseTech2CpuForModal() {
    cpu_running = false;
    if (g_inCpuExecute && m68k_cycles_remaining() > 0) {
        m68k_end_timeslice();
    }
    for (int w = 0; w < 80 && !g_cpuPausedAck; w++) {
        delay(2);
    }
    return (!cpu_running && g_cpuPausedAck && !g_inCpuExecute);
}

static void closeTech2SettingsModalAndResume() {
    if (g_settingsNvsDirty) {
        saveTech2OverlayPrefsNvs();
    }
    g_settingsModalOpen   = false;
    g_sasSubMenuOpen      = false;
    g_sasVirginArmUntilMs = 0U;
    g_settingsWaitRel     = false;
    g_settingsSliderDrag  = 0U;
    if (g_io) {
        // Re-anchor wall-clock TPU timer so paused modal duration introduces zero timer jump
        g_io->tpuCountdown.hasWall = false;
    }
    if (!g_bootFailed) {
        cpu_running = true;
    }
    ui_dirty = true;
}

static bool tech2IsFlashAndBusIdle() {
    if (cpu_running || !g_cpuPausedAck || g_inCpuExecute) return false;
    if (cfi_status || cfi_erase_armed) return false;
    if (!g_io) return false;
    // Emulated PCMCIA 28F016 flash must be idle in READ_ARRAY (0xFF) mode (not mid-erase/program/status/ID)
    if (g_io->ssa.hasPending || g_io->ssa.hasProg || g_io->ssa.eraseArmed ||
        g_io->ssa.statusValid || g_io->ssa.idMode) {
        return false;
    }
    // No CANdi host UART / CAN TX multi-frame transfer mid-flight
    if (!g_io->t2Uart.receiveIdle()) return false;
    if (!g_io->candiPeriph.serial.input.empty() ||
        !g_io->candiPeriph.serial.events.empty() ||
        g_io->candiPeriph.serial.txBusy ||
        g_io->candiPeriph.serial.pendingBrk) {
        return false;
    }
    if (g_io->candiCan[0].hasPending || g_io->candiCan[2].hasPending) return false;
    bool txQueuesIdle = false;
    taskENTER_CRITICAL(&g_canMux);
    txQueuesIdle = (g_io->candiTxQ.count == 0U) && (g_io->candiAckQ.count == 0U);
    taskEXIT_CRITICAL(&g_canMux);
    return txQueuesIdle;
}

// Reloads 64 KB ssa_nvram from SD and invalidates every demand-paged PSRAM cache block
// overlapping physical UPPER_NVRAM..UPPER_NVRAM_END (1 MB Bank 15 / 0x0F, offset 0x0E0000..0x0EFFFF).
// Caller MUST hold Spi2Guard(true).
static void reloadAndInvalidateSsaPsramCacheNoLock() {
    const uint32_t pStart = SSA_SECTOR_OFFSET >> PAGE_SHIFT;
    const uint32_t pEnd   = (SSA_SECTOR_OFFSET + SSA_SECTOR_SIZE - 1UL) >> PAGE_SHIFT;
    g_mruCardPage = 0xFFFFFFFFUL;
    g_mruCardPtr  = nullptr;
    if (page_tags) {
        for (uint32_t s = 0U; s < MAX_CACHE_SLOTS; s++) {
            if (page_tags[s] >= pStart && page_tags[s] <= pEnd) {
                page_tags[s] = 0xFFFFU;
            }
        }
    }
    if (g_io) {
        g_io->ssa.hasPending  = false;
        g_io->ssa.hasProg     = false;
        g_io->ssa.eraseArmed  = false;
        g_io->ssa.statusValid = false;
        g_io->ssa.idMode      = false;
        g_io->ssa.status      = 0x80U;
        g_io->ssa.dirty       = false;
    }
    if (ssa_nvram && g_cardFile && g_cardLen >= (SSA_SECTOR_OFFSET + SSA_LEGACY_SIZE)) {
        const size_t readLen = min<size_t>(SSA_SECTOR_SIZE, static_cast<size_t>(g_cardLen - SSA_SECTOR_OFFSET));
        if (g_cardFile.seek(SSA_SECTOR_OFFSET)) {
            const size_t got = g_cardFile.read(ssa_nvram, readLen);
            if (got < SSA_SECTOR_SIZE) {
                memset(ssa_nvram + got, 0xFF, SSA_SECTOR_SIZE - got);
            }
        }
        g_cardFilePos = 0xFFFFFFFFUL;
    }
}

static void tech2RefreshSasPanelInfo(bool clearMsg = true) {
    if (clearMsg) {
        g_sasStatusMsg[0] = '\0';
    }
    // Commit any freshly written F6 seed from PSRAM ssa_nvram to SD before inspecting UPPER_NVRAM
    if (g_io && g_io->ssa.dirty && tech2IsFlashAndBusIdle()) {
        flushDirtyCardCache();
    }

    g_sasPanelInfo = SasCardInfo{};
    if (g_cardPath[0] == '\0') {
        snprintf(g_sasStatusMsg, sizeof(g_sasStatusMsg), "NO MOUNTED .BIN CARD");
        return;
    }

    snprintf(g_sasPanelInfo.cardPath, sizeof(g_sasPanelInfo.cardPath), "%s", g_cardPath);
    const char* slash = strrchr(g_cardPath, '/');
    snprintf(g_sasPanelInfo.cardName, sizeof(g_sasPanelInfo.cardName), "%.31s", slash ? (slash + 1) : g_cardPath);
    g_sasPanelInfo.fileSize = g_cardLen;

    sasInspectCardNoLock(g_sasPanelInfo, g_cardPath);
}

static void openTech2SettingsModal(bool openSasSubMenu) {
    pauseTech2CpuForModal();
    g_settingsModalOpen   = true;
    g_sasSubMenuOpen      = openSasSubMenu;
    g_sasVirginArmUntilMs = 0U;
    g_settingsWaitRel     = true;
    g_settingsSliderDrag  = 0U;
    held_btn_idx          = -1;
    flash_btn_idx         = -1;
    tech2RefreshSasPanelInfo(true);
    ui_dirty = true;
}

static void tech2ExecuteLiveSasHotPatch(bool virginize) {
    g_sasVirginArmUntilMs = 0U;

    // a) Preconditions: 68k paused, PCMCIA 28F016 in READ_ARRAY (0xFF), no CANdi transfer mid-flight
    if (!tech2IsFlashAndBusIdle()) {
        snprintf(g_sasStatusMsg, sizeof(g_sasStatusMsg), "WAIT: FLASH/BUS BUSY");
        ui_dirty = true;
        return;
    }
    if (g_cardPath[0] == '\0') {
        snprintf(g_sasStatusMsg, sizeof(g_sasStatusMsg), "NO MOUNTED .BIN CARD");
        ui_dirty = true;
        return;
    }

    // b) Flush any dirty PSRAM PCMCIA / ssa_nvram pages overlapping UPPER_NVRAM..UPPER_NVRAM_END FIRST
    flushDirtyCardCache();

    // c) Under Spi2Guard, preserve File seek offset, sync external /SECURITY/sec_vault.bin status
        SasCardInfo updatedInfo{};
    char opMsg[56] = "";
    bool opOk = false;
    {
        Spi2Guard guard(true);
        const uint32_t savedPos = g_cardFile ? static_cast<uint32_t>(g_cardFile.position()) : 0xFFFFFFFFUL;
        if (g_cardFile) {
            g_cardFile.flush();
            g_cardFile.close();
        }

        if (!virginize) {
            sasInspectCardNoLock(updatedInfo, g_cardPath);
            SecVaultStatus vst{};
            opOk = secVaultSyncFromTech2NoLock(vst, g_cardPath);
            snprintf(opMsg, sizeof(opMsg), "%s", vst.bannerTitle[0] ? vst.bannerTitle : "AUTHORIZE VIA TIS FIRST");
        } else {
            opOk = sasRemoveAccessNoLock(updatedInfo, opMsg, sizeof(opMsg), g_cardPath);
        }

        g_cardFile = SD.open(g_cardPath, "r+");
        if (g_cardFile) {
            g_cardLen = static_cast<uint32_t>(g_cardFile.size());
        }

        // d) CRITICAL PSRAM CACHE INVALIDATION: reload ssa_nvram + evict all UPPER_NVRAM..UPPER_NVRAM_END pages
        reloadAndInvalidateSsaPsramCacheNoLock();

        // Cleanly restore g_cardFile seek offset after cache sync
        if (g_cardFile && savedPos != 0xFFFFFFFFUL && savedPos < g_cardLen && g_cardFile.seek(savedPos)) {
            g_cardFilePos = savedPos;
        } else {
            g_cardFilePos = 0xFFFFFFFFUL;
        }
    }

    g_sasPanelInfo = updatedInfo;
    snprintf(g_sasStatusMsg, sizeof(g_sasStatusMsg), "%s", opMsg[0] ? opMsg : (opOk ? "SAS UPDATED" : "SAS PATCH FAILED"));

    if (!virginize && opOk && updatedInfo.status == SasCardStatus::POST_AUTH && updatedInfo.seedsPending == 0U) {
        char toast2[48];
        snprintf(toast2, sizeof(toast2), "VIN %s  SEEDS:%u",
                 updatedInfo.vin, static_cast<unsigned>(updatedInfo.seedsSolved));
        tech2ShowToast("SECURITY ACCESS: ACTIVE", toast2, 4500UL);
        Serial.printf("[T2 SAS] LIVE HOT-PATCH -> SECURITY ACCESS: ACTIVE | VIN=%s CODES=%s/%s SEEDS=%u\n",
                      updatedInfo.vin, updatedInfo.code1, updatedInfo.code2,
                      static_cast<unsigned>(updatedInfo.seedsSolved));
    } else if (virginize && opOk) {
        tech2ShowToast("SECURITY ACCESS: NONE", "SEC_VAULT.BIN CLEARED", 3500UL);
        Serial.println("[T2 SAS] LIVE HOT-PATCH -> CLEARED SEC_VAULT.BIN");
    } else {
        Serial.printf("[T2 SAS] LIVE HOT-PATCH RESULT: ok=%d msg=%s\n", opOk ? 1 : 0, g_sasStatusMsg);
    }
    ui_dirty = true;
}

static void drawSettingsModal() {
    if (!g_canvas) return;
    uint16_t* fb = static_cast<uint16_t*>(g_canvas->getBuffer());
    constexpr int kMx = 62;
    constexpr int kMy = 6;
    constexpr int kMw = 356;
    constexpr int kMh = 228; // Ends at y=234, keeping bottom SF1-SF4 bar (y>=237) live-visible!
    if (fb) {
        for (int y = kMy; y < kMy + kMh; y++) {
            uint16_t* row = fb + y * T2_VIEW_W;
            for (int x = kMx; x < kMx + kMw; x++) {
                row[x] = bswap16(blend565(bswap16(row[x]), 0x0841U, 228U));
            }
        }
    }
    g_canvas->drawRoundRect(kMx, kMy, kMw, kMh, 8, BTN_BD_IDLE_565);
    g_canvas->drawRoundRect(kMx + 1, kMy + 1, kMw - 2, kMh - 2, 7, BTN_BD_IDLE_565);
    g_canvas->setTextDatum(MC_DATUM);

    if (g_sasSubMenuOpen) {
        // ---- In-Overlay Live SAS AUTH Panel (Zero Reboot) ----
        g_canvas->fillRoundRect(72, 12, 78, 26, 5, 0x10A2U);
        g_canvas->drawRoundRect(72, 12, 78, 26, 5, BTN_BD_IDLE_565);
        g_canvas->setTextColor(0xFFFFU);
        g_canvas->drawString("< BACK", 111, 25, &fonts::Font2);

        g_canvas->setTextColor(0xFFFFU);
        g_canvas->drawString("SECURITY VAULT STATUS", 282, 25, &fonts::Font2);

        // Mounted .bin filename & 32 MB validation badge
        g_canvas->fillRoundRect(72, 43, 336, 28, 5, 0x0861U);
        g_canvas->drawRoundRect(72, 43, 336, 28, 5, 0x39E7U);
        char nameDisp[24];
        snprintf(nameDisp, sizeof(nameDisp), "%.21s", g_sasPanelInfo.cardName[0] ? g_sasPanelInfo.cardName : "NO CARD");
        g_canvas->setTextDatum(ML_DATUM);
        g_canvas->setTextColor(0xE7FFU);
        g_canvas->drawString(nameDisp, 80, 57, &fonts::Font2);
        g_canvas->setTextDatum(MC_DATUM);

        const bool size32Ok = sasCardSizeOk(g_sasPanelInfo);
        const uint16_t szCol = (g_sasPanelInfo.fileSize == 0U) ? 0xF800U : (size32Ok ? 0x07E0U : 0xFD20U);
        char szTxt[16];
        if (g_sasPanelInfo.fileSize == 0U) {
            snprintf(szTxt, sizeof(szTxt), "NO .BIN");
        } else if (size32Ok) {
            snprintf(szTxt, sizeof(szTxt), "32 MB OK");
        } else {
            snprintf(szTxt, sizeof(szTxt), "%luMB CHK",
                     static_cast<unsigned long>(g_sasPanelInfo.fileSize / (1024UL * 1024UL)));
        }
        g_canvas->fillRoundRect(308, 47, 94, 20, 4, 0x0841U);
        g_canvas->drawRoundRect(308, 47, 94, 20, 4, szCol);
        g_canvas->setTextColor(szCol);
        g_canvas->drawString(szTxt, 355, 57, &fonts::Font2);

        // Live UPPER_NVRAM Status + Captured VIN Card
        const bool isHollow      = g_sasPanelInfo.hollowNoSeeds;
        const bool isSeedPending = !isHollow && (g_sasPanelInfo.seedsTotal > 0U) &&
                                   ((g_sasPanelInfo.status == SasCardStatus::PRE_AUTH) ||
                                    (g_sasPanelInfo.seedsPending > 0U));
        const bool isSasActive   = !isHollow && !isSeedPending &&
                                   (g_sasPanelInfo.status == SasCardStatus::POST_AUTH) &&
                                   (g_sasPanelInfo.seedsTotal > 0U);
        const char* stLine = isSasActive   ? "SECURITY ACCESS: ACTIVE"
                           : isSeedPending ? "PRE_AUTH: SEEDS READY"
                           : isHollow      ? "AUTHORIZE VIA TIS"
                                           : "INIT_AUTH: RUN TECH2 ON CAR";
        const uint16_t stCol = isSasActive ? 0x07E0U : (isSeedPending ? 0xFD20U : (isHollow ? 0xF800U : 0xCE79U));

        g_canvas->fillRoundRect(72, 76, 336, 80, 6, 0x0000U);
        g_canvas->drawRoundRect(72, 76, 336, 80, 6, stCol);
        g_canvas->setTextColor(stCol);
        g_canvas->drawString(stLine, 240, 93, &fonts::Font2);

        char vinLine[36];
        const bool hasVin = g_sasPanelInfo.vin[0] != '\0' && strcmp(g_sasPanelInfo.vin, "NONE") != 0;
        if (hasVin) {
            snprintf(vinLine, sizeof(vinLine), "VIN: %s", g_sasPanelInfo.vin);
        } else {
            snprintf(vinLine, sizeof(vinLine), "VIN: -- (NONE CAPTURED)");
        }
        g_canvas->setTextColor(hasVin ? 0xFFFFU : 0x9CF3U);
        g_canvas->drawString(vinLine, 240, 117, &fonts::Font2);

        char subLine[58];
        if (g_sasStatusMsg[0] != '\0') {
            snprintf(subLine, sizeof(subLine), "%s", g_sasStatusMsg);
        } else {
            snprintf(subLine, sizeof(subLine), "SHOTS:%u/16  CODES:%s/%s  SEEDS:%u/%u",
                     static_cast<unsigned>(g_sasPanelInfo.freeShotsLeft),
                     g_sasPanelInfo.code1, g_sasPanelInfo.code2,
                     static_cast<unsigned>(g_sasPanelInfo.seedsSolved),
                     static_cast<unsigned>(g_sasPanelInfo.seedsTotal));
        }
        g_canvas->setTextColor(0xAD55U);
        g_canvas->drawString(subLine, 240, 141, &fonts::Font0);

        // [ APPLY SAS ] (enabled when PRE_AUTH/POST_AUTH seeds exist; dimmed on INIT_AUTH / 0-seed card) and 2-tap [ VIRGINIZE ]
        g_canvas->fillRoundRect(72, 162, 162, 34, 6, isSasActive ? 0x0A24U : 0x18E3U);
        g_canvas->drawRoundRect(72, 162, 162, 34, 6, isSasActive ? 0x07E0U : 0x52AAU);
        g_canvas->setTextColor(isSasActive ? 0xFFFFU : 0x9CF3U);
        g_canvas->drawString(isSasActive ? "SYNC VAULT" : "TIS AUTH REQ", 153, 179, &fonts::Font2);

        const bool virginArmed = (g_sasVirginArmUntilMs != 0U) &&
                                 (static_cast<int32_t>(g_sasVirginArmUntilMs - millis()) > 0);
        g_canvas->fillRoundRect(246, 162, 162, 34, 6, virginArmed ? 0x4800U : 0x18E3U);
        g_canvas->drawRoundRect(246, 162, 162, 34, 6, virginArmed ? 0xF800U : BTN_BD_ALT_565);
        g_canvas->setTextColor(virginArmed ? 0xFFE0U : 0xFFFFU);
        g_canvas->drawString(virginArmed ? "CONFIRM VIRGIN" : "VIRGINIZE", 327, 179, &fonts::Font2);

        // Quick 1-tap close & resume Tech 2 button
        g_canvas->fillRoundRect(72, 201, 336, 27, 6, 0x10A2U);
        g_canvas->drawRoundRect(72, 201, 336, 27, 6, BTN_BD_IDLE_565);
        g_canvas->setTextColor(0xFFFFU);
        g_canvas->drawString("DONE (RESUME TECH 2)", 240, 214, &fonts::Font2);
        return;
    }

    // ---- Main OVERLAY SETTINGS Modal ----
    g_canvas->setTextColor(0xFFFFU);
    g_canvas->drawString("OVERLAY SETTINGS", 240, 17, &fonts::Font2);

    // 1. Layout Mode: strictly NORMAL vs TINY TECH2
    static const char* const kModeNames[2] = { "NORMAL", "TINY TECH2" };
    for (int i = 0; i < 2; i++) {
        const int bx   = (i == 0) ? 76 : 246;
        const int by   = 30;
        const int bw   = 158;
        const int bh   = 24;
        const bool sel = (static_cast<int>(g_viewMode) == i);
        g_canvas->fillRoundRect(bx, by, bw, bh, 5, sel ? 0x1485U : 0x10A2U);
        g_canvas->drawRoundRect(bx, by, bw, bh, 5, sel ? 0xFFFFU : BTN_BD_IDLE_565);
        g_canvas->setTextColor(sel ? 0xFFFFU : 0xCE79U);
        g_canvas->drawString(kModeNames[i], bx + bw / 2, by + bh / 2, &fonts::Font2);
    }

    auto drawSliderRow = [&](int yCap, int yCtrl, const char* capTxt, int val, int lo, int hi,
                             uint16_t fillCol, bool enabled) {
        g_canvas->setTextColor(enabled ? 0xCE79U : 0x52AAU);
        g_canvas->drawString(capTxt, 240, yCap, &fonts::Font0);

        const uint16_t btnBg = enabled ? 0x10A2U : 0x0841U;
        const uint16_t btnBd = enabled ? BTN_BD_IDLE_565 : 0x3186U;
        const uint16_t txtCl = enabled ? 0xFFFFU : 0x4A69U;

        g_canvas->fillRoundRect(76,  yCtrl, 38, 24, 5, btnBg);
        g_canvas->drawRoundRect(76,  yCtrl, 38, 24, 5, btnBd);
        g_canvas->setTextColor(txtCl);
        g_canvas->drawString("-", 95, yCtrl + 12, &fonts::Font2);

        g_canvas->fillRoundRect(122, yCtrl + 2, 236, 20, 5, 0x0000U);
        g_canvas->drawRoundRect(122, yCtrl + 2, 236, 20, 5, enabled ? 0x4A69U : 0x2945U);
        const int span  = max(1, hi - lo);
        const int fillW = ((constrain(val, lo, hi) - lo) * 230) / span;
        if (fillW > 0) {
            g_canvas->fillRoundRect(125, yCtrl + 5, fillW, 14, 3, enabled ? fillCol : 0x3186U);
        }

        g_canvas->fillRoundRect(366, yCtrl, 38, 24, 5, btnBg);
        g_canvas->drawRoundRect(366, yCtrl, 38, 24, 5, btnBd);
        g_canvas->setTextColor(txtCl);
        g_canvas->drawString("+", 385, yCtrl + 12, &fonts::Font2);
    };

    // 2. BUTTON SIZE slider (80% .. 135% in NORMAL; visually dimmed & disabled in TINY TECH2)
    const bool sizeEnabled = (g_viewMode == T2_VMODE_NORMAL);
    char szCap[48];
    if (sizeEnabled) {
        const char* szTag = (g_overlayBtnScalePct <= 88U) ? "SMALL"
                          : (g_overlayBtnScalePct >= 120U) ? "LARGE" : "MEDIUM";
        snprintf(szCap, sizeof(szCap), "BUTTON SIZE: %s (%u%%)",
                 szTag, static_cast<unsigned>(g_overlayBtnScalePct));
    } else {
        snprintf(szCap, sizeof(szCap), "BUTTON SIZE: DISABLED IN TINY TECH2");
    }
    drawSliderRow(63, 71, szCap,
                  static_cast<int>(g_overlayBtnScalePct),
                  static_cast<int>(T2_BTN_SCALE_MIN_PCT),
                  static_cast<int>(T2_BTN_SCALE_MAX_PCT),
                  BTN_BD_IDLE_565, sizeEnabled);

    // 3. Live TRANSPARENCY / OPACITY slider (10% .. 95%)
    char opCap[48];
    snprintf(opCap, sizeof(opCap), "TRANSPARENCY / OPACITY: %u%% (LIVE)",
             static_cast<unsigned>(g_overlayAlphaPct));
    drawSliderRow(106, 114, opCap, static_cast<int>(g_overlayAlphaPct), 10, 95, BTN_BD_IDLE_565, true);

    // 4. Live BRIGHTNESS slider (5% .. 100%, perceptual gamma LEDC PWM)
    char brCap[48];
    snprintf(brCap, sizeof(brCap), "BRIGHTNESS: %u%% (LIVE)",
             static_cast<unsigned>(g_overlayBrtPct));
    drawSliderRow(149, 157, brCap,
                  static_cast<int>(g_overlayBrtPct),
                  static_cast<int>(T2_BRT_MIN_PCT),
                  static_cast<int>(T2_BRT_MAX_PCT),
                  0xFD20U, true);

    // 5. Bottom action buttons: [ SAS AUTH ] + [ DONE ]
    const bool sasAct = (g_sasPanelInfo.status == SasCardStatus::POST_AUTH) && (g_sasPanelInfo.seedsPending == 0U);
    g_canvas->fillRoundRect(76, 192, 158, 34, 6, sasAct ? 0x09E3U : 0x18E3U);
    g_canvas->drawRoundRect(76, 192, 158, 34, 6, sasAct ? 0x07E0U : BTN_BD_ALT_565);
    g_canvas->setTextColor(0xFFFFU);
    g_canvas->drawString("SAS AUTH", 155, 209, &fonts::Font2);

    g_canvas->fillRoundRect(246, 192, 158, 34, 6, 0x18E3U);
    g_canvas->drawRoundRect(246, 192, 158, 34, 6, BTN_BD_IDLE_565);
    g_canvas->setTextColor(0xFFFFU);
    g_canvas->drawString("DONE", 325, 209, &fonts::Font2);
}

static void drawQuitModal() {
    if (!g_canvas) return;
    uint16_t* fb = static_cast<uint16_t*>(g_canvas->getBuffer());
    if (fb) {
        // Dim underlying Tech 2 view gently while keeping modal crisp
        for (int y = 52; y < 248; y++) {
            uint16_t* row = fb + y * T2_VIEW_W;
            for (int x = 36; x < T2_VIEW_W - 36; x++) {
                row[x] = bswap16(blend565(bswap16(row[x]), 0x0841U, 215U));
            }
        }
    }
    g_canvas->drawRoundRect(36, 52, T2_VIEW_W - 72, 196, 10, BTN_BD_ALT_565);
    g_canvas->drawRoundRect(37, 53, T2_VIEW_W - 74, 194,  9, BTN_BD_ALT_565);
    g_canvas->setTextDatum(MC_DATUM);
    g_canvas->setTextColor(0xFFFFU);
    g_canvas->drawString("Are you sure you want to exit?", T2_VIEW_W / 2, 100, &fonts::Font4);
    for (int i = 0; i < 2; i++) {
        drawTransparentButton(kQuitBtns[i], (g_quitHeldBtn == i), true);
    }
}

static void checkSplashAndDumpLcd() {
    if (!sed.vram || !sed.display_on || sed.data_wr == 0U) return;
    static uint32_t s_lastHash = 0U;
    const uint32_t ap = (sed.ap > 0U) ? sed.ap : 40U;
    const bool l1Gfx = (sed.overlay_mode & 0x04U) != 0U;
    if (l1Gfx) return;

    char lines[30][41]{};
    uint32_t selMask = 0U;
    uint32_t h = 2166136261UL;
    bool anyText = false;
    bool hasEnter = false;
    bool hasVersion = false;
    bool hasNavErr = false;
    const uint8_t fy = (sed.fy >= 1U) ? sed.fy : 8U;
    const bool xorActive = ((sed.display_mode & 0x30U) != 0U) &&
                           ((sed.overlay_mode & 0x03U) == 1U) &&
                           (sed.sad2 != sed.sad1);

    for (int r = 0; r < 30; r++) {
        const uint32_t base = sed.sad1 + static_cast<uint32_t>(r) * ap;
        int lastNonSpace = -1;
        for (int c = 0; c < 40; c++) {
            const uint8_t ch = sed.vram[(base + static_cast<uint32_t>(c)) & 0xFFFFU];
            const char outCh = (ch >= 0x20U && ch <= 0x7EU) ? static_cast<char>(ch) : ' ';
            lines[r][c] = outCh;
            if (outCh != ' ') lastNonSpace = c;
            h = (h ^ static_cast<uint8_t>(outCh)) * 16777619UL;
        }
        lines[r][lastNonSpace + 1] = '\0';
        if (xorActive) {
            const int midY = r * static_cast<int>(fy) + static_cast<int>(fy / 2U);
            if (midY >= 0 && midY < 240) {
                const uint32_t l2Base = sed.sad2 + static_cast<uint32_t>(midY) * ap;
                uint8_t solidCols = 0U;
                for (int c = 1; c < 39; c++) {
                    if (sed.vram[(l2Base + static_cast<uint32_t>(c)) & 0xFFFFU] != 0U) {
                        solidCols++;
                    }
                }
                if (solidCols >= 24U) {
                    selMask |= (1UL << r);
                }
            }
        }
        if (lastNonSpace >= 0) {
            anyText = true;
            if (strstr(lines[r], "ENTER") != nullptr || strstr(lines[r], "Enter") != nullptr) {
                hasEnter = true;
            }
            if (strstr(lines[r], "148.") != nullptr || strstr(lines[r], "Software Version") != nullptr ||
                strstr(lines[r], "SAAB") != nullptr || strstr(lines[r], "Saab") != nullptr) {
                hasVersion = true;
            }
            if (strstr(lines[r], "Nav task") != nullptr || strstr(lines[r], "ADDRESS ERROR") != nullptr) {
                hasNavErr = true;
            }
        }
    }
    h = (h ^ selMask) * 16777619UL;

    if (!g_bootSplashReached && (hasEnter || (hasVersion && card_keymap_active()))) {
        g_bootSplashReached = true;
        Serial.println("[T2] Welcome screen reached -> enabling full CANdi scheduler");
    }

    if (anyText && h != s_lastHash) {
        s_lastHash = h;
        Serial.println("--- SED1335 SCREEN TEXT ---");
        for (int r = 0; r < 30; r++) {
            const bool isSel = (selMask & (1UL << r)) != 0U;
            if (lines[r][0] != '\0' || isSel) {
                Serial.printf("  [%02d]%c %s\n", r, isSel ? '>' : ' ', lines[r]);
            }
        }
        if (hasNavErr) {
            Serial.println("[T2 WARN] Diagnostic error detected on Tech 2 screen!");
        }
    }
}

uint32_t g_sasBannerUntilMs = 0U;
uint16_t g_sasBannerColor   = 0x07E0U;
char     g_sasBannerLine1[64] = "";
char     g_sasBannerLine2[64] = "";

static void renderFrame(bool monoAlreadyRendered = false) {
    if (!g_canvas) return;
    renderScaledLcdToCanvas(monoAlreadyRendered);

    if (!g_bootFailed) {
        if (overlay_mode == MODE_NAV && !g_quitModalOpen && !g_settingsModalOpen) {
            // Subtle right-edge live dual-C6 link badge (clear of compact arrow pad & bottom SF1-SF4 bar)
            char linkTxt[28];
            snprintf(linkTxt, sizeof(linkTxt), "C2:%s",
                     c2_link_ok ? "OK" : "--");
            g_canvas->setTextDatum(MC_DATUM);
            g_canvas->setTextColor(0x9EF0U);
            g_canvas->drawString(linkTxt, 449, 54, &fonts::Font2);
            snprintf(linkTxt, sizeof(linkTxt), "C1:%s",
                     c1_link_ok ? "OK" : "--");
            g_canvas->drawString(linkTxt, 449, 70, &fonts::Font2);
        }

        if (!g_quitModalOpen) {
            int count = 0;
            const TouchButton* list = activeButtons(count);
            const bool flashActive  = (flash_btn_idx >= 0) && (static_cast<int32_t>(flash_until_ms - millis()) > 0);
            for (int i = 0; i < count; i++) {
                const bool pressed = !g_settingsModalOpen && ((i == held_btn_idx) || (flashActive && i == flash_btn_idx));
                drawTransparentButton(list[i], pressed);
            }
            if (g_settingsModalOpen) {
                drawSettingsModal();
            }

            if (g_exitHoldMs > 0U) {
                const uint32_t clamped = min<uint32_t>(g_exitHoldMs, EXIT_HOLD_MODAL_MS);
                const int barX = 128;
                const int barY = 6;
                const int barW = 224;
                const int barH = 18;
                const int fillW = static_cast<int>((static_cast<uint64_t>(clamped) * (barW - 4)) / EXIT_HOLD_MODAL_MS);
                g_canvas->fillRoundRect(barX, barY, barW, barH, 4, 0x0841U);
                g_canvas->drawRoundRect(barX, barY, barW, barH, 4, BTN_BD_ALT_565);
                if (fillW > 0) {
                    g_canvas->fillRoundRect(barX + 2, barY + 2, fillW, barH - 4, 3, BTN_BD_ALT_565);
                }
                g_canvas->setTextDatum(MC_DATUM);
                g_canvas->setTextColor(0xFFFFU);
                g_canvas->drawString("HOLD TO EXIT", barX + barW / 2, barY + barH / 2, &fonts::Font2);
            }
            if (g_sasBannerUntilMs != 0U && static_cast<int32_t>(g_sasBannerUntilMs - millis()) > 0) {
                const int w1    = g_canvas->textWidth(g_sasBannerLine1, &fonts::Font2);
                const int w2    = g_canvas->textWidth(g_sasBannerLine2, &fonts::Font2);
                const int needW = max(w1, w2) + 24;
                const int boxW  = (needW > 240) ? min(T2_VIEW_W - 12, needW) : 240;
                const int boxX  = (needW > 240) ? ((T2_VIEW_W - boxW) / 2) : 66;
                const int midX  = boxX + (boxW / 2);
                g_canvas->fillRoundRect(boxX, 8, boxW, 44, 6, 0x0841U);
                g_canvas->drawRoundRect(boxX, 8, boxW, 44, 6, g_sasBannerColor);
                if (needW > 240) {
                    g_canvas->drawRoundRect(boxX + 1, 9, boxW - 2, 42, 5, g_sasBannerColor);
                }
                g_canvas->setTextDatum(MC_DATUM);
                g_canvas->setTextColor(g_sasBannerColor);
                g_canvas->drawString(g_sasBannerLine1, midX, 20, &fonts::Font2);
                g_canvas->setTextColor(0xFFFFU);
                g_canvas->drawString(g_sasBannerLine2, midX, 39, &fonts::Font2);
            } else if (g_sasBannerUntilMs != 0U) {
                g_sasBannerUntilMs = 0U;
            }
        } else {
            drawQuitModal();
        }
    }

    if (g_prevMono && g_t2Mono) {
        memcpy(g_prevMono, g_t2Mono, 240U * 40U);
        g_lcdFrameValid = !g_bootFailed && sed.display_on && (sed.data_wr > 0U);
    }
    g_prevLinkC2Ok     = c2_link_ok;
    g_prevLinkC1Ok     = c1_link_ok;
    g_prevOverlay      = static_cast<uint8_t>(overlay_mode);
    g_prevQuitOpen     = g_quitModalOpen;
    g_prevSettingsOpen = g_settingsModalOpen;
    g_prevSasOpen      = g_sasSubMenuOpen;
    g_prevAlphaPct     = g_overlayAlphaPct;
    g_prevBtnScale     = g_overlayBtnScalePct;
    g_prevBrtPct       = g_overlayBrtPct;
    g_prevViewMode     = static_cast<uint8_t>(g_viewMode);
    g_displayHw.pushSwappedRows(static_cast<const lgfx::swap565_t*>(g_canvas->getBuffer()),
                                TOP_CROP_PIXELS, T2_VIEW_H);
}

static void sendTech2ModemHeartbeat(uint32_t nowMs, bool active) {
    if (!g_t2Router) return;
    IcmHeartbeatPayload hb{};
    hb.uptime_ms    = nowMs;
    hb.status_flags = ICM_HB_FLG_BUS_OK | ICM_HB_FLG_PEER_OK |
                      (active ? (ICM_HB_FLG_STREAM_PBUS | ICM_HB_FLG_STREAM_IBUS | ICM_HB_FLG_FLASH_SAFE) : 0U);
    g_t2Router->send(ICM_NODE_BROADCAST, ICM_MSG_HEARTBEAT, ICM_FLAG_HIGH_PRIO, &hb, sizeof(hb));
    g_t2Router->serviceTx();
}

static void exitTech2ToIcm2() {
    if (g_settingsNvsDirty) {
        saveTech2OverlayPrefsNvs();
    }
    // 1. Dismiss the confirmation dialog cleanly (no status text): redraw the plain Tech 2 view.
    g_quitModalOpen     = false;
    g_settingsModalOpen = false;
    g_sasSubMenuOpen    = false;
    if (g_canvas) {
        renderFrame(false);
    }
    // 2. Save SSA NVRAM / card cache with the screen untouched, then silent transition + reboot.
    cpu_running = false;
    for (int w = 0; w < 40 && !g_cpuPausedAck; w++) delay(2);
    sendTech2ModemHeartbeat(millis(), false);
    flushDirtyCardCache();
    {
        Spi2Guard guard(true);
        if (g_cardFile) g_cardFile.close();
    }
    icmHandoffPrepareVisual(icmHandoffTransitionStyle(),
                            tech2BrtPctToPwm(g_overlayBrtPct),
                            icmHandoffAccentRgb());
    delay(450);
    const uint32_t nowExit = millis();
    const bool liveIbusRecent = (g_t2LastIbusExtRxMs != 0U) && (icm_elapsed_ms(nowExit, g_t2LastIbusExtRxMs) <= 8000UL);
    const bool liveCarAwake   = (g_t2PowerMode != ICM_PWR_SLEEP_OFF) || (g_t2Ign060Word != 0U) || liveIbusRecent;
    icmExitToIcm67WithPower(liveCarAwake, g_t2PowerMode);
}

// =============================================================================
// Tech2Win Stripped KC_PSOSCODE Auto-Detect, In-Place Repair & Post-Reboot Toast
// =============================================================================
static constexpr uint32_t TECH2_PSOS_RTC_MAGIC = 0x54325053UL; // 'T2PS'
static constexpr uint32_t TECH2_PSOS_RTC_SALT  = 0x9E3779B9UL;

// Trivial POD in RTC Slow SRAM (zero static internal DRAM; no C++ init wipe on esp_restart)
struct Tech2PsosRtcState {
    uint32_t magic;
    uint32_t loopGuard;
    uint32_t postToast;
    uint32_t xorChecksum;
};
static RTC_NOINIT_ATTR Tech2PsosRtcState g_t2PsosRtc;

static inline bool psosRtcIsValid() {
    if (esp_reset_reason() != ESP_RST_SW) return false;
    if (g_t2PsosRtc.magic != TECH2_PSOS_RTC_MAGIC) return false;
    const uint32_t expected = g_t2PsosRtc.magic ^ g_t2PsosRtc.loopGuard ^
                              g_t2PsosRtc.postToast ^ TECH2_PSOS_RTC_SALT;
    return (g_t2PsosRtc.xorChecksum == expected);
}

static inline void psosRtcWrite(uint32_t loopGuard, uint32_t postToast) {
    g_t2PsosRtc.magic       = TECH2_PSOS_RTC_MAGIC;
    g_t2PsosRtc.loopGuard   = loopGuard;
    g_t2PsosRtc.postToast   = postToast;
    g_t2PsosRtc.xorChecksum = TECH2_PSOS_RTC_MAGIC ^ loopGuard ^ postToast ^ TECH2_PSOS_RTC_SALT;
}

static uint32_t psosCrc32Update(uint32_t crcIn, const uint8_t* data, size_t len) {
    uint32_t crc = ~crcIn;
    for (size_t i = 0U; i < len; i++) {
        crc ^= data[i];
        for (uint8_t b = 0U; b < 8U; b++) {
            crc = (crc >> 1) ^ (0xEDB88320UL & (0UL - (crc & 1UL)));
        }
    }
    return ~crc;
}

static void drawPsosStatusCard(const char* title, const char* subtitle, uint16_t accent565) {
    if (!g_canvas) return;
    g_canvas->fillScreen(0x0841U);
    g_canvas->fillRoundRect(12, 82, T2_VIEW_W - 24, 140, 10, 0x0000U);
    g_canvas->drawRoundRect(12, 82, T2_VIEW_W - 24, 140, 10, accent565);
    g_canvas->drawRoundRect(13, 83, T2_VIEW_W - 26, 138,  9, accent565);
    g_canvas->setTextDatum(MC_DATUM);
    g_canvas->setTextColor(accent565);
    g_canvas->drawString(title ? title : "", T2_VIEW_W / 2, 132, &fonts::Font2);
    g_canvas->setTextColor(0xFFFFU);
    g_canvas->drawString(subtitle ? subtitle : "", T2_VIEW_W / 2, 172, &fonts::Font2);
    g_displayHw.pushSwappedRows(static_cast<const lgfx::swap565_t*>(g_canvas->getBuffer()),
                                TOP_CROP_PIXELS, T2_VIEW_H);
}

struct PsosInflateTaskCtx {
    uint8_t*          dst;
    size_t            dstCap;
    volatile size_t   outBytes;
    SemaphoreHandle_t doneSem;
};

static void psosInflateWorkerTask(void* arg) {
    PsosInflateTaskCtx* ctx = static_cast<PsosInflateTaskCtx*>(arg);
    ctx->outBytes = tinfl_decompress_mem_to_mem(
        ctx->dst,
        ctx->dstCap,
        kTech2PsosZlib,
        TECH2_PSOS_ZLIB_LEN,
        TINFL_FLAG_PARSE_ZLIB_HEADER);
    xSemaphoreGive(ctx->doneSem);
    vTaskDelete(nullptr);
}

static bool decompressPsosPayloadToPsram(uint8_t* dstBuf, size_t dstLen) {
    SemaphoreHandle_t sem = xSemaphoreCreateBinary();
    if (!sem) return false;
    PsosInflateTaskCtx ctx{ dstBuf, dstLen, TINFL_DECOMPRESS_MEM_TO_MEM_FAILED, sem };
    // Run ROM tinfl_decompress_mem_to_mem (~11 KB tinfl_decompressor stack frame) on a 24 KB worker stack
    BaseType_t spawned = xTaskCreatePinnedToCore(
        psosInflateWorkerTask, "t2_psos_inf", 24576, &ctx, 3, nullptr, 1);
    if (spawned != pdPASS) {
        vSemaphoreDelete(sem);
        return false;
    }
    const BaseType_t finished = xSemaphoreTake(sem, pdMS_TO_TICKS(5000));
    vTaskDelay(pdMS_TO_TICKS(10));
    vSemaphoreDelete(sem);
    if (finished != pdTRUE || ctx.outBytes != dstLen) {
        return false;
    }
    return (psosCrc32Update(0UL, dstBuf, dstLen) == TECH2_PSOS_CRC32);
}

enum class PsosCheckOutcome : uint8_t {
    NO_ACTION          = 0,
    POST_REPAIR_TOAST  = 1,
    REPAIR_FAILED      = 2
};

static bool openFirstExisting(File& out, const char* const* paths, size_t n);

static PsosCheckOutcome checkAndRepairTech2WinPsos(char* outFailReason, size_t failCap) {
    if (outFailReason && failCap > 0U) outFailReason[0] = '\0';

    bool     triedPrevBoot = false;
    uint32_t pendingToast  = 0U;
    if (psosRtcIsValid()) {
        triedPrevBoot = (g_t2PsosRtc.loopGuard != 0U);
        pendingToast  = g_t2PsosRtc.postToast;
    }
    // Consume & clear RTC flags up front so neither toast nor loop guard can stick permanently
    psosRtcWrite(0U, 0U);

    char targetPath[64] = "";
    {
        Spi2Guard guard(false);
        if (SD.exists("/tech2/Saab 148.bin")) {
            snprintf(targetPath, sizeof(targetPath), "/tech2/Saab 148.bin");
        } else if (SD.exists("/tech2/SAAB 148.BIN")) {
            snprintf(targetPath, sizeof(targetPath), "/tech2/SAAB 148.BIN");
        } else {
            sasFindTech2CardPathNoLock(targetPath, sizeof(targetPath));
        }
    }
    if (targetPath[0] == '\0') {
        return (pendingToast == 1U) ? PsosCheckOutcome::POST_REPAIR_TOAST : PsosCheckOutcome::NO_ACTION;
    }

    static constexpr size_t kIoChunk = 4096U;
    uint8_t* chunkBuf = static_cast<uint8_t*>(ps_malloc(kIoChunk));
    if (!chunkBuf) {
        return (pendingToast == 1U) ? PsosCheckOutcome::POST_REPAIR_TOAST : PsosCheckOutcome::NO_ACTION;
    }

    bool     isSaab148    = false;
    bool     hdrMismatch  = false;
    bool     psosStarts00 = false;
    uint32_t psosCrc      = 0UL;
    bool     ioReadOk     = false;

    {
        Spi2Guard guard(false);
        File rf = SD.open(targetPath, FILE_READ);
        if (rf && rf.size() == TECH2_SAAB148_CARD_SIZE) {
            uint8_t hdr16[TECH2_MASTER_HDR_LEN]{};
            uint8_t ancPre[TECH2_ANCHOR_LEN]{};
            uint8_t ancPost[TECH2_ANCHOR_LEN]{};
            if (rf.seek(TECH2_MASTER_HDR_OFFSET) &&
                rf.read(hdr16, sizeof(hdr16)) == sizeof(hdr16) &&
                rf.seek(TECH2_ANCHOR_PRE_OFFSET) &&
                rf.read(ancPre, sizeof(ancPre)) == sizeof(ancPre) &&
                rf.seek(TECH2_ANCHOR_POST_OFFSET) &&
                rf.read(ancPost, sizeof(ancPost)) == sizeof(ancPost)) {
                const bool preOk  = (memcmp_P(ancPre, kTech2AnchorPre32, TECH2_ANCHOR_LEN) == 0) &&
                                    (psosCrc32Update(0UL, ancPre, TECH2_ANCHOR_LEN) == TECH2_ANCHOR_PRE_CRC32);
                const bool postOk = (memcmp_P(ancPost, kTech2AnchorPost32, TECH2_ANCHOR_LEN) == 0) &&
                                    (psosCrc32Update(0UL, ancPost, TECH2_ANCHOR_LEN) == TECH2_ANCHOR_POST_CRC32);
                if (preOk && postOk) {
                    isSaab148 = true;
                    hdrMismatch = (memcmp_P(&hdr16[TECH2_HDR_PATCH_OFFSET], kTech2MasterHdrPatch7, TECH2_HDR_PATCH_LEN) != 0) ||
                                  (psosCrc32Update(0UL, &hdr16[TECH2_HDR_PATCH_OFFSET], TECH2_HDR_PATCH_LEN) != TECH2_HDR_PATCH_CRC32);
                    if (rf.seek(TECH2_PSOS_OFFSET)) {
                        size_t rem = TECH2_PSOS_LEN;
                        bool firstChunk = true;
                        ioReadOk = true;
                        while (rem > 0U) {
                            const size_t want = (rem < kIoChunk) ? rem : kIoChunk;
                            if (rf.read(chunkBuf, want) != want) {
                                ioReadOk = false;
                                break;
                            }
                            if (firstChunk) {
                                psosStarts00 = (chunkBuf[0] == 0U && chunkBuf[1] == 0U &&
                                                chunkBuf[2] == 0U && chunkBuf[3] == 0U);
                                firstChunk = false;
                            }
                            psosCrc = psosCrc32Update(psosCrc, chunkBuf, want);
                            rem -= want;
                        }
                    }
                }
            }
        }
        if (rf) rf.close();
    }

    if (!isSaab148 || !ioReadOk) {
        free(chunkBuf);
        return (pendingToast == 1U) ? PsosCheckOutcome::POST_REPAIR_TOAST : PsosCheckOutcome::NO_ACTION;
    }

    const bool psosCrcBad  = (psosCrc != TECH2_PSOS_CRC32);
    const bool needsRepair = hdrMismatch || psosStarts00 || psosCrcBad;
    if (!needsRepair) {
        free(chunkBuf);
        return (pendingToast == 1U) ? PsosCheckOutcome::POST_REPAIR_TOAST : PsosCheckOutcome::NO_ACTION;
    }

    Serial.printf("[T2 PSOS] Tech2Win stripped Saab 148 detected (%s): hdrBad=%d zeroStart=%d crc=0x%08lX exp=0x%08lX\n",
                  targetPath, hdrMismatch ? 1 : 0, psosStarts00 ? 1 : 0,
                  static_cast<unsigned long>(psosCrc), static_cast<unsigned long>(TECH2_PSOS_CRC32));

    if (triedPrevBoot) {
        free(chunkBuf);
        Serial.println("[T2 PSOS] One-shot loop guard tripped -> skipping repeat repair/reboot");
        if (outFailReason && failCap > 0U) {
            snprintf(outFailReason, failCap, "ONE-SHOT GUARD: SD WRITE DID NOT PERSIST");
        }
        return PsosCheckOutcome::REPAIR_FAILED;
    }

    // Arm one-shot loop guard before touching SD so an interrupted boot never loops
    psosRtcWrite(1U, 0U);
    drawPsosStatusCard("TECH2WIN BIN DETECTED - REPAIRING PSOS TABLE...",
                       "Patching 0x00000004..0A & 0x007CAA2E..7E425B (SAS intact)",
                       0xFD20U);

    uint8_t* psosBuf = static_cast<uint8_t*>(ps_malloc(TECH2_PSOS_LEN));
    if (!psosBuf) {
        free(chunkBuf);
        psosRtcWrite(0U, 0U);
        if (outFailReason && failCap > 0U) {
            snprintf(outFailReason, failCap, "PSRAM ALLOC FAILED FOR PSOS PAYLOAD");
        }
        return PsosCheckOutcome::REPAIR_FAILED;
    }

    if (!decompressPsosPayloadToPsram(psosBuf, TECH2_PSOS_LEN)) {
        free(psosBuf);
        free(chunkBuf);
        psosRtcWrite(0U, 0U);
        if (outFailReason && failCap > 0U) {
            snprintf(outFailReason, failCap, "ROM TINFL DECOMPRESS / CRC32 FAILED");
        }
        return PsosCheckOutcome::REPAIR_FAILED;
    }

    // Patch ONLY 0x00000004..0x0000000A and 0x007CAA2E..0x007E425B via "r+" (NEVER touch UPPER_NVRAM SAS sector)
    bool patchWriteOk = false;
    {
        uint8_t hdrPatch7[TECH2_HDR_PATCH_LEN];
        memcpy_P(hdrPatch7, kTech2MasterHdrPatch7, TECH2_HDR_PATCH_LEN);
        Spi2Guard guard(false);
        File wf = SD.open(targetPath, "r+");
        if (wf && wf.size() == TECH2_SAAB148_CARD_SIZE) {
            if (wf.seek(TECH2_HDR_PATCH_OFFSET) &&
                wf.write(hdrPatch7, TECH2_HDR_PATCH_LEN) == TECH2_HDR_PATCH_LEN &&
                wf.seek(TECH2_PSOS_OFFSET)) {
                size_t written = 0U;
                patchWriteOk = true;
                while (written < TECH2_PSOS_LEN) {
                    const size_t step = min<size_t>(16384U, TECH2_PSOS_LEN - written);
                    if (wf.write(psosBuf + written, step) != step) {
                        patchWriteOk = false;
                        break;
                    }
                    written += step;
                }
                wf.flush();
            }
        }
        if (wf) wf.close();
    }

    // Immediately release PSRAM payload buffer before fresh read-only verification
    free(psosBuf);
    psosBuf = nullptr;

    bool verifyOk = false;
    if (patchWriteOk) {
        Spi2Guard guard(false);
        File vf = SD.open(targetPath, FILE_READ);
        if (vf && vf.size() == TECH2_SAAB148_CARD_SIZE) {
            uint8_t vHdr7[TECH2_HDR_PATCH_LEN]{};
            uint8_t vPre[TECH2_ANCHOR_LEN]{};
            uint8_t vPost[TECH2_ANCHOR_LEN]{};
            if (vf.seek(TECH2_HDR_PATCH_OFFSET) &&
                vf.read(vHdr7, sizeof(vHdr7)) == sizeof(vHdr7) &&
                memcmp_P(vHdr7, kTech2MasterHdrPatch7, TECH2_HDR_PATCH_LEN) == 0 &&
                psosCrc32Update(0UL, vHdr7, sizeof(vHdr7)) == TECH2_HDR_PATCH_CRC32 &&
                vf.seek(TECH2_ANCHOR_PRE_OFFSET) &&
                vf.read(vPre, sizeof(vPre)) == sizeof(vPre) &&
                memcmp_P(vPre, kTech2AnchorPre32, TECH2_ANCHOR_LEN) == 0 &&
                vf.seek(TECH2_ANCHOR_POST_OFFSET) &&
                vf.read(vPost, sizeof(vPost)) == sizeof(vPost) &&
                memcmp_P(vPost, kTech2AnchorPost32, TECH2_ANCHOR_LEN) == 0 &&
                vf.seek(TECH2_PSOS_OFFSET)) {
                uint32_t vCrc = 0UL;
                size_t rem = TECH2_PSOS_LEN;
                bool rdOk = true;
                while (rem > 0U) {
                    const size_t want = (rem < kIoChunk) ? rem : kIoChunk;
                    if (vf.read(chunkBuf, want) != want) {
                        rdOk = false;
                        break;
                    }
                    vCrc = psosCrc32Update(vCrc, chunkBuf, want);
                    rem -= want;
                }
                verifyOk = rdOk && (vCrc == TECH2_PSOS_CRC32);
            }
        }
        if (vf) vf.close();
    }
    free(chunkBuf);
    chunkBuf = nullptr;

    if (!patchWriteOk || !verifyOk) {
        psosRtcWrite(0U, 0U);
        Serial.printf("[T2 PSOS] Repair FAILED (writeOk=%d verifyOk=%d) -> continuing without reboot\n",
                      patchWriteOk ? 1 : 0, verifyOk ? 1 : 0);
        if (outFailReason && failCap > 0U) {
            snprintf(outFailReason, failCap, "%s",
                     !patchWriteOk ? "SD R+ WRITE FAILED - CHECK LOCK / FAT32"
                                   : "READ-BACK CRC32 VERIFICATION FAILED");
        }
        return PsosCheckOutcome::REPAIR_FAILED;
    }

    Serial.printf("[T2 PSOS] Repaired %s OK (CRC32=0x%08lX) -> soft-rebooting into TECH 2\n",
                  targetPath, static_cast<unsigned long>(TECH2_PSOS_CRC32));
    sendTech2ModemHeartbeat(millis(), true);
    delay(450);

    // Arm post-repair toast + one-shot loop guard across esp_restart()
    psosRtcWrite(1U, 1U);

    {
        Spi2Guard guard(true);
        SD.end();
    }

    // Re-arm Tech 2 boot target + preserve return-to-ICM67 handoff & visual state
    const IcmBootHandoff& curHo = icmHandoffCurrent();
    if (curHo.returnMenuValid != 0U) {
        icmHandoffPrepareReturnMenu(curHo.returnMenuScreen, curHo.returnMenuScroll, curHo.returnMenuSel);
    }
    icmHandoffPrepareVisual(icmHandoffTransitionStyle(),
                            tech2BrtPctToPwm(g_overlayBrtPct),
                            icmHandoffAccentRgb());
    icmHandoffUpdateLivePower(curHo.savedWasCarAwake != 0U, curHo.savedPowerMode);
    icmHandoffPreserveForTech2Boot();

    Preferences prefs;
    if (prefs.begin("icm2_boot", false)) {
        prefs.putUChar("t2_mode", 1U);
        prefs.end();
    }
    icmPrepareUart1ForAppRestart();
    esp_restart();
    return PsosCheckOutcome::NO_ACTION;
}

// =============================================================================
// SD File Discovery + CANdi Record Decoder
// =============================================================================
static bool openFirstExisting(File& out, const char* const* paths, size_t n) {
    for (size_t i = 0; i < n; i++) {
        if (SD.exists(paths[i])) {
            out = SD.open(paths[i], FILE_READ);
            if (out) return true;
        }
    }
    return false;
}

static bool findCardImageInTech2(File& out) {
    if (!sasFindTech2CardPathNoLock(g_cardPath, sizeof(g_cardPath))) {
        return false;
    }
    out = SD.open(g_cardPath, "r+");
    if (out && out.size() >= (8UL * 1024UL * 1024UL)) {
        return true;
    }
    if (out) out.close();
    return false;
}

static inline uint32_t readBe32(const uint8_t* p) {
    return (static_cast<uint32_t>(p[0]) << 24) | (static_cast<uint32_t>(p[1]) << 16) |
           (static_cast<uint32_t>(p[2]) << 8)  | p[3];
}

static inline uint32_t readLe32(const uint8_t* p) {
    return static_cast<uint32_t>(p[0]) | (static_cast<uint32_t>(p[1]) << 8) |
           (static_cast<uint32_t>(p[2]) << 16) | (static_cast<uint32_t>(p[3]) << 24);
}

static bool decodeCandiMsiBlob(const uint8_t* raw, size_t rawLen) {
    if (!raw || rawLen < 65544U || !candi_rom) return false;
    const uint8_t* stored = raw + 8;
    if (readBe32(&stored[4]) != CANDI_ENTRY_PC || memcmp(&stored[0x48], "CANdi Application", 17) != 0) {
        return false;
    }

    memset(candi_rom, 0, CANDI_ROM_SIZE);
    memcpy(candi_rom, &raw[8], 512);
    size_t pos     = 520U;
    size_t prevEnd = 512U;
    bool   done    = false;

    while (pos + 8U <= rawLen) {
        const uint32_t addr = readLe32(&raw[pos]);
        const uint32_t len  = readLe32(&raw[pos + 4U]);
        if ((addr == 0UL && len == 0UL) || (addr == 0xFFFFFFFFUL && len == 0xFFFFFFFFUL)) {
            done = true;
            break;
        }
        if (addr < CANDI_ROM_BASE || len == 0UL || len > 512UL) return false;
        const size_t off = static_cast<size_t>(addr - CANDI_ROM_BASE);
        if (off < prevEnd || (off + len) > CANDI_ROM_SIZE || (pos + 8U + len) > rawLen) return false;
        memcpy(&candi_rom[off], &raw[pos + 8U], len);
        prevEnd = off + len;
        pos    += 8U + len;
    }
    if (!done) return false;

    static const uint8_t kSig0[6]  = { 0x4EU, 0xF9U, 0x00U, 0x01U, 0x8CU, 0x94U };
    static const uint8_t kSig1[14] = { 'C','A','N','d','i',' ','R','E','S',' ','V','0','.','1' };
    if (memcmp(&candi_rom[0x72], kSig0, sizeof(kSig0)) != 0 ||
        memcmp(&candi_rom[0x8C9C], kSig1, sizeof(kSig1)) != 0) {
        return false;
    }

    // Build virtual CANdi inventory block at 0x004000 (candi/cpu.rs install_application_inventory)
    if (candi_inv) {
        memset(candi_inv, 0, CANDI_INV_SIZE);
        candi_inv[0] = 0xA5U;
        candi_inv[2] = 40U;
        uint8_t* rec = &candi_inv[43];
        rec[0] = 1U;
        memcpy(&rec[1], &candi_rom[0x48], 17);
        rec[21] = 0x40U;
        rec[22] = 1U;
        rec[25] = candi_rom[8];
        static const uint8_t kDigits[14] = {
            0x18U, 0x19U, 0x0CU, 0x0DU, 0x0FU, 0x10U, 0x12U, 0x13U,
            0x30U, 0x31U, 0x33U, 0x34U, 0x36U, 0x37U
        };
        for (size_t i = 0; i < 14U; i++) {
            rec[26U + i] = candi_rom[kDigits[i]];
        }
    }
    return true;
}

static bool loadCandiFromSdOrCard() {
    uint8_t* raw = static_cast<uint8_t*>(ps_malloc(65544U));
    if (!raw) return false;
    bool ok = false;

    {
        Spi2Guard guard(false);
        static const char* const kCandiFiles[] = { "/tech2/candi.bin", "/candi.bin" };
        File cf;
        if (openFirstExisting(cf, kCandiFiles, 2U)) {
            if (cf.size() >= 65544U) {
                cf.read(raw, 65544U);
                ok = decodeCandiMsiBlob(raw, 65544U);
            }
            cf.close();
        }
        if (!ok && g_cardFile && g_cardLen >= (0x000F0000UL + 65544UL)) {
            g_cardFile.seek(0x000F0000UL);
            if (g_cardFile.read(raw, 65544U) == 65544U) {
                ok = decodeCandiMsiBlob(raw, 65544U);
            }
            if (!ok) {
                for (uint32_t off = 0UL; (off + 65544UL) <= min<uint32_t>(g_cardLen, 0x00400000UL); off += 0x10000UL) {
                    if (off == 0x000F0000UL) continue;
                    uint8_t hdr[0x60]{};
                    g_cardFile.seek(off);
                    if (g_cardFile.read(hdr, sizeof(hdr)) == sizeof(hdr) &&
                        memcmp(&hdr[0x50], "CANdi Application", 17) == 0) {
                        g_cardFile.seek(off);
                        if (g_cardFile.read(raw, 65544U) == 65544U && decodeCandiMsiBlob(raw, 65544U)) {
                            ok = true;
                            break;
                        }
                    }
                }
            }
        }
    }

    free(raw);
    return ok;
}

static void initTech2Hardware() {
    memset(t2_sim, 0, 0x1000U);
    memset(t2_rtc, 0, RTC_SIZE);
    memset(t2_attr_mem, 0xFF, 256U);
    memset(g_switchRows, 0, sizeof(g_switchRows));
    memset(g_switchCols, 0, sizeof(g_switchCols));
    g_switchConfigured   = false;
    g_adcChannel         = 0U;
    g_presenceAnnounced  = false;
    g_candiFastUntilMs   = 0U;
    g_inIdleLongSlice    = false;
    g_inCpuExecute       = false;
    g_lastT2Irq          = 0;
    g_lastCandiIrq       = 0;

    t2_sim[OFF_SPCR0]      = 0x00U;
    t2_sim[OFF_SPCR0 + 1U] = 0x04U;
    t2_sim[OFF_SPCR1]      = 0x04U;
    t2_sim[OFF_SPCR1 + 1U] = 0x04U;

    t2_attr_mem[0x00] = 0x18U; t2_attr_mem[0x02] = 0x06U;
    t2_attr_mem[0x04] = 'S';   t2_attr_mem[0x06] = 0x7EU;
    t2_attr_mem[0x08] = 'R';   t2_attr_mem[0x0A] = 0x7EU;
    t2_attr_mem[0x1C] = 0x1DU; t2_attr_mem[0x1E] = 0x02U;
    t2_attr_mem[0x20] = 0x00U; t2_attr_mem[0x22] = 0x00U;
    t2_attr_mem[0x24] = 0xFFU;

    t2_rtc[0x10] = 0x10U;
}

// =============================================================================
// P-Bus -> CANdi diagnostic gate (proven on the bench, debug_tech2_can run #4)
// -----------------------------------------------------------------------------
// During Vehicle Check the CANdi opens its P-Bus SJA1000 filter to accept ALL
// frames. A live car's ~850 frames/s P-Bus traffic then starves the emulated
// MC68331 (only ~1.1 M cycles/s vs 16.78 M on real hardware): its replies to the
// Tech 2 take seconds, its I-Bus RX FIFO overruns, and the Tech 2 reports
// "I-Bus Missing. Tech 2 cannot contact CIM". Passing only diagnostic IDs to the
// CANdi fixes it (keys + DTCs read OK). I-Bus traffic is NOT filtered.
// Set TECH2_PBUS_DIAG_GATE to 0 to restore the old pass-everything behaviour.
// =============================================================================
#ifndef TECH2_PBUS_DIAG_GATE
#define TECH2_PBUS_DIAG_GATE 1
#endif

static inline bool pbusFrameForCandi(uint16_t id) {
#if TECH2_PBUS_DIAG_GATE
    return id >= 0x500U || id <= 0x10FU || (id >= 0x240U && id <= 0x25FU);
#else
    (void)id;
    return true;
#endif
}

static void onTech2UartPacket(const IcmPacketHeader& hdr, const uint8_t* payload, void* ctx) {
    (void)ctx;
    const uint32_t now = millis();
    if (hdr.src_node == ICM_NODE_C6_IBUS_RTC) {
        c2_link_ok   = true;
        g_c2LastRxMs = now;
    } else if (hdr.src_node == ICM_NODE_C6_PBUS_HPD) {
        c1_link_ok   = true;
        g_c1LastRxMs = now;
    }

    if (hdr.msg_type == ICM_MSG_RTC_STATUS && hdr.payload_len == sizeof(IcmRtcStatusPayload)) {
        IcmRtcStatusPayload r{};
        memcpy(&r, payload, sizeof(r));
        icmClockApplyRtc(r.year, r.month, r.day, r.hour, r.minute, r.second, r.rtc_stat);   // SD dates
        return;
    }

    if (hdr.msg_type == ICM_MSG_HEARTBEAT && hdr.payload_len >= 5U) {
        IcmHeartbeatPayload hb{};
        memcpy(&hb, payload, min<size_t>(hdr.payload_len, sizeof(hb)));
        if (hdr.src_node == ICM_NODE_C6_IBUS_RTC) c2_rx_frames = hb.rx_frames;
        else if (hdr.src_node == ICM_NODE_C6_PBUS_HPD) c1_rx_frames = hb.rx_frames;
        return;
    }

    if (hdr.msg_type == ICM_MSG_POWER_STATE && hdr.payload_len == sizeof(IcmPowerStatePayload)) {
        IcmPowerStatePayload ps{};
        memcpy(&ps, payload, sizeof(ps));
        g_t2PowerMode  = ps.power_mode;
        g_t2Ign060Word = static_cast<uint16_t>((static_cast<uint16_t>(ps.key_060[0]) << 8) | ps.key_060[1]);
        return;
    }

    if (hdr.msg_type == ICM_MSG_TELEM_FULL && hdr.payload_len >= 44U) {
        IcmTelemFullPayload tf{};
        memcpy(&tf, payload, min<size_t>(hdr.payload_len, sizeof(tf)));
        g_t2AmbientC    = tf.ambient_c;
        g_t2Ign060Word  = tf.ign_060_word;
        if (tf.ibus_ok != 0U) {
            g_t2LastIbusExtRxMs = (now == 0U) ? 1U : now;
        }
        g_t2UseImperial = ((tf.dash_fb_flags & ICM_DFB_UNIT_IMPERIAL) != 0U) || (UI_USE_IMPERIAL_MPG != 0);
        return;
    }

    if (hdr.msg_type == ICM_MSG_CAN_TX_ACK && hdr.payload_len == sizeof(IcmCanTxAckPayload)) {
        if (!g_io) return;
        IcmCanTxAckPayload ack{};
        memcpy(&ack, payload, sizeof(ack));
        CanTxAckEvt ev{};
        ev.controller = (ack.bus_id == ICM_BUS_IBUS) ? 2U : 0U;
        ev.ticket     = ack.ticket;
        ev.txOk       = ack.tx_ok;
        taskENTER_CRITICAL(&g_canMux);
        g_io->candiAckQ.push(ev);
        taskEXIT_CRITICAL(&g_canMux);
        return;
    }

    if (hdr.msg_type == ICM_MSG_CAN_FRAME && hdr.payload_len == sizeof(IcmCanFramePayload)) {
        if (!g_io) return;
        IcmCanFramePayload f{};
        memcpy(&f, payload, sizeof(f));
        if ((f.frame_flags & ICM_CAN_FLAG_SELF_TX) != 0U) return;
        if (f.bus_id == ICM_BUS_PBUS || f.bus_id == ICM_BUS_IBUS) {
            if (f.bus_id == ICM_BUS_IBUS) {
                g_t2LastIbusExtRxMs = (now == 0U) ? 1U : now;
            }
            const uint8_t ctrl = (f.bus_id == ICM_BUS_IBUS) ? 2U : 0U;
            if (ctrl == 0U && !pbusFrameForCandi(f.can_id)) return; // P-Bus diag gate
            CanRxEvt ev{};
            ev.controller = ctrl;
            ev.canId      = f.can_id;
            ev.dlc        = (f.dlc > 8U) ? 8U : f.dlc;
            ev.rxMs       = now;
            memcpy(ev.data, f.data, 8);
            taskENTER_CRITICAL(&g_canMux);
            if (g_io->candiRxQ[ctrl].push(ev)) can_rx_cnt = can_rx_cnt + 1U;
            taskEXIT_CRITICAL(&g_canMux);
            if (ctrl == 2U && (f.can_id == 0x247U || f.can_id == 0x101U)) {
                icm2CoexistTeeToolIbusTx(f.can_id, ev.dlc, ev.data);
            }
        }
        return;
    }

    if (hdr.msg_type == ICM_MSG_CAN_LOG_BATCH && hdr.payload_len >= 6U) {
        if (!g_io) return;
        IcmCanLogBatchPayload b{};
        memcpy(&b, payload, min<size_t>(hdr.payload_len, sizeof(b)));
        if (b.bus_id == ICM_BUS_PBUS || b.bus_id == ICM_BUS_IBUS) {
            if (b.bus_id == ICM_BUS_IBUS && b.count > 0U) {
                g_t2LastIbusExtRxMs = (now == 0U) ? 1U : now;
            }
            const uint8_t cnt  = min<uint8_t>(b.count, ICM_CAN_BATCH_MAX_RECORDS);
            const uint8_t ctrl = (b.bus_id == ICM_BUS_IBUS) ? 2U : 0U;
            taskENTER_CRITICAL(&g_canMux);
            for (uint8_t i = 0; i < cnt; i++) {
                const uint16_t meta = b.records[i].id_dlc_flags;
                if (ICM_UNPACK_SELF_TX(meta)) continue;
                if (ctrl == 0U && !pbusFrameForCandi(ICM_UNPACK_CAN_ID(meta))) continue; // P-Bus diag gate
                CanRxEvt ev{};
                ev.controller = ctrl;
                ev.canId      = ICM_UNPACK_CAN_ID(meta);
                ev.dlc        = min<uint8_t>(8U, ICM_UNPACK_CAN_DLC(meta));
                ev.rxMs       = now;
                memcpy(ev.data, b.records[i].data, 8);
                if (g_io->candiRxQ[ctrl].push(ev)) can_rx_cnt = can_rx_cnt + 1U;
            }
            taskEXIT_CRITICAL(&g_canMux);
        }
    }
}

// Low-overhead static Tech 2 SID view: pushes ONLY on entry and integer outside-temp changes (>= 5 s)
static void serviceTech2SidOverride(uint32_t nowMs) {
    if (!g_t2Router) return;
    static bool     s_sentOnce     = false;
    static bool     s_prevC1Ok     = false;
    static int16_t  s_lastTempSent = -999;
    static uint32_t s_lastSidTxMs  = 0U;

    const bool c1Now = c1_link_ok;
    if (!c1Now && !c2_link_ok && nowMs < 600UL) {
        return;
    }

    const int16_t ambC = g_t2AmbientC;
    const bool    useF = g_t2TempUnitF;
    const int16_t dispTemp = (ambC <= -60)
                                 ? -999
                                 : static_cast<int16_t>(useF ? ((ambC * 9 + (ambC >= 0 ? 2 : -2)) / 5 + 32) : ambC);

    const bool c1Edge      = c1Now && !s_prevC1Ok;
    const bool tempChanged = (dispTemp != s_lastTempSent) && (s_lastSidTxMs == 0U || (nowMs - s_lastSidTxMs) >= 5000UL);
    s_prevC1Ok = c1Now;

    if (!s_sentOnce || c1Edge || tempChanged) {
        IcmSidCtrlPayload ctrl{};
        ctrl.mode_flags  = static_cast<uint8_t>(ICM_SID_CTRL_TOOL_HOLD) |
                           ((!s_sentOnce || c1Edge) ? static_cast<uint8_t>(ICM_SID_CTRL_FORCE_REINIT) : 0U);
        ctrl.green_brt   = SID_HPD_BRT_GREEN_MAX;
        ctrl.orange_brt  = 0U;
        ctrl.icon_id     = SID_ICON_NONE;
        ctrl.icon_style  = 0U;
        ctrl.door_mask   = 0U;
        ctrl.active_page = 0U;
        ctrl.frame_gen   = 1U;
        g_t2Router->send(ICM_NODE_C6_PBUS_HPD, ICM_MSG_SID_CTRL, ICM_FLAG_HIGH_PRIO, &ctrl, sizeof(ctrl));

        IcmSidCellPayload c0{};
        c0.layout_id   = 0xF2U;
        c0.slot_idx    = 0U;
        c0.x_pos       = 142U;
        c0.y_pos       = 6U;
        c0.width       = 220U;
        c0.font        = SID_HPD_FONT_VALUE;
        c0.style       = SID_STYLE_NORMAL;
        c0.visible     = SID_VIS_NORMAL;
        c0.commit_draw = 0U;
        snprintf(c0.text, sizeof(c0.text), "TECH2");
        g_t2Router->send(ICM_NODE_C6_PBUS_HPD, ICM_MSG_SID_CELL, ICM_FLAG_NONE, &c0, sizeof(c0));

        IcmSidCellPayload c1{};
        c1.layout_id   = 0xF2U;
        c1.slot_idx    = 1U;
        c1.x_pos       = 142U;
        c1.y_pos       = 34U;
        c1.width       = 220U;
        c1.font        = SID_HPD_FONT_LABEL;
        c1.style       = SID_STYLE_NORMAL;
        c1.visible     = SID_VIS_NORMAL;
        c1.commit_draw = 1U;
        if (dispTemp > -900) {
            snprintf(c1.text, sizeof(c1.text), "OUT %d%c%c",
                     static_cast<int>(dispTemp), '\xB0', useF ? 'F' : 'C');
        } else {
            snprintf(c1.text, sizeof(c1.text), "OUT --%c%c", '\xB0', useF ? 'F' : 'C');
        }
        g_t2Router->send(ICM_NODE_C6_PBUS_HPD, ICM_MSG_SID_CELL, ICM_FLAG_NONE, &c1, sizeof(c1));
        g_t2Router->serviceTx();

        s_sentOnce     = true;
        s_lastTempSent = dispTemp;
        s_lastSidTxMs  = nowMs;
    }
}

static int findTouchedButton(int16_t tx, int16_t ty) {
    int count = 0;
    const TouchButton* list = activeButtons(count);
    int bestIdx  = -1;
    int bestDist = 0x7FFFFFFF;
    for (int i = 0; i < count; i++) {
        const TouchButton& b = list[i];
        if (tx >= b.x && tx < (b.x + b.w) &&
            ty >= b.y && ty < (b.y + b.h)) {
            const int cx = b.x + (b.w >> 1);
            const int cy = b.y + (b.h >> 1);
            const int dx = tx - cx;
            const int dy = ty - cy;
            const int d2 = dx * dx + dy * dy;
            if (d2 < bestDist) {
                bestDist = d2;
                bestIdx  = i;
            }
        }
    }
    return bestIdx;
}

} // namespace

void tech2ShowToast(const char* line1, const char* line2, uint32_t durMs) {
    g_sasBannerColor = 0x07E0U;
    snprintf(g_sasBannerLine1, sizeof(g_sasBannerLine1), "%s", line1 ? line1 : "");
    snprintf(g_sasBannerLine2, sizeof(g_sasBannerLine2), "%s", line2 ? line2 : "");
    g_sasBannerUntilMs = (millis() + durMs) | 1UL;   // set last so the renderer never sees half a toast
    ui_dirty = true;
    Serial.printf("[T2 TOAST] %s | %s\n", g_sasBannerLine1, g_sasBannerLine2);
}

void tech2InjectLocalIbusRx(uint16_t canId, uint8_t dlc, const uint8_t* data) {
    if (!g_io) return;
    CanRxEvt ev{};
    ev.controller = 2U;
    ev.canId      = canId;
    ev.dlc        = (dlc > 8U) ? 8U : dlc;
    ev.rxMs       = millis();
    if (data && ev.dlc > 0U) {
        memcpy(ev.data, data, ev.dlc);
    }
    taskENTER_CRITICAL(&g_canMux);
    if (g_io->candiRxQ[2].push(ev)) can_rx_cnt = can_rx_cnt + 1U;
    taskEXIT_CRITICAL(&g_canMux);
    g_candiFastUntilMs = millis() + 250UL;
}

void tech2ModeSetup(IcmLinkPort* port, IcmRouter* router) {
    g_t2Port      = port;
    g_t2Router    = router;
    g_t2TempUnitF = icmLoadGlobalTempUnitF();
    loadTech2OverlayPrefsNvs();
    g_displayHw.configureRevealVisual(icmHandoffTransitionStyle(),
                                      tech2BrtPctToPwm(g_overlayBrtPct),
                                      icmHandoffAccentRgb());

    Serial.println("\n=== ESP32-S3 Tech 2 Mode (480x320 + Embedded CANdi + Dual-C6 Modems) ===");
    g_t2LastIbusDiagId = 0U;
    if (g_t2Router) {
        IcmSysSleepPayload wakePkt{};
        wakePkt.action      = ICM_SYS_WAKE;
        wakePkt.wake_source = ICM_BUS_NONE;
        wakePkt.flags       = 0U;
        g_t2Router->send(ICM_NODE_BROADCAST, ICM_MSG_SYS_SLEEP, ICM_FLAG_HIGH_PRIO, &wakePkt, sizeof(wakePkt));
    }
    sendTech2ModemHeartbeat(millis(), true);
    pinMode(PIN_BTN_LEFT,  INPUT_PULLUP);
    pinMode(PIN_BTN_RIGHT, INPUT_PULLUP);
    g_displayHw.ensureTopCropBlack();

    // Build 5-step swapped RGB565 mix ramp (Tech 2 Blue -> White)
    for (int i = 0; i < 5; i++) {
        g_mixLutBe[i] = bswap16(blend565(T2_BG_565, T2_FG_565, static_cast<uint8_t>(i * 63 + (i == 4 ? 3 : 0))));
    }

    // Allocate 480x305 PSRAM canvas first, then initialize Musashi tables
    g_canvas = new LGFX_Sprite(&g_displayHw.rawTft());
    if (g_canvas) {
        g_canvas->setPsram(true);
        g_canvas->setColorDepth(16);
        g_canvas->createSprite(T2_VIEW_W, T2_VIEW_H);
        g_canvas->setSwapBytes(true);
    }
    g_t2Mono   = static_cast<uint8_t*>(calloc(240U * 40U, 1U));
    g_prevMono = static_cast<uint8_t*>(ps_calloc(1U, 240U * 40U));

    void* ioRaw = heap_caps_malloc(sizeof(Tech2IoState), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    if (!ioRaw) ioRaw = ps_malloc(sizeof(Tech2IoState));
    if (ioRaw) {
        g_io = new (ioRaw) Tech2IoState();
    } else {
        g_io = new Tech2IoState();
    }

    m68k_init();
    m68k_set_int_ack_callback(t2_int_ack_callback);
    const unsigned int ctxSz = m68k_context_size();
    g_ctxTech2 = calloc(1U, ctxSz);
    g_ctxCandi = calloc(1U, ctxSz);

    sed.vram = static_cast<uint8_t*>(heap_caps_calloc(1U, VRAM_SIZE, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
    if (!sed.vram) sed.vram = static_cast<uint8_t*>(ps_calloc(1U, VRAM_SIZE));

    t2_flash    = static_cast<uint8_t*>(ps_calloc(1U, FLASH_SIZE));
    t2_ram      = static_cast<uint8_t*>(ps_calloc(1U, RAM_SIZE));
    t2_eram     = static_cast<uint8_t*>(ps_calloc(1U, ERAM_SIZE));
    t2_cs6      = static_cast<uint8_t*>(ps_calloc(1U, CS6_BUF_SIZE));
    t2_iram     = static_cast<uint8_t*>(ps_calloc(1U, KEY_SIZE));
    t2_sim      = static_cast<uint8_t*>(calloc(1U, 0x1000U));
    t2_rtc      = static_cast<uint8_t*>(calloc(1U, RTC_SIZE));
    t2_attr_mem = static_cast<uint8_t*>(calloc(1U, 256U));
    page_tags      = static_cast<uint16_t*>(malloc(MAX_CACHE_SLOTS * sizeof(uint16_t)));
    pcmcia_set_lru = static_cast<uint8_t*>(calloc(1U, MAX_CACHE_SETS));
    ssa_nvram      = static_cast<uint8_t*>(ps_malloc(SSA_SECTOR_SIZE));
    if (ssa_nvram) memset(ssa_nvram, 0xFF, SSA_SECTOR_SIZE);

    candi_rom   = static_cast<uint8_t*>(ps_calloc(1U, CANDI_ROM_SIZE));
    candi_ram   = static_cast<uint8_t*>(ps_calloc(1U, CANDI_RAM_SIZE));
    candi_inv   = static_cast<uint8_t*>(calloc(1U, CANDI_INV_SIZE));

    const size_t largestPsram = heap_caps_get_largest_free_block(MALLOC_CAP_SPIRAM);
    uint32_t cacheSlots = 128U;
    if (largestPsram >= (4UL * 1024UL * 1024UL + 128UL * 1024UL)) {
        cacheSlots      = 512U;
        pcmcia_cache    = static_cast<uint8_t*>(ps_malloc(512U * PAGE_SIZE));
        pcmcia_set_mask = 255U;
    } else if (largestPsram >= (2UL * 1024UL * 1024UL + 256UL * 1024UL)) {
        cacheSlots      = 256U;
        pcmcia_cache    = static_cast<uint8_t*>(ps_malloc(256U * PAGE_SIZE));
        pcmcia_set_mask = 127U;
    } else {
        pcmcia_cache    = static_cast<uint8_t*>(ps_malloc(128U * PAGE_SIZE));
        pcmcia_set_mask = 63U;
    }
    if (page_tags) memset(page_tags, 0xFF, MAX_CACHE_SLOTS * sizeof(uint16_t));
    g_mruCardPage = 0xFFFFFFFFUL;
    g_mruCardPtr  = nullptr;

    if (!g_io || !g_canvas || !g_t2Mono || !g_ctxTech2 || !g_ctxCandi || !sed.vram ||
        !t2_flash || !t2_ram || !t2_eram || !t2_cs6 || !t2_iram ||
        !t2_sim || !t2_rtc || !t2_attr_mem || !page_tags || !pcmcia_set_lru || !pcmcia_cache ||
        !candi_rom || !candi_ram || !ssa_nvram) {
        g_bootFailed = true;
        snprintf(g_failMsg1, sizeof(g_failMsg1), "PSRAM / Heap Allocation Failed");
        snprintf(g_failMsg2, sizeof(g_failMsg2), "Free PSRAM: %lu KB",
                 static_cast<unsigned long>(ESP.getFreePsram() / 1024U));
        renderFrame();
        return;
    }

    // Mount SPI2 SD (prefer 40 MHz with EPROM reset-vector verification, safe fallback to 20/12 MHz)
    bool sdOk = false;
    uint32_t sdHzUsed = 0UL;
    {
        Spi2Guard guard(false);
        static const uint32_t kSdSpeeds[] = { 40000000UL, ICM_SD_SPI_HZ, ICM_SD_FALLBACK_HZ };
        static const char* const kEpromChkPaths[] = { "/tech2/eprom.bin", "/tech2/EPROM.BIN", "/eprom.bin" };
        for (size_t s = 0; s < 3U && !sdOk; s++) {
            SD.end();
            if (!SD.begin(PIN_SD_CS, SPI, kSdSpeeds[s])) continue;
            File chk;
            bool sane = true;
            if (openFirstExisting(chk, kEpromChkPaths, 3U)) {
                uint8_t hdr[8]{};
                if (chk.read(hdr, sizeof(hdr)) == sizeof(hdr)) {
                    const uint32_t ssp = (static_cast<uint32_t>(hdr[0]) << 24) | (static_cast<uint32_t>(hdr[1]) << 16) |
                                         (static_cast<uint32_t>(hdr[2]) << 8)  | hdr[3];
                    const uint32_t pc0 = (static_cast<uint32_t>(hdr[4]) << 24) | (static_cast<uint32_t>(hdr[5]) << 16) |
                                         (static_cast<uint32_t>(hdr[6]) << 8)  | hdr[7];
                    if (ssp == 0x00000000UL || ssp == 0xFFFFFFFFUL || pc0 < 8UL || pc0 >= FLASH_SIZE) {
                        sane = false;
                    }
                } else {
                    sane = false;
                }
                chk.close();
            }
            if (sane) {
                sdOk     = true;
                sdHzUsed = kSdSpeeds[s];
            }
        }
    }
    if (!sdOk) {
        g_bootFailed = true;
        snprintf(g_failMsg1, sizeof(g_failMsg1), "SD Card Not Detected on SPI2");
        snprintf(g_failMsg2, sizeof(g_failMsg2), "Insert FAT32 SD with /tech2/ files");
        renderFrame();
        return;
    }
    icm2CoexistInitOnSdReady(router, true, false);

    bool epromOk = false;
    {
        Spi2Guard guard(false);
        static const char* const kEpromPaths[] = { "/tech2/eprom.bin", "/tech2/EPROM.BIN", "/eprom.bin" };
        File ep;
        if (openFirstExisting(ep, kEpromPaths, 3U)) {
            if (ep.size() == FLASH_SIZE) {
                ep.read(t2_flash, FLASH_SIZE);
                epromOk = true;
            }
            ep.close();
        }
    }
    if (!epromOk) {
        g_bootFailed = true;
        snprintf(g_failMsg1, sizeof(g_failMsg1), "Missing or invalid /tech2/eprom.bin");
        snprintf(g_failMsg2, sizeof(g_failMsg2), "Must be 262,144 bytes");
        renderFrame();
        return;
    }

    char psosFailDetail[64] = "";
    const PsosCheckOutcome psosOutcome = checkAndRepairTech2WinPsos(psosFailDetail, sizeof(psosFailDetail));

    bool cardOk = false;
    {
        Spi2Guard guard(false);
        if (sasFindTech2CardPathNoLock(g_cardPath, sizeof(g_cardPath))) {
            if (SD.exists("/tech2/ssa_nvram.bin")) {
                SD.remove("/tech2/ssa_nvram.bin");
            }
            SasCardInfo preInfo{};
            if (sasInspectCardNoLock(preInfo, g_cardPath)) {
                const bool skipSeed = sasGetSkipAutoSeed();
                if (preInfo.hollowNoSeeds) {
                    Serial.printf("[T2 SAS] Pre-launch WARN: Vault empty (VIN=%s) - VIRGINIZE & run Obtain Security Access on car\n",
                                  preInfo.vin);
                } else {
                    // INIT_AUTH (0xFF) cards MUST stay untouched so Tech 2 can run "Obtain Security Access" on the car.
                    Serial.printf("[T2 SAS] Pre-launch OK: status=%u VIN=%s shots=%u/16 seeds=%u/%u skip=%d\n",
                                  static_cast<unsigned>(preInfo.status), preInfo.vin,
                                  static_cast<unsigned>(preInfo.freeShotsLeft),
                                  static_cast<unsigned>(preInfo.seedsSolved),
                                  static_cast<unsigned>(preInfo.seedsTotal),
                                  skipSeed ? 1 : 0);
                }
            }
        }
        cardOk = findCardImageInTech2(g_cardFile);
        if (cardOk) {
            g_cardLen = static_cast<uint32_t>(g_cardFile.size());
        }
    }
    if (cardOk) {
        invalidateCardCache();
        // Startup toast: card diagnostic authorization state from the UPPER_NVRAM SSA flash sector
        SasCardInfo bootInfo{};
        {
            Spi2Guard guard(false);
            sasInspectCardNoLock(bootInfo, g_cardPath);
        }
        const SasSectorBadge badge = sasSectorBadge(bootInfo);
        const char* line1 = (badge == SasSectorBadge::ACTIVE) ? "SECURITY ACCESS: ACTIVE" : "SECURITY ACCESS: NONE";
        char line2[48];
        if (badge == SasSectorBadge::ACTIVE) {
            snprintf(line2, sizeof(line2), "VIN %s  SEEDS %u  SHOTS %u/16",
                     bootInfo.vin,
                     static_cast<unsigned>(bootInfo.seedsSolved),
                     static_cast<unsigned>(bootInfo.freeShotsLeft));
        } else if (bootInfo.hollowNoSeeds) {
            snprintf(line2, sizeof(line2), "AUTHORIZE VIA TIS");
        } else {
            snprintf(line2, sizeof(line2), "CARD %s", sasCardBadgeDetailText(bootInfo));
        }
        tech2ShowToast(line1, line2, 4500UL);
        Serial.printf("[T2 SAS] Card @UPPER_NVRAM: %s | %s\n", g_sasBannerLine1, g_sasBannerLine2);
    }
    if (psosOutcome == PsosCheckOutcome::POST_REPAIR_TOAST) {
        drawPsosStatusCard("TECH2WIN BIN REPAIRED - PSOS RESTORED & REBOOTED",
                           "KC_PSOSCODE CRC32 VERIFIED  |  SAS UPPER_NVRAM UNTOUCHED",
                           0x07E0U);
        tech2ShowToast("TECH2WIN BIN REPAIRED - PSOS RESTORED & REBOOTED",
                       "0x007CAA2E..0x007E425B & HEADER RESTORED",
                       6500UL);
        for (int w = 0; w < 5; w++) {
            sendTech2ModemHeartbeat(millis(), true);
            delay(400);
        }
        g_sasBannerUntilMs = (millis() + 6500UL) | 1UL;
    } else if (psosOutcome == PsosCheckOutcome::REPAIR_FAILED) {
        const char* sub = psosFailDetail[0] ? psosFailDetail : "VERIFY SD WRITE LOCK / FAT32 CARD";
        drawPsosStatusCard("TECH2 BIN REPAIR FAILED - CHECK SD", sub, 0xF800U);
        tech2ShowToast("TECH2 BIN REPAIR FAILED - CHECK SD", sub, 8000UL);
        g_sasBannerColor = 0xF800U;
        for (int w = 0; w < 6; w++) {
            sendTech2ModemHeartbeat(millis(), true);
            delay(400);
        }
        g_sasBannerUntilMs = (millis() + 8000UL) | 1UL;
    }
    if (!cardOk) {
        g_bootFailed = true;
        snprintf(g_failMsg1, sizeof(g_failMsg1), "Missing PCMCIA card .bin in /tech2/");
        snprintf(g_failMsg2, sizeof(g_failMsg2), "Place /tech2/Saab 148.bin on SD card");
        renderFrame();
        return;
    }

    Serial.printf("[T2] Loaded eprom.bin (256KB) & %s (%lu bytes) | SD=%lu MHz | PCMCIA=%lu KB (%lu slots)\n",
                  g_cardPath, static_cast<unsigned long>(g_cardLen),
                  static_cast<unsigned long>(sdHzUsed / 1000000UL),
                  static_cast<unsigned long>((cacheSlots * PAGE_SIZE) / 1024UL),
                  static_cast<unsigned long>(cacheSlots));

    g_candiLoaded = loadCandiFromSdOrCard();
    g_cardFilePos = 0xFFFFFFFFUL;
    g_bootSplashReached = false;
    g_candiActive = false;
    Serial.printf("[T2] CANdi 68331 ROM: %s\n", g_candiLoaded ? "LOADED (64 KB)" : "UNAVAILABLE");

    initTech2Hardware();

    // 1. Cold-init CANdi CPU 1 (run ~100k MC68331 steps before Tech 2 starts)
    if (g_candiLoaded) {
        for (int c = 0; c < 3; c++) g_io->candiCan[c].reset();
        g_io->candiPeriph.reset();
        g_activeCpu = 1U;
        memset(g_ctxCandi, 0, ctxSz);
        m68k_set_context(g_ctxCandi);
        m68k_init();
        m68k_set_int_ack_callback(t2_int_ack_callback);
        m68k_set_cpu_type(M68K_CPU_TYPE_68EC020);
        m68k_pulse_reset();
        m68k_set_reg(M68K_REG_SP, 0x0013FFFCUL);
        m68k_set_reg(M68K_REG_PC, CANDI_ENTRY_PC);
        m68k_set_reg(M68K_REG_SR, 0x2700U);
        m68k_set_reg(M68K_REG_VBR, 0x00000000UL);
        uint64_t initCyc = 0ULL;
        for (int i = 0; i < 200; i++) {
            g_io->candiPeriph.advance(initCyc);
            m68k_set_irq(candi_compute_irq());
            initCyc += static_cast<uint64_t>(max(1, m68k_execute(4000)));
        }
        g_io->candiPeriph.advance(initCyc);
        g_candiInitCycles = initCyc;
        m68k_get_context(g_ctxCandi);
        Serial.printf("[T2] CANdi cold-init: pc=%08lX sp=%08lX sr=%04lX sci_br=%u sccr1=%04X\n",
                      static_cast<unsigned long>(m68k_get_reg(nullptr, M68K_REG_PC)),
                      static_cast<unsigned long>(m68k_get_reg(nullptr, M68K_REG_SP)),
                      static_cast<unsigned long>(m68k_get_reg(nullptr, M68K_REG_SR) & 0xFFFFU),
                      static_cast<unsigned>(g_io->candiPeriph.word(0x308U) & 0x1FFFU),
                      static_cast<unsigned>(g_io->candiPeriph.word(0x30AU)));
    }

    // 2. Reset Tech 2 Main CPU 0 cleanly with zeroed context (preserve Musashi callbacks)
    g_activeCpu = 0U;
    memset(g_ctxTech2, 0, ctxSz);
    m68k_set_context(g_ctxTech2);
    m68k_init();
    m68k_set_int_ack_callback(t2_int_ack_callback);
    m68k_set_cpu_type(M68K_CPU_TYPE_68EC020);
    m68k_pulse_reset();
    dbg_sp = m68k_get_reg(nullptr, M68K_REG_SP);
    dbg_pc = m68k_get_reg(nullptr, M68K_REG_PC);
    dbg_sr = m68k_get_reg(nullptr, M68K_REG_SR) & 0xFFFFU;
    m68k_get_context(g_ctxTech2);

    Serial.printf("[T2] Free PSRAM=%lu KB | Free SRAM=%lu KB\n",
                  static_cast<unsigned long>(ESP.getFreePsram() / 1024U),
                  static_cast<unsigned long>(ESP.getFreeHeap() / 1024U));

    sendTech2ModemHeartbeat(millis(), true);
    cpu_running = true;
    xTaskCreatePinnedToCore(tech2CpuTask, "t2_dual_cpu", 10240, nullptr, 3, nullptr, 0);

    renderFrame();
    ui_dirty = false;
}

void tech2ModeLoop() {
    static uint32_t s_lastFrameMs      = 0U;
    static uint32_t s_lastHbMs         = 0U;
    static uint32_t s_lastStatMs       = 0U;
    static uint32_t s_lastSeenMs       = 0U;
    static uint32_t s_lastRelMs        = 0U;
    static int      s_candBtn          = -1;
    static uint32_t s_candSinceMs      = 0U;
    static uint8_t  s_missPolls        = 0U;
    static bool     s_toggleWaitRel    = false;
    static uint32_t s_exitPressStartMs = 0U;
    static uint32_t s_lastExitUiMs     = 0U;
    static uint8_t  s_lastSentCode     = 0xFEU;
    static uint32_t s_lastSentMs       = 0U;
    static uint32_t s_leftDownMs       = 0U;
    static uint32_t s_rightDownMs      = 0U;
    static bool     s_prevBtnLeft      = false;
    static bool     s_prevBtnRight     = false;
    static bool     s_leftExitFired    = false;
    static int      s_quitCandBtn      = -1;
    static uint32_t s_quitCandMs       = 0U;
    static uint8_t  s_quitMissPolls    = 0U;
    static uint32_t s_quitSeenMs       = 0U;
    static bool     s_waitFingerLift   = false;
    static uint8_t  s_noTouchPolls     = 0U;
    static uint32_t s_lastAnyTouchMs   = 0U;
    static char     s_serBuf[32]{};
    static uint8_t  s_serIdx           = 0U;

    const uint32_t now = millis();

    auto sendKeyLogged = [&](const char* src, uint8_t code) {
        push_tech2_key(code);
        Serial.printf("[T2 KEY] src=%s code=0x%02X menu_idx=%u\n",
                      src, static_cast<unsigned>(code), static_cast<unsigned>(readGuestMenuIdx()));
    };

    // 0. Non-blocking USB Serial diagnostic commands
    while (Serial.available() > 0) {
        const char ch = static_cast<char>(Serial.read());
        if (ch == '\r' || ch == '\n') {
            if (s_serIdx > 0U) {
                s_serBuf[s_serIdx] = '\0';
                if (strcasecmp(s_serBuf, "icm2") == 0 || strcasecmp(s_serBuf, "quit") == 0) {
                    exitTech2ToIcm2();
                } else if (strcasecmp(s_serBuf, "enter") == 0) {
                    sendKeyLogged("serial:enter", resolveTech2Key(KEY_V_SMART_ENT));
                } else if (strcasecmp(s_serBuf, "exit") == 0) {
                    sendKeyLogged("serial:exit", 0x01U);
                } else if (strcasecmp(s_serBuf, "up") == 0) {
                    sendKeyLogged("serial:up", 0x09U);
                } else if (strcasecmp(s_serBuf, "down") == 0) {
                    sendKeyLogged("serial:down", 0x0CU);
                } else if (strcasecmp(s_serBuf, "left") == 0) {
                    sendKeyLogged("serial:left", 0x0BU);
                } else if (strcasecmp(s_serBuf, "right") == 0) {
                    sendKeyLogged("serial:right", 0x0DU);
                } else if (strcasecmp(s_serBuf, "yes") == 0) {
                    sendKeyLogged("serial:yes", 0x0EU);
                } else if (strcasecmp(s_serBuf, "no") == 0) {
                    sendKeyLogged("serial:no", 0x14U);
                } else if (strcasecmp(s_serBuf, "help") == 0) {
                    sendKeyLogged("serial:help", 0x19U);
                } else if (strcasecmp(s_serBuf, "sf1") == 0) {
                    sendKeyLogged("serial:sf1", 0x0AU);
                } else if (s_serBuf[0] >= '0' && s_serBuf[0] <= '9' && s_serBuf[1] == '\0') {
                    static constexpr uint8_t kDigitCodes[10] = {
                        0x18U, 0x04U, 0x13U, 0x17U, 0x03U, 0x12U, 0x16U, 0x02U, 0x11U, 0x15U
                    };
                    sendKeyLogged(s_serBuf, kDigitCodes[s_serBuf[0] - '0']);
                } else if (strcasecmp(s_serBuf, "mode") == 0) {
                    overlay_mode = static_cast<OverlayMode>((overlay_mode + 1U) % 3U);
                    ui_dirty = true;
                }
                s_serIdx = 0U;
            }
        } else if (ch >= 0x20 && s_serIdx < (sizeof(s_serBuf) - 1U)) {
            s_serBuf[s_serIdx++] = ch;
        }
    }

    // 1. Poll C6 UART bridge & pump CANdi TX requests -> C6_1 / C6_2
    if (g_t2Router) {
        g_t2Router->poll(onTech2UartPacket, nullptr);

        CandiCanTxReq req{};
        for (int n = 0; n < 32; n++) {
            bool got = false;
            taskENTER_CRITICAL(&g_canMux);
            got = g_io->candiTxQ.pop(req);
            taskEXIT_CRITICAL(&g_canMux);
            if (!got) break;

            IcmCanFramePayload f{};
            f.can_id      = req.canId;
            f.ts_ms       = req.ticket;
            f.dlc         = req.dlc;
            memcpy(f.data, req.data, 8);
            // Local S3 loopback ONLY while the S3 Icm2Emulator owns the ICM2 role (Active). In OFF /
            // Passive the request goes to the physical I-Bus so a fitted factory ICM2 answers.
            const bool isLocalIcm2 = (req.controller == 2U && req.canId == 0x247U && icm2S3ResponderActive());
            const bool isFunc101   = (req.controller == 2U && req.canId == 0x101U);
            if (isLocalIcm2) {
                // Immediate local TX ACK + local S3 loopback to Icm2Emulator (no duplicate 0x247 on physical bus)
                CanTxAckEvt ackEv{ 2U, req.ticket, 1U };
                taskENTER_CRITICAL(&g_canMux);
                g_io->candiAckQ.push(ackEv);
                taskEXIT_CRITICAL(&g_canMux);
                icm2CoexistTeeToolIbusTx(req.canId, req.dlc, req.data);
                can_tx_cnt = can_tx_cnt + 1U;
                continue;
            }
            if (isFunc101) {
                icm2CoexistTeeToolIbusTx(req.canId, req.dlc, req.data);
                if (!c2_link_ok) {
                    CanTxAckEvt ackEv{ 2U, req.ticket, 1U };
                    taskENTER_CRITICAL(&g_canMux);
                    g_io->candiAckQ.push(ackEv);
                    taskEXIT_CRITICAL(&g_canMux);
                }
            }
            // Strict bus-tagged COBS routing (zero CAN-ID guessing: controller 2 -> I-Bus, controller 0 -> P-Bus)
            if (req.controller == 2U) {
                const bool ibusIdle = (g_t2LastIbusExtRxMs == 0U) ||
                                      (icm_elapsed_ms(now, g_t2LastIbusExtRxMs) > 500UL);
                const bool newIbusChannel = (req.canId >= 0x240U && req.canId <= 0x25FU && req.canId != g_t2LastIbusDiagId);
                if (req.canId >= 0x240U && req.canId <= 0x25FU) {
                    g_t2LastIbusDiagId = req.canId;
                }
                if (req.hvWake) {
                    // Explicit CANdi 12V HVWU request (e.g. 0x100, 0x141 CIM, 0x162 MIU)
                    f.frame_flags = static_cast<uint8_t>(ICM_CAN_FLAG_SLCAN_INJ | ICM_CAN_FLAG_HV_WAKE |
                                                         ICM_CAN_FLAG_HV_SKIP_IF_AWAKE | ICM_CAN_FLAG_TX_ACK_REQ);
                } else if (ibusIdle && newIbusChannel && c2_link_ok) {
                    // On-demand TH8056 12V HVWU whenever ESP32_Tech2 opens an I-Bus channel while I-Bus is asleep
                    IcmCanFramePayload wakeF{};
                    wakeF.bus_id      = ICM_BUS_IBUS;
                    wakeF.frame_flags = static_cast<uint8_t>(ICM_CAN_FLAG_SLCAN_INJ | ICM_CAN_FLAG_HV_WAKE |
                                                             ICM_CAN_FLAG_HV_SKIP_IF_AWAKE);
                    wakeF.can_id      = (req.canId == 0x241U) ? 0x141U
                                      : ((req.canId == 0x246U) ? 0x162U : 0x100U);
                    wakeF.ts_ms       = now;
                    wakeF.dlc         = 8U;
                    g_t2Router->send(ICM_NODE_C6_IBUS_RTC, ICM_MSG_CAN_FRAME, ICM_FLAG_HIGH_PRIO, &wakeF, sizeof(wakeF));
                }
            }
            if ((f.frame_flags & ICM_CAN_FLAG_HV_WAKE) == 0U) {
                f.frame_flags = static_cast<uint8_t>(ICM_CAN_FLAG_SLCAN_INJ) |
                                ((isFunc101 && !c2_link_ok) ? 0U : static_cast<uint8_t>(ICM_CAN_FLAG_TX_ACK_REQ));
            }
            f.bus_id = (req.controller == 2U) ? ICM_BUS_IBUS : ICM_BUS_PBUS;
            const uint8_t dst = (req.controller == 2U) ? ICM_NODE_C6_IBUS_RTC : ICM_NODE_C6_PBUS_HPD;
            g_t2Router->send(dst, ICM_MSG_CAN_FRAME, ICM_FLAG_HIGH_PRIO, &f, sizeof(f));
            can_tx_cnt = can_tx_cnt + 1U;
        }

        // Key-OFF sleep compliance: never hold the VNMF/0x627 awake just because the Tech 2 UI runs;
        // only real 0x247/0x101 diagnostic traffic refreshes the emulator's 8 s bus-activity timer.
        icm2CoexistTick(false, false);

        if (c2_link_ok && g_c2LastRxMs != 0U && icm_elapsed_ms(now, g_c2LastRxMs) > 2500UL) {
            c2_link_ok = false;
        }
        if (c1_link_ok && g_c1LastRxMs != 0U && icm_elapsed_ms(now, g_c1LastRxMs) > 2500UL) {
            c1_link_ok = false;
        }

        if ((now - s_lastHbMs) >= 400UL) {
            s_lastHbMs = now;
            sendTech2ModemHeartbeat(now, true);
        } else {
            g_t2Router->serviceTx();
        }
        serviceTech2SidOverride(now);
    }

    // 2. Persist SSA security access / SPS NVRAM writes directly to .bin @ UPPER_NVRAM ("r+")
    if (!g_bootFailed && g_io && g_io->ssa.dirty &&
        !g_io->ssa.hasProg && !g_io->ssa.hasPending && ssa_nvram &&
        (now - g_io->ssa.lastWriteMs) >= 350UL) {
        const uint64_t t0 = static_cast<uint64_t>(esp_timer_get_time());
        flushDirtyCardCache();
        const uint64_t dt = static_cast<uint64_t>(esp_timer_get_time()) - t0;
        g_sdStallUs = g_sdStallUs + dt;
    }

    // 3. Touch + physical buttons + Quit confirmation modal
    int16_t rawX = 0, rawY = 0;
    const uint8_t touchPts = g_displayHw.getTouchPoints(rawX, rawY);
    const bool anyFinger   = (touchPts > 0U);
    const bool touched     = (touchPts == 1U);
    const bool btnLeft     = (digitalRead(PIN_BTN_LEFT) == LOW);
    const bool btnRight    = (digitalRead(PIN_BTN_RIGHT) == LOW);

    if (anyFinger) {
        s_lastAnyTouchMs = now;
        s_noTouchPolls   = 0U;
    } else {
        if (s_noTouchPolls < 255U) s_noTouchPolls++;
        if (s_waitFingerLift && s_noTouchPolls >= 5U && (now - s_lastAnyTouchMs) >= 65UL) {
            s_waitFingerLift = false;
            s_lastRelMs      = now;
        }
    }

    if (g_bootFailed) {
        if ((anyFinger && rawY >= 210) || btnLeft || btnRight) {
            ESP.restart();
        }
        delay(20);
        return;
    }

    const int16_t localY = static_cast<int16_t>(rawY - TOP_CROP_PIXELS);

    if (g_quitModalOpen) {
        if (g_quitModalWaitRel) {
            if (!anyFinger && !btnLeft && !btnRight) {
                s_quitMissPolls++;
                if (s_quitMissPolls >= 3U) {
                    g_quitModalWaitRel = false;
                    s_quitMissPolls    = 0U;
                    g_quitHeldBtn      = -1;
                    s_quitCandBtn      = -1;
                    s_lastRelMs        = now;
                    ui_dirty           = true;
                }
            } else {
                s_quitMissPolls = 0U;
            }
        } else {
            int qHit = -1;
            if (touched && localY >= 0 && localY < T2_VIEW_H) {
                for (int i = 0; i < 2; i++) {
                    const TouchButton& qb = kQuitBtns[i];
                    if (rawX >= qb.x && rawX < (qb.x + qb.w) &&
                        localY >= qb.y && localY < (qb.y + qb.h)) {
                        qHit = i;
                        break;
                    }
                }
            }

            if (g_quitHeldBtn >= 0) {
                if (qHit == g_quitHeldBtn) {
                    s_quitMissPolls = 0U;
                    s_quitSeenMs    = now;
                } else {
                    s_quitMissPolls++;
                    if (s_quitMissPolls >= 4U && (now - s_quitSeenMs) >= TOUCH_REL_DEB_MS) {
                        const int8_t releasedBtn = g_quitHeldBtn;
                        g_quitHeldBtn   = -1;
                        s_quitMissPolls = 0U;
                        if (releasedBtn == 1) {
                            exitTech2ToIcm2();
                            return;
                        }
                        g_quitModalOpen    = false;
                        g_quitModalWaitRel = true;
                        s_lastRelMs        = now;
                        ui_dirty           = true;
                    }
                }
            } else if (qHit >= 0) {
                if (qHit != s_quitCandBtn) {
                    s_quitCandBtn = qHit;
                    s_quitCandMs  = now;
                } else if ((now - s_quitCandMs) >= 14UL) {
                    g_quitHeldBtn   = static_cast<int8_t>(qHit);
                    s_quitCandBtn   = -1;
                    s_quitMissPolls = 0U;
                    s_quitSeenMs    = now;
                    ui_dirty        = true;
                }
            } else {
                s_quitCandBtn = -1;
            }

            if (btnLeft && !s_prevBtnLeft) {
                g_quitModalOpen    = false;
                g_quitModalWaitRel = true;
                g_quitHeldBtn      = -1;
                ui_dirty           = true;
            } else if (btnRight && !s_prevBtnRight) {
                exitTech2ToIcm2();
                return;
            }
        }
        s_prevBtnLeft  = btnLeft;
        s_prevBtnRight = btnRight;
    } else if (g_quitModalWaitRel) {
        if (!anyFinger && !btnLeft && !btnRight) {
            s_quitMissPolls++;
            if (s_quitMissPolls >= 3U) {
                g_quitModalWaitRel = false;
                s_quitMissPolls    = 0U;
                s_lastRelMs        = now;
            }
        } else {
            s_quitMissPolls = 0U;
        }
        s_prevBtnLeft  = btnLeft;
        s_prevBtnRight = btnRight;
    } else if (g_settingsModalOpen) {
        if (cpu_running) {
            pauseTech2CpuForModal();
        }
        if (g_sasVirginArmUntilMs != 0U && static_cast<int32_t>(now - g_sasVirginArmUntilMs) >= 0) {
            g_sasVirginArmUntilMs = 0U;
            g_sasStatusMsg[0]     = '\0';
            ui_dirty              = true;
        }

        auto applyDraggedSlider = [&](uint8_t which, int16_t touchX) {
            const int trackPos = constrain(static_cast<int>(touchX), 125, 355) - 125;
            if (which == 1U && g_viewMode == T2_VMODE_NORMAL) {
                const int span = static_cast<int>(T2_BTN_SCALE_MAX_PCT) - static_cast<int>(T2_BTN_SCALE_MIN_PCT);
                const uint8_t newSz = static_cast<uint8_t>(constrain(
                    static_cast<int>(T2_BTN_SCALE_MIN_PCT) + (trackPos * span + 115) / 230,
                    static_cast<int>(T2_BTN_SCALE_MIN_PCT),
                    static_cast<int>(T2_BTN_SCALE_MAX_PCT)));
                if (newSz != g_overlayBtnScalePct) {
                    g_overlayBtnScalePct = newSz;
                    g_settingsNvsDirty   = true;
                    ui_dirty             = true;
                }
            } else if (which == 2U) {
                const uint8_t newAlpha = static_cast<uint8_t>(constrain(10 + (trackPos * 85 + 115) / 230, 10, 95));
                if (newAlpha != g_overlayAlphaPct) {
                    g_overlayAlphaPct  = newAlpha;
                    g_settingsNvsDirty = true;
                    ui_dirty           = true;
                }
            } else if (which == 3U) {
                const int span = static_cast<int>(T2_BRT_MAX_PCT) - static_cast<int>(T2_BRT_MIN_PCT);
                const uint8_t newBrt = static_cast<uint8_t>(constrain(
                    static_cast<int>(T2_BRT_MIN_PCT) + (trackPos * span + 115) / 230,
                    static_cast<int>(T2_BRT_MIN_PCT),
                    static_cast<int>(T2_BRT_MAX_PCT)));
                if (newBrt != g_overlayBrtPct) {
                    g_overlayBrtPct    = newBrt;
                    g_settingsNvsDirty = true;
                    applyTech2BrightnessLive(g_overlayBrtPct);
                    ui_dirty           = true;
                }
            }
        };

        if (g_settingsWaitRel) {
            if (!anyFinger && !btnLeft && !btnRight) {
                g_settingsWaitRel    = false;
                g_settingsSliderDrag = 0U;
                s_lastRelMs          = now;
            }
        } else if (touched && localY >= 0 && localY < T2_VIEW_H) {
            if (g_sasSubMenuOpen) {
                if ((now - s_lastRelMs) >= 130UL) {
                    if (rawX >= 68 && rawX <= 156 && localY >= 10 && localY <= 40) {
                        // < BACK to OVERLAY SETTINGS
                        g_sasSubMenuOpen      = false;
                        g_sasVirginArmUntilMs = 0U;
                        g_settingsWaitRel     = true;
                        ui_dirty              = true;
                    } else if (rawX >= 70 && rawX <= 236 && localY >= 160 && localY <= 198) {
                        // [ APPLY SAS ] live hot-patch
                        tech2ExecuteLiveSasHotPatch(false);
                        g_settingsWaitRel = true;
                    } else if (rawX >= 244 && rawX <= 410 && localY >= 160 && localY <= 198) {
                        // 2-tap confirmed [ VIRGINIZE ]
                        const bool armed = (g_sasVirginArmUntilMs != 0U) &&
                                           (static_cast<int32_t>(g_sasVirginArmUntilMs - now) > 0);
                        if (!armed) {
                            g_sasVirginArmUntilMs = (now + 3500UL) | 1UL;
                            snprintf(g_sasStatusMsg, sizeof(g_sasStatusMsg),
                                     "TAP CONFIRM WITHIN 3S TO CLEAR SEC_VAULT.BIN");
                            ui_dirty = true;
                        } else {
                            tech2ExecuteLiveSasHotPatch(true);
                        }
                        g_settingsWaitRel = true;
                    } else if (rawX >= 70 && rawX <= 410 && localY >= 200 && localY <= 231) {
                        // [ DONE (RESUME TECH 2) ] -> commit dirty NVS once & unpause 68k CPU
                        closeTech2SettingsModalAndResume();
                        g_quitModalWaitRel = true;
                        s_quitMissPolls    = 0U;
                    }
                }
            } else if (g_settingsSliderDrag != 0U) {
                applyDraggedSlider(g_settingsSliderDrag, rawX);
            } else if (rawX >= 118 && rawX <= 362 && localY >= 67 && localY <= 98 &&
                       g_viewMode == T2_VMODE_NORMAL) {
                g_settingsSliderDrag = 1U;
                applyDraggedSlider(1U, rawX);
            } else if (rawX >= 118 && rawX <= 362 && localY >= 110 && localY <= 141) {
                g_settingsSliderDrag = 2U;
                applyDraggedSlider(2U, rawX);
            } else if (rawX >= 118 && rawX <= 362 && localY >= 153 && localY <= 184) {
                g_settingsSliderDrag = 3U;
                applyDraggedSlider(3U, rawX);
            } else if ((now - s_lastRelMs) >= 130UL) {
                if (localY >= 28 && localY <= 56) {
                    // Layout Mode: strictly NORMAL vs TINY TECH2 (dirty in RAM only; NVS committed once on close)
                    if (rawX >= 74 && rawX <= 236 && g_viewMode != T2_VMODE_NORMAL) {
                        g_viewMode         = T2_VMODE_NORMAL;
                        held_btn_idx       = -1;
                        flash_btn_idx      = -1;
                        g_settingsNvsDirty = true;
                        g_settingsWaitRel  = true;
                        ui_dirty           = true;
                    } else if (rawX >= 244 && rawX <= 406 && g_viewMode != T2_VMODE_TINY_TECH2) {
                        g_viewMode         = T2_VMODE_TINY_TECH2;
                        held_btn_idx       = -1;
                        flash_btn_idx      = -1;
                        g_settingsNvsDirty = true;
                        g_settingsWaitRel  = true;
                        ui_dirty           = true;
                    }
                } else if (localY >= 67 && localY <= 98 && g_viewMode == T2_VMODE_NORMAL) {
                    // BUTTON SIZE [-] / [+]
                    if (rawX >= 72 && rawX <= 116) {
                        const uint8_t nextSz = static_cast<uint8_t>(max<int>(T2_BTN_SCALE_MIN_PCT, static_cast<int>(g_overlayBtnScalePct) - 5));
                        if (nextSz != g_overlayBtnScalePct) {
                            g_overlayBtnScalePct = nextSz;
                            g_settingsNvsDirty   = true;
                        }
                        g_settingsWaitRel = true;
                        ui_dirty          = true;
                    } else if (rawX >= 364 && rawX <= 408) {
                        const uint8_t nextSz = static_cast<uint8_t>(min<int>(T2_BTN_SCALE_MAX_PCT, static_cast<int>(g_overlayBtnScalePct) + 5));
                        if (nextSz != g_overlayBtnScalePct) {
                            g_overlayBtnScalePct = nextSz;
                            g_settingsNvsDirty   = true;
                        }
                        g_settingsWaitRel = true;
                        ui_dirty          = true;
                    }
                } else if (localY >= 110 && localY <= 141) {
                    // TRANSPARENCY / OPACITY [-] / [+]
                    if (rawX >= 72 && rawX <= 116) {
                        const uint8_t nextA = static_cast<uint8_t>(max(10, static_cast<int>(g_overlayAlphaPct) - 5));
                        if (nextA != g_overlayAlphaPct) {
                            g_overlayAlphaPct  = nextA;
                            g_settingsNvsDirty = true;
                        }
                        g_settingsWaitRel = true;
                        ui_dirty          = true;
                    } else if (rawX >= 364 && rawX <= 408) {
                        const uint8_t nextA = static_cast<uint8_t>(min(95, static_cast<int>(g_overlayAlphaPct) + 5));
                        if (nextA != g_overlayAlphaPct) {
                            g_overlayAlphaPct  = nextA;
                            g_settingsNvsDirty = true;
                        }
                        g_settingsWaitRel = true;
                        ui_dirty          = true;
                    }
                } else if (localY >= 153 && localY <= 184) {
                    // BRIGHTNESS [-] / [+]
                    if (rawX >= 72 && rawX <= 116) {
                        const uint8_t nextB = static_cast<uint8_t>(max<int>(T2_BRT_MIN_PCT, static_cast<int>(g_overlayBrtPct) - 5));
                        if (nextB != g_overlayBrtPct) {
                            g_overlayBrtPct    = nextB;
                            g_settingsNvsDirty = true;
                            applyTech2BrightnessLive(g_overlayBrtPct);
                        }
                        g_settingsWaitRel = true;
                        ui_dirty          = true;
                    } else if (rawX >= 364 && rawX <= 408) {
                        const uint8_t nextB = static_cast<uint8_t>(min<int>(T2_BRT_MAX_PCT, static_cast<int>(g_overlayBrtPct) + 5));
                        if (nextB != g_overlayBrtPct) {
                            g_overlayBrtPct    = nextB;
                            g_settingsNvsDirty = true;
                            applyTech2BrightnessLive(g_overlayBrtPct);
                        }
                        g_settingsWaitRel = true;
                        ui_dirty          = true;
                    }
                } else if (localY >= 189 && localY <= 229) {
                    if (rawX >= 74 && rawX <= 236) {
                        // Open in-overlay SAS AUTH sub-menu
                        g_sasSubMenuOpen      = true;
                        g_sasVirginArmUntilMs = 0U;
                        tech2RefreshSasPanelInfo(true);
                        g_settingsWaitRel     = true;
                        ui_dirty              = true;
                    } else if (rawX >= 244 && rawX <= 406) {
                        // [ DONE ] -> commit dirty overlay settings to NVS ONCE & resume 68k CPU
                        closeTech2SettingsModalAndResume();
                        g_quitModalWaitRel = true;
                        s_quitMissPolls    = 0U;
                    }
                }
            }
        } else {
            if (g_settingsSliderDrag != 0U) {
                // Do NOT write NVS on slider release; defer until OVERLAY SETTINGS closes
                g_settingsSliderDrag = 0U;
                s_lastRelMs          = now;
            }
            if ((btnLeft && !s_prevBtnLeft) || (btnRight && !s_prevBtnRight)) {
                if (g_sasSubMenuOpen && btnLeft && !s_prevBtnLeft) {
                    g_sasSubMenuOpen      = false;
                    g_sasVirginArmUntilMs = 0U;
                    ui_dirty              = true;
                } else {
                    closeTech2SettingsModalAndResume();
                    g_quitModalWaitRel = true;
                    s_quitMissPolls    = 0U;
                }
            }
        }
        s_prevBtnLeft  = btnLeft;
        s_prevBtnRight = btnRight;
    } else {
        int hitIdx = -1;
        if (touched && localY >= 0 && localY < T2_VIEW_H) {
            hitIdx = findTouchedButton(rawX, localY);
        }

        if (held_btn_idx >= 0) {
            int count = 0;
            const TouchButton* list = activeButtons(count);
            const bool validHeld = (held_btn_idx < count);
            if (validHeld && hitIdx == held_btn_idx) {
                s_missPolls  = 0U;
                s_lastSeenMs = now;
                const TouchButton& b = list[held_btn_idx];
                if (!s_toggleWaitRel) {
                    if (b.repeatable && static_cast<int32_t>(now - repeat_at_ms) >= 0) {
                        sendKeyLogged(b.label, resolveTech2Key(b.t2Code));
                        repeat_at_ms = now + REPEAT_CADENCE_MS;
                    }
                    if (b.t2Code == 0x01U) {
                        const uint32_t heldDur = now - s_exitPressStartMs;
                        if (heldDur >= EXIT_HOLD_MODAL_MS) {
                            g_quitModalOpen    = true;
                            g_quitModalWaitRel = true;
                            g_quitHeldBtn      = -1;
                            s_quitMissPolls    = 0U;
                            held_btn_idx       = -1;
                            flash_btn_idx      = -1;
                            g_exitHoldMs       = 0U;
                            ui_dirty           = true;
                        } else if ((now - s_lastExitUiMs) >= 120UL) {
                            g_exitHoldMs   = heldDur;
                            s_lastExitUiMs = now;
                            ui_dirty       = true;
                        }
                    }
                }
            } else {
                s_missPolls++;
                if (s_missPolls >= 5U && (now - s_lastSeenMs) >= TOUCH_REL_DEB_MS) {
                    held_btn_idx    = -1;
                    s_candBtn       = -1;
                    s_missPolls     = 0U;
                    s_toggleWaitRel = false;
                    s_lastRelMs     = now;
                    if (g_exitHoldMs > 0U && !btnLeft) {
                        g_exitHoldMs = 0U;
                    }
                    ui_dirty = true;
                }
            }
        } else {
            if (!s_waitFingerLift && hitIdx >= 0 && (now - s_lastRelMs) >= 110UL) {
                if (hitIdx != s_candBtn) {
                    s_candBtn     = hitIdx;
                    s_candSinceMs = now;
                } else if ((now - s_candSinceMs) >= 14UL) {
                    int count = 0;
                    const TouchButton* list = activeButtons(count);
                    const TouchButton& b    = list[hitIdx];
                    held_btn_idx     = hitIdx;
                    s_waitFingerLift = true;
                    s_noTouchPolls   = 0U;
                    s_lastAnyTouchMs = now;
                    s_candBtn        = -1;
                    s_missPolls      = 0U;
                    s_lastSeenMs     = now;
                    if (b.t2Code == KEY_V_TOGGLE) {
                        overlay_mode    = static_cast<OverlayMode>((overlay_mode + 1U) % 3U);
                        s_toggleWaitRel = true;
                        flash_btn_idx   = -1;
                        s_lastSentCode  = 0xFEU;
                    } else if (b.t2Code == KEY_V_EXIT_ICM2) {
                        g_quitModalOpen    = true;
                        g_quitModalWaitRel = true;
                        g_quitHeldBtn      = -1;
                        s_quitMissPolls    = 0U;
                        held_btn_idx       = -1;
                        flash_btn_idx      = -1;
                    } else if (b.t2Code == KEY_V_SETTINGS) {
                        openTech2SettingsModal(false);
                    } else if (b.t2Code == KEY_V_SAS_AUTH) {
                        openTech2SettingsModal(true);
                    } else {
                        const uint8_t code = resolveTech2Key(b.t2Code);
                        const bool locked  = !b.repeatable && (code == s_lastSentCode) &&
                                             ((now - s_lastSentMs) < SAME_KEY_LOCKOUT);
                        if (!locked) {
                            sendKeyLogged(b.label, code);
                            s_lastSentCode = code;
                            s_lastSentMs   = now;
                        }
                        flash_btn_idx  = hitIdx;
                        flash_until_ms = now + BTN_FLASH_MS;
                        if (b.repeatable) {
                            repeat_at_ms = now + REPEAT_INIT_MS;
                        }
                        if (b.t2Code == 0x01U) {
                            s_exitPressStartMs = now;
                            s_lastExitUiMs     = now;
                            g_exitHoldMs       = 1U;
                        }
                    }
                    ui_dirty = true;
                }
            } else if (hitIdx < 0 || s_waitFingerLift) {
                s_candBtn = -1;
            }
        }

        // 4. Physical Left/Right buttons (Left=EXIT, Hold Left 5s=Quit Modal, Right=ENTER)
        if (btnLeft && !s_prevBtnLeft) {
            s_leftDownMs    = now;
            s_lastExitUiMs  = now;
            s_leftExitFired = false;
            g_exitHoldMs    = 1U;
            ui_dirty        = true;
        } else if (btnLeft && !s_leftExitFired) {
            const uint32_t heldDur = now - s_leftDownMs;
            if (heldDur >= EXIT_HOLD_MODAL_MS) {
                s_leftExitFired    = true;
                g_quitModalOpen    = true;
                g_quitModalWaitRel = true;
                g_quitHeldBtn      = -1;
                s_quitMissPolls    = 0U;
                g_exitHoldMs       = 0U;
                ui_dirty           = true;
            } else if ((now - s_lastExitUiMs) >= 120UL) {
                g_exitHoldMs   = heldDur;
                s_lastExitUiMs = now;
                ui_dirty       = true;
            }
        } else if (!btnLeft && s_prevBtnLeft) {
            if (!s_leftExitFired && (now - s_leftDownMs) >= 20UL) {
                sendKeyLogged("phys:left", 0x01U);
            }
            if (held_btn_idx < 0) {
                g_exitHoldMs = 0U;
                ui_dirty     = true;
            }
        }
        if (btnRight && !s_prevBtnRight && (now - s_rightDownMs) >= 150UL) {
            s_rightDownMs = now;
            sendKeyLogged("phys:right", resolveTech2Key(KEY_V_SMART_ENT));
        }
        s_prevBtnLeft  = btnLeft;
        s_prevBtnRight = btnRight;
    }

    if (flash_btn_idx >= 0 && static_cast<int32_t>(now - flash_until_ms) >= 0) {
        flash_btn_idx = -1;
        ui_dirty      = true;
    }

    // 5. Render scaled LCD + overlay & check LCD text transitions (skip redundant SPI2 transfers)
    const bool lcdDue = sed.dirty && ((now - s_lastFrameMs) >= LCD_FRAME_MS);
    if (ui_dirty || lcdDue) {
        sed.dirty = false;
        if (!ui_dirty && g_lcdFrameValid && g_prevMono && g_t2Mono &&
            !g_bootFailed && sed.display_on && sed.data_wr > 0U &&
            g_exitHoldMs == 0U && !g_quitModalOpen && !g_settingsModalOpen && g_sasBannerUntilMs == 0U &&
            c2_link_ok == g_prevLinkC2Ok && c1_link_ok == g_prevLinkC1Ok &&
            static_cast<uint8_t>(overlay_mode) == g_prevOverlay &&
            g_prevQuitOpen == g_quitModalOpen && g_prevSettingsOpen == g_settingsModalOpen &&
            g_prevSasOpen == g_sasSubMenuOpen && g_prevAlphaPct == g_overlayAlphaPct &&
            g_prevBtnScale == g_overlayBtnScalePct && g_prevBrtPct == g_overlayBrtPct &&
            g_prevViewMode == static_cast<uint8_t>(g_viewMode)) {
            renderSed1335ToMono();
            if (memcmp(g_t2Mono, g_prevMono, 240U * 40U) == 0) {
                s_lastFrameMs = now;
            } else {
                ui_dirty = false;
                checkSplashAndDumpLcd();
                renderFrame(true);
                s_lastFrameMs = now;
            }
        } else {
            ui_dirty = false;
            checkSplashAndDumpLcd();
            renderFrame(false);
            s_lastFrameMs = now;
        }
    }

    if ((now - s_lastStatMs) >= 2000UL) {
        s_lastStatMs = now;
        checkSplashAndDumpLcd();
        const uint16_t hwFlags = t2_ram
            ? static_cast<uint16_t>((static_cast<uint16_t>(t2_ram[0x0FBC10U]) << 8) | t2_ram[0x0FBC11U])
            : 0U;
        const uint16_t tpuWord  = t2_sim ? sim_word(0x0E00U) : 0U;
        const uint16_t cierWord = t2_sim ? sim_word(OFF_CIER) : 0U;
        const uint16_t cisrWord = t2_sim ? sim_word(OFF_CISR) : 0U;
        Serial.printf("[T2 STAT] pc=%08lX cyc=%llu miss=%lu candi=%s hw=%04X sw6=%04X tpu=%04X cier=%04X cisr=%04X u2c=%lu c2u=%lu can=%lu/%lu keymap=%d kq=%lu/%lu lcd=%lu\n",
                      static_cast<unsigned long>(dbg_pc),
                      static_cast<unsigned long long>(total_cycles),
                      static_cast<unsigned long>(cache_misses),
                      g_candiActive ? "ACTIVE" : (g_candiLoaded ? "IDLE" : "OFF"),
                      static_cast<unsigned>(hwFlags),
                      static_cast<unsigned>(g_switchCols[6]),
                      static_cast<unsigned>(tpuWord),
                      static_cast<unsigned>(cierWord),
                      static_cast<unsigned>(cisrWord),
                      static_cast<unsigned long>(u2c_frames),
                      static_cast<unsigned long>(c2u_bytes),
                      static_cast<unsigned long>(can_tx_cnt),
                      static_cast<unsigned long>(can_rx_cnt),
                      card_keymap_active() ? 1 : 0,
                      static_cast<unsigned long>(key_consumed),
                      static_cast<unsigned long>(key_reads),
                      static_cast<unsigned long>(sed.data_wr));
    }

    delay(g_candiActive ? 1U : 4U);
}
