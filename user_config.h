#ifndef SAAB_ICM2_USER_CONFIG_H
#define SAAB_ICM2_USER_CONFIG_H

#include <stdbool.h>
#include <stdint.h>

// =============================================================================
// espTECH32 — USER CONFIGURATION FILE (shared ICM67 pin map)
// This Tech 2-only build uses the S3 display/touch/SD/UART pins and the C6 CAN +
// link pins below; ICM67-only settings (gauges, SID-HPD, O-Bus, etc.) are unused.
// Edit the sections below to match your display/touch panel and your
// ESP32-S3 / ESP32-C6 board pinout before compiling and flashing.
//
// NOTE:
//  - This public release contains NO proprietary GM/Saab ROMs and NO engine
//    immobilizer cipher tables.
//  - Set optional/unused pins to -1 where documented (such as TH8056 mode pins,
//    LCD backlight PWM, touch reset/int, or physical buttons).
//  - A FAT32 MicroSD card IS required on the ESP32-S3 (PIN_SD_CS).
// =============================================================================


// =============================================================================
// STEP 1: VEHICLE IDENTITY, UNITS & STARTUP BUS MODE
// =============================================================================

// 17-character placeholder VIN shown in diagnostics until read from the car or
// written via Tech 2. Replace with your own Saab VIN if desired.
#define USER_VEHICLE_VIN             "YS3FH49Y061000000"

// Units displayed on gauges and SID-HPD
#define UI_USE_FAHRENHEIT            1   // 1 = Fahrenheit (F) & PSI, 0 = Celsius (C)
#define UI_USE_IMPERIAL_MPG          1   // 1 = MPH / MPG (US),     0 = km/h / L/100km

// Default car-safe startup Bus Mode (can also be changed on the screen & saved in NVS):
//   0 = OFF          : Full 1:1 Virginized/Tech 2-marriable ICM2 + Virtual O-Bus
//   1 = ON - PASSIVE : RECOMMENDED DEFAULT. Listen-only telemetry, gauges & SID-HPD
//                      (only transmits when you explicitly press Window/QuickDtc controls)
//   2 = ON - ESP BTN : Passive + Saab factory SIDC/ESP/NightPanel/Custom broadcasts
//   3 = ON - FAKE    : Emulates a pre-married original ICM2 + auto 0x040->0x045 reply
#define DEFAULT_DEBUG_BUS_MODE       1
#define DEFAULT_BUS_TX_FLAGS         0x00U // Matches DEFAULT_DEBUG_BUS_MODE = 1 (passive)

// ICM2 Infotainment Radio Marriage defaults (used when DEBUG Mode == 0)
#define ICM2_DEFAULT_MARRIED         0       // 0 = Virginized out-of-the-box (marry with Tech 2)
#define ICM2_AUTO_MARRY_ON_FIRST_040 0       // 0 = Normal Tech 2 / CIM handshake, 1 = Auto-latch first 0x040
#define ICM2_MARRIAGE_SECRET         0x0000U // Optional saved 16-bit code A (0x0000 = unset)
#define ICM2_MARRIAGE_RESPONSE       0x0000U // Optional saved 16-bit code B (0x0000 = unset)

// Software-emulated Virtual O-Bus (keeps MOST/audio DTCs clear when no OEM AMP/ICM2 is fitted;
// NO physical MOST optical transceiver or audio hardware is required)
#define ENABLE_VIRTUAL_OBUS          1
#define VIRTUAL_OBUS_NODE_MASK       0x00FFU // Bits 0..7: EHU, CDF, AMP1, AMP2, CDCR, DVD, CU, DAB
// Editable Immobilizer Key / Cipher Block (extracted verbatim from ./IMMOCIPH.txt)
#define IMMO_KEY_12B                 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00
#define IMMO_MANUFACTURER_TAG        0x00, 0x00, 0x00, 0x00
#define IMMO_INIT_STATE_4B           0x00, 0x00, 0x00, 0x00
#define IMMO_RESP_PREFIX_4B          0x00, 0x00, 0x00, 0x00

#ifndef ENABLE_PBUS_IMMO_RESPONDER
#define ENABLE_PBUS_IMMO_RESPONDER   0  // Keep 0 with a stock CIM installed
#endif

static const uint8_t T8_BITMASK[9] = {
    0x00, 0x01, 0x02, 0x04, 0x08, 0x10, 0x20, 0x40, 0x80
};

static const uint8_t T8_KEY_SCHED[29] = {
    IMMO_KEY_12B,
    IMMO_MANUFACTURER_TAG,
    IMMO_KEY_12B, 0x00
};

static const uint8_t T8_INIT_STATE[4] = { IMMO_INIT_STATE_4B };

static const uint8_t T8_SBOX[256] = { 0x00 };

// =============================================================================
// STEP 2: DISPLAY PANEL & TOUCH CONTROLLER SELECTION (ESP32-S3)
// =============================================================================

// Select your SPI TFT controller IC:
//   1 = ST7796   (480x320 native, default)
//   2 = ILI9488  (480x320 native — note: set LCD_SPI_WRITE_FREQ to 40000000UL for ILI9488)
//   3 = ILI9341  (320x240 native — set NATIVE_W=240, NATIVE_H=320, WIDTH=320, HEIGHT=240, 40MHz)
//   4 = ST7789   (240x320 native — set WIDTH/HEIGHT to match your panel, 40MHz)
#define LCD_PANEL_DRIVER             1

#define ICM_LCD_NATIVE_W             320
#define ICM_LCD_NATIVE_H             480
#define ICM_LCD_ROTATION             3        // 0..3; 3 = Landscape 480x320 for Saab ICM2 orientation
#define ICM_LCD_WIDTH                480
#define ICM_LCD_HEIGHT               320
#define LCD_INVERT_COLORS            1        // 1 = IPS/panel color inversion ON, 0 = OFF
#define LCD_RGB_ORDER                0        // 0 = BGR (ST7796/ILI9488 standard), 1 = RGB
#define LCD_SPI_WRITE_FREQ           80000000UL // Drop to 40000000UL if using ILI9488/ILI9341 or jumper wires

// Dashboard bezel crop & on-screen navigation button sizing
#define TOP_CROP_PIXELS              15  // Top black mask for Saab 9-3 ICM2 bezel (set 0 for bare desk/case display)
#ifndef BOTTOM_NAV_BTN_W
#define BOTTOM_NAV_BTN_W             76  // Bottom [<] / [>] button width  (clamped 56..140 px)
#endif
#ifndef BOTTOM_NAV_BTN_H
#define BOTTOM_NAV_BTN_H             73  // Bottom [<] / [>] button height (clamped 48..96 px)
#endif

// Select your touchscreen controller:
//   0 = NONE             (No touchscreen / physical buttons only)
//   1 = FT5x06 / FT6336  (Capacitive I2C, address 0x38 — default)
//   2 = GT911            (Capacitive I2C, address 0x5D or 0x14)
//   3 = XPT2046          (Resistive SPI sharing SPI2 — requires PIN_TOUCH_CS >= 0)
#define TOUCH_DRIVER                 1
#define ICM_TOUCH_I2C_ADDR           0x38
#define ICM_TOUCH_I2C_HZ             400000UL
#define PIN_TOUCH_CS                 -1       // Only needed when TOUCH_DRIVER == 3 (XPT2046 SPI CS)


// =============================================================================
// STEP 3: ESP32-S3 MASTER PINOUT (LCD + REQUIRED MICROSD + TOUCH + UART)
//   IMPORTANT: A FAT32 MicroSD card IS REQUIRED on PIN_SD_CS.
//   Board setting in Arduino IDE: ESP32S3 Dev Module, PSRAM = "OPI PSRAM".
// =============================================================================

// Shared SPI2 Bus (FSPI IOMUX pins 11/12/13 support 80 MHz DMA cleanly)
#define PIN_SPI_SCK                  12
#define PIN_SPI_MOSI                 11
#define PIN_SPI_MISO                 13

// Required MicroSD Card Slot (shares SPI2 with LCD)
#define PIN_SD_CS                    7
#define ICM_SD_SPI_HZ                20000000UL
#define ICM_SD_FALLBACK_HZ           4000000UL

// SPI TFT Display Pins
#define PIN_LCD_CS                   10
#define PIN_LCD_DC                   9
#define PIN_LCD_RST                  14
#define PIN_LCD_BL                   8        // PWM backlight (-1 if wired directly to 3.3V)

// Capacitive Touch I2C Pins (ignored if TOUCH_DRIVER == 0 or 3)
#define PIN_CTP_SDA                  17
#define PIN_CTP_SCL                  18
#define PIN_CTP_RST                  16       // Set -1 if tied to 3.3V / LCD RST
#define PIN_CTP_INT                  15       // Set -1 if not wired

// Physical Navigation Buttons (active-LOW to GND with internal pull-up; set -1 if unused)
#ifdef __cplusplus
constexpr int PIN_BTN_LEFT  = 6;   // Back / CLEAR (<)
constexpr int PIN_BTN_RIGHT = 21;  // Enter / SELECT (>)
#else
#define PIN_BTN_LEFT   6
#define PIN_BTN_RIGHT  21
#endif

// Inter-MCU COBS UART1 Link to Node 2 (ESP32-C6 I-Bus)
#define PIN_S3_UART_RX               4        // Connects to Node 2 PIN_C6_2_S3_TX
#define PIN_S3_UART_TX               5        // Connects to Node 2 PIN_C6_2_S3_RX
#define UART_BRIDGE_BAUD             1000000UL // 1 Mbps (0% ESP32 clock error across S3 <-> C6_2 <-> C6_1)
#define ICM_UART_BAUD                UART_BRIDGE_BAUD


// =============================================================================
// STEP 4: NODE 2 (ESP32-C6 / c6_ibus_rtc) — 33.333 kbps I-BUS & OPTIONAL RTC
// =============================================================================

// Single-Wire CAN (33.333 kbps GMLAN I-Bus, e.g. TH8056KDC or NCV7356)
#define PIN_C6_2_IBUS_TX             4        // Transceiver TxD
#define PIN_C6_2_IBUS_RX             5        // Transceiver RxD

// 8-Pin TH8056 / NCV7356 Mode Control Pins:
//   MODE0=0, MODE1=0 : Sleep Mode (~30-60 uA; 5V RX comparator OFF; >6.6-7.9V HVW detector ON -> RXD LOW)
//   MODE0=0, MODE1=1 : High-Voltage Wake-Up TX Mode (~10-12.5V; used ONLY when explicitly waking a bus)
//   MODE0=1, MODE1=0 : High-Speed Mode (83.333 kbps wave-shaping bypass)
//   MODE0=1, MODE1=1 : Normal Mode (33.333 kbps 5V TX/RX)
//   Set BOTH to -1 if your transceiver is hardwired to Normal mode.
#define TH8056_MODE0_PIN             23
#define TH8056_MODE1_PIN             22
#define PIN_IBUS_TH8056_MODE0        TH8056_MODE0_PIN
#define PIN_IBUS_TH8056_MODE1        TH8056_MODE1_PIN

// Desk / Bench 5V-Only Sleep-Wake Fallback (keep 0 for 100% OEM Saab 9-3 car compliance):
//   0 = OEM Car Mode (DEFAULT): TH8056 enters true 0/0 Sleep (~30-60 uA) and wakes ONLY on a real
//       >6.6V-7.9V GMLAN High-Voltage Wakeup pulse on RXD followed by >=1 valid frame within 400 ms.
//       (On a 5V bench without HVW, wake via touchscreen tap or SYSTEM -> Bus Mode -> Advanced Mode.)
//   1 = 5V Bench Generator Mode: keeps TH8056 5V RX comparator active (1/1) while TWAI is quiesced
//       (TX held recessive HIGH, zero ACK) and runs the same RXD edge -> 400 ms Listen-Only validation.
#ifndef IBUS_BENCH_5V_SLEEP_WAKE
#define IBUS_BENCH_5V_SLEEP_WAKE     0
#endif

// Optional Battery-Backed I2C RTC (DS1339 / DS3231 at 0x68)
#define ENABLE_DS1339_RTC            1        // Set 0 if no external I2C RTC is connected
#define PIN_C6_2_RTC_SDA             20
#define PIN_C6_2_RTC_SCL             19
#define PIN_C6_2_RTC_SQW             18       // Set -1 if SQW/INT pin is not wired
#define DS1339_I2C_ADDR              0x68
#define DS1339_FORCE_TRICKLE_OFF     1        // Keep 1 for non-rechargeable CR2032 coin cells
#define BCM_RTC_SETTLE_MS            3500UL   // Settle delay after bus wake before writing BCM 0x670
#define BCM_RTC_RETRY_MS             2000UL   // Closed-loop retry interval until BCM 0x520 matches RTC

// UART Links & Status LED on Node 2 (ESP32-C6)
#define PIN_C6_2_S3_RX               2        // UART1 RX <- S3 PIN_S3_UART_TX
#define PIN_C6_2_S3_TX               3        // UART1 TX -> S3 PIN_S3_UART_RX
#define PIN_C6_2_LINK_TX             16       // UART0 TX -> Node 1 PIN_C6_1_LINK_RX
#define PIN_C6_2_LINK_RX             17       // UART0 RX <- Node 1 PIN_C6_1_LINK_TX
#define PIN_C6_2_HB_LED              15       // Heartbeat LED (-1 to disable)


// =============================================================================
// STEP 5: NODE 1 (ESP32-C6 / c6_pbus_hpd) — 500 kbps P-BUS & OPTIONAL SID-HPD
// =============================================================================

// 500 kbps High-Speed P-Bus CAN Transceiver (SN65HVD230 / VP230 / TJA1051T/3)
#define PIN_C6_1_PBUS_TX             0
#define PIN_C6_1_PBUS_RX             1

// Optional Top-Dash Saab SID-HPD 115.2 kbps Differential UART Display
#define ENABLE_SID_HPD               1        // Set 0 for standalone desk builds with no Saab SID unit
#define PIN_C6_1_HPD_TX              4
#define PIN_C6_1_HPD_RX              5
#define SID_HPD_BAUD                 115200UL
#define SID_HPD_BRT_GREEN_MAX        0x79U    // Max 384x64 green text brightness (0x18..0x79)
#define SID_HPD_BRT_ORANGE_MAX       0x79U    // Max 64x64 amber icon brightness (0x18..0x79)
#define SID_HPD_USE_RAW_TILES        0        // 0 = Native HPD objects + framebuffer mirror, 1 = Raw 64x8 tiles
#define SID_HPD_KEEPALIVE_MS         10000UL
#define SID_DEFAULT_PAGE             0U       // 0=D.T.E+MPG, 1=Fuel Avg, 2=Avg Spd, 3=Spd Warn, 4=Dist, 5=Date
#define SID_SPEED_WARN_MPH_DEF       75U
#define SID_SPEED_WARN_ENABLED_DEF   0        // SID Speed Warn defaults OFF (fresh + migrated NVS)
#define SAAB_93_TANK_LITERS          58.0f    // Saab 9-3 NG (9440) fuel tank capacity (58 L)
#define SAAB_93_TANK_GAL             (SAAB_93_TANK_LITERS / 3.785411784f)

// UART Link & Status LED on Node 1 (ESP32-C6)
#define PIN_C6_1_LINK_TX             16       // UART0 TX -> Node 2 PIN_C6_2_LINK_RX
#define PIN_C6_1_LINK_RX             17       // UART0 RX <- Node 2 PIN_C6_2_LINK_TX
#define PIN_C6_1_HB_LED              15       // Heartbeat LED (-1 to disable)


// =============================================================================
// STEP 6: OPTIONAL HARDWARE ADD-ONS (UNCOMMENT ONLY IF WIRED)
// =============================================================================

// --- Optional Physical Dash Buttons on ESP32-S3 (active-LOW to GND) ---
// #define PIN_OPT_BTN_ESP_OFF       1
// #define PIN_OPT_BTN_NIGHT_PANEL   2
// #define PIN_OPT_BTN_CLEAR         38
// #define PIN_OPT_BTN_CUSTOM_MENU   39
// #define PIN_OPT_BTN_MORE          40

// --- Optional ADC Sensors & Chime Buzzer ---
// #define PIN_OPT_AMBIENT_LIGHT_ADC 3        // S3 phototransistor ADC -> I-Bus 0x460
// #define BATT_VOLT_ADC_PIN         1        // S3 battery divider fallback (primary comes from I-Bus 0x060)
#define BATT_VOLT_ADC_SCALE          5.70f    // Divider ratio if BATT_VOLT_ADC_PIN is enabled
#define ENABLE_CHIME_SPEAKER         0        // Set 1 if wiring a PWM piezo/speaker on Node 2
// #define PIN_CHIME_OUT             7        // Node 2 speaker PWM output

// --- Optional SID Wake Output & Starter Relay on Node 1 (ESP32-C6) ---
// #define PIN_OPT_C6_1_HPD_WAKE     19       // Optional +5V SID Wake gate (ICM2 Pin 9)
// #define PIN_OPT_C6_1_STARTER_RELAY 3       // Active-HIGH starter relay output (forced LOW at boot)
#define PUSH_START_PBUS_CRANK_ENABLE 1        // 0 = GPIO starter relay only, 1 = verified P-Bus 0x245 ($28/$20) + 0x380 (CRANK)
#define PUSH_START_RPM_CUTOFF        650U     // Auto-stop cranking at >= 650 RPM (T8 opens R8 at 400-500 RPM)
#define PUSH_START_MAX_CRANK_MS      5000UL
#define PUSH_START_COOLDOWN_MS       3000UL
#define PUSH_START_CMD_PERIOD_MS     80UL
#define PUSH_START_CMD_TTL_MS        240UL


// =============================================================================
// STEP 7: OPTIONAL TRIONIC 8 CARD-7 LIVE RAM ADDRESSES & ADVANCED TUNING
// =============================================================================

// Gauge Alert Thresholds & Feature Defaults
#define COOLANT_WARN_F               240      // 115.6 C coolant over-temp warning
#define COOLANT_CLEAR_F              238
#define IAT_WARN_F                   165      // 73.9 C intake air temperature warning
#define IAT_CLEAR_F                  155
#define BOOST_PULL_START_PSI         1.5f
#define BOOST_PULL_END_PSI           0.5f
#define BOOST_PULL_HOLD_MS           1500UL
#define ENABLE_AUTO_DIM_SYNC_DEF     1
#define ENABLE_OVERTEMP_GUARD_DEF    1
#define ENABLE_NIGHT_SCR_OFF_DEF     0
#define ENABLE_REV_SCR_OFF_DEF       0

// Lighting & Special Features (default OFF on first boot; configurable in EXTRA -> SPECIAL)
#define ENABLE_COMFORT_BLINKERS      0
#define ENABLE_AUTO_COMFORT_FOGS     0
#define ENABLE_EXTRA_BLINK_MASTER    0
#define ENABLE_EXTRA_BLINK_FRONT_FOG 0
#define ENABLE_EXTRA_BLINK_REAR_FOG  0
#define ENABLE_EXTRA_BLINK_REAR_BRAKE 0
#define ENABLE_EXTRA_BLINK_REAR_REVERSE 0
#define ENABLE_CHMSL_3BLINK          0
#define ENABLE_PUSH_START            0
#define COMFORT_TAP_MAX_MS           550UL
#define COMFORT_TARGET_BLINKS        3U
#define CHMSL_3BLINK_PULSE_MS        110UL
#define CHMSL_REARM_OFF_BRAKE_MS     6000UL
#define CHMSL_REARM_SPEED_KPH10      80U

// Trionic 8 Card-7 Live Tuning RAM Polling (0x7E0/0x7E8 — runs ONLY on Card 7 when idle)
// Paste 24-bit T8Suite SRAM addresses (0x10xxxx) if desired; 0x00000000UL uses safe OBD fallback.
#define T8_POLL_INTERVAL_MS          150UL
#define T8_POLL_REPLY_TIMEOUT_MS     90UL
#define T8_POLL_ERR_STREAK_THRESH    4U
#define T8_ADDR_IGNPROT_FIOFFSET     0x00000000UL // IgnProt.fi_Offset (int16_t BE, 0.1 deg/LSB)
#define T8_SIZE_IGNPROT_FIOFFSET     2U
#define T8_SIGNED_IGNPROT_FIOFFSET   1
#define T8_SCALE_IGNPROT_FIOFFSET    0.1f
#define T8_ADDR_KNKDET_CNT           0x00000000UL // KnkDet.Cnt[4]
#define T8_SIZE_KNKDET_CNT           8U
#define T8_ELEM_BYTES_KNKDET_CNT     2U
#define T8_ADDR_MISSF_CNT            0x00000000UL // Missf.Cnt[4]
#define T8_SIZE_MISSF_CNT            8U
#define T8_ELEM_BYTES_MISSF_CNT      2U

// Internal DMA, Backlight, CAN & PSRAM Ring Constants (do not change unless needed)
#define ICM_DMA_STRIP_ROWS           32
#define ICM_SPI_WRITE_HZ             LCD_SPI_WRITE_FREQ
#define ICM_SPI_READ_HZ              16000000UL
#define ICM_BL_PWM_HZ                44100UL
#define ICM_BL_PWM_CH                7
#define ICM_BL_NIGHT_MIN             28U
#define ICM_BL_RAMP_STEP             10U
#define ICM_SCREEN_WAKE_MS           15000U
#define ICM_TOUCH_WAKE_GRACE_MS      300UL
#define ICM_STANDBY_WAKE_MS          15000U
#define ICM_IDLE_SLEEP_MS            300000UL
#define PBUS_CAN_BPS                 500000UL
#define IBUS_CAN_BPS                 33333UL
#define PSRAM_PBUS_RING_BYTES        (2UL * 1024UL * 1024UL)
#define PSRAM_IBUS_RING_BYTES        (512UL * 1024UL)
#define SD_SYNC_INTERVAL_MS          500UL
#define SD_ROTATE_MAX_BYTES          (50UL * 1024UL * 1024UL)

#endif // SAAB_ICM2_USER_CONFIG_H
