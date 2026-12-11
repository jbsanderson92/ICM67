# ICM67 — Open-Source Saab 9-3 ICM2 Replacement, CAN Bus Suite & ESP32 Tech 2 Emulator

**ICM67** is an open-source, multi-bus Saab 9-3 (`9440`, 2003–2006) Infotainment Control Module (ICM2) replacement, live P-Bus & I-Bus gauge/control cluster, SID-HPD top-dash driver, Lawicel SLCAN / GoCAN diagnostic tool, and **standalone ESP32 Tech 2 + Embedded CANdi** hardware emulator.

---

> [!IMPORTANT]
> ### Future Hardware Consolidation & Headless Serial Edition
> **Going forward, future versions of ICM67 will be built around ONE ESP32-S3 and ONE ESP32-C6** (consolidating the current 3-MCU `1x ESP32-S3 + 2x ESP32-C6` architecture down to a simpler 2-MCU build).
>
> A dedicated **Serial / Terminal Edition** is also planned for users running an **ESP32-S3 without any display**.  
> **Please note: A FAT32 MicroSD card IS still required** across all editions (used for Tech 2 PCMCIA/EPROM images, diagnostic/telemetry logging, and configuration snapshots).
>
> **If you found this project useful and want to help fund future builds** —or just want to help me survive the "Why did we spend $200 on AI credits this month?" conversation with my girlfriend—**consider tossing a few bucks in the tip jar.** Every donation goes straight toward tokens and keeping me out of the doghouse.
>
> [![Donate via PayPal](https://img.shields.io/badge/Donate-PayPal-00457C?style=for-the-badge&logo=paypal&logoColor=white)](https://www.paypal.com/donate/?business=KK8LANY5RT7ZC&no_recurring=0&item_name=to+support+more+3AM+projects&currency_code=USD)



---

> [!CAUTION]
> ### Legal & Scope Notice
> 1. **No Proprietary ROM Binaries Included:** This repository contains **zero** copyrighted GM/Saab ROMs, EPROM dumps, or Tech 2 PCMCIA card binaries (`/tech2/eprom.bin`, `/tech2/*.bin`, `/tech2/candi.bin`). You must legally supply your own dumped/owned files on the MicroSD card.
> 2. **No Engine Immobilizer Cipher / Bypass Included:** All Trionic 8 engine immobilizer cryptography (`0x480`/`0x488` key/S-box tables) and personal vehicle identifiers have been **completely removed** from this public release. ICM67 operates strictly as a diagnostic, telemetry, dashboard control, SID display, infotainment O-Bus/ICM2 proxy, and Tech 2 host interface.
> 3. **Bench & Vehicle Safety:** Default startup mode is **`ON - PASSIVE`** (listen-only CAN telemetry unless you explicitly trigger an action). Always test bench wiring before connecting to a vehicle harness.

---

## Screen Previews

<table>
  <tr>
    <td align="center" width="50%">
      <img src="img/main-menu-mock.jpeg" alt="ICM67 Main Menu and Boost Gauge" width="100%" /><br />
      <sub><b>Main Menu & Swipeable Gauge Carousel</b> — 7 live gauge cards (Boost w/ Peak tracker, RPM bar, Voltage, Coolant, Fuel/DTE, Telltales, Trionic 8 live) with top SID dock and menu navigation.</sub>
    </td>
    <td align="center" width="50%">
      <img src="img/dash-controls-mock.jpeg" alt="ICM67 OEM Dash Controls" width="100%" /><br />
      <sub><b>OEM Dash & Window Controls</b> — Sculpted Saab brightness rocker, Night Panel, ESP/TCS, Customize/Clear/Select, plus scrollable Driver & Passenger window controls.</sub>
    </td>
  </tr>
  <tr>
    <td align="center" width="50%">
      <img src="img/goCAN-dtc-scan.jpeg" alt="ICM67 GoCAN DTC Scanner" width="100%" /><br />
      <sub><b>GoCAN Multi-ECU DTC Scanner</b> — Scans & clears GMLAN fault codes across P-Bus and I-Bus modules with automatic MicroSD CSV export.</sub>
    </td>
    <td align="center" width="50%">
      <img src="img/tech2.jpeg" alt="ICM67 Standalone ESP32 Tech 2 Mode" width="100%" /><br />
      <sub><b>Standalone ESP32 Tech 2 + CANdi Mode</b> — Full 68332 Tech 2 + CANdi emulator running directly from MicroSD with translucent NAV/keypad touch overlay and live Dual-C6 link status.</sub>
    </td>
  </tr>
</table>

## Features

- **Live Dual-Bus Telemetry & Gauges:**
  - **500 kbps P-Bus (High-Speed CAN):** RPM (`0x110`), calibrated Boost PSI (`0x301`), Wheel Speed (`0x280`), Coolant Temp, ATF Temp, Throttle, Gear PRNDM, and optional Card-7 Trionic 8 live monitoring.
  - **33.333 kbps I-Bus (Single-Wire GMLAN CAN):** Ignition power state (`0x060`/`0x090`/`0x140`), Ambient Temp, Fuel level & consumption, Battery Voltage, Telltales, Steering/Dash Controls, Door/Trunk ajar state (`0x490`), and BCM Clock sync (`0x520`/`0x670`).
- **Car-Safe Bus Modes (`DEBUG` Mode Selector, Saved in NVS):**
  - **`ON - PASSIVE` (Default):** Strictly listens on both buses—reads gauges, SID Check Control warnings, and DTCs without spamming the car. Only transmits when you press an explicit user control (Windows, GoCAN scan/clear).
  - **`ON - ESP BTN`:** Passive telemetry plus factory SIDC controller broadcasts (`ESP OFF`, `Night Panel`, `CLEAR`, dimmer, and vehicle customizations).
  - **`ON - FAKE`:** Emulates a pre-married original ICM2 infotainment unit (`0x040 -> 0x045`) and Virtual O-Bus (`0x247` / `0x251..0x25A`) so the CIM stays happy without an OEM radio fitted.
  - **`OFF` (1:1 Virginized ICM2 Clone):** Behaves as a factory-virgin ICM2 module that can be married or divorced using a GM Tech 2 and remembers its married state + VIN in ESP32 NVS.
- **Saab Top-Dash SID-HPD Driver (`115.2 kbps` Differential UART):**
  - Drives the stock Saab 9-3 upper monochrome SID-HPD display directly (`D.T.E + MPG`, trip computer stats, Check Control popups, door/car icons, brightness/Night Panel sync). Optional—can be disabled cleanly in `user_config.h`.
- **Standalone ESP32 Tech 2 + Embedded CANdi Mode (`SETTINGS -> EXTRA -> ESP32 TECH2`):**
  - Reboots the ESP32-S3 into a full Motorola **68332 Tech 2** + **CANdi (`SJA1000` / Dual-C6)** emulator reading your PCMCIA `.bin` straight from MicroSD.
  - Supports **DLC Pin 6/14 (500 kbps P-Bus)** and **DLC Pin 1 (33.333 kbps I-Bus + 12V HV Wake-Up)** through the two ESP32-C6 CAN modems—including **Security Access** and module communications (`CIM`, `BCM`, `T8`, `ESP`, `ICM`, etc.).
  - Touch overlay includes cycling keypad pages (`HIDDEN`, `NAV`, `SOFTKEYS/NUM`) in the top-right corner. **Hold `EXIT` for 5 seconds** (or tap `Reset` on the S3) to return cleanly to ICM67.
- **GoCAN DTC Scanner & Lawicel SLCAN USB Passthrough:**
  - Built-in multi-ECU GMLAN `$A9` DTC read & `$04` clear across P-Bus and I-Bus modules.
  - Lawicel-compatible USB SLCAN passthrough (`O`/`L`/`C`/`t`/`S`) for PC tools such as **SavvyCAN**, **TrionicCANFlasher**, and **goCAN**.

---

## Hardware Architecture (Current 3-MCU Release)

The current build uses three ESP32 modules linked over a **1,000,000 bps (1 Mbps) COBS + CRC-8 UART daisy chain**:

```text
+-----------------------+    UART1 (1 Mbps)    +---------------------------+    UART0 (1 Mbps)    +----------------------------+
|   Master ESP32-S3     |<====================>|  Node 2: ESP32-C6         |<====================>|  Node 1: ESP32-C6          |
|  (firmware/s3_master) |   COBS + CRC-8       |  (firmware/c6_ibus_rtc)   |   COBS + CRC-8       |  (firmware/c6_pbus_hpd)    |
+-----------------------+                      +---------------------------+                      +----------------------------+
  | SPI2 LCD (ST7796/etc)                        | TWAI0 (33.333k SWCAN)                            | TWAI0 (500k HS CAN)
  | SPI2 MicroSD (REQUIRED)                      | TH8056 / NCV7356 (M0/M1 HVWU)                    | VP230 -> Vehicle P-Bus
  | I2C / SPI Touch + 2 Btns                     | I2C DS1339 / DS3231 RTC (Opt.)                   | UART1 + VP230 -> SID-HPD
```

### Bill of Materials (Current Build)

> [!TIP]
> **Impatient Builder / Fast-Shipping Parts List:** The Amazon links below are specifically picked for people who are impatient and want **Amazon Next-Day / Prime delivery** instead of waiting weeks on AliExpress or overseas shipping. You can source cheaper equivalents elsewhere if you don't mind waiting, but everything below gets you on the bench fast (with DigiKey for the bare Melexis SWCAN IC).

1. **1x ESP32-S3 Dev Board with 8 MB OPI/Octal PSRAM** (e.g., `ESP32-S3-WROOM-1 N8R8` or `N16R8`) — **OPI PSRAM is required** for Tech 2 emulation and PSRAM CAN ring buffers.
   - *All-in-One Option (ESP32-S3 + 3.5" IPS Capacitive Touchscreen + MicroSD Slot):* [Hosyond 3.5" ESP32-S3 Capacitive Touchscreen Module (Amazon)](https://www.amazon.com/dp/B0H28X8SQ4) — combines items 1, 3, 4 (slot), and 5 on a single board.
2. **2x ESP32-C6 Dev Boards** (one for I-Bus/RTC, one for P-Bus/SID-HPD):
   - [Teyleten Robot ESP32-C6 SuperMini Development Board — 3-Pack (Amazon)](https://www.amazon.com/Teyleten-Robot-Development-Microcontroller-Programming/dp/B0D47K5RW3/) *(2 required, 1 spare)*.
3. **1x SPI TFT Display** *(if not using the all-in-one board above)* — `3.5"` or `4.0"` `480x320` **ST7796** recommended; also supports `ILI9488`, `ILI9341`, `ST7789`.
4. **1x FAT32 MicroSD Card (+ Breakout if not built into display)** — **REQUIRED** (shares SPI2 bus with display).
5. **Touchscreen (Built into Display):** Capacitive **FT5x06 / FT6336** (default), **GT911**, resistive **XPT2046**, or disabled for physical-button-only control.
6. **1x Single-Wire CAN (SWCAN) Transceiver (`TH8056KDC` or `NCV7356`) + SOIC-8 Breakout Board** for 33.333 kbps I-Bus (DLC Pin 1 / ICM2 I-Bus):
   - **Transceiver IC:** [Melexis `TH8056KDC-AAA-008-RE` — 8-SOIC (DigiKey)](https://www.digikey.com/en/products/detail/melexis-technologies-nv/TH8056KDC-AAA-008-RE/2403135) — DigiKey P/N: **`TH8056KDC-AAA-008-RECT-ND`** *(Cut Tape)*.
   - **Required Breakout Board:** [Stargazer SOIC-8 / TSSOP-8 Breakout Board with Headers (Amazon)](https://www.amazon.com/Stargazer-Breakout-SOIC-8-TSSOP-8-Headers/dp/B07R5QR9P3) — *Required to use the DigiKey `TH8056KDC` chip above, since it ships as a bare surface-mount 8-SOIC IC and needs to be soldered onto a breakout for breadboarding or jumper wiring.*
7. **1x High-Speed 3.3V CAN Transceiver (`SN65HVD230` / `VP230` / `TJA1051T/3`)** for 500 kbps P-Bus (DLC Pins 6 & 14):
   - [ECSiNG `SN65HVD230` 3.3V CAN Bus Transceiver Breakout (Amazon)](https://www.amazon.com/ECSiNG-SN65HVD230-Breakout-Compatible-Controller/dp/B0F7XCC1PT).
8. *(Optional)* **1x Second `SN65HVD230` / `VP230` Transceiver** on Node 1 if wiring the factory Saab top-dash **SID-HPD** differential UART *(covered if ordering a 2-pack of the ECSiNG breakout above)*.
9. *(Optional)* **1x I2C RTC (`DS1339` or `DS3231` @ `0x68`)** on Node 2 for battery-backed Saab BCM clock synchronization.
10. **Inline `390 Ω` – `1 kΩ` resistors** on inter-MCU UART TX/RX lines for ESD/contention safety, plus common **GND** across all three boards and transceivers.
---

## Default Pinout Reference (Editable in `user_config.h`)

### 1. Master ESP32-S3 (`firmware/s3_master`)
| Signal | Default GPIO | Notes |
| :--- | :---: | :--- |
| `PIN_SPI_SCK` | `12` | Shared SPI2 Clock (LCD + MicroSD) |
| `PIN_SPI_MOSI` | `11` | Shared SPI2 MOSI |
| `PIN_SPI_MISO` | `13` | Shared SPI2 MISO |
| `PIN_SD_CS` | `7` | **MicroSD Chip Select (REQUIRED)** |
| `PIN_LCD_CS` | `10` | TFT Chip Select |
| `PIN_LCD_DC` | `9` | TFT Data/Command |
| `PIN_LCD_RST` | `14` | TFT Reset |
| `PIN_LCD_BL` | `8` | TFT Backlight PWM (`-1` if tied to 3.3V) |
| `PIN_CTP_SDA` / `SCL` | `17` / `18` | Touch I2C (`FT5x06` / `GT911`) |
| `PIN_CTP_RST` / `INT` | `16` / `15` | Touch Reset & Interrupt (`-1` if unused) |
| `PIN_BTN_LEFT` / `RIGHT` | `6` / `21` | Physical Back (`<`) / Enter (`>`) buttons to GND (`-1` if unused) |
| `PIN_S3_UART_RX` / `TX` | `4` / `5` | 1 Mbps COBS link to Node 2 (`TX -> C6_2 RX 2`, `RX <- C6_2 TX 3`) |

### 2. Node 2 ESP32-C6 (`firmware/c6_ibus_rtc`) — I-Bus & RTC
| Signal | Default GPIO | Notes |
| :--- | :---: | :--- |
| `PIN_C6_2_S3_RX` / `TX` | `2` / `3` | 1 Mbps UART1 to S3 (`RX <- S3 TX 5`, `TX -> S3 RX 4`) |
| `PIN_C6_2_IBUS_TX` / `RX` | `4` / `5` | 33.333 kbps TWAI0 to `TH8056` TxD/RxD (2.2k pull-up on RxD) |
| `TH8056_MODE0_PIN` / `MODE1` | `23` / `22` | `TH8056` mode pins (`0/0` Sleep, `0/1` 12V HV Wake, `1/1` Normal; set both `-1` for fixed-mode transceiver) |
| `PIN_C6_2_LINK_TX` / `RX` | `16` / `17` | 1 Mbps UART0 daisy-chain to Node 1 (`16 -> C6_1 17`, `17 <- C6_1 16`) |
| `PIN_C6_2_RTC_SDA` / `SCL` / `SQW` | `20` / `19` / `18` | Optional DS1339/DS3231 I2C RTC (`ENABLE_DS1339_RTC = 1`) |
| `PIN_C6_2_HB_LED` | `15` | Heartbeat LED (`-1` to disable) |

### 3. Node 1 ESP32-C6 (`firmware/c6_pbus_hpd`) — P-Bus & SID-HPD
| Signal | Default GPIO | Notes |
| :--- | :---: | :--- |
| `PIN_C6_1_PBUS_TX` / `RX` | `0` / `1` | 500 kbps TWAI0 to P-Bus `VP230` TxD/RxD |
| `PIN_C6_1_HPD_TX` / `RX` | `4` / `5` | Optional `115200` baud SID-HPD UART1 (`ENABLE_SID_HPD = 1`) |
| `PIN_C6_1_LINK_TX` / `RX` | `16` / `17` | 1 Mbps UART0 daisy-chain to Node 2 (`16 -> C6_2 17`, `17 <- C6_2 16`) |
| `PIN_C6_1_HB_LED` | `15` | Heartbeat LED (`-1` to disable) |

---

## Step 1: Configure `user_config.h` for Your Build

Open **`user_config.h`** in the root of this repository before compiling. Every common option is organized into clear steps:

1. **Step 1 — Vehicle & Startup Mode:**
   - Set `USER_VEHICLE_VIN` to your car's 17-character VIN (or leave the `YS3FD49Y000000000` placeholder).
   - Pick `UI_USE_FAHRENHEIT` (`1` = °F/PSI, `0` = °C) and `UI_USE_IMPERIAL_MPG` (`1` = MPH/MPG, `0` = km/h & L/100km).
   - Keep `DEFAULT_DEBUG_BUS_MODE = 1` (`ON - PASSIVE`) for safe initial testing.
2. **Step 2 — Display & Touch Selection:**
   - Change `LCD_PANEL_DRIVER` (`1=ST7796`, `2=ILI9488`, `3=ILI9341`, `4=ST7789`).
   - Adjust `ICM_LCD_NATIVE_W`, `ICM_LCD_NATIVE_H`, `ICM_LCD_WIDTH`, `ICM_LCD_HEIGHT`, `ICM_LCD_ROTATION`, and `LCD_INVERT_COLORS` to match your panel. *(If using `ILI9488`/`ILI9341` or long jumper wires, lower `LCD_SPI_WRITE_FREQ` from `80000000UL` to `40000000UL`.)*
   - Set `TOP_CROP_PIXELS` to `15` when mounted behind a Saab 9-3 ICM2 bezel, or `0` for full-screen bench/custom enclosures.
   - Change `TOUCH_DRIVER` (`0=NONE`, `1=FT5x06/FT6336`, `2=GT911`, `3=XPT2046 SPI`). If using `XPT2046`, set `PIN_TOUCH_CS` to your touch CS GPIO.
3. **Steps 3–5 — Board GPIOs & Optional Hardware:**
   - Update SPI/LCD/SD/UART/CAN pins to match your ESP32-S3 and ESP32-C6 boards.
   - Don't have a DS1339 RTC? Set `ENABLE_DS1339_RTC` to `0`.
   - Don't have a Saab SID-HPD display on your bench? Set `ENABLE_SID_HPD` to `0`.
   - Using a fixed-mode SWCAN transceiver without `MODE0`/`MODE1` pins? Set `TH8056_MODE0_PIN` and `TH8056_MODE1_PIN` to `-1`.

---

## Step 2: Prepare the MicroSD Card (Required)

Format a **MicroSD card as FAT32** (4 GB – 32 GB recommended) and create the following folder layout:

```text
SD Card Root/
├── logs/                       (Created automatically at boot for CAN & DTC CSV logs)
└── tech2/                      (Required ONLY if using ESP32 Tech 2 Mode)
    ├── eprom.bin               (256 KB Tech 2 boot EPROM image — user-supplied)
    ├── Saab 148.bin            (32 MB Saab PCMCIA card binary — any .bin in /tech2/)
    └── candi.bin               (Optional 64 KB CANdi 68331 ROM; auto-falls back if absent)
```

> **Note:** On normal ICM2 gauge/diagnostic boot without entering Tech 2 mode, the MicroSD card is still required for `/logs/I-bus`, `/logs/P-bus`, and `/logs/DTC` logging and bench `selftest`.

---

## Step 3: Software Installation & Exact Board Selection

### Prerequisites
1. Install **[Arduino IDE 2.x](https://www.arduino.cc/en/software)** (or **`arduino-cli`**).
2. In Arduino **Boards Manager**, install **`esp32` by Espressif Systems (version `3.x`, tested on `3.3.x`)**.
3. In Arduino **Library Manager**, install **`LovyanGFX` (by lovyan03, version `1.2.x`)**.

### Exact Board Selection & Tools Menu Settings

You will open and flash **three separate sketches** (`s3_master`, `c6_ibus_rtc`, `c6_pbus_hpd`), all sharing `user_config.h` and `shared_protocol.h` from the parent folder:

| Sketch Path | Target MCU | Arduino **Board** Selection | Mandatory **Tools** Options |
| :--- | :---: | :--- | :--- |
| `firmware/s3_master/s3_master.ino` | **ESP32-S3** | **`ESP32S3 Dev Module`** | **PSRAM: `OPI PSRAM`** *(Mandatory!)*<br>**USB CDC On Boot: `Enabled`**<br>CPU Freq: `240MHz (WiFi)`<br>Flash Mode: `QIO 80MHz`<br>Flash Size: `8MB` or `16MB` (match board) |
| `firmware/c6_ibus_rtc/c6_ibus_rtc.ino` | **ESP32-C6** | **`ESP32C6 Dev Module`** | **USB CDC On Boot: `Enabled`** |
| `firmware/c6_pbus_hpd/c6_pbus_hpd.ino` | **ESP32-C6** | **`ESP32C6 Dev Module`** | **USB CDC On Boot: `Enabled`** |

> [!WARNING]
> **Make sure `PSRAM` is set to `OPI PSRAM` and `USB CDC On Boot` is set to `Enabled` on the ESP32-S3**, and **`USB CDC On Boot` is `Enabled` on both ESP32-C6 boards**. Without `OPI PSRAM`, the Tech 2 emulator and PSRAM CAN ring buffers will fail to allocate. Without `USB CDC On Boot`, USB Serial CLI and SLCAN passthrough will not appear on the native USB port.

### Command-Line Compilation & Flashing (`arduino-cli`)

Run from the root of this repository:

```bash
# 1. Compile all three targets
arduino-cli compile --fqbn esp32:esp32:esp32c6:CDCOnBoot=cdc --warnings more firmware/c6_ibus_rtc
arduino-cli compile --fqbn esp32:esp32:esp32c6:CDCOnBoot=cdc --warnings more firmware/c6_pbus_hpd
arduino-cli compile --fqbn esp32:esp32:esp32s3:PSRAM=opi,CDCOnBoot=cdc --warnings more firmware/s3_master

# 2. Upload to each board's COM / ttyACM port (replace PORT_Cx / PORT_S3)
arduino-cli upload -p PORT_C6_2 --fqbn esp32:esp32:esp32c6:CDCOnBoot=cdc firmware/c6_ibus_rtc
arduino-cli upload -p PORT_C6_1 --fqbn esp32:esp32:esp32c6:CDCOnBoot=cdc firmware/c6_pbus_hpd
arduino-cli upload -p PORT_S3   --fqbn esp32:esp32:esp32s3:PSRAM=opi,CDCOnBoot=cdc firmware/s3_master
```

---

## First-Boot Verification & Serial CLI Commands

Open the ESP32-S3 Serial Monitor at **`115200` baud** and type `?` to view available commands:

| Command | Description |
| :--- | :--- |
| `status` | Prints 3-MCU link status, telemetry snapshot, SD mount status, and Virtual O-Bus counters |
| `busdiag` | Compact snapshot of `1000000` baud UART link, `TH8056 M0/M1`, TWAI state, `RX/TX_FRAMES`, `TEC/REC`, `BUS_ERR`, last 4 RX CAN IDs, and SID-HPD stats |
| `selftest` | Runs the 6-point bench test (FreeRTOS stack watermarks, Marriage/VIN state, C6 links & 1 Mbps baud, RTC, SD/PSRAM, and 5-second synthetic UART/SD burst test) |
| `scan` / `clear` | Triggers GoCAN `$A9` DTC scan or `$04` DTC clear across P-Bus + I-Bus |
| `rtc YYYY-MM-DD HH:MM:SS` | Sets the DS1339 RTC and broadcasts BCM time sync (`0x670`) |
| `sid [next\|clear]` | Inspects/cycles SID-HPD pages or sends CLEAR |
| `snoop` | Toggles live human-readable CAN sniffer on USB Serial |
| `save` | Flushes all buffered `/logs/` CSV files to MicroSD immediately |
| `tech2` | Flushes SD and reboots the ESP32-S3 directly into **ESP32 Tech 2 Mode** |

You can also connect **SavvyCAN**, **TrionicCANFlasher**, or **goCAN** directly to the ESP32-S3 USB port using **`SETTINGS -> EXTRA -> USB Passthrough`** (or Lawicel SLCAN commands `O`, `L`, `C`).

---

## Credits & Third-Party Open-Source Licenses

- **Musashi M680x0 CPU Emulation Engine (`firmware/s3_master/src/musashi/`):** Copyright © Karl Stenerud, distributed under the MIT-style permissive license (see header inside `src/musashi/m68k.h`).
- **LovyanGFX:** Copyright © lovyan03, distributed under the FreeBSD License.
- Built for the **Saab 9-3 (`9440`)** open-source diagnostic & enthusiast community.
