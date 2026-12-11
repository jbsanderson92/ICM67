# ICM67 — Open-Source Saab 9-3 ICM2 Replacement, CAN Bus Suite & ESP32 Tech 2 Emulator

**ICM67** is an open-source, multi-bus Saab 9-3 (`9440`, 2003–2006) Infotainment Control Module (ICM2) replacement, **1:1 SID-HPD top-dash emulator**, live P-Bus & I-Bus gauge/control cluster, Lawicel SLCAN / GoCAN diagnostic tool, and **standalone ESP32 Tech 2 + Embedded CANdi** hardware emulator.

---

## Live Hardware Demo Video

> **Watch the full UI, live gauges, and menu walkthrough on hardware:**  
> **[▶ Watch ICM67 Demo Video on Google Drive](https://drive.google.com/file/d/1bjbF09c7U8N_iwUt01fZqiN4B4Cq17Yg/view?usp=sharing)**
>
> **If you found this project useful and want to help fund future builds** —or just want to help me survive the "Why did we spend $200 on AI credits this month?" conversation with my girlfriend—**consider tossing a few bucks in the tip jar.** Every donation goes straight toward tokens and keeping me out of the doghouse.
>
> [![Donate via PayPal](https://img.shields.io/badge/Donate-PayPal-00457C?style=for-the-badge&logo=paypal&logoColor=white)](https://www.paypal.com/donate/?business=KK8LANY5RT7ZC&no_recurring=0&item_name=to+support+more+3AM+projects&currency_code=USD)


<p align="center">
  <a href="https://drive.google.com/file/d/1bjbF09c7U8N_iwUt01fZqiN4B4Cq17Yg/view?usp=sharing" target="_blank">
    <img src="img/gauge-rpm.png" alt="Watch ICM67 Hardware Demo Video" width="70%" /><br />
    <sub><b>▶ Click to Watch Live Hardware Demo Video (Google Drive)</b></sub>
  </a>
</p>

---

## 1:1 SID Emulation (Top-Dash SID-HPD)

ICM67 drives the factory Saab 9-3 upper monochrome **SID-HPD** display over its native `115.2 kbps` differential UART with **1:1 customization of every warning, menu, and page**:

- **Every Warning & Popup Customizable:** Stock Check Control warnings, door/trunk ajar icons, and custom **Over-Temp Guard** alerts (Coolant ≥ 240°F / IAT ≥ 165°F) render directly on the SID-HPD alongside the ICM67 screen.
- **Persistent Top 4-Button SID Dock (`<SID` | `CLEAR` | `SELECT` | `SID>`):**
  - **`<SID` / `SID>`:** Cycles backward/forward through SID pages (`D.T.E + MPG`, `Fuel Avg`, `Avg Speed`, `Speed Warn`, `Trip Dist`, `Date`). Both buttons also glow **vibrant Saab orange in 1:1 phase with your left/right turn signals and hazards**.
  - **`CLEAR`:** Short tap dismisses/acknowledges active SID Check Control warnings (and backs out of submenus). **Hold `CLEAR` for 3 seconds** to trigger a factory **Service Reset** (`0x310`).
  - **`SELECT` / `SET`:** Selects or confirms the active SID page/setting (e.g., setting Speed Warning or toggling trip parameters) and activates the highlighted ICM67 menu item.

---

## Live Gauges (7-Card Swipeable Carousel)

The main screen features a **7-card swipeable gauge carousel** right above the classic Saab menu:

`1. BOOST` → `2. TACHOMETER (RPM)` → `3. VOLTAGE` → `4. COOLANT` → `5. FUEL + DTE` → `6. CEL / TELLTALES` → `7. TRIONIC 8 LIVE`

Every gauge card is paired with the top-dash **SID-HPD** page system—swiping left/right across the gauge carousel lets you cycle through live telemetry while keeping your upper SID display synced in tandem.

<table>
  <tr>
    <td align="center" width="50%">
      <img src="img/gauge-rpm.png" alt="ICM67 Segmented RPM Tachometer Gauge" width="100%" /><br />
      <sub><b>Tachometer (RPM)</b> — Motorsport-style segmented bar tachometer (0–7,000 RPM) with 4.8K+ redline zone.</sub>
    </td>
    <td align="center" width="50%">
      <img src="img/gauge-t8-live.png" alt="ICM67 Trionic 8 Live Tuning Monitor" width="100%" /><br />
      <sub><b>Trionic 8 Live (Card 7)</b> — Live Boost, Coolant, Ignition offset, IAT/RPM, and 4-cylinder Knock (<code>KNK</code>) &amp; Misfire (<code>MIS</code>) session deltas (tap to reset).</sub>
    </td>
  </tr>
  <tr>
    <td align="center" width="50%">
      <img src="img/gauge-voltage-low.png" alt="Tachometer (RPM)" width="100%" /><br />
      <sub><b>Tachometer (RPM)</b></sub>
    </td>
    <td align="center" width="50%">
      <img src="img/gauge-voltage-high.png" alt="ICM67 Battery Voltage High Alert" width="100%" /><br />
      <sub><b>Battery Voltage (High / Overcharge)</b> — Instant visual warning if alternator voltage exceeds safe thresholds.</sub>
    </td>
  </tr>
</table>

---

## Chime Options (`Sound & Signals`) & DIY Chime Speaker Build

Under **`Settings > Sound & Signals`**, ICM67 preserves the factory Saab audio/chime menu structure:

- **Speed Dependent:** `Off` / `Low` / `Medium` / `High`
- **TA / Alarm Volume:** `Off` / `Low` / `Medium` / `High`
- **Chime Speaker:** `ON` / `STUB (OFF)`

### How to Add Your Own Chime Speaker

By default, `ENABLE_CHIME_SPEAKER` is set to `0` (`STUB (OFF)`). To wire your own audible chime speaker for turn-signal clicks, warnings, and SID alerts:

1. Open **`user_config.h`** (Step 6) and set:
   ```cpp
   #define ENABLE_CHIME_SPEAKER 1
   #define PIN_CHIME_OUT        7   // Node 2 (ESP32-C6) PWM output
   ```
2. **Simple Build:** Connect a **3.3V passive piezo buzzer** between **Node 2 `GPIO 7`** and **`GND`** (with a `100 Ω` series resistor).
3. **Louder OEM-Style Build:** Drive a small **8 Ω / 0.5 W mini speaker** from `5V` using a basic NPN transistor (`2N2222` or `S8050`) with a `1 kΩ` base resistor on `GPIO 7` and a flyback diode (`1N4148`) across the speaker.

---

## Work in Progress (Current Status)

> [!NOTE]
> **1:1 ICM2 emulation is actively being debugged.** Below is an honest breakdown of what works right now and what is still in progress.

### What Works

<table>
  <tr>
    <td align="center" width="50%">
      <img src="img/menu-dash-controls.png" alt="ICM67 OEM Dash Controls" width="100%" /><br />
      <sub><b>OEM Dash Controls</b> — Sculpted Saab brightness rocker, Night Panel, ESP/TCS, Customize/Clear/Select, and scrollable Driver/Passenger Window Controls.</sub>
    </td>
    <td align="center" width="50%">
      <img src="img/menu-extra-top.png" alt="ICM67 Settings Extra Menu" width="100%" /><br />
      <sub><b>Settings &gt; EXTRA</b> — Quick access to ESP32 Tech 2, SD Logger, GoCAN DTC Scanner, USB Passthrough, Gauge Test Mode, Theme, Special, and DEBUG modes.</sub>
    </td>
  </tr>
</table>

- **DASH CONTROLS (SIDC Buttons on One Page):** Full sculpted Saab button panel for Brightness (`-` / `+`), `NIGHTPANEL`, `ESP / TCS` (with skidding-car icon & status feedback), `CUSTOMIZE`, `CLEAR` (3s hold for Service Reset), `SELECT`, plus scrollable Driver & Passenger **Window Controls**.
- **ORIGINAL MENU LAYOUT & GREEN FONT:** Uses the **exact same Saab green font, menu hierarchy, and menu options** as the factory 2003–2006 ICM2—including `System Settings` (Units, Door Locking, Speed Scale, Language, Service Info), `Date & Time`, `Sound & Signals`, `Climate System`, `Theft Alarm`, `Rain Sensor` sensitivity, and `Display & Night Panel`.
- **GoCAN Multi-ECU DTC Scanner:** Reads (`$A9`) and clears (`$04`) GMLAN DTCs across 18 P-Bus and I-Bus modules with automatic MicroSD CSV export.
- **SD Logging (P-Bus & I-Bus MicroSD Frame Logging):** Core 0 PSRAM-ring-buffered CSV logging to `/logs/I-bus/` and `/logs/P-bus/` (`OFF`, `I-BUS`, `P-BUS`, `BOTH`) with live frame/KB/drop counters and instant `FLUSH SD NOW`.
- **USB Passthrough (Lawicel SLCAN):** Turns the ESP32-S3 USB-C port into a Lawicel SLCAN adapter for **SavvyCAN**, **TrionicCANFlasher**, and **goCAN** (`P-BUS 500k`, `I-BUS 33.3k`, or `DUAL P+I`). Automatically enables **Flash-Safe Mode** (stops SD logging, pauses SID-HPD, disables OBD polling) so ECU flashing stays clean.
- **Custom THEME Editor:** 6 quick presets plus live **Hue**, **Accent Saturation**, and **BG Tint** sliders, live preview card, `STOCK` (Saab Green) reset, and `SAVE TO NVS`.

### What's Broken / In Progress

- **ESP32 Tech 2 (`68332` + Embedded `68331` CANdi):**
  The ESP32-S3 emulates both the **Tech 2 main MCU (`68332`)** and the **CANdi module (`68331` + 3× `SJA1000`)**, booting directly from your MicroSD PCMCIA `.bin` image. However, **debugging of the CANdi module connections is still required** so that the emulated SJA1000 channels are linked reliably to the right I-Bus and P-Bus transceivers.
  - Once the CANdi module is sorted out, **having the ESP32 patch local binary files on the SD card for Security Access** will become available.
  - *(Side note: In the future, to apply **SPS updates**, you will need a **GlobalTIS subscription** to have access to the latest module `.bin` files.)*
- **Date & Time:**
  Currently a bit iffy because the development build uses an external **DS1339 RTC** (optional—installed because the test car has a battery killswitch and the BCM loses power daily). Normally, the ICM gets its time directly from the **BCM** over I-Bus (`0x520`).
- **Idle States & Power Management:**
  ICM67 recognizes ignition/key states (inserted vs. removed), though full low-power idling behavior when the car is off is still a work in progress.
  - It **wakes the screen automatically** when it sees I-Bus activity (just like the OEM ICM2).
  - It can **wake up the I-Bus line** (`12V HV Wake-Up`) just like the original ICM if `MODE0` and `MODE1` are wired on your `TH8056` transceiver.
  - **Turtle Icon Note:** If you see a **turtle icon** on the upper SID screen and the ICM67 screen is off, it simply means the **key is not in the ignition**.

### ICM2 / O-Bus & Marriage Emulation (`DEBUG` Modes)

ICM67 currently includes **4 `DEBUG` modes** (selectable in `Settings > EXTRA > DEBUG` and saved in NVS) as part of an ongoing state machine for different vehicle setups:

1. **`OFF` (Full Virginized ICM2 Clone — WIP):** Acts like a completely virginized ICM2 for you to add/marry to the vehicle with a Tech 2. Saves marriage info in ESP32 NVS and behaves like an original ICM2 while broadcasting a fake O-Bus response so Trionic/CIM stay happy. *(Not working that well yet; actively being debugged.)*
2. **`ON - Passive` (Default):** Debugging mode is ON—100% passive (listen-only) on both I-Bus and P-Bus. You will get a stored DTC for a missing ICM2, but it **does not cause a CEL or any driving issues**.
3. **`ON - ESP Button`:** Enables all buttons on `DASH CONTROLS`. Makes ICM67 broadcast brightness, Night Panel, and ESP button state to the car.
4. **`ON - FAKE`:** Pretends the ICM2 is present and married on already-married vehicles so you do not receive a missing-ICM2 DTC.

---

## `EXTRA > SPECIAL` Menu Explained

Navigate to **`Settings > EXTRA > Special`** to configure advanced display guards, logging, and Saab lighting/cranking features (all lighting/push-start toggles default **OFF** on first boot):

| Option | Description |
| :--- | :--- |
| **`LOGGING`** | Opens the MicroSD CAN Logger screen (`OFF`, `I-BUS`, `P-BUS`, `BOTH`). |
| **`Auto-Dim Sync`** | Syncs the ICM67 TFT backlight smoothly to the Saab dashboard dimmer wheel and headlight state over I-Bus. |
| **`Night Panel Scr Off`** | Blanks the ICM67 screen automatically whenever **Night Panel** is turned ON (tap screen to temporarily wake). |
| **`Reverse Scr Off`** | Automatically blanks the ICM67 screen when Reverse gear is engaged. |
| **`Over-Temp Guard`** | Forces the screen awake (even if Night Panel/Standby blanked) with a full-screen red alert + SID warning if Coolant ≥ `240°F` or IAT ≥ `165°F`. |
| **`ERR Toast Alerts`** | Toggles top-bar error toast notifications for UART CRC errors, C6 link drops, CAN bus-off, or T8 poll errors. |
| **`Comfort Blinkers`** | Adds modern one-touch **3-blink lane-change** turn signals when tapping the indicator stalk. |
| **`EXTRA Blinkers`** | Opens a submenu to blink auxiliary lights with turn signals/hazards: **`Master`**, **`Front Fog Lights`**, **`Rear Fog Lights`**, **`Rear Brake Lights`**, and **`Rear Reverse Lights`**. |
| **`HIGH MIDDLE 3 BLINK`** | Pulses the third/center high-mount brake light (CHMSL) 3 times on initial braking. |
| **`PUSH START`** | Enables a full-screen **LAUNCH / START** press-and-hold cranking overlay when Key is ON and RPM is 0 (with hard safety interlocks: auto-cuts above `300 RPM`, `4.0 s` max crank, `3.0 s` cooldown). |

---

> [!IMPORTANT]
> ### Future Hardware Consolidation & Headless Serial Edition
> **Going forward, future versions of ICM67 will be built around ONE ESP32-S3 and ONE ESP32-C6** (consolidating the current 3-MCU `1x ESP32-S3 + 2x ESP32-C6` architecture down to a simpler 2-MCU build).
>
> A dedicated **Serial / Terminal Edition** is also planned for users running an **ESP32-S3 without any display**.  
> **Please note: A FAT32 MicroSD card IS still required** across all editions (used for Tech 2 PCMCIA/EPROM images, diagnostic/telemetry logging, and configuration snapshots).

---

> [!CAUTION]
> ### Legal & Scope Notice
> 1. **No Proprietary ROM Binaries Included:** This repository contains **zero** copyrighted GM/Saab ROMs, EPROM dumps, or Tech 2 PCMCIA card binaries (`/tech2/eprom.bin`, `/tech2/*.bin`, `/tech2/candi.bin`). You must legally supply your own dumped/owned files on the MicroSD card.
> 2. **No Engine Immobilizer Cipher / Bypass Included:** All Trionic 8 engine immobilizer cryptography (`0x480`/`0x488` key/S-box tables) and personal vehicle identifiers have been **completely removed** from this public release. ICM67 operates strictly as a diagnostic, telemetry, dashboard control, SID display, infotainment O-Bus/ICM2 proxy, and Tech 2 host interface.
> 3. **Bench & Vehicle Safety:** Default startup mode is **`ON - PASSIVE`** (listen-only CAN telemetry unless you explicitly trigger an action). Always test bench wiring before connecting to a vehicle harness.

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
> **Impatient Builder / Fast-Shipping Parts List:** The Amazon links below are specifically picked for people who are really impatient and want **Amazon Next-Day / Prime delivery** instead of waiting weeks on AliExpress or overseas shipping. You can source cheaper equivalents elsewhere if you don't mind waiting, but everything below gets you on the bench fast (with DigiKey for the bare Melexis SWCAN IC).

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