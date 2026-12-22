# ICM67™ v2.0 — Saab 9-3 (`9440`) In-Car Infotainment, Dual-CAN Telemetry & Diagnostic Platform

[![License: PolyForm Noncommercial 1.0.0](https://img.shields.io/badge/License-PolyForm%20Noncommercial%201.0.0-8B0000?style=for-the-badge)](LICENSE.md)
[![Hardware: CC BY-NC-SA 4.0](https://img.shields.io/badge/Hardware-CC%20BY--NC--SA%204.0-2E5A88?style=for-the-badge)](LICENSE.md)
[![Donate via PayPal](https://img.shields.io/badge/Donate-PayPal-00457C?style=for-the-badge&logo=paypal&logoColor=white)](https://www.paypal.com/donate/?business=KK8LANY5RT7ZC&no_recurring=0&item_name=to+support+more+3AM+projects&currency_code=USD)

**ICM67™ v2.0** is a 3-MCU (**ESP32-S3 + Dual ESP32-C6**) Saab Matte replacement infotainment display (**ICM2 / ICM67**), top-dash **115.2 kbps SID-HPD** controller, virtual MOST **O-Bus** emulator, **Trionic 8 live telemetry** cluster, **Gunk Diagnostics™** 36-module GMLAN scanner, **CIM Adjustment** suite (with **M16C SCL Delete** firmware package builder), **Module Flasher**, **TCM Adjustments** (`AW55-50SN` / `SH7055`), **LED Enable** configurator, **ACC Start** automatic heated-seat/climate manager, **Engine & Temp Alerts**, offline **Saab WIS** viewer, and embedded **MC68332 Tech 2 + MC68331 CANdi** hardware emulator for 2003–2012 Saab 9-3 (`NG 9440`).

> **Watch the Live Hardware Demo Video:**  
> **[▶ Watch ICM67 Live Hardware Walkthrough on Google Drive](https://drive.google.com/file/d/1XsEaKzKF7gsZA2dT4PCNmDjP0YZoFJsD/view?usp=sharing)**

| OEM Saab Matte Boost & Menu UI | Embedded Saab Tech 2 (`148.000`) + CANdi |
| :---: | :---: |
| <a href="IMG/home-boost-gauge.jpg"><img src="IMG/home-boost-gauge.jpg" width="410" alt="ICM67 Main Menu & Live Boost Gauge"></a> | <a href="IMG/tech2-tiny-mode-splash.jpg"><img src="IMG/tech2-tiny-mode-splash.jpg" width="410" alt="TINY TECH2"></a> |

<sub>*(Click any photo or screenshot in this guide to open the full-size high-resolution image.)*</sub>

> **If you found this project useful and want to help fund future builds** — or just want to help me survive the *"Why did we spend \$200 on AI credits this month?"* conversation with my girlfriend — **consider tossing a few bucks in the tip jar.** Every donation goes straight toward workbench parts, tokens, and keeping me out of the doghouse.
>
> [![Donate via PayPal](https://img.shields.io/badge/Donate-PayPal-00457C?style=for-the-badge&logo=paypal&logoColor=white)](https://www.paypal.com/donate/?business=KK8LANY5RT7ZC&no_recurring=0&item_name=to+support+more+3AM+projects&currency_code=USD)

---

> [!IMPORTANT]
> **PolyForm Noncommercial License 1.0.0 — Free for Personal DIY / Commercial Resale Strictly Prohibited**
> - **Copyright (c) 2026 John Benjamin Sanderson / Sanderson Tech LLC. All Commercial Rights Reserved.**
> - Free to build, flash, study, and run on your **own personal Saab** for hobbyist, educational, and non-commercial DIY use ([LICENSE.md](LICENSE.md)).
> - **Commercial manufacturing, cloning, pre-flashed board/kit resale, paid flashing/tuning services, or commercial distribution** of hardware or firmware running **ICM67™** without prior written authorization from **Sanderson Tech LLC** is strictly prohibited.

> [!CAUTION]
> **Clean-Room Public Release & Car-Safe Defaults**
> - **Zero proprietary binaries or keys bundled:** No GM/Saab ROMs, `.gbf` calibrations, Tech 2 PCMCIA `.bin` images, WIS databases, game ROMs/WADs, or `$27` seed-to-key cipher constants are distributed in this repository.
> - **External User Vault (`/SECURITY/sec_vault.bin`):** Operations requiring GMLAN Service `$27` SecurityAccess read pre-authorized key records strictly from `/SECURITY/sec_vault.bin` on your MicroSD card, generated locally from your own licensed **Tech2Win / GlobalTIS** installation.
> - **Passive First-Boot Default:** Out of the box, ICM67 boots into **`DEBUG: ON - PASSIVE`** (listen-only telemetry, gauges, and SID-HPD) so it transmits **zero** CAN frames onto your vehicle's bus until you select an active ICM2 mode or open a parked diagnostic app.

---

## 1. What's New in ICM67 v2.0 (In-Car Saab Matte Firmware)

### A. Saab Matte Dashboard UI, Trionic 8 Live Telemetry & Engine / Temp Alerts
- **80 MHz DMA-driven `480x320` IPS Touchscreen** in authentic Saab Matte theme palettes with top bezel crop (`y = 0..14`) matching the factory NG9-3 ICM2 fascia.
- **Live Trionic 8 & P-Bus / I-Bus Gauges:** Boost / vacuum with peak-hold, AFR / Lambda, Ignition Timing, Coolant & Intake Air Temp, Battery Voltage, and per-cylinder **Knock & Misfire** telemetry.
- **Engine & Temp Alerts:** Configurable real-time visual + top-dash **SID-HPD** over-temperature and knock/voltage warnings.
- **ACC Start & Heated-Seat Manager:** Automatic startup climate & `0x310` heated-seat curve integration with `0x070` SRS passenger seat occupancy detection.

| Live Boost Gauge & Saab Matte Menu | Trionic 8 Knock / Misfire / Ignition Card |
| :---: | :---: |
| <a href="IMG/home-boost-gauge.jpg"><img src="IMG/home-boost-gauge.jpg" width="410" alt="Home Boost Gauge"></a> | <a href="IMG/home-trionic8-telemetry.jpg"><img src="IMG/home-trionic8-telemetry.jpg" width="410" alt="Trionic 8 Live Telemetry"></a> |

---

### B. Standalone Parked In-Car Apps (`Flash-Safe` Dual-C6 Isolation)
Each diagnostic and programming app launches via zero-fragmentation `RTC_NOINIT` soft-reboot handoff before dashboard tasks allocate internal DRAM, holding **`ICM_HB_FLG_FLASH_SAFE`** across both ESP32-C6 CAN co-processors:

1. **Gunk Diagnostics™ (`36` GMLAN Module Schemas):** Full P-Bus (`500 kbps`) and SW-CAN I-Bus (`33.333 kbps` with `12V` `TH8056` HVWU) module presence sweep, DTC reader/clearer with direct one-tap jump into **Saab WIS** fault-trace articles, `869` live `$1A`/Mode `$01` PIDs, `228` `$AE` bidirectional actuator tests, and `292` `$3B` programmable module configurations.
2. **CIM Adjustment (with M16C `SCL Delete` Package Builder):** Guided in-car module marriage & chassis VIN sync, transponder key & remote wizard, steering angle sensor `0°` calibration (`$AE 04`/`$AE 05`), `$1A` CIM identity snapshot backup (`/CIM_EEPROM/`), and an on-device **SCL Delete Builder** that patches user-supplied stock CIM `.gbf` / `.bin` packages on MicroSD with full CRC-32 and GBF checksum verification.
3. **Module Flasher:** Non-destructive `$23` ROM backup (`/FLASHER/_DUMPS/`) and manifest-driven GMLAN `$10` / `$28` / `$27` / `$A5` / `$34` / `$36` SPS module flashing (`/FLASHER/`) with `11.8 V` battery, `RPM == 0`, and `Speed == 0` safety interlocks.
4. **TCM Adjustments (`AW55-50SN` / `SH7055`):** Normal-mode `$23` `64 KB` calibration backup, torque-cap / shift-map / TCC slip / Sentronic floor editor with exact `0x020B60` bitwise-NOT 32-bit BE checksum recalculation, `$AE 08 33` adaptation reset, and Module-03 `.gbf` flash export (`/TCM_TUNES/`).
5. **LED Enable (`openUEC` `0x24F` / `openREC` `0x249`):** Plain-English front and rear exterior lamp filament pulse-check toggles (`LED` vs. `HALOGEN`) with automatic first-read factory JSON backup to `/LED_ENABLE/<VIN>_factory.json`.

| Module Flasher & CIM Package Verification | Embedded Tech 2 (`NORMAL` & `BIG` Touch Layouts) | Offline Saab WIS Reader & Wiring Diagrams |
| :---: | :---: | :---: |
| <a href="IMG/sd-flasher-cim-package.jpg"><img src="IMG/sd-flasher-cim-package.jpg" width="270" alt="SD Module Flasher"></a> | <a href="IMG/tech2-big-buttons-menu.jpg"><img src="IMG/tech2-big-buttons-menu.jpg" width="270" alt="Embedded Tech 2"></a> | <a href="IMG/wis-diagram-zoom-invert.jpg"><img src="IMG/wis-diagram-zoom-invert.jpg" width="270" alt="Saab WIS Wiring Viewer"></a> |

---

### C. Embedded Dual-68k Tech 2 + CANdi Emulator & Offline Saab WIS
- **Dual-68k Tech 2 + CANdi:** Emulates both the **MC68332** Tech 2 main processor and the **MC68331** CANdi coprocessor on ESP32-S3 PSRAM when supplied with your own licensed `32 MB` PCMCIA card image (`/tech2/tech2.bin`), while keeping local `0x247`/`0x647` `Icm2Emulator` coexistence active.
- **Saab WIS Workshop Viewer:** Browse workshop chapters, fault-trace procedures, and zoomable/invertible wiring schematics directly on the `480x320` touchscreen (`/WIS/`).

| Tech 2 Main Screen | WIS Chapter Browser | WIS Article Reader |
| :---: | :---: | :---: |
| <a href="IMG/tech2-normal-main-menu.jpg"><img src="IMG/tech2-normal-main-menu.jpg" width="270" alt="Tech 2 Normal Mode"></a> | <a href="IMG/wis-home-chapters.jpg"><img src="IMG/wis-home-chapters.jpg" width="270" alt="WIS Home Chapters"></a> | <a href="IMG/wis-article-reader.jpg"><img src="IMG/wis-article-reader.jpg" width="270" alt="WIS Article Reader"></a> |

---

## 2. 3-MCU Hardware Architecture

| Node | Sketch Folder | Target MCU | Primary Vehicle & Internal Roles |
| :--- | :--- | :--- | :--- |
| **Master Display & App Host** | `s3_master/` | **ESP32-S3** (`16 MB` Flash, `8 MB` OPI PSRAM) | `480x320` SPI TFT + capacitive touch, MicroSD (`SPI2`), Saab Matte UI, Gunk Diagnostics, CIM/TCM/LED apps, Module Flasher, WIS, Tech 2 + CANdi |
| **P-Bus & SID-HPD Co-Processor** | `c6_pbus_hpd/` | **ESP32-C6 #1** | `500 kbps` HS-CAN **P-Bus** (`SN65HVD230`), `115.2 kbps` top-dash **SID-HPD** differential UART driver, T8 Mode `$01` & `$23` live telemetry |
| **I-Bus, SW-CAN HVWU & RTC Co-Processor** | `c6_ibus_rtc/` | **ESP32-C6 #2** | `33.333 / 83.333 kbps` SW-CAN **I-Bus** (`TH8056` with `MODE0`/`MODE1` `12V` HVWU), `DS1339` I2C RTC, `Icm2Emulator` (`0x627` / `0x310`), high-speed UART relay |

---

## 3. Offline MicroSD Setup (`tools/build_sdcard.py`)

Format a quality **FAT32 MicroSD card** (`8 GB – 32 GB`) and run the clean-room Python 3 helper to create all required directories, install all 36 `gmlan_*.json` diagnostic schemas, and optionally import assets from your own licensed **Tech2Win**, **GlobalTIS**, and **Saab WIS / OpenWIS** installations:

```bash
# 1. Create clean SD_CARD_READY folder tree + 36 GMLAN JSON diagnostic schemas:
python tools/build_sdcard.py --out SD_CARD_READY

# 2. Or import directly from your licensed local Tech2Win / GlobalTIS / WIS directories:
python tools/build_sdcard.py --out SD_CARD_READY \
    --tech2win "C:/Users/Public/General Motors/Tech2Win/pcmcia" \
    --globaltis "C:/GlobalTIS/sps_cache" \
    --wis "C:/OpenWIS/saab_9440"
```

### MicroSD Directory Layout
- `/saab_diag/modules/gmlan_*.json` — 36 clean-room NG9-3 GMLAN diagnostic module schemas (pre-installed by `build_sdcard.py`)
- `/SECURITY/sec_vault.bin` — User-generated `$27` SecurityAccess key-record vault from your licensed Tech2Win/GlobalTIS setup (`/SECURITY/BACKUPS/` stores automatic vault backups)
- `/FLASHER/` — User-supplied SPS module flash packages (`manifest.json` + `.gbf`/`.bin`) and `/FLASHER/_DUMPS/`
- `/TCM_TUNES/` & `/TCM_TUNES/BACKUPS/` — `AW55-50SN` `64 KB` calibration backups and `.gbf` exports
- `/CIM_EEPROM/` — Non-destructive `$1A` CIM identity snapshots
- `/LED_ENABLE/` — Automatic per-VIN factory `UEC`/`REC` lighting configuration backups
- `/tech2/tech2.bin` — User-supplied `32 MB` Tech 2 PCMCIA card image
- `/WIS/` — User-supplied Saab WIS workshop articles & diagrams
- `/LOGS/` — Timestamped CAN, flasher, and diagnostic session logs

```text
SD_CARD_READY/
├── saab_diag/modules/gmlan_*.json   # 36 clean-room NG9-3 GMLAN module schemas
├── SECURITY/                        # Place your local sec_vault.bin here (+ BACKUPS/)
├── FLASHER/                         # User SPS module flash packages (+ _DUMPS/)
├── TCM_TUNES/                       # AW55-50SN calibration backups & .gbf exports
├── CIM_EEPROM/                      # Non-destructive $1A CIM identity snapshots
├── LED_ENABLE/                      # Automatic per-VIN factory UEC/REC lighting backups
├── tech2/                           # User-supplied 32 MB Tech 2 PCMCIA image
├── WIS/                             # User-supplied Saab WIS workshop articles & diagrams
└── LOGS/                            # Timestamped CAN, flasher & diagnostic logs
```

---

## 4. Building & Flashing Firmware (Prebuilt Binary or Arduino IDE / CLI)

### Option A — Flash Prebuilt In-Car Public `s3_master` Release Binary
A pre-compiled public **ESP32-S3** application binary (`ICM_ENABLE_GPL_GAMES = 0`, `GUNKDIAG_PRIVATE_REMAN = 0`, `ICM_ENABLE_SAS_GRANT = 0`) is provided in [`releases/icm67_s3_incar_public_v2.0.bin`](releases/icm67_s3_incar_public_v2.0.bin) (`16 MB` Flash, `app3M_fat9M_16MB` partition scheme, `OPI PSRAM`).

### Option B — Compile from Source (`Arduino IDE 2.x` / `arduino-cli`)
1. Install **esp32 by Espressif Systems (`3.x`)** in Arduino Boards Manager (`https://espressif.github.io/arduino-esp32/package_esp32_index.json`).
2. Install required libraries: **`LovyanGFX`**, **`ArduinoJson`** (`7.x`), and **`ESP-LARA`** (BSD-2-Clause OpenLara engine; see [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md)).
3. Compile `s3_master` with exact FQBN:
   ```bash
   arduino-cli compile --fqbn esp32:esp32:esp32s3:FlashSize=16M,PartitionScheme=app3M_fat9M_16MB,PSRAM=opi,CDCOnBoot=cdc,USBMode=default s3_master
   ```

| `s3_master` (ESP32-S3) IDE Settings | `c6_pbus_hpd` (ESP32-C6 #1) Settings | `c6_ibus_rtc` (ESP32-C6 #2) Settings |
| :---: | :---: | :---: |
| <a href="IMG/arduino-ide-s3-master-settings.png"><img src="IMG/arduino-ide-s3-master-settings.png" width="270" alt="S3 Master Settings"></a> | <a href="IMG/arduino-ide-c6-pbus-hpd-settings.png"><img src="IMG/arduino-ide-c6-pbus-hpd-settings.png" width="270" alt="C6 P-Bus Settings"></a> | <a href="IMG/arduino-ide-c6-ibus-rtc-settings.png"><img src="IMG/arduino-ide-c6-ibus-rtc-settings.png" width="270" alt="C6 I-Bus Settings"></a> |

---

## 5. Related Clean-Room Saab 9-3 (`9440`) Protocol Specifications
Full wire-level GMLAN DIDs, `$AE` DeviceControl CPIDs, `$3B` coding bitfields, and C99 headers for all 36 NG9-3 control modules are documented in the companion **[openLAN93ng](https://github.com/jbsanderson92/openLAN93ng)** 27-repository specification suite.

---

## 6. License & Trademark Notice
- **Software, Firmware, Scripts & Releases:** [**PolyForm Noncommercial License 1.0.0**](LICENSE.md) (`SPDX: PolyForm-Noncommercial-1.0.0`).
- **Hardware Wiring, Pinouts & Mounts:** [**CC BY-NC-SA 4.0**](LICENSE.md).
- **Trademarks:** `ICM67™`, `GunkDiag™`, `Gunk Diagnostics™`, `GunkDong™`, and `Gunk Dongle™` are trademarks of **Sanderson Tech LLC**. Saab, GM, GMLAN, Tech 2, GlobalTIS, and Trionic are trademarks of their respective owners and are referenced solely under nominative fair use to describe vehicle interoperability.
