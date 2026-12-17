# Saab 9-3 (9440) ICM67 + Embedded Tech 2 / CANdi / GMLAN / WIS Platform

Open-source 3-MCU **ESP32-S3 + Dual ESP32-C6** replacement infotainment display (**ICM2 / ICM67**), top-dash **SID-HPD** controller, virtual MOST **O-Bus** emulator, **Trionic 8 live telemetry**, **GoCAN** fault scanner, **GMLAN `$23`/`$34`/`$36` SD module backup & flasher**, offline **Saab WIS 3.0** workshop manual & wiring diagram viewer, and **embedded dual-68EC020 Tech 2 + CANdi emulator** with offline **Security Access** for 2003–2012 Saab 9-3 (NG 9440).

| OEM ICM67 Boost & Menu UI | Embedded Saab Tech 2 (`148.000`) + CANdi |
| :---: | :---: |
| <a href="IMG/home-boost-gauge.jpg"><img src="IMG/home-boost-gauge.jpg" width="410" alt="ICM67 Main Menu & Live Boost Gauge"></a> | <a href="IMG/tech2-tiny-mode-splash.jpg"><img src="IMG/tech2-tiny-mode-splash.jpg" width="410" alt="Embedded Tech 2 Tiny Mode Welcome Screen"></a> |

<sub>*(Click any photo or screenshot in this guide to open the full-size high-resolution image.)*</sub>

> **If you found this project useful and want to help fund future builds** —or just want to help me survive the "Why did we spend $200 on AI credits this month?" conversation with my girlfriend—**consider tossing a few bucks in the tip jar.** Every donation goes straight toward tokens and keeping me out of the doghouse.
>
> [![Donate via PayPal](https://img.shields.io/badge/Donate-PayPal-00457C?style=for-the-badge&logo=paypal&logoColor=white)](https://www.paypal.com/donate/?business=KK8LANY5RT7ZC&no_recurring=0&item_name=to+support+more+3AM+projects&currency_code=USD)

---

> **Clean Public Release & Car-Safe Defaults**
> - **Zero proprietary binaries bundled:** No GM/Saab ROMs, Tech 2 PCMCIA `.bin` images, WIS databases, game ROMs/WADs, or personal vehicle immobilizer keys are included in this repository. Follow **Section 4 & Section 5** below to prepare your FAT32 MicroSD card from your own licensed software.
> - **Passive First-Boot Default:** Out of the box, the firmware boots into **`DEBUG: ON - PASSIVE`** (listen-only gauges, telemetry, and SID-HPD) so it transmits **zero** CAN frames onto your car's bus until you select an active ICM2 clone mode or open a parked diagnostic tool.

---

## 1. Visual Tour & On-Car Capabilities

### A. OEM ICM67 Dash UI, Trionic 8 Live Telemetry & `espTECH32` Suite
Replaces a failing or missing Saab 9-3 ICM2 screen with an 80 MHz DMA-driven 480×320 IPS touchscreen, 7 swipeable gauge cards (including auto-resetting **Boost Peak** and **Trionic 8 `$23` per-cylinder Knock & Misfire counters**), virtual MOST O-Bus emulation (eliminating optical ring fault codes when running aftermarket audio), and the integrated **`espTECH32`** diagnostic launcher.

| Live Boost Gauge & OEM Menu | Trionic 8 Knock / Misfire / Ignition Card | `SETTINGS > espTECH32` Diagnostic Suite |
| :---: | :---: | :---: |
| <a href="IMG/home-boost-gauge.jpg"><img src="IMG/home-boost-gauge.jpg" width="270" alt="Home Boost Gauge"></a> | <a href="IMG/home-trionic8-telemetry.jpg"><img src="IMG/home-trionic8-telemetry.jpg" width="270" alt="Trionic 8 Live Telemetry"></a> | <a href="IMG/menu-esptech32-tools.jpg"><img src="IMG/menu-esptech32-tools.jpg" width="270" alt="espTECH32 Tools Menu"></a> |

---

### B. Embedded Dual-68k Saab Tech 2 + CANdi Emulator
Runs BOTH the Tech 2 **MC68332** main CPU and the **CANdi MC68331** coprocessor on the ESP32-S3, talking directly to your vehicle's **500 kbps P-Bus** and **33.333 kbps Single-Wire I-Bus** through the two ESP32-C6 CAN modems (`C1:OK` / `C2:OK`)—while keeping the S3's own `Icm2Emulator` (`0x627` / `0x310` + local `0x247`↔`0x647` loopback) alive in the background so you can even marry/divorce the ICM67 to your car from inside its own screen without triggering missing-ICM DTCs.

Includes a **persistent bottom `SF1–SF4` softkey bar** across every page, a compact Page 2 numeric keypad (`0–9`, `SAS AUTH`, `SETTINGS`, `ICM2`), **live-preview button opacity (`10%–95%`)**, and three persisted viewing modes:
- **`NORMAL`:** Full-screen 480×300 anti-aliased Tech 2 LCD with translucent overlay controls.
- **`TINY TECH2`:** Unobstructed 240×180 (exact 3:4) center Tech 2 frame surrounded by all navigation keys.
- **`BIG BUTTONS`:** Enlarged touch targets and hitboxes for effortless in-car tapping.

| `NORMAL` Full-Screen View | `TINY TECH2` Unobstructed Frame | `BIG BUTTONS` Mode |
| :---: | :---: | :---: |
| <a href="IMG/tech2-normal-main-menu.jpg"><img src="IMG/tech2-normal-main-menu.jpg" width="270" alt="Tech 2 Normal Main Menu"></a> | <a href="IMG/tech2-tiny-mode-splash.jpg"><img src="IMG/tech2-tiny-mode-splash.jpg" width="270" alt="Tech 2 Tiny Mode Splash"></a> | <a href="IMG/tech2-big-buttons-menu.jpg"><img src="IMG/tech2-big-buttons-menu.jpg" width="270" alt="Tech 2 Big Buttons Menu"></a> |

| Page 2 Compact Keypad & Live `SAS AUTH` | Live Opacity (`10%`) + `TINY TECH2` | Live Opacity (`66%`) + `BIG BUTTONS` |
| :---: | :---: | :---: |
| <a href="IMG/tech2-page2-keypad-sas-auth.jpg"><img src="IMG/tech2-page2-keypad-sas-auth.jpg" width="270" alt="Tech 2 Page 2 Keypad and SAS Banner"></a> | <a href="IMG/tech2-settings-tiny-low-opacity.jpg"><img src="IMG/tech2-settings-tiny-low-opacity.jpg" width="270" alt="Overlay Settings 10% Tiny Mode"></a> | <a href="IMG/tech2-settings-big-high-opacity.jpg"><img src="IMG/tech2-settings-big-high-opacity.jpg" width="270" alt="Overlay Settings 66% Big Buttons"></a> |

---

### C. On-Device Offline Security Access (`0x00FE0000` SSA Card Patcher) & GMLAN SD Flasher
- **`espTECH32 > SECURITY ACCESS`:** Reads, pre-seeds, authorizes, or virginizes the 714-byte SSA block at `0x00FE0000` inside `/tech2/Saab 148.bin` directly on the MicroSD card (`"r+"` non-truncating Intel StrataFlash persistence) against `/SAS_SD` shards in ~15 ms—no laptop, RS-232 dongle, or TIS PC needed in the car.
- **`SD FLASHER`:** Standalone GMLAN ISO-TP utility supporting `$23` 64-byte chunked ECU memory backups (`/FLASHER/_DUMPS/`), `DRY RUN`, `$34`/`$36` module programming (including 83.333 kbps SWCAN high-speed mode), and built-in 16-bit `$27` seed/key calculation (`sec_algo`). Protected by a parked-vehicle (`0 MPH` + `0 RPM`) safety interlock.

| `SECURITY ACCESS` — Virginized (`REMOVE`) | `SECURITY ACCESS` — Authorized `16/16` (`ACCESS`) | Standalone GMLAN `SD FLASHER` |
| :---: | :---: | :---: |
| <a href="IMG/security-access-virgin.jpg"><img src="IMG/security-access-virgin.jpg" width="270" alt="Security Access Virgin"></a> | <a href="IMG/security-access-post-auth.jpg"><img src="IMG/security-access-post-auth.jpg" width="270" alt="Security Access Post Auth"></a> | <a href="IMG/sd-flasher-cim-package.jpg"><img src="IMG/sd-flasher-cim-package.jpg" width="270" alt="SD Flasher CIM Package"></a> |

---

### D. Standalone Offline Saab WIS 3.0 Workshop Manual & Parked Retro Games
- **`SAAB WIS`:** Browse thousands of model-year-filtered Saab 9-3 (`9440`) service procedures, component location tables, GoCAN-linked DTC guides, and zoomable/invertible wiring & connector diagrams right in the dash.
- **`espTECH32 > GAMES`:** Parked-only standalone emulators (**Cube Boy GB/GBC**, plus optional **Doom** and **Tomb Raider / OpenLara**) running completely isolated from the vehicle CAN buses.

| Saab WIS Chapter Browser | WIS Procedure & Component Table |
| :---: | :---: |
| <a href="IMG/wis-home-chapters.jpg"><img src="IMG/wis-home-chapters.jpg" width="410" alt="Saab WIS Home Chapters"></a> | <a href="IMG/wis-article-reader.jpg"><img src="IMG/wis-article-reader.jpg" width="410" alt="Saab WIS Article Reader"></a> |

| WIS Diagram Viewer (`FIT` Light Mode) | WIS Diagram (`1x`/`2x` Zoom + `INVERT` Dark Mode) | Parked-Only `GAMES` Launcher |
| :---: | :---: | :---: |
| <a href="IMG/wis-diagram-fit.jpg"><img src="IMG/wis-diagram-fit.jpg" width="270" alt="Saab WIS Diagram Fit"></a> | <a href="IMG/wis-diagram-zoom-invert.jpg"><img src="IMG/wis-diagram-zoom-invert.jpg" width="270" alt="Saab WIS Diagram Zoom Invert"></a> | <a href="IMG/games-launcher-menu.jpg"><img src="IMG/games-launcher-menu.jpg" width="270" alt="espTECH32 Games Menu"></a> |

---

## 2. Hardware Architecture & Pinout (`user_config.h`)

The platform distributes real-time dual-bus CAN/UART timing and high-speed UI/emulation across three Espressif MCUs linked over a 1 Mbps CRC-checked COBS UART chain:

| MCU | Sketch Folder | Target Board | Primary Responsibilities |
| :--- | :--- | :--- | :--- |
| **Master** | `s3_master/` | **ESP32-S3 N16R8** (16 MB Flash + **8 MB OPI PSRAM**) | 480×320 ST7796 SPI TFT (80 MHz DMA), FT5x06/FT6336 I2C touch (`0x38`), **FAT32 MicroSD** on shared SPI2, USB-C CDC/SLCAN/MSC, dual-68k Tech 2 + CANdi emulator, 1:1 `Icm2Emulator` virtual EEPROM |
| **Node 2** | `c6_ibus_rtc/` | **ESP32-C6** | **33.333 kbps GMLAN Single-Wire CAN (I-Bus)** via TH8056 / NCV7356 (with 12V HV Wake & 83.333 kbps high-speed mode), optional DS1339 / DS3231 I2C RTC (`0x68`), 1 Mbps COBS relay |
| **Node 1** | `c6_pbus_hpd/` | **ESP32-C6** | **500 kbps High-Speed CAN (P-Bus)** via SN65HVD230 / TJA1051T/3 + optional 115.2 kbps top-dash **Saab SID-HPD** display driver |

### Default Pin Map (Editable in `user_config.h`)
- **ESP32-S3 (`s3_master`):**
  - **Shared SPI2 (LCD + MicroSD):** `SCK = 12`, `MOSI = 11`, `MISO = 13`
  - **MicroSD Slot (Required):** `CS = 7` (`20 MHz`, auto-fallback `4 MHz`)
  - **ST7796 480×320 Display:** `CS = 10`, `DC = 9`, `RST = 14`, `BL (PWM) = 8` (also supports `ILI9488`, `ILI9341`, `ST7789` via `LCD_PANEL_DRIVER`)
  - **Capacitive Touch (`0x38`):** `SDA = 17`, `SCL = 18`, `RST = 16`, `INT = 15` (also supports `GT911` and SPI `XPT2046` via `TOUCH_DRIVER`)
  - **Optional Physical Buttons (active-LOW):** `LEFT/BACK = 6`, `RIGHT/ENTER = 21`
  - **1 Mbps UART1 Link to Node 2:** `RX = 4` (← Node 2 GPIO 3), `TX = 5` (→ Node 2 GPIO 2)
- **Node 2 — ESP32-C6 (`c6_ibus_rtc`):**
  - **33.333 kbps SWCAN (TH8056 / NCV7356):** `TX = 4`, `RX = 5`, `MODE0 = 23`, `MODE1 = 22` (set mode pins to `-1` if hardwired)
  - **Optional DS1339 / DS3231 RTC (`0x68`):** `SDA = 20`, `SCL = 19`, `SQW = 18` (`ENABLE_DS1339_RTC`)
  - **UART1 to S3:** `RX = 2`, `TX = 3` | **UART0 to Node 1:** `TX = 16`, `RX = 17` | **LED:** `15`
- **Node 1 — ESP32-C6 (`c6_pbus_hpd`):**
  - **500 kbps P-Bus CAN:** `TX = 0`, `RX = 1`
  - **Optional Saab SID-HPD (115.2 kbps):** `TX = 4`, `RX = 5` (`ENABLE_SID_HPD`)
  - **UART0 to Node 2:** `TX = 16`, `RX = 17` | **LED:** `15`

---

## 3. Building & Flashing Firmware

### Step 1: Install Core & Libraries
1. Install **Arduino IDE 2.3+** (or **`arduino-cli`**).
2. Add the Espressif Boards Manager URL under **File → Preferences**:
   ```text
   https://espressif.github.io/arduino-esp32/package_esp32_index.json
   ```
   Open **Tools → Board → Boards Manager** and install **`esp32` by Espressif Systems (v3.x)**.
3. Open **Tools → Manage Libraries** and install:
   - **`LovyanGFX`** (by lovyan03)
   - **`ArduinoJson`** (by Benoit Blanchon, v7.x)
   - *(Optional)* If you also want the parked-only Doom and Tomb Raider engines alongside the built-in Cube Boy (`gnuboy`) emulator, place **`ESP-DOOM`** and **`ESP-LARA`** in `Documents/Arduino/libraries/` and set `ICM_ENABLE_DOOM 1` / `ICM_ENABLE_OPENLARA 1` in `s3_master/games/game_boot.h`. (`Musashi` MC68EC020 and `gnuboy` are already vendored in `s3_master/src/`.)

### Step 2: Arduino IDE `Tools` Menu Settings (Click Any Screenshot to Expand)
Keep the repository folder structure intact so all three sketches resolve `../user_config.h`, `../shared_protocol.h`, `../common/`, `../icm2_virtual_eeprom.h`, and `../SaabOfflineSas.h`.

| 1) `s3_master` (ESP32-S3 Master) | 2) `c6_ibus_rtc` (Node 2 — I-Bus/RTC) | 3) `c6_pbus_hpd` (Node 1 — P-Bus/HPD) |
| :---: | :---: | :---: |
| <a href="IMG/arduino-ide-s3-master-settings.png"><img src="IMG/arduino-ide-s3-master-settings.png" width="255" alt="Arduino IDE s3_master Tools Settings"></a> | <a href="IMG/arduino-ide-c6-ibus-rtc-settings.png"><img src="IMG/arduino-ide-c6-ibus-rtc-settings.png" width="255" alt="Arduino IDE c6_ibus_rtc Tools Settings"></a> | <a href="IMG/arduino-ide-c6-pbus-hpd-settings.png"><img src="IMG/arduino-ide-c6-pbus-hpd-settings.png" width="255" alt="Arduino IDE c6_pbus_hpd Tools Settings"></a> |

- **`s3_master/s3_master.ino` (ESP32-S3 N16R8):**
  - **Board:** `ESP32S3 Dev Module`
  - **USB CDC On Boot:** `Enabled`
  - **Flash Mode:** `QIO 80MHz` | **Flash Size:** `16MB (128Mb)`
  - **Partition Scheme:** `16M Flash (3MB APP/9.9MB FATFS)` *(or `Huge APP 3MB No OTA`)*
  - **PSRAM:** `OPI PSRAM` *(Required!)*
  - **Upload Mode:** `UART0 / Hardware CDC` | **USB Mode:** `USB-OTG (TinyUSB)` *(enables `USB SD DRIVE` MSC access over USB)*
- **`c6_ibus_rtc/c6_ibus_rtc.ino` & `c6_pbus_hpd/c6_pbus_hpd.ino` (Both ESP32-C6 Nodes):**
  - **Board:** `ESP32C6 Dev Module`
  - **USB CDC On Boot:** `Enabled`
  - **Flash Size:** `4MB (32Mb)` | **Partition Scheme:** `Default 4MB with spiffs (1.2MB APP/1.5MB SPIFFS)`

#### Command-Line Build (`arduino-cli`)
```powershell
arduino-cli compile --fqbn "esp32:esp32:esp32s3:FlashSize=16M,PSRAM=opi,USBMode=default,CDCOnBoot=cdc,PartitionScheme=app3M_fat9M_16M" s3_master
arduino-cli compile --fqbn "esp32:esp32:esp32c6:CDCOnBoot=cdc" c6_ibus_rtc
arduino-cli compile --fqbn "esp32:esp32:esp32c6:CDCOnBoot=cdc" c6_pbus_hpd
```

---

## 4. Required MicroSD Card File Structure

Format a **4 GB – 32 GB MicroSDHC card as `FAT32` (MBR partition table, 32 KB clusters)**.
> Cards `64 GB` and larger default to `exFAT` in Windows/macOS—use *GUIFormat (`fat32format`)* or *Rufus* to format them as **FAT32**, because the ESP32 SPI SD driver requires FAT32.

<p align="center">
  <a href="IMG/sd-card-root-folders.png"><img src="IMG/sd-card-root-folders.png" width="540" alt="FAT32 MicroSD Root Folder Layout"></a><br>
  <sub><b>Expected FAT32 MicroSD Root Folders</b> (click to expand — copy <code>sd_card_template/</code> to create this skeleton automatically)</sub>
</p>

```text
SD_ROOT (FAT32)
├── vehicle_cfg.ini                 [OPTIONAL] Runtime VIN, Market (US_2006 / UK_MIXED / EU_METRIC), °F/°C & ACC defaults
├── user_config.json                [AUTO/OPT] Custom SID Page 0 format tokens & optional static $27 security_keys
├── icm2_eeprom.bin                 [AUTO]     Created on first boot (1:1 virtual ICM2 EEPROM & marriage state)
│
├── tech2/                          [REQUIRED FOR TECH 2 EMULATOR]
│   ├── eprom.bin                   [REQUIRED] 262,144 bytes (256 KB) Tech 2 system boot flash ROM
│   ├── Saab 148.bin                [REQUIRED] 33,554,432 bytes (32 MB) Saab NAO 148.000 PCMCIA linear flash image
│   │                                          (also accepts saab.bin, card.bin, or any >= 8 MB .bin in /tech2/)
│   └── candi.bin                   [OPTIONAL] 65,544 bytes CANdi MSI record blob (auto-extracted from Saab 148.bin if omitted)
│
├── SAS_SD/                         [REQUIRED FOR OFFLINE TECH 2 SECURITY ACCESS]
│   ├── F_3.bin .. F_C.bin          [OPTIONAL] Sorted 38-byte Security Access shards for Saab 9-3 (9440) MY2003..MY2012
│   └── <CARLINE>_<YEAR>.bin                   Indexed by VIN[3] (Carline: F=9-3, E=9-5) and VIN[9] (Year code)
│
├── FLASHER/                        [OPTIONAL — GMLAN MODULE BACKUP & SD FLASHER]
│   ├── <package_folder>/
│   │   ├── manifest.json                      Bus (IBUS/PBUS), tx_id/rx_id, sec_algo (e.g. "0x0361"), dump/flash layout
│   │   └── payload.bin                        Module binary (only needed for PROGRAM; not required for $23 READ/BACKUP)
│   ├── _DUMPS/                     [AUTO]     Saved $23 ECU memory backups with CRC32 verification
│   └── _LOGS/                      [AUTO]     Timestamped GMLAN / ISO-TP session logs
│
├── wis/                            [OPTIONAL — OFFLINE SAAB WIS 3.0 WORKSHOP READER]
│   ├── models.tsv                             Model list index (e.g. 9440 Saab 9-3)
│   ├── bookmarks.txt               [AUTO]     Saved procedure bookmarks
│   └── 9440/
│       ├── ch_<year>.tsv & toc_<year>.tsv     Chapter & table-of-contents indexes per model year
│       ├── dtc.tsv                            Fault code index linked to GoCAN DTC scanner
│       ├── docs.idx & docs.dat                Packed workshop procedures
│       └── imgs.idx & imgs.dat                Packed wiring & component diagrams
│
├── logs/                           [AUTO]     Created automatically for I-Bus, P-Bus, and GoCAN DTC CSV exports
│   ├── I-bus/
│   ├── P-bus/
│   ├── DTC/
│   └── Keyseed/
│
├── roms/                           [OPTIONAL] .gb / .gbc ROMs for Cube Boy emulator
├── saves/                          [AUTO/OPT] Cube Boy battery/RTC saves
├── doom/                           [OPTIONAL] .wad files (e.g. DOOM1.WAD, Freedoom) when built with ESP-DOOM
└── tomb/DATA/                      [OPTIONAL] 1996 Tomb Raider I *.PHD level files when built with ESP-LARA
```

---

## 5. How to Get or Generate the SD Card Files

### 1. `/tech2/eprom.bin` (Tech 2 System Boot ROM — Exact `262,144` Bytes)
The emulated MC68332 boots the authentic 256 KB Tech 2 system flash at `0x00000000`.
- **How to obtain:**
  - Dump the 256 KB onboard boot flash (`28F020` / `29F020`) from your own Vetronix/Bosch Tech 2 handset, **or**
  - Extract the `262,144`-byte boot flash image from an official Tech 2 system firmware update utility.
- **Check:** Confirm the file size is **exactly `262,144 bytes`** and place it at `/tech2/eprom.bin`.

### 2. `/tech2/Saab 148.bin` (32 MB Saab PCMCIA Linear Flash Image — `33,554,432` Bytes)
Raw 32 MB PCMCIA linear flash image for **Saab `148.000`** (NAO/English or your regional build).
- **How to obtain:**
  - **GlobalTIS / TIS2000:** Use *Software Download (SWDL) → Tech 2* in your licensed Saab TIS2000 or GlobalTIS installation to write **Saab 148.000** to a PCMCIA card or virtual Tech2Win / MCE PCMCIA `.bin` image, **or**
  - **Physical PCMCIA Card Dump:** Read your 32 MB Saab 148.000 Linear Flash card with an OmniDrive USB Linear Flash reader, a Linux laptop PCMCIA MTD slot (`dd if=/dev/mtd0 of="Saab 148.bin"`), or an RS-232 Tech 2 card dump utility.
- **Check:** Confirm the file size is **`33,554,432 bytes` (`32 MB`)** and copy it to **`/tech2/Saab 148.bin`**.
- **Write Persistence:** The firmware opens `/tech2/Saab 148.bin` with `"r+"` (never truncating) and emulates Intel StrataFlash erase/program commands on sector `0x00FE0000..0x00FEFFFF`, so Tech 2 Security Access (`PRE_AUTH` / `POST_AUTH`) and SPS requests persist straight to MicroSD.

### 3. `/tech2/candi.bin` (Optional 64 KB CANdi Firmware — `65,544` Bytes)
- **Auto-extracted automatically:** On boot, `s3_master` locates and decodes the embedded `"CANdi Application"` MSI record directly inside `/tech2/Saab 148.bin` (`0x000F0000`), so **a separate `candi.bin` file is usually unnecessary**.
- If using a custom card without an embedded CANdi blob, copy the `65,544`-byte `candi.bin` MSI record file from a Tech2Win / TIS2000 installation to `/tech2/candi.bin`.

### 4. `/SAS_SD/<CARLINE>_<YEAR>.bin` (Offline Security Access Shards)
To authorize Tech 2 Security Access completely offline on the ESP32-S3 (`espTECH32 > SECURITY ACCESS`, Tech 2 pre-launch auto-check, and mid-session `OTHER → SAS AUTH`), `SaabOfflineSas.h` binary-searches 38-byte sorted records in `/SAS_SD/<VIN[3]>_<VIN[9]>.bin` (for example, `/SAS_SD/F_6.bin` for a 2006 Saab 9-3 `YS3F...6...`).

Export the `TSECCODE` table from your licensed GlobalTIS / TIS2000 installation to `TSECCODE.csv` (`VIN, GROUP_ID, IMMO_RAW_HEX, INFO_RAW_HEX` or 4-char ASCII `IMMO, INFO`) and run this converter script to generate `/SAS_SD/`:

```python
# build_sas_shards.py — Packs GlobalTIS / TIS2000 TSECCODE.csv into /SAS_SD/<CARLINE>_<YEAR>.bin shards
import csv, os, struct
from collections import defaultdict

def encode_seccode(code4: str) -> bytes:
    key = b"alpha123"
    plain = (code4.strip()[:4].rjust(16, " ")).encode("ascii")
    out, prev = bytearray(16), 7
    for i, ch in enumerate(plain):
        shift = ((key[i & 7] + i) * prev) & 0xFF
        c = (ch + shift) & 0xFF
        out[i], prev = c, c
    return bytes(out)

shards = defaultdict(list)
with open("TSECCODE.csv", newline="", encoding="utf-8") as f:
    for row in csv.DictReader(f):
        vin = row["VIN"].strip().upper()
        if len(vin) != 17 or not vin[11:17].isdigit():
            continue
        plant, chassis = ord(vin[10]), int(vin[11:17])
        gid = int(row.get("GROUP_ID", 0))
        immo = bytes.fromhex(row["IMMO_RAW_HEX"]) if "IMMO_RAW_HEX" in row else encode_seccode(row["IMMO"])
        info = bytes.fromhex(row["INFO_RAW_HEX"]) if "INFO_RAW_HEX" in row else encode_seccode(row["INFO"])
        shards[f"{vin[3]}_{vin[9]}.bin"].append((plant, chassis, gid, immo[:16], info[:16]))

os.makedirs("SAS_SD", exist_ok=True)
for fname, recs in shards.items():
    recs.sort(key=lambda r: (r[0], r[1], r[2]))
    with open(os.path.join("SAS_SD", fname), "wb") as out:
        for r in recs:
            out.write(struct.pack("<BIB16s16s", *r))
```

### 5. `/vehicle_cfg.ini`, `/FLASHER/`, `/wis/`, and Optional Games
- **`/vehicle_cfg.ini`:** Copy `sd_card_template/vehicle_cfg.ini` to the SD root and enter your 17-character Saab VIN and market (`US_2006`, `UK_MIXED`, or `EU_METRIC`)—no firmware recompilation required. Even without `/vehicle_cfg.ini`, a fresh virgin board queries your car's CIM (`$1A 90` on `0x245`/`0x645`) to cache your VIN while preserving virgin marriage state (`0`) until married via Tech 2.
- **`/FLASHER/<pkg>/manifest.json`:** Start from `sd_card_template/FLASHER/_EXAMPLE_MODULE/manifest.json.example`. Supports numeric 16-bit GMLAN `$27` algorithms via `"sec_algo"` (e.g., `"0x0361"`, `"0x0339"`, `"0x0365"`, `"0x0367"`, `"0x0398"`, `"0x03A6"`), `"CIM_M16C"`, `"static_key"`, and `"security_optional"`.
- **`/wis/`:** Populate packed index/data files converted from your licensed Saab WIS 3.0 installation (`/wis/models.tsv` + `/wis/9440/{ch_*,toc_*,dtc.tsv,docs.idx,docs.dat,imgs.idx,imgs.dat}`).
- **Optional Games (`/roms/`, `/doom/`, `/tomb/DATA/`):** Place legal homebrew/user-dumped `.gb`/`.gbc` ROMs in `/roms/`, Shareware `DOOM1.WAD` / Freedoom / Steam/GOG WADs in `/doom/`, and 1996 Tomb Raider I `DATA/*.PHD` files (from Steam/GOG/CD) in `/tomb/DATA/`.

---

## 6. Quick-Start In-Car Workflow

1. **First Boot (`DEBUG: ON - PASSIVE`):** Plug the unit in or power via USB-C on the bench. Verify `C1` (P-Bus) and `C2` (I-Bus) link indicators or run `selftest` over USB Serial (`115200` baud).
2. **Choose Bus Mode (`Settings → Extra → Debug`):**
   - Keep **`ON - PASSIVE`** if your factory ICM is still installed alongside the display.
   - Select **`OFF` (Full 1:1 ICM2 Clone)** when replacing the factory ICM2 (ships virginized; marry via Tech 2 `Add/Remove → ICM`), or **`ON - FAKE`** for instant plug-and-play emulation without running a marriage procedure.
3. **Authorize Tech 2 Security Access (`Settings → espTECH32 → Security Access`):**
   - Tap **`ACCESS`** to seed your active vehicle VIN and authorize `POST_AUTH` (`16/16` shots) against `/SAS_SD`, or **`REMOVE`** to wipe `0x00FE0000` back to a clean `VIRGIN` card.
4. **Launch Tech 2 (`Settings → espTECH32 → ESP32 Tech2`):**
   - Keep the vehicle stationary (`>= 1 s` hold on a live bus; automatic bypass on the bench).
   - Use **`OTHER → SETTINGS`** at any time to adjust live overlay button opacity or switch between **`NORMAL`**, **`TINY TECH2`**, and **`BIG BUTTONS`**.
   - If a live module requests a mid-session `$27` seed (`PRE_AUTH`), tap **`OTHER → SAS AUTH`** to solve it on-card and soft-reboot straight back into `POST_AUTH`.
   - Hold **`EXIT`** for 5 seconds (or tap **`OTHER → ICM2`**) to flush SSA NVRAM and return cleanly to ICM67.

---

## Support Future Builds

> **If you found this project useful and want to help fund future builds** —or just want to help me survive the "Why did we spend $200 on AI credits this month?" conversation with my girlfriend—**consider tossing a few bucks in the tip jar.** Every donation goes straight toward tokens and keeping me out of the doghouse.
>
> [![Donate via PayPal](https://img.shields.io/badge/Donate-PayPal-00457C?style=for-the-badge&logo=paypal&logoColor=white)](https://www.paypal.com/donate/?business=KK8LANY5RT7ZC&no_recurring=0&item_name=to+support+more+3AM+projects&currency_code=USD)
