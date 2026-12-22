# Third-Party Open-Source Notices

The **ICM67™** firmware and tools are licensed under the **PolyForm Noncommercial License 1.0.0** (software/firmware) and **CC BY-NC-SA 4.0** (hardware wiring/mounts), as set forth in [LICENSE.md](LICENSE.md).

The public prebuilt firmware binary (`releases/icm67_s3_incar_public_v2.0.bin`) links only permissive open-source third-party libraries (with `#define ICM_ENABLE_GPL_GAMES 0` enforced by default so zero GPLv2 code is compiled or linked into distributed binaries):

1. **LovyanGFX** — FreeBSD / 2-Clause BSD License (`Copyright (c) lovyan03`).
2. **ArduinoJson** — MIT License (`Copyright (c) Benoit Blanchon`).
3. **Musashi MC680x0 / CPU32 Core** (`s3_master/src/musashi/`) — MIT License (`Copyright (c) Karl Stenerud`).
4. **OpenLara / ESP-LARA** — 2-Clause BSD License (`Copyright (c) Timur Gagiev / XProger`). Enabled in prebuilt builds (`ICM_ENABLE_OPENLARA = 1`); requires user-supplied retail Tomb Raider (1996) data assets on MicroSD (`/tomb/`).
5. **arduino-esp32 / ESP-IDF** — Apache License 2.0 (`Copyright (c) Espressif Systems`).

### Optional Source-Only GPLv2 Game Bridges (Disabled in Prebuilt Binaries)
- **`s3_master/src/gnuboy/` & `game_cubeboy.cpp`** and **`ESP-DOOM` / `game_doom.cpp`** are gated behind `#define ICM_ENABLE_GPL_GAMES 0` in `s3_master/build_profile.h` and are **not** compiled into `releases/icm67_s3_incar_public_v2.0.bin`. Personal DIY builders compiling locally from source for their own private use may read the respective component notices before enabling `ICM_ENABLE_GPL_GAMES`.
