#pragma once
#include <stdint.h>
#include "shared_state.h"

class IcmRouter;

// Live Icm2Emulator coexistence & local S3 I-Bus loopback (Tech 2 + FLASHER)
void icm2CoexistAttachRouter(IcmRouter* router, bool toolModeActive);
void icm2CoexistInitOnSdReady(IcmRouter* router, bool forceWake, bool lockSpi = true);
void icm2CoexistTick(bool ignOrToolActive, bool lockSpi = true);
void icm2CoexistTeeToolIbusTx(uint16_t canId, uint8_t dlc, const uint8_t* data);
void icm2CoexistSetSwcanHighSpeed(bool highSpeed83k);
// true when the local S3 Icm2Emulator owns 0x247 -> 0x647 (not Passive + Audio/O-Bus Emu TX on).
// When false, ESP32 Tech 2 0x247 requests go to the physical I-Bus (factory ICM2 answers) and the
// emulator transmits nothing on 0x647/0x547/0x627.
bool icm2S3ResponderActive();

// Parked-vehicle launch interlocks (with >= 2000 ms bench bypass)
bool icm2CheckTech2LaunchAllowed(const VehicleStateSnapshot& st, uint32_t nowMs, const char*& reasonOut);
bool icm2CheckFlasherLaunchAllowed(const VehicleStateSnapshot& st, uint32_t nowMs, const char*& reasonOut);
