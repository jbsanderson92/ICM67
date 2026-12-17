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

// Parked-vehicle launch interlocks (with >= 2000 ms bench bypass)
bool icm2CheckTech2LaunchAllowed(const VehicleStateSnapshot& st, uint32_t nowMs, const char*& reasonOut);
bool icm2CheckFlasherLaunchAllowed(const VehicleStateSnapshot& st, uint32_t nowMs, const char*& reasonOut);
