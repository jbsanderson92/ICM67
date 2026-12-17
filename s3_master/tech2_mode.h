#ifndef S3_MASTER_TECH2_MODE_H
#define S3_MASTER_TECH2_MODE_H

#include <stdint.h>

class IcmLinkPort;
class IcmRouter;

// One-shot NVS boot flag helpers:
// consumeTech2BootFlag() reads Preferences("icm2_boot")["t2_mode"] and
// immediately resets it to 0 so any unexpected reset safely returns to ICM2 UI.
bool consumeTech2BootFlag();
void requestTech2Reboot();

void tech2ModeSetup(IcmLinkPort* port, IcmRouter* router);
void tech2ModeLoop();
void tech2InjectLocalIbusRx(uint16_t canId, uint8_t dlc, const uint8_t* data);

#endif // S3_MASTER_TECH2_MODE_H
