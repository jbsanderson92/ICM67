#ifndef S3_MASTER_ICM2_UI_H
#define S3_MASTER_ICM2_UI_H

#include <Arduino.h>
#include <stdint.h>

#include "../user_config.h"
#include "../shared_protocol.h"
#include "shared_state.h"
#include "display_hw.h"
#include "touch_nav.h"

void initIcm2Ui();
void taskUiRender(void* param);
const lgfx::IFont* icm2UiFont24();
const lgfx::IFont* icm2UiFont30();
struct UiThemePalette;
const UiThemePalette& icm2UiActivePalette();
void icm2UiMarkAllDirty();

// Normal ICM67 boot: true when this boot is a soft return from a standalone app while the car
// (0x060) is OFF / sleeping -> the UI stays dark and the panel goes straight to SLPIN.
void icm2UiSetBootAsleep(bool asleep);
// Warm return from standalone reboot app: restore exact menu branch, scroll offset, and selection.
void icm2UiRestoreReturnMenu(uint16_t screenRaw, int16_t scrollPx, int16_t selIdx);

// ---- Standalone shell host (SD FLASHER / SAAB DIAG soft-reboot apps) ------------------------
// The renderer runs the app's screens with the shared ICM67 chrome (header, top-left EXIT,
// unified confirm modal, theme palette). No C6 settings pushes, no Comfort Shut-Off.
enum Icm2UiShellApp : uint8_t {
    ICM2_SHELL_FLASHER   = 1,
    ICM2_SHELL_SAAB_DIAG = 2,
    ICM2_SHELL_TCM_MOD   = 3
};
void initIcm2UiShell(uint8_t shellApp);
// Called (UI task) after the user confirms EXIT and the dialog has been dismissed. Must perform
// app cleanup, release Flash-Safe and call icmExitToIcm67WithPower() (never returns).
void icm2UiSetShellExitHandler(void (*handler)());

// ---- Honest P-Bus / I-Bus link states (IcmBusLinkState, see shared_protocol.h) --------------
// Implemented in s3_master.ino; fed by every UART owner (normal core-0 task or standalone).
void    icmS3LinkOnHeartbeat(uint8_t srcNode, const IcmHeartbeatPayload& hb, uint8_t payloadLen, uint32_t nowMs);
void    icmS3LinkService(uint32_t nowMs, bool c1Online, bool c2Online);
uint8_t icmS3BusLinkState(uint8_t busId);   // ICM_BUS_PBUS / ICM_BUS_IBUS
void    icmS3RequestBusDiagPoll();          // UI: poll ICM_MSG_BUS_DIAG (Hardware & Bus Status screen)
bool    icmS3TakeBusDiagPollRequest();      // UART owner: consume one pending poll request

struct Icm2UiAliveDiag {
    uint32_t beats;
    uint8_t  screen;
    uint8_t  targetBl;
    uint8_t  liveBl;
    bool     bootRevealDone;
    bool     standbySleeping;
    bool     screenBlanked;
    bool     panelSleeping;
    bool     spriteReady;
    bool     revealPending;
};
void icm2UiGetAliveDiag(Icm2UiAliveDiag& out);

#endif // S3_MASTER_ICM2_UI_H
