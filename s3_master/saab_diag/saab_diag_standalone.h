// =============================================================================
// saab_diag/saab_diag_standalone.h - Standalone soft-reboot SAAB DIAG (BOOT_MODE_SAAB_DIAG)
// -----------------------------------------------------------------------------
// Dispatched at the very top of s3_master.ino setup() BEFORE Icm2Emulator, SidRenderer, the SD
// loggers or any dashboard UI task start. Boots only: display (PWM held at 0), FT5x06 touch,
// exclusive microSD (/saab_diag/ shards), a minimal S3 <-> C6 UART router that keeps
// ICM_HB_FLG_FLASH_SAFE asserted on both C6 nodes (periodic dashboard TX paused, passive
// 0x060 / speed / RPM / voltage telemetry still forwarded) and the shared ICM67 renderer in
// shell mode with a top-left EXIT button.
// =============================================================================
#ifndef S3_MASTER_SAAB_DIAG_STANDALONE_H
#define S3_MASTER_SAAB_DIAG_STANDALONE_H

#include <stdint.h>
#include "../build_profile.h"

class IcmLinkPort;
class IcmRouter;

enum SaabDiagLaunchRole : uint8_t {
    SAAB_ROLE_DIAG        = 0,
    SAAB_ROLE_MARRIAGE    = 1,
    SAAB_ROLE_KEYS        = 2,
};

void               saabDiagUiSetLaunchRole(SaabDiagLaunchRole role);
SaabDiagLaunchRole saabDiagUiGetLaunchRole();
const char*        saabDiagUiShellHeaderTitle();

// Never returns (EXIT -> session cleanup -> Flash-Safe release -> silent exit -> esp_restart()).
void saabDiagStandaloneRun(IcmLinkPort* c6Port, IcmRouter* router, SaabDiagLaunchRole role = SAAB_ROLE_DIAG);

// Clean 1-tap handoff from CIM Adjustment -> Module Flasher (ICM_BOOT_FLASHER). Never returns.
void saabDiagStandaloneLaunchFlasher();

// Spawns taskUiRender on the statically-reserved 16 KB internal DRAM stack in s3_master.ino
// and wires g_taskHandleUi (used by normal dashboard boot and standalone shell modes).
bool icmSpawnStaticUiRenderTask(const char* taskName);

#endif // S3_MASTER_SAAB_DIAG_STANDALONE_H
