// =============================================================================
// led_enable_app.h - Standalone Soft-Reboot LED Bulb-Check Configurator
// -----------------------------------------------------------------------------
// Clean-room GMLAN 33.333 kbps SW-CAN I-Bus configuration app based on the
// openUEC (0x24F -> 0x64F, DIDs 0x90, 0x40, 0x4D) and openREC (0x249 -> 0x649,
// DID 0x45) public protocol specifications.
// =============================================================================
#ifndef S3_MASTER_LED_ENABLE_APP_H
#define S3_MASTER_LED_ENABLE_APP_H

class IcmLinkPort;
class IcmRouter;

// Dispatched at top of s3_master.ino setup() on ICM_BOOT_LED_ENABLE. Never returns.
void ledEnableAppRun(IcmLinkPort* c6Port, IcmRouter* router);

#endif // S3_MASTER_LED_ENABLE_APP_H
