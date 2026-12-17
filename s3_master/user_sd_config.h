#ifndef S3_MASTER_USER_SD_CONFIG_H
#define S3_MASTER_USER_SD_CONFIG_H

#include <stdint.h>
#include <stddef.h>
#include "shared_state.h"

#define USER_SD_CONFIG_PATH "/user_config.json"

struct SidPage0UserConfig {
    bool enabled;
    char topFmt[64];
    char midFmt[64];
    char botFmt[64];
    char orangeFmt[32];
};

// Reads /user_config.json if present on SD, or auto-generates a clean default
// file when missing. Must NOT be called while another caller holds Spi2Guard.
void userSdConfigLoadOrCreate();

// Thread-safe copy of the parsed sid_page0 configuration for Core 0/Core 1.
void userSdConfigGetSidPage0(SidPage0UserConfig& out, uint32_t* outGen = nullptr);

// ---- "starter_ae": Dash Controls START via GMLAN $AE DeviceControl on P-Bus 0x7E0 ----
//   "starter_ae": { "enabled": false, "cpid": "0x00", "mask_hi": "0x00", "mask_lo": "0x00",
//                   "state_hi": "0x00", "state_lo": "0x00", "max_crank_ms": 8000 }
struct StarterAeConfig {
    bool     enabled;
    uint8_t  cpid;      // 0x00 = unconfigured -> "SET AE CPID" toast, nothing transmitted
    uint8_t  maskHi;
    uint8_t  maskLo;
    uint8_t  stateHi;
    uint8_t  stateLo;
    uint32_t maxCrankMs; // clamped 500..8000 ms
};
void userSdConfigGetStarterAe(StarterAeConfig& out);

// ---- "security_keys": per-module $27 seed/key table (no recompiling) ----
//   "security_keys": { "<MODULE>_<RXID hex>_L<level hex>": { "seed": "1234", "key": "ABCD" }, ... }
//   e.g. "T8_7E8_L01" / "CIM_645_L01". "seed": "" = any seed (static key). Empty "key" = unconfigured.
#define USER_SEC_KEYS_MAX      16U
#define USER_SEC_KEY_MAX_BYTES 8U
enum UserSecKeyLookup : uint8_t {
    USER_SEC_NO_ENTRY     = 0,   // no entry for this module + rx_id + level
    USER_SEC_MATCH        = 1,   // keyOut populated
    USER_SEC_SEED_MISMATCH= 2,   // entries exist for module/rx/level but none matches the received seed
    USER_SEC_KEY_EMPTY    = 3    // matching entry has an empty key (placeholder)
};
uint8_t userSdConfigLookupSecurityKey(const char* module, uint16_t rxId, uint8_t level,
                                      const uint8_t* seed, size_t seedLen,
                                      uint8_t* keyOut, size_t keyCap, size_t& keyLenOut);
uint8_t userSdConfigSecurityKeyCount();

// Zero-heap token expander supporting:
//   {DTE}, {IMPG}, {AMPG}, {SPD}, {RPM}, {BST}, {CLT}, {BAT}, {OUT},
//   {FUEL}, {TRIP}, {DATE}, {CLK}
void userSdConfigFormatTokens(const char* fmt,
                              const VehicleStateSnapshot& st,
                              bool useImp,
                              bool clock24h,
                              char* out,
                              size_t outCap);

#endif // S3_MASTER_USER_SD_CONFIG_H
