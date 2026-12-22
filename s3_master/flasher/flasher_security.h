// =============================================================================
// flasher_security.h - Pluggable GMLAN $27 SecurityAccess key providers
// -----------------------------------------------------------------------------
// The flasher never hard-codes seed/key algorithms. A provider object claims one
// or more manifest "security.algo" names and computes the key for a seed.
//
// Existing ICM67 code audit: the repo contains NO client-side $27 seed/key helper.
// (common/icm_t8_cipher is the T8 immobilizer 0x480/0x488 challenge-response, not
// SecurityAccess; common/icm_obus_diag only answers $27 as a *server* with NRC 0x33.)
// Hence "CIM_M16C" is exposed as a clean hook: seeds are logged to the session log
// and the request fails with a clear status until a key function is registered via
// flasherSetCimM16cKeyFn() or a full SecurityAccessProvider is registered.
// =============================================================================
#ifndef S3_MASTER_FLASHER_SECURITY_H
#define S3_MASTER_FLASHER_SECURITY_H

#include <Arduino.h>
#include <stddef.h>
#include <stdint.h>

#include "flasher_types.h"

class FlashSessionLog;

#define FLASHER_SEC_MAX_PROVIDERS  6U
#define FLASHER_SEC_MAX_KEY_BYTES  16U
#define FLASHER_SEC_ALGO_NONE      "NONE"
#define FLASHER_SEC_ALGO_CIM_M16C  "CIM_M16C"

enum FlashSecurityEvalStatus : uint8_t {
    FLASH_SEC_ALREADY_UNLOCKED = 0,   // $27 seed == 0x00 0x00 (GMW3110 sec 8.8)
    FLASH_SEC_KEY_READY        = 1,   // keyOut/keyLenOut populated; send $27 (level + 1)
    FLASH_SEC_NEED_KEY         = 2,   // no key available for non-zero seed
    FLASH_SEC_ERROR            = 3,   // malformed seed / provider error
};

class SecurityAccessProvider {
public:
    virtual ~SecurityAccessProvider() = default;
    virtual const char* name() const = 0;
    virtual bool supports(const char* algo) const = 0;
    // keyLenOut: in = capacity of keyOut (FLASHER_SEC_MAX_KEY_BYTES), out = key length.
    virtual bool computeKey(const char* algo, uint8_t level, const uint8_t* seed, size_t seedLen,
                            uint8_t* keyOut, size_t& keyLenOut) = 0;
};

// Registry (thread-safe). Providers must outlive their registration.
bool flasherRegisterSecurityProvider(SecurityAccessProvider* p);
bool flasherUnregisterSecurityProvider(SecurityAccessProvider* p);
SecurityAccessProvider* flasherFindSecurityProvider(const char* algo);

bool flasherSecurityAlgoIsNone(const char* algo);   // "", "NONE"
// True when a key can be produced for algo (NONE counts as available). statusOut explains.
bool flasherSecurityProviderAvailable(const char* algo, String& statusOut);
// Manifest-aware check (accounts for order=NONE, static_key, CIM_M16C bench vector / 0x0000).
bool flasherSecuritySpecReady(const FlashSecuritySpec& spec, String& statusOut);

// Dispatcher used by the engine: logs the seed, finds a provider and computes the key.
// Returns false with a human-readable statusOut when no provider exists / it fails.
bool flasherComputeSecurityKey(const char* algo, uint8_t level, const uint8_t* seed, size_t seedLen,
                               uint8_t* keyOut, size_t& keyLenOut, FlashSessionLog* log, String& statusOut);

// Resolve a symbolic or numeric Saab security algorithm name (e.g. "CIM_M16C" -> 0x0365,
// "BCM" -> 0x0361, "T8" -> 0x0339, "MIU" -> 0x0398, "0x0365", "SAS_0x0365") to a GMLAN 16-bit algo ID.
bool flasherResolveSasAlgoByName(const char* nameOrModule, uint16_t& algoOut);

// Map live $1A CB (End-Model PN) / $1A C1 (Calibration PN) on NG 9-3 Renesas M16C CIMs
// (e.g. 12761345 / 12800471 -> 0x0365) and sync FlashSecuritySpec before $27 SecurityAccess.
bool flasherResolveCimSasAlgoByPn(uint32_t endModelPn, uint32_t calPn, uint8_t level, uint16_t& algoOut);
bool flasherApplyLiveEcuSecurityOverride(FlashSecuritySpec& spec, const char* module,
                                         uint16_t txId, uint16_t rxId,
                                         uint32_t endModelPn, uint32_t calPn,
                                         FlashSessionLog* log);

// Full GMW3110 sec 8.8 seed evaluator for manifest security config:
// - Logs 2-byte $27 seed to FlashSessionLog and statusOut
// - 0x00 0x00 -> FLASH_SEC_ALREADY_UNLOCKED (no sendKey required)
// - Symbolic ("CIM_M16C" -> 0x0365, "BCM" -> 0x0361, "T8" -> 0x0339, ...) & numeric algo_id -> GMLAN::calcSeedKey
// - Optionally reports the exact resolved 16-bit SAS algo ID via resolvedAlgoOut so callers never log sec_algo=0x0000.
FlashSecurityEvalStatus flasherEvaluateSecuritySeed(const FlashSecuritySpec& spec, uint8_t level,
                                                    const uint8_t* seed, size_t seedLen,
                                                    uint8_t* keyOut, size_t& keyLenOut,
                                                    FlashSessionLog* log, String& statusOut,
                                                    uint16_t* resolvedAlgoOut = nullptr);

// "CIM_M16C" hook: plug a key function in without writing a provider class.
typedef bool (*FlasherKeyFn)(uint8_t level, const uint8_t* seed, size_t seedLen, uint8_t* keyOut, size_t& keyLenOut);
void flasherSetCimM16cKeyFn(FlasherKeyFn fn);

// Active module context for the /user_config.json "security_keys" table. The engine sets it before
// every $27 exchange; keys are only ever matched on module + rx_id + level (+ exact seed), so a T8
// key can never be sent to a CIM. Pass nullptr / "" to clear.
void flasherSetSecurityContext(const char* module, uint16_t rxId);

#endif // S3_MASTER_FLASHER_SECURITY_H
