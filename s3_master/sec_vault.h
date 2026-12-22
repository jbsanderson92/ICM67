#pragma once
// =============================================================================
// sec_vault.h - External MicroSD /SECURITY/sec_vault.bin Key Lookup Reader
// -----------------------------------------------------------------------------
// Public ICM67 builds contain ZERO hardcoded $27 seed-to-key cipher algorithms,
// polynomials, constants, or Tech 2 PCMCIA SAS-sector patching routines.
// Service $27 SecurityAccess resolves (algoId, seed16) -> key16 strictly from an
// external user-generated /SECURITY/sec_vault.bin file on MicroSD.
// =============================================================================
#include <Arduino.h>
#include <stddef.h>
#include <stdint.h>
#include "build_profile.h"

static constexpr const char* SEC_VAULT_DIR          = "/SECURITY";
static constexpr const char* SEC_VAULT_BACKUPS_DIR  = "/SECURITY/BACKUPS";
static constexpr const char* SEC_VAULT_PATH         = "/SECURITY/sec_vault.bin";

static constexpr const char* SEC_VAULT_MISSING_MSG =
    "Missing /SECURITY/sec_vault.bin — generate locally from your licensed Tech2Win/GlobalTIS install";

struct SecVaultStatus {
    bool     cardFound      = false;
    bool     cardAuthorized = false;
    bool     vaultReady     = false;
    bool     hasExtTables   = false;
    char     cardName[32]   = "NO CARD";
    char     activeVin[18]  = "NONE";
    uint16_t modelYear      = 0U;
    char     tisSerial[12]  = "----------";
    char     immoPin[5]     = "----";
    char     infoPin[5]     = "----";
    uint8_t  solvedCount    = 0U;
    uint8_t  vinSlotCount   = 0U;
    uint8_t  freeShotsLeft  = 0U;
    char     bannerTitle[48]= "MISSING SEC_VAULT.BIN";
    char     bannerSub[104] = "Missing /SECURITY/sec_vault.bin — generate locally from your licensed Tech2Win/GlobalTIS install";
};

inline uint16_t secDecodeSaabVinYear(char c) {
    if (c >= '1' && c <= '9') return static_cast<uint16_t>(2000U + static_cast<uint16_t>(c - '0'));
    switch (c) {
        case 'V': case 'v': return 1997U;
        case 'W': case 'w': return 1998U;
        case 'X': case 'x': return 1999U;
        case 'Y': case 'y': return 2000U;
        case 'A': case 'a': return 2010U;
        case 'B': case 'b': return 2011U;
        case 'C': case 'c': return 2012U;
        case 'D': case 'd': return 2013U;
        case 'E': case 'e': return 2014U;
        default:            return 0U;
    }
}

void secVaultInvalidateCache();
bool secVaultEnsureLoaded(char* errOut = nullptr, size_t errCap = 0U);
bool secVaultRefreshStatus(SecVaultStatus& out);
bool secVaultGetCachedStatus(SecVaultStatus& outStatus);

// Reloads external /SECURITY/sec_vault.bin status (never reads/patches tech2.bin SAS sector).
bool secVaultSyncFromTech2NoLock(SecVaultStatus& outStatus, const char* explicitCardPath = nullptr);
bool secVaultSyncFromTech2(SecVaultStatus& outStatus, const char* explicitCardPath = nullptr);
bool secVaultClear(SecVaultStatus& out);

uint16_t secVaultLookupChannelAlgo(uint16_t reqId, uint16_t respId, uint8_t reqLevel);
bool secVaultLookupVinPins(const char* vin17, char outImmo4[4], char outInfo4[4]);

// Strictly looks up (algoId, seed16) -> key16 in external /SECURITY/sec_vault.bin.
// Returns false with SEC_VAULT_MISSING_MSG when /SECURITY/sec_vault.bin is absent.
bool secVaultCalcSeedKey(uint16_t seed,
                         uint16_t algoId,
                         uint16_t& keyOut,
                         char* errOut = nullptr,
                         size_t errCap = 0U);
