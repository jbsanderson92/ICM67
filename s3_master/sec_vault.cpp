// =============================================================================
// sec_vault.cpp - External MicroSD /SECURITY/sec_vault.bin Key Lookup Reader
// -----------------------------------------------------------------------------
// Zero $27 cipher math, zero polynomials/XOR masks/lookup tables, and zero
// PCMCIA SAS-sector patching. Reads pre-authorized (algoId, seed16, key16)
// records strictly from /SECURITY/sec_vault.bin on MicroSD.
// =============================================================================
#include "sec_vault.h"

#include <Arduino.h>
#include <SD.h>
#include <string.h>

#include "games/game_boot.h"
#include "shared_state.h"

extern bool sdEnsureMounted();

namespace {

constexpr uint32_t kVaultMagic   = 0x53564C54UL; // 'SVLT'
constexpr uint16_t kVaultVersion = 2U;

struct __attribute__((packed)) SecVaultHeaderV2 {
    uint32_t magic;
    uint16_t version;
    uint16_t flags;
    uint32_t entryCount;
    char     vin[18];
    char     immoPin[5];
    char     infoPin[5];
    uint8_t  reserved[4];
    uint32_t headerCrc32;
};
static_assert(sizeof(SecVaultHeaderV2) == 48U, "SecVaultHeaderV2 must be 48 bytes");

struct __attribute__((packed)) SecVaultEntryV2 {
    uint16_t algoId;
    uint16_t seed16;
    uint16_t key16;
    uint16_t reserved;
};
static_assert(sizeof(SecVaultEntryV2) == 8U, "SecVaultEntryV2 must be 8 bytes");

SecVaultStatus g_cachedVault{};
bool           g_cacheValid = false;

uint32_t vaultCrc32(const uint8_t* data, size_t len) {
    uint32_t crc = 0xFFFFFFFFUL;
    for (size_t i = 0U; i < len; ++i) {
        crc ^= data[i];
        for (uint8_t b = 0U; b < 8U; ++b) {
            crc = (crc & 1UL) ? ((crc >> 1U) ^ 0xEDB88320UL) : (crc >> 1U);
        }
    }
    return ~crc;
}

bool findTech2CardNameNoLock(char* outName, size_t nameCap) {
    if (outName && nameCap > 0U) {
        strncpy(outName, "NO CARD", nameCap - 1U);
        outName[nameCap - 1U] = '\0';
    }
    if (!SD.exists("/tech2")) return false;
    File dir = SD.open("/tech2");
    if (!dir || !dir.isDirectory()) {
        if (dir) dir.close();
        return false;
    }
    bool found = false;
    for (File f = dir.openNextFile(); f; f = dir.openNextFile()) {
        if (!f.isDirectory()) {
            const char* nm = f.name();
            const char* base = strrchr(nm, '/');
            base = base ? (base + 1) : nm;
            const size_t nlen = strlen(base);
            if (nlen > 4U && strcasecmp(base + nlen - 4U, ".bin") == 0 && f.size() >= (8UL * 1024UL * 1024UL)) {
                if (outName && nameCap > 0U) {
                    snprintf(outName, nameCap, "%.*s", static_cast<int>(nameCap - 1U), base);
                }
                found = true;
                f.close();
                break;
            }
        }
        f.close();
    }
    dir.close();
    return found;
}

bool readVaultHeaderNoLock(SecVaultHeaderV2& hdr, uint32_t& fileBytesOut) {
    memset(&hdr, 0, sizeof(hdr));
    fileBytesOut = 0UL;
    if (!SD.exists(SEC_VAULT_PATH)) return false;
    File f = SD.open(SEC_VAULT_PATH, FILE_READ);
    if (!f) return false;
    fileBytesOut = static_cast<uint32_t>(f.size());
    if (fileBytesOut < sizeof(SecVaultHeaderV2)) {
        f.close();
        return false;
    }
    const size_t got = f.read(reinterpret_cast<uint8_t*>(&hdr), sizeof(hdr));
    f.close();
    if (got != sizeof(hdr) || hdr.magic != kVaultMagic || hdr.version != kVaultVersion) {
        return false;
    }
    const uint32_t expectCrc = vaultCrc32(reinterpret_cast<const uint8_t*>(&hdr),
                                          sizeof(SecVaultHeaderV2) - sizeof(uint32_t));
    if (hdr.headerCrc32 != expectCrc) return false;
    const uint64_t minSize = static_cast<uint64_t>(sizeof(SecVaultHeaderV2)) +
                             static_cast<uint64_t>(hdr.entryCount) * sizeof(SecVaultEntryV2);
    return (fileBytesOut >= minSize);
}

bool refreshStatusNoLock(SecVaultStatus& out, const char* explicitCardPath) {
    out = SecVaultStatus{};
    if (SD.cardType() == CARD_NONE) {
        snprintf(out.bannerTitle, sizeof(out.bannerTitle), "SD CARD NOT MOUNTED");
        snprintf(out.bannerSub, sizeof(out.bannerSub), "%s", SEC_VAULT_MISSING_MSG);
        g_cachedVault = out;
        g_cacheValid  = false;
        return false;
    }

    if (explicitCardPath && explicitCardPath[0] != '\0' && SD.exists(explicitCardPath)) {
        out.cardFound = true;
        const char* base = strrchr(explicitCardPath, '/');
        snprintf(out.cardName, sizeof(out.cardName), "%.31s", base ? (base + 1) : explicitCardPath);
    } else {
        out.cardFound = findTech2CardNameNoLock(out.cardName, sizeof(out.cardName));
    }

    SecVaultHeaderV2 hdr{};
    uint32_t fSize = 0UL;
    if (readVaultHeaderNoLock(hdr, fSize)) {
        const bool active = ((hdr.flags & 0x01U) != 0U) && (hdr.entryCount > 0U);
        out.vaultReady     = active;
        out.cardAuthorized = active;
        out.solvedCount    = (hdr.entryCount > 255UL) ? 255U : static_cast<uint8_t>(hdr.entryCount);
        out.vinSlotCount   = (hdr.vin[0] != '\0') ? 1U : 0U;
        if (hdr.vin[0] != '\0') {
            memcpy(out.activeVin, hdr.vin, 17U);
            out.activeVin[17] = '\0';
            out.modelYear = secDecodeSaabVinYear(out.activeVin[9]);
        }
        if (hdr.immoPin[0] != '\0') {
            memcpy(out.immoPin, hdr.immoPin, 4U);
            out.immoPin[4] = '\0';
        }
        if (hdr.infoPin[0] != '\0') {
            memcpy(out.infoPin, hdr.infoPin, 4U);
            out.infoPin[4] = '\0';
        }
        if (active) {
            snprintf(out.bannerTitle, sizeof(out.bannerTitle), "VAULT READY");
            snprintf(out.bannerSub, sizeof(out.bannerSub), "%s · %lu key record(s) loaded",
                     out.activeVin, static_cast<unsigned long>(hdr.entryCount));
        } else {
            snprintf(out.bannerTitle, sizeof(out.bannerTitle), "SEC_VAULT.BIN EMPTY");
            snprintf(out.bannerSub, sizeof(out.bannerSub), "%s", SEC_VAULT_MISSING_MSG);
        }
    } else {
        const bool present = SD.exists(SEC_VAULT_PATH);
        snprintf(out.bannerTitle, sizeof(out.bannerTitle),
                 present ? "INVALID SEC_VAULT.BIN" : "MISSING SEC_VAULT.BIN");
        snprintf(out.bannerSub, sizeof(out.bannerSub), "%s", SEC_VAULT_MISSING_MSG);
    }

    g_cachedVault = out;
    g_cacheValid  = true;
    return out.vaultReady;
}

} // namespace

void secVaultInvalidateCache() {
    g_cacheValid = false;
}

bool secVaultEnsureLoaded(char* errOut, size_t errCap) {
    if (g_cacheValid && g_cachedVault.vaultReady) {
        return true;
    }
    if (!sdEnsureMounted()) {
        if (errOut && errCap > 0U) {
            snprintf(errOut, errCap, "%s", SEC_VAULT_MISSING_MSG);
        }
        return false;
    }
    Spi2Guard guard(true);
    SecVaultStatus st{};
    const bool ok = refreshStatusNoLock(st, nullptr);
    if (!ok && errOut && errCap > 0U) {
        snprintf(errOut, errCap, "%s", SEC_VAULT_MISSING_MSG);
    }
    return ok;
}

bool secVaultRefreshStatus(SecVaultStatus& out) {
    (void)sdEnsureMounted();
    Spi2Guard guard(true);
    return refreshStatusNoLock(out, nullptr);
}

bool secVaultGetCachedStatus(SecVaultStatus& outStatus) {
    if (!g_cacheValid) {
        return secVaultRefreshStatus(outStatus);
    }
    outStatus = g_cachedVault;
    return outStatus.vaultReady;
}

bool secVaultSyncFromTech2NoLock(SecVaultStatus& outStatus, const char* explicitCardPath) {
    return refreshStatusNoLock(outStatus, explicitCardPath);
}

bool secVaultSyncFromTech2(SecVaultStatus& outStatus, const char* explicitCardPath) {
    (void)sdEnsureMounted();
    Spi2Guard guard(true);
    return refreshStatusNoLock(outStatus, explicitCardPath);
}

bool secVaultClear(SecVaultStatus& out) {
    (void)sdEnsureMounted();
    Spi2Guard guard(true);
    if (SD.exists(SEC_VAULT_PATH)) {
        SD.remove(SEC_VAULT_PATH);
    }
    refreshStatusNoLock(out, nullptr);
    return true;
}

uint16_t secVaultLookupChannelAlgo(uint16_t reqId, uint16_t respId, uint8_t reqLevel) {
    (void)reqId;
    (void)respId;
    (void)reqLevel;
    return 0U;
}

bool secVaultLookupVinPins(const char* vin17, char outImmo4[4], char outInfo4[4]) {
    if (!vin17 || strlen(vin17) < 17U) return false;
    SecVaultStatus st{};
    if (!secVaultGetCachedStatus(st)) return false;
    if (strncmp(st.activeVin, vin17, 17U) != 0) return false;
    if (st.immoPin[0] == '-' || st.immoPin[0] == '\0') return false;
    if (outImmo4) memcpy(outImmo4, st.immoPin, 4U);
    if (outInfo4) memcpy(outInfo4, st.infoPin, 4U);
    return true;
}

bool secVaultCalcSeedKey(uint16_t seed,
                         uint16_t algoId,
                         uint16_t& keyOut,
                         char* errOut,
                         size_t errCap) {
    keyOut = 0U;
    if (seed == 0x0000U) {
        keyOut = 0x0000U;
        if (errOut && errCap > 0U) errOut[0] = '\0';
        return true;
    }

    if (!sdEnsureMounted()) {
        if (errOut && errCap > 0U) {
            snprintf(errOut, errCap, "%s", SEC_VAULT_MISSING_MSG);
        }
        return false;
    }

    Spi2Guard guard(true);
    if (!SD.exists(SEC_VAULT_PATH)) {
        if (errOut && errCap > 0U) {
            snprintf(errOut, errCap, "%s", SEC_VAULT_MISSING_MSG);
        }
        return false;
    }

    File f = SD.open(SEC_VAULT_PATH, FILE_READ);
    if (!f) {
        if (errOut && errCap > 0U) {
            snprintf(errOut, errCap, "%s", SEC_VAULT_MISSING_MSG);
        }
        return false;
    }

    SecVaultHeaderV2 hdr{};
    if (f.size() < sizeof(hdr) ||
        f.read(reinterpret_cast<uint8_t*>(&hdr), sizeof(hdr)) != sizeof(hdr) ||
        hdr.magic != kVaultMagic || hdr.version != kVaultVersion) {
        f.close();
        if (errOut && errCap > 0U) {
            snprintf(errOut, errCap, "%s", SEC_VAULT_MISSING_MSG);
        }
        return false;
    }
    const uint32_t expectCrc = vaultCrc32(reinterpret_cast<const uint8_t*>(&hdr),
                                          sizeof(SecVaultHeaderV2) - sizeof(uint32_t));
    if (hdr.headerCrc32 != expectCrc || (hdr.flags & 0x01U) == 0U || hdr.entryCount == 0U) {
        f.close();
        if (errOut && errCap > 0U) {
            snprintf(errOut, errCap, "%s", SEC_VAULT_MISSING_MSG);
        }
        return false;
    }

    SecVaultEntryV2 buf[64];
    uint32_t remaining = hdr.entryCount;
    while (remaining > 0UL) {
        const uint32_t batch = (remaining > 64UL) ? 64UL : remaining;
        const size_t wantBytes = static_cast<size_t>(batch) * sizeof(SecVaultEntryV2);
        if (f.read(reinterpret_cast<uint8_t*>(buf), wantBytes) != wantBytes) {
            break;
        }
        for (uint32_t i = 0UL; i < batch; ++i) {
            if (buf[i].algoId == algoId && buf[i].seed16 == seed) {
                keyOut = buf[i].key16;
                f.close();
                if (errOut && errCap > 0U) errOut[0] = '\0';
                return true;
            }
        }
        remaining -= batch;
    }

    f.close();
    if (errOut && errCap > 0U) {
        snprintf(errOut, errCap,
                 "Seed 0x%04X (algo 0x%04X) not in /SECURITY/sec_vault.bin — authorize via Tech2Win/GlobalTIS",
                 static_cast<unsigned>(seed), static_cast<unsigned>(algoId));
    }
    return false;
}
