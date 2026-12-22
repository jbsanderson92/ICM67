#pragma once
// =============================================================================
// sas_card_helper.h - Clean-Room Tech 2 PCMCIA Card & External Vault Inspector
// -----------------------------------------------------------------------------
// Inspects mounted /tech2/*.bin file presence/size (32 MB PCMCIA image), loads
// /vehicle_cfg.ini display/ACC runtime settings, and manages external
// /SECURITY/sec_vault.bin backups in /SECURITY/BACKUPS/.
// Contains ZERO PCMCIA SAS-sector offsets, ZERO 714-byte SAS layouts, and ZERO
// offline SAS self-grant / seed-solving / patching routines.
// =============================================================================
#include <Arduino.h>
#include <Preferences.h>
#include <SD.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>

#include "build_profile.h"
#include "../user_config.h"
#include "../icm2_virtual_eeprom.h"
#include "games/game_boot.h"
#include "sec_vault.h"
#include "shared_state.h"

#ifndef SAS_HOST_TEST
extern bool sdEnsureMounted();
#endif

static constexpr const char* SAS_TECH2_DIR          = "/tech2";
static constexpr const char* SAS_BACKUP_DIR         = "/SECURITY/BACKUPS";
static constexpr const char* SAS_LEGACY_DIR         = "/SECURITY/BACKUPS";
static constexpr size_t      SAS_MAX_BACKUP_CARS    = 160U;
static constexpr uint32_t    SAS_CARD_EXPECTED_BYTES = 32UL * 1024UL * 1024UL;

enum class SasCardStatus : uint8_t {
    NO_BIN    = 0,
    NO_SD     = 0,
    INIT_AUTH = 1,
    VIRGIN    = 1,
    PRE_AUTH  = 2,
    POST_AUTH = 3,
    CORRUPT   = 4,
};

enum class SasSectorBadge : uint8_t {
    NO_CARD      = 0,
    MISSING      = 0,
    VIRGIN_BLANK = 1,
    VIRGIN       = 1,
    UNCONFIGURED = 2,
    PENDING      = 2,
    ACTIVE       = 3,
};

struct SasCardInfo {
    SasCardStatus status        = SasCardStatus::NO_BIN;
    char          cardPath[64]  = "";
    char          cardName[32]  = "NO CARD";
    char          tisSerial[11] = "----------";
    char          vin[18]       = "NONE";
    char          code1[5]      = "----";
    char          code2[5]      = "----";
    uint16_t      dbVersion     = 0U;
    uint32_t      freeShotsRaw  = 0U;
    uint8_t       freeShotsLeft = 0U;
    uint8_t       seedsTotal    = 0U;
    uint8_t       seedsSolved   = 0U;
    uint8_t       seedsPending  = 0U;
    uint32_t      fileSize      = 0U;
    bool          sectorBlank   = false;
    bool          hollowNoSeeds = false;
};

struct SasBackupEntry {
    char          fileName[48]  = "";
    char          fullPath[80]  = "";
    char          vin[18]       = "UNKNOWN";
    char          tisSerial[11] = "----------";
    char          code1[5]      = "----";
    char          code2[5]      = "----";
    char          dateStr[24]   = "";
    uint16_t      modelYear     = 0U;
    SasCardStatus status        = SasCardStatus::INIT_AUTH;
    uint8_t       freeShotsLeft = 0U;
    uint8_t       seedsSolved   = 0U;
    uint8_t       seedsPending  = 0U;
    uint8_t       seedsTotal    = 0U;
    uint32_t      fileSize      = 0U;
    bool          hollowNoSeeds = false;
};

struct RuntimeVehicleCfg {
    bool       loaded         = false;
    char       vin[18]        = USER_VEHICLE_VIN;
    Icm2Market market         = Icm2Market::US_2006;
    bool       useFahrenheit  = (UI_USE_FAHRENHEIT != 0);
    bool       useImperialMpg = (UI_USE_IMPERIAL_MPG != 0);
    uint8_t    accFan         = 0U;
    uint8_t    accTempNibble  = 0U;
    uint8_t    accMode        = 0U;
    uint8_t    accAirDist     = 0U;
};

inline bool sasIsValidVin17(const char* v) {
    if (!v) return false;
    for (int i = 0; i < 17; i++) {
        const uint8_t c = static_cast<uint8_t>(v[i]);
        if (c <= 0x20U || c >= 0x7FU) return false;
    }
    return true;
}

inline void sasLoadRuntimeVehicleCfg(RuntimeVehicleCfg& cfg, bool lockSpi = true) {
    strncpy(cfg.vin, USER_VEHICLE_VIN, 17);
    cfg.vin[17]        = '\0';
    cfg.market         = (UI_USE_FAHRENHEIT != 0) ? Icm2Market::US_2006
                       : ((UI_USE_IMPERIAL_MPG != 0) ? Icm2Market::UK_MIXED : Icm2Market::EU_METRIC);
    cfg.useFahrenheit  = (UI_USE_FAHRENHEIT != 0);
    cfg.useImperialMpg = (UI_USE_IMPERIAL_MPG != 0);
    cfg.accFan         = 0U;
    cfg.accTempNibble  = 0U;
    cfg.accMode        = 0U;
    cfg.accAirDist     = 0U;

    auto parseFile = [&]() {
        if (!SD.exists("/vehicle_cfg.ini")) return;
        File f = SD.open("/vehicle_cfg.ini", FILE_READ);
        if (!f) return;
        char line[96];
        while (f.available()) {
            size_t n = f.readBytesUntil('\n', line, sizeof(line) - 1U);
            line[n] = '\0';
            char* s = line;
            while (*s == ' ' || *s == '\t' || *s == '\r') s++;
            if (*s == '\0' || *s == '#' || *s == ';' || *s == '[') continue;
            char* eq = strchr(s, '=');
            if (!eq) continue;
            *eq = '\0';
            char* k = s;
            char* v = eq + 1;
            for (int i = static_cast<int>(strlen(k)) - 1; i >= 0 && (k[i] == ' ' || k[i] == '\t'); i--) k[i] = '\0';
            while (*v == ' ' || *v == '\t' || *v == '"') v++;
            for (int i = static_cast<int>(strlen(v)) - 1; i >= 0 && (v[i] == ' ' || v[i] == '\t' || v[i] == '\r' || v[i] == '"'); i--) v[i] = '\0';

            if (strcasecmp(k, "vin") == 0 && sasIsValidVin17(v)) {
                memcpy(cfg.vin, v, 17);
                cfg.vin[17] = '\0';
            } else if (strcasecmp(k, "market") == 0) {
                if (strcasecmp(v, "EU") == 0 || strcasecmp(v, "EU_METRIC") == 0 || strcmp(v, "0") == 0) cfg.market = Icm2Market::EU_METRIC;
                else if (strcasecmp(v, "UK") == 0 || strcasecmp(v, "UK_MIXED") == 0 || strcmp(v, "1") == 0) cfg.market = Icm2Market::UK_MIXED;
                else cfg.market = Icm2Market::US_2006;
            } else if (strcasecmp(k, "use_fahrenheit") == 0) {
                cfg.useFahrenheit = (atoi(v) != 0 || strcasecmp(v, "true") == 0);
            } else if (strcasecmp(k, "use_imperial_mpg") == 0) {
                cfg.useImperialMpg = (atoi(v) != 0 || strcasecmp(v, "true") == 0);
            } else if (strcasecmp(k, "acc_fan") == 0) {
                cfg.accFan = static_cast<uint8_t>(atoi(v) & 0x07);
            } else if (strcasecmp(k, "acc_temp") == 0) {
                cfg.accTempNibble = static_cast<uint8_t>(atoi(v) & 0x0F);
            } else if (strcasecmp(k, "acc_mode") == 0) {
                cfg.accMode = static_cast<uint8_t>(atoi(v) & 0x03);
            } else if (strcasecmp(k, "acc_air_dist") == 0) {
                cfg.accAirDist = static_cast<uint8_t>(atoi(v) & 0x03);
            }
        }
        f.close();
        cfg.loaded = true;
    };

    if (lockSpi) {
        Spi2Guard guard(true);
        parseFile();
    } else {
        parseFile();
    }
}

inline void sasResolveActiveVehicleVinNoLock(char outVin[18], const char* snapVin = nullptr) {
    if (SD.exists(Icm2Emulator::EEPROM_PATH)) {
        File ef = SD.open(Icm2Emulator::EEPROM_PATH, FILE_READ);
        if (ef && ef.size() >= sizeof(Icm2VirtualEeprom)) {
            Icm2VirtualEeprom eep{};
            if (ef.read(reinterpret_cast<uint8_t*>(&eep), sizeof(eep)) == sizeof(eep) &&
                eep.magic == 0x324D4349UL && sasIsValidVin17(eep.vin)) {
                memcpy(outVin, eep.vin, 17);
                outVin[17] = '\0';
                ef.close();
                return;
            }
        }
        if (ef) ef.close();
    }
    RuntimeVehicleCfg rcfg{};
    sasLoadRuntimeVehicleCfg(rcfg, false);
    if (rcfg.loaded && sasIsValidVin17(rcfg.vin)) {
        memcpy(outVin, rcfg.vin, 17);
        outVin[17] = '\0';
        return;
    }
    if (snapVin && sasIsValidVin17(snapVin)) {
        memcpy(outVin, snapVin, 17);
        outVin[17] = '\0';
        return;
    }
    snprintf(outVin, 18U, "%s", USER_VEHICLE_VIN);
}

inline bool sasCardSizeOk(const SasCardInfo& info) {
    return info.fileSize == SAS_CARD_EXPECTED_BYTES;
}

inline SasSectorBadge sasSectorBadge(const SasCardInfo& info) {
    if (info.status == SasCardStatus::NO_BIN) return SasSectorBadge::NO_CARD;
    if (info.status == SasCardStatus::POST_AUTH && info.seedsTotal > 0U && info.seedsPending == 0U && !info.hollowNoSeeds) {
        return SasSectorBadge::ACTIVE;
    }
    if (info.sectorBlank) return SasSectorBadge::VIRGIN_BLANK;
    return SasSectorBadge::UNCONFIGURED;
}

inline const char* sasSectorBadgeText(SasSectorBadge b) {
    switch (b) {
        case SasSectorBadge::ACTIVE:       return "VAULT ACTIVE";
        case SasSectorBadge::VIRGIN_BLANK: return "TIS VAULT REQ";
        case SasSectorBadge::UNCONFIGURED: return "TIS AUTH REQ";
        default:                           return "NO CARD";
    }
}

inline const char* sasCardStatusText(SasCardStatus s) {
    switch (s) {
        case SasCardStatus::NO_BIN:    return "NO TECH2 .BIN";
        case SasCardStatus::INIT_AUTH: return "TIS VAULT REQUIRED";
        case SasCardStatus::PRE_AUTH:  return "TIS AUTH PENDING";
        case SasCardStatus::POST_AUTH: return "VAULT ACTIVE";
        default:                       return "CHECK VAULT";
    }
}

inline const char* sasCardBadgeText(const SasCardInfo& info) {
    return sasSectorBadgeText(sasSectorBadge(info));
}

inline const char* sasCardBadgeDetailText(const SasCardInfo& info) {
    switch (sasSectorBadge(info)) {
        case SasSectorBadge::ACTIVE:       return "SEC_VAULT.BIN READY";
        case SasSectorBadge::UNCONFIGURED: return "AUTHORIZE VIA TIS";
        case SasSectorBadge::VIRGIN_BLANK: return "NEEDS SEC_VAULT.BIN";
        default:                           return "COPY CARD TO /tech2/";
    }
}

inline void sasSetSkipAutoSeed(bool) {}
inline bool sasGetSkipAutoSeed() { return false; }

inline bool sasFindTech2CardPathNoLock(char* outPath, size_t cap) {
    if (!outPath || cap < 8U) return false;
    outPath[0] = '\0';
    if (SD.cardType() == CARD_NONE) return false;
    static const char* const kFixed[] = {
        "/tech2/tech2.bin",
        "/tech2/TECH2.BIN",
        "/tech2/saab.bin",
        "/tech2/card.bin",
        "/tech2.bin"
    };
    for (const char* p : kFixed) {
        if (SD.exists(p)) {
            File f = SD.open(p, FILE_READ);
            const size_t sz = f ? f.size() : 0U;
            if (f) f.close();
            if (sz >= (8UL * 1024UL * 1024UL)) {
                strncpy(outPath, p, cap - 1U);
                outPath[cap - 1U] = '\0';
                return true;
            }
        }
    }
    File dir = SD.open(SAS_TECH2_DIR);
    if (!dir || !dir.isDirectory()) {
        if (dir) dir.close();
        return false;
    }
    for (File f = dir.openNextFile(); f; f = dir.openNextFile()) {
        if (f.isDirectory()) { f.close(); continue; }
        const char* rawName = f.name();
        const char* base = strrchr(rawName, '/');
        base = base ? (base + 1) : rawName;
        const size_t nlen = strlen(base);
        const size_t fsz  = f.size();
        f.close();
        if (base[0] == '.' || nlen < 5U || fsz < (8UL * 1024UL * 1024UL)) continue;
        if (strcasecmp(base + nlen - 4U, ".bin") == 0) {
            snprintf(outPath, cap, "/tech2/%s", base);
            dir.close();
            return true;
        }
    }
    dir.close();
    return false;
}

inline bool sasInspectCardNoLock(SasCardInfo& info, const char* explicitPath = nullptr) {
    info = SasCardInfo{};
    if (SD.cardType() == CARD_NONE) {
        info.status = SasCardStatus::NO_BIN;
        return false;
    }
    if (explicitPath && explicitPath[0] != '\0') {
        strncpy(info.cardPath, explicitPath, sizeof(info.cardPath) - 1U);
    } else if (!sasFindTech2CardPathNoLock(info.cardPath, sizeof(info.cardPath))) {
        info.status = SasCardStatus::NO_BIN;
        return false;
    }
    const char* slash = strrchr(info.cardPath, '/');
    snprintf(info.cardName, sizeof(info.cardName), "%.31s", slash ? (slash + 1) : info.cardPath);
    File f = SD.open(info.cardPath, FILE_READ);
    if (!f) {
        info.status = SasCardStatus::NO_BIN;
        return false;
    }
    info.fileSize = static_cast<uint32_t>(f.size());
    f.close();

    SecVaultStatus vst{};
    (void)secVaultSyncFromTech2NoLock(vst, info.cardPath);
    if (vst.vaultReady) {
        info.status      = SasCardStatus::POST_AUTH;
        info.seedsSolved = vst.solvedCount;
        info.seedsTotal  = vst.solvedCount;
        if (vst.activeVin[0] != '\0' && strcmp(vst.activeVin, "NONE") != 0) {
            strncpy(info.vin, vst.activeVin, sizeof(info.vin) - 1U);
            info.vin[sizeof(info.vin) - 1U] = '\0';
        }
        memcpy(info.code1, vst.immoPin, sizeof(info.code1));
        memcpy(info.code2, vst.infoPin, sizeof(info.code2));
    } else {
        info.status      = SasCardStatus::INIT_AUTH;
        info.sectorBlank = true;
    }
    return true;
}

inline bool sasInspectCard(SasCardInfo& info, const char* explicitPath = nullptr) {
    (void)sdEnsureMounted();
    Spi2Guard guard(true);
    return sasInspectCardNoLock(info, explicitPath);
}

inline bool sasBackupSsaNoLock(const char* labelHint,
                               char* outSavedName, size_t savedNameCap,
                               char* statusMsg, size_t msgCap) {
    if (outSavedName && savedNameCap) outSavedName[0] = '\0';
    if (!SD.exists(SEC_VAULT_PATH)) {
        if (statusMsg && msgCap) snprintf(statusMsg, msgCap, "NO SEC_VAULT.BIN ON SD");
        return false;
    }
    if (!SD.exists(SEC_VAULT_DIR)) SD.mkdir(SEC_VAULT_DIR);
    if (!SD.exists(SAS_BACKUP_DIR)) SD.mkdir(SAS_BACKUP_DIR);

    SecVaultStatus vst{};
    (void)secVaultSyncFromTech2NoLock(vst, nullptr);
    const char* tag = (labelHint && labelHint[0]) ? labelHint
                    : ((vst.activeVin[0] && strcmp(vst.activeVin, "NONE") != 0) ? vst.activeVin : "VAULT");

    char fname[48];
    snprintf(fname, sizeof(fname), "%.17s_vault_%lu.bak", tag, static_cast<unsigned long>((millis() / 1000UL) % 100000UL));
    char dstPath[80];
    snprintf(dstPath, sizeof(dstPath), "%s/%s", SAS_BACKUP_DIR, fname);

    File src = SD.open(SEC_VAULT_PATH, FILE_READ);
    File dst = SD.open(dstPath, FILE_WRITE);
    if (!src || !dst) {
        if (src) src.close();
        if (dst) dst.close();
        if (statusMsg && msgCap) snprintf(statusMsg, msgCap, "BACKUP WRITE FAILED");
        return false;
    }
    uint8_t buf[256];
    bool ok = true;
    while (src.available()) {
        const size_t n = src.read(buf, sizeof(buf));
        if (dst.write(buf, n) != n) { ok = false; break; }
    }
    dst.flush();
    dst.close();
    src.close();
    if (ok && outSavedName && savedNameCap) {
        strncpy(outSavedName, fname, savedNameCap - 1U);
        outSavedName[savedNameCap - 1U] = '\0';
    }
    if (statusMsg && msgCap) snprintf(statusMsg, msgCap, ok ? "SAVED %s" : "BACKUP FAILED", fname);
    return ok;
}

inline bool sasBackupSsa(const char* labelHint,
                         char* outSavedName, size_t savedNameCap,
                         char* statusMsg, size_t msgCap) {
    (void)sdEnsureMounted();
    Spi2Guard guard(true);
    return sasBackupSsaNoLock(labelHint, outSavedName, savedNameCap, statusMsg, msgCap);
}

inline size_t sasListBackups(SasBackupEntry* entries, size_t maxEntries) {
    if (!entries || maxEntries == 0U) return 0U;
    (void)sdEnsureMounted();
    Spi2Guard guard(true);
    if (SD.cardType() == CARD_NONE || !SD.exists(SAS_BACKUP_DIR)) return 0U;
    File dir = SD.open(SAS_BACKUP_DIR);
    if (!dir || !dir.isDirectory()) {
        if (dir) dir.close();
        return 0U;
    }
    size_t count = 0U;
    for (File f = dir.openNextFile(); f && count < maxEntries; f = dir.openNextFile()) {
        if (!f.isDirectory()) {
            const char* nm = f.name();
            const char* base = strrchr(nm, '/');
            base = base ? (base + 1) : nm;
            const size_t nlen = strlen(base);
            if (nlen > 4U && strcasecmp(base + nlen - 4U, ".bak") == 0) {
                SasBackupEntry& e = entries[count++];
                e = SasBackupEntry{};
                snprintf(e.fileName, sizeof(e.fileName), "%.47s", base);
                snprintf(e.fullPath, sizeof(e.fullPath), "%s/%s", SAS_BACKUP_DIR, e.fileName);
                e.fileSize    = static_cast<uint32_t>(f.size());
                e.status      = SasCardStatus::POST_AUTH;
                e.seedsSolved = 1U;
                e.seedsTotal  = 1U;
            }
        }
        f.close();
    }
    dir.close();
    return count;
}

inline bool sasRestoreSsa(const char* srcNameOrPath,
                          SasCardInfo& outInfo,
                          char* statusMsg, size_t msgCap) {
    if (!srcNameOrPath || !srcNameOrPath[0]) return false;
    (void)sdEnsureMounted();
    Spi2Guard guard(true);
    char full[80];
    if (srcNameOrPath[0] == '/') {
        snprintf(full, sizeof(full), "%.79s", srcNameOrPath);
    } else {
        snprintf(full, sizeof(full), "%s/%s", SAS_BACKUP_DIR, srcNameOrPath);
    }
    if (!SD.exists(full)) {
        if (statusMsg && msgCap) snprintf(statusMsg, msgCap, "BACKUP NOT FOUND");
        return false;
    }
    File src = SD.open(full, FILE_READ);
    if (!SD.exists(SEC_VAULT_DIR)) SD.mkdir(SEC_VAULT_DIR);
    File dst = SD.open(SEC_VAULT_PATH, FILE_WRITE);
    if (!src || !dst) {
        if (src) src.close();
        if (dst) dst.close();
        if (statusMsg && msgCap) snprintf(statusMsg, msgCap, "RESTORE OPEN FAILED");
        return false;
    }
    uint8_t buf[256];
    bool ok = true;
    while (src.available()) {
        const size_t n = src.read(buf, sizeof(buf));
        if (dst.write(buf, n) != n) { ok = false; break; }
    }
    dst.flush();
    dst.close();
    src.close();
    secVaultInvalidateCache();
    sasInspectCardNoLock(outInfo);
    if (statusMsg && msgCap) snprintf(statusMsg, msgCap, ok ? "VAULT RESTORED" : "RESTORE FAILED");
    return ok;
}

inline bool sasRemoveAccessNoLock(SasCardInfo& outInfo,
                                  char* statusMsg, size_t msgCap,
                                  const char* explicitPath = nullptr) {
    if (SD.exists(SEC_VAULT_PATH)) {
        char saved[48] = "";
        (void)sasBackupSsaNoLock("ROLLBACK", saved, sizeof(saved), nullptr, 0U);
        SD.remove(SEC_VAULT_PATH);
    }
    secVaultInvalidateCache();
    sasInspectCardNoLock(outInfo, explicitPath);
    if (statusMsg && msgCap) snprintf(statusMsg, msgCap, "CLEARED SEC_VAULT.BIN");
    return true;
}

inline bool sasRemoveAccess(SasCardInfo& outInfo,
                            char* statusMsg, size_t msgCap,
                            const char* explicitPath = nullptr) {
    (void)sdEnsureMounted();
    Spi2Guard guard(true);
    return sasRemoveAccessNoLock(outInfo, statusMsg, msgCap, explicitPath);
}
