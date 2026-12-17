#pragma once
#include <Arduino.h>
#include <Preferences.h>
#include <SD.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>

#include "../user_config.h"
#include "../SaabOfflineSas.h"
#include "../icm2_virtual_eeprom.h"
#include "shared_state.h"

static constexpr const char* SAS_SHARD_DIR = "/SAS_SD";

enum class SasCardStatus : uint8_t {
    NO_BIN    = 0,
    VIRGIN    = 1,
    PRE_AUTH  = 2,
    POST_AUTH = 3
};

struct SasCardInfo {
    SasCardStatus status        = SasCardStatus::NO_BIN;
    char          cardPath[64]  = "";
    char          cardName[32]  = "NO CARD";
    char          vin[18]       = "NONE";
    char          code1[5]      = "----";
    char          code2[5]      = "----";
    uint16_t      dbVersion     = 0U;
    uint32_t      freeShotsRaw  = 0U;
    uint8_t       freeShotsLeft = 0U; // 0..16
    uint8_t       seedsTotal    = 0U;
    uint8_t       seedsSolved   = 0U;
    uint8_t       seedsPending  = 0U;
};

struct RuntimeVehicleCfg {
    bool       loaded          = false;
    char       vin[18]         = USER_VEHICLE_VIN;
    Icm2Market market          = Icm2Market::US_2006;
    bool       useFahrenheit   = (UI_USE_FAHRENHEIT != 0);
    bool       useImperialMpg  = (UI_USE_IMPERIAL_MPG != 0);
    uint8_t    accFan          = 0U;
    uint8_t    accTempNibble   = 0U;
    uint8_t    accMode         = 0U;
    uint8_t    accAirDist      = 0U;
};

inline bool sasIsValidVin17(const char* v) {
    if (!v) return false;
    for (int i = 0; i < 17; i++) {
        const uint8_t c = static_cast<uint8_t>(v[i]);
        if (c <= 0x20U || c >= 0x7FU) return false;
    }
    return true;
}

// Optional /vehicle_cfg.ini runtime override (caller must NOT hold Spi2Guard if lockSpi==true)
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

// Persisted across soft-reboot into Tech 2 so REMOVE -> Launch Tech 2 keeps card virgin
inline bool sasGetSkipAutoSeed() {
    Preferences p;
    if (!p.begin("icm2_boot", true)) return false;
    const bool v = (p.getUChar("sas_skip", 0U) != 0U);
    p.end();
    return v;
}

inline void sasSetSkipAutoSeed(bool skip) {
    Preferences p;
    if (p.begin("icm2_boot", false)) {
        p.putUChar("sas_skip", skip ? 1U : 0U);
        p.end();
    }
}

// Must be called while SPI2 mutex is already held (or in single-threaded setup)
inline bool sasFindTech2CardPathNoLock(char* outPath, size_t cap) {
    if (!outPath || cap == 0U) return false;
    outPath[0] = '\0';
    static const char* const kKnownCards[] = {
        "/tech2/Saab 148.bin",
        "/tech2/saab 148.bin",
        "/tech2/saab.bin",
        "/tech2/card.bin",
        "/Saab 148.bin"
    };
    for (size_t i = 0; i < sizeof(kKnownCards) / sizeof(kKnownCards[0]); i++) {
        if (SD.exists(kKnownCards[i])) {
            File f = SD.open(kKnownCards[i], FILE_READ);
            const size_t sz = f ? f.size() : 0U;
            if (f) f.close();
            if (sz >= (8UL * 1024UL * 1024UL)) {
                strncpy(outPath, kKnownCards[i], cap - 1U);
                outPath[cap - 1U] = '\0';
                return true;
            }
        }
    }
    File dir = SD.open("/tech2");
    if (dir && dir.isDirectory()) {
        while (true) {
            File ent = dir.openNextFile();
            if (!ent) break;
            const char* nm = ent.name();
            const size_t sz = ent.size();
            const bool isBin = nm && (strstr(nm, ".bin") || strstr(nm, ".BIN"));
            if (!ent.isDirectory() && isBin && sz >= (8UL * 1024UL * 1024UL)) {
                strncpy(outPath, ent.path(), cap - 1U);
                outPath[cap - 1U] = '\0';
                ent.close();
                dir.close();
                return true;
            }
            ent.close();
        }
        dir.close();
    }
    return false;
}

// Resolve active vehicle VIN: /icm2_eeprom.bin if non-blank -> /vehicle_cfg.ini -> snapVin -> USER_VEHICLE_VIN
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
    strncpy(outVin, USER_VEHICLE_VIN, 17);
    outVin[17] = '\0';
}

inline void sasParseSsaBuffer(const uint8_t ssa[SaabOfflineSas::SSA_LEN], SasCardInfo& out) {
    const uint8_t idByte = ssa[0x00];
    const uint8_t stByte = ssa[0x01];
    if (idByte != 0xB1U) {
        out.status        = SasCardStatus::VIRGIN;
        out.dbVersion     = 0U;
        out.freeShotsRaw  = 0U;
        out.freeShotsLeft = 0U;
        strcpy(out.vin,   "NONE");
        strcpy(out.code1, "----");
        strcpy(out.code2, "----");
        out.seedsTotal    = 0U;
        out.seedsSolved   = 0U;
        out.seedsPending  = 0U;
        return;
    }

    out.status       = (stByte == 0x00U) ? SasCardStatus::POST_AUTH : SasCardStatus::PRE_AUTH;
    out.dbVersion    = static_cast<uint16_t>((static_cast<uint16_t>(ssa[0x0C]) << 8) | ssa[0x0D]);
    out.freeShotsRaw = (static_cast<uint32_t>(ssa[0x0E]) << 24) |
                       (static_cast<uint32_t>(ssa[0x0F]) << 16) |
                       (static_cast<uint32_t>(ssa[0x10]) << 8)  |
                       static_cast<uint32_t>(ssa[0x11]);
    out.freeShotsLeft = static_cast<uint8_t>(__builtin_popcount(out.freeShotsRaw & 0x0000FFFFUL));

    const uint8_t* slot0 = ssa + 0x14U;
    if (slot0[0] != 0xFFU && slot0[0] > 0x20U && slot0[0] < 0x7FU) {
        int n = 0;
        for (; n < 17; n++) {
            const uint8_t c = slot0[n];
            if (c == 0U || c == 0xFFU || c < 0x20U || c >= 0x7FU) break;
            out.vin[n] = static_cast<char>(c);
        }
        out.vin[n] = '\0';
        if (n == 0) strcpy(out.vin, "NONE");
    } else {
        strcpy(out.vin, "NONE");
    }

    auto extractCode4 = [](const uint8_t* p, char dst[5]) {
        for (int i = 0; i < 4; i++) {
            if (p[i] == 0xFFU || p[i] < 0x20U || p[i] >= 0x7FU) {
                strcpy(dst, "----");
                return;
            }
            dst[i] = static_cast<char>(p[i]);
        }
        dst[4] = '\0';
    };
    extractCode4(slot0 + 18U, out.code1);
    extractCode4(slot0 + 22U, out.code2);

    out.seedsTotal   = 0U;
    out.seedsSolved  = 0U;
    out.seedsPending = 0U;
    for (uint8_t i = 0U; i < 51U; i++) {
        const uint8_t* st = ssa + 0x132U + (i * 8U);
        if (st[2] == 0xFFU && st[3] == 0xFFU && st[4] == 0xFFU && st[5] == 0xFFU) continue;
        out.seedsTotal++;
        if (st[6] == 0xFFU && st[7] == 0xFFU) out.seedsPending++;
        else                                  out.seedsSolved++;
    }
}

inline bool sasInspectCardNoLock(SasCardInfo& out, const char* explicitPath = nullptr) {
    out = SasCardInfo{};
    if (explicitPath && explicitPath[0]) {
        strncpy(out.cardPath, explicitPath, sizeof(out.cardPath) - 1U);
    } else if (!sasFindTech2CardPathNoLock(out.cardPath, sizeof(out.cardPath))) {
        return false;
    }
    const char* slash = strrchr(out.cardPath, '/');
    strncpy(out.cardName, slash ? (slash + 1) : out.cardPath, sizeof(out.cardName) - 1U);
    out.cardName[sizeof(out.cardName) - 1U] = '\0';

    File f = SD.open(out.cardPath, FILE_READ);
    if (!f || f.size() < (SaabOfflineSas::SSA_OFFSET + SaabOfflineSas::SSA_LEN)) {
        if (f) f.close();
        out.status = SasCardStatus::NO_BIN;
        return false;
    }
    uint8_t ssa[SaabOfflineSas::SSA_LEN];
    f.seek(SaabOfflineSas::SSA_OFFSET);
    const size_t got = f.read(ssa, sizeof(ssa));
    f.close();
    if (got != sizeof(ssa)) {
        out.status = SasCardStatus::NO_BIN;
        return false;
    }
    sasParseSsaBuffer(ssa, out);
    return true;
}

inline bool sasInspectCard(SasCardInfo& out, const char* explicitPath = nullptr) {
    Spi2Guard guard(true);
    return sasInspectCardNoLock(out, explicitPath);
}

// ACCESS flow: pre-seed default SSA header + active VIN if virgin/blank, then authorize against /SAS_SD
inline bool sasGrantAccessNoLock(const char* snapVin, SasCardInfo& outInfo,
                                 SaabOfflineSas::AuthSummary& outSum,
                                 char* msgOut, size_t msgCap,
                                 const char* explicitPath = nullptr) {
    memset(&outSum, 0, sizeof(outSum));
    sasSetSkipAutoSeed(false);

    char cardPath[64] = "";
    if (explicitPath && explicitPath[0]) {
        strncpy(cardPath, explicitPath, sizeof(cardPath) - 1U);
    } else if (!sasFindTech2CardPathNoLock(cardPath, sizeof(cardPath))) {
        outInfo = SasCardInfo{};
        if (msgOut && msgCap) snprintf(msgOut, msgCap, "NO TECH2 .BIN ON SD");
        return false;
    }

    File f = SD.open(cardPath, "r+");
    if (!f || f.size() < (SaabOfflineSas::SSA_OFFSET + SaabOfflineSas::SSA_LEN)) {
        if (f) f.close();
        sasInspectCardNoLock(outInfo, cardPath);
        if (msgOut && msgCap) snprintf(msgOut, msgCap, "CARD OPEN r+ FAILED");
        return false;
    }

    uint8_t ssa[SaabOfflineSas::SSA_LEN];
    f.seek(SaabOfflineSas::SSA_OFFSET);
    if (f.read(ssa, sizeof(ssa)) != sizeof(ssa)) {
        f.close();
        if (msgOut && msgCap) snprintf(msgOut, msgCap, "SSA READ FAILED");
        return false;
    }

    const bool isVirgin   = (ssa[0x00] != 0xB1U);
    const bool slot0Blank = (ssa[0x14] == 0xFFU || ssa[0x14] == 0x00U || ssa[0x14] == ' ');
    if (isVirgin || slot0Blank) {
        char activeVin[18];
        sasResolveActiveVehicleVinNoLock(activeVin, snapVin);

        if (isVirgin) {
            memset(ssa, 0xFF, sizeof(ssa));
        } else {
            // Preserve any active PRE_AUTH SeedTuples @ 0x132..0x2C9 while seeding VINTuple[0]
            memset(&ssa[0x14], 0xFF, 26U);
        }
        ssa[0x00] = 0xB1U;
        ssa[0x01] = 0x00U;
        memcpy(&ssa[0x02], "0000000000", 10U);
        ssa[0x0C] = static_cast<uint8_t>(SaabOfflineSas::DB_VERSION >> 8);
        ssa[0x0D] = static_cast<uint8_t>(SaabOfflineSas::DB_VERSION & 0xFFU);
        ssa[0x0E] = static_cast<uint8_t>(SaabOfflineSas::FREE_SHOTS >> 24);
        ssa[0x0F] = static_cast<uint8_t>(SaabOfflineSas::FREE_SHOTS >> 16);
        ssa[0x10] = static_cast<uint8_t>(SaabOfflineSas::FREE_SHOTS >> 8);
        ssa[0x11] = static_cast<uint8_t>(SaabOfflineSas::FREE_SHOTS & 0xFFU);
        ssa[0x12] = 0xFFU;
        ssa[0x13] = 0xFFU;
        memcpy(&ssa[0x14], activeVin, 17U);
        ssa[0x14 + 17U] = '\0';

        f.seek(SaabOfflineSas::SSA_OFFSET);
        const size_t wr = f.write(ssa, sizeof(ssa));
        f.flush();
        f.close();
        if (wr != sizeof(ssa)) {
            sasInspectCardNoLock(outInfo, cardPath);
            if (msgOut && msgCap) snprintf(msgOut, msgCap, "SSA SEED WRITE FAILED");
            return false;
        }
    } else {
        f.close();
    }

    if (SD.exists("/tech2/ssa_nvram.bin")) {
        SD.remove("/tech2/ssa_nvram.bin");
    }

    const bool authOk = SaabOfflineSas::authorizeBinFile(cardPath, outSum, 0U, SAS_SHARD_DIR);
    sasInspectCardNoLock(outInfo, cardPath);
    if (msgOut && msgCap) {
        if (authOk) {
            snprintf(msgOut, msgCap, "AUTH OK: %u VIN, %u SEEDS",
                     static_cast<unsigned>(outSum.vinsFound),
                     static_cast<unsigned>(outSum.seedsSolved));
        } else {
            snprintf(msgOut, msgCap, "SEEDED (CHECK %s SHARDS)", SAS_SHARD_DIR);
        }
    }
    return authOk;
}

inline bool sasGrantAccess(const char* snapVin, SasCardInfo& outInfo,
                           SaabOfflineSas::AuthSummary& outSum,
                           char* msgOut, size_t msgCap) {
    Spi2Guard guard(true);
    return sasGrantAccessNoLock(snapVin, outInfo, outSum, msgOut, msgCap, nullptr);
}

// REMOVE flow: virginize 714 bytes at 0x00FE0000 via "r+" (never truncates 32 MB card)
inline bool sasRemoveAccessNoLock(SasCardInfo& outInfo, char* msgOut, size_t msgCap,
                                  const char* explicitPath = nullptr) {
    char cardPath[64] = "";
    if (explicitPath && explicitPath[0]) {
        strncpy(cardPath, explicitPath, sizeof(cardPath) - 1U);
    } else if (!sasFindTech2CardPathNoLock(cardPath, sizeof(cardPath))) {
        outInfo = SasCardInfo{};
        if (msgOut && msgCap) snprintf(msgOut, msgCap, "NO TECH2 .BIN ON SD");
        return false;
    }

    File f = SD.open(cardPath, "r+");
    if (!f || f.size() < (SaabOfflineSas::SSA_OFFSET + SaabOfflineSas::SSA_LEN)) {
        if (f) f.close();
        sasInspectCardNoLock(outInfo, cardPath);
        if (msgOut && msgCap) snprintf(msgOut, msgCap, "CARD OPEN r+ FAILED");
        return false;
    }

    uint8_t ff[SaabOfflineSas::SSA_LEN];
    memset(ff, 0xFF, sizeof(ff));
    f.seek(SaabOfflineSas::SSA_OFFSET);
    const size_t wr = f.write(ff, sizeof(ff));
    f.flush();
    f.close();

    if (SD.exists("/tech2/ssa_nvram.bin")) {
        SD.remove("/tech2/ssa_nvram.bin");
    }

    sasSetSkipAutoSeed(true);
    sasInspectCardNoLock(outInfo, cardPath);
    if (msgOut && msgCap) {
        snprintf(msgOut, msgCap, (wr == sizeof(ff)) ? "CARD VIRGINIZED (714B 0xFF)" : "VIRGINIZE WRITE FAILED");
    }
    return (wr == sizeof(ff));
}

inline bool sasRemoveAccess(SasCardInfo& outInfo, char* msgOut, size_t msgCap) {
    Spi2Guard guard(true);
    return sasRemoveAccessNoLock(outInfo, msgOut, msgCap, nullptr);
}
