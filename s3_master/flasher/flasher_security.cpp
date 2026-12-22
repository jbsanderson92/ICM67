// =============================================================================
// flasher_security.cpp - Pluggable GMLAN $27 SecurityAccess key providers
// =============================================================================
#include "flasher_security.h"

#include <stdio.h>
#include <string.h>
#include <strings.h>
#include <freertos/FreeRTOS.h>

#include "flasher_log.h"
#include "flasher_pkg.h"
#include "../build_profile.h"
#include "../sec_vault.h"
#include "../user_sd_config.h"   // /user_config.json "security_keys" table

namespace {

portMUX_TYPE            g_secMux = portMUX_INITIALIZER_UNLOCKED;
SecurityAccessProvider* g_providers[FLASHER_SEC_MAX_PROVIDERS] = {};
volatile FlasherKeyFn   g_cimKeyFn = nullptr;

// Built-in "CIM_M16C" hook provider: delegates to an optional key function.
class CimM16cHookProvider : public SecurityAccessProvider {
public:
    const char* name() const override { return "CIM_M16C hook"; }
    bool supports(const char* algo) const override {
        return algo && strcasecmp(algo, FLASHER_SEC_ALGO_CIM_M16C) == 0;
    }
    bool computeKey(const char* algo, uint8_t level, const uint8_t* seed, size_t seedLen,
                    uint8_t* keyOut, size_t& keyLenOut) override {
        (void)algo;
        FlasherKeyFn fn = g_cimKeyFn;
        if (!fn) return false;
        return fn(level, seed, seedLen, keyOut, keyLenOut);
    }
    bool hasKeyFn() const { return g_cimKeyFn != nullptr; }
};

CimM16cHookProvider g_cimHook;

portMUX_TYPE g_ctxMux = portMUX_INITIALIZER_UNLOCKED;
char         g_secModule[FLASHER_MODULE_LEN] = "";
uint16_t     g_secRxId = 0U;

void formatHex(const uint8_t* d, size_t n, char* out, size_t cap) {
    size_t w = 0;
    out[0] = '\0';
    for (size_t i = 0; i < n && w + 3U < cap; i++) {
        w += static_cast<size_t>(snprintf(out + w, cap - w, i ? " %02X" : "%02X", d[i]));
    }
}

struct SymbolicSasAlgo {
    const char* name;
    uint16_t    algoId;
};


// Ground-truth verification:
//   - Saab 148.bin t3apps.dwn ecu_channel_t[] @ 0x05D30B6..0x05D33C2: EVERY NG 9-3 CIM channel on P-Bus
//     (0x245/0x645) and I-Bus (0x241/0x641) across 2002..2010 uses 0x0365 (e.g. live 12761345 / 12800471

//   - 0x0361 in ecu_channel_t[] @ 0x05D2C0A..0x05D2D76 is BCM (0x242/0x642), NOT CIM Level 0x01.
constexpr SymbolicSasAlgo kSymbolicSasAlgos[] = {
    {"CIM_M16C",   0x0365U},   
    {"CIM",        0x0365U},   // Column Integration Module (0x241 I-Bus / 0x245 P-Bus)
    {"CIM_SPS",    0x0365U},   // SPS $27 Level 0x01 (00_MOD1294 sec_byte=0x65 -> 0x0365)
    {"CIM_DIAG",   0x0365U},   // Tech 2 t3apps.dwn diagnostic channel access (0x241 / 0x245)
    {"CIM_0365",   0x0365U},
    {"BCM",        0x0361U},   // Body Control Module (0x242: 0x6046 -> 0xBBEE, 0x5BC3 -> 0xBF71)
    {"T8",         0x0339U},   // Trionic 8 ECM main (0x7E0)
    {"T8_MAIN",    0x0339U},
    {"T8_MCP",     0x0339U},
    {"ECM",        0x0339U},
    {"ME96",       0x030BU},   // Bosch ME9.6 V6 ECM
    {"EDC16",      0x0375U},   // Bosch EDC16C9 / EDC16C39 Diesel ECM
    {"MIU",        0x0398U},   // Main Instrument Unit 2004-2011 (0x246)
    {"IPC",        0x0398U},
    {"MIU_03",     0x030BU},   // Early 2003 MIU
    {"MIU_08",     0x0374U},   // Facelift / variant MIU (0x536D -> 0xB3C1)
    {"TCM",        0x032FU},   // Transmission Control Module (0x7E1 / 0x7E2: 0x14C0 -> 0x8852)
    {"ACM",        0x0366U},   // Airbag / SDM Control Module (0x257)
    {"SDM",        0x0366U},
    {"SCL",        0x0367U},   // Steering Column Lock / Immobilizer companion (0xE682 -> 0xB108)
    {"TWICE",      0x0367U},
    {"EHU",        0x0360U},   // Entertainment Head Unit (0x258)
    {"UHP",        0x0360U},   // Universal Handsfree Phone (0x259)
    {"ICM_PBUS",   0x0360U},   // Facelift Radio/ICM P-Bus (0x247)
    {"DDM",        0x0339U},   // Driver Door Module (0x243 I-Bus)
    {"PDM",        0x0339U},   // Passenger Door Module (0x248 I-Bus)
    {"RLDM",       0x0339U},   // Rear Left Door Module (0x24A I-Bus)
    {"RRDM",       0x0339U},   // Rear Right Door Module (0x24B I-Bus)
    {"SCM",        0x0339U},   // Signal Conversion Module (0x7E3 P-Bus)
    {"RDCM",       0x03D9U},   // Rear Drive / Haldex XWD Control Module (0x24F P-Bus)
    {"XWD",        0x03D9U},
    {"ACC",        0xFF00U},   
    {"REC",        0xFF00U},
    {"UEC",        0xFF00U},
    {"DSM",        0xFF00U},
    {"PSM",        0xFF00U},
    {"SRM",        0xFF00U},
    {"STC",        0xFF00U},
    {"SPA",        0xFF00U},
    {"AHL",        0xFF00U},
    {"EHPS",       0xFF00U},
    {"ESP",        0xFF01U},   // Opaque GMLAN $27 algorithm IDs resolved via /SECURITY/sec_vault.bin
    {"TCS",        0xFF01U},
};

struct CimPnAlgoEntry {
    uint32_t pn;
    uint16_t level01Algo;
};

// Known NG 9-3 Delphi/Renesas M16C CIM End-Model ($1A CB) & Software Module 1 Calibration ($1A C1) PNs
// extracted from Saab 148.bin t3apps.dwn @ 0x0511974..0x05119D0, SAS.bin (12761345 / 12800471), and TIS/EPC.
constexpr CimPnAlgoEntry kCimPnAlgoTable[] = {
    
    {12761345UL, 0x0365U},   // End-Model PN 0x00C2B901
    {12800471UL, 0x0365U},   // Calibration PN 0x00C351D7 (t3apps.dwn @ 0x051199E)
    // Saab 148.bin t3apps.dwn CIM $1A C1 calibration switch @ 0x0511974..0x05119CE
    {12786575UL, 0x0365U},   // 0x00C31B8F
    {12800625UL, 0x0365U},   // 0x00C35271
    {12801147UL, 0x0365U},   // 0x00C3547B
    {12801016UL, 0x0365U},   // 0x00C353F8
    {12800185UL, 0x0365U},   // 0x00C350B9
    {12804200UL, 0x0365U},   // 0x00C36068
    
    {12842079UL, 0x0365U},   // 0x00C3F45F
    // NG 9-3 (9440) 2003-2011 CIM End-Model hardware / service part numbers
    {12756474UL, 0x0365U},
    {12757369UL, 0x0365U},
    {12759994UL, 0x0365U},
    {12761344UL, 0x0365U},
    {12769713UL, 0x0365U},
    {12769714UL, 0x0365U},
    {12771235UL, 0x0365U},
    {12771236UL, 0x0365U},
    {12772809UL, 0x0365U},
    {12772810UL, 0x0365U},
    {12777268UL, 0x0365U},
    {12777269UL, 0x0365U},
    {12781987UL, 0x0365U},
    {12781988UL, 0x0365U},
    {12799114UL, 0x0365U},
    {12802463UL, 0x0365U},
    {12805099UL, 0x0365U},
    {12847563UL, 0x0365U},
};

bool resolveSymbolicOrNumericSas(const char* raw, uint16_t& algoOut) {
    if (!raw || raw[0] == '\0' || flasherSecurityAlgoIsNone(raw)) return false;
    const char* p = raw;
    if ((strncasecmp(p, "SAS_", 4) == 0 || strncasecmp(p, "SAS:", 4) == 0) && p[4] != '\0') {
        p += 4;
    }
    uint32_t u = 0;
    if (flasherParseU32(p, u) && u > 0UL && u <= 0xFFFFUL) {
        algoOut = static_cast<uint16_t>(u);
        return true;
    }
    for (const SymbolicSasAlgo& entry : kSymbolicSasAlgos) {
        if (strcasecmp(p, entry.name) == 0) {
            algoOut = entry.algoId;
            return true;
        }
    }
    return false;
}

bool resolveSasAlgoId(const FlashSecuritySpec& spec, const char* fallbackModule, uint16_t& algoOut) {
    if (strcasecmp(spec.algo, FLASHER_SEC_ALGO_CIM_M16C) == 0 &&
        (!spec.hasSecAlgo || spec.secAlgo == 0U || spec.secAlgo == 0x0361U)) {
        algoOut = 0x0365U;
        return true;
    }
    if (spec.hasSecAlgo && spec.secAlgo != 0U) {
        algoOut = spec.secAlgo;
        return true;
    }
    if (resolveSymbolicOrNumericSas(spec.algo, algoOut)) {
        return true;
    }
    if (!flasherSecurityAlgoIsNone(spec.algo) && fallbackModule && fallbackModule[0] != '\0') {
        return resolveSymbolicOrNumericSas(fallbackModule, algoOut);
    }
    return false;
}

} // namespace

bool flasherSecurityAlgoIsNone(const char* algo) {
    return algo == nullptr || algo[0] == '\0' || strcasecmp(algo, FLASHER_SEC_ALGO_NONE) == 0;
}

bool flasherRegisterSecurityProvider(SecurityAccessProvider* p) {
    if (!p) return false;
    bool ok = false;
    portENTER_CRITICAL(&g_secMux);
    for (auto& slot : g_providers) {
        if (slot == p) { ok = true; break; }
    }
    if (!ok) {
        for (auto& slot : g_providers) {
            if (!slot) { slot = p; ok = true; break; }
        }
    }
    portEXIT_CRITICAL(&g_secMux);
    return ok;
}

bool flasherUnregisterSecurityProvider(SecurityAccessProvider* p) {
    bool found = false;
    portENTER_CRITICAL(&g_secMux);
    for (auto& slot : g_providers) {
        if (slot == p) { slot = nullptr; found = true; }
    }
    portEXIT_CRITICAL(&g_secMux);
    return found;
}

SecurityAccessProvider* flasherFindSecurityProvider(const char* algo) {
    if (flasherSecurityAlgoIsNone(algo)) return nullptr;
    SecurityAccessProvider* list[FLASHER_SEC_MAX_PROVIDERS];
    portENTER_CRITICAL(&g_secMux);
    memcpy(list, g_providers, sizeof(list));
    portEXIT_CRITICAL(&g_secMux);
    for (SecurityAccessProvider* p : list) {      // user-registered providers win
        if (p && p->supports(algo)) return p;
    }
    if (g_cimHook.supports(algo) && g_cimHook.hasKeyFn()) return &g_cimHook;
    return nullptr;
}

void flasherSetCimM16cKeyFn(FlasherKeyFn fn) {
    g_cimKeyFn = fn;
}

void flasherSetSecurityContext(const char* module, uint16_t rxId) {
    portENTER_CRITICAL(&g_ctxMux);
    memset(g_secModule, 0, sizeof(g_secModule));
    if (module) strncpy(g_secModule, module, sizeof(g_secModule) - 1U);
    g_secRxId = rxId;
    portEXIT_CRITICAL(&g_ctxMux);
}

bool flasherResolveSasAlgoByName(const char* nameOrModule, uint16_t& algoOut) {
    return resolveSymbolicOrNumericSas(nameOrModule, algoOut);
}

bool flasherResolveCimSasAlgoByPn(uint32_t endModelPn, uint32_t calPn, uint8_t level, uint16_t& algoOut) {
    if (level == 0xFBU) {
        algoOut = 0x0361U;
        return true;
    }
    for (const CimPnAlgoEntry& e : kCimPnAlgoTable) {
        if ((calPn != 0UL && e.pn == calPn) || (endModelPn != 0UL && e.pn == endModelPn)) {
            algoOut = e.level01Algo;
            return true;
        }
    }
    return false;
}

bool flasherApplyLiveEcuSecurityOverride(FlashSecuritySpec& spec, const char* module,
                                         uint16_t txId, uint16_t rxId,
                                         uint32_t endModelPn, uint32_t calPn,
                                         FlashSessionLog* log) {
    if (strcasecmp(spec.order, "NONE") == 0 ||
        (flasherSecurityAlgoIsNone(spec.algo) && !spec.hasSecAlgo && !spec.hasStaticKey)) {
        return false;
    }

    const uint8_t level = spec.level ? spec.level : 0x01U;
    // Ensure symbolic algo names always have spec.secAlgo synced even if manifest had sec_algo=0x0000
    if (!spec.hasSecAlgo || spec.secAlgo == 0U) {
        uint16_t synced = 0U;
        if (resolveSasAlgoId(spec, module, synced)) {
            spec.hasSecAlgo = true;
            spec.secAlgo    = synced;
        }
    }
    if (module && strcasecmp(module, "UEC") == 0 && spec.secAlgo == 0xFF00U && !spec.hasAltSecAlgo) {
        spec.hasAltSecAlgo = true;
        spec.altSecAlgo    = 0x03FCU;   // 00_MOD4755 Step 2 (0xFF00) -> Step 3 (0x03FC) on NRC 0x35
    }

    const bool isCimModule = (module && strcasecmp(module, "CIM") == 0) ||
                             (strncasecmp(spec.algo, "CIM", 3) == 0) ||
                             (txId == 0x241U && rxId == 0x641U);
    if (!isCimModule) return false;

    uint16_t liveAlgo = 0U;
    const bool matchedPn = flasherResolveCimSasAlgoByPn(endModelPn, calPn, level, liveAlgo);
    if (!matchedPn) {
        // Saab 148.bin ecu_channel_t[] @ 0x05D30B6..0x05D33C2: all NG 9-3 CIMs on P-Bus 0x245/0x645
        // and I-Bus 0x241/0x641 use 0x0365 for Level 0x01 (0x0361 was BCM 0x242/0x642).
        if (level == 0x01U && ((txId == 0x245U && rxId == 0x645U) || (txId == 0x241U && rxId == 0x641U))) {
            liveAlgo = 0x0365U;
        } else {
            return false;
        }
    }

    const uint16_t prevAlgo = spec.hasSecAlgo ? spec.secAlgo : 0U;
    spec.hasSecAlgo = true;
    spec.secAlgo    = liveAlgo;
    // If manifest algo was a raw hex literal like "0x0361", update display tag too
    uint32_t numericTag = 0UL;
    if (flasherParseU32(spec.algo, numericTag)) {
        snprintf(spec.algo, sizeof(spec.algo), "0x%04X", static_cast<unsigned>(liveAlgo));
    }

    if (prevAlgo != liveAlgo) {
        if (log) {
            log->log("SEC CIM $1A ident (EndModel=%lu Cal=%lu level=0x%02X) -> algo 0x%04X (%s%s0x%04X)",
                     static_cast<unsigned long>(endModelPn),
                     static_cast<unsigned long>(calPn),
                     static_cast<unsigned>(level),
                     static_cast<unsigned>(liveAlgo),
                     matchedPn ? "PN-table match" : "Saab148 CIM channel",
                     prevAlgo ? ", overriding manifest " : ", was ",
                     static_cast<unsigned>(prevAlgo));
        }
        Serial.printf("[FLASHER $27] CIM ident EndModel=%lu Cal=%lu -> algo 0x%04X (was 0x%04X)\n",
                      static_cast<unsigned long>(endModelPn),
                      static_cast<unsigned long>(calPn),
                      static_cast<unsigned>(liveAlgo),
                      static_cast<unsigned>(prevAlgo));
        return true;
    }
    return false;
}

bool flasherSecurityProviderAvailable(const char* algo, String& statusOut) {
    if (flasherSecurityAlgoIsNone(algo)) {
        statusOut = "security: none required";
        return true;
    }
    SecurityAccessProvider* p = flasherFindSecurityProvider(algo);
    if (p) {
        statusOut = String("security: ") + algo + " via " + p->name();
        return true;
    }
    FlashSecuritySpec tmpSpec{};
    if (algo) strncpy(tmpSpec.algo, algo, sizeof(tmpSpec.algo) - 1U);
    uint16_t sasAlgo = 0U;
    if (resolveSasAlgoId(tmpSpec, nullptr, sasAlgo)) {
        char vErr[72] = "";
        if (!secVaultEnsureLoaded(vErr, sizeof(vErr))) {
            statusOut = vErr[0] ? vErr : "OPEN SECURITY ACCESS WITH AUTHORIZED TECH2.BIN";
            return false;
        }
        char buf[80];
        snprintf(buf, sizeof(buf), "security: %s via SecVault (0x%04X)",
                 algo ? algo : "SAS", static_cast<unsigned>(sasAlgo));
        statusOut = buf;
        return true;
    }
    statusOut = String("security: no provider registered for '") + algo + "'";
    return false;
}

bool flasherSecuritySpecReady(const FlashSecuritySpec& spec, String& statusOut) {
    if (flasherSecurityAlgoIsNone(spec.algo) && !spec.hasSecAlgo && !spec.hasStaticKey) {
        statusOut = "security: none required";
        return true;
    }
    if (strcasecmp(spec.order, "NONE") == 0) {
        statusOut = "security: none required";
        return true;
    }
    SecurityAccessProvider* p = flasherFindSecurityProvider(spec.algo);
    if (p) {
        statusOut = String("security: ") + spec.algo + " via " + p->name();
        return true;
    }
    uint16_t sasAlgo = 0U;
    if (resolveSasAlgoId(spec, nullptr, sasAlgo)) {
        char vErr[72] = "";
        if (!secVaultEnsureLoaded(vErr, sizeof(vErr))) {
            statusOut = vErr[0] ? vErr : "OPEN SECURITY ACCESS WITH AUTHORIZED TECH2.BIN";
            return false;
        }
        char buf[80];
        snprintf(buf, sizeof(buf), "security: %s via SecVault (0x%04X)",
                 spec.algo[0] ? spec.algo : "SAS", static_cast<unsigned>(sasAlgo));
        statusOut = buf;
        return true;
    }
    if (spec.hasStaticKey) {
        char buf[64];
        snprintf(buf, sizeof(buf), "security: static_key 0x%04X", static_cast<unsigned>(spec.staticKey));
        statusOut = buf;
        return true;
    }
    statusOut = String("security: no provider registered for '") + spec.algo + "'";
    return false;
}

bool flasherComputeSecurityKey(const char* algo, uint8_t level, const uint8_t* seed, size_t seedLen,
                               uint8_t* keyOut, size_t& keyLenOut, FlashSessionLog* log, String& statusOut) {
    FlashSecuritySpec spec{};
    if (algo) strncpy(spec.algo, algo, sizeof(spec.algo) - 1U);
    spec.level = level;
    const FlashSecurityEvalStatus st = flasherEvaluateSecuritySeed(spec, level, seed, seedLen,
                                                                   keyOut, keyLenOut, log, statusOut);
    return (st == FLASH_SEC_KEY_READY);
}

FlashSecurityEvalStatus flasherEvaluateSecuritySeed(const FlashSecuritySpec& spec, uint8_t level,
                                                    const uint8_t* seed, size_t seedLen,
                                                    uint8_t* keyOut, size_t& keyLenOut,
                                                    FlashSessionLog* log, String& statusOut,
                                                    uint16_t* resolvedAlgoOut) {
    if (resolvedAlgoOut) *resolvedAlgoOut = spec.hasSecAlgo ? spec.secAlgo : 0U;
    char hex[3 * 16 + 1];
    formatHex(seed, seedLen > 16U ? 16U : seedLen, hex, sizeof(hex));
    char ctxModule[FLASHER_MODULE_LEN];
    uint16_t ctxRx = 0U;
    portENTER_CRITICAL(&g_ctxMux);
    memcpy(ctxModule, g_secModule, sizeof(ctxModule));
    ctxRx = g_secRxId;
    portEXIT_CRITICAL(&g_ctxMux);
    ctxModule[sizeof(ctxModule) - 1U] = '\0';

    uint16_t sasAlgoId = 0U;
    const bool hasSasAlgo = resolveSasAlgoId(spec, ctxModule, sasAlgoId);
    if (hasSasAlgo && resolvedAlgoOut) {
        *resolvedAlgoOut = sasAlgoId;
    }

    if (log) {
        log->log("SEC $27 SEED RECEIVED module=%s rx=0x%03X level=0x%02X algo=%s sec_algo=0x%04X seed[%u]=%s",
                 ctxModule[0] ? ctxModule : "?", static_cast<unsigned>(ctxRx),
                 level, spec.algo[0] ? spec.algo : "NONE",
                 static_cast<unsigned>(hasSasAlgo ? sasAlgoId : (spec.hasSecAlgo ? spec.secAlgo : 0U)),
                 static_cast<unsigned>(seedLen), hex);
    }

    if (!seed || seedLen == 0U || !keyOut) {
        statusOut = "security: empty $27 response";
        return FLASH_SEC_ERROR;
    }

    // Per GMW3110 sec 8.8: 0x00 0x00 indicates the node is already in an authorized state.
    if (seedLen >= 2U && seed[0] == 0x00U && seed[1] == 0x00U) {
        bool allZero = true;
        for (size_t i = 0; i < seedLen; i++) {
            if (seed[i] != 0x00U) { allZero = false; break; }
        }
        if (allZero) {
            keyLenOut = 0;
            statusOut = String("$27 seed ") + hex + " -> already unlocked (0x0000)";
            if (log) log->log("SEC already unlocked (seed 0x0000) - skipping $27 0x%02X", static_cast<unsigned>(level + 1U));
            return FLASH_SEC_ALREADY_UNLOCKED;
        }
    }

    size_t cap = keyLenOut ? keyLenOut : FLASHER_SEC_MAX_KEY_BYTES;
    if (cap > FLASHER_SEC_MAX_KEY_BYTES) cap = FLASHER_SEC_MAX_KEY_BYTES;

    // /user_config.json "security_keys": strict module + rx_id + level (+ exact received seed) match first.
    if (ctxModule[0]) {
        uint8_t uk[USER_SEC_KEY_MAX_BYTES];
        size_t  ukLen = 0U;
        const uint8_t r = userSdConfigLookupSecurityKey(ctxModule, ctxRx, level, seed, seedLen, uk, sizeof(uk), ukLen);
        if (r == USER_SEC_MATCH && ukLen > 0U && ukLen <= cap) {
            memcpy(keyOut, uk, ukLen);
            keyLenOut = ukLen;
            char khex[3 * 16 + 1];
            formatHex(keyOut, keyLenOut, khex, sizeof(khex));
            if (log) {
                log->log("SEC key[%u]=%s from /user_config.json security_keys %s_%03X_L%02X",
                         static_cast<unsigned>(keyLenOut), khex, ctxModule, static_cast<unsigned>(ctxRx), level);
            }
            statusOut = String("$27 seed ") + hex + " -> key " + khex + " (security_keys)";
            return FLASH_SEC_KEY_READY;
        }
        if (log && r == USER_SEC_SEED_MISMATCH) {
            log->log("SEC security_keys: %s_%03X_L%02X present but no entry matches seed %s",
                     ctxModule, static_cast<unsigned>(ctxRx), level, hex);
        } else if (log && r == USER_SEC_KEY_EMPTY) {
            log->log("SEC security_keys: %s_%03X_L%02X matches seed %s but \"key\" is empty (unconfigured)",
                     ctxModule, static_cast<unsigned>(ctxRx), level, hex);
        }
    }

    SecurityAccessProvider* p = flasherFindSecurityProvider(spec.algo);
    if (p) {
        keyLenOut = cap;
        if (p->computeKey(spec.algo, level, seed, seedLen, keyOut, keyLenOut) &&
            keyLenOut > 0U && keyLenOut <= cap) {
            char khex[3 * 16 + 1];
            formatHex(keyOut, keyLenOut, khex, sizeof(khex));
            if (log) log->log("SEC key[%u]=%s via %s", static_cast<unsigned>(keyLenOut), khex, p->name());
            statusOut = String("$27 seed ") + hex + " -> key " + khex + " (" + p->name() + ")";
            return FLASH_SEC_KEY_READY;
        }
        statusOut = String("security: provider '") + p->name() + "' failed for seed " + hex;
        if (log) log->log("SEC %s", statusOut.c_str());
        keyLenOut = 0;
        return FLASH_SEC_ERROR;
    }

    if (hasSasAlgo) {
        if (seedLen != 2U || cap < 2U) {
            statusOut = String("security: SecVault expects 2-byte seed, got ") + String(static_cast<unsigned>(seedLen));
            if (log) log->log("SEC %s", statusOut.c_str());
            keyLenOut = 0;
            return FLASH_SEC_ERROR;
        }
        const uint16_t seed16 = static_cast<uint16_t>((static_cast<uint16_t>(seed[0]) << 8) | seed[1]);
        uint16_t key16 = 0U;
        char vErr[72] = "";
        if (!secVaultCalcSeedKey(seed16, sasAlgoId, key16, vErr, sizeof(vErr))) {
            statusOut = vErr[0] ? String(vErr) : String("OPEN SECURITY ACCESS WITH AUTHORIZED TECH2.BIN");
            if (log) log->log("SEC %s", statusOut.c_str());
            keyLenOut = 0;
            return FLASH_SEC_ERROR;
        }
        keyOut[0] = static_cast<uint8_t>((key16 >> 8) & 0xFFU);
        keyOut[1] = static_cast<uint8_t>(key16 & 0xFFU);
        keyLenOut = 2U;
        char khex[16];
        formatHex(keyOut, keyLenOut, khex, sizeof(khex));
        char abuf[16];
        snprintf(abuf, sizeof(abuf), "0x%04X", static_cast<unsigned>(sasAlgoId));
        if (log) {
            log->log("SEC SecVault algo=%s seed=%s -> key=%s", abuf, hex, khex);
        }
        Serial.printf("[FLASHER $27] algo=%s seed=%s -> key=%s\n", abuf, hex, khex);
        statusOut = String("$27 seed ") + hex + " -> key " + khex + " (algo " + abuf + ")";
        return FLASH_SEC_KEY_READY;
    }

    if (spec.hasStaticKey && cap >= 2U) {
        keyOut[0] = static_cast<uint8_t>((spec.staticKey >> 8) & 0xFFU);
        keyOut[1] = static_cast<uint8_t>(spec.staticKey & 0xFFU);
        keyLenOut = 2U;
        char khex[16];
        formatHex(keyOut, keyLenOut, khex, sizeof(khex));
        if (log) log->log("SEC static_key=%s for seed=%s", khex, hex);
        statusOut = String("$27 seed ") + hex + " -> static_key " + khex;
        return FLASH_SEC_KEY_READY;
    }

    keyLenOut = 0;
    statusOut = String("$27 seed ") + hex + " received (no static_key/provider)";
    if (log) log->log("SEC %s", statusOut.c_str());
    return FLASH_SEC_NEED_KEY;
}
