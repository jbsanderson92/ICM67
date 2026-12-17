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
#include "../user_sd_config.h"   // /user_config.json "security_keys" table
#include "../SaabOfflineSas.h"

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

bool resolveSasAlgoId(const FlashSecuritySpec& spec, uint16_t& algoOut) {
    if (spec.hasSecAlgo) {
        algoOut = spec.secAlgo;
        return true;
    }
    if (spec.algo[0] == '\0' || flasherSecurityAlgoIsNone(spec.algo)) {
        return false;
    }
    const char* p = spec.algo;
    if ((strncasecmp(p, "SAS_", 4) == 0 || strncasecmp(p, "SAS:", 4) == 0) && p[4] != '\0') {
        p += 4;
    }
    uint32_t u = 0;
    if (flasherParseU32(p, u) && u <= 0xFFFFUL) {
        algoOut = static_cast<uint16_t>(u);
        return true;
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
    if (resolveSasAlgoId(tmpSpec, sasAlgo)) {
        char buf[64];
        snprintf(buf, sizeof(buf), "security: SaabOfflineSas sec_algo 0x%04X", static_cast<unsigned>(sasAlgo));
        statusOut = buf;
        return true;
    }
    if (g_cimHook.supports(algo)) {
        statusOut = "security: CIM_M16C (0x0000 / 0x1234 bench vector / manifest static_key)";
        return true;
    }
    statusOut = String("security: no provider registered for '") + algo + "'";
    return false;
}

bool flasherSecuritySpecReady(const FlashSecuritySpec& spec, String& statusOut) {
    if (flasherSecurityAlgoIsNone(spec.algo) || strcasecmp(spec.order, "NONE") == 0) {
        statusOut = "security: none required";
        return true;
    }
    SecurityAccessProvider* p = flasherFindSecurityProvider(spec.algo);
    if (p) {
        statusOut = String("security: ") + spec.algo + " via " + p->name();
        return true;
    }
    uint16_t sasAlgo = 0U;
    if (resolveSasAlgoId(spec, sasAlgo)) {
        char buf[64];
        snprintf(buf, sizeof(buf), "security: SaabOfflineSas sec_algo 0x%04X", static_cast<unsigned>(sasAlgo));
        statusOut = buf;
        return true;
    }
    if (g_cimHook.supports(spec.algo)) {
        if (spec.hasStaticKey) {
            char buf[64];
            snprintf(buf, sizeof(buf), "security: CIM_M16C static_key 0x%04X", static_cast<unsigned>(spec.staticKey));
            statusOut = buf;
        } else {
            statusOut = "security: CIM_M16C (0x0000 / 0x1234 bench vector; no static_key)";
        }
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
                                                    FlashSessionLog* log, String& statusOut) {
    char hex[3 * 16 + 1];
    formatHex(seed, seedLen > 16U ? 16U : seedLen, hex, sizeof(hex));
    char ctxModule[FLASHER_MODULE_LEN];
    uint16_t ctxRx = 0U;
    portENTER_CRITICAL(&g_ctxMux);
    memcpy(ctxModule, g_secModule, sizeof(ctxModule));
    ctxRx = g_secRxId;
    portEXIT_CRITICAL(&g_ctxMux);
    ctxModule[sizeof(ctxModule) - 1U] = '\0';
    if (log) {
        log->log("SEC $27 SEED RECEIVED module=%s rx=0x%03X level=0x%02X algo=%s seed[%u]=%s",
                 ctxModule[0] ? ctxModule : "?", static_cast<unsigned>(ctxRx),
                 level, spec.algo[0] ? spec.algo : "NONE", static_cast<unsigned>(seedLen), hex);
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

    // CIM_M16C built-in bench vector (0x12 0x34 -> 0xDB 0x24) when no numeric sec_algo overrides it.
    uint16_t sasAlgoId = 0U;
    const bool hasSasAlgo = resolveSasAlgoId(spec, sasAlgoId);
    const bool isCim = g_cimHook.supports(spec.algo);
    if (!hasSasAlgo && isCim && seedLen == 2U && seed[0] == 0x12U && seed[1] == 0x34U && cap >= 2U) {
        keyOut[0] = 0xDBU;
        keyOut[1] = 0x24U;
        keyLenOut = 2U;
        if (log) log->log("SEC CIM_M16C bench vector seed=%s -> key=DB 24", hex);
        statusOut = String("$27 seed ") + hex + " -> key DB 24 (bench)";
        return FLASH_SEC_KEY_READY;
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
            statusOut = String("security: SaabOfflineSas expects 2-byte seed, got ") + String(static_cast<unsigned>(seedLen));
            if (log) log->log("SEC %s", statusOut.c_str());
            keyLenOut = 0;
            return FLASH_SEC_ERROR;
        }
        const uint16_t seed16 = static_cast<uint16_t>((static_cast<uint16_t>(seed[0]) << 8) | seed[1]);
        const uint16_t key16  = SaabOfflineSas::calcSeedKey(seed16, sasAlgoId);
        keyOut[0] = static_cast<uint8_t>((key16 >> 8) & 0xFFU);
        keyOut[1] = static_cast<uint8_t>(key16 & 0xFFU);
        keyLenOut = 2U;
        char khex[16];
        formatHex(keyOut, keyLenOut, khex, sizeof(khex));
        char abuf[16];
        snprintf(abuf, sizeof(abuf), "0x%04X", static_cast<unsigned>(sasAlgoId));
        if (log) {
            log->log("SEC SaabOfflineSas algo=%s seed=%s -> key=%s", abuf, hex, khex);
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
