#include "user_sd_config.h"
#include "../common/sid_strings.h"
#include <SD.h>
#include <esp_heap_caps.h>
#include <ctype.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>

namespace {

portMUX_TYPE g_cfgMux = portMUX_INITIALIZER_UNLOCKED;

SidPage0UserConfig g_sidPage0Cfg = {
    false,
    "DTE {DTE}  I:{IMPG} A:{AMPG}",
    "CLT {CLT}  {BAT}  {OUT}",
    "",
    "{DATE}"
};
uint32_t g_cfgGen = 1U;

StarterAeConfig g_starterAe = { false, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 8000UL };

struct SecKeyEntryInt {
    char     module[16];
    uint16_t rxId;
    uint8_t  level;
    uint8_t  seed[USER_SEC_KEY_MAX_BYTES];
    uint8_t  seedLen;
    uint8_t  key[USER_SEC_KEY_MAX_BYTES];
    uint8_t  keyLen;
};
SecKeyEntryInt g_secKeys[USER_SEC_KEYS_MAX]{};
uint8_t        g_secKeyCount = 0U;

constexpr const char kDefaultUserConfigJson[] =
    "{\n"
    "  \"sid_page0\": {\n"
    "    \"enabled\": true,\n"
    "    \"top_fmt\": \"DTE {DTE}  I:{IMPG} A:{AMPG}\",\n"
    "    \"mid_fmt\": \"CLT {CLT}  {BAT}  {OUT}\",\n"
    "    \"bot_fmt\": \"\",\n"
    "    \"orange_fmt\": \"{DATE}\"\n"
    "  },\n"
    "  \"security_keys\": {\n"
    "    \"T8_7E8_L01\": { \"seed\": \"E77F\", \"key\": \"B8C3\" },\n"
    "    \"CIM_645_L01\": { \"seed\": \"\", \"key\": \"\" }\n"
    "  },\n"
    "  \"starter_ae\": {\n"
    "    \"enabled\": false,\n"
    "    \"cpid\": \"0x00\",\n"
    "    \"mask_hi\": \"0x00\",\n"
    "    \"mask_lo\": \"0x00\",\n"
    "    \"state_hi\": \"0x00\",\n"
    "    \"state_lo\": \"0x00\",\n"
    "    \"max_crank_ms\": 8000\n"
    "  }\n"
    "}\n";

int cToF(int c) {
    return (c * 9 + (c >= 0 ? 2 : -2)) / 5 + 32;
}

uint8_t calcDow(uint16_t year, uint8_t month, uint8_t day) {
    if (year < 1900U || month < 1U || month > 12U || day < 1U || day > 31U) return 0U;
    static const int t[12] = { 0, 3, 2, 5, 0, 3, 5, 1, 4, 6, 2, 4 };
    int y = static_cast<int>(year);
    int m = static_cast<int>(month);
    int d = static_cast<int>(day);
    if (m < 3) y -= 1;
    const int w = (y + y / 4 - y / 100 + y / 400 + t[m - 1] + d) % 7;
    return static_cast<uint8_t>((w < 0) ? (w + 7) : w);
}

const char* skipWs(const char* p) {
    while (p && *p && (*p == ' ' || *p == '\t' || *p == '\r' || *p == '\n')) {
        p++;
    }
    return p;
}

// Finds `"key"` inside `[objStart, objEnd)` and sets `valOut` to the character right after `:`.
const char* findJsonFieldValue(const char* objStart, const char* objEnd, const char* key) {
    if (!objStart || !objEnd || !key || objStart >= objEnd) return nullptr;
    const size_t keyLen = strlen(key);
    bool inStr = false;
    bool esc   = false;
    int  depth = 0;

    for (const char* p = objStart; p < objEnd; p++) {
        const char ch = *p;
        if (inStr) {
            if (esc) {
                esc = false;
            } else if (ch == '\\') {
                esc = true;
            } else if (ch == '"') {
                inStr = false;
            }
            continue;
        }
        if (ch == '"') {
            // Candidate key at current object depth (0 = direct child inside braces)
            const char* ks = p + 1;
            const char* ke = ks;
            bool kesc = false;
            while (ke < objEnd) {
                if (kesc) {
                    kesc = false;
                } else if (*ke == '\\') {
                    kesc = true;
                } else if (*ke == '"') {
                    break;
                }
                ke++;
            }
            if (ke < objEnd && depth == 0 && static_cast<size_t>(ke - ks) == keyLen &&
                strncmp(ks, key, keyLen) == 0) {
                const char* after = skipWs(ke + 1);
                if (after < objEnd && *after == ':') {
                    return skipWs(after + 1);
                }
            }
            p = ke;
            continue;
        }
        if (ch == '{' || ch == '[') {
            depth++;
        } else if ((ch == '}' || ch == ']') && depth > 0) {
            depth--;
        }
    }
    return nullptr;
}

bool findJsonObjectSpan(const char* json, size_t len, const char* key,
                        const char*& outInnerStart, const char*& outInnerEnd) {
    const char* rootStart = strchr(json, '{');
    if (!rootStart) return false;
    const char* rootEnd = json + len;
    const char* val = findJsonFieldValue(rootStart + 1, rootEnd, key);
    if (!val || val >= rootEnd || *val != '{') return false;

    bool inStr = false;
    bool esc   = false;
    int  depth = 0;
    for (const char* p = val; p < rootEnd; p++) {
        const char ch = *p;
        if (inStr) {
            if (esc) esc = false;
            else if (ch == '\\') esc = true;
            else if (ch == '"') inStr = false;
            continue;
        }
        if (ch == '"') {
            inStr = true;
        } else if (ch == '{') {
            depth++;
        } else if (ch == '}') {
            depth--;
            if (depth == 0) {
                outInnerStart = val + 1;
                outInnerEnd   = p;
                return true;
            }
        }
    }
    return false;
}

bool parseJsonBool(const char* val, const char* end, bool defVal) {
    if (!val || val >= end) return defVal;
    if ((end - val) >= 4 && strncmp(val, "true", 4) == 0)  return true;
    if ((end - val) >= 5 && strncmp(val, "false", 5) == 0) return false;
    return defVal;
}

bool parseJsonString(const char* val, const char* end, char* dst, size_t dstCap) {
    if (!val || val >= end || *val != '"' || !dst || dstCap == 0U) return false;
    const char* p = val + 1;
    size_t n = 0U;
    bool esc = false;
    while (p < end) {
        const char ch = *p++;
        if (esc) {
            esc = false;
            char rep = ch;
            if (ch == 'n')      rep = ' ';
            else if (ch == 't') rep = ' ';
            if (n + 1U < dstCap) dst[n++] = rep;
            continue;
        }
        if (ch == '\\') {
            esc = true;
            continue;
        }
        if (ch == '"') {
            dst[n] = '\0';
            return true;
        }
        if (n + 1U < dstCap) {
            dst[n++] = ch;
        }
    }
    return false;
}

void appendStr(char* out, size_t cap, size_t& idx, const char* src) {
    if (!out || cap == 0U || !src) return;
    while (*src && (idx + 1U) < cap) {
        out[idx++] = *src++;
    }
    out[idx] = '\0';
}

bool endsWithCi(const char* buf, size_t len, const char* suffix) {
    const size_t slen = strlen(suffix);
    if (len < slen) return false;
    for (size_t i = 0; i < slen; i++) {
        if (toupper(static_cast<unsigned char>(buf[len - slen + i])) !=
            toupper(static_cast<unsigned char>(suffix[i]))) {
            return false;
        }
    }
    return true;
}

int hexNibble(char c) {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    return -1;
}

// "E77F" / "0xE77F" / "E7 7F" -> bytes. Returns byte count, 0 for empty, -1 on malformed input.
int parseHexBytes(const char* s, uint8_t* out, size_t cap) {
    if (!s) return 0;
    while (*s == ' ') s++;
    if (s[0] == '0' && (s[1] == 'x' || s[1] == 'X')) s += 2;
    size_t n = 0U;
    int hi = -1;
    for (; *s; s++) {
        if (*s == ' ' || *s == ':' || *s == '-') continue;
        const int v = hexNibble(*s);
        if (v < 0) return -1;
        if (hi < 0) {
            hi = v;
        } else {
            if (n >= cap) return -1;
            out[n++] = static_cast<uint8_t>((hi << 4) | v);
            hi = -1;
        }
    }
    return (hi >= 0) ? -1 : static_cast<int>(n);
}

// JSON value -> byte. Quoted strings are hex ("0x2A" / "2A"); bare numbers are decimal (or 0x..).
bool parseJsonByteValue(const char* val, const char* end, uint8_t& out) {
    if (!val || val >= end) return false;
    if (*val == '"') {
        char tmp[12]{};
        if (!parseJsonString(val, end, tmp, sizeof(tmp))) return false;
        const char* p = tmp;
        if (p[0] == '0' && (p[1] == 'x' || p[1] == 'X')) p += 2;
        char* e = nullptr;
        const unsigned long v = strtoul(p, &e, 16);
        if (e == p || v > 0xFFUL) return false;
        out = static_cast<uint8_t>(v);
        return true;
    }
    char* e = nullptr;
    const unsigned long v = strtoul(val, &e, 0);
    if (e == val || v > 0xFFUL) return false;
    out = static_cast<uint8_t>(v);
    return true;
}

bool parseJsonU32Value(const char* val, const char* end, uint32_t& out) {
    if (!val || val >= end) return false;
    char tmp[16]{};
    const char* p = val;
    if (*val == '"') {
        if (!parseJsonString(val, end, tmp, sizeof(tmp))) return false;
        p = tmp;
    }
    char* e = nullptr;
    const unsigned long v = strtoul(p, &e, 0);
    if (e == p) return false;
    out = static_cast<uint32_t>(v);
    return true;
}

// "T8_7E8_L01" -> module "T8", rx 0x7E8, level 0x01
bool parseSecKeyName(const char* name, SecKeyEntryInt& e) {
    const char* lastUs = strrchr(name, '_');
    if (!lastUs || (lastUs[1] != 'L' && lastUs[1] != 'l')) return false;
    char* endp = nullptr;
    const unsigned long lvl = strtoul(lastUs + 2, &endp, 16);
    if (endp == lastUs + 2 || *endp != '\0' || lvl > 0xFFUL) return false;
    const char* rxUs = nullptr;
    for (const char* q = lastUs - 1; q >= name; q--) {
        if (*q == '_') { rxUs = q; break; }
    }
    if (!rxUs || rxUs == name) return false;
    char rxTok[8]{};
    const size_t rxLen = static_cast<size_t>(lastUs - (rxUs + 1));
    if (rxLen == 0U || rxLen >= sizeof(rxTok)) return false;
    memcpy(rxTok, rxUs + 1, rxLen);
    const unsigned long rx = strtoul(rxTok, &endp, 16);
    if (endp == rxTok || *endp != '\0' || rx > 0x7FFUL) return false;
    const size_t modLen = static_cast<size_t>(rxUs - name);
    if (modLen == 0U || modLen >= sizeof(e.module)) return false;
    memset(e.module, 0, sizeof(e.module));
    memcpy(e.module, name, modLen);
    e.rxId  = static_cast<uint16_t>(rx);
    e.level = static_cast<uint8_t>(lvl);
    return true;
}

// Walks the members of the "security_keys" object: "<NAME>": { "seed": "..", "key": ".." }
uint8_t parseSecurityKeys(const char* objStart, const char* objEnd, SecKeyEntryInt* out, uint8_t maxOut) {
    uint8_t count = 0U;
    const char* p = objStart;
    while (p && p < objEnd && count < maxOut) {
        p = skipWs(p);
        if (p >= objEnd) break;
        if (*p != '"') { p++; continue; }
        const char* ns = p + 1;
        const char* ne = ns;
        while (ne < objEnd && *ne != '"') ne++;
        if (ne >= objEnd) break;
        char name[32]{};
        const size_t nLen = static_cast<size_t>(ne - ns);
        memcpy(name, ns, (nLen < sizeof(name) - 1U) ? nLen : (sizeof(name) - 1U));
        p = skipWs(ne + 1);
        if (p >= objEnd || *p != ':') break;
        p = skipWs(p + 1);
        if (p >= objEnd) break;
        if (*p != '{') {   // tolerate a non-object value: skip to the next member
            while (p < objEnd && *p != ',') p++;
            continue;
        }
        const char* vs = p;
        const char* ve = nullptr;
        bool inStr = false;
        bool esc   = false;
        int  depth = 0;
        for (const char* q = vs; q < objEnd; q++) {
            const char ch = *q;
            if (inStr) {
                if (esc) esc = false;
                else if (ch == '\\') esc = true;
                else if (ch == '"') inStr = false;
                continue;
            }
            if (ch == '"') inStr = true;
            else if (ch == '{') depth++;
            else if (ch == '}' && --depth == 0) { ve = q; break; }
        }
        if (!ve) break;
        SecKeyEntryInt e{};
        if (parseSecKeyName(name, e)) {
            char seedTxt[40]{};
            char keyTxt[40]{};
            const char* vSeed = findJsonFieldValue(vs + 1, ve, "seed");
            const char* vKey  = findJsonFieldValue(vs + 1, ve, "key");
            if (vSeed) (void)parseJsonString(vSeed, ve, seedTxt, sizeof(seedTxt));
            if (vKey)  (void)parseJsonString(vKey, ve, keyTxt, sizeof(keyTxt));
            const int sl = parseHexBytes(seedTxt, e.seed, sizeof(e.seed));
            const int kl = parseHexBytes(keyTxt, e.key, sizeof(e.key));
            if (sl >= 0 && kl >= 0) {
                e.seedLen    = static_cast<uint8_t>(sl);
                e.keyLen     = static_cast<uint8_t>(kl);
                out[count++] = e;
            }
        }
        p = ve + 1;
    }
    return count;
}

} // namespace

void userSdConfigLoadOrCreate() {
    constexpr size_t kCfgBufCap = 4096U;
    char* buf = static_cast<char*>(heap_caps_calloc(1U, kCfgBufCap, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    if (!buf) buf = static_cast<char*>(heap_caps_calloc(1U, kCfgBufCap, MALLOC_CAP_8BIT));
    if (!buf) return;
    size_t readBytes = 0U;
    bool loadedFile  = false;

    {
        Spi2Guard guard(true);
        if (SD.cardType() == CARD_NONE) {
            heap_caps_free(buf);
            return;
        }
        if (!SD.exists(USER_SD_CONFIG_PATH)) {
            File wf = SD.open(USER_SD_CONFIG_PATH, FILE_WRITE);
            if (wf) {
                wf.write(reinterpret_cast<const uint8_t*>(kDefaultUserConfigJson),
                         sizeof(kDefaultUserConfigJson) - 1U);
                wf.flush();
                wf.close();
            }
        }
        File rf = SD.open(USER_SD_CONFIG_PATH, FILE_READ);
        if (rf && !rf.isDirectory()) {
            const size_t sz = static_cast<size_t>(rf.size());
            if (sz > 0U && sz < kCfgBufCap) {
                readBytes  = rf.read(reinterpret_cast<uint8_t*>(buf), sz);
                buf[readBytes] = '\0';
                loadedFile = (readBytes > 0U);
            }
        }
        if (rf) rf.close();
    }

    SidPage0UserConfig parsed{};
    parsed.enabled = false;
    strncpy(parsed.topFmt,    "DTE {DTE}  I:{IMPG} A:{AMPG}", sizeof(parsed.topFmt) - 1U);
    strncpy(parsed.midFmt,    "CLT {CLT}  {BAT}  {OUT}",      sizeof(parsed.midFmt) - 1U);
    parsed.botFmt[0] = '\0';
    strncpy(parsed.orangeFmt, "{DATE}",                       sizeof(parsed.orangeFmt) - 1U);

    if (loadedFile) {
        const char* objStart = nullptr;
        const char* objEnd   = nullptr;
        if (findJsonObjectSpan(buf, readBytes, "sid_page0", objStart, objEnd)) {
            const char* vEn = findJsonFieldValue(objStart, objEnd, "enabled");
            parsed.enabled = parseJsonBool(vEn, objEnd, true);

            const char* vTop = findJsonFieldValue(objStart, objEnd, "top_fmt");
            if (vTop) (void)parseJsonString(vTop, objEnd, parsed.topFmt, sizeof(parsed.topFmt));

            const char* vMid = findJsonFieldValue(objStart, objEnd, "mid_fmt");
            if (vMid) (void)parseJsonString(vMid, objEnd, parsed.midFmt, sizeof(parsed.midFmt));

            const char* vBot = findJsonFieldValue(objStart, objEnd, "bot_fmt");
            if (vBot) (void)parseJsonString(vBot, objEnd, parsed.botFmt, sizeof(parsed.botFmt));

            const char* vOrg = findJsonFieldValue(objStart, objEnd, "orange_fmt");
            if (vOrg) (void)parseJsonString(vOrg, objEnd, parsed.orangeFmt, sizeof(parsed.orangeFmt));
        }
    }

    StarterAeConfig ae = { false, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 8000UL };
    static SecKeyEntryInt keys[USER_SEC_KEYS_MAX];
    uint8_t keyCount = 0U;
    if (loadedFile) {
        const char* objStart = nullptr;
        const char* objEnd   = nullptr;
        if (findJsonObjectSpan(buf, readBytes, "starter_ae", objStart, objEnd)) {
            ae.enabled = parseJsonBool(findJsonFieldValue(objStart, objEnd, "enabled"), objEnd, false);
            (void)parseJsonByteValue(findJsonFieldValue(objStart, objEnd, "cpid"),     objEnd, ae.cpid);
            (void)parseJsonByteValue(findJsonFieldValue(objStart, objEnd, "mask_hi"),  objEnd, ae.maskHi);
            (void)parseJsonByteValue(findJsonFieldValue(objStart, objEnd, "mask_lo"),  objEnd, ae.maskLo);
            (void)parseJsonByteValue(findJsonFieldValue(objStart, objEnd, "state_hi"), objEnd, ae.stateHi);
            (void)parseJsonByteValue(findJsonFieldValue(objStart, objEnd, "state_lo"), objEnd, ae.stateLo);
            uint32_t mc = 8000UL;
            if (parseJsonU32Value(findJsonFieldValue(objStart, objEnd, "max_crank_ms"), objEnd, mc)) {
                ae.maxCrankMs = mc;
            }
        }
        if (findJsonObjectSpan(buf, readBytes, "security_keys", objStart, objEnd)) {
            keyCount = parseSecurityKeys(objStart, objEnd, keys, USER_SEC_KEYS_MAX);
        }
    }
    if (ae.maxCrankMs < 500UL)  ae.maxCrankMs = 500UL;
    if (ae.maxCrankMs > 8000UL) ae.maxCrankMs = 8000UL;   // hard safety ceiling

    taskENTER_CRITICAL(&g_cfgMux);
    g_sidPage0Cfg = parsed;
    g_starterAe   = ae;
    memcpy(g_secKeys, keys, sizeof(g_secKeys));
    g_secKeyCount = keyCount;
    g_cfgGen++;
    if (g_cfgGen == 0U) g_cfgGen = 1U;
    taskEXIT_CRITICAL(&g_cfgMux);
    heap_caps_free(buf);
}

void userSdConfigGetSidPage0(SidPage0UserConfig& out, uint32_t* outGen) {
    taskENTER_CRITICAL(&g_cfgMux);
    out = g_sidPage0Cfg;
    if (outGen) *outGen = g_cfgGen;
    taskEXIT_CRITICAL(&g_cfgMux);
}

void userSdConfigGetStarterAe(StarterAeConfig& out) {
    taskENTER_CRITICAL(&g_cfgMux);
    out = g_starterAe;
    taskEXIT_CRITICAL(&g_cfgMux);
}

uint8_t userSdConfigSecurityKeyCount() {
    taskENTER_CRITICAL(&g_cfgMux);
    const uint8_t n = g_secKeyCount;
    taskEXIT_CRITICAL(&g_cfgMux);
    return n;
}

uint8_t userSdConfigLookupSecurityKey(const char* module, uint16_t rxId, uint8_t level,
                                      const uint8_t* seed, size_t seedLen,
                                      uint8_t* keyOut, size_t keyCap, size_t& keyLenOut) {
    keyLenOut = 0U;
    if (!module || !module[0] || !keyOut || keyCap == 0U) return USER_SEC_NO_ENTRY;
    SecKeyEntryInt local[USER_SEC_KEYS_MAX];
    uint8_t n = 0U;
    taskENTER_CRITICAL(&g_cfgMux);
    n = g_secKeyCount;
    memcpy(local, g_secKeys, sizeof(local));
    taskEXIT_CRITICAL(&g_cfgMux);

    uint8_t result = USER_SEC_NO_ENTRY;
    // Pass 0: exact seed match. Pass 1: wildcard seed ("seed": "").
    for (uint8_t pass = 0U; pass < 2U; pass++) {
        for (uint8_t i = 0U; i < n; i++) {
            const SecKeyEntryInt& e = local[i];
            // Strict module + rx_id + level match: a T8 key can never be offered to a CIM (or vice versa)
            if (strcasecmp(e.module, module) != 0 || e.rxId != rxId || e.level != level) continue;
            if (result == USER_SEC_NO_ENTRY) result = USER_SEC_SEED_MISMATCH;
            const bool exact = (e.seedLen > 0U) && seed && (e.seedLen == seedLen) && (memcmp(e.seed, seed, seedLen) == 0);
            const bool wild  = (e.seedLen == 0U);
            if ((pass == 0U && !exact) || (pass == 1U && !wild)) continue;
            if (e.keyLen == 0U) {
                result = USER_SEC_KEY_EMPTY;
                continue;
            }
            if (e.keyLen > keyCap) continue;
            memcpy(keyOut, e.key, e.keyLen);
            keyLenOut = e.keyLen;
            return USER_SEC_MATCH;
        }
    }
    return result;
}

void userSdConfigFormatTokens(const char* fmt,
                              const VehicleStateSnapshot& st,
                              bool useImp,
                              bool clock24h,
                              char* out,
                              size_t outCap) {
    if (!out || outCap == 0U) return;
    out[0] = '\0';
    if (!fmt || fmt[0] == '\0') return;

    size_t idx = 0U;
    const char* p = fmt;
    while (*p && (idx + 1U) < outCap) {
        if (*p == '{') {
            const char* close = strchr(p + 1, '}');
            if (close && (close - (p + 1)) <= 12) {
                char tok[16]{};
                const size_t tLen = static_cast<size_t>(close - (p + 1));
                memcpy(tok, p + 1, tLen);
                tok[tLen] = '\0';

                char rep[32]{};
                bool known = true;

                if (strcmp(tok, "DTE") == 0) {
                    if (st.rangeMiles >= 0.0f) {
                        const float dte = useImp ? st.rangeMiles : (st.rangeMiles * 1.60934f);
                        snprintf(rep, sizeof(rep), "%.0f%s", dte, useImp ? "mi" : "km");
                    } else {
                        snprintf(rep, sizeof(rep), "---%s", useImp ? "mi" : "km");
                    }
                } else if (strcmp(tok, "IMPG") == 0) {
                    if (st.rpm == 0U || st.speedMph < 1.5f) {
                        snprintf(rep, sizeof(rep), useImp ? "0.0" : "0.0L");
                    } else if (st.instMpg > 0.05f) {
                        if (useImp) {
                            snprintf(rep, sizeof(rep), "%.1f", constrain(st.instMpg, 0.0f, 99.9f));
                        } else {
                            snprintf(rep, sizeof(rep), "%.1fL", constrain(235.214583f / st.instMpg, 0.0f, 99.9f));
                        }
                    } else {
                        snprintf(rep, sizeof(rep), "--.-");
                    }
                } else if (strcmp(tok, "AMPG") == 0) {
                    if (st.avgMpg > 0.1f) {
                        if (useImp) {
                            snprintf(rep, sizeof(rep), "%.1f", constrain(st.avgMpg, 0.0f, 99.9f));
                        } else {
                            snprintf(rep, sizeof(rep), "%.1fL", constrain(235.214583f / st.avgMpg, 0.0f, 99.9f));
                        }
                    } else {
                        snprintf(rep, sizeof(rep), "--.-");
                    }
                } else if (strcmp(tok, "SPD") == 0) {
                    const float spd = useImp ? st.speedMph : (static_cast<float>(st.speedKph10) * 0.1f);
                    snprintf(rep, sizeof(rep), "%.0f%s", spd, useImp ? "mph" : "kph");
                } else if (strcmp(tok, "RPM") == 0) {
                    snprintf(rep, sizeof(rep), "%u", static_cast<unsigned>(st.rpm));
                } else if (strcmp(tok, "BST") == 0) {
                    snprintf(rep, sizeof(rep), "%+.1fpsi", st.boostPsi);
                } else if (strcmp(tok, "CLT") == 0) {
                    if (st.coolantC > -60) {
                        snprintf(rep, sizeof(rep), "%d%c%c",
                                 useImp ? cToF(st.coolantC) : static_cast<int>(st.coolantC),
                                 '\xB0', useImp ? 'F' : 'C');
                    } else {
                        snprintf(rep, sizeof(rep), "--%c%c", '\xB0', useImp ? 'F' : 'C');
                    }
                } else if (strcmp(tok, "BAT") == 0) {
                    if (st.batteryMv > 1000U) {
                        snprintf(rep, sizeof(rep), "%.1fV", static_cast<float>(st.batteryMv) / 1000.0f);
                    } else {
                        snprintf(rep, sizeof(rep), "--.-V");
                    }
                } else if (strcmp(tok, "OUT") == 0) {
                    const bool hasOutPrefix = endsWithCi(out, idx, "OUT ") || endsWithCi(out, idx, "OUT:");
                    if (st.ambientC > -60) {
                        snprintf(rep, sizeof(rep), "%s%d%c%c",
                                 hasOutPrefix ? "" : "OUT ",
                                 useImp ? cToF(st.ambientC) : static_cast<int>(st.ambientC),
                                 '\xB0', useImp ? 'F' : 'C');
                    } else {
                        snprintf(rep, sizeof(rep), "%s--%c%c",
                                 hasOutPrefix ? "" : "OUT ",
                                 '\xB0', useImp ? 'F' : 'C');
                    }
                } else if (strcmp(tok, "FUEL") == 0) {
                    if (st.remFuelPct >= 0) {
                        snprintf(rep, sizeof(rep), "%d%%", constrain(static_cast<int>(st.remFuelPct), 0, 100));
                    } else {
                        snprintf(rep, sizeof(rep), "--%%");
                    }
                } else if (strcmp(tok, "TRIP") == 0) {
                    const float dist = useImp ? st.tripMiles : (st.tripMiles * 1.60934f);
                    snprintf(rep, sizeof(rep), "%.1f%s", dist, useImp ? "mi" : "km");
                } else if (strcmp(tok, "DATE") == 0) {
                    if (st.rtcYear >= 2020U && st.rtcMonth >= 1U && st.rtcMonth <= 12U &&
                        st.rtcDay >= 1U && st.rtcDay <= 31U) {
                        const uint8_t dow = calcDow(st.rtcYear, st.rtcMonth, st.rtcDay);
                        snprintf(rep, sizeof(rep), "%s %u %s",
                                 kSidWeekdays[dow],
                                 static_cast<unsigned>(st.rtcDay),
                                 kSidMonths[st.rtcMonth - 1U]);
                    } else {
                        snprintf(rep, sizeof(rep), "NO DATE");
                    }
                } else if (strcmp(tok, "CLK") == 0) {
                    if (st.rtcHour >= 0 && st.rtcMin >= 0) {
                        int h = st.rtcHour;
                        if (!clock24h) {
                            h %= 12;
                            if (h == 0) h = 12;
                            snprintf(rep, sizeof(rep), "%2d:%02d", h, static_cast<int>(st.rtcMin));
                        } else {
                            snprintf(rep, sizeof(rep), "%02d:%02d", h, static_cast<int>(st.rtcMin));
                        }
                    } else {
                        snprintf(rep, sizeof(rep), "--:--");
                    }
                } else {
                    known = false;
                }

                if (known) {
                    appendStr(out, outCap, idx, rep);
                    p = close + 1;
                    continue;
                }
            }
        }
        out[idx++] = *p++;
        out[idx]   = '\0';
    }
}
