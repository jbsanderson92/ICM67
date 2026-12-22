// =============================================================================
// wis/wis_mode.cpp - Standalone packed multi-model SAAB WIS 3.0 (classic GUI)
// =============================================================================
#include "wis_mode.h"

#include <SD.h>
#include <Preferences.h>
#include <LovyanGFX.hpp>
#include <esp_heap_caps.h>

#include "../user_config.h"
#include "../shared_state.h"
#include "../display_hw.h"
#include "../boot_handoff.h"
#include "../ui_theme.h"
#include "../icm2_ui.h"
#include "../games/game_boot.h"

namespace wis {
namespace {

using sa::kW;
using sa::kH;

// ---- Layout --------------------------------------------------------------------------------
constexpr int16_t kTop      = TOP_CROP_PIXELS;          // first visible row
constexpr int16_t kTitleY   = kTop;                     // navy title bar
constexpr int16_t kTitleH   = 32;
constexpr int16_t kToolY    = kTitleY + kTitleH;        // silver toolbar
constexpr int16_t kToolH    = 36;
constexpr int16_t kBodyY    = kToolY + kToolH;          // paper sheet
constexpr int16_t kSubBarH  = 32;                       // filter strip / reader bar
constexpr int16_t kFooterPad = 80;                      // bottom overscroll padding (bezel)
constexpr int     kMaxModels = 8;
constexpr int     kMaxYears  = 16;
constexpr int     kMaxCh     = 32;
constexpr int     kMaxResults = 80;

// ---- Palette (ICM2 matte dark theme by default; optional DAY white-paper workshop mode) -----
struct Palette {
    uint32_t paper, text, dim, head, headBand, warnBg, warnBar, dangerBg, dangerBar,
             specBg, rowLine, listBg, listAlt, badge, btnBg, btnText;
};
const Palette kDay = { 0xF7F8FAUL, 0x101418UL, 0x5A6470UL, 0x1A3FA8UL, 0xE5EAF2UL, 0xFFF3B0UL, 0xD89E00UL,
                       0xFFD9D6UL, 0xC8262BUL, 0xE2EDF8UL, 0xCBD0D6UL, 0xF7F8FAUL, 0xECEFF3UL, 0x1A3FA8UL,
                       0x1A3FA8UL, 0xFFFFFFUL };
UiThemePalette s_icmPal{};
Palette        s_nightPal{};

void syncWisIcmPalette() {
    UiThemeConfig cfg = makeStockSaabTheme();
    loadThemeNvs(cfg);
    computeThemePalette(cfg, s_icmPal);
    s_nightPal.paper     = s_icmPal.bg;
    s_nightPal.text      = s_icmPal.bright;
    s_nightPal.dim       = uiSubtleTextCol(s_icmPal);
    s_nightPal.head      = s_icmPal.primary;
    s_nightPal.headBand  = uiBlendRgb(0x0D1217UL, s_icmPal.panel, 110U);
    s_nightPal.warnBg    = 0x221706UL;
    s_nightPal.warnBar   = 0xD49A28UL;
    s_nightPal.dangerBg  = 0x260A0CUL;
    s_nightPal.dangerBar = 0xD83A3EUL;
    s_nightPal.specBg    = uiBlendRgb(0x0E141AUL, s_icmPal.primary, 32U);
    s_nightPal.rowLine   = s_icmPal.dim;
    s_nightPal.listBg    = s_icmPal.bg;
    s_nightPal.listAlt   = uiBlendRgb(s_icmPal.bg, s_icmPal.panel, 64U);
    s_nightPal.badge     = uiBlendRgb(0x10161CUL, s_icmPal.panel, 96U);
    s_nightPal.btnBg     = uiBlendRgb(0x12181FUL, s_icmPal.panel, 108U);
    s_nightPal.btnText   = s_icmPal.primary;
}

// ---- Data ----------------------------------------------------------------------------------
struct ModelInfo {
    char code[8];
    char name[28];
    char years[kMaxYears][6];
    uint8_t nYears;
    char defYear[6];
};
struct ChRow { char id[6]; char name[40]; uint16_t count; };
struct TocRow { const char* ch; const char* sub; const char* type; const char* doc; const char* title; uint16_t fig; };
struct DtcRow { const char* code; const char* doc; const char* year; const char* title; };
struct WidxEntry { char key[24]; uint32_t off; uint32_t len; };
struct ResItem { char title[72]; char sub[40]; char badge[12]; char doc[24]; char model[8]; char year[8]; };

enum Screen : uint8_t { SCR_HOME = 0, SCR_BROWSER, SCR_READER, SCR_VIEWER, SCR_SEARCH, SCR_DTC,
                        SCR_RESULTS, SCR_DROP_MODEL, SCR_DROP_YEAR };
enum ResKind : uint8_t { RES_DTC = 0, RES_STARS };

ModelInfo  s_models[kMaxModels];
int        s_nModels   = 0;
int        s_model     = 0;
char       s_year[6]   = "2006";
bool       s_night     = true;
const Palette* P       = &s_nightPal;

ChRow      s_ch[kMaxCh];
int        s_nCh       = 0;
char*      s_tocBuf    = nullptr;
TocRow*    s_toc       = nullptr;
int        s_nToc      = 0;
char*      s_dtcBuf    = nullptr;
DtcRow*    s_dtc       = nullptr;
int        s_nDtc      = 0;
uint8_t*   s_docsIdx   = nullptr;
uint32_t   s_nDocsIdx  = 0;
uint8_t*   s_imgsIdx   = nullptr;
uint32_t   s_nImgsIdx  = 0;

uint16_t*  s_list      = nullptr;   // browser rows (toc indices)
int        s_nList     = 0;
int        s_filter    = 0;
char       s_listTitle[48] = "";
char       s_curCh[6]  = "";
bool       s_listFromSearch = false;

ResItem*   s_res       = nullptr;   // DTC / STARS results
int        s_nRes      = 0;
ResKind    s_resKind   = RES_DTC;

Screen     s_scr       = SCR_HOME;
Screen     s_readerReturn = SCR_BROWSER;
[[maybe_unused]] int32_t    s_scroll    = 0;          // list scroll for the active list screen
int32_t    s_homeScroll = 0;
int32_t    s_browserScroll = 0;
int32_t    s_resScroll = 0;
int32_t    s_dropScroll = 0;
Screen     s_dropReturn = SCR_HOME;
char       s_input[32] = "";
Screen     s_inputMode = SCR_SEARCH;
char       s_toast[64] = "";
uint32_t   s_toastMs   = 0;

LGFX_Sprite* s_canvas  = nullptr;
bool       s_dirty     = true;

// Reader
char*      s_doc       = nullptr;
uint32_t   s_docLen    = 0;
char       s_docId[24] = "";
char       s_docTitle[72] = "";
int        s_zoom      = 1;          // 0 = 1x compact, 1 = 1.5x normal, 2 = 2x blow-up
int32_t    s_readScroll = 0;
int32_t    s_readTotal  = 0;

enum VKind : uint8_t { VK_TEXT = 0, VK_TITLE, VK_HEAD, VK_WARN, VK_DANGER, VK_SPEC, VK_STEP, VK_TABLE, VK_FIG, VK_GAP };
struct VLine { uint32_t off; int32_t y; uint16_t len; uint16_t h; uint16_t aux; uint16_t x; uint8_t kind; uint8_t flags; };
VLine*     s_vl        = nullptr;
uint32_t   s_nVl       = 0;
uint32_t   s_capVl     = 0;

// Viewer
LGFX_Sprite* s_img     = nullptr;
int32_t    s_imgW      = 0;
int32_t    s_imgH      = 0;
float      s_vcx       = 0.0f;
float      s_vcy       = 0.0f;
int        s_vzoom     = 0;          // 0 = FIT, 1..3 = 1x..3x
bool       s_vToolbar  = true;
bool       s_vInvert   = false;
char       s_figLabel[48] = "";

// ---- Small helpers --------------------------------------------------------------------------
const lgfx::IFont* baseFont(int z) {
    switch (z) { case 0: return &fonts::DejaVu12; case 2: return &fonts::DejaVu24; default: return &fonts::DejaVu18; }
}
const lgfx::IFont* titleFont(int z) {
    switch (z) { case 0: return &fonts::DejaVu18; case 2: return &fonts::DejaVu40; default: return &fonts::DejaVu24; }
}

void trimInPlace(char* s) {
    if (!s) return;
    size_t n = strlen(s);
    while (n > 0 && (s[n - 1] == ' ' || s[n - 1] == '\r' || s[n - 1] == '\n' || s[n - 1] == '\t')) s[--n] = '\0';
    size_t i = 0;
    while (s[i] == ' ') i++;
    if (i) memmove(s, s + i, n - i + 1);
}

bool ciContains(const char* hay, const char* needle) {
    if (!needle || !needle[0]) return true;
    if (!hay) return false;
    const size_t nl = strlen(needle);
    for (const char* h = hay; *h; h++) {
        if (strncasecmp(h, needle, nl) == 0) return true;
    }
    return false;
}

void copyStr(char* dst, size_t cap, const char* src) {
    if (!dst || cap == 0) return;
    if (!src) src = "";
    strncpy(dst, src, cap - 1);
    dst[cap - 1] = '\0';
}

void toast(const char* msg) {
    copyStr(s_toast, sizeof(s_toast), msg);
    s_toastMs = millis();
    s_dirty   = true;
}

// Loads a whole SD file into a NUL-terminated PSRAM buffer.
char* loadFile(const char* path, uint32_t& lenOut, uint32_t maxLen = 16UL * 1024UL * 1024UL) {
    lenOut = 0;
    Spi2Guard guard(true);
    File f = SD.open(path, FILE_READ);
    if (!f) return nullptr;
    const uint32_t sz = static_cast<uint32_t>(f.size());
    if (sz == 0 || sz > maxLen) { f.close(); return nullptr; }
    char* buf = static_cast<char*>(heap_caps_malloc(sz + 1U, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    if (!buf) { f.close(); return nullptr; }
    uint32_t got = 0;
    while (got < sz) {
        const int r = f.read(reinterpret_cast<uint8_t*>(buf) + got, (sz - got) > 32768U ? 32768U : (sz - got));
        if (r <= 0) break;
        got += static_cast<uint32_t>(r);
    }
    f.close();
    buf[got] = '\0';
    lenOut = got;
    return buf;
}

// Splits a TSV line in place. Returns field count.
int splitTabs(char* line, char** fields, int maxFields) {
    int n = 0;
    char* p = line;
    while (n < maxFields) {
        fields[n++] = p;
        char* t = strchr(p, '\t');
        if (!t) break;
        *t = '\0';
        p = t + 1;
    }
    for (int i = 0; i < n; i++) trimInPlace(fields[i]);
    return n;
}

// Iterates lines of a mutable buffer (NUL-terminates each line). Returns next pointer or nullptr.
char* nextLine(char*& cur) {
    if (!cur || !*cur) return nullptr;
    char* line = cur;
    char* nl = strchr(cur, '\n');
    if (nl) { *nl = '\0'; cur = nl + 1; } else { cur += strlen(cur); }
    const size_t n = strlen(line);
    if (n && line[n - 1] == '\r') line[n - 1] = '\0';
    return line;
}

const ModelInfo& curModel() { return s_models[s_model]; }

// ---- WIDX index ----------------------------------------------------------------------------
uint8_t* loadWidx(const char* path, uint32_t& countOut) {
    countOut = 0;
    uint32_t len = 0;
    char* buf = loadFile(path, len);
    if (!buf) return nullptr;
    if (len < 8U || memcmp(buf, "WIDX", 4) != 0) { heap_caps_free(buf); return nullptr; }
    uint32_t cnt = 0;
    memcpy(&cnt, buf + 4, 4);
    if (8U + cnt * sizeof(WidxEntry) > len) cnt = (len - 8U) / sizeof(WidxEntry);
    countOut = cnt;
    return reinterpret_cast<uint8_t*>(buf);
}

bool widxFind(const uint8_t* idx, uint32_t count, const char* keyIn, uint32_t& off, uint32_t& len) {
    if (!idx || count == 0 || !keyIn) return false;
    uint8_t key[24];
    memset(key, 0, sizeof(key));
    for (size_t i = 0; i < sizeof(key) && keyIn[i]; i++) key[i] = static_cast<uint8_t>(tolower(static_cast<unsigned char>(keyIn[i])));
    const WidxEntry* e = reinterpret_cast<const WidxEntry*>(idx + 8);
    int32_t lo = 0, hi = static_cast<int32_t>(count) - 1;
    while (lo <= hi) {
        const int32_t mid = (lo + hi) / 2;
        const int c = memcmp(e[mid].key, key, 24);
        if (c == 0) { off = e[mid].off; len = e[mid].len; return true; }
        if (c < 0) lo = mid + 1; else hi = mid - 1;
    }
    return false;
}

// ---- Model / year loading --------------------------------------------------------------------
void freeModelData() {
    if (s_tocBuf)  { heap_caps_free(s_tocBuf);  s_tocBuf = nullptr; }
    if (s_toc)     { heap_caps_free(s_toc);     s_toc = nullptr; }
    if (s_dtcBuf)  { heap_caps_free(s_dtcBuf);  s_dtcBuf = nullptr; }
    if (s_dtc)     { heap_caps_free(s_dtc);     s_dtc = nullptr; }
    if (s_docsIdx) { heap_caps_free(s_docsIdx); s_docsIdx = nullptr; }
    if (s_imgsIdx) { heap_caps_free(s_imgsIdx); s_imgsIdx = nullptr; }
    if (s_list)    { heap_caps_free(s_list);    s_list = nullptr; }
    s_nToc = s_nDtc = s_nList = s_nCh = 0;
    s_nDocsIdx = s_nImgsIdx = 0;
}

int countLines(const char* b) {
    int n = 1;
    for (; *b; b++) if (*b == '\n') n++;
    return n;
}

void loadModelYear(int modelIdx, const char* year) {
    freeModelData();
    s_model = modelIdx;
    copyStr(s_year, sizeof(s_year), year);
    const char* code = curModel().code;
    char path[64];
    uint32_t len = 0;

    snprintf(path, sizeof(path), "/wis/%s/ch_%s.tsv", code, s_year);
    char* chBuf = loadFile(path, len, 64U * 1024U);
    if (chBuf) {
        char* cur = chBuf;
        char* line;
        while ((line = nextLine(cur)) != nullptr && s_nCh < kMaxCh) {
            if (!line[0] || line[0] == '#') continue;
            char* f[3];
            const int n = splitTabs(line, f, 3);
            if (n < 2) continue;
            copyStr(s_ch[s_nCh].id, sizeof(s_ch[s_nCh].id), f[0]);
            copyStr(s_ch[s_nCh].name, sizeof(s_ch[s_nCh].name), f[1]);
            s_ch[s_nCh].count = (n >= 3) ? static_cast<uint16_t>(atoi(f[2])) : 0U;
            s_nCh++;
        }
        heap_caps_free(chBuf);
    }

    snprintf(path, sizeof(path), "/wis/%s/toc_%s.tsv", code, s_year);
    s_tocBuf = loadFile(path, len);
    if (s_tocBuf) {
        const int cap = countLines(s_tocBuf);
        s_toc  = static_cast<TocRow*>(heap_caps_calloc(cap, sizeof(TocRow), MALLOC_CAP_SPIRAM));
        s_list = static_cast<uint16_t*>(heap_caps_calloc(cap > 65535 ? 65535 : cap, sizeof(uint16_t), MALLOC_CAP_SPIRAM));
        char* cur = s_tocBuf;
        char* line;
        while (s_toc && (line = nextLine(cur)) != nullptr && s_nToc < cap && s_nToc < 65535) {
            if (!line[0] || line[0] == '#') continue;
            char* f[6];
            const int n = splitTabs(line, f, 6);
            if (n < 6) continue;
            TocRow& r = s_toc[s_nToc++];
            r.ch = f[0]; r.sub = f[1]; r.type = f[2]; r.fig = static_cast<uint16_t>(atoi(f[3]));
            r.doc = f[4]; r.title = f[5];
        }
    }

    snprintf(path, sizeof(path), "/wis/%s/dtc.tsv", code);
    s_dtcBuf = loadFile(path, len);
    if (s_dtcBuf) {
        const int cap = countLines(s_dtcBuf);
        s_dtc = static_cast<DtcRow*>(heap_caps_calloc(cap, sizeof(DtcRow), MALLOC_CAP_SPIRAM));
        char* cur = s_dtcBuf;
        char* line;
        while (s_dtc && (line = nextLine(cur)) != nullptr && s_nDtc < cap) {
            if (!line[0] || line[0] == '#') continue;
            char* f[4];
            const int n = splitTabs(line, f, 4);
            if (n < 2) continue;
            DtcRow& r = s_dtc[s_nDtc++];
            r.code = f[0]; r.doc = f[1]; r.year = (n >= 3) ? f[2] : ""; r.title = (n >= 4) ? f[3] : "";
        }
    }

    snprintf(path, sizeof(path), "/wis/%s/docs.idx", code);
    s_docsIdx = loadWidx(path, s_nDocsIdx);
    snprintf(path, sizeof(path), "/wis/%s/imgs.idx", code);
    s_imgsIdx = loadWidx(path, s_nImgsIdx);

    Preferences prefs;
    if (prefs.begin("icm2_wis", false)) {
        prefs.putString("model", code);
        prefs.putString("year", s_year);
        prefs.end();
    }
    s_homeScroll = s_browserScroll = 0;
}

bool loadModels() {
    uint32_t len = 0;
    char* buf = loadFile("/wis/models.tsv", len, 64U * 1024U);
    if (!buf) return false;
    s_nModels = 0;
    char* cur = buf;
    char* line;
    while ((line = nextLine(cur)) != nullptr && s_nModels < kMaxModels) {
        if (!line[0] || line[0] == '#') continue;
        char* f[4];
        const int n = splitTabs(line, f, 4);
        if (n < 3) continue;
        ModelInfo& m = s_models[s_nModels];
        memset(&m, 0, sizeof(m));
        copyStr(m.code, sizeof(m.code), f[0]);
        copyStr(m.name, sizeof(m.name), f[1]);
        char* y = f[2];
        while (y && *y && m.nYears < kMaxYears) {
            char* c = strchr(y, ',');
            if (c) *c = '\0';
            trimInPlace(y);
            if (y[0]) copyStr(m.years[m.nYears++], sizeof(m.years[0]), y);
            y = c ? c + 1 : nullptr;
        }
        copyStr(m.defYear, sizeof(m.defYear), (n >= 4 && f[3][0]) ? f[3] : (m.nYears ? m.years[m.nYears - 1] : ""));
        s_nModels++;
    }
    heap_caps_free(buf);
    return s_nModels > 0;
}

int findModel(const char* code) {
    for (int i = 0; i < s_nModels; i++) if (strcmp(s_models[i].code, code) == 0) return i;
    return -1;
}

bool modelHasYear(int mi, const char* y) {
    for (int i = 0; i < s_models[mi].nYears; i++) if (strcmp(s_models[mi].years[i], y) == 0) return true;
    return false;
}

const TocRow* findToc(const char* docId) {
    for (int i = 0; i < s_nToc; i++) if (strcasecmp(s_toc[i].doc, docId) == 0) return &s_toc[i];
    return nullptr;
}

// ---- Browser list ----------------------------------------------------------------------------
const char* const kFilterNames[] = { "ALL", "PROC", "FAULT", "WIRING", "SPECS", "DESC", "SERV" };
const char* const kFilterKeys[]  = { "", "PROC", "FAULT", "WIR", "SPEC", "DESC", "SERV" };
constexpr int kNumFilters = 7;

bool typeMatches(const char* type, int filter) {
    if (filter <= 0) return true;
    if (ciContains(type, kFilterKeys[filter])) return true;
    if (filter == 2 && (ciContains(type, "DIAG") || ciContains(type, "DTC"))) return true;
    if (filter == 4 && ciContains(type, "TECH")) return true;
    return false;
}

void rebuildList() {
    s_nList = 0;
    if (!s_list) return;
    if (s_listFromSearch) {
        for (int i = 0; i < s_nToc && s_nList < kMaxResults; i++) {
            if (!typeMatches(s_toc[i].type, s_filter)) continue;
            if (ciContains(s_toc[i].title, s_input) || ciContains(s_toc[i].sub, s_input) ||
                strcasecmp(s_toc[i].doc, s_input) == 0) {
                s_list[s_nList++] = static_cast<uint16_t>(i);
            }
        }
    } else {
        for (int i = 0; i < s_nToc && s_nList < 65535; i++) {
            if (strcmp(s_toc[i].ch, s_curCh) != 0) continue;
            if (!typeMatches(s_toc[i].type, s_filter)) continue;
            s_list[s_nList++] = static_cast<uint16_t>(i);
        }
    }
    s_browserScroll = 0;
}

// ---- Bookmarks -------------------------------------------------------------------------------
bool ensureRes() {
    if (!s_res) s_res = static_cast<ResItem*>(heap_caps_calloc(kMaxResults, sizeof(ResItem), MALLOC_CAP_SPIRAM));
    return s_res != nullptr;
}

void loadBookmarks() {
    s_nRes = 0;
    s_resKind = RES_STARS;
    if (!ensureRes()) return;
    uint32_t len = 0;
    char* buf = loadFile("/wis/bookmarks.txt", len, 256U * 1024U);
    if (!buf) return;
    char* cur = buf;
    char* line;
    while ((line = nextLine(cur)) != nullptr && s_nRes < kMaxResults) {
        if (!line[0] || line[0] == '#') continue;
        char* f[4];
        const int n = splitTabs(line, f, 4);
        if (n < 3) continue;
        ResItem& r = s_res[s_nRes++];
        memset(&r, 0, sizeof(r));
        copyStr(r.model, sizeof(r.model), f[0]);
        copyStr(r.year, sizeof(r.year), f[1]);
        copyStr(r.doc, sizeof(r.doc), f[2]);
        copyStr(r.title, sizeof(r.title), (n >= 4 && f[3][0]) ? f[3] : f[2]);
        snprintf(r.sub, sizeof(r.sub), "%s  %s  %s", f[0], f[1], f[2]);
    }
    heap_caps_free(buf);
}

[[maybe_unused]] bool isStarred(const char* model, const char* year, const char* doc) {
    uint32_t len = 0;
    char* buf = loadFile("/wis/bookmarks.txt", len, 256U * 1024U);
    if (!buf) return false;
    bool found = false;
    char* cur = buf;
    char* line;
    while (!found && (line = nextLine(cur)) != nullptr) {
        char* f[4];
        if (splitTabs(line, f, 4) >= 3 && strcmp(f[0], model) == 0 && strcmp(f[1], year) == 0 && strcasecmp(f[2], doc) == 0) found = true;
    }
    heap_caps_free(buf);
    return found;
}

// Toggles a bookmark; returns true when it is now starred.
bool toggleStar(const char* model, const char* year, const char* doc, const char* title) {
    uint32_t len = 0;
    char* buf = loadFile("/wis/bookmarks.txt", len, 256U * 1024U);
    String out;
    bool removed = false;
    if (buf) {
        char* cur = buf;
        char* line;
        while ((line = nextLine(cur)) != nullptr) {
            if (!line[0]) continue;
            String keep(line);
            char* f[4];
            if (splitTabs(line, f, 4) >= 3 && strcmp(f[0], model) == 0 && strcmp(f[1], year) == 0 && strcasecmp(f[2], doc) == 0) {
                removed = true;
                continue;
            }
            out += keep;
            out += '\n';
        }
        heap_caps_free(buf);
    }
    if (!removed) {
        out += model; out += '\t'; out += year; out += '\t'; out += doc; out += '\t'; out += title; out += '\n';
    }
    Spi2Guard guard(true);
    File f = SD.open("/wis/bookmarks.txt", FILE_WRITE);
    if (f) {
        f.print(out);
        f.flush();
        f.close();
    }
    return !removed;
}

// ---- Drawing primitives ----------------------------------------------------------------------
void present() {
    g_displayHw.pushSwappedRows(static_cast<const lgfx::swap565_t*>(s_canvas->getBuffer()), 0, kH);
    if (g_displayHw.isRevealPending()) {
        g_displayHw.revealAfterFirstFrame(icmHandoffTargetPwm(200U), 220U, true);
    }
}

void drawWisCaretH(lgfx::LovyanGFX& g, int cx, int cy, int dir, int halfH, uint32_t col, bool doubleWing = false) {
    const int s     = (dir < 0) ? -1 : 1;
    const int spanX = (halfH * 7) / 10 + 2;
    const int tipX  = cx + s * (doubleWing ? (spanX / 2 + 2) : (spanX / 2));
    const int tailX = tipX - s * spanX;
    g.drawWedgeLine(tipX, cy, tailX, cy - halfH, 1.9f, 1.1f, col);
    g.drawWedgeLine(tipX, cy, tailX, cy + halfH, 1.9f, 1.1f, col);
    if (doubleWing && halfH >= 5) {
        const int inHalfH = (halfH * 55) / 100;
        const int inTipX  = tipX - s * ((spanX * 55) / 100 + 2);
        const int inTailX = inTipX - s * ((spanX * 65) / 100);
        g.drawWedgeLine(inTipX, cy, inTailX, cy - inHalfH, 1.1f, 0.7f, col);
        g.drawWedgeLine(inTipX, cy, inTailX, cy + inHalfH, 1.1f, 0.7f, col);
    }
}

void drawWisCaretV(lgfx::LovyanGFX& g, int cx, int cy, int dir, int halfW, uint32_t col, bool doubleWing = true) {
    const int spanY = (halfW * 7) / 10 + 2;
    const int s     = (dir < 0) ? -1 : 1;
    const int tipY  = cy + s * (doubleWing ? (spanY / 2 + 1) : (spanY / 2));
    const int tailY = tipY - s * spanY;
    g.drawWedgeLine(cx, tipY, cx - halfW, tailY, 1.95f, 1.1f, col);
    g.drawWedgeLine(cx, tipY, cx + halfW, tailY, 1.95f, 1.1f, col);
    if (doubleWing && halfW >= 5) {
        const int inHalfW = (halfW * 52) / 100;
        const int inTipY  = tipY - s * ((spanY * 58) / 100 + 2);
        const int inTailY = inTipY - s * ((spanY * 65) / 100);
        g.drawWedgeLine(cx, inTipY, cx - inHalfW, inTailY, 1.1f, 0.7f, col);
        g.drawWedgeLine(cx, inTipY, cx + inHalfW, inTailY, 1.1f, 0.7f, col);
    }
}

void bevelButton(int16_t x, int16_t y, int16_t w, int16_t h, const char* label, bool active, bool accentText = false) {
    auto& g = *s_canvas;
    const uint32_t face = active ? s_icmPal.primary : uiBlendRgb(0x131920UL, s_icmPal.panel, 88U);
    const uint32_t rim  = active ? s_icmPal.bright
                                 : (accentText ? s_icmPal.primary : uiBlendRgb(0x2D3742UL, s_icmPal.line, 128U));
    const uint32_t fg   = active ? s_icmPal.onPrimary : (accentText ? s_icmPal.primary : s_icmPal.bright);
    g.fillRoundRect(x, y, w, h, 4, face);
    if (!active && w > 10 && h > 8) {
        g.drawFastHLine(x + 3, y + 1, w - 6, uiBlendRgb(face, s_icmPal.bright, 18U));
        g.drawFastHLine(x + 3, y + h - 2, w - 6, 0x06080AUL);
    }
    g.drawRoundRect(x, y, w, h, 4, rim);
    if (label && label[0]) {
        const lgfx::IFont* f24 = icm2UiFont24();
        g.setFont((h >= 34 && strlen(label) <= 5) ? f24 : static_cast<const lgfx::IFont*>(&fonts::Font2));
        g.setTextDatum(MC_DATUM);
        g.setTextColor(fg);
        g.drawString(label, x + w / 2, y + h / 2);
    }
}

void pill(int16_t x, int16_t y, int16_t w, int16_t h, const char* label, bool openDrop) {
    auto& g = *s_canvas;
    const uint32_t fill = openDrop ? s_icmPal.primary : uiBlendRgb(0x12181FUL, s_icmPal.panel, 96U);
    const uint32_t bd   = openDrop ? s_icmPal.bright  : s_icmPal.primary;
    const uint32_t fg   = openDrop ? s_icmPal.onPrimary : s_icmPal.bright;
    g.fillRoundRect(x, y, w, h, 5, fill);
    g.drawRoundRect(x, y, w, h, 5, bd);
    g.setClipRect(x + 6, y + 1, w - 24, h - 2);
    g.setFont(&fonts::Font2);
    g.setTextDatum(MC_DATUM);
    g.setTextColor(fg);
    g.drawString(label, x + (w - 16) / 2, y + h / 2);
    g.clearClipRect();
    drawWisCaretV(g, x + w - 12, y + h / 2, openDrop ? -1 : +1, 4, openDrop ? s_icmPal.onPrimary : s_icmPal.primary, false);
}

constexpr int16_t kPillModelX = 150, kPillModelW = 196, kPillYearX = 354, kPillYearW = 116;
constexpr int16_t kToolBtnW = 78;

void drawChrome() {
    auto& g = *s_canvas;
    const uint32_t hdrBg = uiBlendRgb(0x0B0F13UL, s_icmPal.panel, 132U);
    g.fillRect(0, 0, kW, kTitleY + kTitleH, hdrBg);
    g.drawFastHLine(0, kTitleY + kTitleH - 1, kW, s_icmPal.line);
    g.setFont(icm2UiFont24());
    g.setTextDatum(ML_DATUM);
    g.setTextColor(s_icmPal.primary);
    g.drawString("SAAB WIS", 10, kTitleY + kTitleH / 2);
    char lbl[40];
    if (s_nModels > 0) {
        snprintf(lbl, sizeof(lbl), "%s", curModel().name[0] ? curModel().name : curModel().code);
        pill(kPillModelX, kTitleY + 3, kPillModelW, kTitleH - 6, lbl, s_scr == SCR_DROP_MODEL);
        pill(kPillYearX, kTitleY + 3, kPillYearW, kTitleH - 6, s_year, s_scr == SCR_DROP_YEAR);
    }
    g.fillRect(0, kToolY, kW, kToolH, 0x0A0E12UL);
    g.drawFastHLine(0, kToolY + kToolH - 1, kW, s_icmPal.dim);
    const char* const names[6] = { "Home", "Search", "DTC", "Stars", s_night ? "Day" : "ICM", "Exit" };
    for (int i = 0; i < 6; i++) {
        const bool active = (i == 0 && s_scr == SCR_HOME) || (i == 1 && s_scr == SCR_SEARCH) ||
                            (i == 2 && s_scr == SCR_DTC) || (i == 3 && s_scr == SCR_RESULTS && s_resKind == RES_STARS);
        bevelButton(static_cast<int16_t>(3 + i * (kToolBtnW + 1)), kToolY + 3, kToolBtnW, kToolH - 6,
                    names[i], active, (i == 5));
    }
}

void drawToast() {
    if (!s_toast[0]) return;
    if (millis() - s_toastMs > 2200UL) { s_toast[0] = '\0'; return; }
    auto& g = *s_canvas;
    g.setFont(&fonts::Font2);
    const int w = g.textWidth(s_toast) + 32;
    const int tx = (kW - w) / 2;
    g.fillRoundRect(tx, kH - 96, w, 30, 6, uiBlendRgb(0x10151BUL, s_icmPal.panel, 110U));
    g.drawRoundRect(tx, kH - 96, w, 30, 6, s_icmPal.primary);
    g.setTextDatum(MC_DATUM);
    g.setTextColor(s_icmPal.bright);
    g.drawString(s_toast, kW / 2, kH - 81);
}

void drawScrollbar(int16_t y0, int16_t h, int32_t scroll, int32_t total) {
    if (total <= h || h <= 14) return;
    auto& g = *s_canvas;
    const int16_t sbX = kW - 8;
    const int16_t sbW = 6;
    const uint32_t trk = s_night ? s_icmPal.dim : 0xB8C0C8UL;
    const uint32_t thm = s_night ? s_icmPal.primary : 0x1A3FA8UL;
    g.drawRect(sbX, y0 + 2, sbW, h - 4, trk);
    const int16_t trackH = h - 8;
    const int16_t barH = static_cast<int16_t>(max<int32_t>(18, (static_cast<int32_t>(h) * trackH) / total));
    const int16_t by = static_cast<int16_t>(y0 + 4 + ((trackH - barH) * scroll) / max<int32_t>(1, total - h));
    g.fillRoundRect(sbX + 1, by, sbW - 2, barH, 1, thm);
}

int32_t clampScroll(int32_t s, int32_t total, int32_t viewH) {
    const int32_t maxS = max<int32_t>(0, total + kFooterPad - viewH);
    if (s < 0) return 0;
    return s > maxS ? maxS : s;
}

// ---- HOME ------------------------------------------------------------------------------------
constexpr int16_t kHomeRowH = 52;

void drawHome() {
    auto& g = *s_canvas;
    const int16_t y0 = kBodyY, h = kH - kBodyY;
    g.fillRect(0, y0, kW, h, P->paper);
    g.setClipRect(0, y0, kW, h);
    if (s_nCh == 0) {
        g.setFont(icm2UiFont24());
        g.setTextDatum(MC_DATUM);
        g.setTextColor(P->dim);
        char msg[64];
        snprintf(msg, sizeof(msg), "No /wis/%s/ch_%s.tsv on SD card", curModel().code, s_year);
        g.drawString(msg, kW / 2, y0 + 60);
    }
    const int rows = (s_nCh + 1) / 2;
    const uint32_t tileBg = s_night ? uiBlendRgb(0x10151BUL, s_icmPal.panel, 96U) : P->listAlt;
    const uint32_t tileBd = s_night ? s_icmPal.line : P->rowLine;
    const uint32_t idBg   = s_night ? uiBlendRgb(0x141C24UL, s_icmPal.primary, 42U) : P->btnBg;
    const uint32_t idFg   = s_night ? s_icmPal.primary : TFT_WHITE;
    for (int i = 0; i < s_nCh; i++) {
        const int col = i % 2, row = i / 2;
        const int16_t x = static_cast<int16_t>(6 + col * 234);
        const int32_t y = y0 + 6 + row * kHomeRowH - s_homeScroll;
        const int16_t tw = 228;
        const int16_t th = kHomeRowH - 6;
        if (y + kHomeRowH < y0 || y > kH) continue;
        g.fillRoundRect(x, y, tw, th, 5, tileBg);
        g.drawRoundRect(x, y, tw, th, 5, tileBd);
        g.fillRoundRect(x + 3, y + 3, 38, th - 6, 4, idBg);
        if (s_night) {
            g.drawRoundRect(x + 3, y + 3, 38, th - 6, 4, uiBlendRgb(s_icmPal.line, s_icmPal.primary, 96U));
        }
        g.setFont(icm2UiFont24());
        g.setTextDatum(MC_DATUM);
        g.setTextColor(idFg);
        g.drawString(s_ch[i].id, x + 22, y + th / 2);

        const int32_t cy0 = max<int32_t>(y + 2, y0);
        const int32_t cy1 = min<int32_t>(y + th - 2, kH);
        if (cy1 > cy0) {
            g.setClipRect(x + 46, cy0, tw - 60, cy1 - cy0);
            g.setFont(&fonts::Font2);
            g.setTextDatum(TL_DATUM);
            g.setTextColor(P->head);
            g.drawString(s_ch[i].name, x + 47, y + 6);
            char cnt[24];
            snprintf(cnt, sizeof(cnt), "%u docs", static_cast<unsigned>(s_ch[i].count));
            g.setTextColor(P->dim);
            g.drawString(cnt, x + 47, y + 25);
            g.setClipRect(0, y0, kW, h);
        }
        drawWisCaretH(g, x + tw - 9, y + th / 2, +1, 4, P->dim, false);
    }
    g.clearClipRect();
    drawScrollbar(y0, h, s_homeScroll, rows * kHomeRowH + 6 + kFooterPad);
}

// ---- BROWSER ---------------------------------------------------------------------------------
constexpr int16_t kListRowH = 50;

void drawFilterStrip(int16_t y) {
    auto& g = *s_canvas;
    g.fillRect(0, y, kW, kSubBarH, s_night ? 0x0C1014UL : 0xDDE1E5UL);
    g.drawFastHLine(0, y + kSubBarH - 1, kW, s_night ? s_icmPal.dim : 0xB8C0C8UL);
    const int16_t w = kW / kNumFilters;
    for (int i = 0; i < kNumFilters; i++) {
        const int16_t x = static_cast<int16_t>(i * w);
        const bool on = (i == s_filter);
        const uint32_t fill = on ? (s_night ? s_icmPal.primary : 0x1A3FA8UL)
                                 : (s_night ? uiBlendRgb(0x131920UL, s_icmPal.panel, 84U) : 0xF4F5F6UL);
        const uint32_t bd   = on ? (s_night ? s_icmPal.bright : 0x1A3FA8UL)
                                 : (s_night ? s_icmPal.line : 0x8A929AUL);
        const uint32_t fg   = on ? (s_night ? s_icmPal.onPrimary : TFT_WHITE)
                                 : (s_night ? s_icmPal.bright : 0x1A2430UL);
        g.fillRoundRect(x + 2, y + 3, w - 4, kSubBarH - 7, 4, fill);
        g.drawRoundRect(x + 2, y + 3, w - 4, kSubBarH - 7, 4, bd);
        g.setFont(&fonts::Font2);
        g.setTextDatum(MC_DATUM);
        g.setTextColor(fg);
        g.drawString(kFilterNames[i], x + w / 2, y + (kSubBarH - 1) / 2);
    }
}

void drawListRow(int32_t y, const char* title, const char* sub, const char* badge, bool alt, bool selected = false) {
    auto& g = *s_canvas;
    const int16_t rowW = kW - 12;
    if (s_night) {
        if (selected) {
            g.fillRoundRect(4, y + 1, rowW, kListRowH - 2, 4, s_icmPal.primary);
            drawWisCaretH(g, 16, y + kListRowH / 2, +1, 5, s_icmPal.onPrimary, false);
        } else {
            g.fillRect(0, y, kW - 10, kListRowH, P->paper);
            g.drawFastHLine(8, y + kListRowH - 1, rowW - 8, P->rowLine);
        }
    } else {
        g.fillRect(0, y, kW - 10, kListRowH, selected ? 0xD8E4F8UL : (alt ? P->listAlt : P->listBg));
        g.drawFastHLine(0, y + kListRowH - 1, kW - 10, P->rowLine);
    }

    const int16_t tx = (s_night && selected) ? 28 : 10;
    const int16_t rightLimit = (badge && badge[0]) ? 386 : (kW - 16);
    const int32_t cy0 = max<int32_t>(y, kBodyY);
    const int32_t cy1 = min<int32_t>(y + kListRowH, kH);
    if (cy1 > cy0 && rightLimit > tx + 10) {
        g.setClipRect(tx, cy0, rightLimit - tx, cy1 - cy0);
        g.setFont(&fonts::Font2);
        g.setTextDatum(TL_DATUM);
        g.setTextColor((s_night && selected) ? s_icmPal.onPrimary : (s_night ? s_icmPal.primary : P->text));
        g.drawString(title, tx, y + 7);
        g.setTextColor((s_night && selected) ? uiBlendRgb(s_icmPal.onPrimary, s_icmPal.bg, 45U) : P->dim);
        g.drawString(sub, tx, y + 27);
        g.setClipRect(0, kBodyY, kW, kH - kBodyY);
    }

    if (badge && badge[0]) {
        const uint32_t bf = s_night ? (selected ? 0x0E1318UL : P->badge) : P->badge;
        const uint32_t bb = s_night ? (selected ? 0x050709UL : s_icmPal.primary) : P->badge;
        const uint32_t bt = s_night ? s_icmPal.primary : TFT_WHITE;
        g.fillRoundRect(392, y + 13, 74, 23, 4, bf);
        g.drawRoundRect(392, y + 13, 74, 23, 4, bb);
        g.setFont(&fonts::Font2);
        g.setTextDatum(MC_DATUM);
        g.setTextColor(bt);
        g.drawString(badge, 429, y + 24);
    }
}

void drawBrowser() {
    auto& g = *s_canvas;
    const int16_t stripY = kBodyY;
    const int16_t y0 = kBodyY + kSubBarH, h = kH - y0;
    drawFilterStrip(stripY);
    g.fillRect(0, y0, kW, h, P->paper);
    g.setClipRect(0, y0, kW, h);
    // section caption row
    g.fillRect(0, y0 - s_browserScroll, kW - 6, 24, P->headBand);
    g.setFont(&fonts::DejaVu12);
    g.setTextDatum(ML_DATUM);
    g.setTextColor(P->head);
    char cap[80];
    snprintf(cap, sizeof(cap), "%s  (%d)", s_listTitle, s_nList);
    g.drawString(cap, 8, y0 + 12 - s_browserScroll);
    for (int i = 0; i < s_nList; i++) {
        const int32_t y = y0 + 24 + i * kListRowH - s_browserScroll;
        if (y + kListRowH < y0) continue;
        if (y > kH) break;
        const TocRow& r = s_toc[s_list[i]];
        char sub[64], badge[12] = "";
        snprintf(sub, sizeof(sub), "%s  |  %s", r.sub, r.type);
        if (r.fig > 0) snprintf(badge, sizeof(badge), "FIG %u", static_cast<unsigned>(r.fig));
        drawListRow(y, r.title, sub, badge, (i & 1) != 0);
    }
    if (s_nList == 0) {
        g.setTextDatum(MC_DATUM);
        g.setTextColor(P->dim);
        g.drawString("No documents for this filter", kW / 2, y0 + 70);
    }
    g.clearClipRect();
    drawScrollbar(y0, h, s_browserScroll, 24 + s_nList * kListRowH + kFooterPad);
}

// ---- RESULTS (DTC / STARS) --------------------------------------------------------------------
void drawResults() {
    auto& g = *s_canvas;
    const int16_t y0 = kBodyY, h = kH - y0;
    g.fillRect(0, y0, kW, h, P->paper);
    g.setClipRect(0, y0, kW, h);
    g.fillRect(0, y0 - s_resScroll, kW - 6, 24, P->headBand);
    g.setFont(&fonts::DejaVu12);
    g.setTextDatum(ML_DATUM);
    g.setTextColor(P->head);
    char cap[80];
    if (s_resKind == RES_STARS) snprintf(cap, sizeof(cap), "BOOKMARKS  (%d)", s_nRes);
    else snprintf(cap, sizeof(cap), "DTC \"%s\"  -  %s  (%d)", s_input, curModel().code, s_nRes);
    g.drawString(cap, 8, y0 + 12 - s_resScroll);
    for (int i = 0; i < s_nRes; i++) {
        const int32_t y = y0 + 24 + i * kListRowH - s_resScroll;
        if (y + kListRowH < y0) continue;
        if (y > kH) break;
        drawListRow(y, s_res[i].title, s_res[i].sub, s_res[i].badge, (i & 1) != 0);
    }
    if (s_nRes == 0) {
        g.setTextDatum(MC_DATUM);
        g.setTextColor(P->dim);
        g.drawString(s_resKind == RES_STARS ? "No bookmarks yet - tap STAR in a document" : "No matching DTC", kW / 2, y0 + 70);
    }
    g.clearClipRect();
    drawScrollbar(y0, h, s_resScroll, 24 + s_nRes * kListRowH + kFooterPad);
}

// ---- DROPDOWN (model / year) -----------------------------------------------------------------
int dropCount() { return (s_scr == SCR_DROP_MODEL) ? s_nModels : curModel().nYears; }

void drawDropdown() {
    auto& g = *s_canvas;
    const int16_t y0 = kBodyY, h = kH - y0;
    g.fillRect(0, y0, kW, h, P->paper);
    g.setClipRect(0, y0, kW, h);
    const int n = dropCount();
    for (int i = 0; i < n; i++) {
        const int32_t y = y0 + i * kListRowH - s_dropScroll;
        if (y + kListRowH < y0) continue;
        if (y > kH) break;
        char t[48], sub[48];
        bool sel;
        if (s_scr == SCR_DROP_MODEL) {
            snprintf(t, sizeof(t), "%s", s_models[i].name);
            snprintf(sub, sizeof(sub), "Model %.16s  -  %u model years", s_models[i].code, static_cast<unsigned>(s_models[i].nYears));
            sel = (i == s_model);
        } else {
            snprintf(t, sizeof(t), "Model year %s", curModel().years[i]);
            snprintf(sub, sizeof(sub), "%s", curModel().name);
            sel = strcmp(curModel().years[i], s_year) == 0;
        }
        drawListRow(y, t, sub, sel ? "ACTIVE" : "", (i & 1) != 0, sel);
    }
    g.clearClipRect();
    drawScrollbar(y0, h, s_dropScroll, n * kListRowH + kFooterPad);
}

// ---- SEARCH / DTC keyboard ---------------------------------------------------------------------
const char* const kKeyRows[4] = { "1234567890", "QWERTYUIOP", "ASDFGHJKL-", "ZXCVBNM.,/" };
constexpr int16_t kKbY = kBodyY + 34;
constexpr int16_t kKeyH = 40;

void drawKeyboard() {
    auto& g = *s_canvas;
    const int16_t y0 = kBodyY;
    g.fillRect(0, y0, kW, kH - y0, P->paper);
    g.fillRoundRect(6, y0 + 3, kW - 12, 28, 5, s_night ? 0x080B0EUL : TFT_WHITE);
    g.drawRoundRect(6, y0 + 3, kW - 12, 28, 5, s_night ? s_icmPal.primary : 0x5A6470UL);
    g.setFont(icm2UiFont24());
    g.setTextDatum(ML_DATUM);
    g.setTextColor(s_night ? s_icmPal.bright : P->text);
    char shown[48];
    snprintf(shown, sizeof(shown), "%s%s_", s_inputMode == SCR_DTC ? "DTC: " : "FIND: ", s_input);
    g.drawString(shown, 12, y0 + 17);
    for (int r = 0; r < 4; r++) {
        const char* row = kKeyRows[r];
        const int n = static_cast<int>(strlen(row));
        const int16_t kw = kW / 10;
        for (int i = 0; i < n; i++) {
            char k[2] = { row[i], 0 };
            bevelButton(static_cast<int16_t>(i * kw + 2), static_cast<int16_t>(kKbY + r * kKeyH + 2), kw - 4, kKeyH - 4, k, false);
        }
    }
    const int16_t y = kKbY + 4 * kKeyH;
    bevelButton(2, y + 2, 92, kKeyH - 4, "Clear", false);
    bevelButton(98, y + 2, 188, kKeyH - 4, "Space", false);
    bevelButton(290, y + 2, 92, kKeyH - 4, "Del", false);
    bevelButton(386, y + 2, 92, kKeyH - 4, "Go", true);
}

// ---- READER layout ---------------------------------------------------------------------------
constexpr int16_t kReaderY = kBodyY + kSubBarH;
constexpr int16_t kFigBtnH = 40;

bool growVl() {
    const uint32_t ncap = s_capVl ? s_capVl * 2U : 1024U;
    VLine* n = static_cast<VLine*>(heap_caps_realloc(s_vl, ncap * sizeof(VLine), MALLOC_CAP_SPIRAM));
    if (!n) return false;
    s_vl = n;
    s_capVl = ncap;
    return true;
}

bool pushVl(const VLine& v) {
    if (s_nVl >= s_capVl && !growVl()) return false;
    s_vl[s_nVl++] = v;
    return true;
}

int measure(const char* p, uint32_t n) {
    char tmp[256];
    if (n >= sizeof(tmp)) return 100000;
    memcpy(tmp, p, n);
    tmp[n] = '\0';
    return s_canvas->textWidth(tmp);
}

// Word-wraps [p, p+n) at width w, pushing visual lines starting at y. Returns new y.
int32_t wrapPara(uint32_t off, uint32_t n, int16_t x, int16_t w, uint8_t kind, uint16_t aux, int16_t lineH, int32_t y) {
    const char* base = s_doc + off;
    uint32_t pos = 0;
    bool first = true;
    const uint32_t startIdx = s_nVl;
    if (n == 0) {
        VLine v{ off, y, 0, static_cast<uint16_t>(lineH), aux, static_cast<uint16_t>(x), kind, 1U };
        pushVl(v);
        return y + lineH;
    }
    while (pos < n) {
        while (pos < n && base[pos] == ' ') pos++;
        if (pos >= n) break;
        uint32_t lastFit = pos;
        uint32_t i = pos;
        while (i <= n) {
            uint32_t j = i;
            while (j < n && base[j] != ' ') j++;
            if (measure(base + pos, j - pos) <= w) {
                lastFit = j;
                if (j >= n) break;
                i = j + 1;
            } else {
                break;
            }
        }
        if (lastFit == pos) {   // single over-long word: hard break (UTF-8 safe)
            uint32_t j = pos + 1;
            while (j < n && measure(base + pos, j - pos + 1) <= w) j++;
            while (j < n && (static_cast<uint8_t>(base[j]) & 0xC0U) == 0x80U) j++;
            lastFit = j;
        }
        VLine v{ off + pos, y, static_cast<uint16_t>(lastFit - pos), static_cast<uint16_t>(lineH), aux,
                 static_cast<uint16_t>(x), kind, static_cast<uint8_t>(first ? 1U : 0U) };
        if (!pushVl(v)) break;
        first = false;
        y += lineH;
        pos = lastFit;
    }
    if (s_nVl > startIdx) s_vl[s_nVl - 1].flags |= 2U;   // last line of paragraph
    return y;
}

void layoutDoc() {
    s_nVl = 0;
    if (!s_doc) { s_readTotal = 0; return; }
    auto& g = *s_canvas;
    const int16_t fullW = kW - 16;
    int32_t y = 8;
    uint16_t step = 0;
    uint32_t pos = 0;
    while (pos < s_docLen) {
        uint32_t e = pos;
        while (e < s_docLen && s_doc[e] != '\n') e++;
        uint32_t len = e - pos;
        if (len && s_doc[pos + len - 1] == '\r') len--;
        const char* L = s_doc + pos;
        g.setFont(baseFont(s_zoom));
        const int16_t bh = static_cast<int16_t>(g.fontHeight() + 4);
        if (len == 0) {
            y += bh / 2;
        } else if (len >= 2 && L[0] == '#' && L[1] == ' ') {
            g.setFont(titleFont(s_zoom));
            y = wrapPara(pos + 2, len - 2, 8, fullW - 8, VK_TITLE, 0, static_cast<int16_t>(g.fontHeight() + 6), y) + 8;
            step = 0;
        } else if (len >= 3 && L[0] == '#' && L[1] == '#' && L[2] == ' ') {
            y += 4;
            y = wrapPara(pos + 3, len - 3, 10, fullW - 12, VK_HEAD, 0, static_cast<int16_t>(bh + 4), y) + 4;
            step = 0;
        } else if (len >= 2 && L[0] == '!' && L[1] == ' ') {
            const bool danger = (len >= 9 && (strncasecmp(L + 2, "WARNING", 7) == 0 || strncasecmp(L + 2, "DANGER", 6) == 0));
            y += 3;
            y = wrapPara(pos + 2, len - 2, 22, fullW - 30, danger ? VK_DANGER : VK_WARN, 0, static_cast<int16_t>(bh + 2), y) + 6;
        } else if (len >= 2 && L[0] == 'T' && L[1] == ' ') {
            y = wrapPara(pos + 2, len - 2, 16, fullW - 22, VK_SPEC, 0, static_cast<int16_t>(bh + 4), y) + 2;
        } else if (len >= 2 && L[0] == '-' && L[1] == ' ') {
            step++;
            const int16_t ind = static_cast<int16_t>(s_zoom == 0 ? 30 : (s_zoom == 1 ? 40 : 52));
            y = wrapPara(pos + 2, len - 2, ind, fullW - ind - 4, VK_STEP, step, bh, y) + 3;
        } else if (len >= 2 && L[0] == '|' ) {
            VLine v{ pos + 1, y, static_cast<uint16_t>(len - 1), static_cast<uint16_t>(bh + 4), 0, 8, VK_TABLE, 3U };
            pushVl(v);
            y += bh + 4;
        } else if (len > 6 && strncmp(L, "[FIG:", 5) == 0) {
            const char* bar = static_cast<const char*>(memchr(L, '|', len));
            const char* end = static_cast<const char*>(memchr(L, ']', len));
            if (!end) end = L + len;
            const uint32_t keyOff = pos + 5;
            uint32_t keyLen, lblLen;
            if (bar && bar < end) { keyLen = static_cast<uint32_t>(bar - (L + 5)); lblLen = static_cast<uint32_t>(end - bar - 1); }
            else { keyLen = static_cast<uint32_t>(end - (L + 5)); lblLen = 0; }
            y += 4;
            VLine v{ keyOff, y, static_cast<uint16_t>(keyLen), static_cast<uint16_t>(kFigBtnH), static_cast<uint16_t>(lblLen), 8, VK_FIG, 3U };
            pushVl(v);
            y += kFigBtnH + 6;
        } else {
            y = wrapPara(pos, len, 10, fullW - 12, VK_TEXT, 0, bh, y) + 2;
        }
        pos = e + 1;
    }
    s_readTotal = y + 8;
}

void drawVlText(const VLine& v, int32_t sy) {
    auto& g = *s_canvas;
    char tmp[260];
    const uint32_t n = v.len < 255U ? v.len : 255U;
    memcpy(tmp, s_doc + v.off, n);
    tmp[n] = '\0';
    g.drawString(tmp, v.x, sy + 2);
}

void drawReaderBar() {
    auto& g = *s_canvas;
    const char* const names[6] = { "Back", "Star", "A-", "A+", "", "" };
    g.fillRect(0, kBodyY, kW, kSubBarH, 0x0C1014UL);
    g.drawFastHLine(0, kBodyY + kSubBarH - 1, kW, s_icmPal.dim);
    for (int i = 0; i < 6; i++) {
        const int16_t bx = static_cast<int16_t>(1 + i * 80);
        const int16_t by = kBodyY + 2;
        const int16_t bw = 78;
        const int16_t bh = kSubBarH - 5;
        bevelButton(bx, by, bw, bh, names[i], false, (i == 0));
        if (i == 0) {
            drawWisCaretH(g, bx + 12, by + bh / 2, -1, 4, s_icmPal.primary, false);
        } else if (i == 4) {
            drawWisCaretV(g, bx + bw / 2, by + bh / 2, -1, 6, s_icmPal.primary, true);
        } else if (i == 5) {
            drawWisCaretV(g, bx + bw / 2, by + bh / 2, +1, 6, s_icmPal.primary, true);
        }
    }
}

void drawReader() {
    auto& g = *s_canvas;
    drawReaderBar();
    const int16_t y0 = kReaderY, h = kH - y0;
    g.fillRect(0, y0, kW, h, P->paper);
    g.setClipRect(0, y0, kW - 6, h);
    if (!s_doc) {
        g.setFont(&fonts::FreeSans9pt7b);
        g.setTextDatum(MC_DATUM);
        g.setTextColor(P->dim);
        char msg[64];
        snprintf(msg, sizeof(msg), "Document %s not found in docs.dat", s_docId);
        g.drawString(msg, kW / 2, y0 + 60);
    }
    for (uint32_t i = 0; i < s_nVl; i++) {
        const VLine& v = s_vl[i];
        const int32_t sy = y0 + v.y - s_readScroll;
        if (sy + v.h < y0) continue;
        if (sy > kH) break;
        g.setTextDatum(TL_DATUM);
        g.setFont(baseFont(s_zoom));
        switch (v.kind) {
            case VK_TITLE:
                g.setFont(titleFont(s_zoom));
                g.setTextColor(P->head);
                drawVlText(v, sy);
                if (v.flags & 2U) g.drawFastHLine(8, sy + v.h + 2, kW - 30, P->head);
                break;
            case VK_HEAD:
                g.fillRect(4, sy, kW - 14, v.h, P->headBand);
                g.setTextColor(P->head);
                drawVlText(v, sy + 1);
                drawVlText(VLine{ v.off, v.y, v.len, v.h, v.aux, static_cast<uint16_t>(v.x + 1), v.kind, v.flags }, sy + 1);
                break;
            case VK_WARN:
            case VK_DANGER: {
                const bool d = (v.kind == VK_DANGER);
                g.fillRect(6, sy - ((v.flags & 1U) ? 3 : 0), kW - 18, v.h + ((v.flags & 1U) ? 3 : 0) + ((v.flags & 2U) ? 4 : 0),
                           d ? P->dangerBg : P->warnBg);
                g.fillRect(6, sy - ((v.flags & 1U) ? 3 : 0), 8, v.h + ((v.flags & 1U) ? 3 : 0) + ((v.flags & 2U) ? 4 : 0),
                           d ? P->dangerBar : P->warnBar);
                g.setTextColor(P->text);
                drawVlText(v, sy);
                break;
            }
            case VK_SPEC:
                g.fillRect(6, sy, kW - 18, v.h, P->specBg);
                g.fillRect(6, sy, 4, v.h, P->head);
                g.setTextColor(P->text);
                drawVlText(v, sy + 1);
                break;
            case VK_STEP:
                g.setTextColor(P->text);
                if (v.flags & 1U) {
                    char num[8];
                    snprintf(num, sizeof(num), "%u.", static_cast<unsigned>(v.aux));
                    g.setTextColor(P->head);
                    g.drawString(num, 8, sy + 2);
                    g.setTextColor(P->text);
                }
                drawVlText(v, sy);
                break;
            case VK_TABLE: {
                char row[260];
                const uint32_t n = v.len < 255U ? v.len : 255U;
                memcpy(row, s_doc + v.off, n);
                row[n] = '\0';
                int cols = 1;
                for (uint32_t k = 0; k < n; k++) if (row[k] == '|') cols++;
                if (n && row[n - 1] == '|') { row[n - 1] = '\0'; cols--; }
                if (cols < 1) cols = 1;
                const int16_t cw = static_cast<int16_t>((kW - 20) / cols);
                g.drawRect(8, sy, kW - 20, v.h + 1, P->rowLine);
                char* c = row;
                for (int k = 0; k < cols && c; k++) {
                    char* nx = strchr(c, '|');
                    if (nx) *nx = '\0';
                    trimInPlace(c);
                    if (k) g.drawFastVLine(8 + k * cw, sy, v.h + 1, P->rowLine);
                    g.setClipRect(8 + k * cw + 3, max<int32_t>(sy, y0), cw - 6, v.h);
                    g.setTextColor(P->text);
                    g.drawString(c, 8 + k * cw + 4, sy + 3);
                    g.setClipRect(0, y0, kW - 6, h);
                    c = nx ? nx + 1 : nullptr;
                }
                break;
            }
            case VK_FIG: {
                char lbl[64], key[32];
                const uint32_t kl = v.len < 31U ? v.len : 31U;
                memcpy(key, s_doc + v.off, kl); key[kl] = '\0';
                const uint32_t ll = v.aux < 40U ? v.aux : 40U;
                char lab[44];
                memcpy(lab, s_doc + v.off + v.len + 1, ll); lab[ll] = '\0';
                snprintf(lbl, sizeof(lbl), "View Diagram: %s", ll ? lab : key);
                g.fillRoundRect(8, sy, kW - 22, v.h, 5, P->btnBg);
                g.drawRoundRect(8, sy, kW - 22, v.h, 5, s_night ? s_icmPal.primary : 0x6F95CFUL);
                g.setFont(&fonts::Font2);
                g.setTextDatum(MC_DATUM);
                g.setTextColor(P->btnText);
                g.drawString(lbl, (kW - 14) / 2, sy + v.h / 2);
                break;
            }
            default:
                g.setTextColor(P->text);
                drawVlText(v, sy);
                break;
        }
    }
    g.clearClipRect();
    drawScrollbar(y0, h, s_readScroll, s_readTotal + kFooterPad);
}

void openDoc(const char* docId, Screen returnTo) {
    if (s_doc) { heap_caps_free(s_doc); s_doc = nullptr; }
    s_docLen = 0;
    copyStr(s_docId, sizeof(s_docId), docId);
    const TocRow* tr = findToc(docId);
    copyStr(s_docTitle, sizeof(s_docTitle), tr ? tr->title : docId);
    uint32_t off = 0, len = 0;
    if (widxFind(s_docsIdx, s_nDocsIdx, docId, off, len) && len > 0 && len < 8UL * 1024UL * 1024UL) {
        char path[48];
        snprintf(path, sizeof(path), "/wis/%s/docs.dat", curModel().code);
        Spi2Guard guard(true);
        File f = SD.open(path, FILE_READ);
        if (f && f.seek(off)) {
            s_doc = static_cast<char*>(heap_caps_malloc(len + 1U, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
            if (s_doc) {
                uint32_t got = 0;
                while (got < len) {
                    const int r = f.read(reinterpret_cast<uint8_t*>(s_doc) + got, (len - got) > 32768U ? 32768U : (len - got));
                    if (r <= 0) break;
                    got += static_cast<uint32_t>(r);
                }
                s_doc[got] = '\0';
                s_docLen = got;
            }
        }
        if (f) f.close();
    }
    if (s_doc && !tr) {   // title from the "# " banner
        const char* t = strstr(s_doc, "# ");
        if (t == s_doc) {
            const char* e = strchr(t, '\n');
            const size_t n = e ? static_cast<size_t>(e - t - 2) : strlen(t + 2);
            char tmp[72];
            const size_t c = n < sizeof(tmp) - 1 ? n : sizeof(tmp) - 1;
            memcpy(tmp, t + 2, c); tmp[c] = '\0';
            trimInPlace(tmp);
            copyStr(s_docTitle, sizeof(s_docTitle), tmp);
        }
    }
    s_readScroll   = 0;
    s_readerReturn = returnTo;
    s_scr          = SCR_READER;
    layoutDoc();
    s_dirty = true;
}

// ---- VIEWER ----------------------------------------------------------------------------------
bool jpegSize(const uint8_t* b, uint32_t n, int32_t& w, int32_t& h) {
    if (n < 4 || b[0] != 0xFF || b[1] != 0xD8) return false;
    uint32_t i = 2;
    while (i + 9 < n) {
        if (b[i] != 0xFF) { i++; continue; }
        const uint8_t m = b[i + 1];
        if (m == 0xD8 || m == 0x01 || m == 0xFF || (m >= 0xD0 && m <= 0xD7)) { i += (m == 0xFF) ? 1 : 2; continue; }
        const uint32_t seg = (static_cast<uint32_t>(b[i + 2]) << 8) | b[i + 3];
        if (m >= 0xC0 && m <= 0xC3) {
            h = (static_cast<int32_t>(b[i + 5]) << 8) | b[i + 6];
            w = (static_cast<int32_t>(b[i + 7]) << 8) | b[i + 8];
            return w > 0 && h > 0;
        }
        i += 2 + seg;
    }
    return false;
}

void closeViewer() {
    if (s_img) { s_img->deleteSprite(); delete s_img; s_img = nullptr; }
    if (s_vInvert) { Spi2Guard guard(false); sa::tft().invertDisplay(false); s_vInvert = false; }
    s_scr = SCR_READER;
    s_dirty = true;
}

float fitScale() {
    if (s_imgW <= 0 || s_imgH <= 0) return 1.0f;
    const float sx = static_cast<float>(kW) / s_imgW;
    const float sy = static_cast<float>(kH - kTop) / s_imgH;
    return sx < sy ? sx : sy;
}

float viewScale() { return s_vzoom == 0 ? fitScale() : static_cast<float>(s_vzoom); }

void clampView() {
    if (s_vcx < 0) s_vcx = 0;
    if (s_vcy < 0) s_vcy = 0;
    if (s_vcx > s_imgW) s_vcx = static_cast<float>(s_imgW);
    if (s_vcy > s_imgH) s_vcy = static_cast<float>(s_imgH);
    if (s_vzoom == 0) { s_vcx = s_imgW / 2.0f; s_vcy = s_imgH / 2.0f; }
}

constexpr int16_t kVCy = (kH + TOP_CROP_PIXELS) / 2;
constexpr int16_t kVBarY = kH - 54;

void openFig(uint32_t keyOff, uint16_t keyLen, uint16_t lblLen) {
    char key[32];
    const uint32_t kl = keyLen < 31U ? keyLen : 31U;
    memcpy(key, s_doc + keyOff, kl); key[kl] = '\0';
    const uint32_t ll = lblLen < sizeof(s_figLabel) - 1 ? lblLen : sizeof(s_figLabel) - 1;
    memcpy(s_figLabel, s_doc + keyOff + keyLen + 1, ll); s_figLabel[ll] = '\0';
    if (!ll) copyStr(s_figLabel, sizeof(s_figLabel), key);
    uint32_t off = 0, len = 0;
    if (!widxFind(s_imgsIdx, s_nImgsIdx, key, off, len) || len == 0 || len > 6UL * 1024UL * 1024UL) {
        toast("Diagram not found in imgs.idx");
        return;
    }
    uint8_t* jpg = static_cast<uint8_t*>(heap_caps_malloc(len, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    if (!jpg) { toast("Out of PSRAM"); return; }
    uint32_t got = 0;
    {
        char path[48];
        snprintf(path, sizeof(path), "/wis/%s/imgs.dat", curModel().code);
        Spi2Guard guard(true);
        File f = SD.open(path, FILE_READ);
        if (f && f.seek(off)) {
            while (got < len) {
                const int r = f.read(jpg + got, (len - got) > 32768U ? 32768U : (len - got));
                if (r <= 0) break;
                got += static_cast<uint32_t>(r);
            }
        }
        if (f) f.close();
    }
    int32_t w = 0, h = 0;
    if (got != len || !jpegSize(jpg, len, w, h)) {
        heap_caps_free(jpg);
        toast("Unsupported / damaged JPEG");
        return;
    }
    // Fit the decoded image into free PSRAM (keep 1 MB headroom); downscale by 2 until it fits.
    const size_t freePs = heap_caps_get_largest_free_block(MALLOC_CAP_SPIRAM);
    const size_t budget = freePs > (1024U * 1024U) ? freePs - 1024U * 1024U : 0U;
    int div = 1;
    while (div < 8 && (static_cast<size_t>(w / div) * static_cast<size_t>(h / div) * 2U > budget || (w / div) > 4096 || (h / div) > 4096)) div *= 2;
    s_img = new LGFX_Sprite(s_canvas);
    s_img->setPsram(true);
    s_img->setColorDepth(16);
    if (!s_img->createSprite(w / div, h / div)) {
        delete s_img; s_img = nullptr;
        heap_caps_free(jpg);
        toast("Diagram too large for PSRAM");
        return;
    }
    s_img->fillSprite(TFT_WHITE);
    s_img->drawJpg(jpg, len, 0, 0, w / div, h / div, 0, 0, 1.0f / div, 1.0f / div);
    heap_caps_free(jpg);
    s_imgW = w / div;
    s_imgH = h / div;
    s_vzoom = 0;
    s_vcx = s_imgW / 2.0f;
    s_vcy = s_imgH / 2.0f;
    s_vToolbar = true;
    s_scr = SCR_VIEWER;
    s_dirty = true;
}

void drawViewer() {
    auto& g = *s_canvas;
    g.fillScreen(0x404448UL);
    if (s_img) {
        const float z = viewScale();
        const float sx = kW / 2.0f + (s_imgW / 2.0f - s_vcx) * z;
        const float sy = kVCy + (s_imgH / 2.0f - s_vcy) * z;
        s_img->pushRotateZoom(&g, sx, sy, 0.0f, z, z);
    }
    if (s_vToolbar) {
        g.fillRoundRect(4, kTop + 2, kW - 8, 26, 5, uiBlendRgb(0x0B0F13UL, s_icmPal.panel, 132U));
        g.drawRoundRect(4, kTop + 2, kW - 8, 26, 5, s_icmPal.primary);
        g.setFont(&fonts::Font2);
        g.setTextDatum(ML_DATUM);
        g.setTextColor(s_icmPal.bright);
        char cap[80];
        snprintf(cap, sizeof(cap), "%s   [%s]", s_figLabel, s_vzoom == 0 ? "FIT" : (s_vzoom == 1 ? "1x" : (s_vzoom == 2 ? "2x" : "3x")));
        g.drawString(cap, 12, kTop + 15);
        const char* zl = s_vzoom == 1 ? "2x" : (s_vzoom == 2 ? "3x" : "1x");
        const char* const names[4] = { "Fit", zl, "Invert", "Back" };
        for (int i = 0; i < 4; i++) {
            bevelButton(static_cast<int16_t>(8 + i * 118), kVBarY, 112, 46, names[i], (i == 2 && s_vInvert), (i == 3));
        }
    }
}

void viewerZoomAt(int16_t px, int16_t py, int newZoom) {
    const float z0 = viewScale();
    const float ix = s_vcx + (px - kW / 2.0f) / z0;
    const float iy = s_vcy + (py - kVCy) / z0;
    s_vzoom = newZoom;
    if (s_vzoom != 0) { s_vcx = ix; s_vcy = iy; }
    clampView();
    s_dirty = true;
}

// ---- Touch -----------------------------------------------------------------------------------
enum EvType : uint8_t { EV_NONE = 0, EV_TAP, EV_DRAG };
struct Ev { EvType t; int16_t x, y, dx, dy; };
struct Gest { bool down = false; bool moved = false; int16_t x0 = 0, y0 = 0, lx = 0, ly = 0; uint32_t t0 = 0; } s_g;

Ev pollEv() {
    Ev e{ EV_NONE, 0, 0, 0, 0 };
    sa::TouchPt p[1];
    const uint8_t n = sa::readTouch(p, 1U);
    const uint32_t now = millis();
    if (n > 0U) {
        if (!s_g.down) {
            s_g.down = true; s_g.moved = false;
            s_g.x0 = s_g.lx = p[0].x; s_g.y0 = s_g.ly = p[0].y; s_g.t0 = now;
            return e;
        }
        if (!s_g.moved && (abs(p[0].x - s_g.x0) > 12 || abs(p[0].y - s_g.y0) > 12)) s_g.moved = true;
        if (s_g.moved && (p[0].x != s_g.lx || p[0].y != s_g.ly)) {
            e.t = EV_DRAG; e.x = p[0].x; e.y = p[0].y;
            e.dx = static_cast<int16_t>(p[0].x - s_g.lx); e.dy = static_cast<int16_t>(p[0].y - s_g.ly);
            s_g.lx = p[0].x; s_g.ly = p[0].y;
        }
        return e;
    }
    if (s_g.down) {
        s_g.down = false;
        if (!s_g.moved && (now - s_g.t0) < 900UL) { e.t = EV_TAP; e.x = s_g.x0; e.y = s_g.y0; }
    }
    return e;
}

// ---- Screen actions --------------------------------------------------------------------------
void goHome() { s_scr = SCR_HOME; s_dirty = true; }

void runDtcSearch() {
    s_nRes = 0;
    s_resKind = RES_DTC;
    s_resScroll = 0;
    if (!ensureRes()) return;
    for (int i = 0; i < s_nDtc && s_nRes < kMaxResults; i++) {
        const DtcRow& d = s_dtc[i];
        if (!ciContains(d.code, s_input) && !ciContains(d.title, s_input)) continue;
        ResItem& r = s_res[s_nRes++];
        memset(&r, 0, sizeof(r));
        snprintf(r.title, sizeof(r.title), "%s  %s", d.code, d.title);
        snprintf(r.sub, sizeof(r.sub), "Doc %s  |  MY %s", d.doc, d.year[0] ? d.year : "all");
        copyStr(r.badge, sizeof(r.badge), d.code);
        copyStr(r.doc, sizeof(r.doc), d.doc);
        copyStr(r.model, sizeof(r.model), curModel().code);
        copyStr(r.year, sizeof(r.year), s_year);
    }
    s_scr = SCR_RESULTS;
    s_dirty = true;
}

void handleToolbar(int16_t x) {
    const int i = (x - 3) / (kToolBtnW + 1);
    switch (i) {
        case 0: goHome(); break;
        case 1: s_inputMode = SCR_SEARCH; s_input[0] = '\0'; s_scr = SCR_SEARCH; break;
        case 2: s_inputMode = SCR_DTC; s_input[0] = '\0'; s_scr = SCR_DTC; break;
        case 3: loadBookmarks(); s_resScroll = 0; s_scr = SCR_RESULTS; break;
        case 4: s_night = !s_night; P = s_night ? &s_nightPal : &kDay; break;
        case 5: {
            if (s_vInvert) { Spi2Guard guard(false); sa::tft().invertDisplay(false); }
            sa::exitToIcm67();
            break;
        }
        default: break;
    }
    s_dirty = true;
}

void handleKeyboardTap(int16_t x, int16_t y) {
    if (y < kKbY) return;
    const int r = (y - kKbY) / kKeyH;
    size_t n = strlen(s_input);
    if (r < 4) {
        const int c = x / (kW / 10);
        const char* row = kKeyRows[r];
        if (c >= 0 && c < static_cast<int>(strlen(row)) && n + 1 < sizeof(s_input)) { s_input[n] = row[c]; s_input[n + 1] = '\0'; }
    } else if (r == 4) {
        if (x < 96) s_input[0] = '\0';
        else if (x < 288) { if (n > 0 && n + 1 < sizeof(s_input) && s_input[n - 1] != ' ') { s_input[n] = ' '; s_input[n + 1] = '\0'; } }
        else if (x < 384) { if (n) s_input[n - 1] = '\0'; }
        else {
            trimInPlace(s_input);
            if (!s_input[0]) { toast("Type a search term"); return; }
            if (s_inputMode == SCR_DTC) {
                runDtcSearch();
            } else {
                s_listFromSearch = true;
                s_filter = 0;
                snprintf(s_listTitle, sizeof(s_listTitle), "SEARCH \"%.24s\" (max %d)", s_input, kMaxResults);
                rebuildList();
                s_scr = SCR_BROWSER;
            }
        }
    }
    s_dirty = true;
}

void selectModelYear(int mi, const char* year) {
    {
        Spi2Guard guard(false);
        sa::tft().fillRoundRect(140, 140, 200, 40, 6, uiBlendRgb(0x10151BUL, s_icmPal.panel, 110U));
        sa::tft().drawRoundRect(140, 140, 200, 40, 6, s_icmPal.primary);
        sa::tft().setTextDatum(MC_DATUM);
        sa::tft().setTextColor(s_icmPal.primary);
        sa::tft().setFont(icm2UiFont24());
        sa::tft().drawString("Loading...", 240, 160);
    }
    loadModelYear(mi, year);
    goHome();
}

void handleTap(int16_t x, int16_t y) {
    if (s_scr == SCR_VIEWER) return;   // handled by the viewer
    if (y >= kTitleY && y < kTitleY + kTitleH && s_nModels > 0) {
        if (sa::hit(x, y, kPillModelX, kTitleY, kPillModelW, kTitleH)) {
            if (s_scr != SCR_DROP_MODEL && s_scr != SCR_DROP_YEAR) s_dropReturn = s_scr;
            s_scr = SCR_DROP_MODEL; s_dropScroll = 0; s_dirty = true;
        } else if (sa::hit(x, y, kPillYearX, kTitleY, kPillYearW, kTitleH)) {
            if (s_scr != SCR_DROP_MODEL && s_scr != SCR_DROP_YEAR) s_dropReturn = s_scr;
            s_scr = SCR_DROP_YEAR; s_dropScroll = 0; s_dirty = true;
        }
        return;
    }
    if (y >= kToolY && y < kToolY + kToolH) { handleToolbar(x); return; }
    if (y < kBodyY) return;

    switch (s_scr) {
        case SCR_HOME: {
            const int32_t ly = y - kBodyY - 6 + s_homeScroll;
            if (ly < 0) break;
            const int idx = (ly / kHomeRowH) * 2 + (x >= 240 ? 1 : 0);
            if (idx < s_nCh) {
                copyStr(s_curCh, sizeof(s_curCh), s_ch[idx].id);
                snprintf(s_listTitle, sizeof(s_listTitle), "%s  %s", s_ch[idx].id, s_ch[idx].name);
                s_listFromSearch = false;
                s_filter = 0;
                rebuildList();
                s_scr = SCR_BROWSER;
                s_dirty = true;
            }
            break;
        }
        case SCR_BROWSER: {
            if (y < kBodyY + kSubBarH) {
                const int f = x / (kW / kNumFilters);
                if (f >= 0 && f < kNumFilters && f != s_filter) { s_filter = f; rebuildList(); s_dirty = true; }
                break;
            }
            const int32_t ly = y - (kBodyY + kSubBarH) - 24 + s_browserScroll;
            if (ly < 0) break;
            const int idx = ly / kListRowH;
            if (idx < s_nList) openDoc(s_toc[s_list[idx]].doc, SCR_BROWSER);
            break;
        }
        case SCR_RESULTS: {
            const int32_t ly = y - kBodyY - 24 + s_resScroll;
            if (ly < 0) break;
            const int idx = ly / kListRowH;
            if (idx >= s_nRes) break;
            ResItem it = s_res[idx];
            if (strcmp(it.model, curModel().code) != 0 || strcmp(it.year, s_year) != 0) {
                const int mi = findModel(it.model);
                if (mi < 0) { toast("Model not in models.tsv"); break; }
                selectModelYear(mi, it.year);
                if (s_resKind == RES_STARS) loadBookmarks();
            }
            openDoc(it.doc, SCR_RESULTS);
            break;
        }
        case SCR_DROP_MODEL:
        case SCR_DROP_YEAR: {
            const int idx = (y - kBodyY + s_dropScroll) / kListRowH;
            if (idx < 0 || idx >= dropCount()) break;
            if (s_scr == SCR_DROP_MODEL) {
                const ModelInfo& m = s_models[idx];
                const char* yr = modelHasYear(idx, s_year) ? s_year : m.defYear;
                char ycopy[6];
                copyStr(ycopy, sizeof(ycopy), yr);
                selectModelYear(idx, ycopy);
            } else {
                char ycopy[6];
                copyStr(ycopy, sizeof(ycopy), curModel().years[idx]);
                selectModelYear(s_model, ycopy);
            }
            break;
        }
        case SCR_SEARCH:
        case SCR_DTC:
            handleKeyboardTap(x, y);
            break;
        case SCR_READER: {
            if (y < kReaderY) {
                const int b = x / 80;
                const int32_t page = (kH - kReaderY) - 40;
                const int32_t oldTotal = s_readTotal;
                switch (b) {
                    case 0:
                        if (s_doc) { heap_caps_free(s_doc); s_doc = nullptr; }
                        s_scr = s_readerReturn;
                        break;
                    case 1: {
                        const bool on = toggleStar(curModel().code, s_year, s_docId, s_docTitle);
                        toast(on ? "Bookmarked (STARS)" : "Bookmark removed");
                        break;
                    }
                    case 2:
                    case 3: {
                        const int nz = s_zoom + (b == 3 ? 1 : -1);
                        if (nz < 0 || nz > 2) break;
                        s_zoom = nz;
                        layoutDoc();
                        if (oldTotal > 0) s_readScroll = static_cast<int32_t>((static_cast<int64_t>(s_readScroll) * s_readTotal) / oldTotal);
                        s_readScroll = clampScroll(s_readScroll, s_readTotal, kH - kReaderY);
                        toast(s_zoom == 0 ? "Text 1x (compact)" : (s_zoom == 1 ? "Text 1.5x (normal)" : "Text 2x (blow-up)"));
                        break;
                    }
                    case 4: s_readScroll = clampScroll(s_readScroll - page, s_readTotal, kH - kReaderY); break;
                    case 5: s_readScroll = clampScroll(s_readScroll + page, s_readTotal, kH - kReaderY); break;
                    default: break;
                }
                s_dirty = true;
                break;
            }
            const int32_t dy = y - kReaderY + s_readScroll;
            for (uint32_t i = 0; i < s_nVl; i++) {
                const VLine& v = s_vl[i];
                if (v.kind == VK_FIG && dy >= v.y && dy < v.y + v.h) {
                    openFig(v.off, v.len, v.aux);
                    break;
                }
                if (v.y > dy) break;
            }
            break;
        }
        default:
            break;
    }
}

void handleDrag(const Ev& e) {
    switch (s_scr) {
        case SCR_HOME:
            s_homeScroll = clampScroll(s_homeScroll - e.dy, ((s_nCh + 1) / 2) * kHomeRowH + 6, kH - kBodyY);
            break;
        case SCR_BROWSER:
            s_browserScroll = clampScroll(s_browserScroll - e.dy, 24 + s_nList * kListRowH, kH - kBodyY - kSubBarH);
            break;
        case SCR_RESULTS:
            s_resScroll = clampScroll(s_resScroll - e.dy, 24 + s_nRes * kListRowH, kH - kBodyY);
            break;
        case SCR_DROP_MODEL:
        case SCR_DROP_YEAR:
            s_dropScroll = clampScroll(s_dropScroll - e.dy, dropCount() * kListRowH, kH - kBodyY);
            break;
        case SCR_READER:
            s_readScroll = clampScroll(s_readScroll - e.dy, s_readTotal, kH - kReaderY);
            break;
        case SCR_VIEWER:
            if (s_vzoom != 0) {
                const float z = viewScale();
                s_vcx -= e.dx / z;
                s_vcy -= e.dy / z;
                clampView();
            }
            break;
        default:
            return;
    }
    s_dirty = true;
}

void render() {
    if (s_scr == SCR_VIEWER) {
        drawViewer();
    } else {
        switch (s_scr) {
            case SCR_HOME:      drawHome(); break;
            case SCR_BROWSER:   drawBrowser(); break;
            case SCR_READER:    drawReader(); break;
            case SCR_SEARCH:
            case SCR_DTC:       drawKeyboard(); break;
            case SCR_RESULTS:   drawResults(); break;
            case SCR_DROP_MODEL:
            case SCR_DROP_YEAR: drawDropdown(); break;
            default: break;
        }
        drawChrome();
    }
    drawToast();
    present();
}

void noWisDialog() {
    syncWisIcmPalette();
    for (;;) {
        {
            Spi2Guard guard(false);
            auto& g = sa::tft();
            const uint32_t cardBg = uiBlendRgb(0x10151BUL, s_icmPal.panel, 108U);
            g.fillScreen(s_icmPal.bg);
            g.fillRoundRect(50, 68, 380, 194, 8, cardBg);
            g.drawRoundRect(50, 68, 380, 194, 8, s_icmPal.primary);
            g.drawRoundRect(54, 72, 372, 186, 6, s_icmPal.line);
            g.setFont(icm2UiFont30());
            g.setTextDatum(MC_DATUM);
            g.setTextColor(s_icmPal.primary);
            g.drawString("SAAB WIS 3.0", 240, 96);
            g.drawFastHLine(72, 116, 336, s_icmPal.line);
            g.setFont(&fonts::Font2);
            g.setTextColor(uiSubtleTextCol(s_icmPal));
            g.drawString(sa::sdReady() ? "/wis/models.tsv not found on SD card" : "No microSD card detected", 240, 138);
            g.setFont(icm2UiFont24());
            g.setTextColor(s_icmPal.bright);
            g.drawString("Copy /wis/ database to SD", 240, 166);
            sa::drawButton(g, 130, 198, 220, 46, "Exit to ICM2", s_icmPal.primary, s_icmPal.onPrimary);
        }
        if (g_displayHw.isRevealPending()) {
            g_displayHw.revealAfterFirstFrame(icmHandoffTargetPwm(200U), 220U, true);
        }
        sa::waitRelease();
        int16_t x = 0, y = 0;
        for (;;) {
            if (sa::pollTap(x, y) && sa::hit(x, y, 130, 198, 220, 46)) sa::exitToIcm67();
            delay(15);
        }
    }
}

void wisTask(void* arg) {
    (void)arg;
    syncWisIcmPalette();
    s_night = true;
    P = &s_nightPal;
    if (!sa::sdReady() || !loadModels()) noWisDialog();

    s_canvas = new LGFX_Sprite(&sa::tft());
    s_canvas->setPsram(true);
    s_canvas->setColorDepth(16);
    if (!s_canvas->createSprite(kW, kH)) sa::fatalMessage("SAAB WIS", "Out of PSRAM (canvas)");

    // Model / year: handoff jump (QuickDtc WIS FAULT TRACE) > NVS > default 9440 / 2006
    const IcmBootHandoff& ho = icmHandoffCurrent();
    char model[8] = "9440", year[6] = "2006", jumpDoc[24] = "";
    {
        Preferences prefs;
        if (prefs.begin("icm2_wis", true)) {
            prefs.getString("model", model, sizeof(model));
            prefs.getString("year", year, sizeof(year));
            prefs.end();
        }
    }
    if (ho.wisJumpModel[0]) {
        copyStr(model, sizeof(model), ho.wisJumpModel);
        if (ho.wisJumpYear[0]) copyStr(year, sizeof(year), ho.wisJumpYear);
        copyStr(jumpDoc, sizeof(jumpDoc), ho.wisJumpDocId);
    }
    int mi = findModel(model);
    if (mi < 0) mi = findModel("9440");
    if (mi < 0) mi = 0;
    if (!modelHasYear(mi, year)) copyStr(year, sizeof(year), s_models[mi].defYear);
    loadModelYear(mi, year);
    if (strncmp(jumpDoc, "DTC:", 4) == 0 && jumpDoc[4] != '\0') {
        s_inputMode = SCR_DTC;
        copyStr(s_input, sizeof(s_input), jumpDoc + 4);
        runDtcSearch();
        if (s_nRes == 1) {
            openDoc(s_res[0].doc, SCR_RESULTS);
        } else if (s_nRes == 0) {
            s_listFromSearch = true;
            s_filter = 0;
            snprintf(s_listTitle, sizeof(s_listTitle), "DTC \"%.24s\"", s_input);
            rebuildList();
            if (s_nList == 1) {
                openDoc(s_toc[s_list[0]].doc, SCR_BROWSER);
            } else if (s_nList > 1) {
                s_scr = SCR_BROWSER;
                s_dirty = true;
            } else {
                s_scr = SCR_DTC;
                s_dirty = true;
            }
        }
    } else if (jumpDoc[0]) {
        openDoc(jumpDoc, SCR_HOME);
    } else {
        goHome();
    }

    sa::waitRelease();
    uint32_t lastRender = 0;
    uint32_t pendTapMs = 0;
    int16_t  pendX = 0, pendY = 0;
    bool     pendTap = false;
    for (;;) {
        const uint32_t now = millis();
        const Ev e = pollEv();
        if (e.t == EV_DRAG) {
            handleDrag(e);
        } else if (e.t == EV_TAP) {
            if (s_scr == SCR_VIEWER) {
                if (s_vToolbar && e.y >= kVBarY) {
                    const int b = (e.x - 8) / 118;
                    if (b == 0) { s_vzoom = 0; clampView(); }
                    else if (b == 1) { s_vzoom = (s_vzoom >= 3) ? 1 : s_vzoom + 1; clampView(); }
                    else if (b == 2) { s_vInvert = !s_vInvert; Spi2Guard guard(false); sa::tft().invertDisplay(s_vInvert); }
                    else if (b == 3) closeViewer();
                    s_dirty = true;
                    pendTap = false;
                } else if (pendTap && (now - pendTapMs) < 320UL && abs(e.x - pendX) < 40 && abs(e.y - pendY) < 40) {
                    pendTap = false;   // double tap: 1x -> 2x -> 3x -> FIT (from FIT -> 1x)
                    viewerZoomAt(e.x, e.y, s_vzoom >= 3 ? 0 : s_vzoom + 1);
                } else {
                    pendTap = true; pendTapMs = now; pendX = e.x; pendY = e.y;
                }
            } else {
                handleTap(e.x, e.y);
            }
        }
        if (pendTap && (now - pendTapMs) >= 320UL) {   // single tap: toggle floating toolbar
            pendTap = false;
            if (s_scr == SCR_VIEWER) { s_vToolbar = !s_vToolbar; s_dirty = true; }
        }
        if (s_toast[0] && (now - s_toastMs) > 2200UL) s_dirty = true;
        if (s_dirty && (now - lastRender) >= 30UL) {
            s_dirty = false;
            lastRender = now;
            render();
        }
        delay(8);
    }
}

} // namespace
} // namespace wis

void wisStandaloneRun() {
    sa::initHardware(true);
    g_displayHw.setAutoRevealOnFirstFrame(false);   // reveal via Transition-ON right when WIS renders frame 1
    sa::runInTask(wis::wisTask, "SA_Wis", 16384);
}

bool wisLookupDtcDoc(const char* model, const char* dtcCode, char* docIdOut, size_t docIdCap) {
    if (!model || !dtcCode || !dtcCode[0] || !docIdOut || docIdCap == 0) return false;
    char path[40];
    snprintf(path, sizeof(path), "/wis/%s/dtc.tsv", model);
    File f = SD.open(path, FILE_READ);
    if (!f) return false;
    bool found = false;
    char line[160];
    while (!found && f.available()) {
        const size_t n = f.readBytesUntil('\n', line, sizeof(line) - 1);
        line[n] = '\0';
        char* tab = strchr(line, '\t');
        if (!tab) continue;
        *tab = '\0';
        wis::trimInPlace(line);
        if (strcasecmp(line, dtcCode) != 0) continue;
        char* doc = tab + 1;
        char* tab2 = strchr(doc, '\t');
        if (tab2) *tab2 = '\0';
        wis::trimInPlace(doc);
        if (doc[0]) {
            strncpy(docIdOut, doc, docIdCap - 1);
            docIdOut[docIdCap - 1] = '\0';
            found = true;
        }
    }
    f.close();
    return found;
}
