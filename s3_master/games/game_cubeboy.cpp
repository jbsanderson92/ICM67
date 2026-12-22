#include "../build_profile.h"
#if ICM_ENABLE_GPL_GAMES
// =============================================================================
// games/game_cubeboy.cpp - Cube Boy (Game Boy / Game Boy Color, gnuboy core)
// targetMode 3. ICM67 hardware only, ICM67 native orientation (DisplayHw rotation).
//  * 60 Hz emulation on core 1; frames go to the shared core-0 DMA presenter (ov::) with
//    the unified transparent overlay (D-pad | A, B | SELECT, START, MENU). Display frames
//    are skipped (never the emulation) while the previous frame is still being pushed.
//  * 160x144 -> 320x288 (2x integer) centred in the native 480x320 landscape screen.
//  * /roms/ + /saves/<rom>.sav (SRAM) + /saves/<rom>.rtc (MBC3 RTC + Unix epoch).
//  * Wall clock: IcmBootHandoff.savedEpochSec (ICM67 DS1339) -> settimeofday() ->
//    MBC3 RTC advanced by the real time elapsed between sessions (Pokemon G/S/C).
// No CAN / UART tasks are started and nothing is transmitted on any vehicle bus.
// =============================================================================
#include "game_boot.h"

#if ICM_ENABLE_CUBEBOY

#include <SD.h>
#include <esp_heap_caps.h>
#include <time.h>

#include "../user_config.h"
#include "../shared_state.h"
#include "../boot_handoff.h"
#include "game_overlay.h"
#include "game_audio.h"

extern "C" {
#include "../src/gnuboy/gnuboy.h"
}

namespace cubeboy {
namespace {

using sa::kW;
using sa::kH;

constexpr int      kMaxRoms   = 160;
constexpr uint32_t kFrameUs   = 16743;                 // 59.73 Hz
constexpr uint32_t kSaveDebounceMs    = 2000;
constexpr uint32_t kSaveMinIntervalMs = 30000;
constexpr uint32_t kAudioRate = 22050;
constexpr uint32_t kRtcMagic  = 0x31524247UL;          // 'GBR1'
constexpr int64_t  kMinEpoch  = 1704067200LL;          // 2024-01-01

struct RtcFile {
    uint32_t magic;
    int32_t  d, h, m, s, flags;
    int64_t  epoch;   // wall clock (local time as UTC epoch) when saved, 0 = unknown
};

char*     s_roms[kMaxRoms];
int       s_nRoms       = 0;
int16_t*  s_snd         = nullptr;
char      s_base[128]   = "";
char      s_savePath[160];
char      s_rtcPath[160];
bool      s_savePending = false;
uint32_t  s_dirtyAtMs   = 0;
uint32_t  s_lastSaveMs  = 0;
// Real-time RTC tracking (corrects emulation drift; re-bases when the game writes the RTC)
int64_t   s_rtcRefEpoch = 0;
int64_t   s_rtcRefTotal = 0;
uint32_t  s_rtcCheckMs  = 0;

bool clockValid() { return static_cast<int64_t>(time(nullptr)) >= kMinEpoch; }

struct Rtc { int d, h, m, s, flags; };
Rtc  rtcGet() { Rtc r{}; gnuboy_get_rtc(&r.d, &r.h, &r.m, &r.s, &r.flags); return r; }
void rtcPut(const Rtc& r) { gnuboy_set_rtc(r.d, r.h, r.m, r.s, r.flags); }
bool hasRtc() { return gnuboy_has_rtc() != 0; }

int64_t rtcTotal() {
    const Rtc r = rtcGet();
    return ((static_cast<int64_t>(r.d) * 24 + r.h) * 60 + r.m) * 60 + r.s;
}

void rtcSetTotal(int64_t total) {
    Rtc r = rtcGet();
    if (total < 0) total = 0;
    int64_t days = total / 86400;
    if (days >= 365) {               // same wrap + carry semantics as gnuboy's rtc_tick()
        days %= 365;
        r.flags |= 0x80;
    }
    const int64_t rem = total % 86400;
    r.d = static_cast<int>(days);
    r.h = static_cast<int>(rem / 3600);
    r.m = static_cast<int>((rem / 60) % 60);
    r.s = static_cast<int>(rem % 60);
    rtcPut(r);
}

void rtcRebase() {
    s_rtcRefEpoch = clockValid() ? static_cast<int64_t>(time(nullptr)) : 0;
    s_rtcRefTotal = rtcTotal();
    s_rtcCheckMs  = millis();
}

void rtcLoad() {
    if (!hasRtc()) return;
    RtcFile rf{};
    bool have = false;
    icm_game_io_lock();
    FILE* f = fopen(s_rtcPath, "rb");
    if (f) {
        have = fread(&rf, sizeof(rf), 1, f) == 1 && rf.magic == kRtcMagic;
        fclose(f);
    }
    icm_game_io_unlock();
    const int64_t now = static_cast<int64_t>(time(nullptr));
    if (have) {
        rtcPut(Rtc{ rf.d, rf.h, rf.m, rf.s, rf.flags });
        if (clockValid() && rf.epoch >= kMinEpoch && now > rf.epoch && (rf.flags & 0x40) == 0) {
            rtcSetTotal(rtcTotal() + (now - rf.epoch));   // time passed while the cart was "off"
        }
    } else if (clockValid()) {
        tm lt{};
        const time_t t = static_cast<time_t>(now);
        localtime_r(&t, &lt);
        rtcPut(Rtc{ lt.tm_yday, lt.tm_hour, lt.tm_min, lt.tm_sec, 0 });
    }
    rtcRebase();
}

void rtcSave() {
    if (!hasRtc() || !s_rtcPath[0]) return;
    const Rtc r = rtcGet();
    RtcFile rf{};
    rf.magic = kRtcMagic;
    rf.d = r.d; rf.h = r.h; rf.m = r.m; rf.s = r.s; rf.flags = r.flags;
    rf.epoch = clockValid() ? static_cast<int64_t>(time(nullptr)) : 0;
    icm_game_io_lock();
    FILE* f = fopen(s_rtcPath, "wb");
    if (f) { fwrite(&rf, sizeof(rf), 1, f); fclose(f); }
    icm_game_io_unlock();
}

// SYNC RTC: live MBC3 hour/minute/second = current wall clock (day counter kept so the
// in-game weekday does not jump).
void rtcSyncNow() {
    if (!hasRtc() || !clockValid()) return;
    tm lt{};
    const time_t t = time(nullptr);
    localtime_r(&t, &lt);
    Rtc r = rtcGet();
    r.h = lt.tm_hour; r.m = lt.tm_min; r.s = lt.tm_sec;
    rtcPut(r);
    rtcRebase();
}

// Every 30 s: keep the emulated RTC locked to the real clock (emulation can run slower).
void rtcTrack() {
    if (!hasRtc() || s_rtcRefEpoch == 0 || (rtcGet().flags & 0x40)) return;
    if (millis() - s_rtcCheckMs < 30000UL) return;
    s_rtcCheckMs = millis();
    const int64_t expect = s_rtcRefTotal + (static_cast<int64_t>(time(nullptr)) - s_rtcRefEpoch);
    const int64_t diff = expect - rtcTotal();
    if (diff > 120 || diff < -120) { rtcRebase(); return; }   // the game set its clock: follow it
    if (diff > 1 || diff < -1) rtcSetTotal(expect);
}

bool endsWithCi(const char* s, const char* suf) {
    const size_t n = strlen(s), m = strlen(suf);
    return n >= m && strcasecmp(s + n - m, suf) == 0;
}

void scanRoms() {
    for (int i = 0; i < s_nRoms; i++) free(s_roms[i]);
    s_nRoms = 0;
    icm_game_io_lock();
    File dir = SD.open("/roms");
    if (dir && dir.isDirectory()) {
        File f = dir.openNextFile();
        while (f && s_nRoms < kMaxRoms) {
            if (!f.isDirectory()) {
                const char* nm = f.name();
                const char* base = strrchr(nm, '/');
                base = base ? base + 1 : nm;
                if (strncmp(base, "._", 2) != 0 && (endsWithCi(base, ".gb") || endsWithCi(base, ".gbc"))) {
                    s_roms[s_nRoms++] = strdup(base);
                }
            }
            f.close();
            f = dir.openNextFile();
        }
        if (f) f.close();
    }
    if (dir) dir.close();
    icm_game_io_unlock();
    for (int i = 1; i < s_nRoms; i++) {   // insertion sort, case-insensitive
        char* k = s_roms[i];
        int j = i - 1;
        while (j >= 0 && strcasecmp(s_roms[j], k) > 0) { s_roms[j + 1] = s_roms[j]; j--; }
        s_roms[j + 1] = k;
    }
}

void saveSram(bool force) {
    if (!s_savePath[0]) return;
    if (!force && !s_savePending) return;
    icm_game_io_lock();
    const bool ok = gnuboy_save_sram(s_savePath, false) == 0;
    icm_game_io_unlock();
    if (ok) { s_savePending = false; s_lastSaveMs = millis(); }
    rtcSave();
}

void message(const char* msg, uint32_t col) {
    Spi2Guard guard(false);
    auto& g = sa::tft();
    g.fillScreen(TFT_BLACK);
    g.setTextDatum(MC_DATUM);
    g.setTextColor(col);
    g.setFont(&fonts::FreeSansBold12pt7b);
    g.drawString(msg, kW / 2, kH / 2);
}

void audioCb(void* buf, size_t len) {   // len = int16 samples (interleaved stereo)
    gaudio::write(static_cast<const int16_t*>(buf), len / 2U);
}

int parseHexNibble(char c) {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'A' && c <= 'F') return 10 + (c - 'A');
    if (c >= 'a' && c <= 'f') return 10 + (c - 'a');
    return -1;
}

int parseHexByte(const char* p) {
    const int hi = parseHexNibble(p[0]);
    const int lo = parseHexNibble(p[1]);
    return (hi >= 0 && lo >= 0) ? ((hi << 4) | lo) : -1;
}

void loadRomCheats() {
    gnuboy_clear_cheats();
    if (!s_base[0]) return;
    char chtPath[192];
    snprintf(chtPath, sizeof(chtPath), "/sdcard/GAMES/CHEATS/%s.cht", s_base);
    icm_game_io_lock();
    FILE* f = fopen(chtPath, "rb");
    if (f) {
        char line[64];
        int slot = 0;
        while (slot < GNUBOY_MAX_CHEATS && fgets(line, sizeof(line), f)) {
            char* p = line;
            while (*p == ' ' || *p == '\t') ++p;
            if (*p == '\0' || *p == '#' || *p == '\r' || *p == '\n') continue;
            bool en = true;
            if ((*p == '0' || *p == '1') && (p[1] == ' ' || p[1] == '\t' || p[1] == ',')) {
                en = (*p == '1');
                p += 2;
                while (*p == ' ' || *p == '\t') ++p;
            }
            if (strlen(p) >= 8U) {
                const int b0 = parseHexByte(p + 0);
                const int vv = parseHexByte(p + 2);
                const int lo = parseHexByte(p + 4);
                const int hi = parseHexByte(p + 6);
                if (b0 == 0x01 && vv >= 0 && lo >= 0 && hi >= 0) {
                    const uint16_t addr = static_cast<uint16_t>(lo | (hi << 8));
                    if (addr >= 0xC000U && addr <= 0xDFFFU) {
                        gnuboy_set_cheat(slot, en, addr, static_cast<uint8_t>(vv));
                    }
                }
            }
            ++slot;
        }
        fclose(f);
    }
    icm_game_io_unlock();
}

bool startRom(int idx) {
    char romPath[192];
    snprintf(romPath, sizeof(romPath), "/sdcard/roms/%s", s_roms[idx]);
    strncpy(s_base, s_roms[idx], sizeof(s_base) - 1);
    s_base[sizeof(s_base) - 1] = '\0';
    char* dot = strrchr(s_base, '.');
    if (dot) *dot = '\0';
    snprintf(s_savePath, sizeof(s_savePath), "/sdcard/saves/%s.sav", s_base);
    snprintf(s_rtcPath, sizeof(s_rtcPath), "/sdcard/saves/%s.rtc", s_base);
    message("LOADING ROM...", TFT_WHITE);
    gnuboy_clear_cheats();
    icm_game_io_lock();
    const bool ok = gnuboy_load_rom_file(romPath) == 0;   // bank preload: nested locks are recursive
    if (ok) {
        gnuboy_reset(true);
        gnuboy_load_sram(s_savePath);                     // missing .sav = fresh cart RAM
    }
    icm_game_io_unlock();
    if (!ok) { s_savePath[0] = s_rtcPath[0] = '\0'; return false; }
    rtcLoad();                                            // .rtc overrides the .sav RTC tail
    loadRomCheats();
    s_savePending = false;
    s_lastSaveMs  = 0;
    return true;
}

void stopRom() {
    gnuboy_clear_cheats();
    saveSram(true);   // ROM switch / exit always flushes SRAM + RTC
    icm_game_io_lock();
    gnuboy_free_rom();
    icm_game_io_unlock();
    s_savePath[0] = s_rtcPath[0] = '\0';
}

// Returns: 0 resume, 1 rom list, 2 exit
int runMenu() {
    static const char* const kItems[] = { "SAVE SRAM", "SYNC RTC", "AUDIO / VOL", "ROM LIST", "EXIT TO ICM67" };
    for (;;) {
        const int sel = ov::menu("CUBE-BOY MENU", kItems, 5, true);
        switch (sel) {
            case 0: saveSram(true); message("SRAM + RTC SAVED", sa::kColGreen); delay(700); continue;
            case 1:
                if (!hasRtc()) { message("CART HAS NO RTC", sa::kColAmber); delay(900); continue; }
                if (!clockValid()) { message("NO VALID CLOCK", sa::kColAmber); delay(900); continue; }
                rtcSyncNow();
                rtcSave();
                message("RTC SYNCED TO CLOCK", sa::kColGreen);
                delay(800);
                continue;
            case 2: gaudio::runMenu(); continue;
            case 3: return 1;
            case 4: return 2;
            default: ov::resume(); return 0;
        }
    }
}

uint8_t padFromHeld(uint32_t h) {
    uint8_t pad = 0;
    if (h & ov::btnMask(ov::B_UP))    pad |= GB_PAD_UP;
    if (h & ov::btnMask(ov::B_DOWN))  pad |= GB_PAD_DOWN;
    if (h & ov::btnMask(ov::B_LEFT))  pad |= GB_PAD_LEFT;
    if (h & ov::btnMask(ov::B_RIGHT)) pad |= GB_PAD_RIGHT;
    if (h & ov::btnMask(ov::B_A))     pad |= GB_PAD_A;
    if (h & ov::btnMask(ov::B_B))     pad |= GB_PAD_B;
    if (h & ov::btnMask(ov::B_P1))    pad |= GB_PAD_START;
    if (h & ov::btnMask(ov::B_P2))    pad |= GB_PAD_SELECT;
    return pad;
}

int pickRom() {
    scanRoms();
    if (s_nRoms == 0) sa::fatalMessage("CUBE-BOY", "No .gb / .gbc ROMs in /roms/", "Copy ROM files to /roms/ on the microSD card");
    return sa::pickFromList("CUBE-BOY - /roms/", s_roms, s_nRoms);
}

void cubeBoyTask(void* arg) {
    (void)arg;
    if (!sa::sdReady()) sa::fatalMessage("CUBE-BOY", "No microSD card detected", "Insert the card with /roms/ and retry");
    icmHandoffApplySavedTime();   // ICM67 DS1339 wall clock -> settimeofday() -> time(nullptr)
    {
        Spi2Guard guard(true);
        if (!SD.exists("/saves")) SD.mkdir("/saves");
        if (!SD.exists("/roms")) SD.mkdir("/roms");
    }
    s_snd = static_cast<int16_t*>(heap_caps_malloc(2048 * 2, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
    if (!s_snd) sa::fatalMessage("CUBE-BOY", "Out of internal RAM");
    const bool audio = gaudio::begin(kAudioRate, true);
    if (gnuboy_init(static_cast<int>(kAudioRate), GB_AUDIO_STEREO_S16, GB_PIXEL_565_LE, nullptr,
                    audio ? &audioCb : nullptr) != 0) {
        sa::fatalMessage("CUBE-BOY", "gnuboy initialization failed");
    }
    gnuboy_set_soundbuffer(s_snd, 2048);

    int pick = -1;
    const char* preRom = icmHandoffCurrent().gameRomName;
    if (preRom && preRom[0] != '\0') {
        scanRoms();
        for (int i = 0; i < s_nRoms; ++i) {
            if (strcasecmp(s_roms[i], preRom) == 0) {
                pick = i;
                break;
            }
        }
    }
    if (pick < 0) pick = pickRom();
    if (pick < 0) sa::exitToIcm67();
    ov::Layout lay{};
    lay.a = "A";
    lay.b = "B";
    lay.pill[0] = "START";
    lay.pill[1] = "SELECT";
    const ov::Video vid{ GB_WIDTH, GB_HEIGHT, 80, static_cast<int16_t>(TOP_CROP_PIXELS + 8), 320, 288, 0x0000 };
    bool presenterUp = false;

    for (;;) {
        if (!startRom(pick)) {
            message("ROM LOAD FAILED", sa::kColRed);
            delay(1200);
            pick = pickRom();
            if (pick < 0) sa::exitToIcm67();
            continue;
        }
        if (!presenterUp) {
            if (!ov::begin(lay, vid, true)) sa::fatalMessage("CUBE-BOY", "Display pipeline unavailable");
            presenterUp = true;
        } else {
            ov::resume();
        }
        uint32_t nextUs = micros();
        int action = 0;
        for (;;) {
            if (ov::takeMenuTap()) {
                gnuboy_set_pad(0);
                action = runMenu();
                if (action != 0) break;
                nextUs = micros();
                continue;
            }
            gnuboy_set_pad(padFromHeld(ov::held()));
            const bool draw = ov::canSubmit();      // skip only the display, never the emulation
            if (draw) gnuboy_set_framebuffer(ov::back());
            gnuboy_run(draw);
            if (draw) ov::submit(false);

            if (gnuboy_sram_dirty() && !s_savePending) { s_savePending = true; s_dirtyAtMs = millis(); }
            const uint32_t nowMs = millis();
            if (s_savePending && (nowMs - s_dirtyAtMs) >= kSaveDebounceMs &&
                (s_lastSaveMs == 0 || (nowMs - s_lastSaveMs) >= kSaveMinIntervalMs)) {
                saveSram(false);
            }
            rtcTrack();

            nextUs += kFrameUs;
            const int32_t wait = static_cast<int32_t>(nextUs - micros());
            if (wait > 1000) {
                vTaskDelay(pdMS_TO_TICKS(wait / 1000));
            } else {
                if (wait < -100000) nextUs = micros();   // fell far behind: resync
                vTaskDelay(1);                           // always yield
            }
        }
        stopRom();                                       // presenter stays paused (menu)
        if (action == 2) sa::exitToIcm67();
        pick = pickRom();
        if (pick < 0) sa::exitToIcm67();
    }
}

} // namespace
} // namespace cubeboy

void gameCubeBoyRun() {
    sa::initHardware(true, "/sdcard");
    sa::runInTask(cubeboy::cubeBoyTask, "SA_CubeBoy", 24576);
}

#endif // ICM_ENABLE_CUBEBOY

#endif
