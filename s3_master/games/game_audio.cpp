// =============================================================================
// games/game_audio.cpp - Shared standalone audio driver (see game_audio.h audit)
// =============================================================================
#include "game_audio.h"

#include <Preferences.h>

#include "game_boot.h"

#if ICM_AUDIO_ENABLED
#include <driver/i2s_std.h>
#include <driver/gpio.h>
#endif

namespace gaudio {
namespace {
uint8_t s_volume   = 70;
bool    s_muted    = false;
bool    s_loaded   = false;
bool    s_running  = false;
bool    s_stereo   = true;
#if ICM_AUDIO_ENABLED
i2s_chan_handle_t s_tx = nullptr;
#endif

void loadSettings() {
    if (s_loaded) return;
    s_loaded = true;
    Preferences p;
    if (p.begin("icm2_game", true)) {
        s_volume = p.getUChar("vol", 70);
        s_muted  = p.getBool("mute", false);
        p.end();
    }
    if (s_volume > 100) s_volume = 100;
}

void saveSettings() {
    Preferences p;
    if (p.begin("icm2_game", false)) {
        p.putUChar("vol", s_volume);
        p.putBool("mute", s_muted);
        p.end();
    }
}
} // namespace

bool begin(uint32_t sampleRate, bool stereoSource) {
    loadSettings();
    s_stereo = stereoSource;
#if ICM_AUDIO_ENABLED
    if (ICM_AUDIO_PIN_BCLK < 0 || ICM_AUDIO_PIN_LRCK < 0 || ICM_AUDIO_PIN_DOUT < 0) return false;
    if (s_running) return true;
    i2s_chan_config_t chan = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_0, I2S_ROLE_MASTER);
    chan.dma_desc_num  = 6;      // small ring: ~6 x 240 frames
    chan.dma_frame_num = 240;
    chan.auto_clear    = true;   // underrun -> silence, never a latched sample
    if (i2s_new_channel(&chan, &s_tx, nullptr) != ESP_OK) return false;
    i2s_std_config_t std = {
        .clk_cfg  = I2S_STD_CLK_DEFAULT_CONFIG(sampleRate),
        .slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_STEREO),
        .gpio_cfg = {
            .mclk = I2S_GPIO_UNUSED,
            .bclk = static_cast<gpio_num_t>(ICM_AUDIO_PIN_BCLK),
            .ws   = static_cast<gpio_num_t>(ICM_AUDIO_PIN_LRCK),
            .dout = static_cast<gpio_num_t>(ICM_AUDIO_PIN_DOUT),
            .din  = I2S_GPIO_UNUSED,
            .invert_flags = { .mclk_inv = false, .bclk_inv = false, .ws_inv = false },
        },
    };
    if (i2s_channel_init_std_mode(s_tx, &std) != ESP_OK || i2s_channel_enable(s_tx) != ESP_OK) {
        i2s_del_channel(s_tx);
        s_tx = nullptr;
        return false;
    }
    if (ICM_AUDIO_PIN_AMP_EN >= 0) {
        pinMode(ICM_AUDIO_PIN_AMP_EN, OUTPUT);
        digitalWrite(ICM_AUDIO_PIN_AMP_EN, s_muted ? LOW : HIGH);
    }
    s_running = true;
    return true;
#else
    (void)sampleRate;
    return false;
#endif
}

bool available() { return s_running; }

void write(const int16_t* samples, size_t frames) {
#if ICM_AUDIO_ENABLED
    if (!s_running || !samples || frames == 0) return;
    int16_t buf[256 * 2];
    const int32_t gain = s_muted ? 0 : (static_cast<int32_t>(s_volume) * 256) / 100;
    while (frames > 0) {
        const size_t n = frames > 256 ? 256 : frames;
        for (size_t i = 0; i < n; i++) {
            const int32_t l = s_stereo ? samples[i * 2] : samples[i];
            const int32_t r = s_stereo ? samples[i * 2 + 1] : samples[i];
            buf[i * 2]     = static_cast<int16_t>((l * gain) >> 8);
            buf[i * 2 + 1] = static_cast<int16_t>((r * gain) >> 8);
        }
        size_t written = 0;
        i2s_channel_write(s_tx, buf, n * 4, &written, pdMS_TO_TICKS(4));   // drop rather than stall the game
        samples += s_stereo ? n * 2 : n;
        frames  -= n;
    }
#else
    (void)samples;
    (void)frames;
#endif
}

void setVolume(uint8_t pct) { loadSettings(); s_volume = pct > 100 ? 100 : pct; saveSettings(); }
uint8_t volume() { loadSettings(); return s_volume; }

void setMute(bool m) {
    loadSettings();
    s_muted = m;
    saveSettings();
#if ICM_AUDIO_ENABLED
    if (s_running && ICM_AUDIO_PIN_AMP_EN >= 0) digitalWrite(ICM_AUDIO_PIN_AMP_EN, m ? LOW : HIGH);
#endif
}
bool muted() { loadSettings(); return s_muted; }

void end() {
#if ICM_AUDIO_ENABLED
    if (!s_running) return;
    if (ICM_AUDIO_PIN_AMP_EN >= 0) digitalWrite(ICM_AUDIO_PIN_AMP_EN, LOW);   // amp off first: no pop
    int16_t zero[240 * 2] = {};
    size_t w = 0;
    i2s_channel_write(s_tx, zero, sizeof(zero), &w, pdMS_TO_TICKS(20));
    i2s_channel_disable(s_tx);
    i2s_del_channel(s_tx);
    s_tx = nullptr;
    const int pins[3] = { ICM_AUDIO_PIN_BCLK, ICM_AUDIO_PIN_LRCK, ICM_AUDIO_PIN_DOUT };
    for (int p : pins) {
        if (p >= 0) { pinMode(p, OUTPUT); digitalWrite(p, LOW); }
    }
    s_running = false;
#endif
}

void runMenu() {
    loadSettings();
    char l0[40], l1[40], l2[40];
    for (;;) {
        if (!ICM_AUDIO_ENABLED || !s_running) {
            snprintf(l0, sizeof(l0), "AUDIO: NOT FITTED ON ICM67");
        } else {
            snprintf(l0, sizeof(l0), "AUDIO: %s", s_muted ? "MUTED (tap = ON)" : "ON (tap = MUTE)");
        }
        snprintf(l1, sizeof(l1), "VOLUME +   (%u%%)", static_cast<unsigned>(s_volume));
        snprintf(l2, sizeof(l2), "VOLUME -   (%u%%)", static_cast<unsigned>(s_volume));
        const char* const items[3] = { l0, l1, l2 };
        const int sel = sa::pickFromList("AUDIO / VOL", items, 3, "BACK");
        if (sel < 0) return;
        if (sel == 0) setMute(!s_muted);
        else if (sel == 1) setVolume(static_cast<uint8_t>(s_volume >= 90 ? 100 : s_volume + 10));
        else if (sel == 2) setVolume(static_cast<uint8_t>(s_volume <= 10 ? 0 : s_volume - 10));
    }
}

} // namespace gaudio
