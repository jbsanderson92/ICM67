// =============================================================================
// games/game_audio.h - Shared standalone audio driver (Cube Boy, DOOM, OpenLara)
// -----------------------------------------------------------------------------
// Hardware audit (user_config.h / s3_master.ino / display_hw.cpp):
//   The ICM67 ESP32-S3 board has NO audio output wired. The only sound hardware in
//   the pin map is the optional chime speaker on C6 Node 2 (ENABLE_CHIME_SPEAKER 0,
//   PIN_CHIME_OUT commented out). No I2S / DAC / PWM speaker pin exists on the S3.
//   => ICM_AUDIO_ENABLED defaults to 0. Nothing is driven, no pin is touched.
//
// Ready-to-enable I2S path (e.g. MAX98357A / PCM5102): set ICM_AUDIO_ENABLED 1 and the
// three pins below. Suggested FREE S3 GPIOs (not used by SPI2 11/12/13, SD CS 7, LCD
// 8/9/10/14, CTP 15/16/17/18, UART 4/5, buttons 6/21, USB 19/20, OPI PSRAM 33-37):
//   BCLK = GPIO41, LRCK/WS = GPIO42, DOUT = GPIO47, optional amp SD/MUTE = GPIO48.
// =============================================================================
#ifndef S3_MASTER_GAMES_GAME_AUDIO_H
#define S3_MASTER_GAMES_GAME_AUDIO_H

#include <Arduino.h>

#ifndef ICM_AUDIO_ENABLED
#define ICM_AUDIO_ENABLED      0      // no S3 audio hardware fitted on ICM67 (see audit above)
#endif
#ifndef ICM_AUDIO_PIN_BCLK
#define ICM_AUDIO_PIN_BCLK     -1     // suggested GPIO41 when an I2S amp is fitted
#endif
#ifndef ICM_AUDIO_PIN_LRCK
#define ICM_AUDIO_PIN_LRCK     -1     // suggested GPIO42
#endif
#ifndef ICM_AUDIO_PIN_DOUT
#define ICM_AUDIO_PIN_DOUT     -1     // suggested GPIO47
#endif
#ifndef ICM_AUDIO_PIN_AMP_EN
#define ICM_AUDIO_PIN_AMP_EN   -1     // optional amp shutdown / mute pin (HIGH = on), suggested GPIO48
#endif

namespace gaudio {

// Starts DMA-backed I2S at the game's native mixer rate (Cube Boy 22050 stereo, DOOM 11025
// mono, OpenLara 44100 stereo). Returns false (silently) when no audio hardware is fitted.
bool    begin(uint32_t sampleRate, bool stereoSource);
bool    available();
// Non-blocking (<= 4 ms) push of interleaved int16 frames into the I2S DMA ring.
void    write(const int16_t* samples, size_t frames);
void    setVolume(uint8_t pct);   // 0..100 (persisted in NVS "icm2_game")
uint8_t volume();
void    setMute(bool m);
bool    muted();
// Stops DMA, writes silence, drives the output/amp pins LOW (no pop / latched output).
// Called from sa::exitToIcm67() before esp_restart().
void    end();
// Shared AUDIO / VOL submenu (caller pauses the presenter first).
void    runMenu();

} // namespace gaudio

#endif // S3_MASTER_GAMES_GAME_AUDIO_H
