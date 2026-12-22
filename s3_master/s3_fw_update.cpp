// =============================================================================
// s3_fw_update.cpp - S3 USB download-mode reboot + S3 self-update from SD (Update.h OTA)
// =============================================================================
#include "s3_fw_update.h"
#include "soc/usb_serial_jtag_reg.h"
#include <SD.h>
#include <Update.h>
#include <driver/gpio.h>
#include <esp_heap_caps.h>
#include <esp_app_format.h>
#include <esp_app_desc.h>
#include <esp_ota_ops.h>
#include <esp_system.h>
#include <soc/rtc_cntl_reg.h>
#include <soc/soc.h>

#include "../user_config.h"
#include "shared_state.h"
#include "sd_logger.h"
#include "display_hw.h"
#include "icm2_ui.h"

#if defined(CONFIG_TINYUSB_ENABLED) && CONFIG_TINYUSB_ENABLED && defined(ARDUINO_USB_MODE) && (ARDUINO_USB_MODE == 0)
#define S3_FW_TINYUSB_ACTIVE 1
extern "C" bool tud_disconnect(void);
#else
#define S3_FW_TINYUSB_ACTIVE 0
#endif

namespace {

constexpr uint32_t kChunk = 4096U;

// Stop CSV logging and let the SD logger task flush + close its files.
void flushSdLogging() {
    setSdLoggingMode(LOG_OFF);
    requestSdFlush();
    for (uint8_t i = 0; i < 40U && getSdLoggingMode() != LOG_OFF; i++) {
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    vTaskDelay(pdMS_TO_TICKS(250));
}

// Pause the bus / bridge tasks (C6 UART router, USB SLCAN/QuickDtc CLI) so no further vehicle-bus
// traffic or USB CDC activity happens. The C6 nodes restore their nominal state on lease expiry.
void pauseBusTasks() {
    if (g_taskHandleUsb && g_taskHandleUsb != xTaskGetCurrentTaskHandle()) vTaskSuspend(g_taskHandleUsb);
    if (g_taskHandleUart && g_taskHandleUart != xTaskGetCurrentTaskHandle()) vTaskSuspend(g_taskHandleUart);
}

void drawCard(const UiThemePalette& p, const char* title, const char* l1, const char* l2, const char* l3,
              uint32_t accent) {
    Spi2Guard guard(false);
    auto& g = g_displayHw.rawTft();
    g.fillScreen(0x000000UL);
    const int x = 16, y = TOP_CROP_PIXELS + 14, w = ICM_LCD_WIDTH - 32, h = ICM_LCD_HEIGHT - TOP_CROP_PIXELS - 30;
    g.fillRoundRect(x, y, w, h, 10, uiBlendRgb(0x10151BUL, p.panel, 108U));
    g.drawRoundRect(x, y, w, h, 10, accent);
    g.drawRoundRect(x + 1, y + 1, w - 2, h - 2, 9, uiBlendRgb(accent, 0x000000UL, 120U));
    g.setTextDatum(MC_DATUM);
    g.setFont(icm2UiFont24());
    g.setTextColor(accent);
    g.drawString(title, ICM_LCD_WIDTH / 2, y + 36);
    g.drawFastHLine(x + 24, y + 58, w - 48, uiBlendRgb(accent, 0x000000UL, 96U));
    g.setTextColor(p.bright);
    if (l1) g.drawString(l1, ICM_LCD_WIDTH / 2, y + 100);
    g.setFont(&fonts::FreeSansBold9pt7b);
    g.setTextColor(uiSubtleTextCol(p));
    if (l2) g.drawString(l2, ICM_LCD_WIDTH / 2, y + 140);
    g.setFont(&fonts::Font2);
    if (l3) g.drawString(l3, ICM_LCD_WIDTH / 2, y + h - 26);
}

void drawProgress(const UiThemePalette& p, uint32_t done, uint32_t total) {
    Spi2Guard guard(false);
    auto& g = g_displayHw.rawTft();
    const int bx = 48, by = 214, bw = ICM_LCD_WIDTH - 96, bh = 22;
    const uint32_t pct = total ? (done * 100U) / total : 0U;
    g.fillRoundRect(bx, by, bw, bh, 6, uiBlendRgb(0x0B0F13UL, p.panel, 64U));
    g.drawRoundRect(bx, by, bw, bh, 6, p.line);
    const int fw = static_cast<int>((static_cast<uint64_t>(bw - 4) * done) / (total ? total : 1U));
    if (fw > 0) g.fillRoundRect(bx + 2, by + 2, fw, bh - 4, 4, p.primary);
    char t[40];
    snprintf(t, sizeof(t), "%u %%   %u / %u KB", static_cast<unsigned>(pct), static_cast<unsigned>(done / 1024U),
             static_cast<unsigned>(total / 1024U));
    g.fillRect(bx, by + bh + 6, bw, 18, uiBlendRgb(0x10151BUL, p.panel, 108U));
    g.setFont(&fonts::Font2);
    g.setTextDatum(TC_DATUM);
    g.setTextColor(p.bright);
    g.drawString(t, ICM_LCD_WIDTH / 2, by + bh + 6);
}

// Keep the backlight lit through the reset (pad hold; display init calls gpio_hold_dis()).
void latchBacklightOn() {
#if defined(PIN_LCD_BL) && (PIN_LCD_BL >= 0)
    pinMode(PIN_LCD_BL, OUTPUT);
    digitalWrite(PIN_LCD_BL, HIGH);
    gpio_hold_en(static_cast<gpio_num_t>(PIN_LCD_BL));
#endif
}

} // namespace

bool s3FwSdImageCheck(uint32_t& sizeOut, char* msg, size_t msgCap) {
    sizeOut = 0U;
    const esp_partition_t* part = esp_ota_get_next_update_partition(nullptr);
    if (!part) {
        snprintf(msg, msgCap, "NO OTA PARTITION");
        return false;
    }
    if (!sdEnsureMounted()) {
        snprintf(msg, msgCap, "SD NOT READY");
        return false;
    }
    esp_image_header_t hdr{};
    esp_app_desc_t     desc{};
    size_t             size  = 0U;
    size_t             gotH  = 0U;
    size_t             gotD  = 0U;
    {
        Spi2Guard guard(true);
        File f = SD.open(S3_FW_SD_IMAGE_PATH, FILE_READ);
        if (!f) {
            snprintf(msg, msgCap, "NO %s", S3_FW_SD_IMAGE_PATH);
            return false;
        }
        size = f.size();
        gotH = f.read(reinterpret_cast<uint8_t*>(&hdr), sizeof(hdr));
        if (f.seek(sizeof(esp_image_header_t) + sizeof(esp_image_segment_header_t))) {
            gotD = f.read(reinterpret_cast<uint8_t*>(&desc), sizeof(desc));
        }
        f.close();
    }
    if (gotH != sizeof(hdr) || hdr.magic != ESP_IMAGE_HEADER_MAGIC) {
        snprintf(msg, msgCap, "BAD IMAGE HEADER");
        return false;
    }
    if (hdr.chip_id != ESP_CHIP_ID_ESP32S3) {
        snprintf(msg, msgCap, "NOT AN ESP32-S3 IMAGE");
        return false;
    }
    if (hdr.segment_count == 0U || hdr.segment_count > ESP_IMAGE_MAX_SEGMENTS) {
        snprintf(msg, msgCap, "BAD SEGMENT COUNT");
        return false;
    }
    if (size < 4096U || size > part->size) {
        snprintf(msg, msgCap, "BAD SIZE %u KB (MAX %u)", static_cast<unsigned>(size / 1024U),
                 static_cast<unsigned>(part->size / 1024U));
        return false;
    }
    sizeOut = static_cast<uint32_t>(size);
    if (gotD == sizeof(desc) && desc.magic_word == ESP_APP_DESC_MAGIC_WORD) {
        desc.version[sizeof(desc.version) - 1U] = '\0';
        snprintf(msg, msgCap, "s3_master.bin %u KB  %.16s", static_cast<unsigned>(size / 1024U), desc.version);
    } else {
        snprintf(msg, msgCap, "s3_master.bin %u KB", static_cast<unsigned>(size / 1024U));
    }
    return true;
}

void s3FwEnterUsbDownloadMode(const UiThemePalette& pal) {
    // 1. Pause bus / bridge tasks
    pauseBusTasks();
    // 2. Flush + close every open SD file, then unmount
    flushSdLogging();
    (void)sdLoggerPauseAndUnmountForUsb();
    {
        Spi2Guard guard(true);
        SD.end();
    }
    // 3. Static full-screen card (stays in ST7796 GRAM while the ROM bootloader runs)
    g_displayHw.cancelReveal();
    g_displayHw.setBacklight(220U);
    drawCard(pal, "USB FIRMWARE DOWNLOAD MODE", "CONNECT PC TO FLASH", "(POWER-CYCLE TO CANCEL)",
             "ESP32-S3 ROM download mode - USB Serial/JTAG", 0xF2A900UL);
    latchBacklightOn();

    // 4. Detach TinyUSB (if active), release RTC PHY mux back to USB-Serial-JTAG,
    //    and hold D+ low for 400 ms so Windows cleanly drops the old COM device.
#if S3_FW_TINYUSB_ACTIVE
    (void)tud_disconnect();
    delay(100);
#endif
    CLEAR_PERI_REG_MASK(RTC_CNTL_USB_CONF_REG,
                        RTC_CNTL_SW_HW_USB_PHY_SEL | RTC_CNTL_SW_USB_PHY_SEL);
    CLEAR_PERI_REG_MASK(USB_SERIAL_JTAG_CONF0_REG, USB_SERIAL_JTAG_PHY_SEL);

    SET_PERI_REG_MASK(USB_SERIAL_JTAG_CONF0_REG, USB_SERIAL_JTAG_PAD_PULL_OVERRIDE);
    CLEAR_PERI_REG_MASK(USB_SERIAL_JTAG_CONF0_REG, USB_SERIAL_JTAG_DP_PULLUP);
    delay(400);

    SET_PERI_REG_MASK(USB_SERIAL_JTAG_CONF0_REG, USB_SERIAL_JTAG_DP_PULLUP);
    CLEAR_PERI_REG_MASK(USB_SERIAL_JTAG_CONF0_REG, USB_SERIAL_JTAG_PAD_PULL_OVERRIDE);
    delay(50);

    // 5. Force ROM download boot on the next (software) reset
    REG_WRITE(RTC_CNTL_OPTION1_REG, RTC_CNTL_FORCE_DOWNLOAD_BOOT);
    esp_restart();
}

void s3FwRunSdUpdate(const UiThemePalette& pal) {
    pauseBusTasks();
    flushSdLogging();
    g_displayHw.cancelReveal();
    g_displayHw.setBacklight(220U);
    drawCard(pal, "S3 FIRMWARE UPDATE", "FLASHING FROM SD", S3_FW_SD_IMAGE_PATH,
             "DO NOT SWITCH OFF - reboots automatically", pal.primary);

    char     msg[64];
    uint32_t total = 0U;
    bool     ok    = s3FwSdImageCheck(total, msg, sizeof(msg));
    const char* fail = ok ? nullptr : msg;
    uint8_t* buf = static_cast<uint8_t*>(heap_caps_malloc(kChunk, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    if (!buf) buf = static_cast<uint8_t*>(heap_caps_malloc(kChunk, MALLOC_CAP_8BIT));
    if (ok && !buf) {
        ok   = false;
        fail = "OUT OF MEMORY";
    }
    if (ok && !Update.begin(total, U_FLASH)) {
        ok   = false;
        fail = Update.errorString();
    }
    uint32_t done    = 0U;
    uint32_t lastPct = 101U;
    if (ok) {
        File f;
        {
            Spi2Guard guard(true);
            f = SD.open(S3_FW_SD_IMAGE_PATH, FILE_READ);
        }
        if (!f) {
            ok   = false;
            fail = "SD OPEN FAILED";
        }
        while (ok && done < total) {
            size_t n = 0U;
            {
                Spi2Guard guard(true);
                n = f.read(buf, ((total - done) > kChunk) ? kChunk : (total - done));
            }
            if (n == 0U) {
                ok   = false;
                fail = "SD READ FAILED";
                break;
            }
            if (Update.write(buf, n) != n) {
                ok   = false;
                fail = Update.errorString();
                break;
            }
            done += static_cast<uint32_t>(n);
            const uint32_t pct = (done * 100U) / total;
            if (pct != lastPct) {
                lastPct = pct;
                drawProgress(pal, done, total);
            }
        }
        if (f) {
            Spi2Guard guard(true);
            f.close();
        }
    }
    if (ok && !Update.end(true)) {
        ok   = false;
        fail = Update.errorString();
    } else if (!ok && Update.isRunning()) {
        Update.abort();
    }
    if (buf) {
        heap_caps_free(buf);
    }
    {
        Spi2Guard guard(true);
        SD.end();
    }
    if (ok) {
        drawCard(pal, "S3 FIRMWARE UPDATE", "UPDATE OK", "Rebooting into the new firmware...", nullptr, 0x2FB36AUL);
        delay(1200);
    } else {
        drawCard(pal, "S3 FIRMWARE UPDATE", "UPDATE FAILED", fail ? fail : "unknown error",
                 "Current firmware kept - rebooting", 0xE04448UL);
        delay(4000);
    }
    esp_restart();
}
