#include "usb_sd_app.h"

#include <SPI.h>
#include <atomic>
#include <stdio.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

#include "../sd_logger.h"
#include "../shared_state.h"

#include "soc/soc_caps.h"
#include "sdkconfig.h"

#if defined(SOC_USB_OTG_SUPPORTED) && SOC_USB_OTG_SUPPORTED && \
    defined(CONFIG_TINYUSB_ENABLED) && CONFIG_TINYUSB_ENABLED && \
    defined(CONFIG_TINYUSB_MSC_ENABLED) && CONFIG_TINYUSB_MSC_ENABLED && \
    defined(ARDUINO_USB_MODE) && (ARDUINO_USB_MODE == 0)
#define ICM_USB_MSC_AVAILABLE 1
#else
#define ICM_USB_MSC_AVAILABLE 0
#endif

#if ICM_USB_MSC_AVAILABLE
#include "USB.h"
#include "USBMSC.h"
#include "sd_diskio.h"
extern "C" {
#include "diskio.h"
}
#endif

namespace {

constexpr uint16_t kBlockSize          = 512U;
constexpr uint32_t kIoActivityHoldMs   = 250UL;
constexpr uint32_t kConfirmExitWindowMs = 4000UL;

constexpr uint32_t kColBlack       = 0x000000UL;
constexpr uint32_t kColWhite       = 0xFFFFFFUL;
constexpr uint32_t kColAmber       = 0xFFB000UL;
constexpr uint32_t kColRed         = 0xFF3434UL;
constexpr uint32_t kColRedBright   = 0xFF1818UL;
constexpr uint32_t kColEmerald     = 0x18D860UL;
constexpr uint32_t kColCyan        = 0x00C8FFUL;
constexpr uint32_t kColOemCharcoal = 0x181E24UL;
constexpr uint32_t kColOemTopBev   = 0x35414EUL;
constexpr uint32_t kColOemBotBev   = 0x090C10UL;

SemaphoreHandle_t s_blockIoMutex = nullptr;
uint8_t           s_rawPdrv      = 0xFFU;
uint32_t          s_sectorCount  = 0U;
uint8_t           s_sectorBounce[kBlockSize]{};

std::atomic<bool>     s_appOpen{false};
std::atomic<bool>     s_mscMounted{false};
std::atomic<bool>     s_ejectedByHost{false};
std::atomic<uint32_t> s_readSectors{0U};
std::atomic<uint32_t> s_writeSectors{0U};
std::atomic<uint32_t> s_ioErrors{0U};
std::atomic<uint32_t> s_lastReadMs{0U};
std::atomic<uint32_t> s_lastWriteMs{0U};

uint32_t s_confirmArmUntilMs = 0U;

void ensureBlockIoMutex() {
    if (!s_blockIoMutex) {
        s_blockIoMutex = xSemaphoreCreateMutex();
    }
}

uint32_t fnvMix(uint32_t h, uint32_t v) {
    h ^= v;
    h *= 16777619UL;
    return h;
}

#if ICM_USB_MSC_AVAILABLE
// Global USBMSC instance so TinyUSB registers the MSC interface alongside USBCDC
// before app_main() starts the composite USB device stack.
USBMSC s_msc;

struct UsbMscBootPreInit {
    UsbMscBootPreInit() {
        s_msc.vendorID("ICM67");
        s_msc.productID("espTECH32 SD");
        s_msc.productRevision("1.0");
        s_msc.isWritable(false);
        s_msc.mediaPresent(false);
    }
};
UsbMscBootPreInit s_usbMscBootPreInit;

int32_t onMscRead(uint32_t lba, uint32_t offset, void* buffer, uint32_t bufsize) {
    if (!buffer) return -1;
    if (bufsize == 0U) return 0;
    ensureBlockIoMutex();
    if (!s_blockIoMutex || xSemaphoreTake(s_blockIoMutex, portMAX_DELAY) != pdTRUE) {
        return -1;
    }

    int32_t result = -1;
    if (s_mscMounted.load(std::memory_order_acquire) && s_rawPdrv != 0xFFU && s_sectorCount > 0U) {
        const uint64_t cardBytes = static_cast<uint64_t>(s_sectorCount) * kBlockSize;
        const uint64_t startByte = static_cast<uint64_t>(lba) * kBlockSize + static_cast<uint64_t>(offset);
        if (startByte < cardBytes && static_cast<uint64_t>(bufsize) <= (cardBytes - startByte)) {
            uint32_t curLba = static_cast<uint32_t>(startByte / kBlockSize);
            uint32_t curOff = static_cast<uint32_t>(startByte % kBlockSize);
            uint8_t* dst    = static_cast<uint8_t*>(buffer);
            uint32_t rem    = bufsize;
            bool     ok     = true;

            {
                Spi2Guard guard(true);
                if (curOff == 0U && (rem % kBlockSize) == 0U) {
                    const UINT secCnt = static_cast<UINT>(rem / kBlockSize);
                    ok = (disk_read(s_rawPdrv, dst, curLba, secCnt) == RES_OK);
                } else {
                    while (rem > 0U && ok) {
                        if (curOff == 0U && rem >= kBlockSize) {
                            const UINT secCnt = static_cast<UINT>(rem / kBlockSize);
                            ok = (disk_read(s_rawPdrv, dst, curLba, secCnt) == RES_OK);
                            const uint32_t step = static_cast<uint32_t>(secCnt) * kBlockSize;
                            dst    += step;
                            curLba += secCnt;
                            rem    -= step;
                        } else {
                            const uint32_t avail = kBlockSize - curOff;
                            const uint32_t chunk = (rem < avail) ? rem : avail;
                            ok = (disk_read(s_rawPdrv, s_sectorBounce, curLba, 1U) == RES_OK);
                            if (ok) {
                                memcpy(dst, s_sectorBounce + curOff, chunk);
                                dst    += chunk;
                                rem    -= chunk;
                                curOff  = 0U;
                                curLba += 1U;
                            }
                        }
                    }
                }
            }

            if (ok) {
                const uint32_t sectors = (bufsize + kBlockSize - 1U) / kBlockSize;
                s_readSectors.fetch_add(sectors, std::memory_order_relaxed);
                s_lastReadMs.store(millis(), std::memory_order_relaxed);
                result = static_cast<int32_t>(bufsize);
            } else {
                s_ioErrors.fetch_add(1U, std::memory_order_relaxed);
            }
        } else {
            s_ioErrors.fetch_add(1U, std::memory_order_relaxed);
        }
    }

    xSemaphoreGive(s_blockIoMutex);
    return result;
}

int32_t onMscWrite(uint32_t lba, uint32_t offset, uint8_t* buffer, uint32_t bufsize) {
    if (!buffer) return -1;
    if (bufsize == 0U) return 0;
    ensureBlockIoMutex();
    if (!s_blockIoMutex || xSemaphoreTake(s_blockIoMutex, portMAX_DELAY) != pdTRUE) {
        return -1;
    }

    int32_t result = -1;
    if (s_mscMounted.load(std::memory_order_acquire) &&
        !s_ejectedByHost.load(std::memory_order_acquire) &&
        s_rawPdrv != 0xFFU && s_sectorCount > 0U) {
        const uint64_t cardBytes = static_cast<uint64_t>(s_sectorCount) * kBlockSize;
        const uint64_t startByte = static_cast<uint64_t>(lba) * kBlockSize + static_cast<uint64_t>(offset);
        if (startByte < cardBytes && static_cast<uint64_t>(bufsize) <= (cardBytes - startByte)) {
            uint32_t       curLba = static_cast<uint32_t>(startByte / kBlockSize);
            uint32_t       curOff = static_cast<uint32_t>(startByte % kBlockSize);
            const uint8_t* src    = buffer;
            uint32_t       rem    = bufsize;
            bool           ok     = true;

            {
                Spi2Guard guard(true);
                if (curOff == 0U && (rem % kBlockSize) == 0U) {
                    const UINT secCnt = static_cast<UINT>(rem / kBlockSize);
                    ok = (disk_write(s_rawPdrv, src, curLba, secCnt) == RES_OK);
                } else {
                    while (rem > 0U && ok) {
                        if (curOff == 0U && rem >= kBlockSize) {
                            const UINT secCnt = static_cast<UINT>(rem / kBlockSize);
                            ok = (disk_write(s_rawPdrv, src, curLba, secCnt) == RES_OK);
                            const uint32_t step = static_cast<uint32_t>(secCnt) * kBlockSize;
                            src    += step;
                            curLba += secCnt;
                            rem    -= step;
                        } else {
                            const uint32_t avail = kBlockSize - curOff;
                            const uint32_t chunk = (rem < avail) ? rem : avail;
                            ok = (disk_read(s_rawPdrv, s_sectorBounce, curLba, 1U) == RES_OK);
                            if (ok) {
                                memcpy(s_sectorBounce + curOff, src, chunk);
                                ok = (disk_write(s_rawPdrv, s_sectorBounce, curLba, 1U) == RES_OK);
                            }
                            if (ok) {
                                src    += chunk;
                                rem    -= chunk;
                                curOff  = 0U;
                                curLba += 1U;
                            }
                        }
                    }
                }
            }

            if (ok) {
                const uint32_t sectors = (bufsize + kBlockSize - 1U) / kBlockSize;
                s_writeSectors.fetch_add(sectors, std::memory_order_relaxed);
                s_lastWriteMs.store(millis(), std::memory_order_relaxed);
                result = static_cast<int32_t>(bufsize);
            } else {
                s_ioErrors.fetch_add(1U, std::memory_order_relaxed);
            }
        } else {
            s_ioErrors.fetch_add(1U, std::memory_order_relaxed);
        }
    }

    xSemaphoreGive(s_blockIoMutex);
    return result;
}

bool onMscStartStop(uint8_t power_condition, bool start, bool load_eject) {
    (void)power_condition;
    if (load_eject && !start) {
        ensureBlockIoMutex();
        if (s_blockIoMutex && xSemaphoreTake(s_blockIoMutex, pdMS_TO_TICKS(500)) == pdTRUE) {
            if (s_rawPdrv != 0xFFU) {
                Spi2Guard guard(true);
                (void)disk_ioctl(s_rawPdrv, CTRL_SYNC, nullptr);
            }
            s_ejectedByHost.store(true, std::memory_order_release);
            s_msc.mediaPresent(false);
            xSemaphoreGive(s_blockIoMutex);
        } else {
            s_ejectedByHost.store(true, std::memory_order_release);
            s_msc.mediaPresent(false);
        }
    } else if (load_eject && start) {
        if (s_mscMounted.load(std::memory_order_acquire) && s_rawPdrv != 0xFFU) {
            s_ejectedByHost.store(false, std::memory_order_release);
            s_msc.mediaPresent(true);
        }
    }
    return true;
}

bool initRawSdBlockDevice(int spiHz, uint8_t& outPdrv, uint32_t& outSectors) {
    outPdrv    = 0xFFU;
    outSectors = 0U;

    Spi2Guard guard(true);
    const uint8_t pdrv = sdcard_init(PIN_SD_CS, &SPI, spiHz);
    if (pdrv == 0xFFU) {
        return false;
    }

    const DSTATUS st = disk_initialize(pdrv);
    const uint32_t nSec = sdcard_num_sectors(pdrv);
    if ((st & STA_NOINIT) != 0U || nSec == 0U || sdcard_type(pdrv) == CARD_NONE) {
        sdcard_uninit(pdrv);
        return false;
    }

    outPdrv    = pdrv;
    outSectors = nSec;
    return true;
}
#endif // ICM_USB_MSC_AVAILABLE

struct ExitBtnRect {
    int x;
    int y;
    int w;
    int h;
};

ExitBtnRect computeExitBtnRect(int16_t bodyTopY, int16_t bodyBotY) {
    (void)bodyTopY;
    ExitBtnRect r{};
    r.x = 24;
    r.w = ICM_LCD_WIDTH - 48;
    r.h = 40;
    r.y = static_cast<int>(bodyBotY) - r.h - 6;
    return r;
}

class LocalStripDraw {
public:
    LocalStripDraw(LGFX_Sprite& sp, int16_t stripY, int16_t stripH)
        : sp_(sp),
          stripY_(stripY),
          stripH_(stripH),
          clipY0_(stripY),
          clipY1_(static_cast<int16_t>(stripY + stripH)) {
        sp_.setTextSize(1.0f, 1.0f);
        sp_.setClipRect(0, 0, ICM_LCD_WIDTH, stripH_);
    }

    bool intersectsY(int y, int h) const {
        return (h > 0) && ((y + h) > clipY0_) && (y < clipY1_);
    }

    void fillRoundRect(int x, int y, int w, int h, int r, uint32_t col) {
        if (w <= 0 || !intersectsY(y, h)) return;
        sp_.fillRoundRect(x, y - stripY_, w, h, r, col);
    }

    void drawRoundRect(int x, int y, int w, int h, int r, uint32_t col) {
        if (w <= 0 || !intersectsY(y, h)) return;
        sp_.drawRoundRect(x, y - stripY_, w, h, r, col);
    }

    void drawFastHLine(int x, int y, int w, uint32_t col) {
        if (w <= 0 || !intersectsY(y, 1)) return;
        sp_.drawFastHLine(x, y - stripY_, w, col);
    }

    void drawSculptedButton(int x, int y, int w, int h, int r,
                            uint32_t faceCol, uint32_t borderCol, bool pressed, bool activeGlow) {
        fillRoundRect(x + 1, y + 2, w - 2, h - 1, r, kColOemBotBev);
        fillRoundRect(x, y, w, h - 1, r, faceCol);
        const int inset = (r > 2) ? r : 2;
        if (w > inset * 2) {
            drawFastHLine(x + inset, y + 1, w - inset * 2,
                          activeGlow ? kColWhite : (pressed ? kColOemBotBev : kColOemTopBev));
            drawFastHLine(x + inset, y + h - 2, w - inset * 2, kColOemBotBev);
        }
        drawRoundRect(x, y, w, h, r, borderCol);
        if (pressed || activeGlow) {
            drawRoundRect(x + 1, y + 1, w - 2, h - 2, (r > 1) ? (r - 1) : r, borderCol);
        }
    }

    void drawText(const char* txt, int x, int y, const lgfx::IFont* font,
                  uint32_t col, lgfx::textdatum_t datum) {
        if (!txt || txt[0] == '\0') return;
        const int fh = (font == &fonts::Font2) ? 18 : 34;
        if (!intersectsY(y - fh, fh * 2)) return;
        sp_.setFont(font);
        sp_.setTextDatum(datum);
        sp_.setTextColor(col);
        sp_.drawString(txt, x, y - stripY_);
    }

private:
    LGFX_Sprite& sp_;
    int16_t      stripY_;
    int16_t      stripH_;
    int16_t      clipY0_;
    int16_t      clipY1_;
};

} // namespace

bool usbSdAppIsSupportedBuild() {
    return ICM_USB_MSC_AVAILABLE != 0;
}

bool usbSdAppIsActive() {
    return s_appOpen.load(std::memory_order_acquire);
}

UsbSdState usbSdAppEnter() {
    ensureBlockIoMutex();

    s_readSectors.store(0U, std::memory_order_relaxed);
    s_writeSectors.store(0U, std::memory_order_relaxed);
    s_ioErrors.store(0U, std::memory_order_relaxed);
    s_lastReadMs.store(0U, std::memory_order_relaxed);
    s_lastWriteMs.store(0U, std::memory_order_relaxed);
    s_ejectedByHost.store(false, std::memory_order_release);
    s_mscMounted.store(false, std::memory_order_release);
    s_confirmArmUntilMs = 0U;
    s_appOpen.store(true, std::memory_order_release);

#if ICM_USB_MSC_AVAILABLE
    // Step 1: Flush/close ICM67 SD logging and unmount VFS/FAT cleanly
    (void)sdLoggerPauseAndUnmountForUsb();

    // Step 2: Acquire raw 512-byte LBA block access without mounting FatFs
    uint8_t  pdrv    = 0xFFU;
    uint32_t sectors = 0U;
    if (s_blockIoMutex && xSemaphoreTake(s_blockIoMutex, portMAX_DELAY) == pdTRUE) {
        bool ok = initRawSdBlockDevice(static_cast<int>(ICM_SD_SPI_HZ), pdrv, sectors);
        if (!ok) {
            ok = initRawSdBlockDevice(static_cast<int>(ICM_SD_FALLBACK_HZ), pdrv, sectors);
        }
        if (ok) {
            s_rawPdrv     = pdrv;
            s_sectorCount = sectors;
        } else {
            s_rawPdrv     = 0xFFU;
            s_sectorCount = 0U;
        }
        xSemaphoreGive(s_blockIoMutex);
    }

    if (s_rawPdrv == 0xFFU || s_sectorCount == 0U) {
        s_msc.mediaPresent(false);
        return USB_SD_STATE_NOT_READY;
    }

    // Step 3: Initialize USBMSC (USB-IF MSC BOT 1.0 / SCSI SBC-3)
    s_msc.vendorID("ICM67");
    s_msc.productID("espTECH32 SD");
    s_msc.productRevision("1.0");
    s_msc.onRead(onMscRead);
    s_msc.onWrite(onMscWrite);
    s_msc.onStartStop(onMscStartStop);
    s_msc.isWritable(true);

    if (!s_msc.begin(s_sectorCount, kBlockSize)) {
        if (s_blockIoMutex && xSemaphoreTake(s_blockIoMutex, portMAX_DELAY) == pdTRUE) {
            Spi2Guard guard(true);
            sdcard_uninit(s_rawPdrv);
            s_rawPdrv     = 0xFFU;
            s_sectorCount = 0U;
            xSemaphoreGive(s_blockIoMutex);
        }
        s_msc.mediaPresent(false);
        return USB_SD_STATE_NOT_READY;
    }

    s_mscMounted.store(true, std::memory_order_release);
    s_msc.mediaPresent(true);
    USB.manufacturerName("ICM67");
    USB.productName("espTECH32 SD");
    (void)USB.begin();
    return USB_SD_STATE_MOUNTED_TO_PC;
#else
    return USB_SD_STATE_NOT_READY;
#endif
}

UsbSdExitResult usbSdAppRequestExit(uint32_t nowMs) {
    if (s_mscMounted.load(std::memory_order_acquire) &&
        !s_ejectedByHost.load(std::memory_order_acquire)) {
        if (s_confirmArmUntilMs == 0U ||
            static_cast<int32_t>(nowMs - s_confirmArmUntilMs) >= 0) {
            s_confirmArmUntilMs = nowMs + kConfirmExitWindowMs;
            return USB_SD_EXIT_NEEDS_CONFIRM;
        }
    }

    return usbSdAppForceExitAndRemount() ? USB_SD_EXIT_DONE_OK : USB_SD_EXIT_DONE_NO_SD;
}

bool usbSdAppForceExitAndRemount() {
    ensureBlockIoMutex();

#if ICM_USB_MSC_AVAILABLE
    s_msc.mediaPresent(false);

    if (s_blockIoMutex && xSemaphoreTake(s_blockIoMutex, portMAX_DELAY) == pdTRUE) {
        if (s_rawPdrv != 0xFFU) {
            Spi2Guard guard(true);
            (void)disk_ioctl(s_rawPdrv, CTRL_SYNC, nullptr);
        }
        s_mscMounted.store(false, std::memory_order_release);
        s_msc.end();
        s_msc.vendorID("ICM67");
        s_msc.productID("espTECH32 SD");
        s_msc.productRevision("1.0");
        s_msc.isWritable(false);
        s_msc.mediaPresent(false);
        xSemaphoreGive(s_blockIoMutex);
    } else {
        s_mscMounted.store(false, std::memory_order_release);
        s_msc.end();
    }

    // Settle delay so USB host observes SCSI LUN removal before SD is reclaimed locally
    vTaskDelay(pdMS_TO_TICKS(200));

    if (s_blockIoMutex && xSemaphoreTake(s_blockIoMutex, portMAX_DELAY) == pdTRUE) {
        if (s_rawPdrv != 0xFFU) {
            Spi2Guard guard(true);
            sdcard_uninit(s_rawPdrv);
            s_rawPdrv = 0xFFU;
        }
        s_sectorCount = 0U;
        xSemaphoreGive(s_blockIoMutex);
    }

    s_ejectedByHost.store(false, std::memory_order_release);
    s_confirmArmUntilMs = 0U;
    s_appOpen.store(false, std::memory_order_release);

    return sdLoggerRemountAndResumeFromUsb();
#else
    s_confirmArmUntilMs = 0U;
    s_appOpen.store(false, std::memory_order_release);
    return sdEnsureMounted();
#endif
}

void usbSdAppTick(uint32_t nowMs) {
    if (s_confirmArmUntilMs != 0U &&
        static_cast<int32_t>(nowMs - s_confirmArmUntilMs) >= 0) {
        s_confirmArmUntilMs = 0U;
    }
}

void usbSdAppGetSnapshot(uint32_t nowMs, UsbSdAppSnapshot& out) {
    out.supportedBuild = usbSdAppIsSupportedBuild();
    out.active         = s_appOpen.load(std::memory_order_acquire);
    out.sectorCount    = s_sectorCount;
    out.sectorSize     = kBlockSize;
    out.capacityBytes  = static_cast<uint64_t>(s_sectorCount) * kBlockSize;
    out.readSectors    = s_readSectors.load(std::memory_order_relaxed);
    out.writeSectors   = s_writeSectors.load(std::memory_order_relaxed);
    out.ioErrors       = s_ioErrors.load(std::memory_order_relaxed);
    out.ejectedByHost  = s_ejectedByHost.load(std::memory_order_acquire);

    const bool mscReady = s_mscMounted.load(std::memory_order_acquire) && (s_sectorCount > 0U);
    if (!mscReady) {
        out.state = USB_SD_STATE_NOT_READY;
    } else if (out.ejectedByHost) {
        out.state = USB_SD_STATE_EJECTED_BY_PC;
    } else {
        out.state = USB_SD_STATE_MOUNTED_TO_PC;
    }

    const uint32_t lr = s_lastReadMs.load(std::memory_order_relaxed);
    const uint32_t lw = s_lastWriteMs.load(std::memory_order_relaxed);
    out.readActive    = (lr != 0U) && ((nowMs - lr) < kIoActivityHoldMs);
    out.writeActive   = (lw != 0U) && ((nowMs - lw) < kIoActivityHoldMs);
    out.confirmExitArmed = (s_confirmArmUntilMs != 0U) &&
                           (static_cast<int32_t>(nowMs - s_confirmArmUntilMs) < 0);
}

uint32_t usbSdAppComputeUiHash(uint32_t nowMs, uint32_t themeSeq) {
    UsbSdAppSnapshot snap{};
    usbSdAppGetSnapshot(nowMs, snap);
    uint32_t h = 2166136261UL;
    h = fnvMix(h, snap.supportedBuild ? 1U : 0U);
    h = fnvMix(h, snap.active ? 1U : 0U);
    h = fnvMix(h, static_cast<uint32_t>(snap.state));
    h = fnvMix(h, snap.sectorCount);
    h = fnvMix(h, snap.readSectors);
    h = fnvMix(h, snap.writeSectors);
    h = fnvMix(h, snap.ioErrors);
    h = fnvMix(h, snap.readActive ? 1U : 0U);
    h = fnvMix(h, snap.writeActive ? 1U : 0U);
    h = fnvMix(h, snap.confirmExitArmed ? 1U : 0U);
    h = fnvMix(h, themeSeq);
    return h;
}

void usbSdAppDrawScreen(const UsbSdUiDrawArgs& args, uint32_t nowMs) {
    if (!args.sp || !args.pal || !args.font24) return;

    UsbSdAppSnapshot snap{};
    usbSdAppGetSnapshot(nowMs, snap);
    const UiThemePalette& p = *args.pal;
    LocalStripDraw c(*args.sp, args.stripY, args.stripH);

    // Row 1: Live USB/SCSI state badge + Detected card capacity
    const int r1Y = static_cast<int>(args.bodyTopY) + 4;
    const int r1H = 30;
    if (c.intersectsY(r1Y, r1H)) {
        const char* stateTxt = "SD NOT READY";
        uint32_t    stFill   = 0x2C0808UL;
        uint32_t    stBorder = kColRedBright;
        uint32_t    stText   = kColRedBright;
        if (snap.state == USB_SD_STATE_MOUNTED_TO_PC) {
            stateTxt = "MOUNTED TO PC";
            stFill   = 0x092412UL;
            stBorder = kColEmerald;
            stText   = kColEmerald;
        } else if (snap.state == USB_SD_STATE_EJECTED_BY_PC) {
            stateTxt = "EJECTED BY PC";
            stFill   = 0x08222CUL;
            stBorder = kColCyan;
            stText   = kColCyan;
        }

        c.fillRoundRect(10, r1Y, 232, r1H, 6, stFill);
        c.drawRoundRect(10, r1Y, 232, r1H, 6, stBorder);
        c.drawText(stateTxt, 126, r1Y + r1H / 2, args.font24, stText, MC_DATUM);

        c.fillRoundRect(250, r1Y, 220, r1H, 6, p.card);
        c.drawRoundRect(250, r1Y, 220, r1H, 6, p.line);

        char capBuf[24];
        if (!snap.supportedBuild) {
            snprintf(capBuf, sizeof(capBuf), "NEED OTG");
        } else if (snap.capacityBytes == 0ULL) {
            snprintf(capBuf, sizeof(capBuf), "NO CARD");
        } else if (snap.capacityBytes >= (1024ULL * 1024ULL * 1024ULL)) {
            const float gb = static_cast<float>(snap.capacityBytes) / (1024.0f * 1024.0f * 1024.0f);
            snprintf(capBuf, sizeof(capBuf), "%.2f GB", gb);
        } else {
            const float mb = static_cast<float>(snap.capacityBytes) / (1024.0f * 1024.0f);
            snprintf(capBuf, sizeof(capBuf), "%.1f MB", mb);
        }
        c.drawText(capBuf, 260, r1Y + r1H / 2, args.font24,
                   (snap.capacityBytes > 0ULL) ? p.bright : kColAmber, ML_DATUM);
        c.drawText(snap.supportedBuild ? "512B LBA" : "USB_MODE=0",
                   462, r1Y + r1H / 2, &fonts::Font2, p.dim, MR_DATUM);
    }

    // Row 2: Live READ / WRITE sector counter cards with activity pills
    const int r2Y = r1Y + r1H + 5;
    const int r2H = 56;
    if (c.intersectsY(r2Y, r2H)) {
        auto drawIoCard = [&](int x, const char* title, uint32_t sectors,
                              bool active, uint32_t activeCol) {
            const int w = 224;
            c.fillRoundRect(x, r2Y, w, r2H, 6, p.panel);
            c.drawRoundRect(x, r2Y, w, r2H, 6, active ? activeCol : p.line);

            c.drawText(title, x + 10, r2Y + 12, &fonts::Font2, p.dim, ML_DATUM);

            const int pillX = x + w - 68;
            const int pillY = r2Y + 5;
            c.fillRoundRect(pillX, pillY, 60, 16, 4, active ? activeCol : p.card);
            if (!active) {
                c.drawRoundRect(pillX, pillY, 60, 16, 4, p.line);
            }
            c.drawText(active ? "ACTIVE" : "IDLE", pillX + 30, pillY + 8, &fonts::Font2,
                       active ? kColBlack : p.dim, MC_DATUM);

            char secBuf[24];
            snprintf(secBuf, sizeof(secBuf), "%lu SEC", static_cast<unsigned long>(sectors));
            c.drawText(secBuf, x + 10, r2Y + 41, args.font24, p.bright, ML_DATUM);

            const float mb = (static_cast<float>(sectors) * static_cast<float>(kBlockSize)) / (1024.0f * 1024.0f);
            char mbBuf[16];
            snprintf(mbBuf, sizeof(mbBuf), "%.1fMB", mb);
            c.drawText(mbBuf, x + w - 10, r2Y + 41, &fonts::Font2, p.primary, MR_DATUM);
        };

        drawIoCard(10,  "READ",  snap.readSectors,  snap.readActive,  kColEmerald);
        drawIoCard(246, "WRITE", snap.writeSectors, snap.writeActive, kColAmber);
    }

    // Row 3: Reminder line
    const int r3Y = r2Y + r2H + 11;
    if (c.intersectsY(r3Y - 10, 20)) {
        const char* hint = !snap.supportedBuild
                               ? "Rebuild with USB Mode: USB-OTG (TinyUSB)"
                               : (snap.ejectedByHost
                                      ? "Safe to unmount - Windows ejected volume"
                                      : "Safely eject drive in Windows before exiting");
        const uint32_t hintCol = !snap.supportedBuild ? kColRed
                               : (snap.ejectedByHost ? kColEmerald : kColAmber);
        c.drawText(hint, ICM_LCD_WIDTH / 2, r3Y, &fonts::Font2, hintCol, MC_DATUM);
    }

    // Row 4: UNMOUNT & EXIT button (two-tap confirmation if host has not ejected)
    const ExitBtnRect btn = computeExitBtnRect(args.bodyTopY, args.bodyBotY);
    if (c.intersectsY(btn.y, btn.h)) {
        const bool canCleanExit = (snap.state != USB_SD_STATE_MOUNTED_TO_PC);
        const uint32_t faceCol  = snap.confirmExitArmed ? 0x3A0A0AUL
                                : (canCleanExit ? p.primary : kColOemCharcoal);
        const uint32_t bdCol    = snap.confirmExitArmed ? kColRed
                                : (canCleanExit ? kColWhite : kColAmber);
        const uint32_t txtCol   = snap.confirmExitArmed ? kColWhite
                                : (canCleanExit ? p.onPrimary : kColWhite);
        const char* lbl         = snap.confirmExitArmed
                                      ? "TAP AGAIN: UNMOUNT & EXIT"
                                      : "UNMOUNT & EXIT";
        c.drawSculptedButton(btn.x, btn.y, btn.w, btn.h, 7,
                             faceCol, bdCol, snap.confirmExitArmed,
                             snap.confirmExitArmed || canCleanExit);
        c.drawText(lbl, btn.x + btn.w / 2, btn.y + btn.h / 2,
                   args.font24, txtCol, MC_DATUM);
    }
}

bool usbSdAppHitExitButton(int16_t x, int16_t y, int16_t bodyTopY, int16_t bodyBotY) {
    const ExitBtnRect btn = computeExitBtnRect(bodyTopY, bodyBotY);
    return (x >= (btn.x - 4)) && (x <= (btn.x + btn.w + 4)) &&
           (y >= (btn.y - 2)) && (y <= (btn.y + btn.h + 2));
}
