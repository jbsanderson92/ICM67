#include "usb_sd_app.h"

#include <SPI.h>
#include <SD.h>
#include <atomic>
#include <stdio.h>
#include <string.h>
#include <time.h>

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

#include "../sd_logger.h"
#include "../shared_state.h"
#include "../boot_handoff.h"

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

// Local (FAT-mounted) card stats cached for the renderer
bool     s_localSdOk       = false;
uint64_t s_localCardBytes  = 0ULL;
uint64_t s_localTotalBytes = 0ULL;
uint64_t s_localUsedBytes  = 0ULL;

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

    const bool remounted = sdLoggerRemountAndResumeFromUsb();
    usbSdAppRefreshLocalStats();
    return remounted;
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
    out.localSdOk       = s_localSdOk;
    out.localCardBytes  = s_localCardBytes;
    out.localTotalBytes = s_localTotalBytes;
    out.localUsedBytes  = s_localUsedBytes;
    out.rtcSynced       = icmClockRtcSynced();
}

void usbSdAppRefreshLocalStats() {
    if (s_appOpen.load(std::memory_order_acquire)) return;   // PC owns the raw LBA device
    Spi2Guard guard(true);
    const uint8_t ct = SD.cardType();
    s_localSdOk = (ct != CARD_NONE);
    if (s_localSdOk) {
        s_localCardBytes  = SD.cardSize();
        s_localTotalBytes = SD.totalBytes();
        s_localUsedBytes  = SD.usedBytes();
    } else {
        s_localCardBytes = s_localTotalBytes = s_localUsedBytes = 0ULL;
    }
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
    h = fnvMix(h, snap.localSdOk ? 1U : 0U);
    h = fnvMix(h, static_cast<uint32_t>(snap.localUsedBytes >> 20));
    h = fnvMix(h, snap.rtcSynced ? 1U : 0U);
    h = fnvMix(h, static_cast<uint32_t>(time(nullptr) / 60));   // RTC readout minute
    h = fnvMix(h, themeSeq);
    return h;
}

void usbSdAppDrawScreen(const UsbSdUiDrawArgs& args, uint32_t nowMs) {
    if (!args.sp || !args.pal || !args.font24) return;

    UsbSdAppSnapshot snap{};
    usbSdAppGetSnapshot(nowMs, snap);
    const UiThemePalette& p = *args.pal;
    UiStripSpriteAdapter c(*args.sp, args.stripY, args.stripH, ICM_LCD_WIDTH);

    auto fmtBytes = [](uint64_t b, char* out, size_t cap) {
        if (b >= (1024ULL * 1024ULL * 1024ULL)) {
            snprintf(out, cap, "%.2f GB", static_cast<double>(b) / (1024.0 * 1024.0 * 1024.0));
        } else {
            snprintf(out, cap, "%.1f MB", static_cast<double>(b) / (1024.0 * 1024.0));
        }
    };

    // Row 1: Elevated mount-state status card + recessed DS1339 RTC timestamp well
    const int r1Y = static_cast<int>(args.bodyTopY) + 3;   // 46
    const int r1H = 30;                                    // 46..76
    if (c.intersectsY(r1Y, r1H)) {
        const char* stateTxt = "NO SD CARD";
        uint32_t    stCol    = kColRedBright;
        uint32_t    stFill   = 0x220B0CUL;
        if (!snap.active) {
            if (snap.localSdOk) { stateTxt = "SD READY"; stCol = p.primary; stFill = uiBlendRgb(0x10171CUL, p.card, 120U); }
        } else if (snap.state == USB_SD_STATE_MOUNTED_TO_PC) {
            stateTxt = "USB ACTIVE"; stCol = kColCyan; stFill = 0x0C1920UL;
        } else if (snap.state == USB_SD_STATE_EJECTED_BY_PC) {
            stateTxt = "PC EJECTED"; stCol = kColAmber; stFill = 0x1E1609UL;
        } else {
            stateTxt = "SD NOT READY";
        }
        c.fillRoundRect(8, r1Y, 184, r1H, 5, stFill);
        c.drawRoundRect(8, r1Y, 184, r1H, 5, stCol);
        c.fillRoundRect(11, r1Y + 5, 4, r1H - 10, 2, stCol);
        c.setTextDatum(MC_DATUM);
        c.setTextColor(stCol);
        c.drawString(stateTxt, 102, r1Y + r1H / 2, args.font24);

        char rtcBuf[44];
        if (snap.rtcSynced) {
            const time_t t = time(nullptr);
            struct tm tmv{};
            gmtime_r(&t, &tmv);   // wall time is encoded as UTC epoch (TZ unset)
            snprintf(rtcBuf, sizeof(rtcBuf), "RTC SYNC  %04d-%02d-%02d %02d:%02d",
                     tmv.tm_year + 1900, tmv.tm_mon + 1, tmv.tm_mday, tmv.tm_hour, tmv.tm_min);
        } else {
            snprintf(rtcBuf, sizeof(rtcBuf), "RTC NOT SYNCED (FILE DATES)");
        }
        const uint32_t rtcCol = snap.rtcSynced ? p.primary : kColAmber;
        uiDrawIcmRecessedPanel(c, 198, r1Y, ICM_LCD_WIDTH - 206, r1H, p, nullptr,
                               snap.rtcSynced ? p.line : kColAmber, 5);
        c.setTextDatum(MC_DATUM);
        c.setTextColor(rtcCol);
        c.drawString(rtcBuf, 198 + (ICM_LCD_WIDTH - 206) / 2, r1Y + r1H / 2, &fonts::Font2);
    }

    // Row 2: Recessed storage telemetry panel + FAT volume usage bar
    const int r2Y = r1Y + r1H + 5;   // 81
    const int r2H = 46;              // 81..127
    if (c.intersectsY(r2Y, r2H)) {
        uiDrawIcmRecessedPanel(c, 8, r2Y, ICM_LCD_WIDTH - 16, r2H, p, nullptr, 0U, 7);
        char capBuf[36];
        char tmp[16];
        const uint64_t cap = snap.active ? snap.capacityBytes : snap.localCardBytes;
        if (!snap.supportedBuild) {
            snprintf(capBuf, sizeof(capBuf), "CAPACITY: NEED USB-OTG");
        } else if (cap == 0ULL) {
            snprintf(capBuf, sizeof(capBuf), "CAPACITY: NO CARD");
        } else {
            fmtBytes(cap, tmp, sizeof(tmp));
            snprintf(capBuf, sizeof(capBuf), "CAPACITY %s", tmp);
        }
        c.setTextDatum(ML_DATUM);
        c.setTextColor((cap > 0ULL) ? p.bright : kColAmber);
        c.drawString(capBuf, 18, r2Y + 15, args.font24);

        uint8_t usedPct = 0U;
        char freeBuf[40];
        if (snap.localTotalBytes > 0ULL && snap.localTotalBytes >= snap.localUsedBytes) {
            fmtBytes(snap.localTotalBytes - snap.localUsedBytes, tmp, sizeof(tmp));
            usedPct = static_cast<uint8_t>(min<uint64_t>(100ULL, (snap.localUsedBytes * 100ULL) / snap.localTotalBytes));
            snprintf(freeBuf, sizeof(freeBuf), snap.active ? "FREE %s (%u%% USED)" : "FREE %s · %u%% USED",
                     tmp, static_cast<unsigned>(usedPct));
        } else if (snap.active && snap.sectorCount > 0U) {
            snprintf(freeBuf, sizeof(freeBuf), "RAW LBA · %lu SEC", static_cast<unsigned long>(snap.sectorCount));
            usedPct = 100U;
        } else {
            snprintf(freeBuf, sizeof(freeBuf), "FAT VOLUME --");
        }
        c.setTextDatum(MR_DATUM);
        c.setTextColor(p.primary);
        c.drawString(freeBuf, ICM_LCD_WIDTH - 18, r2Y + 15, &fonts::Font2);

        const uint32_t barCol = (snap.active && snap.localTotalBytes == 0ULL) ? kColCyan
                              : ((usedPct >= 90U) ? kColRedBright : ((usedPct >= 75U) ? kColAmber : p.primary));
        uiDrawIcmProgressBar(c, 18, r2Y + 30, ICM_LCD_WIDTH - 36, 10, usedPct, false, 0U, p, barCol);
    }

    // Row 3: Dual recessed SCSI block I/O telemetry cards with live RD / WR activity pills
    const int r3Y = r2Y + r2H + 5;   // 132
    const int r3H = 44;              // 132..176
    if (c.intersectsY(r3Y, r3H)) {
        auto drawIoCard = [&](int x, const char* title, uint32_t sectors, bool active, uint32_t activeCol, bool showErr) {
            const int w = 228;
            const uint32_t bd = (showErr && snap.ioErrors > 0U) ? kColRed
                              : (active ? activeCol : 0U);
            uiDrawIcmRecessedPanel(c, x, r3Y, w, r3H, p, nullptr, bd, 6);
            if (active) {
                c.fillRoundRect(x + 3, r3Y + 6, 3, r3H - 12, 1, activeCol);
            }
            c.setTextDatum(ML_DATUM);
            c.setTextColor(uiSubtleTextCol(p));
            c.drawString(title, x + 11, r3Y + 12, &fonts::Font2);

            uiDrawIcmPillBadge(c, x + w - 68, r3Y + 4, 60, 16,
                               active ? "ACTIVE" : "IDLE",
                               active ? activeCol : p.card,
                               active ? activeCol : p.line,
                               active ? kColBlack : p.dim,
                               &fonts::Font2, 4);

            char secBuf[28];
            snprintf(secBuf, sizeof(secBuf), "%lu SEC", static_cast<unsigned long>(sectors));
            c.setTextDatum(ML_DATUM);
            c.setTextColor(p.bright);
            c.drawString(secBuf, x + 11, r3Y + 31, args.font24);

            char rhsBuf[24];
            if (showErr && snap.ioErrors > 0U) {
                snprintf(rhsBuf, sizeof(rhsBuf), "ERR %lu", static_cast<unsigned long>(snap.ioErrors));
                c.setTextColor(kColRedBright);
            } else {
                const float mb = (static_cast<float>(sectors) * static_cast<float>(kBlockSize)) / (1024.0f * 1024.0f);
                snprintf(rhsBuf, sizeof(rhsBuf), "%.1f MB", mb);
                c.setTextColor(p.primary);
            }
            c.setTextDatum(MR_DATUM);
            c.drawString(rhsBuf, x + w - 10, r3Y + 31, args.font24);
        };
        drawIoCard(8,   "SCSI READ",  snap.readSectors,  snap.readActive,  p.primary, false);
        drawIoCard(244, "SCSI WRITE", snap.writeSectors, snap.writeActive, kColAmber, true);
    }

    // Row 4: Guidance subtitle
    const int r4Y = r3Y + r3H + 10;   // 186
    if (c.intersectsY(r4Y - 8, 16)) {
        const char* hint = !snap.supportedBuild ? "Rebuild with USB Mode: USB-OTG (TinyUSB)"
                         : (!snap.active ? "Tap ENABLE USB DRIVE to mount SD card on PC"
                         : (snap.ejectedByHost ? "Host ejected volume — safe to tap RECLAIM SD"
                                               : "Safely eject volume on PC before EJECT / BACK"));
        const uint32_t hintCol = !snap.supportedBuild ? kColRed
                               : (!snap.active ? uiSubtleTextCol(p) : (snap.ejectedByHost ? p.primary : kColAmber));
        c.setTextDatum(MC_DATUM);
        c.setTextColor(hintCol);
        c.drawString(hint, ICM_LCD_WIDTH / 2, r4Y, &fonts::Font2);
    }

    // Row 5: Tactile ICM2 ENABLE / EJECT button (exact computeExitBtnRect hitbox preserved)
    const ExitBtnRect btn = computeExitBtnRect(args.bodyTopY, args.bodyBotY);
    if (c.intersectsY(btn.y, btn.h)) {
        const char*   lbl   = "ENABLE USB DRIVE";
        UiActionStyle style = UI_ACT_STYLE_PRIMARY;
        bool          armed = false;

        if (!snap.supportedBuild) {
            lbl   = "USB-OTG BUILD REQUIRED";
            style = UI_ACT_STYLE_DISABLED;
        } else if (!snap.active) {
            lbl   = "ENABLE USB DRIVE";
            style = snap.localSdOk ? UI_ACT_STYLE_PRIMARY : UI_ACT_STYLE_ACCENT;
            armed = false;
        } else if (snap.confirmExitArmed) {
            lbl   = "TAP AGAIN: FORCE EJECT";
            style = UI_ACT_STYLE_DANGER;
            armed = true;
        } else if (snap.state == USB_SD_STATE_EJECTED_BY_PC) {
            lbl   = "RECLAIM SD CARD";
            style = UI_ACT_STYLE_SUCCESS;
            armed = false;
        } else {
            lbl   = "EJECT FROM PC";
            style = UI_ACT_STYLE_WARN;
            armed = false;
        }
        uiDrawIcmActionBtn(c, btn.x, btn.y, btn.w, btn.h, lbl, nullptr,
                           style, armed, p, args.font24, &fonts::Font0, 7);
    }
}

bool usbSdAppHitExitButton(int16_t x, int16_t y, int16_t bodyTopY, int16_t bodyBotY) {
    const ExitBtnRect btn = computeExitBtnRect(bodyTopY, bodyBotY);
    return (x >= (btn.x - 4)) && (x <= (btn.x + btn.w + 4)) &&
           (y >= (btn.y - 2)) && (y <= (btn.y + btn.h + 2));
}
