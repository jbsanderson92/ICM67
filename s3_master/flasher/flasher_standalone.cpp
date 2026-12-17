// =============================================================================
// flasher/flasher_standalone.cpp - Standalone soft-reboot SD FLASHER (targetMode 1)
// -----------------------------------------------------------------------------
// Boots ONLY: display + backlight, FT5x06 touch, exclusive microSD (no sd_logger),
// and a minimal S3 <-> C6 UART router that keeps Flash-Safe asserted on both C6
// nodes (works even when the user had DEBUG: ON - PASSIVE MODE selected, because
// the flasher's raw diagnostic TX path is gated by Flash-Safe, not by the ICM
// emulation mode). On exit Flash-Safe is released, logs/dumps are already closed
// by the engine, SD is unmounted and the S3 soft-reboots back into ICM67.
// =============================================================================
#include <Arduino.h>
#include <SD.h>

#include "../user_config.h"
#include "../shared_protocol.h"
#include "../common/icm_link.h"
#include "../shared_state.h"
#include "../user_sd_config.h"
#include "../games/game_boot.h"
#include "../icm2_coexist.h"
#include "flasher_engine.h"
#include "flasher_pkg.h"
#include "flasher_transport.h"

namespace {

using sa::kW;
using sa::kH;

IcmRouter*            s_fsRouter        = nullptr;
volatile uint32_t     s_fsC2LastMs      = 0;    // C6_2 I-Bus node
volatile uint32_t     s_fsC1LastMs      = 0;    // C6_1 P-Bus/HPD node
volatile bool         s_fsC2Seen        = false;
volatile bool         s_fsC1Seen        = false;
volatile bool         s_fsReleaseSafe   = false;  // true -> heartbeats WITHOUT Flash-Safe
IcmCanLogBatchPayload s_fsBatch{};
VehicleStateSnapshot  s_fsSnap{};

void fsOnPacket(const IcmPacketHeader& hdr, const uint8_t* payload, void* ctx) {
    (void)ctx;
    const uint32_t now   = millis();
    const bool relayed   = (ICM_GET_FLAGS(hdr.ver_flags) & ICM_FLAG_RELAYED) != 0U;
    if (hdr.src_node == ICM_NODE_C6_IBUS_RTC) {
        s_fsC2LastMs = now;
        s_fsC2Seen   = true;
    } else if (hdr.src_node == ICM_NODE_C6_PBUS_HPD) {
        s_fsC1LastMs = now;
        s_fsC1Seen   = true;
        if (relayed) {
            s_fsC2LastMs = now;
            s_fsC2Seen   = true;
        }
    }
    switch (hdr.msg_type) {
        case ICM_MSG_CAN_TX_ACK:
            if (hdr.payload_len == sizeof(IcmCanTxAckPayload)) {
                IcmCanTxAckPayload ack{};
                memcpy(&ack, payload, sizeof(ack));
                flasherOnCanTxAck(ack);
            }
            break;
        case ICM_MSG_CAN_BITRATE:
            flasherOnBitrateReply(payload, hdr.payload_len);
            break;
        case ICM_MSG_CAN_LOG_BATCH:
            if (hdr.payload_len >= 6U) {
                memcpy(&s_fsBatch, payload, hdr.payload_len > sizeof(s_fsBatch) ? sizeof(s_fsBatch) : hdr.payload_len);
                const uint8_t cnt = (s_fsBatch.count > ICM_CAN_BATCH_MAX_RECORDS) ? ICM_CAN_BATCH_MAX_RECORDS : s_fsBatch.count;
                for (uint8_t i = 0; i < cnt; i++) {
                    CanLogRecord rec{};
                    rec.ts_ms  = s_fsBatch.base_ts_ms + s_fsBatch.records[i].dt_ms;
                    rec.can_id = ICM_UNPACK_CAN_ID(s_fsBatch.records[i].id_dlc_flags);
                    rec.bus_id = s_fsBatch.bus_id;
                    rec.dlc    = ICM_UNPACK_CAN_DLC(s_fsBatch.records[i].id_dlc_flags);
                    if (rec.dlc > 8U) rec.dlc = 8U;
                    rec.flags  = ICM_UNPACK_SELF_TX(s_fsBatch.records[i].id_dlc_flags) ? ICM_CAN_FLAG_SELF_TX : ICM_CAN_FLAG_NONE;
                    memcpy(rec.data, s_fsBatch.records[i].data, 8U);
                    flasherOnCanRecord(rec);
                    if (rec.bus_id == ICM_BUS_IBUS && (rec.flags & ICM_CAN_FLAG_SELF_TX) == 0U &&
                        (rec.can_id == 0x247U || rec.can_id == 0x101U)) {
                        icm2CoexistTeeToolIbusTx(rec.can_id, rec.dlc, rec.data);
                    }
                }
            }
            break;
        case ICM_MSG_CAN_FRAME:
            if (hdr.payload_len == sizeof(IcmCanFramePayload)) {
                IcmCanFramePayload f{};
                memcpy(&f, payload, sizeof(f));
                CanLogRecord rec{};
                rec.ts_ms  = f.ts_ms;
                rec.can_id = f.can_id;
                rec.bus_id = f.bus_id;
                rec.dlc    = (f.dlc > 8U) ? 8U : f.dlc;
                rec.flags  = f.frame_flags;
                memcpy(rec.data, f.data, 8U);
                flasherOnCanRecord(rec);
                if (rec.bus_id == ICM_BUS_IBUS && (rec.flags & ICM_CAN_FLAG_SELF_TX) == 0U &&
                    (rec.can_id == 0x247U || rec.can_id == 0x101U)) {
                    icm2CoexistTeeToolIbusTx(rec.can_id, rec.dlc, rec.data);
                }
            }
            break;
        case ICM_MSG_TELEM_PBUS:
            if (hdr.payload_len >= 19U) {
                IcmTelemPbusPayload tp{};
                memcpy(&tp, payload, min<size_t>(hdr.payload_len, sizeof(tp)));
                if (tp.pbus_ok != 0U) {
                    s_fsSnap.rpm         = tp.rpm;
                    s_fsSnap.speedKph10  = tp.speed_kph10;
                    s_fsSnap.lastTelemMs = (now == 0U) ? 1U : now;
                }
            }
            break;
        case ICM_MSG_TELEM_FULL:
            if (hdr.payload_len >= 44U) {
                IcmTelemFullPayload tf{};
                memcpy(&tf, payload, min<size_t>(hdr.payload_len, sizeof(tf)));
                if (tf.pbus_ok != 0U || tf.ibus_ok != 0U) {
                    s_fsSnap.rpm         = tf.rpm;
                    s_fsSnap.speedKph10  = tf.speed_kph10;
                    s_fsSnap.lastTelemMs = (now == 0U) ? 1U : now;
                }
            }
            break;
        default:
            break;
    }
}

// Core 0 UART owner: router RX/TX, flasher UART service, Flash-Safe heartbeat, link snapshot.
void fsUartTask(void* arg) {
    (void)arg;
    uint32_t lastHbMs   = 0;
    uint32_t lastSnapMs = 0;
    uint8_t  prevMask   = 0xFFU;
    for (;;) {
        s_fsRouter->poll(fsOnPacket, nullptr);
        flasherServiceUart(*s_fsRouter);
        if (!s_fsReleaseSafe) {
            icm2CoexistTick(true, true);
        }
        s_fsRouter->serviceTx();

        const uint32_t now = millis();
        const bool flashSafe = !s_fsReleaseSafe;
        const uint8_t mask = static_cast<uint8_t>(
            (flasherBusStreamWanted(ICM_BUS_PBUS) ? ICM_HB_FLG_STREAM_PBUS : 0U) |
            (flasherBusStreamWanted(ICM_BUS_IBUS) ? ICM_HB_FLG_STREAM_IBUS : 0U) |
            (flashSafe ? ICM_HB_FLG_FLASH_SAFE : 0U));
        if (mask != prevMask || (now - lastHbMs) >= 250UL) {
            prevMask = mask;
            lastHbMs = now;
            IcmHeartbeatPayload hb{};
            hb.uptime_ms    = now;
            hb.status_flags = static_cast<uint8_t>((sa::sdReady() ? ICM_HB_FLG_BUS_OK : 0U) | ICM_HB_FLG_PEER_OK | mask);
            hb.uart_drops   = s_fsRouter->uartDrops() + s_fsRouter->seqDrops();
            hb.crc_errors   = static_cast<uint16_t>(s_fsRouter->crcErrors() > 0xFFFFU ? 0xFFFFU : s_fsRouter->crcErrors());
            s_fsRouter->send(ICM_NODE_BROADCAST, ICM_MSG_HEARTBEAT, ICM_FLAG_HIGH_PRIO, &hb, sizeof(hb));
        }
        if ((now - lastSnapMs) >= 50UL) {
            lastSnapMs = now;
            s_fsSnap.c2LinkOk   = s_fsC2Seen && (now - s_fsC2LastMs) <= VehicleStateSnapshot::ICM_NODE_LINK_TIMEOUT_MS;
            s_fsSnap.c1LinkOk   = s_fsC1Seen && (now - s_fsC1LastMs) <= VehicleStateSnapshot::ICM_NODE_LINK_TIMEOUT_MS;
            s_fsSnap.c2LastRxMs = s_fsC2LastMs;
            s_fsSnap.c1LastRxMs = s_fsC1LastMs;
            s_fsSnap.sdReady    = sa::sdReady();
            writeSnapshot(s_fsSnap);
        }
        vTaskDelay(pdMS_TO_TICKS(1));
    }
}

// ---- UI -------------------------------------------------------------------------------------
enum FsView : uint8_t { FSV_PKG = 0, FSV_RUN, FSV_RESULT };

constexpr int16_t kCardX = 56, kCardY = 52, kCardW = 368, kCardH = 150;
constexpr int16_t kBtnY1 = 210, kBtnY2 = 264, kBtnH = 48;

struct FsTouch {
    bool     down   = false;
    int16_t  x0 = 0, y0 = 0, x1 = 0, y1 = 0;
    uint32_t t0     = 0;
};

// Returns 0 none, 1 tap (x/y), 2 swipe left, 3 swipe right.
uint8_t fsPollGesture(FsTouch& t, int16_t& x, int16_t& y) {
    sa::TouchPt p[1];
    const uint8_t n = sa::readTouch(p, 1U);
    if (n > 0U) {
        if (!t.down) {
            t.down = true;
            t.x0 = p[0].x; t.y0 = p[0].y;
            t.t0 = millis();
        }
        t.x1 = p[0].x; t.y1 = p[0].y;
        return 0U;
    }
    if (!t.down) return 0U;
    t.down = false;
    const int dx = t.x1 - t.x0;
    const int dy = t.y1 - t.y0;
    x = t.x0; y = t.y0;
    if (abs(dx) >= 70 && abs(dx) > abs(dy) * 2) return (dx < 0) ? 2U : 3U;
    if ((dx * dx + dy * dy) <= 24 * 24 && (millis() - t.t0) < 900UL) return 1U;
    return 0U;
}

void fsLinkBadges(lgfx::LovyanGFX& g) {
    VehicleStateSnapshot s{};
    readSnapshot(s);
    g.setFont(&fonts::FreeSansBold9pt7b);
    g.setTextDatum(MC_DATUM);
    const uint32_t cP = s.c1LinkOk ? sa::kColGreen : sa::kColRed;
    const uint32_t cI = s.c2LinkOk ? sa::kColGreen : sa::kColRed;
    g.fillRoundRect(kW - 148, TOP_CROP_PIXELS + 4, 68, 22, 5, cP);
    g.fillRoundRect(kW - 74, TOP_CROP_PIXELS + 4, 68, 22, 5, cI);
    g.setTextColor(TFT_WHITE);
    g.drawString(s.c1LinkOk ? "P OK" : "P OFF", kW - 114, TOP_CROP_PIXELS + 15);
    g.drawString(s.c2LinkOk ? "I OK" : "I OFF", kW - 40, TOP_CROP_PIXELS + 15);
}

void fsDrawPkg(int idx, bool armedProgram, const char* note) {
    Spi2Guard guard(false);
    auto& g = sa::tft();
    g.fillScreen(sa::kColBg);
    sa::drawHeader(g, "SD FLASHER", 0x7A1E22UL);
    fsLinkBadges(g);
    FlashPackageManager& pm = flasherPkgManager();
    const int cnt = static_cast<int>(pm.count());
    g.fillRoundRect(kCardX, kCardY, kCardW, kCardH, 10, sa::kColPanel);
    g.drawRoundRect(kCardX, kCardY, kCardW, kCardH, 10, sa::kColLine);
    if (cnt == 0 || !sa::sdReady()) {
        g.setTextDatum(MC_DATUM);
        g.setTextColor(sa::kColText);
        g.setFont(&fonts::FreeSansBold12pt7b);
        g.drawString(sa::sdReady() ? "NO PACKAGES" : "NO SD CARD", kW / 2, kCardY + 52);
        g.setFont(&fonts::FreeSans9pt7b);
        g.setTextColor(sa::kColDim);
        g.drawString(sa::sdReady() ? "Copy packages to /FLASHER/<pkg>/manifest.json" : "Insert the microSD card and RESCAN",
                     kW / 2, kCardY + 94);
    } else {
        const FlashManifest* m = pm.get(static_cast<size_t>(idx));
        char line[96];
        g.setTextDatum(TL_DATUM);
        g.setFont(&fonts::FreeSansBold12pt7b);
        g.setTextColor(sa::kColText);
        g.drawString(m ? m->title : "?", kCardX + 12, kCardY + 10);
        g.setFont(&fonts::FreeSans9pt7b);
        g.setTextColor(sa::kColDim);
        if (m) {
            snprintf(line, sizeof(line), "Module: %s   Part: %s", m->module, m->partNumber);
            g.drawString(line, kCardX + 12, kCardY + 44);
            snprintf(line, sizeof(line), "Version: %s   ID: %s", m->version, m->id);
            g.drawString(line, kCardX + 12, kCardY + 68);
            snprintf(line, sizeof(line), "%s  tx=0x%03lX  rx=0x%03lX", m->transport.bus,
                     static_cast<unsigned long>(m->transport.txId), static_cast<unsigned long>(m->transport.rxId));
            g.drawString(line, kCardX + 12, kCardY + 92);
        }
        snprintf(line, sizeof(line), "%d / %d   (swipe or < >)", idx + 1, cnt);
        g.setTextDatum(BC_DATUM);
        g.drawString(line, kW / 2, kCardY + kCardH - 6);
    }
    sa::drawButton(g, 4, kCardY + 40, 46, 70, "<", sa::kColPanel, sa::kColText);
    sa::drawButton(g, kW - 50, kCardY + 40, 46, 70, ">", sa::kColPanel, sa::kColText);

    const bool ok = (cnt > 0) && sa::sdReady();
    const uint32_t dis = 0x2A3038UL;
    sa::drawButton(g, 8, kBtnY1, 148, kBtnH, "DRY RUN", ok ? sa::kColAccent : dis, TFT_WHITE);
    sa::drawButton(g, 166, kBtnY1, 148, kBtnH, "READ / BACKUP", ok ? 0x2F8F5BUL : dis, TFT_WHITE);
    sa::drawButton(g, 324, kBtnY1, 148, kBtnH, armedProgram ? "CONFIRM!" : "PROGRAM",
                   ok ? (armedProgram ? sa::kColAmber : sa::kColRed) : dis, TFT_WHITE);
    sa::drawButton(g, 8, kBtnY2, 148, kBtnH, "RESCAN", sa::kColPanel, sa::kColText);
    sa::drawButton(g, 166, kBtnY2, 306, kBtnH, "EXIT TO ICM67", 0x55606BUL, TFT_WHITE);
    if (note && note[0]) {
        const bool isBlock = (strncmp(note, "FLASHER BLOCKED", 15) == 0);
        if (isBlock) {
            g.fillRoundRect(8, kBtnY1 - 24, kW - 16, 22, 4, sa::kColRed);
            g.setFont(&fonts::FreeSans9pt7b);
            g.setTextDatum(MC_DATUM);
            g.setTextColor(TFT_WHITE);
            g.drawString(note, kW / 2, kBtnY1 - 13);
        } else {
            g.setFont(&fonts::FreeSans9pt7b);
            g.setTextDatum(BC_DATUM);
            g.setTextColor(sa::kColAmber);
            g.fillRect(0, kBtnY1 - 8, kW, 1, sa::kColBg);
            g.drawString(note, kW / 2, kBtnY1 - 1);
        }
    }
}

void fsDrawRun(const FlashProgressSnapshot& s, bool full) {
    Spi2Guard guard(false);
    auto& g = sa::tft();
    if (full) {
        g.fillScreen(sa::kColBg);
        sa::drawHeader(g, "FLASHER RUNNING", 0x7A1E22UL);
        sa::drawButton(g, 140, 252, 200, 54, "ABORT", sa::kColRed, TFT_WHITE);
    }
    fsLinkBadges(g);
    g.fillRect(0, 56, kW, 186, sa::kColBg);
    g.setTextDatum(TL_DATUM);
    g.setTextColor(sa::kColText);
    g.setFont(&fonts::FreeSansBold12pt7b);
    g.drawString(s.stageLabel, 16, 62);
    g.drawRoundRect(16, 100, kW - 32, 34, 6, sa::kColLine);
    const int fillW = ((kW - 36) * (s.percent > 100U ? 100U : s.percent)) / 100;
    g.fillRoundRect(18, 102, fillW, 30, 5, sa::kColAccent);
    char pct[16];
    snprintf(pct, sizeof(pct), "%u %%", static_cast<unsigned>(s.percent));
    g.setTextDatum(MC_DATUM);
    g.drawString(pct, kW / 2, 117);
    g.setFont(&fonts::FreeSans9pt7b);
    g.setTextDatum(TL_DATUM);
    g.setTextColor(sa::kColDim);
    g.drawString(s.statusText, 16, 148);
    char line[64];
    snprintf(line, sizeof(line), "%lu / %lu bytes   %lus", static_cast<unsigned long>(s.bytesDone),
             static_cast<unsigned long>(s.bytesTotal), static_cast<unsigned long>(s.elapsedMs / 1000UL));
    g.drawString(line, 16, 176);
}

void fsDrawResult(const FlashProgressSnapshot& s) {
    Spi2Guard guard(false);
    auto& g = sa::tft();
    g.fillScreen(sa::kColBg);
    sa::drawHeader(g, s.success ? "FLASHER: SUCCESS" : "FLASHER: FAILED", s.success ? 0x1F7A45UL : sa::kColRed);
    g.setTextDatum(TL_DATUM);
    g.setFont(&fonts::FreeSans9pt7b);
    g.setTextColor(sa::kColText);
    g.drawString(s.statusText, 14, 60);
    g.setTextColor(sa::kColDim);
    if (s.outputPath[0]) { g.drawString("Output:", 14, 96);  g.drawString(s.outputPath, 90, 96); }
    if (s.logPath[0])    { g.drawString("Log:", 14, 122);    g.drawString(s.logPath, 90, 122); }
    if (s.lastNrc != 0U) {
        char nrc[32];
        snprintf(nrc, sizeof(nrc), "Last NRC: 0x%02X", static_cast<unsigned>(s.lastNrc));
        g.drawString(nrc, 14, 148);
    }
    if (s.ecuMayBeInBoot) {
        g.setTextColor(sa::kColAmber);
        g.drawString("WARNING: ECU may be in boot mode - retry PROGRAM before key-off.", 14, 176);
    }
    sa::drawButton(g, 140, 252, 200, 54, "DONE", sa::kColAccent, TFT_WHITE);
}

void fsExit() {
    // Release Flash-Safe on both C6s (several heartbeats without the flag), then reboot.
    s_fsReleaseSafe = true;
    {
        Spi2Guard guard(false);
        auto& g = sa::tft();
        g.fillScreen(TFT_BLACK);
        g.setTextDatum(MC_DATUM);
        g.setTextColor(TFT_WHITE);
        g.setFont(&fonts::FreeSans12pt7b);
        g.drawString("RELEASING FLASH-SAFE...", kW / 2, kH / 2);
    }
    delay(1200);
    flasherPkgManager().releaseBuffers();
    sa::exitToIcm67();
}

void fsUiTask(void* arg) {
    (void)arg;
    FlashPackageManager& pm = flasherPkgManager();
    if (sa::sdReady()) {
        userSdConfigLoadOrCreate();   // /user_config.json security_keys table
        pm.scan();
    }
    int      idx        = 0;
    FsView   view       = FSV_PKG;
    bool     redraw     = true;
    bool     armed      = false;
    uint32_t armedMs    = 0;
    uint32_t lastBadge  = 0;
    uint32_t lastSeq    = 0xFFFFFFFFUL;
    char     note[96]   = "";
    FsTouch  touch;
    FlashProgressSnapshot snap{};
    sa::waitRelease();

    for (;;) {
        const uint32_t now = millis();
        int16_t x = 0, y = 0;
        const uint8_t gest = fsPollGesture(touch, x, y);
        const int cnt = static_cast<int>(pm.count());
        const bool ready = cnt > 0 && sa::sdReady();

        if (view == FSV_PKG) {
            if (armed && (now - armedMs) > 3000UL) { armed = false; redraw = true; }
            if (redraw) { redraw = false; fsDrawPkg(idx, armed, note); lastBadge = now; }
            else if ((now - lastBadge) >= 1000UL) {
                lastBadge = now;
                Spi2Guard guard(false);
                fsLinkBadges(sa::tft());
            }
            if ((gest == 2U || (gest == 1U && sa::hit(x, y, kW - 50, kCardY + 40, 46, 70))) && cnt > 0) {
                idx = (idx + 1) % cnt; armed = false; note[0] = '\0'; redraw = true;
            } else if ((gest == 3U || (gest == 1U && sa::hit(x, y, 4, kCardY + 40, 46, 70))) && cnt > 0) {
                idx = (idx + cnt - 1) % cnt; armed = false; note[0] = '\0'; redraw = true;
            } else if (gest == 1U) {
                FlashMode mode = FLASH_MODE_DRY_RUN;
                bool start = false;
                if (sa::hit(x, y, 166, kBtnY2, 306, kBtnH)) {
                    fsExit();
                } else if (sa::hit(x, y, 8, kBtnY2, 148, kBtnH)) {
                    if (!sa::sdReady()) sa::initHardware(true);
                    if (sa::sdReady()) { userSdConfigLoadOrCreate(); pm.scan(); }
                    idx = 0; armed = false;
                    snprintf(note, sizeof(note), "Rescan: %u package(s)", static_cast<unsigned>(pm.count()));
                    redraw = true;
                } else if (ready && sa::hit(x, y, 8, kBtnY1, 148, kBtnH)) {
                    mode = FLASH_MODE_DRY_RUN; start = true;
                } else if (ready && sa::hit(x, y, 166, kBtnY1, 148, kBtnH)) {
                    mode = FLASH_MODE_READ_BACKUP; start = true;
                } else if (ready && sa::hit(x, y, 324, kBtnY1, 148, kBtnH)) {
                    if (!armed) { armed = true; armedMs = now; redraw = true; }
                    else { mode = FLASH_MODE_PROGRAM; start = true; }
                }
                if (start) {
                    armed = false;
                    VehicleStateSnapshot curSnap{};
                    readSnapshot(curSnap);
                    const char* blockReason = nullptr;
                    if (!icm2CheckFlasherLaunchAllowed(curSnap, now, blockReason)) {
                        snprintf(note, sizeof(note), "%s", blockReason ? blockReason : "FLASHER BLOCKED");
                        redraw = true;
                    } else {
                        String err;
                        if (flasherEngine().start(mode, static_cast<size_t>(idx), err)) {
                            view = FSV_RUN; lastSeq = 0xFFFFFFFFUL; note[0] = '\0';
                            flasherEngine().getSnapshot(snap);
                            fsDrawRun(snap, true);
                        } else {
                            snprintf(note, sizeof(note), "START FAILED: %s", err.c_str());
                            redraw = true;
                        }
                    }
                }
            }
        } else if (view == FSV_RUN) {
            flasherEngine().getSnapshot(snap);
            if (snap.seq != lastSeq || (now - lastBadge) >= 1000UL) {
                lastSeq = snap.seq; lastBadge = now;
                fsDrawRun(snap, false);
            }
            if (gest == 1U && sa::hit(x, y, 140, 252, 200, 54)) {
                flasherEngine().requestAbort();
            }
            if (snap.finished || (!snap.running && !flasherEngine().isRunning() && snap.seq != 0U)) {
                view = FSV_RESULT;
                fsDrawResult(snap);
            }
        } else {
            if (gest == 1U && sa::hit(x, y, 140, 252, 200, 54)) {
                view = FSV_PKG; redraw = true;
            }
        }
        delay(15);
    }
}

} // namespace

void standaloneFlasherRun(IcmLinkPort* c6Port, IcmRouter* router) {
    (void)c6Port;
    sa::initHardware(true);
    s_fsRouter = router;
    if (!s_fsRouter) {
        sa::fatalMessage("FLASHER", "UART router unavailable");
    }
    icm2CoexistInitOnSdReady(s_fsRouter, true, true);
    xTaskCreatePinnedToCore(fsUartTask, "SA_FlashUart", 8192, nullptr, 22, nullptr, 0);
    sa::runInTask(fsUiTask, "SA_FlashUi", 16384);
}
