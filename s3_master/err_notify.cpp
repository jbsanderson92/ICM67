#include "err_notify.h"
#include "freertos/FreeRTOS.h"
#include <stdio.h>
#include <string.h>

namespace {

portMUX_TYPE g_errMux = portMUX_INITIALIZER_UNLOCKED;

ErrLogEntry  g_ring[ICM_ERR_RING_CAPACITY]{};
size_t       g_ringHead     = 0U;
size_t       g_ringCount    = 0U;
uint32_t     g_totalLogged  = 0U;

bool         g_alertsEnabled = true;
bool         g_badgeActive   = false;
bool         g_badgeRed      = false;
bool         g_toastActive   = false;
ErrSource    g_toastSrc      = ERR_SRC_DEBUG;
uint32_t     g_toastUntilMs  = 0U;
uint32_t     g_toastSeq      = 0U;
char         g_toastText[56] = "";
uint32_t     g_lastToastStartMs[ERR_SRC_COUNT]{};

uint8_t severityForSource(ErrSource src) {
    switch (src) {
        case ERR_SRC_C6_LINK:
        case ERR_SRC_SD_WRITE:
        case ERR_SRC_CAN_BUS:
            return 1U; // Red
        default:
            return 0U; // Amber
    }
}

} // namespace

const char* errSourceName(ErrSource src) {
    switch (src) {
        case ERR_SRC_UART_CRC: return "UART CRC";
        case ERR_SRC_C6_LINK:  return "C6 LINK";
        case ERR_SRC_SD_WRITE: return "SD WRITE";
        case ERR_SRC_T8_POLL:  return "T8 POLL";
        case ERR_SRC_CAN_BUS:  return "CAN BUS";
        case ERR_SRC_DEBUG:    return "DEBUG";
        default:               return "ERR";
    }
}

void initErrorSystem() {
    portENTER_CRITICAL(&g_errMux);
    memset(g_ring, 0, sizeof(g_ring));
    g_ringHead    = 0U;
    g_ringCount   = 0U;
    g_totalLogged = 0U;
    g_badgeActive = false;
    g_badgeRed    = false;
    g_toastActive = false;
    g_toastUntilMs= 0U;
    g_toastSeq    = 0U;
    g_toastText[0]= '\0';
    memset(g_lastToastStartMs, 0, sizeof(g_lastToastStartMs));
    portEXIT_CRITICAL(&g_errMux);
}

void setErrorAlertsEnabled(bool enabled) {
    portENTER_CRITICAL(&g_errMux);
    g_alertsEnabled = enabled;
    if (!enabled) {
        g_toastActive = false;
        g_toastSeq++;
    }
    portEXIT_CRITICAL(&g_errMux);
}

bool isErrorAlertsEnabled() {
    portENTER_CRITICAL(&g_errMux);
    const bool en = g_alertsEnabled;
    portEXIT_CRITICAL(&g_errMux);
    return en;
}

void icm2_notify_error(ErrSource src, uint16_t code, const char* msg, bool bypassCooldown) {
    if (static_cast<uint8_t>(src) >= static_cast<uint8_t>(ERR_SRC_COUNT)) {
        src = ERR_SRC_DEBUG;
    }
    const uint32_t nowMs   = millis();
    const char* safeMsg    = (msg && msg[0] != '\0') ? msg : "FAULT";
    const uint8_t sev      = severityForSource(src);
    const uint8_t srcIdx   = static_cast<uint8_t>(src);

    portENTER_CRITICAL(&g_errMux);
    if (!g_alertsEnabled && !bypassCooldown) {
        portEXIT_CRITICAL(&g_errMux);
        return;
    }

    // Ring buffer push with burst coalescing against newest entry if same source+code within 2.5 s
    bool coalesced = false;
    if (g_ringCount > 0U) {
        const size_t newestIdx = (g_ringHead + ICM_ERR_RING_CAPACITY - 1U) % ICM_ERR_RING_CAPACITY;
        ErrLogEntry& newest = g_ring[newestIdx];
        if (newest.src == src && newest.code == code && (nowMs - newest.tsMs) <= 2500UL) {
            newest.tsMs = nowMs;
            if (newest.count < 0xFFFFU) newest.count++;
            strncpy(newest.msg, safeMsg, sizeof(newest.msg) - 1U);
            newest.msg[sizeof(newest.msg) - 1U] = '\0';
            coalesced = true;
        }
    }
    if (!coalesced) {
        ErrLogEntry& slot = g_ring[g_ringHead];
        slot.tsMs     = nowMs;
        slot.src      = src;
        slot.severity = sev;
        slot.code     = code;
        slot.count    = 1U;
        strncpy(slot.msg, safeMsg, sizeof(slot.msg) - 1U);
        slot.msg[sizeof(slot.msg) - 1U] = '\0';
        g_ringHead = (g_ringHead + 1U) % ICM_ERR_RING_CAPACITY;
        if (g_ringCount < ICM_ERR_RING_CAPACITY) {
            g_ringCount++;
        }
    }
    g_totalLogged++;

    g_badgeActive = true;
    if (sev > 0U) {
        g_badgeRed = true;
    }

    const bool toastLive     = g_toastActive && (static_cast<int32_t>(nowMs - g_toastUntilMs) < 0);
    const bool sameToastOpen = toastLive && (g_toastSrc == src);
    const bool cooldownOk    = bypassCooldown ||
                               (g_lastToastStartMs[srcIdx] == 0U) ||
                               ((nowMs - g_lastToastStartMs[srcIdx]) >= 10000UL);

    if (sameToastOpen) {
        snprintf(g_toastText, sizeof(g_toastText), "ERR: %s %s", errSourceName(src), safeMsg);
        if (bypassCooldown) {
            g_toastUntilMs             = nowMs + 4000UL;
            g_lastToastStartMs[srcIdx] = nowMs;
        }
        g_toastSeq++;
    } else if (cooldownOk) {
        g_toastActive              = true;
        g_toastSrc                 = src;
        g_toastUntilMs             = nowMs + 4000UL;
        g_lastToastStartMs[srcIdx] = nowMs;
        snprintf(g_toastText, sizeof(g_toastText), "ERR: %s %s", errSourceName(src), safeMsg);
        g_toastSeq++;
    }
    portEXIT_CRITICAL(&g_errMux);
}

void getErrorUiState(uint32_t nowMs, ErrUiState& outState, char* outToastText, size_t outToastSz) {
    portENTER_CRITICAL(&g_errMux);
    if (g_toastActive && static_cast<int32_t>(nowMs - g_toastUntilMs) >= 0) {
        g_toastActive = false;
        g_toastSeq++;
    }
    outState.badgeActive  = g_badgeActive;
    outState.badgeRed     = g_badgeRed;
    outState.toastActive  = g_toastActive;
    outState.toastSeq     = g_toastSeq;
    outState.entryCount   = static_cast<uint16_t>(g_ringCount);
    outState.totalLogged  = g_totalLogged;
    outState.toastUntilMs = g_toastUntilMs;
    if (outToastText && outToastSz > 0U) {
        if (g_toastActive) {
            strncpy(outToastText, g_toastText, outToastSz - 1U);
            outToastText[outToastSz - 1U] = '\0';
        } else {
            outToastText[0] = '\0';
        }
    }
    portEXIT_CRITICAL(&g_errMux);
}

void dismissActiveErrorToast(uint32_t nowMs) {
    portENTER_CRITICAL(&g_errMux);
    if (g_toastActive) {
        const uint8_t idx = static_cast<uint8_t>(g_toastSrc);
        if (idx < static_cast<uint8_t>(ERR_SRC_COUNT)) {
            g_lastToastStartMs[idx] = nowMs;
        }
        g_toastActive = false;
        g_toastSeq++;
    }
    portEXIT_CRITICAL(&g_errMux);
}

void clearAllErrors() {
    portENTER_CRITICAL(&g_errMux);
    memset(g_ring, 0, sizeof(g_ring));
    g_ringHead    = 0U;
    g_ringCount   = 0U;
    g_badgeActive = false;
    g_badgeRed    = false;
    g_toastActive = false;
    g_toastText[0]= '\0';
    memset(g_lastToastStartMs, 0, sizeof(g_lastToastStartMs));
    g_toastSeq++;
    portEXIT_CRITICAL(&g_errMux);
}

void copyErrorLogSnapshot(ErrLogEntry* outEntries, size_t maxEntries, size_t& outCount) {
    outCount = 0U;
    if (!outEntries || maxEntries == 0U) return;

    portENTER_CRITICAL(&g_errMux);
    const size_t n = (g_ringCount < maxEntries) ? g_ringCount : maxEntries;
    // Return newest-first
    for (size_t i = 0U; i < n; i++) {
        const size_t idx = (g_ringHead + ICM_ERR_RING_CAPACITY - 1U - i) % ICM_ERR_RING_CAPACITY;
        outEntries[i] = g_ring[idx];
    }
    outCount = n;
    portEXIT_CRITICAL(&g_errMux);
}
