#include "touch_nav.h"
#include "shared_state.h"
#include <atomic>
#include <esp_timer.h>
#include <math.h>
#include <stdlib.h>

namespace {

QueueHandle_t     g_navQueue = nullptr;
std::atomic<bool>    g_swipeBackEnabled{true};
std::atomic<bool>    g_rawDragEnabled{false};
std::atomic<bool>    g_carouselEnabled{false};
std::atomic<int16_t> g_carouselYTop{0};
std::atomic<int16_t> g_carouselYBot{0};
std::atomic<bool>    g_sliderZoneEnabled{false};
std::atomic<int16_t> g_sliderXMin{0};
std::atomic<int16_t> g_sliderYTop{0};
std::atomic<int16_t> g_sliderYBot{0};
std::atomic<bool>    g_screenBlanked{false};
std::atomic<bool>    g_shutoffTransActive{false};
std::atomic<bool>    g_shutoffCancelReq{false};
std::atomic<bool>    g_forceSwallowTouch{false};
std::atomic<bool>    g_wakeLockoutActive{false};
std::atomic<bool>    g_physLeftHeld{false};
std::atomic<bool>    g_physRightHeld{false};
std::atomic<bool>    g_touchOrBtnHeld{false};

struct DebouncedBtn {
    int      pin;
    bool     stable;
    bool     lastRaw;
    uint32_t lastEdgeMs;
};

struct TouchGestureState {
    bool     down                  = false;
    bool     draggingV             = false;
    bool     swipedRight           = false;
    bool     swipedLeft            = false;
    bool     startInCarousel       = false;
    bool     carouselFired         = false;
    bool     inSliderDrag          = false;
    uint8_t  axisLock              = 0; // 0=none, 1=vertical scroll, 2=horizontal swipe/carousel
    bool     swallowTouchUntilLift = false;
    bool     swallowBtnUntilRel    = false;
    bool     leftWakeSwallowed     = false;
    bool     leftLongFired         = false;
    int16_t  startX                = 0;
    int16_t  startY                = 0;
    int16_t  curX                  = 0;
    int16_t  curY                  = 0;
    int16_t  lastMoveX             = 0;
    int16_t  lastMoveY             = 0;
    int16_t  maxTravel             = 0;
    uint32_t downMs                = 0;
    uint32_t lastSeenMs            = 0;
    uint32_t noTouchSinceMs        = 0;
    uint32_t postWakeGraceUntilMs  = 0;
    uint32_t leftHoldStartMs       = 0;
    int64_t  prevSampleUs          = 0;
    float    smoothY               = 0.0f;
    float    prevSmoothY           = 0.0f;
    float    velPxPerSec           = 0.0f;
};

TouchGestureState g_touchSt{};

DebouncedBtn g_btnLeft  = { PIN_BTN_LEFT,  false, false, 0 };
DebouncedBtn g_btnRight = { PIN_BTN_RIGHT, false, false, 0 };

#ifdef PIN_OPT_BTN_ESP_OFF
DebouncedBtn g_btnEsp   = { PIN_OPT_BTN_ESP_OFF, false, false, 0 };
#endif
#ifdef PIN_OPT_BTN_NIGHT_PANEL
DebouncedBtn g_btnNight = { PIN_OPT_BTN_NIGHT_PANEL, false, false, 0 };
#endif
#ifdef PIN_OPT_BTN_CLEAR
struct ClearHoldBtn {
    int      pin;
    bool     stable;
    bool     lastRaw;
    uint32_t lastEdgeMs;
    uint32_t pressStartMs;
    bool     longHoldFired;
};
ClearHoldBtn g_btnClear = { PIN_OPT_BTN_CLEAR, false, false, 0, 0, false };

void pollClearHold(ClearHoldBtn& b, uint32_t nowMs, bool& outShortPress, bool& outLongHold, bool& outPressedEdge) {
    outShortPress  = false;
    outLongHold    = false;
    outPressedEdge = false;
    const bool raw = (digitalRead(b.pin) == LOW);
    if (raw != b.lastRaw) {
        b.lastRaw    = raw;
        b.lastEdgeMs = nowMs;
    }
    if ((nowMs - b.lastEdgeMs) >= 15UL && raw != b.stable) {
        b.stable = raw;
        if (b.stable) {
            b.pressStartMs  = nowMs;
            b.longHoldFired = false;
            outPressedEdge  = true;
        } else if (!b.longHoldFired) {
            outShortPress = true;
        }
    }
    if (b.stable && !b.longHoldFired && (nowMs - b.pressStartMs) >= 3000UL) {
        b.longHoldFired = true;
        outLongHold     = true;
    }
}
#endif
#ifdef PIN_OPT_BTN_CUSTOM_MENU
DebouncedBtn g_btnCustom= { PIN_OPT_BTN_CUSTOM_MENU, false, false, 0 };
#endif
#ifdef PIN_OPT_BTN_MORE
DebouncedBtn g_btnMore  = { PIN_OPT_BTN_MORE, false, false, 0 };
#endif

void pushNavEv(NavEventType type, int16_t x = 0, int16_t y = 0, float deltaYf = 0.0f,
               float vel = 0.0f, int16_t deltaX = 0, bool isSwipe = false) {
    if (!g_navQueue) return;
    NavEvent ev{};
    ev.type             = type;
    ev.x                = x;
    ev.y                = y;
    ev.deltaX           = deltaX;
    ev.deltaY           = static_cast<int16_t>(lroundf(deltaYf));
    ev.deltaYf          = deltaYf;
    ev.velocityPxPerSec = vel;
    ev.isSwipe          = isSwipe;
    if (xQueueSend(g_navQueue, &ev, 0) == pdTRUE && g_taskHandleUi) {
        xTaskNotifyGive(g_taskHandleUi);
    }
}

bool pollDebounced(DebouncedBtn& b, uint32_t nowMs) {
    const bool raw = (digitalRead(b.pin) == LOW);
    if (raw != b.lastRaw) {
        b.lastRaw    = raw;
        b.lastEdgeMs = nowMs;
    }
    if ((nowMs - b.lastEdgeMs) >= 15UL && raw != b.stable) {
        b.stable = raw;
        if (b.stable) return true;
    }
    return false;
}

bool anyPhysicalButtonHeld() {
    if (g_btnLeft.stable || g_btnRight.stable) return true;
#ifdef PIN_OPT_BTN_ESP_OFF
    if (g_btnEsp.stable) return true;
#endif
#ifdef PIN_OPT_BTN_NIGHT_PANEL
    if (g_btnNight.stable) return true;
#endif
#ifdef PIN_OPT_BTN_CLEAR
    if (g_btnClear.stable) return true;
#endif
#ifdef PIN_OPT_BTN_CUSTOM_MENU
    if (g_btnCustom.stable) return true;
#endif
#ifdef PIN_OPT_BTN_MORE
    if (g_btnMore.stable) return true;
#endif
    return false;
}

} // namespace

void initTouchNav() {
    if (!g_navQueue) {
        g_navQueue = xQueueCreate(32, sizeof(NavEvent));
    }
    g_touchSt = TouchGestureState{};
    g_screenBlanked.store(false, std::memory_order_relaxed);
    g_wakeLockoutActive.store(false, std::memory_order_relaxed);
    g_physLeftHeld.store(false, std::memory_order_relaxed);
    g_physRightHeld.store(false, std::memory_order_relaxed);
    g_touchOrBtnHeld.store(false, std::memory_order_relaxed);

    pinMode(PIN_BTN_LEFT,  INPUT_PULLUP);
    pinMode(PIN_BTN_RIGHT, INPUT_PULLUP);

#ifdef PIN_OPT_BTN_ESP_OFF
    pinMode(PIN_OPT_BTN_ESP_OFF, INPUT_PULLUP);
#endif
#ifdef PIN_OPT_BTN_NIGHT_PANEL
    pinMode(PIN_OPT_BTN_NIGHT_PANEL, INPUT_PULLUP);
#endif
#ifdef PIN_OPT_BTN_CLEAR
    pinMode(PIN_OPT_BTN_CLEAR, INPUT_PULLUP);
#endif
#ifdef PIN_OPT_BTN_CUSTOM_MENU
    pinMode(PIN_OPT_BTN_CUSTOM_MENU, INPUT_PULLUP);
#endif
#ifdef PIN_OPT_BTN_MORE
    pinMode(PIN_OPT_BTN_MORE, INPUT_PULLUP);
#endif
}

bool popNavEvent(NavEvent& out) {
    if (!g_navQueue) return false;
    return xQueueReceive(g_navQueue, &out, 0) == pdTRUE;
}

void setTouchSwipeBackEnabled(bool enabled) {
    g_swipeBackEnabled.store(enabled, std::memory_order_relaxed);
}

void setTouchRawDragEnabled(bool enabled) {
    g_rawDragEnabled.store(enabled, std::memory_order_relaxed);
}

void setTouchSliderZone(bool enabled, int16_t xMin, int16_t yTop, int16_t yBot) {
    g_sliderXMin.store(xMin, std::memory_order_relaxed);
    g_sliderYTop.store(yTop, std::memory_order_relaxed);
    g_sliderYBot.store(yBot, std::memory_order_relaxed);
    g_sliderZoneEnabled.store(enabled, std::memory_order_release);
}

void setTouchCarouselZone(bool enabled, int16_t yTop, int16_t yBot) {
    g_carouselYTop.store(yTop, std::memory_order_relaxed);
    g_carouselYBot.store(yBot, std::memory_order_relaxed);
    g_carouselEnabled.store(enabled, std::memory_order_release);
}

void setTouchScreenBlanked(bool blanked) {
    const bool prev = g_screenBlanked.exchange(blanked, std::memory_order_release);
    if (blanked && !prev) {
        g_wakeLockoutActive.store(true, std::memory_order_release);
    }
}

void setTouchShutoffTransitionActive(bool active) {
    g_shutoffTransActive.store(active, std::memory_order_release);
    if (active) {
        g_wakeLockoutActive.store(true, std::memory_order_release);
    }
}

bool isTouchShutoffCancelRequested() {
    return g_shutoffCancelReq.load(std::memory_order_acquire);
}

void clearTouchShutoffCancelRequest() {
    g_shutoffCancelReq.store(false, std::memory_order_release);
}

void armTouchWakeSwallow() {
    g_forceSwallowTouch.store(true, std::memory_order_release);
    g_wakeLockoutActive.store(true, std::memory_order_release);
}

bool isTouchWakeLockoutActive() {
    return g_wakeLockoutActive.load(std::memory_order_acquire);
}

bool isPhysLeftButtonHeld() {
    return g_physLeftHeld.load(std::memory_order_acquire);
}

bool isPhysRightButtonHeld() {
    return g_physRightHeld.load(std::memory_order_acquire);
}

bool isTouchOrButtonHeldNow() {
    return g_touchOrBtnHeld.load(std::memory_order_acquire);
}

void taskInputTouch(void* param) {
    (void)param;
    TickType_t lastWakeTicks = xTaskGetTickCount();
    constexpr TickType_t kPollTicks = pdMS_TO_TICKS(8);

    while (true) {
        const uint32_t nowMs = millis();

        if (g_touchSt.postWakeGraceUntilMs != 0U &&
            static_cast<int32_t>(nowMs - g_touchSt.postWakeGraceUntilMs) >= 0) {
            g_touchSt.postWakeGraceUntilMs = 0U;
        }
        const bool inGrace = (g_touchSt.postWakeGraceUntilMs != 0U);

        // 1. Poll physical buttons (always update debouncers so release transitions are tracked)
        const bool leftEdge  = pollDebounced(g_btnLeft, nowMs);
        const bool rightEdge = pollDebounced(g_btnRight, nowMs);
#ifdef PIN_OPT_BTN_ESP_OFF
        const bool espEdge    = pollDebounced(g_btnEsp, nowMs);
#endif
#ifdef PIN_OPT_BTN_NIGHT_PANEL
        const bool nightEdge  = pollDebounced(g_btnNight, nowMs);
#endif
#ifdef PIN_OPT_BTN_CLEAR
        bool clrShort = false;
        bool clrLong  = false;
        bool clrEdge  = false;
        pollClearHold(g_btnClear, nowMs, clrShort, clrLong, clrEdge);
#endif
#ifdef PIN_OPT_BTN_CUSTOM_MENU
        const bool customEdge = pollDebounced(g_btnCustom, nowMs);
#endif
#ifdef PIN_OPT_BTN_MORE
        const bool moreEdge   = pollDebounced(g_btnMore, nowMs);
#endif

        const bool anyBtnPressEdge = leftEdge || rightEdge
#ifdef PIN_OPT_BTN_ESP_OFF
                                     || espEdge
#endif
#ifdef PIN_OPT_BTN_NIGHT_PANEL
                                     || nightEdge
#endif
#ifdef PIN_OPT_BTN_CLEAR
                                     || clrEdge
#endif
#ifdef PIN_OPT_BTN_CUSTOM_MENU
                                     || customEdge
#endif
#ifdef PIN_OPT_BTN_MORE
                                     || moreEdge
#endif
                                     ;

        const bool blankedNow = g_screenBlanked.load(std::memory_order_acquire);
        const bool shutoffNow = g_shutoffTransActive.load(std::memory_order_acquire);
        if (anyBtnPressEdge && (blankedNow || shutoffNow)) {
            // First physical button press wakes/cancels screen shutoff ONLY and swallows BACK/ENTER/hold
            if (shutoffNow) {
                g_shutoffCancelReq.store(true, std::memory_order_release);
            }
            g_screenBlanked.store(false, std::memory_order_release);
            g_touchSt.swallowBtnUntilRel = true;
            g_touchSt.leftWakeSwallowed  = true;
            g_touchSt.leftHoldStartMs    = 0U;
            g_touchSt.leftLongFired      = false;
            pushNavEv(NAV_WAKE_ONLY);
        } else if (anyBtnPressEdge &&
                   (g_touchSt.swallowTouchUntilLift || g_touchSt.swallowBtnUntilRel || inGrace)) {
            g_touchSt.swallowBtnUntilRel = true;
            g_touchSt.leftWakeSwallowed  = true;
            g_touchSt.leftHoldStartMs    = 0U;
            g_touchSt.leftLongFired      = false;
        } else if (g_touchSt.swallowBtnUntilRel) {
            if (!anyPhysicalButtonHeld()) {
                g_touchSt.swallowBtnUntilRel   = false;
                g_touchSt.leftWakeSwallowed    = false;
                g_touchSt.postWakeGraceUntilMs = nowMs + ICM_TOUCH_WAKE_GRACE_MS;
            }
        } else if (!blankedNow && !g_touchSt.swallowTouchUntilLift && !inGrace) {
            if (leftEdge) {
                pushNavEv(NAV_BACK);
                g_touchSt.leftHoldStartMs = nowMs;
                g_touchSt.leftLongFired   = false;
            }
            if (g_btnLeft.stable && !g_touchSt.leftWakeSwallowed && !g_touchSt.leftLongFired &&
                g_touchSt.leftHoldStartMs != 0U && (nowMs - g_touchSt.leftHoldStartMs) >= 1500UL) {
                g_touchSt.leftLongFired = true;
                pushNavEv(NAV_BACK_LONG);
            }
            if (!g_btnLeft.stable) {
                g_touchSt.leftHoldStartMs   = 0U;
                g_touchSt.leftLongFired     = false;
                g_touchSt.leftWakeSwallowed = false;
            }
            if (rightEdge) {
                pushNavEv(NAV_ENTER);
            }
#ifdef PIN_OPT_BTN_ESP_OFF
            if (espEdge)    pushNavEv(NAV_OPT_ESP_OFF);
#endif
#ifdef PIN_OPT_BTN_NIGHT_PANEL
            if (nightEdge)  pushNavEv(NAV_OPT_NIGHT_PANEL);
#endif
#ifdef PIN_OPT_BTN_CLEAR
            if (clrShort)   pushNavEv(NAV_OPT_CLEAR);
            if (clrLong)    pushNavEv(NAV_OPT_CLEAR_HOLD_3S);
#endif
#ifdef PIN_OPT_BTN_CUSTOM_MENU
            if (customEdge) pushNavEv(NAV_OPT_CUSTOM_MENU);
#endif
#ifdef PIN_OPT_BTN_MORE
            if (moreEdge)   pushNavEv(NAV_OPT_MORE);
#endif
        }

        const bool leftHeldNow = g_btnLeft.stable && !blankedNow &&
                                 !g_touchSt.swallowBtnUntilRel &&
                                 !g_touchSt.swallowTouchUntilLift && !inGrace;
        const bool rightHeldNow = g_btnRight.stable && !blankedNow &&
                                  !g_touchSt.swallowBtnUntilRel &&
                                  !g_touchSt.swallowTouchUntilLift && !inGrace;
        if (leftHeldNow != g_physLeftHeld.load(std::memory_order_relaxed) ||
            rightHeldNow != g_physRightHeld.load(std::memory_order_relaxed)) {
            g_physLeftHeld.store(leftHeldNow, std::memory_order_release);
            g_physRightHeld.store(rightHeldNow, std::memory_order_release);
            if (g_taskHandleUi) {
                xTaskNotifyGive(g_taskHandleUi);
            }
        }

        // 2. Poll capacitive touch FT5x06 @ 400 kHz I2C (~125 Hz, zero spi2Mutex contention)
        //    First touch wakes blanked/sleeping screen ONLY (swallowed until touchCount==0 + 300ms)
        int16_t tx = 0;
        int16_t ty = 0;
        const uint8_t touchCount = g_displayHw.getTouchPoints(tx, ty);
        const bool curBlank   = g_screenBlanked.load(std::memory_order_acquire);
        const bool curShutoff = g_shutoffTransActive.load(std::memory_order_acquire);
        if (g_forceSwallowTouch.exchange(false, std::memory_order_acq_rel)) {
            if (touchCount > 0U || g_touchSt.down) {
                g_touchSt.swallowTouchUntilLift = true;
                g_touchSt.down                  = false;
                g_touchSt.draggingV             = false;
                g_touchSt.swipedRight           = false;
                g_touchSt.swipedLeft            = false;
                g_touchSt.startInCarousel       = false;
                g_touchSt.carouselFired         = false;
                g_touchSt.inSliderDrag          = false;
                g_touchSt.axisLock              = 0;
            }
        }
        const bool curGrace = (g_touchSt.postWakeGraceUntilMs != 0U) &&
                              (static_cast<int32_t>(nowMs - g_touchSt.postWakeGraceUntilMs) < 0);

        if (touchCount > 0U) {
            g_touchSt.lastSeenMs     = nowMs;
            g_touchSt.noTouchSinceMs = 0U;
            g_touchSt.curX           = tx;
            g_touchSt.curY           = ty;

            if (curShutoff || curBlank) {
                const bool prevCancel = curShutoff
                                            ? g_shutoffCancelReq.exchange(true, std::memory_order_acq_rel)
                                            : false;
                g_screenBlanked.store(false, std::memory_order_release);
                g_touchSt.swallowTouchUntilLift = true;
                g_touchSt.down                  = false;
                g_touchSt.draggingV             = false;
                g_touchSt.swipedRight           = false;
                g_touchSt.swipedLeft            = false;
                g_touchSt.startInCarousel       = false;
                g_touchSt.carouselFired         = false;
                g_touchSt.inSliderDrag          = false;
                g_touchSt.axisLock              = 0;
                if (curBlank || !prevCancel) {
                    pushNavEv(NAV_WAKE_ONLY);
                }
            } else if (g_touchSt.swallowTouchUntilLift || g_touchSt.swallowBtnUntilRel || curGrace) {
                g_touchSt.swallowTouchUntilLift = true;
                g_touchSt.down                  = false;
                g_touchSt.draggingV             = false;
                g_touchSt.swipedRight           = false;
                g_touchSt.swipedLeft            = false;
                g_touchSt.startInCarousel       = false;
                g_touchSt.carouselFired         = false;
                g_touchSt.inSliderDrag          = false;
                g_touchSt.axisLock              = 0;
            } else if (!g_touchSt.down) {
                const int64_t nowUs    = esp_timer_get_time();
                const bool carOn       = g_carouselEnabled.load(std::memory_order_acquire);
                const int16_t carY0    = g_carouselYTop.load(std::memory_order_relaxed);
                const int16_t carY1    = g_carouselYBot.load(std::memory_order_relaxed);
                const bool sldOn       = g_sliderZoneEnabled.load(std::memory_order_acquire);
                const int16_t sldX0    = g_sliderXMin.load(std::memory_order_relaxed);
                const int16_t sldY0    = g_sliderYTop.load(std::memory_order_relaxed);
                const int16_t sldY1    = g_sliderYBot.load(std::memory_order_relaxed);
                g_touchSt.down         = true;
                g_touchSt.draggingV    = false;
                g_touchSt.swipedRight  = false;
                g_touchSt.swipedLeft   = false;
                g_touchSt.startInCarousel = carOn && (ty >= static_cast<int16_t>(carY0 - 6)) && (ty <= carY1);
                g_touchSt.carouselFired   = false;
                g_touchSt.inSliderDrag    = sldOn && (tx >= sldX0) && (ty >= sldY0) && (ty <= sldY1);
                g_touchSt.axisLock        = 0;
                g_touchSt.startX       = tx;
                g_touchSt.startY       = ty;
                g_touchSt.lastMoveX    = tx;
                g_touchSt.lastMoveY    = ty;
                g_touchSt.maxTravel    = 0;
                g_touchSt.downMs       = nowMs;
                g_touchSt.prevSampleUs = nowUs;
                g_touchSt.smoothY      = static_cast<float>(ty);
                g_touchSt.prevSmoothY  = g_touchSt.smoothY;
                g_touchSt.velPxPerSec  = 0.0f;
                pushNavEv(NAV_TOUCH_DOWN, tx, ty);
            } else {
                const int64_t nowUs = esp_timer_get_time();
                const int64_t dtUs  = nowUs - g_touchSt.prevSampleUs;
                const float   dtSec = (dtUs > 1000 && dtUs < 100000) ? (static_cast<float>(dtUs) * 1.0e-6f) : 0.008f;
                g_touchSt.prevSampleUs = nowUs;

                const float alphaY = 1.0f - expf(-dtSec / 0.011f);
                g_touchSt.smoothY += (static_cast<float>(ty) - g_touchSt.smoothY) * alphaY;

                const int16_t dxTotal = static_cast<int16_t>(tx - g_touchSt.startX);
                const int16_t dyTotal = static_cast<int16_t>(ty - g_touchSt.startY);
                const int16_t travel  = static_cast<int16_t>(abs(dxTotal) + abs(dyTotal));
                if (travel > g_touchSt.maxTravel) g_touchSt.maxTravel = travel;

                if (g_rawDragEnabled.load(std::memory_order_relaxed) || g_touchSt.inSliderDrag) {
                    if (tx != g_touchSt.lastMoveX || ty != g_touchSt.lastMoveY) {
                        g_touchSt.lastMoveX = tx;
                        g_touchSt.lastMoveY = ty;
                        pushNavEv(NAV_TOUCH_MOVE, tx, ty);
                    }
                } else {
                    if (g_touchSt.axisLock == 0 &&
                        (abs(tx - g_touchSt.lastMoveX) >= 3 || abs(ty - g_touchSt.lastMoveY) >= 3)) {
                        g_touchSt.lastMoveX = tx;
                        g_touchSt.lastMoveY = ty;
                        pushNavEv(NAV_TOUCH_MOVE, tx, ty);
                    }
                    if (g_touchSt.axisLock == 0) {
                        const int16_t adx = static_cast<int16_t>(abs(dxTotal));
                        const int16_t ady = static_cast<int16_t>(abs(dyTotal));
                        const bool carOn  = g_carouselEnabled.load(std::memory_order_acquire);
                        const int16_t cy0 = g_carouselYTop.load(std::memory_order_relaxed);
                        const int16_t cy1 = g_carouselYBot.load(std::memory_order_relaxed);
                        constexpr int16_t contentTopY = static_cast<int16_t>(TOP_CROP_PIXELS);
                        if (!g_touchSt.startInCarousel && carOn && (ty >= cy0) && (ty <= cy1) &&
                            adx >= 12 && adx > ady) {
                            g_touchSt.startInCarousel = true;
                        }
                        if (g_touchSt.startInCarousel && adx >= 10 && adx > ady) {
                            g_touchSt.axisLock = 2; // Horizontal carousel lock (never fights vertical scroll)
                        } else if (!g_touchSt.startInCarousel && g_touchSt.startY >= contentTopY &&
                                   g_swipeBackEnabled.load(std::memory_order_relaxed) &&
                                   dxTotal >= 48 && adx > (ady * 7) / 5) {
                            g_touchSt.axisLock    = 2;
                            g_touchSt.swipedRight = true;
                            pushNavEv(NAV_BACK, tx, ty, 0.0f, 0.0f, dxTotal, true);
                        } else if (!g_touchSt.startInCarousel && g_touchSt.startY >= contentTopY &&
                                   g_swipeBackEnabled.load(std::memory_order_relaxed) &&
                                   dxTotal <= -48 && adx > (ady * 7) / 5) {
                            g_touchSt.axisLock    = 2;
                            g_touchSt.swipedLeft  = true;
                            pushNavEv(NAV_ENTER, tx, ty, 0.0f, 0.0f, dxTotal, true);
                        } else if (ady >= 9 && ady >= adx) {
                            g_touchSt.axisLock    = 1; // Vertical scroll lock
                            g_touchSt.draggingV   = true;
                            g_touchSt.prevSmoothY = g_touchSt.smoothY;
                        }
                    }

                    if (g_touchSt.axisLock == 2 && g_touchSt.startInCarousel &&
                        !g_touchSt.carouselFired && abs(dxTotal) >= 30) {
                        g_touchSt.carouselFired = true;
                        pushNavEv(NAV_CAROUSEL_SWIPE, tx, ty, 0.0f, 0.0f, dxTotal, true);
                    } else if (g_touchSt.axisLock == 1 && g_touchSt.draggingV) {
                        const float stepYf = g_touchSt.smoothY - g_touchSt.prevSmoothY;
                        g_touchSt.prevSmoothY = g_touchSt.smoothY;
                        const float instVel = (-stepYf) / fmaxf(dtSec, 0.002f);
                        const float alphaV  = 1.0f - expf(-dtSec / 0.026f);
                        g_touchSt.velPxPerSec += (instVel - g_touchSt.velPxPerSec) * alphaV;
                        if (fabsf(stepYf) >= 0.12f) {
                            pushNavEv(NAV_SCROLL_DELTA, tx, ty, -stepYf, 0.0f);
                        }
                    }
                }
            }
        } else {
            if (g_touchSt.noTouchSinceMs == 0U) {
                g_touchSt.noTouchSinceMs = nowMs;
            }
            if (g_touchSt.swallowTouchUntilLift && (nowMs - g_touchSt.noTouchSinceMs) >= 35UL) {
                g_touchSt.swallowTouchUntilLift = false;
                g_touchSt.postWakeGraceUntilMs  = nowMs + ICM_TOUCH_WAKE_GRACE_MS;
            } else if (g_touchSt.down && (nowMs - g_touchSt.lastSeenMs) >= 24UL) {
                pushNavEv(NAV_TOUCH_UP, g_touchSt.curX, g_touchSt.curY);
                if (g_touchSt.draggingV) {
                    pushNavEv(NAV_SCROLL_RELEASE, g_touchSt.curX, g_touchSt.curY, 0.0f, g_touchSt.velPxPerSec);
                } else if (g_touchSt.axisLock == 0 && !g_touchSt.swipedRight && !g_touchSt.swipedLeft &&
                           !g_touchSt.carouselFired && !g_touchSt.inSliderDrag &&
                           g_touchSt.maxTravel <= 12 && (nowMs - g_touchSt.downMs) < 480UL) {
                    pushNavEv(NAV_TAP, g_touchSt.startX, g_touchSt.startY);
                }
                g_touchSt.down            = false;
                g_touchSt.draggingV       = false;
                g_touchSt.swipedRight     = false;
                g_touchSt.swipedLeft      = false;
                g_touchSt.startInCarousel = false;
                g_touchSt.carouselFired   = false;
                g_touchSt.inSliderDrag    = false;
                g_touchSt.axisLock        = 0;
            }
        }

        const bool lockoutNow = g_screenBlanked.load(std::memory_order_acquire) ||
                                g_shutoffTransActive.load(std::memory_order_acquire) ||
                                g_touchSt.swallowTouchUntilLift ||
                                g_touchSt.swallowBtnUntilRel ||
                                (g_touchSt.postWakeGraceUntilMs != 0U &&
                                 static_cast<int32_t>(nowMs - g_touchSt.postWakeGraceUntilMs) < 0);
        g_wakeLockoutActive.store(lockoutNow, std::memory_order_release);

        const bool activeInputNow = (touchCount > 0U) || anyPhysicalButtonHeld();
        const bool prevInputNow   = g_touchOrBtnHeld.exchange(activeInputNow, std::memory_order_release);
        if (activeInputNow && !prevInputNow && g_taskHandleUi) {
            xTaskNotifyGive(g_taskHandleUi);
        }

        const TickType_t nowTicks = xTaskGetTickCount();
        if ((nowTicks - lastWakeTicks) >= kPollTicks) {
            lastWakeTicks = nowTicks;
        }
        vTaskDelayUntil(&lastWakeTicks, (kPollTicks > 0) ? kPollTicks : 1);
    }
}
