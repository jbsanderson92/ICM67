#ifndef S3_MASTER_TOUCH_NAV_H
#define S3_MASTER_TOUCH_NAV_H

#include <Arduino.h>
#include <stdint.h>
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"

#include "../user_config.h"
#include "display_hw.h"

enum NavEventType : uint8_t {
    NAV_NONE = 0,
    NAV_WAKE_ONLY,
    NAV_BACK,
    NAV_BACK_LONG,
    NAV_ENTER,
    NAV_TAP,
    NAV_SCROLL_DELTA,
    NAV_SCROLL_RELEASE,
    NAV_CAROUSEL_SWIPE,
    NAV_TOUCH_DOWN,
    NAV_TOUCH_MOVE,
    NAV_TOUCH_UP,
    NAV_OPT_ESP_OFF,
    NAV_OPT_NIGHT_PANEL,
    NAV_OPT_CLEAR,
    NAV_OPT_CLEAR_HOLD_3S,
    NAV_OPT_CUSTOM_MENU,
    NAV_OPT_MORE
};

struct NavEvent {
    NavEventType type             = NAV_NONE;
    int16_t      x                = 0;
    int16_t      y                = 0;
    int16_t      deltaX           = 0;
    int16_t      deltaY           = 0;
    float        deltaYf          = 0.0f;
    float        velocityPxPerSec = 0.0f;
    bool         isSwipe          = false;
};

void initTouchNav();
bool popNavEvent(NavEvent& out);
void setTouchSwipeBackEnabled(bool enabled);
void setTouchRawDragEnabled(bool enabled);
void setTouchSliderZone(bool enabled, int16_t xMin, int16_t yTop, int16_t yBot);
void setTouchCarouselZone(bool enabled, int16_t yTop, int16_t yBot);
void setTouchScreenBlanked(bool blanked);
void setTouchShutoffTransitionActive(bool active);
bool isTouchShutoffCancelRequested();
void clearTouchShutoffCancelRequest();
void armTouchWakeSwallow();
bool isTouchWakeLockoutActive();
bool isPhysLeftButtonHeld();
bool isPhysRightButtonHeld();
bool isTouchOrButtonHeldNow();
void taskInputTouch(void* param);

#endif // S3_MASTER_TOUCH_NAV_H
