#ifndef S3_MASTER_ICM2_UI_H
#define S3_MASTER_ICM2_UI_H

#include <Arduino.h>
#include <stdint.h>

#include "../../user_config.h"
#include "../../shared_protocol.h"
#include "shared_state.h"
#include "display_hw.h"
#include "touch_nav.h"

void initIcm2Ui();
void taskUiRender(void* param);

#endif // S3_MASTER_ICM2_UI_H
