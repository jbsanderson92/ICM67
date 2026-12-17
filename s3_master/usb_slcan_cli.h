#ifndef S3_MASTER_USB_SLCAN_CLI_H
#define S3_MASTER_USB_SLCAN_CLI_H

#include <Arduino.h>
#include <stdint.h>

#include "../user_config.h"
#include "../shared_protocol.h"
#include "../common/icm_link.h"
#include "../common/icm_t8_cipher.h"
#include "shared_state.h"
#include "sd_logger.h"

void initUsbSlcanCli(IcmRouter* router);
void usbSlcanOnCanRecord(const CanLogRecord& rec);
void usbSlcanOnPingResp(uint8_t srcNode, const IcmPingRespPayload& resp);
void usbSlcanOnBusDiag(uint8_t srcNode, const IcmBusDiagPayload& diag);
void usbSlcanOnSynthFrame(uint16_t count);

void setUsbPassthroughMode(UsbPassthroughMode mode);
UsbPassthroughMode getUsbPassthroughMode();
void getUsbPassthroughStats(bool& channelOpen, uint32_t& txFrames, uint32_t& rxFrames);

bool isUsbCanStreamActive();
bool isUsbPbusStreamWanted();
bool isUsbIbusStreamWanted();
bool isFlashSafeActive();

void taskUsbSlcanCli(void* param);

#endif // S3_MASTER_USB_SLCAN_CLI_H
