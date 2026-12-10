#ifndef S3_MASTER_DTC_DECODER_H
#define S3_MASTER_DTC_DECODER_H

#include <Arduino.h>
#include <stddef.h>
#include <stdint.h>

#include "../../shared_protocol.h"

struct DtcEntry {
    uint8_t  bus_id;
    char     ecu_tag[8];
    uint16_t req_id;
    uint16_t dtc_raw;
    uint8_t  failure_type;
    uint8_t  status;
    char     code[8];
    char     symptom[48];
    char     stateStr[16];
    char     desc[64];
};

static constexpr size_t MAX_DTC_ENTRIES = 64;

void initDtcStore();
void dtcStoreBeginScan();
void dtcStoreAdd(const IcmDiagDtcPayload& pkt);
void dtcStoreClearAll();
size_t dtcStoreCount();
void dtcStoreSnapshot(DtcEntry* out, size_t maxOut, size_t& outCount);

void decodeDtcCode(uint16_t raw, char out[8]);
const char* gmwFailureTypeString(uint8_t ft);
void formatDtcStatusText(uint8_t status, char* out, size_t sz);
const char* lookupSaabDtcDesc(const char* code, uint8_t ft);

#endif // S3_MASTER_DTC_DECODER_H
