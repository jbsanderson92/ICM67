#include "dtc_decoder.h"
#include <esp_attr.h>
#include <esp_heap_caps.h>
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include <stdio.h>
#include <string.h>

namespace {

SemaphoreHandle_t g_dtcMutex = nullptr;
DtcEntry*         g_dtcs     = nullptr;
size_t            g_dtcCount = 0U;

DtcEntry* ensureDtcStoreBuf() {
    if (!g_dtcs) {
        g_dtcs = static_cast<DtcEntry*>(
            heap_caps_calloc(MAX_DTC_ENTRIES, sizeof(DtcEntry), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
        if (!g_dtcs) {
            g_dtcs = static_cast<DtcEntry*>(heap_caps_calloc(MAX_DTC_ENTRIES, sizeof(DtcEntry), MALLOC_CAP_8BIT));
        }
    }
    return g_dtcs;
}

struct KnownDtcDesc {
    const char* code;
    const char* desc;
};

static const KnownDtcDesc kSaabDtcs[] = {
    { "P0100", "Mass Air Flow (MAF) Circuit" },
    { "P0101", "Mass Air Flow Range/Perf" },
    { "P0105", "Boost / MAP Sensor Circuit" },
    { "P0106", "Boost / MAP Sensor Range/Perf" },
    { "P0110", "Intake Air Temp (IAT) Circuit" },
    { "P0112", "Intake Air Temp High Input" },
    { "P0113", "Intake Air Temp Low Input" },
    { "P0115", "Coolant Temp Sensor Circuit" },
    { "P0117", "Coolant Temp Low Input" },
    { "P0118", "Coolant Temp High Input" },
    { "P0120", "Throttle Position Sensor A" },
    { "P0130", "O2 Sensor Bank 1 Sensor 1" },
    { "P0134", "O2 Sensor B1S1 No Activity" },
    { "P0171", "Fuel System Too Lean" },
    { "P0172", "Fuel System Too Rich" },
    { "P0201", "Injector 1 Circuit" },
    { "P0202", "Injector 2 Circuit" },
    { "P0203", "Injector 3 Circuit" },
    { "P0204", "Injector 4 Circuit" },
    { "P0234", "Turbo Overboost Condition" },
    { "P0243", "Turbo Wastegate Solenoid A" },
    { "P0244", "Turbo Wastegate Range/Perf" },
    { "P0245", "Turbo Wastegate Low" },
    { "P0246", "Turbo Wastegate High" },
    { "P0299", "Turbo Underboost Condition" },
    { "P0300", "Random/Multiple Misfire" },
    { "P0301", "Cylinder 1 Misfire" },
    { "P0302", "Cylinder 2 Misfire" },
    { "P0303", "Cylinder 3 Misfire" },
    { "P0304", "Cylinder 4 Misfire" },
    { "P0335", "Crankshaft Position Sensor" },
    { "P0340", "Camshaft / Ionization Sensor" },
    { "P0420", "Catalyst Efficiency Low" },
    { "P0442", "EVAP Small Leak Detected" },
    { "P0455", "EVAP Large Leak Detected" },
    { "P0500", "Vehicle Speed Sensor" },
    { "P0601", "ECM Internal Checksum Error" },
    { "P0606", "ECM Processor Fault" },
    { "P0638", "Throttle Actuator Range/Perf" },
    { "P0700", "TCM Requested MIL" },
    { "P1106", "Baro/Boost Plausibility" },
    { "P1681", "ECM Internal Throttle Monitor" },
    { "P2135", "Throttle Position Correlation" },
    { "U0001", "High Speed CAN Bus" },
    { "U0100", "Lost Comm With ECM" },
    { "U0101", "Lost Comm With TCM" },
    { "U0121", "Lost Comm With ESP/ABS" },
    { "U0140", "Lost Comm With BCM" },
    { "U2100", "CAN Bus Communication Fault" },
    { "U2103", "CAN Bus Off / Node Missing" },
    { "U2105", "Lost Comm With ECM" },
    { "U2106", "Lost Comm With TCM" },
    { "U2108", "Lost Comm With ABS/ESP" },
    { "U2113", "Lost Comm With SDM Airbag" },
    { "U2116", "Lost Comm With MIU Cluster" },
    { "U2143", "Lost Comm With ICM / SAS" },
    { "U2145", "Lost Comm With SPA Park Aid" },
    { "B1000", "ECU Hardware / Internal Fault" },
    { "B1001", "Option Config / Variant Error" },
    { "B1019", "System Configuration Error" },
    { "B2575", "Headlamp Control Circuit" },
    { "B3055", "Key Transponder Not Accepted" },
    { "B3057", "Security Code Not Programmed" },
    { "B3105", "Keyless Entry / Door Lock" },
    { "C0035", "FL Wheel Speed Sensor" },
    { "C0040", "FR Wheel Speed Sensor" },
    { "C0045", "RL Wheel Speed Sensor" },
    { "C0050", "RR Wheel Speed Sensor" },
    { "C0131", "ABS/ESP Pressure Sensor" },
    { "C0186", "Yaw / Lateral Accel Sensor" },
    { "C0460", "Steering Angle Sensor" }
};

} // namespace

void decodeDtcCode(uint16_t raw, char out[8]) {
    if (!out) return;
    if (raw == 0U) {
        out[0] = '\0';
        return;
    }
    static const char kSys[4] = { 'P', 'C', 'B', 'U' };
    static const char kHex[17] = "0123456789ABCDEF";
    const uint8_t a = static_cast<uint8_t>((raw >> 8) & 0xFFU);
    const uint8_t b = static_cast<uint8_t>(raw & 0xFFU);
    out[0] = kSys[(a >> 6) & 0x03U];
    out[1] = static_cast<char>('0' + ((a >> 4) & 0x03U));
    out[2] = kHex[a & 0x0FU];
    out[3] = kHex[(b >> 4) & 0x0FU];
    out[4] = kHex[b & 0x0FU];
    out[5] = '\0';
}

const char* gmwFailureTypeString(uint8_t ft) {
    switch (ft) {
        case 0x00: return "no additional info";
        case 0x01: return "short to battery";
        case 0x02: return "short to ground";
        case 0x03: return "voltage below threshold";
        case 0x04: return "open circuit";
        case 0x05: return "short to batt or open";
        case 0x06: return "short to gnd or open";
        case 0x07: return "voltage above threshold";
        case 0x08: return "signal invalid";
        case 0x09: return "rate of change high";
        case 0x0A: return "rate of change low";
        case 0x0B: return "current above threshold";
        case 0x0C: return "current below threshold";
        case 0x0D: return "resistance high";
        case 0x0E: return "resistance low";
        case 0x0F: return "erratic signal";
        case 0x11: return "above max threshold";
        case 0x12: return "below min threshold";
        case 0x1F: return "intermittent";
        case 0x21: return "incorrect PWM period";
        case 0x28: return "incorrect frequency";
        case 0x2A: return "too many pulses";
        case 0x2B: return "missing reference";
        case 0x31: return "checksum failure";
        case 0x32: return "memory failure";
        case 0x34: return "RAM failure";
        case 0x35: return "ROM failure";
        case 0x36: return "EEPROM failure";
        case 0x39: return "internal electronic fault";
        case 0x3A: return "wrong component";
        case 0x3B: return "self-test failed";
        case 0x3C: return "internal comm failure";
        case 0x41: return "software not programmed";
        case 0x45: return "variant not programmed";
        case 0x46: return "config not programmed";
        case 0x47: return "VIN not programmed";
        case 0x48: return "security not programmed";
        case 0x53: return "temperature low";
        case 0x54: return "temperature high";
        case 0x59: return "component time-out";
        case 0x5A: return "plausibility failure";
        case 0x61: return "actuator stuck";
        case 0x71: return "invalid serial data";
        case 0x72: return "alive counter error";
        case 0x74: return "signal calc incorrect";
        case 0x75: return "signal above range";
        case 0x76: return "signal below range";
        case 0x7F: return "erratic";
        default:
            return ((ft >> 4) == 0x0FU) ? "system specific" : "GMLAN fault";
    }
}

void formatDtcStatusText(uint8_t status, char* out, size_t sz) {
    if (!out || sz == 0U) return;
    if ((status & 0x80U) != 0U && (status & 0x08U) != 0U) {
        snprintf(out, sz, "MIL+ACTIVE");
    } else if ((status & 0x08U) != 0U || (status & 0x01U) != 0U) {
        snprintf(out, sz, "ACTIVE");
    } else if ((status & 0x04U) != 0U) {
        snprintf(out, sz, "PENDING");
    } else if ((status & 0x10U) != 0U || (status & 0x40U) != 0U) {
        snprintf(out, sz, "HISTORY");
    } else {
        snprintf(out, sz, "ST 0x%02X", static_cast<unsigned>(status));
    }
}

const char* lookupSaabDtcDesc(const char* code, uint8_t ft) {
    if (code && code[0] != '\0') {
        for (size_t i = 0; i < sizeof(kSaabDtcs) / sizeof(kSaabDtcs[0]); i++) {
            if (strcmp(kSaabDtcs[i].code, code) == 0) {
                return kSaabDtcs[i].desc;
            }
        }
        switch (code[0]) {
            case 'P': return gmwFailureTypeString(ft);
            case 'C': return "Chassis / Brake Fault";
            case 'B': return "Body / Cabin Module Fault";
            case 'U': return "CAN Network Comm Fault";
            default:  break;
        }
    }
    return gmwFailureTypeString(ft);
}

void initDtcStore() {
    if (!g_dtcMutex) {
        g_dtcMutex = xSemaphoreCreateMutex();
    }
    dtcStoreClearAll();
}

void dtcStoreBeginScan() {
    dtcStoreClearAll();
}

void dtcStoreClearAll() {
    if (g_dtcMutex) xSemaphoreTake(g_dtcMutex, portMAX_DELAY);
    g_dtcCount = 0U;
    if (DtcEntry* buf = ensureDtcStoreBuf()) {
        memset(buf, 0, MAX_DTC_ENTRIES * sizeof(DtcEntry));
    }
    if (g_dtcMutex) xSemaphoreGive(g_dtcMutex);
}

void dtcStoreAdd(const IcmDiagDtcPayload& pkt) {
    if (pkt.dtc_raw == 0U) return;
    if (g_dtcMutex) xSemaphoreTake(g_dtcMutex, portMAX_DELAY);
    DtcEntry* buf = ensureDtcStoreBuf();
    if (!buf) {
        if (g_dtcMutex) xSemaphoreGive(g_dtcMutex);
        return;
    }

    for (size_t i = 0; i < g_dtcCount; i++) {
        if (buf[i].bus_id == pkt.bus_id &&
            buf[i].req_id == pkt.req_id &&
            buf[i].dtc_raw == pkt.dtc_raw &&
            buf[i].failure_type == pkt.failure_type) {
            buf[i].status = pkt.status;
            formatDtcStatusText(pkt.status, buf[i].stateStr, sizeof(buf[i].stateStr));
            if (g_dtcMutex) xSemaphoreGive(g_dtcMutex);
            return;
        }
    }

    if (g_dtcCount < MAX_DTC_ENTRIES) {
        DtcEntry& e = buf[g_dtcCount++];
        e.bus_id       = pkt.bus_id;
        strncpy(e.ecu_tag, pkt.ecu_tag, sizeof(e.ecu_tag) - 1U);
        e.ecu_tag[sizeof(e.ecu_tag) - 1U] = '\0';
        e.req_id       = pkt.req_id;
        e.dtc_raw      = pkt.dtc_raw;
        e.failure_type = pkt.failure_type;
        e.status       = pkt.status;
        decodeDtcCode(pkt.dtc_raw, e.code);
        strncpy(e.symptom, gmwFailureTypeString(pkt.failure_type), sizeof(e.symptom) - 1U);
        e.symptom[sizeof(e.symptom) - 1U] = '\0';
        formatDtcStatusText(pkt.status, e.stateStr, sizeof(e.stateStr));
        strncpy(e.desc, lookupSaabDtcDesc(e.code, pkt.failure_type), sizeof(e.desc) - 1U);
        e.desc[sizeof(e.desc) - 1U] = '\0';
    }

    if (g_dtcMutex) xSemaphoreGive(g_dtcMutex);
}

size_t dtcStoreCount() {
    if (g_dtcMutex) xSemaphoreTake(g_dtcMutex, portMAX_DELAY);
    const size_t c = g_dtcCount;
    if (g_dtcMutex) xSemaphoreGive(g_dtcMutex);
    return c;
}

void dtcStoreSnapshot(DtcEntry* out, size_t maxOut, size_t& outCount) {
    outCount = 0U;
    if (!out || maxOut == 0U) return;
    if (g_dtcMutex) xSemaphoreTake(g_dtcMutex, portMAX_DELAY);
    DtcEntry* buf = ensureDtcStoreBuf();
    const size_t n = buf ? ((g_dtcCount < maxOut) ? g_dtcCount : maxOut) : 0U;
    if (n > 0U) {
        memcpy(out, buf, n * sizeof(DtcEntry));
    }
    outCount = n;
    if (g_dtcMutex) xSemaphoreGive(g_dtcMutex);
}
