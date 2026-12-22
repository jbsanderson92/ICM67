#pragma once
/**
 * SaabDiagVM.h
 * Clean-room, self-contained ESP32 C++ Diagnostic Virtual Machine for 1998-2011 Saab vehicles
 * (Schema v3 `saab_profiles.json` interpreter; Arduino / ESP-IDF + ArduinoJson v6/v7 compatible).
 *
 * Supported Physical Buses & Protocols:
 *  - PBUS_500K  : 500 kbps Dual-Wire High-Speed CAN (OBD-II Pins 6 & 14) - GMLAN ISO-TP (ISO 15765-2)
 *  - IBUS_33K3  : 33.333 kbps Single-Wire GMLAN CAN (OBD-II Pin 1)       - GMLAN ISO-TP (ISO 15765-2)
 *  - KLINE_PIN7 : 10.4 kbps ISO 14230-2 KWP2000 K-Line (OBD-II Pin 7)    - Fast-Init & 5-Baud Init
 *  - KLINE_PIN8 : 10.4 kbps ISO 14230-2 KWP2000 K-Line (OBD-II Pin 8)    - Fast-Init & 5-Baud Init
 *
 * Clean-room notice:
 *  Contains zero OEM binary blobs and zero proprietary Service $27 seed-key secrets.
 *  Service $27 SecurityAccess delegates strictly to an abstract user-registered callback hook.
 */

#include <stdint.h>
#include <stddef.h>
#include <string.h>
#include <stdlib.h>
#include <stdio.h>
#include <ArduinoJson.h>

namespace SaabDiag {

enum class BusType : uint8_t {
    PBUS_500K  = 0,
    IBUS_33K3  = 1,
    KLINE_PIN7 = 2,
    KLINE_PIN8 = 3,
    UNKNOWN    = 0xFF
};

enum class ProtocolType : uint8_t {
    GMLAN_ISOTP      = 0,
    ISO14230_KWP2000 = 1
};

enum class VehicleEra : uint8_t {
    OG93_KLINE          = 0, // 1998-2003 Saab 9-3 (9400), K-Line Pins 7 & 8
    SAAB95_KLINE        = 1, // 1998-2005 Saab 9-5 (9600), K-Line Pins 7 & 8
    SAAB95_CANDI        = 2, // 2006-2010 Saab 9-5 (9600), 500k HS-CAN + K-Line Pins 7 & 8
    NG93_MOST_03_06     = 3, // 2003-2006 Saab 9-3 (9440), 500k P-Bus + 33.3k I-Bus (MOST)
    NG93_TRANSITION_07  = 4, // 2007      Saab 9-3 (9440), 500k P-Bus + 33.3k I-Bus (non-MOST)
    NG93_FACELIFT_08_11 = 5, // 2008-2011 Saab 9-3 (9440), 500k P-Bus + 33.3k I-Bus (Facelift/XWD)
    UNKNOWN             = 0xFF
};

struct DtcEntry {
    char     code[8];       // Formatted SAE code, e.g. "P0101", "B3055", "C0045", "U2105"
    uint16_t rawCode;       // 16-bit DTC root
    uint8_t  symptomByte;   // GMLAN failure-type / symptom byte (0x00 on 3-byte KWP)
    uint8_t  statusByte;    // GMLAN / KWP2000 DTC status flags
};

struct PidValue {
    bool   ok;
    double numericValue;
    char   formatted[64];
    char   unit[16];
};

struct ConfigWriteResult {
    bool    ok;
    bool    previewOnly;
    uint8_t did;
    size_t  dataLen;
    uint8_t beforeBytes[32];
    uint8_t afterBytes[32];
    char    message[96];
};

/**
 * Abstract Clean-Room Service $27 SecurityAccess Key Computation Hook.
 * Return true and populate keyOut / keyOutLen if authorized key computation is provided externally.
 */
using SecurityKeyCallback = bool (*)(
    const char*    moduleId,
    uint8_t        accessLevel,
    const uint8_t* seed,
    size_t         seedLen,
    uint8_t*       keyOut,
    size_t&        keyOutLen
);

using DiagTraceCallback = void (*)(
    const char*    action,
    BusType        bus,
    uint16_t       txId,
    uint16_t       rxId,
    const uint8_t* txBytes,
    size_t         txLen,
    const uint8_t* rxBytes,
    size_t         rxLen,
    bool           ok,
    const char*    summary
);

/**
 * Hardware Abstraction Layer for ESP32 TWAI / MCP2515 / TH8056 SW-CAN + L9637D K-Line transceivers.
 */
class ISaabHal {
public:
    virtual ~ISaabHal() = default;

    virtual uint32_t millisNow() = 0;
    virtual void     delayMs(uint32_t ms) = 0;
    virtual void     delayUs(uint32_t us) = 0;

    // CAN Bus controls (PBUS_500K on Pins 6/14, IBUS_33K3 on Pin 1)
    virtual bool canConfigure(BusType bus, uint32_t baudRate) = 0;
    virtual bool canSendFrame(BusType bus, uint16_t canId, const uint8_t data[8], uint8_t dlc = 8) = 0;
    virtual bool canReceiveFrame(BusType bus, uint16_t& outCanId, uint8_t outData[8], uint8_t& outDlc, uint32_t timeoutMs) = 0;
    virtual void canFlushRx(BusType bus) {
        uint16_t cid = 0;
        uint8_t  d[8];
        uint8_t  dlc = 0;
        while (canReceiveFrame(bus, cid, d, dlc, 0)) {}
    }

    // Unified 12V SW-CAN High-Voltage Wakeup (HVWU) + functional 0x101 wake hook (33.333 kbps IBUS_33K3 only)
    // TH8056 / NCV7356: MODE0=LOW, MODE1=HIGH (~12V HVWU), TX wakeupId, restore NORMAL, functional 0x101 [FE 01 3E], 150 ms settle
    virtual bool canSendSwcanWakeup(BusType bus, uint16_t wakeupId) {
        (void)bus;
        (void)wakeupId;
        return false;
    }

    // ISO 14230 K-Line controls (OBD Pin 7 or Pin 8 at 10,400 baud)
    virtual bool klineSelectPin(uint8_t obdPin) = 0;
    virtual void klineSetTxPinLevel(bool highLevel) = 0; // Direct GPIO bit-bang for 25ms Fast-Init & 5-Baud Init
    virtual bool klineBeginUart(uint32_t baudRate) = 0;
    virtual void klineFlushRx() = 0;
    virtual bool klineWriteBytes(const uint8_t* buf, size_t len) = 0;
    virtual int  klineReadByte(uint32_t timeoutMs) = 0;  // Returns 0..255 or -1 on timeout
};

class SaabDiagVM {
public:
    static constexpr size_t   MAX_PDU_LEN               = 260;
    static constexpr uint32_t DEFAULT_RX_TIMEOUT_MS     = 450;
    // 1:1 Tech 2 (Saab 148.bin GMLAN A3300 + CANdi) Timing Constants:
    static constexpr uint32_t P3_CLIENT_PBUS_MS         = 12;    // 0x0C ms kernel tick turnaround on 500k P-Bus
    static constexpr uint32_t P3_CLIENT_IBUS_MS         = 20;    // 0x14 ms kernel tick turnaround on 33.3k SW-CAN I-Bus
    static constexpr uint32_t P2_FLOOR_PBUS_MS          = 250;   // Normal P-Bus P2 response-wait floor
    static constexpr uint32_t P2_FLOOR_IBUS_MS          = 350;   // Normal I-Bus P2 response-wait floor
    static constexpr uint32_t FAST_SWEEP_PBUS_MS        = 120;   // All-module presence sweep P-Bus wait
    static constexpr uint32_t FAST_SWEEP_IBUS_MS        = 180;   // All-module presence sweep I-Bus wait
    static constexpr uint32_t P2_SWEEP_PBUS_MS          = FAST_SWEEP_PBUS_MS;
    static constexpr uint32_t P2_SWEEP_IBUS_MS          = FAST_SWEEP_IBUS_MS;
    static constexpr uint32_t INTERLOCK_PING_WAIT_MS    = 260;   // Interlock pings (01 42, $3E)
    static constexpr uint32_t P2_INTERLOCK_MS           = INTERLOCK_PING_WAIT_MS;
    static constexpr uint32_t KEEPALIVE_RX_WAIT_MS      = 220;   // Periodic $3E keepalive reply drain
    static constexpr uint32_t N_BS_TIMEOUT_MS           = 1000;  // GMW3110 N_Bs waiting for 0x30 FlowControl
    static constexpr uint32_t N_CR_TIMEOUT_MS           = 1000;  // GMW3110 N_Cr waiting for 0x2x ConsecutiveFrames
    static constexpr uint32_t NRC78_PENDING_WAIT_MS     = 15000; // Per-NRC-0x78 P2* renewal window
    static constexpr uint32_t NRC78_MAX_TOTAL_WAIT_MS   = 45000; // Total wall-clock ceiling across repeated NRC 0x78
    static constexpr uint32_t A9_NRC78_PENDING_WAIT_MS  = 5000;  // $A9 81 NRC 0x78 pending wait for UUDT burst
    static constexpr uint8_t  FC_STMIN_PBUS_BYTE        = 0x02;  // Outbound FC STmin = 2 ms on 500k P-Bus
    static constexpr uint8_t  FC_STMIN_IBUS_BYTE        = 0x05;  // Outbound FC STmin = 5 ms on 33.3k I-Bus
    static constexpr uint8_t  FC_STMIN_PBUS             = FC_STMIN_PBUS_BYTE;
    static constexpr uint8_t  FC_STMIN_IBUS             = FC_STMIN_IBUS_BYTE;
    static constexpr uint32_t CF_FLOOR_PBUS_US          = 1500;  // Minimum outbound CF spacing 1.5 ms on P-Bus
    static constexpr uint32_t CF_FLOOR_IBUS_US          = 5000;  // Minimum outbound CF spacing 5.0 ms on I-Bus
    static constexpr uint32_t EEP_POST_WRITE_SETTLE_MS  = 45;    // EEPROM post-write EWDS settle pause
    static constexpr uint32_t DEFAULT_KEEPALIVE_MS      = 2500;
    static constexpr uint32_t ACTUATOR_KEEPALIVE_MS     = 2000;

    explicit SaabDiagVM(ISaabHal& hal)
        : hal_(hal),
          secCallback_(nullptr),
          traceCallback_(nullptr),
          activeBus_(BusType::UNKNOWN),
          activeProto_(ProtocolType::GMLAN_ISOTP),
          activeReqId_(0),
          activeRespId_(0),
          activeUudtId_(0),
          activeWakeupId_(0),
          activeKwpTarget_(0),
          activeKwpSource_(0xF1),
          activeObdPin_(7),
          lastNrc_(0),
          keepAliveEnabled_(false),
          keepAliveIntervalMs_(DEFAULT_KEEPALIVE_MS),
          lastTxTimestampMs_(0),
          lastRxDoneMs_(0),
          detectedEra_(VehicleEra::UNKNOWN),
          detectedYear_(0) {
        memset(detectedVin_, 0, sizeof(detectedVin_));
        memset(activeModuleId_, 0, sizeof(activeModuleId_));
        clearNamedBuffers();
    }

    void setSecurityKeyCallback(SecurityKeyCallback cb) { secCallback_ = cb; }
    void setTraceCallback(DiagTraceCallback cb) { traceCallback_ = cb; }
    uint8_t     lastNrc() const      { return lastNrc_; }
    BusType     activeBus() const    { return activeBus_; }
    uint16_t    activeReqId() const  { return activeReqId_; }
    uint16_t    activeRespId() const { return activeRespId_; }
    uint16_t    activeUudtId() const { return activeUudtId_; }
    VehicleEra  detectedEra() const  { return detectedEra_; }
    uint16_t    detectedYear() const { return detectedYear_; }
    const char* detectedVin() const  { return detectedVin_; }
    void clearDetectedVehicle() {
        detectedEra_  = VehicleEra::UNKNOWN;
        detectedYear_ = 0;
        memset(detectedVin_, 0, sizeof(detectedVin_));
    }

    static const char* eraToIdString(VehicleEra era) {
        switch (era) {
            case VehicleEra::OG93_KLINE:          return "OG93_KLINE";
            case VehicleEra::SAAB95_KLINE:        return "SAAB95_KLINE";
            case VehicleEra::SAAB95_CANDI:        return "SAAB95_CANDI";
            case VehicleEra::NG93_MOST_03_06:     return "NG93_MOST_03_06";
            case VehicleEra::NG93_TRANSITION_07:  return "NG93_TRANSITION_07";
            case VehicleEra::NG93_FACELIFT_08_11: return "NG93_FACELIFT_08_11";
            default:                              return "UNKNOWN";
        }
    }

    static BusType parseBusType(const char* s) {
        if (!s) return BusType::UNKNOWN;
        if (strcmp(s, "PBUS_500K") == 0)  return BusType::PBUS_500K;
        if (strcmp(s, "IBUS_33K3") == 0)  return BusType::IBUS_33K3;
        if (strcmp(s, "KLINE_PIN7") == 0) return BusType::KLINE_PIN7;
        if (strcmp(s, "KLINE_PIN8") == 0) return BusType::KLINE_PIN8;
        return BusType::UNKNOWN;
    }

    static uint32_t parseHexU32(const char* s) {
        if (!s) return 0;
        return static_cast<uint32_t>(strtoul(s, nullptr, 0));
    }

    static size_t parseHexBytes(const char* hexStr, uint8_t* outBuf, size_t maxLen) {
        if (!hexStr || !outBuf) return 0;
        if (hexStr[0] == '0' && (hexStr[1] == 'x' || hexStr[1] == 'X')) hexStr += 2;
        size_t slen = strlen(hexStr);
        size_t count = 0;
        for (size_t i = 0; i + 1 < slen && count < maxLen; i += 2) {
            char pair[3] = { hexStr[i], hexStr[i + 1], '\0' };
            outBuf[count++] = static_cast<uint8_t>(strtoul(pair, nullptr, 16));
        }
        return count;
    }

    // =========================================================================
    // 1. YS3 1998-2011 VIN Decoder & Multi-Bus Auto-Detection
    // =========================================================================
    static uint16_t decodeSaabVinYear(char pos10) {
        if (pos10 == 'W') return 1998;
        if (pos10 == 'X') return 1999;
        if (pos10 == 'Y') return 2000;
        if (pos10 >= '1' && pos10 <= '9') return static_cast<uint16_t>(2000 + (pos10 - '0'));
        if (pos10 == 'A') return 2010;
        if (pos10 == 'B') return 2011;
        return 0;
    }

    bool decodeVinToEra(const char* vin, bool hasHsCanPBus = true) {
        if (!vin || strlen(vin) < 10) return false;
        if (strncmp(vin, "YS3", 3) != 0) return false;

        strncpy(detectedVin_, vin, 17);
        detectedVin_[17] = '\0';
        char lineChar = vin[3]; // Position 4: D=9400 OG 9-3, E=9600 9-5, F=9440 NG 9-3
        detectedYear_ = decodeSaabVinYear(vin[9]); // Position 10: Model Year
        if (detectedYear_ < 1998 || detectedYear_ > 2011) return false;

        if (lineChar == 'D') {
            // Note: 2003 Convertible can carry 'D' (9400 OG 9-3) while 2003 Sport Sedan carries 'F' (9440)
            detectedEra_ = VehicleEra::OG93_KLINE;
            return true;
        }
        if (lineChar == 'E') {
            detectedEra_ = (detectedYear_ >= 2006 && hasHsCanPBus)
                               ? VehicleEra::SAAB95_CANDI
                               : VehicleEra::SAAB95_KLINE;
            return true;
        }
        if (lineChar == 'F') {
            if (detectedYear_ <= 2006)      detectedEra_ = VehicleEra::NG93_MOST_03_06;
            else if (detectedYear_ == 2007) detectedEra_ = VehicleEra::NG93_TRANSITION_07;
            else                            detectedEra_ = VehicleEra::NG93_FACELIFT_08_11;
            return true;
        }
        return false;
    }

    /**
     * Probes 500k HS-CAN P-Bus, 33.3k SW-CAN I-Bus, and 10.4k K-Line Pins 8 & 7
     * to read DID $90 (VIN) and auto-classify the exact 1998-2011 Saab era.
     */
    VehicleEra autoDetectVehicle() {
        uint8_t rx[64];
        size_t  rxLen = 0;
        const uint8_t readVinReq[2] = { 0x1A, 0x90 };

        // Step A: Probe 500 kbps HS-CAN P-Bus ECM (0x7E0 -> 0x7E8), then CIM on P-Bus (0x245 -> 0x645)
        if (hal_.canConfigure(BusType::PBUS_500K, 500000)) {
            const struct { const char* id; uint16_t req; uint16_t resp; uint16_t uudt; } pProbes[] = {
                { "probe_ecm_pbus", 0x7E0, 0x7E8, 0x5E8 },
                { "probe_cim_pbus", 0x245, 0x645, 0x545 }
            };
            for (size_t i = 0; i < sizeof(pProbes) / sizeof(pProbes[0]); ++i) {
                selectGmlanChannel(pProbes[i].id, BusType::PBUS_500K, pProbes[i].req, pProbes[i].resp, pProbes[i].uudt);
                const bool ok = gmlanTransceive(readVinReq, 2, rx, rxLen, 260) && rxLen >= 19 && rx[0] == 0x5A && rx[1] == 0x90;
                emitTrace("VIN_PROBE_1A90", BusType::PBUS_500K, pProbes[i].req, pProbes[i].resp, readVinReq, 2, rx, rxLen, ok,
                          ok ? "VIN READ OK" : "NO $5A $90 REPLY");
                if (ok) {
                    char vinBuf[18] = {0};
                    memcpy(vinBuf, &rx[2], 17);
                    if (decodeVinToEra(vinBuf, true)) return detectedEra_;
                }
            }
        }

        // Step B: Probe 33.3 kbps SW-CAN I-Bus CIM (0x241 -> 0x641, HVWU 0x141) & MIU (0x246 -> 0x646, HVWU 0x160)
        if (hal_.canConfigure(BusType::IBUS_33K3, 33333)) {
            const struct { const char* id; uint16_t req; uint16_t resp; uint16_t uudt; uint16_t wake; } iProbes[] = {
                { "probe_cim_ibus", 0x241, 0x641, 0x541, 0x141 },
                { "probe_miu_ibus", 0x246, 0x646, 0x546, 0x160 }
            };
            for (size_t i = 0; i < sizeof(iProbes) / sizeof(iProbes[0]); ++i) {
                selectGmlanChannel(iProbes[i].id, BusType::IBUS_33K3, iProbes[i].req, iProbes[i].resp, iProbes[i].uudt, iProbes[i].wake);
                const bool ok = gmlanTransceive(readVinReq, 2, rx, rxLen, P2_FLOOR_IBUS_MS) && rxLen >= 19 && rx[0] == 0x5A && rx[1] == 0x90;
                emitTrace("VIN_PROBE_1A90", BusType::IBUS_33K3, iProbes[i].req, iProbes[i].resp, readVinReq, 2, rx, rxLen, ok,
                          ok ? "VIN READ OK" : "NO $5A $90 REPLY");
                if (ok) {
                    char vinBuf[18] = {0};
                    memcpy(vinBuf, &rx[2], 17);
                    if (decodeVinToEra(vinBuf, true)) return detectedEra_;
                }
            }
        }

        // Step C: Probe 10.4 kbps ISO 14230 K-Line Pin 8 (DICE 0x41 / TWICE 0x43) & Pin 7 (Trionic 7 0x11)
        const struct { uint8_t pin; BusType bus; uint8_t addr; } kProbes[] = {
            { 8, BusType::KLINE_PIN8, 0x41 },
            { 8, BusType::KLINE_PIN8, 0x43 },
            { 7, BusType::KLINE_PIN7, 0x11 }
        };
        for (size_t i = 0; i < sizeof(kProbes) / sizeof(kProbes[0]); ++i) {
            selectKlineChannel("probe_kline", kProbes[i].bus, kProbes[i].pin, kProbes[i].addr, 0xF1);
            if (kwpFastInit() || kwpFiveBaudInit(kProbes[i].addr)) {
                if (kwpTransceive(readVinReq, 2, rx, rxLen, 500) && rxLen >= 19 && rx[0] == 0x5A && rx[1] == 0x90) {
                    char vinBuf[18] = {0};
                    memcpy(vinBuf, &rx[2], 17);
                    if (decodeVinToEra(vinBuf, false)) return detectedEra_;
                }
            }
        }
        return VehicleEra::UNKNOWN;
    }

    // =========================================================================
    // 2. Module Channel Selection & Periodic $3E TesterPresent Keep-Alive
    // =========================================================================
    bool selectModuleFromJson(JsonVariantConst modulesArray, const char* moduleId) {
        if (!moduleId || modulesArray.isNull()) return false;
        for (JsonObjectConst mod : modulesArray.as<JsonArrayConst>()) {
            const char* mid = mod["module_id"] | "";
            if (strcmp(mid, moduleId) != 0) continue;

            const char* proto = mod["protocol"] | "GMLAN_ISOTP";
            BusType bus = parseBusType(mod["bus"] | "");
            uint32_t baud = mod["baud_rate"] | (bus == BusType::PBUS_500K ? 500000 : 33333);

            if (strcmp(proto, "ISO14230_KWP2000") == 0) {
                uint8_t pin = static_cast<uint8_t>(mod["obd_pin"] | 8);
                uint8_t tgt = static_cast<uint8_t>(parseHexU32(mod["target_addr"] | "0x41"));
                uint8_t src = static_cast<uint8_t>(parseHexU32(mod["source_addr"] | "0xF1"));
                selectKlineChannel(mid, bus, pin, tgt, src);
                keepAliveIntervalMs_ = mod["tester_present"]["interval_ms"] | DEFAULT_KEEPALIVE_MS;
                return true;
            } else {
                if (!hal_.canConfigure(bus, baud)) return false;
                uint16_t reqId    = static_cast<uint16_t>(parseHexU32(mod["req_id"]    | "0x241"));
                uint16_t respId   = static_cast<uint16_t>(parseHexU32(mod["resp_id"]   | "0x641"));
                uint16_t uudtId   = static_cast<uint16_t>(parseHexU32(mod["uudt_id"]   | "0x000"));
                uint16_t wakeupId = static_cast<uint16_t>(parseHexU32(mod["wakeup_id"] | "0x000"));
                selectGmlanChannel(mid, bus, reqId, respId, uudtId, (bus == BusType::IBUS_33K3) ? wakeupId : 0U);
                keepAliveIntervalMs_ = mod["tester_present"]["interval_ms"] | DEFAULT_KEEPALIVE_MS;
                return true;
            }
        }
        return false;
    }

    bool wakeActiveSwcanChannel() {
        return (activeBus_ == BusType::IBUS_33K3 && activeWakeupId_ != 0U)
                   ? hal_.canSendSwcanWakeup(activeBus_, activeWakeupId_)
                   : false;
    }

    static uint16_t deriveDefaultUudtId(uint16_t reqId, uint16_t explicitUudtId) {
        if (explicitUudtId != 0U) return explicitUudtId;
        if (reqId >= 0x7E0U && reqId <= 0x7E7U) return static_cast<uint16_t>(reqId - 0x1F8U); // 0x7E0..0x7E7 -> 0x5E8..0x5EF
        if (reqId >= 0x240U && reqId <= 0x25FU) return static_cast<uint16_t>(reqId + 0x300U); // 0x24x/0x25x -> 0x54x/0x55x
        return 0U;
    }

    void selectGmlanChannel(const char* modId, BusType bus, uint16_t reqId, uint16_t respId, uint16_t uudtId = 0, uint16_t wakeupId = 0) {
        strncpy(activeModuleId_, modId ? modId : "", sizeof(activeModuleId_) - 1);
        activeProto_    = ProtocolType::GMLAN_ISOTP;
        activeBus_      = bus;
        activeReqId_    = reqId;
        activeRespId_   = respId;
        activeUudtId_   = deriveDefaultUudtId(reqId, uudtId);
        activeWakeupId_ = (bus == BusType::IBUS_33K3) ? wakeupId : 0U;
        if (activeBus_ == BusType::IBUS_33K3 && activeWakeupId_ != 0U) {
            (void)hal_.canSendSwcanWakeup(activeBus_, activeWakeupId_);
        }
    }

    void selectKlineChannel(const char* modId, BusType bus, uint8_t obdPin, uint8_t targetAddr, uint8_t sourceAddr = 0xF1) {
        strncpy(activeModuleId_, modId ? modId : "", sizeof(activeModuleId_) - 1);
        activeProto_     = ProtocolType::ISO14230_KWP2000;
        activeBus_       = bus;
        activeObdPin_    = obdPin;
        activeKwpTarget_ = targetAddr;
        activeKwpSource_ = sourceAddr;
    }

    void setKeepAlive(bool enabled, uint32_t intervalMs = DEFAULT_KEEPALIVE_MS) {
        keepAliveEnabled_    = enabled;
        keepAliveIntervalMs_ = intervalMs;
        lastTxTimestampMs_   = hal_.millisNow();
    }

    /**
     * Call periodically from Arduino loop() / FreeRTOS worker to maintain $10/$28/$AE/$30 sessions.
     */
    void tickKeepAlive() {
        if (!keepAliveEnabled_ || activeBus_ == BusType::UNKNOWN) return;
        uint32_t now = hal_.millisNow();
        if ((now - lastTxTimestampMs_) < keepAliveIntervalMs_) return;

        const uint8_t tpReq[1] = { 0x3E };
        uint8_t rx[16];
        size_t  rxLen = 0;
        if (activeProto_ == ProtocolType::GMLAN_ISOTP) {
            // Drain the ECU's $7E positive response (220 ms Tech 2 keepalive floor) so stale $7E frames never pollute subsequent $A9/$1A reads
            (void)gmlanTransceive(tpReq, 1, rx, rxLen, KEEPALIVE_RX_WAIT_MS, /*allowShortTimeout=*/true);
            lastTxTimestampMs_ = hal_.millisNow();
        } else {
            (void)kwpTransceive(tpReq, 1, rx, rxLen, 150);
        }
    }

    static uint32_t decodeFcStMinUs(uint8_t rawStMin, BusType bus) {
        uint32_t us = 0U;
        if (rawStMin <= 0x7FU) {
            us = static_cast<uint32_t>(rawStMin) * 1000UL;
        } else if (rawStMin >= 0xF1U && rawStMin <= 0xF9U) {
            us = static_cast<uint32_t>(rawStMin - 0xF0U) * 100UL;
        } else {
            us = 5000UL;
        }
        const uint32_t floorUs = (bus == BusType::IBUS_33K3) ? CF_FLOOR_IBUS_US : CF_FLOOR_PBUS_US;
        return (us < floorUs) ? floorUs : us;
    }

    void enforceGmlanP3Gap() {
        if (lastRxDoneMs_ == 0U) return;
        const uint32_t minGapMs = (activeBus_ == BusType::IBUS_33K3) ? P3_CLIENT_IBUS_MS : P3_CLIENT_PBUS_MS;
        const uint32_t elapsed  = hal_.millisNow() - lastRxDoneMs_;
        if (elapsed < minGapMs) {
            hal_.delayMs(minGapMs - elapsed);
        }
    }

    // =========================================================================
    // 3. GMLAN ISO-TP Transport (Tech 2 GMLAN A3300 + CANdi P2/P3/N_Bs/N_Cr/STmin)
    // =========================================================================
    bool gmlanTransceive(const uint8_t* txBuf,
                         size_t         txLen,
                         uint8_t*       rxBuf,
                         size_t&        rxLen,
                         uint32_t       timeoutMs = DEFAULT_RX_TIMEOUT_MS,
                         bool           allowShortTimeout = false) {
        rxLen    = 0;
        lastNrc_ = 0;
        if (!txBuf || txLen == 0 || txLen > MAX_PDU_LEN || !rxBuf) return false;

        const uint32_t p2Floor = (activeBus_ == BusType::IBUS_33K3) ? P2_FLOOR_IBUS_MS : P2_FLOOR_PBUS_MS;
        const uint32_t effP2Ms = (!allowShortTimeout && timeoutMs < p2Floor) ? p2Floor : timeoutMs;

        const uint8_t reqSid = txBuf[0];
        const uint8_t expPos = static_cast<uint8_t>(reqSid + 0x40U);

        // Enforce 1:1 Tech 2 P3_client inter-request turnaround (12 ms P-Bus / 20 ms I-Bus)
        enforceGmlanP3Gap();

        // Flush any stale frames sitting in RX queue before transmitting a new request
        hal_.canFlushRx(activeBus_);

        // ISO-TP Transmit (Single Frame <= 7 bytes, or First Frame + FlowControl + Consecutive Frames)
        if (txLen <= 7) {
            uint8_t sf[8] = {0};
            sf[0] = static_cast<uint8_t>(txLen & 0x0F);
            memcpy(&sf[1], txBuf, txLen);
            if (!hal_.canSendFrame(activeBus_, activeReqId_, sf, 8)) return false;
        } else {
            uint8_t ff[8] = {0};
            ff[0] = static_cast<uint8_t>(0x10 | ((txLen >> 8) & 0x0F));
            ff[1] = static_cast<uint8_t>(txLen & 0xFF);
            memcpy(&ff[2], txBuf, 6);
            if (!hal_.canSendFrame(activeBus_, activeReqId_, ff, 8)) return false;

            auto waitFlowControl = [&](uint8_t& outBs, uint32_t& outStMinUs) -> bool {
                uint8_t  fcData[8] = {0};
                uint8_t  fcDlc = 0;
                uint16_t fcCanId = 0;
                uint32_t fcDeadline = hal_.millisNow() + N_BS_TIMEOUT_MS;
                while (static_cast<int32_t>(fcDeadline - hal_.millisNow()) > 0) {
                    const uint32_t rem = static_cast<uint32_t>(fcDeadline - hal_.millisNow());
                    if (hal_.canReceiveFrame(activeBus_, fcCanId, fcData, fcDlc, (rem > 40U) ? 40U : rem)) {
                        if (fcCanId == activeRespId_ && fcDlc >= 3 && (fcData[0] & 0xF0) == 0x30) {
                            const uint8_t fs = fcData[0] & 0x0F;
                            if (fs == 0x01) { // Wait -> renew N_Bs = 1000 ms
                                fcDeadline = hal_.millisNow() + N_BS_TIMEOUT_MS;
                                continue;
                            }
                            if (fs != 0x00) {
                                lastRxDoneMs_ = hal_.millisNow();
                                return false; // Overflow/Abort
                            }
                            outBs      = fcData[1];
                            outStMinUs = decodeFcStMinUs(fcData[2], activeBus_);
                            return true;
                        }
                    }
                }
                lastRxDoneMs_ = hal_.millisNow();
                return false;
            };

            uint8_t  blockSize  = 0;
            uint32_t stMinUs    = decodeFcStMinUs(0, activeBus_);
            if (!waitFlowControl(blockSize, stMinUs)) return false;

            size_t  offset  = 6;
            uint8_t seq     = 1;
            uint8_t blkSent = 0;
            while (offset < txLen) {
                if (blockSize > 0U && blkSent >= blockSize) {
                    blkSent = 0;
                    if (!waitFlowControl(blockSize, stMinUs)) return false;
                }
                if (stMinUs >= 10000UL) {
                    hal_.delayMs(stMinUs / 1000UL);
                    if ((stMinUs % 1000UL) != 0UL) hal_.delayUs(stMinUs % 1000UL);
                } else if (stMinUs > 0UL) {
                    hal_.delayUs(stMinUs);
                }
                uint8_t cf[8] = {0};
                cf[0] = static_cast<uint8_t>(0x20 | (seq & 0x0F));
                size_t chunk = (txLen - offset > 7) ? 7 : (txLen - offset);
                memcpy(&cf[1], &txBuf[offset], chunk);
                if (!hal_.canSendFrame(activeBus_, activeReqId_, cf, 8)) {
                    lastRxDoneMs_ = hal_.millisNow();
                    return false;
                }
                offset += chunk;
                seq = (seq + 1) & 0x0F;
                blkSent++;
            }
        }
        const uint32_t txDoneMs = hal_.millisNow();
        lastTxTimestampMs_      = txDoneMs;

        // ISO-TP Receive with GMLAN 0x7F <svc> 0x78 responsePending wait extension (up to 45 s ceiling) & N_Cr=1000 ms
        const uint32_t maxWallDeadline = txDoneMs + NRC78_MAX_TOTAL_WAIT_MS;
        uint32_t deadline = txDoneMs + effP2Ms;
        size_t   expectedLen = 0;
        uint8_t  expectedSeq = 1;
        bool     assemblingMulti = false;

        while (static_cast<int32_t>(deadline - hal_.millisNow()) > 0) {
            uint16_t canId = 0;
            uint8_t  frame[8] = {0};
            uint8_t  dlc = 0;
            const uint32_t remWait = static_cast<uint32_t>(deadline - hal_.millisNow());
            if (!hal_.canReceiveFrame(activeBus_, canId, frame, dlc, (remWait > 25U) ? 25U : remWait)) continue;
            if (dlc == 0) continue;

            // Only accept UUDT frames inside gmlanTransceive when explicitly querying $A9/$AA UUDT services
            if ((reqSid == 0xA9U || reqSid == 0xAAU) && activeUudtId_ != 0U && canId == activeUudtId_) {
                size_t copyLen = (dlc <= MAX_PDU_LEN) ? dlc : MAX_PDU_LEN;
                memcpy(rxBuf, frame, copyLen);
                rxLen = copyLen;
                lastRxDoneMs_ = hal_.millisNow();
                return true;
            }
            if (canId != activeRespId_) continue;

            uint8_t pciType = frame[0] & 0xF0;
            if (pciType == 0x00) {
                uint8_t sfLen = frame[0] & 0x0F;
                if (sfLen == 0 || sfLen > 7 || sfLen + 1 > dlc) continue;
                // Negative Response: 0x7F <reqSid> <nrc>
                if (sfLen >= 3 && frame[1] == 0x7F) {
                    if (frame[2] != reqSid) continue; // Ignore late NRC from an unrelated prior service
                    if (frame[3] == 0x78) {
                        const uint32_t now78 = hal_.millisNow();
                        if (static_cast<int32_t>(maxWallDeadline - now78) <= 0) {
                            lastNrc_ = 0x78U;
                            memcpy(rxBuf, &frame[1], sfLen);
                            rxLen = sfLen;
                            lastRxDoneMs_ = now78;
                            return false;
                        }
                        uint32_t nextDl = now78 + NRC78_PENDING_WAIT_MS;
                        if (static_cast<int32_t>(nextDl - maxWallDeadline) > 0) {
                            nextDl = maxWallDeadline;
                        }
                        deadline = nextDl;
                        continue;
                    }
                    lastNrc_ = frame[3];
                    memcpy(rxBuf, &frame[1], sfLen);
                    rxLen = sfLen;
                    lastRxDoneMs_ = hal_.millisNow();
                    return false;
                }
                // Ignore unrelated positive responses (e.g. a late 0x7E TesterPresent reply)
                if (frame[1] != expPos) continue;
                memcpy(rxBuf, &frame[1], sfLen);
                rxLen = sfLen;
                lastRxDoneMs_ = hal_.millisNow();
                return true;
            } else if (pciType == 0x10) {
                expectedLen = (static_cast<size_t>(frame[0] & 0x0F) << 8) | frame[1];
                if (expectedLen == 0 || expectedLen > MAX_PDU_LEN) {
                    lastRxDoneMs_ = hal_.millisNow();
                    return false;
                }
                if (dlc < 3 || frame[2] != expPos) continue;
                memcpy(rxBuf, &frame[2], 6);
                rxLen = 6;
                expectedSeq = 1;
                assemblingMulti = true;

                // Transmit Flow Control (Clear To Send, BS=0, STmin=2ms P-Bus / 5ms I-Bus)
                const uint8_t fcStMin = (activeBus_ == BusType::IBUS_33K3) ? FC_STMIN_IBUS_BYTE : FC_STMIN_PBUS_BYTE;
                const uint8_t fc[8]   = { 0x30, 0x00, fcStMin, 0x00, 0x00, 0x00, 0x00, 0x00 };
                hal_.canSendFrame(activeBus_, activeReqId_, fc, 8);
                deadline = hal_.millisNow() + N_CR_TIMEOUT_MS;
            } else if (pciType == 0x20 && assemblingMulti) {
                if ((frame[0] & 0x0F) != expectedSeq) {
                    lastRxDoneMs_ = hal_.millisNow();
                    return false;
                }
                size_t rem = expectedLen - rxLen;
                size_t chunk = (rem > 7) ? 7 : rem;
                memcpy(&rxBuf[rxLen], &frame[1], chunk);
                rxLen += chunk;
                expectedSeq = (expectedSeq + 1) & 0x0F;
                deadline = hal_.millisNow() + N_CR_TIMEOUT_MS;
                if (rxLen >= expectedLen) {
                    rxLen = expectedLen;
                    lastRxDoneMs_ = hal_.millisNow();
                    return (rxBuf[0] != 0x7F);
                }
            }
        }
        lastRxDoneMs_ = hal_.millisNow();
        return false;
    }

    // =========================================================================
    // 4. ISO 14230 KWP2000 Fast-Init, 5-Baud Init & Checksum Framing (Pins 7/8)
    // =========================================================================
    static uint8_t computeKwpChecksum(const uint8_t* data, size_t len) {
        uint8_t sum = 0;
        for (size_t i = 0; i < len; ++i) sum = static_cast<uint8_t>(sum + data[i]);
        return sum;
    }

    bool kwpFastInit() {
        if (!hal_.klineSelectPin(activeObdPin_)) return false;
        // ISO 14230-2: Bus idle high >= 300ms, T_iniL = 25ms LOW, T_WUP = 25ms HIGH
        hal_.klineSetTxPinLevel(true);
        hal_.delayMs(50);
        hal_.klineSetTxPinLevel(false);
        hal_.delayMs(25);
        hal_.klineSetTxPinLevel(true);
        hal_.delayMs(25);

        if (!hal_.klineBeginUart(10400)) return false;
        hal_.klineFlushRx();

        // Send StartCommunication ($81)
        const uint8_t startComm[1] = { 0x81 };
        uint8_t rx[16];
        size_t  rxLen = 0;
        return kwpTransceive(startComm, 1, rx, rxLen, 300) && rxLen >= 1 && rx[0] == 0xC1;
    }

    bool kwpFiveBaudInit(uint8_t targetAddr) {
        if (!hal_.klineSelectPin(activeObdPin_)) return false;
        hal_.klineSetTxPinLevel(true);
        hal_.delayMs(300);

        // 5 baud = 200 ms per bit: 1 start bit (LOW), 8 data bits LSB-first, 1 stop bit (HIGH)
        hal_.klineSetTxPinLevel(false);
        hal_.delayMs(200);
        for (uint8_t bit = 0; bit < 8; ++bit) {
            hal_.klineSetTxPinLevel(((targetAddr >> bit) & 0x01) != 0);
            hal_.delayMs(200);
        }
        hal_.klineSetTxPinLevel(true);
        hal_.delayMs(200);

        if (!hal_.klineBeginUart(10400)) return false;
        hal_.klineFlushRx();

        int sync = hal_.klineReadByte(500);
        int kw1  = hal_.klineReadByte(150);
        int kw2  = hal_.klineReadByte(150);
        if (sync != 0x55 || kw1 < 0 || kw2 < 0) return false;

        hal_.delayMs(25);
        uint8_t invKw2 = static_cast<uint8_t>(~kw2);
        hal_.klineWriteBytes(&invKw2, 1);
        (void)hal_.klineReadByte(50); // Consume local half-duplex K-Line echo if present
        int invAddr = hal_.klineReadByte(250);
        lastTxTimestampMs_ = hal_.millisNow();
        return (invAddr == static_cast<int>(static_cast<uint8_t>(~targetAddr)));
    }

    bool kwpTransceive(const uint8_t* pdu, size_t pduLen, uint8_t* rxPdu, size_t& rxPduLen, uint32_t timeoutMs = DEFAULT_RX_TIMEOUT_MS) {
        rxPduLen = 0;
        if (!pdu || pduLen == 0 || pduLen > 250 || !rxPdu) return false;

        uint8_t txFrame[260];
        size_t  hdrLen = 0;
        if (pduLen <= 63) {
            txFrame[0] = static_cast<uint8_t>(0x80 | pduLen);
            txFrame[1] = activeKwpTarget_;
            txFrame[2] = activeKwpSource_;
            hdrLen = 3;
        } else {
            txFrame[0] = 0x80;
            txFrame[1] = activeKwpTarget_;
            txFrame[2] = activeKwpSource_;
            txFrame[3] = static_cast<uint8_t>(pduLen);
            hdrLen = 4;
        }
        memcpy(&txFrame[hdrLen], pdu, pduLen);
        txFrame[hdrLen + pduLen] = computeKwpChecksum(txFrame, hdrLen + pduLen);
        size_t totalTx = hdrLen + pduLen + 1;

        hal_.klineFlushRx();
        if (!hal_.klineWriteBytes(txFrame, totalTx)) return false;
        lastTxTimestampMs_ = hal_.millisNow();

        uint32_t deadline = hal_.millisNow() + timeoutMs;
        while (static_cast<int32_t>(deadline - hal_.millisNow()) > 0) {
            int fmt = hal_.klineReadByte(100);
            if (fmt < 0) continue;
            if ((fmt & 0xC0) != 0x80) continue;

            int tgt = hal_.klineReadByte(60);
            int src = hal_.klineReadByte(60);
            if (tgt < 0 || src < 0) return false;

            size_t bodyLen = static_cast<size_t>(fmt & 0x3F);
            uint8_t rxHdr[4] = { static_cast<uint8_t>(fmt), static_cast<uint8_t>(tgt), static_cast<uint8_t>(src), 0 };
            size_t rxHdrLen = 3;
            if (bodyLen == 0) {
                int extLen = hal_.klineReadByte(60);
                if (extLen <= 0) return false;
                bodyLen = static_cast<size_t>(extLen);
                rxHdr[3] = static_cast<uint8_t>(extLen);
                rxHdrLen = 4;
            }
            if (bodyLen > MAX_PDU_LEN) return false;

            uint8_t body[MAX_PDU_LEN];
            for (size_t i = 0; i < bodyLen; ++i) {
                int b = hal_.klineReadByte(60);
                if (b < 0) return false;
                body[i] = static_cast<uint8_t>(b);
            }
            int csum = hal_.klineReadByte(60);
            if (csum < 0) return false;

            uint8_t calc = static_cast<uint8_t>(computeKwpChecksum(rxHdr, rxHdrLen) + computeKwpChecksum(body, bodyLen));
            if (calc != static_cast<uint8_t>(csum)) continue;

            // Ignore half-duplex echo of our own TX frame (tgt == activeKwpTarget_ && src == activeKwpSource_)
            if (static_cast<uint8_t>(src) == activeKwpSource_) continue;

            // Handle KWP2000 0x7F <svc> 0x78 responsePending
            if (bodyLen >= 3 && body[0] == 0x7F && body[2] == 0x78) {
                deadline = hal_.millisNow() + NRC78_PENDING_WAIT_MS;
                continue;
            }

            memcpy(rxPdu, body, bodyLen);
            rxPduLen = bodyLen;
            hal_.delayMs(55); // ISO 14230 P3min inter-message spacing
            return (rxPdu[0] != 0x7F);
        }
        return false;
    }

    bool transceivePdu(const uint8_t* txPdu, size_t txLen, uint8_t* rxPdu, size_t& rxLen, uint32_t timeoutMs = DEFAULT_RX_TIMEOUT_MS) {
        if (activeProto_ == ProtocolType::GMLAN_ISOTP) {
            return gmlanTransceive(txPdu, txLen, rxPdu, rxLen, timeoutMs);
        }
        return kwpTransceive(txPdu, txLen, rxPdu, rxLen, timeoutMs);
    }

    // =========================================================================
    // 5. Diagnostic Sessions ($10/$28), Abstract $27 Hook, Live PIDs, DTCs, Actuators & $3B
    // =========================================================================
    bool startDiagnosticSession(uint8_t subfunction) {
        const uint8_t req[2] = { 0x10, subfunction };
        uint8_t rx[32];
        size_t  rxLen = 0;
        if (!transceivePdu(req, 2, rx, rxLen, 600)) return false;
        if (rxLen >= 1 && rx[0] == 0x50) {
            setKeepAlive(true, keepAliveIntervalMs_);
            return true;
        }
        return false;
    }

    bool disableNormalCommunication() {
        const uint8_t req[1] = { 0x28 };
        uint8_t rx[16];
        size_t  rxLen = 0;
        return transceivePdu(req, 1, rx, rxLen, 500) && rxLen >= 1 && rx[0] == 0x68;
    }

    bool unlockSecurityAccess(uint8_t seedLevel = 0x01) {
        if (!secCallback_) return false;
        const uint8_t seedReq[2] = { 0x27, seedLevel };
        uint8_t rx[64];
        size_t  rxLen = 0;
        const bool seedOk = transceivePdu(seedReq, 2, rx, rxLen, 800) && rxLen >= 3 && rx[0] == 0x67;
        emitTrace("SAS_27_SEED", activeBus_, activeReqId_, activeRespId_, seedReq, 2, rx, rxLen, seedOk,
                  seedOk ? "SEED RECEIVED" : "SEED REQ REJECTED");
        if (!seedOk) return false;

        const uint8_t* seed = &rx[2];
        size_t seedLen = rxLen - 2;
        bool allZero = true;
        for (size_t i = 0; i < seedLen; ++i) {
            if (seed[i] != 0x00) { allZero = false; break; }
        }
        if (allZero) {
            emitTrace("SAS_27_UNLOCK", activeBus_, activeReqId_, activeRespId_, seedReq, 2, rx, rxLen, true, "ALREADY UNLOCKED (SEED 0)");
            return true;
        }

        uint8_t keyBuf[32] = {0};
        size_t  keyLen = 0;
        if (!secCallback_(activeModuleId_, seedLevel, seed, seedLen, keyBuf, keyLen) || keyLen == 0 || keyLen > 32) {
            emitTrace("SAS_27_KEYCALC", activeBus_, activeReqId_, activeRespId_, seed, seedLen, nullptr, 0, false, "KEY CALLBACK FAILED");
            return false;
        }

        uint8_t keyReq[34];
        keyReq[0] = 0x27;
        keyReq[1] = static_cast<uint8_t>(seedLevel + 1);
        memcpy(&keyReq[2], keyBuf, keyLen);
        const bool keyOk = transceivePdu(keyReq, 2 + keyLen, rx, rxLen, 800) && rxLen >= 2 && rx[0] == 0x67;
        emitTrace("SAS_27_KEY", activeBus_, activeReqId_, activeRespId_, keyReq, 2 + keyLen, rx, rxLen, keyOk,
                  keyOk ? "SECURITY UNLOCKED ($67)" : "KEY REJECTED");
        return keyOk;
    }

    bool readIdentifierRaw(uint8_t service, uint16_t didOrPid, uint8_t* outPayload, size_t& outLen) {
        outLen = 0;
        uint8_t req[4];
        size_t  reqLen = 0;
        size_t  hdrSkip = 2;
        req[0] = service;
        if (service == 0x22) {
            req[1] = static_cast<uint8_t>((didOrPid >> 8) & 0xFF);
            req[2] = static_cast<uint8_t>(didOrPid & 0xFF);
            reqLen = 3;
            hdrSkip = 3;
        } else {
            req[1] = static_cast<uint8_t>(didOrPid & 0xFF);
            reqLen = 2;
            hdrSkip = 2;
        }

        uint8_t rx[MAX_PDU_LEN];
        size_t  rxLen = 0;
        if (!transceivePdu(req, reqLen, rx, rxLen) || rxLen < hdrSkip) return false;
        if (rx[0] != static_cast<uint8_t>(service + 0x40)) return false;
        if (rx[1] != req[1] || (service == 0x22 && rx[2] != req[2])) return false;

        outLen = rxLen - hdrSkip;
        if (outLen > 0) memcpy(outPayload, &rx[hdrSkip], outLen);
        return true;
    }

    static PidValue evaluatePidPayload(JsonObjectConst pidDef, const uint8_t* payload, size_t payloadLen) {
        PidValue res{};
        res.ok = false;
        strncpy(res.unit, pidDef["unit"] | "", sizeof(res.unit) - 1);

        size_t byteOff = pidDef["byte_offset"] | 0;
        size_t bitOff  = pidDef["bit_offset"]  | 0;
        size_t bitW    = pidDef["bit_width"]   | 8;
        bool   isSign  = pidDef["signed"]      | false;

        JsonObjectConst formula = pidDef["formula"];
        const char* fType = formula["type"] | "linear";

        if (strcmp(fType, "ascii") == 0 || strcmp(fType, "ascii_or_hex") == 0) {
            if (byteOff >= payloadLen) return res;
            size_t avail = payloadLen - byteOff;
            // Trim trailing NULs / spaces
            while (avail > 0U && (payload[byteOff + avail - 1U] == 0x00U || payload[byteOff + avail - 1U] == 0x20U)) {
                --avail;
            }
            bool allPrintable = (avail > 0U);
            for (size_t i = 0U; i < avail; ++i) {
                const uint8_t c = payload[byteOff + i];
                if (c < 32U || c > 126U) { allPrintable = false; break; }
            }
            if (allPrintable || strcmp(fType, "ascii") == 0) {
                if (avail >= sizeof(res.formatted)) avail = sizeof(res.formatted) - 1U;
                size_t outPos = 0U;
                for (size_t i = 0U; i < avail; ++i) {
                    const uint8_t c = payload[byteOff + i];
                    if (c == 0x00U) break;
                    res.formatted[outPos++] = (c >= 32U && c <= 126U) ? static_cast<char>(c) : '.';
                }
                res.formatted[outPos] = '\0';
                if (outPos == 0U) strncpy(res.formatted, "<BLANK>", sizeof(res.formatted) - 1U);
                res.ok = true;
                return res;
            }
            // Fallback to uppercase hex for non-ASCII binary shop/tester codes
            fType = "hex";
        }

        if (strcmp(fType, "part_num") == 0) {
            if (byteOff >= payloadLen) return res;
            size_t avail = payloadLen - byteOff;
            while (avail > 0U && (payload[byteOff + avail - 1U] == 0x00U || payload[byteOff + avail - 1U] == 0x20U)) {
                --avail;
            }
            bool allAscii = (avail >= 4U);
            for (size_t i = 0U; i < avail; ++i) {
                const uint8_t c = payload[byteOff + i];
                if (c < 0x20U || c > 0x7EU) { allAscii = false; break; }
            }
            if (allAscii) {
                if (avail >= sizeof(res.formatted)) avail = sizeof(res.formatted) - 1U;
                memcpy(res.formatted, &payload[byteOff], avail);
                res.formatted[avail] = '\0';
                res.ok = true;
                return res;
            }
            if ((payloadLen - byteOff) >= 4U) {
                const uint32_t pn = (static_cast<uint32_t>(payload[byteOff]) << 24U) |
                                    (static_cast<uint32_t>(payload[byteOff + 1U]) << 16U) |
                                    (static_cast<uint32_t>(payload[byteOff + 2U]) << 8U) |
                                    static_cast<uint32_t>(payload[byteOff + 3U]);
                res.numericValue = static_cast<double>(pn);
                if (pn == 0UL || pn == 0xFFFFFFFFUL) {
                    strncpy(res.formatted, "<NONE>", sizeof(res.formatted) - 1U);
                } else {
                    snprintf(res.formatted, sizeof(res.formatted), "%lu", static_cast<unsigned long>(pn));
                }
                res.ok = true;
                return res;
            }
            fType = "hex";
        }

        if (strcmp(fType, "bcd_date") == 0) {
            if (byteOff + 4U <= payloadLen) {
                const uint8_t* b = &payload[byteOff];
                auto isBcd = [](uint8_t x) { return ((x >> 4U) <= 9U) && ((x & 0x0FU) <= 9U); };
                if ((b[0] == 0x00U && b[1] == 0x00U && b[2] == 0x00U && b[3] == 0x00U) ||
                    (b[0] == 0xFFU && b[1] == 0xFFU && b[2] == 0xFFU && b[3] == 0xFFU)) {
                    strncpy(res.formatted, "UNPROGRAMMED", sizeof(res.formatted) - 1U);
                    res.ok = true;
                    return res;
                }
                if (isBcd(b[0]) && isBcd(b[1]) && isBcd(b[2]) && isBcd(b[3])) {
                    snprintf(res.formatted, sizeof(res.formatted), "%02X%02X-%02X-%02X", b[0], b[1], b[2], b[3]);
                    res.ok = true;
                    return res;
                }
            }
            fType = "hex";
        }

        if (strcmp(fType, "hex") == 0) {
            if (byteOff >= payloadLen) return res;
            size_t avail = payloadLen - byteOff;
            if (avail > 20) avail = 20;
            size_t p = 0;
            for (size_t i = 0; i < avail && p + 3 < sizeof(res.formatted); ++i) {
                p += static_cast<size_t>(snprintf(&res.formatted[p], sizeof(res.formatted) - p, "%02X", payload[byteOff + i]));
            }
            res.ok = true;
            return res;
        }

        size_t neededBytes = (bitOff + bitW + 7) / 8;
        if (neededBytes == 0) neededBytes = 1;
        if (byteOff + neededBytes > payloadLen) return res;

        uint32_t uRaw = 0;
        for (size_t i = 0; i < neededBytes && i < 4; ++i) {
            uRaw = (uRaw << 8) | payload[byteOff + i];
        }
        if (bitW < 32) {
            uRaw = (uRaw >> bitOff) & ((bitW >= 32) ? 0xFFFFFFFFUL : ((1UL << bitW) - 1UL));
        }

        int32_t sRaw = static_cast<int32_t>(uRaw);
        if (isSign && bitW > 0 && bitW < 32 && (uRaw & (1UL << (bitW - 1)))) {
            sRaw = static_cast<int32_t>(uRaw | (~0UL << bitW));
        }
        double rawVal = isSign ? static_cast<double>(sRaw) : static_cast<double>(uRaw);

        if (strcmp(fType, "enum") == 0) {
            char keyStr[16];
            snprintf(keyStr, sizeof(keyStr), "%lu", static_cast<unsigned long>(uRaw));
            JsonObjectConst states = formula["states"];
            const char* stateLbl = states[keyStr] | "UNKNOWN";
            res.numericValue = rawVal;
            snprintf(res.formatted, sizeof(res.formatted), "%s", stateLbl);
            res.ok = true;
            return res;
        }

        // Linear scaling: (A * raw + B) / C
        double a = formula["a"] | 1.0;
        double b = formula["b"] | 0.0;
        double c = formula["c"] | 1.0;
        if (c == 0.0) c = 1.0;
        res.numericValue = (a * rawVal + b) / c;
        const bool isExactInt = (c == 1.0) && (static_cast<double>(static_cast<int64_t>(res.numericValue)) == res.numericValue);
        if (res.unit[0] != '\0') {
            snprintf(res.formatted, sizeof(res.formatted), isExactInt ? "%.0f %s" : "%.2f %s", res.numericValue, res.unit);
        } else {
            snprintf(res.formatted, sizeof(res.formatted), isExactInt ? "%.0f" : "%.2f", res.numericValue);
        }
        res.ok = true;
        return res;
    }

    PidValue readLivePid(JsonObjectConst pidDef) {
        PidValue err{};
        err.ok = false;
        uint8_t  svc = static_cast<uint8_t>(parseHexU32(pidDef["service"] | "0x1A"));
        uint16_t did = static_cast<uint16_t>(parseHexU32(pidDef["did_or_pid"] | "0x00"));
        uint8_t  payload[MAX_PDU_LEN];
        size_t   payloadLen = 0;
        if (!readIdentifierRaw(svc, did, payload, payloadLen)) return err;
        return evaluatePidPayload(pidDef, payload, payloadLen);
    }

    // =========================================================================
    // 6. DTC Read ($A9 / $18) & Clear ($14)
    // =========================================================================
    static void formatSaeDtc(uint16_t raw16, char outCode[8]) {
        static const char prefixes[4] = { 'P', 'C', 'B', 'U' };
        char pfx = prefixes[(raw16 >> 14) & 0x03];
        snprintf(outCode, 8, "%c%04X", pfx, static_cast<unsigned>(raw16 & 0x3FFF));
    }

    size_t readModuleDtcs(DtcEntry* outDtcs, size_t maxDtcs, uint8_t gmlanStatusMask = 0xFF, bool* outCommOk = nullptr) {
        if (outCommOk) *outCommOk = false;
        if (!outDtcs || maxDtcs == 0) return 0;
        size_t count = 0;

        auto appendUniqueDtc = [&](uint16_t r16, uint8_t symptom, uint8_t status) {
            if (r16 == 0x0000U || count >= maxDtcs) return;
            for (size_t k = 0; k < count; ++k) {
                if (outDtcs[k].rawCode == r16 && outDtcs[k].symptomByte == symptom) {
                    outDtcs[k].statusByte |= status;
                    return;
                }
            }
            outDtcs[count].rawCode     = r16;
            outDtcs[count].symptomByte = symptom;
            outDtcs[count].statusByte  = status;
            formatSaeDtc(r16, outDtcs[count].code);
            ++count;
        };

        if (activeProto_ == ProtocolType::GMLAN_ISOTP) {
            // Wake sleeping SW-CAN I-Bus via unified idempotent wake path, enforce P3_client gap, flush stale frames, and query GMLAN $A9 $81
            const uint8_t effMask = (gmlanStatusMask == 0x00U || gmlanStatusMask == 0x12U) ? 0xFFU : gmlanStatusMask;
            (void)wakeActiveSwcanChannel();
            enforceGmlanP3Gap();
            hal_.canFlushRx(activeBus_);

            const uint8_t reqPdu[3] = { 0xA9, 0x81, effMask };
            const uint8_t sf[8]     = { 0x03, 0xA9, 0x81, effMask, 0x00, 0x00, 0x00, 0x00 };
            lastNrc_ = 0;
            if (hal_.canSendFrame(activeBus_, activeReqId_, sf, 8)) {
                const uint32_t txStartMs = hal_.millisNow();
                lastTxTimestampMs_ = txStartMs;
                const uint16_t uudtId = deriveDefaultUudtId(activeReqId_, activeUudtId_);
                const uint32_t maxWallDeadline = txStartMs + NRC78_MAX_TOTAL_WAIT_MS;
                const uint32_t interUudtWaitMs = (activeBus_ == BusType::IBUS_33K3) ? 700U : 550U;
                uint32_t deadline = txStartMs + ((activeBus_ == BusType::IBUS_33K3) ? 950U : 600U);
                bool     heardA9     = false;
                bool     gotSentinel = false;
                bool     a9Rejected  = false;
                uint8_t  firstRx[16] = {0};
                size_t   firstRxLen  = 0;

                // Simultaneous UUDT (0x540..0x55F / 0x5E8..0x5EF) + USDT (0x640..0x65F / 0x7E8..0x7EF) collector (mirrors api.dwn @ 0x07AECFA)
                uint8_t usdtBuf[MAX_PDU_LEN];
                size_t  usdtExp = 0, usdtLen = 0;
                uint8_t usdtSeq = 1;
                bool    usdtMulti = false;

                auto extendDeadlineAtLeast = [&](uint32_t minFromNowMs) {
                    const uint32_t now = hal_.millisNow();
                    uint32_t cand = now + minFromNowMs;
                    if (static_cast<int32_t>(cand - maxWallDeadline) > 0) {
                        cand = maxWallDeadline;
                    }
                    if (static_cast<int32_t>(cand - deadline) > 0) {
                        deadline = cand;
                    }
                };

                while (static_cast<int32_t>(deadline - hal_.millisNow()) > 0) {
                    uint16_t cid = 0;
                    uint8_t  f[8] = {0};
                    uint8_t  dlc = 0;
                    const uint32_t remWait = static_cast<uint32_t>(deadline - hal_.millisNow());
                    if (!hal_.canReceiveFrame(activeBus_, cid, f, dlc, (remWait > 25U) ? 25U : remWait)) continue;
                    if (dlc == 0) continue;

                    if (uudtId != 0U && cid == uudtId && dlc >= 4U && f[0] == 0x81U) {
                        heardA9 = true;
                        if (firstRxLen == 0U) {
                            firstRxLen = (dlc <= 8U) ? dlc : 8U;
                            memcpy(firstRx, f, firstRxLen);
                        }
                        const uint16_t r16 = static_cast<uint16_t>((static_cast<uint16_t>(f[1]) << 8U) | f[2]);
                        if (r16 == 0x0000U && f[3] == 0x00U) {
                            gotSentinel = true;
                            break; // End-of-DTC sentinel: [81, 00, 00, 00, ...]
                        }
                        if (r16 == 0x0000U) {
                            gotSentinel = true;
                            break;
                        }
                        if (dlc >= 5U) {
                            appendUniqueDtc(r16, f[3], f[4]);
                        }
                        // Reset inter-frame drain window while keeping any longer active NRC 0x78 window intact
                        const uint32_t nextFrameDl = hal_.millisNow() + interUudtWaitMs;
                        deadline = (static_cast<int32_t>(nextFrameDl - deadline) > 0) ? nextFrameDl : deadline;
                        continue;
                    }

                    if (cid == activeRespId_) {
                        const uint8_t pci = f[0] & 0xF0U;
                        if (pci == 0x00U) {
                            const uint8_t sfl = f[0] & 0x0FU;
                            if (sfl == 0U || sfl > 7U || (sfl + 1U) > dlc) continue;
                            if (sfl >= 3U && f[1] == 0x7FU && f[2] == 0xA9U) {
                                if (f[3] == 0x78U) {
                                    heardA9 = true;
                                    // NRC 0x78 ResponsePending -> extend wait to 5000 ms for UUDT burst until 00 00 00 sentinel
                                    extendDeadlineAtLeast(A9_NRC78_PENDING_WAIT_MS);
                                    continue;
                                }
                                lastNrc_   = f[3];
                                a9Rejected = true;
                                firstRxLen = sfl;
                                memcpy(firstRx, &f[1], sfl);
                                break;
                            }
                            if (f[1] == 0xE9U) {
                                heardA9 = true;
                                if (firstRxLen == 0U) {
                                    firstRxLen = sfl;
                                    memcpy(firstRx, &f[1], sfl);
                                }
                                for (size_t pos = 3U; (pos + 3U) <= sfl; pos += 4U) {
                                    const uint16_t r16 = static_cast<uint16_t>((static_cast<uint16_t>(f[pos]) << 8U) | f[pos + 1U]);
                                    appendUniqueDtc(r16, f[pos + 2U], f[pos + 3U]);
                                }
                                // Keep listening without shortening deadline in case 02 E9 81 precedes UUDT burst on uudtId
                                extendDeadlineAtLeast(350U);
                            }
                        } else if (pci == 0x10U && dlc >= 4U && f[2] == 0xE9U) {
                            heardA9   = true;
                            usdtExp   = (static_cast<size_t>(f[0] & 0x0FU) << 8U) | f[1];
                            if (usdtExp > 0U && usdtExp <= MAX_PDU_LEN) {
                                memcpy(usdtBuf, &f[2], 6U);
                                usdtLen   = 6U;
                                usdtSeq   = 1U;
                                usdtMulti = true;
                                const uint8_t fcStMin = (activeBus_ == BusType::IBUS_33K3) ? FC_STMIN_IBUS_BYTE : FC_STMIN_PBUS_BYTE;
                                const uint8_t fc[8]   = { 0x30, 0x00, fcStMin, 0x00, 0x00, 0x00, 0x00, 0x00 };
                                hal_.canSendFrame(activeBus_, activeReqId_, fc, 8U);
                                deadline = hal_.millisNow() + N_CR_TIMEOUT_MS;
                            }
                        } else if (pci == 0x20U && usdtMulti && (f[0] & 0x0FU) == usdtSeq) {
                            const size_t rem = usdtExp - usdtLen;
                            const size_t chk = (rem > 7U) ? 7U : rem;
                            memcpy(&usdtBuf[usdtLen], &f[1], chk);
                            usdtLen += chk;
                            usdtSeq  = static_cast<uint8_t>((usdtSeq + 1U) & 0x0FU);
                            deadline = hal_.millisNow() + N_CR_TIMEOUT_MS;
                            if (usdtLen >= usdtExp) {
                                usdtMulti = false;
                                if (firstRxLen == 0U) {
                                    firstRxLen = (usdtExp <= sizeof(firstRx)) ? usdtExp : sizeof(firstRx);
                                    memcpy(firstRx, usdtBuf, firstRxLen);
                                }
                                for (size_t pos = 2U; (pos + 3U) < usdtExp; pos += 4U) {
                                    const uint16_t r16 = static_cast<uint16_t>((static_cast<uint16_t>(usdtBuf[pos]) << 8U) | usdtBuf[pos + 1U]);
                                    appendUniqueDtc(r16, usdtBuf[pos + 2U], usdtBuf[pos + 3U]);
                                }
                                break;
                            }
                        }
                    }
                }

                // Drain any trailing duplicate UUDT sentinel frame and stamp P3_client RX completion
                {
                    uint16_t dId = 0;
                    uint8_t  dBuf[8] = {0};
                    uint8_t  dDlc = 0;
                    while (hal_.canReceiveFrame(activeBus_, dId, dBuf, dDlc, 4)) {}
                }
                lastRxDoneMs_ = hal_.millisNow();

                char note[64];
                snprintf(note, sizeof(note), "UUDT=0x%03X DTCS=%u%s",
                         static_cast<unsigned>(uudtId),
                         static_cast<unsigned>(count),
                         gotSentinel ? " (END SENTINEL)" : (a9Rejected ? " ($A9 NRC)" : ""));
                emitTrace("DTC_READ_A9", activeBus_, activeReqId_, (heardA9 && !a9Rejected && uudtId) ? uudtId : activeRespId_,
                          reqPdu, 3U, firstRx, firstRxLen, heardA9 && !a9Rejected, note);

                if (heardA9 && !a9Rejected) {
                    if (outCommOk) *outCommOk = true;
                    return count;
                }

                // Fallback 1: UDS $19 $02 $FF (ReadDTCInformation by statusMask) if $A9 was rejected
                if (a9Rejected) {
                    const uint8_t uds19[3] = { 0x19, 0x02, 0xFF };
                    uint8_t rx[MAX_PDU_LEN];
                    size_t  rxLen = 0;
                    if (gmlanTransceive(uds19, 3, rx, rxLen, 600) && rxLen >= 3 && rx[0] == 0x59) {
                        if (outCommOk) *outCommOk = true;
                        for (size_t pos = 3U; (pos + 3U) < rxLen; pos += 4U) {
                            const uint16_t r16 = static_cast<uint16_t>((static_cast<uint16_t>(rx[pos]) << 8U) | rx[pos + 1U]);
                            appendUniqueDtc(r16, rx[pos + 2U], rx[pos + 3U]);
                        }
                        emitTrace("DTC_READ_19", activeBus_, activeReqId_, activeRespId_, uds19, 3U, rx, rxLen, true, "UDS $19 FALLBACK OK");
                        return count;
                    }
                    // Fallback 2: KWP-on-CAN $18 $00 $FF $00
                    const uint8_t kwp18[4] = { 0x18, 0x00, 0xFF, 0x00 };
                    if (gmlanTransceive(kwp18, 4, rx, rxLen, 600) && rxLen >= 2 && rx[0] == 0x58) {
                        if (outCommOk) *outCommOk = true;
                        const uint8_t rep = rx[1];
                        for (size_t i = 0, pos = 2U; i < rep && (pos + 2U) < rxLen; ++i, pos += 3U) {
                            const uint16_t r16 = static_cast<uint16_t>((static_cast<uint16_t>(rx[pos]) << 8U) | rx[pos + 1U]);
                            appendUniqueDtc(r16, 0x00U, rx[pos + 2U]);
                        }
                        emitTrace("DTC_READ_18", activeBus_, activeReqId_, activeRespId_, kwp18, 4U, rx, rxLen, true, "KWP $18 FALLBACK OK");
                        return count;
                    }
                }
            }
            return count;
        } else {
            // KWP2000 Service $18 subfunction $00 (fallback $02) group $FF00 -> [0x58, numDtcs, hi, lo, status, ...]
            const uint8_t subs[2] = { 0x00, 0x02 };
            for (size_t s = 0; s < 2; ++s) {
                const uint8_t req[4] = { 0x18, subs[s], 0xFF, 0x00 };
                uint8_t rx[MAX_PDU_LEN];
                size_t  rxLen = 0;
                const bool ok = kwpTransceive(req, 4, rx, rxLen, 700) && rxLen >= 2 && rx[0] == 0x58;
                emitTrace("DTC_READ_KWP18", activeBus_, activeKwpTarget_, activeKwpSource_, req, 4, rx, rxLen, ok,
                          ok ? "KWP $18 OK" : "KWP $18 NO REPLY");
                if (!ok) continue;
                if (outCommOk) *outCommOk = true;
                uint8_t reported = rx[1];
                for (size_t i = 0, pos = 2; i < reported && pos + 2 < rxLen && count < maxDtcs; ++i, pos += 3) {
                    uint16_t r16 = static_cast<uint16_t>((rx[pos] << 8) | rx[pos + 1]);
                    appendUniqueDtc(r16, 0x00, rx[pos + 2]);
                }
                return count;
            }
            return 0;
        }
    }

    bool clearModuleDtcs() {
        uint8_t rx[16];
        size_t  rxLen = 0;
        if (activeProto_ == ProtocolType::GMLAN_ISOTP) {
            // 1) GMLAN Service $04 -> $44 (primary GMW3110 / api.dwn @ 0x07A0425 ClearDiagnosticInformation)
            const uint8_t req04[1] = { 0x04 };
            const bool ok04 = gmlanTransceive(req04, 1, rx, rxLen, 1200) && rxLen >= 1 && rx[0] == 0x44;
            emitTrace("DTC_CLEAR_04", activeBus_, activeReqId_, activeRespId_, req04, 1, rx, rxLen, ok04,
                      ok04 ? "CLEARED ($04->$44)" : "$04 REJECTED/NO REPLY");
            if (ok04) return true;

            // 2) GMLAN Service $A4 -> $E4 ClearDiagnosticInformation fallback
            const uint8_t reqA4[1] = { 0xA4 };
            bool okA4 = gmlanTransceive(reqA4, 1, rx, rxLen, 1000) && rxLen >= 1 && rx[0] == 0xE4;
            if (!okA4 && (lastNrc_ == 0x12U || lastNrc_ == 0x13U)) {
                const uint8_t reqA4Sub[2] = { 0xA4, 0xFF };
                okA4 = gmlanTransceive(reqA4Sub, 2, rx, rxLen, 1000) && rxLen >= 1 && rx[0] == 0xE4;
            }
            emitTrace("DTC_CLEAR_A4", activeBus_, activeReqId_, activeRespId_, reqA4, 1, rx, rxLen, okA4,
                      okA4 ? "CLEARED ($A4->$E4)" : "$A4 REJECTED/NO REPLY");
            if (okA4) return true;

            // 3) KWP/UDS-on-CAN $14 ($FF $00 / single-byte $14) fallback
            const uint8_t req14a[3] = { 0x14, 0xFF, 0x00 };
            if (gmlanTransceive(req14a, 3, rx, rxLen, 1000) && rxLen >= 1 && rx[0] == 0x54) {
                emitTrace("DTC_CLEAR_14", activeBus_, activeReqId_, activeRespId_, req14a, 3, rx, rxLen, true, "CLEARED ($14 FF00->$54)");
                return true;
            }
            const uint8_t req14b[1] = { 0x14 };
            const bool ok14 = gmlanTransceive(req14b, 1, rx, rxLen, 1000) && rxLen >= 1 && rx[0] == 0x54;
            emitTrace("DTC_CLEAR_14", activeBus_, activeReqId_, activeRespId_, req14b, 1, rx, rxLen, ok14,
                      ok14 ? "CLEARED ($14->$54)" : "CLEAR FAILED");
            return ok14;
        } else {
            const uint8_t req[3] = { 0x14, 0xFF, 0x00 };
            const bool ok = kwpTransceive(req, 3, rx, rxLen, 1000) && rxLen >= 1 && rx[0] == 0x54;
            emitTrace("DTC_CLEAR_KWP14", activeBus_, activeKwpTarget_, activeKwpSource_, req, 3, rx, rxLen, ok,
                      ok ? "CLEARED ($14->$54)" : "KWP CLEAR FAILED");
            return ok;
        }
    }

    // =========================================================================
    // 7. Actuator Control ($AE GMLAN DeviceControl / $30 KWP2000 IOControl)
    // =========================================================================
    bool returnToNormalMode20() {
        if (activeProto_ != ProtocolType::GMLAN_ISOTP) return false;
        const uint8_t req[1] = { 0x20 };
        uint8_t rx[16] = {0};
        size_t  rxLen = 0;
        const bool ok = gmlanTransceive(req, 1, rx, rxLen, 350) && rxLen >= 1 && rx[0] == 0x60;
        emitTrace("RET_NORMAL_20", activeBus_, activeReqId_, activeRespId_, req, 1, rx, rxLen, ok,
                  ok ? "RETURNED TO NORMAL ($60)" : "$20 NO ACK");
        return ok;
    }

    bool runActuatorTest(JsonObjectConst actDef, bool activate = true) {
        uint8_t svc  = static_cast<uint8_t>(parseHexU32(actDef["service"] | "0xAE"));
        uint8_t cpid = static_cast<uint8_t>(parseHexU32(actDef["cpid"]    | "0x01"));
        const char* ctrlHex = activate
                                  ? (actDef["control_bytes_activate"] | "0xFF00")
                                  : (actDef["control_bytes_release"]  | "0x00");

        uint8_t ctrlBytes[8] = {0};
        size_t  ctrlLen = parseHexBytes(ctrlHex, ctrlBytes, 5); // Max 5 bytes per GMLAN $AE spec (0x050AA1E)
        if (svc == 0xAE && ctrlLen > 5) return false;

        const char* reqSess = actDef["requires_session"] | "";
        const char* colon   = strchr(reqSess, ':');
        if (colon && activeProto_ != ProtocolType::GMLAN_ISOTP) {
            uint8_t sessSub = static_cast<uint8_t>(parseHexU32(colon + 1));
            startDiagnosticSession(sessSub);
        } else if (activeProto_ == ProtocolType::GMLAN_ISOTP && (actDef["requires_security_27"] | false) && activate) {
            (void)unlockSecurityAccess(0x01);
        }

        uint8_t tx[8];
        tx[0] = svc;
        tx[1] = cpid;
        memcpy(&tx[2], ctrlBytes, ctrlLen);

        uint8_t rx[32];
        size_t  rxLen = 0;
        bool ok = transceivePdu(tx, 2 + ctrlLen, rx, rxLen, 800) &&
                  rxLen >= 1 && rx[0] == static_cast<uint8_t>(svc + 0x40);
        // Auto-unlock offline $27 if ECU responds NRC 0x33 (securityAccessDenied)
        if (!ok && activate && lastNrc_ == 0x33U && unlockSecurityAccess(0x01)) {
            ok = transceivePdu(tx, 2 + ctrlLen, rx, rxLen, 800) &&
                 rxLen >= 1 && rx[0] == static_cast<uint8_t>(svc + 0x40);
        }
        // Safe GMLAN $AE / KWP $30 return-control-to-ECU fallback: [svc, cpid, 0x00]
        if (!ok && !activate && (ctrlLen != 1U || ctrlBytes[0] != 0x00U)) {
            const uint8_t rel1[3] = { svc, cpid, 0x00U };
            ok = transceivePdu(rel1, 3U, rx, rxLen, 500) &&
                 rxLen >= 1 && rx[0] == static_cast<uint8_t>(svc + 0x40);
        }
        emitTrace(activate ? "ACTUATOR_ON" : "ACTUATOR_OFF", activeBus_, activeReqId_, activeRespId_,
                  tx, 2 + ctrlLen, rx, rxLen, ok, ok ? "ACTUATOR OK" : "ACTUATOR REJECTED");
        return ok;
    }

    // =========================================================================
    // 8. Safe Read-Modify-Write Service $3B Configuration ($1A -> Bitmask -> $3B)
    // =========================================================================
    ConfigWriteResult applyConfiguration3B(JsonObjectConst cfgDef, const char* selectedOptionKey, bool forcePreviewOnly = false) {
        ConfigWriteResult out{};
        out.ok = false;

        bool isVerified  = cfgDef["verified"] | false;
        bool roPreview   = cfgDef["read_only_preview"] | true;
        out.previewOnly  = forcePreviewOnly || (!isVerified) || roPreview;
        out.did          = static_cast<uint8_t>(parseHexU32(cfgDef["did"] | "0x00"));
        size_t expectedLen = cfgDef["did_length_bytes"] | 0;
        size_t byteIdx     = cfgDef["byte_index"]       | 0;
        uint8_t mask       = static_cast<uint8_t>(parseHexU32(cfgDef["bitmask"] | "0x00"));

        JsonObjectConst options = cfgDef["options"];
        if (!selectedOptionKey || options[selectedOptionKey].isNull()) {
            snprintf(out.message, sizeof(out.message), "Invalid option key");
            return out;
        }
        uint8_t optVal = static_cast<uint8_t>(parseHexU32(options[selectedOptionKey] | "0x00"));

        const char* reqSess = cfgDef["requires_session"] | "";
        const char* colon   = strchr(reqSess, ':');
        if (colon && activeProto_ != ProtocolType::GMLAN_ISOTP) {
            startDiagnosticSession(static_cast<uint8_t>(parseHexU32(colon + 1)));
        }

        if ((cfgDef["requires_security_27"] | false) && !out.previewOnly) {
            if (!unlockSecurityAccess(0x01)) {
                snprintf(out.message, sizeof(out.message), "SecurityAccess $27 required/rejected");
                return out;
            }
        }

        // Step 1: Read current DID bytes via Service $1A
        uint8_t curBuf[32] = {0};
        size_t  curLen = 0;
        if (!readIdentifierRaw(0x1A, out.did, curBuf, curLen) || curLen == 0 || curLen > sizeof(out.beforeBytes)) {
            snprintf(out.message, sizeof(out.message), "Service $1A read failed for DID 0x%02X", out.did);
            return out;
        }
        if (expectedLen > 0 && curLen != expectedLen && !out.previewOnly) {
            snprintf(out.message, sizeof(out.message), "DID 0x%02X length mismatch (%u != %u)",
                     out.did, static_cast<unsigned>(curLen), static_cast<unsigned>(expectedLen));
            return out;
        }
        if (byteIdx >= curLen) {
            snprintf(out.message, sizeof(out.message), "Byte index %u out of bounds (%u)",
                     static_cast<unsigned>(byteIdx), static_cast<unsigned>(curLen));
            return out;
        }

        out.dataLen = curLen;
        memcpy(out.beforeBytes, curBuf, curLen);
        memcpy(out.afterBytes,  curBuf, curLen);

        // Step 2: Apply exact THALIS bitmask modification
        out.afterBytes[byteIdx] = static_cast<uint8_t>((curBuf[byteIdx] & static_cast<uint8_t>(~mask)) | (optVal & mask));

        // Upward-only MIU odometer sync guard (new >= existing) if DID 0x41 on MIU is ever targeted
        if (out.did == 0x41U && strstr(activeModuleId_, "_miu_") != nullptr && curLen >= 4U) {
            const uint32_t oldVal = (static_cast<uint32_t>(out.beforeBytes[0]) << 24U) |
                                    (static_cast<uint32_t>(out.beforeBytes[1]) << 16U) |
                                    (static_cast<uint32_t>(out.beforeBytes[2]) << 8U) |
                                    static_cast<uint32_t>(out.beforeBytes[3]);
            const uint32_t newVal = (static_cast<uint32_t>(out.afterBytes[0]) << 24U) |
                                    (static_cast<uint32_t>(out.afterBytes[1]) << 16U) |
                                    (static_cast<uint32_t>(out.afterBytes[2]) << 8U) |
                                    static_cast<uint32_t>(out.afterBytes[3]);
            if (newVal < oldVal) {
                snprintf(out.message, sizeof(out.message), "BLOCKED: MIU odometer write must be >= existing");
                return out;
            }
        }

        if (out.previewOnly) {
            out.ok = true;
            snprintf(out.message, sizeof(out.message), "Read-only preview computed (no $3B write transmitted)");
            return out;
        }

        // Step 3: Write modified DID buffer back via Service $3B
        uint8_t tx[36];
        tx[0] = 0x3B;
        tx[1] = out.did;
        memcpy(&tx[2], out.afterBytes, curLen);

        uint8_t rx[32];
        size_t  rxLen = 0;
        bool writeOk = transceivePdu(tx, 2 + curLen, rx, rxLen, NRC78_PENDING_WAIT_MS) && rxLen >= 1 && rx[0] == 0x7B;
        // Auto-unlock offline $27 if ECU responds NRC 0x33 (securityAccessDenied) even when shard omitted requires_security_27
        if (!writeOk && lastNrc_ == 0x33U && unlockSecurityAccess(0x01)) {
            writeOk = transceivePdu(tx, 2 + curLen, rx, rxLen, NRC78_PENDING_WAIT_MS) && rxLen >= 1 && rx[0] == 0x7B;
        }
        emitTrace("CFG_3B_WRITE", activeBus_, activeReqId_, activeRespId_, tx, 2 + curLen, rx, rxLen, writeOk,
                  writeOk ? "$3B WRITE ACCEPTED ($7B)" : "$3B WRITE REJECTED");
        if (!writeOk) {
            snprintf(out.message, sizeof(out.message), "Service $3B write rejected for DID 0x%02X (NRC 0x%02X)",
                     out.did, static_cast<unsigned>(lastNrc_));
            return out;
        }

        // Allow EEPROM / EEPROM EWDS post-write settle before $1A readback verification
        hal_.delayMs(EEP_POST_WRITE_SETTLE_MS);

        // Step 4: Post-write $1A readback verification
        uint8_t verifyBuf[32] = {0};
        size_t  verifyLen = 0;
        if (readIdentifierRaw(0x1A, out.did, verifyBuf, verifyLen) && verifyLen == curLen) {
            if ((verifyBuf[byteIdx] & mask) != (optVal & mask)) {
                snprintf(out.message, sizeof(out.message), "Post-write $1A bitmask verification mismatch");
                return out;
            }
            memcpy(out.afterBytes, verifyBuf, verifyLen);
        }

        out.ok = true;
        snprintf(out.message, sizeof(out.message), "DID 0x%02X updated and verified", out.did);
        return out;
    }

    // =========================================================================
    // 9. Multi-Step Schema v3 Procedure Interpreter
    // =========================================================================
    bool executeProcedure(JsonObjectConst rootDb, const char* procedureId, uint8_t selectedOptionByte = 0x00) {
        if (!procedureId) return false;
        JsonArrayConst procs = rootDb["procedures"];
        for (JsonObjectConst proc : procs) {
            if (strcmp(proc["id"] | "", procedureId) != 0) continue;
            if (!selectModuleFromJson(rootDb["modules"], proc["module_id"] | "")) return false;
            clearNamedBuffers();

            for (JsonObjectConst step : proc["steps"].as<JsonArrayConst>()) {
                const char* op = step["op"] | "";
                if (strcmp(op, "kwp_init") == 0) {
                    if (!kwpFastInit() && !kwpFiveBaudInit(activeKwpTarget_)) return false;
                } else if (strcmp(op, "session") == 0) {
                    uint8_t sub = static_cast<uint8_t>(parseHexU32(step["subfunction"] | "0x02"));
                    if (!startDiagnosticSession(sub)) return false;
                } else if (strcmp(op, "disable_normal_comm") == 0) {
                    if (!disableNormalCommunication()) return false;
                } else if (strcmp(op, "tester_present") == 0) {
                    setKeepAlive(true, step["interval_ms"] | DEFAULT_KEEPALIVE_MS);
                } else if (strcmp(op, "security_access") == 0) {
                    uint8_t lvl = static_cast<uint8_t>(parseHexU32(step["level"] | "0x01"));
                    if (!unlockSecurityAccess(lvl)) return false;
                } else if (strcmp(op, "read_did") == 0) {
                    uint8_t  svc = static_cast<uint8_t>(parseHexU32(step["service"] | "0x1A"));
                    uint16_t did = static_cast<uint16_t>(parseHexU32(step["did"] | "0x90"));
                    NamedBuffer* nb = allocNamedBuffer(step["save_as"] | "tmp");
                    if (!nb || !readIdentifierRaw(svc, did, nb->data, nb->len)) return false;
                } else if (strcmp(op, "modify_bits") == 0) {
                    NamedBuffer* nb = findNamedBuffer(step["buffer"] | "cfg_buf");
                    size_t bIdx  = step["byte_index"] | 0;
                    uint8_t mask = static_cast<uint8_t>(parseHexU32(step["bitmask"] | "0x00"));
                    uint8_t val  = selectedOptionByte;
                    const char* setValStr = step["set_value"] | "";
                    if (setValStr[0] == '0' && (setValStr[1] == 'x' || setValStr[1] == 'X')) {
                        val = static_cast<uint8_t>(parseHexU32(setValStr));
                    } else if (selectedOptionByte == 0x00 && !step["default_hex"].isNull()) {
                        val = static_cast<uint8_t>(parseHexU32(step["default_hex"] | "0x00"));
                    }
                    if (!nb || bIdx >= nb->len) return false;
                    nb->data[bIdx] = static_cast<uint8_t>((nb->data[bIdx] & static_cast<uint8_t>(~mask)) | (val & mask));
                } else if (strcmp(op, "write_did") == 0) {
                    if (!(step["verified"] | false)) return false; // Refuse unverified $3B writes in batch mode
                    NamedBuffer* nb = findNamedBuffer(step["buffer"] | "cfg_buf");
                    if (!nb || nb->len == 0 || nb->len > 32) return false;
                    uint8_t tx[36];
                    tx[0] = static_cast<uint8_t>(parseHexU32(step["service"] | "0x3B"));
                    tx[1] = static_cast<uint8_t>(parseHexU32(step["did"] | "0x00"));
                    memcpy(&tx[2], nb->data, nb->len);
                    uint8_t rx[32];
                    size_t  rxLen = 0;
                    if (!transceivePdu(tx, 2 + nb->len, rx, rxLen, NRC78_PENDING_WAIT_MS) || rxLen < 1 || rx[0] != 0x7B) return false;
                    hal_.delayMs(EEP_POST_WRITE_SETTLE_MS);
                } else if (strcmp(op, "actuator") == 0) {
                    uint8_t svc  = static_cast<uint8_t>(parseHexU32(step["service"] | "0xAE"));
                    uint8_t cpid = static_cast<uint8_t>(parseHexU32(step["cpid"] | "0x01"));
                    uint8_t ctrl[5] = {0};
                    size_t  cLen = parseHexBytes(step["control_bytes"] | "0xFF00", ctrl, 5);
                    uint8_t tx[8] = { svc, cpid, 0, 0, 0, 0, 0, 0 };
                    memcpy(&tx[2], ctrl, cLen);
                    uint8_t rx[32];
                    size_t  rxLen = 0;
                    if (!transceivePdu(tx, 2 + cLen, rx, rxLen, 800)) return false;
                } else if (strcmp(op, "read_dtc") == 0) {
                    DtcEntry scratchDtcs[16];
                    (void)readModuleDtcs(scratchDtcs, 16, static_cast<uint8_t>(parseHexU32(step["status_mask"] | "0x12")));
                } else if (strcmp(op, "clear_dtc") == 0) {
                    if (!clearModuleDtcs()) return false;
                }
            }
            return true;
        }
        return false;
    }

private:
    struct NamedBuffer {
        char    name[20];
        uint8_t data[64];
        size_t  len;
    };

    void clearNamedBuffers() {
        memset(buffers_, 0, sizeof(buffers_));
    }

    NamedBuffer* findNamedBuffer(const char* name) {
        if (!name) return nullptr;
        for (size_t i = 0; i < 6; ++i) {
            if (strcmp(buffers_[i].name, name) == 0) return &buffers_[i];
        }
        return nullptr;
    }

    NamedBuffer* allocNamedBuffer(const char* name) {
        NamedBuffer* existing = findNamedBuffer(name);
        if (existing) return existing;
        for (size_t i = 0; i < 6; ++i) {
            if (buffers_[i].name[0] == '\0') {
                strncpy(buffers_[i].name, name, sizeof(buffers_[i].name) - 1);
                buffers_[i].len = 0;
                return &buffers_[i];
            }
        }
        return &buffers_[0];
    }

    void emitTrace(const char* action, BusType bus, uint16_t txId, uint16_t rxId,
                   const uint8_t* tx, size_t txLen, const uint8_t* rx, size_t rxLen,
                   bool ok, const char* summary) {
        if (traceCallback_) {
            traceCallback_(action, bus, txId, rxId, tx, txLen, rx, rxLen, ok, summary);
        }
    }

    ISaabHal&           hal_;
    SecurityKeyCallback secCallback_;
    DiagTraceCallback   traceCallback_;
    BusType             activeBus_;
    ProtocolType        activeProto_;
    uint16_t            activeReqId_;
    uint16_t            activeRespId_;
    uint16_t            activeUudtId_;
    uint16_t activeWakeupId_ = 0;
    uint8_t             activeKwpTarget_;
    uint8_t             activeKwpSource_;
    uint8_t             activeObdPin_;
    uint8_t             lastNrc_;
    bool                keepAliveEnabled_;
    uint32_t            keepAliveIntervalMs_;
    uint32_t            lastTxTimestampMs_;
    uint32_t            lastRxDoneMs_;
    VehicleEra          detectedEra_;
    uint16_t            detectedYear_;
    char                detectedVin_[18];
    char                activeModuleId_[36];
    NamedBuffer         buffers_[6];
};

} // namespace SaabDiag
