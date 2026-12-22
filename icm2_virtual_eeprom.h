#pragma once
#include <Arduino.h>
#include <Preferences.h>
#include <SD.h>
#include <string.h>

// Wire this to your existing 33.3 kbps SWCAN (I-Bus) transmit function
extern void sendIbusFrame(uint32_t id, uint8_t dlc, const uint8_t* data);

enum class Icm2Market : uint8_t {
  EU_METRIC = 0, // °C / km/h (CCD_UNIT_HELPER_1A51FE -> 0)
  UK_MIXED  = 1, // °C / mph  (CCD_UNIT_HELPER_1A51FE -> 0)
  US_2006   = 2  // °F / mph  (CCD_UNIT_HELPER_1A51FE -> 1 -> 0x310 B1 |= 0x20)
};

// ============================================================================
// 1. OEM Virtual EEPROM Image (mirrors 0x0003F470 + verified 0x55 sentinels)
// ============================================================================
static inline uint8_t icm2Crc8J1850(const uint8_t* data, size_t len) {
  uint8_t crc = 0xFFU;
  for (size_t i = 0; i < len; ++i) {
    crc ^= data[i];
    for (uint8_t b = 0; b < 8U; ++b) {
      crc = (crc & 0x80U) ? static_cast<uint8_t>((crc << 1U) ^ 0x1DU)
                          : static_cast<uint8_t>(crc << 1U);
    }
  }
  return static_cast<uint8_t>(crc ^ 0xFFU);
}

struct __attribute__((packed)) Icm2TempUnitNvsRecord {
  uint32_t magic;      // 'TMP1' = 0x544D5031UL
  uint8_t  tempUnitF;  // 1 = Fahrenheit (°F, default), 0 = Celsius (°C)
  uint8_t  crc8;
};

static constexpr uint32_t ICM2_TEMP_UNIT_NVS_MAGIC = 0x544D5031UL;

// Persistent global temperature unit (°F / °C), defaulting to Fahrenheit (°F) when unset.
static inline bool icmLoadGlobalTempUnitF(bool* outWasPresent = nullptr) {
  if (outWasPresent) *outWasPresent = false;
  Preferences p;
  if (!p.begin("icm2_units", true)) {
    return true; // Default °F
  }
  Icm2TempUnitNvsRecord rec{};
  const size_t n = p.getBytes("temp_u1", &rec, sizeof(rec));
  p.end();
  if (n == sizeof(rec) && rec.magic == ICM2_TEMP_UNIT_NVS_MAGIC) {
    const uint8_t crc = icm2Crc8J1850(reinterpret_cast<const uint8_t*>(&rec), sizeof(rec) - 1U);
    if (crc == rec.crc8) {
      if (outWasPresent) *outWasPresent = true;
      return (rec.tempUnitF != 0U);
    }
  }
  return true; // Default °F
}

static inline void icmSaveGlobalTempUnitF(bool useFahrenheit) {
  Icm2TempUnitNvsRecord rec{};
  rec.magic     = ICM2_TEMP_UNIT_NVS_MAGIC;
  rec.tempUnitF = useFahrenheit ? 1U : 0U;
  rec.crc8      = icm2Crc8J1850(reinterpret_cast<const uint8_t*>(&rec), sizeof(rec) - 1U);
  Preferences p;
  if (p.begin("icm2_units", false)) {
    p.putBytes("temp_u1", &rec, sizeof(rec));
    p.end();
  }
}

struct __attribute__((packed)) Icm2VirtualEeprom {
  uint32_t magic;              // 'ICM2' = 0x324D4349
  uint32_t checksum;           // Mirrors iRamffffbc5c additive checksum

  // --- Block 0x00 (DID 0x0A, 9B + 0x55): Customize / Units / Language / ACC ---
  // ccd[0] low nibble:  0 = EU (°C), 1 = UK (°C), 2 = US (°F), 3 = alt °F
  // ccd[0] high nibble: Language index (0 = English, valid < 7 via 0x157798)
  // ccd[4] low nibble:  ACC startup temp offset -> 0x310 Byte 6 [7:4]
  // ccd[4] high nibble: ACC climate mode        -> 0x310 Byte 3 [7:6]
  // ccd[5] bits [2:0]:  ACC startup fan speed   -> 0x310 Byte 3 [4:2] (0=Auto, 1..5)
  // ccd[5] bits [5:4]:  ACC air dist / AC mode  -> 0x310 Byte 3 [1:0]
  uint8_t  ccd[9];
  uint8_t  ccd_magic55;

  // --- Pre-0x4B Writable EEPROM DIDs (0x01 .. 0x4A) ---
  uint8_t  did_01;             // blk 0x2A, 1B (R/W+LOCK)
  uint8_t  did_05;             // blk 0x34, 1B
  uint8_t  did_08[6];          // blk 0x35, 6B (R/W+LOCK)
  uint8_t  did_0b;             // blk 0x09, 1B (+0x55)
  uint8_t  did_0c;             // blk 0x37, 1B
  uint8_t  did_0d;             // blk 0x0A, 1B (+0x55)
  uint8_t  did_10[64];         // blk 0x0B, 64B
  uint8_t  did_11[7];          // blk 0x0C, 7B
  uint8_t  did_12[16];         // blk 0x0D, 16B
  uint8_t  did_13[2];          // blk 0x0E, 2B
  uint8_t  did_14[16];         // blk 0x0F, 16B
  uint8_t  did_15;             // blk 0x10, 1B
  uint8_t  did_16[2];          // blk 0x11, 2B
  uint8_t  did_17;             // blk 0x12, 1B (O-Bus R / EEPROM W)
  uint8_t  did_18[2];          // blk 0x13, 2B
  uint8_t  did_19;             // blk 0x14, 1B
  uint8_t  did_1a[2];          // blk 0x15, 2B
  uint8_t  did_1b;             // blk 0x16, 1B
  uint8_t  did_1c;             // blk 0x05, 1B (+0x55)
  uint8_t  did_1d;             // blk 0x2B, 1B
  uint8_t  did_20[7];          // blk 0x17, 7B
  uint8_t  did_21[2];          // blk 0x18, 2B (R/W+LOCK)
  uint8_t  did_22;             // blk 0x2C, 1B
  uint8_t  did_23[10];         // blk 0x2D, 10B
  uint8_t  did_24[17];         // blk 0x2E, 17B
  uint8_t  did_25[14];         // blk 0x2F, 14B
  uint8_t  did_26[4];          // blk 0x07, 4B
  uint8_t  did_2f[7];          // blk 0x48, 7B
  uint8_t  did_30[17];         // blk 0x19, 17B (R/W+LOCK)
  uint8_t  did_33;             // blk 0x30, 1B
  uint8_t  did_34;             // blk 0x31, 1B
  uint8_t  did_38[10];         // blk 0x4D, R 10B / W 3B
  uint8_t  did_39[50];         // RO 50B status block
  uint8_t  did_3a[30];         // blk 0x24, 30B
  uint8_t  did_3b[16];         // blk 0x25, 16B
  uint8_t  did_3c[9];          // blk 0x26, 9B
  uint8_t  did_3d[12];         // blk 0x27, 12B
  uint8_t  did_3e[2];          // blk 0x40, 2B BE (write requires val > 0x3B)
  uint8_t  did_3f;             // RAM 1B
  uint8_t  did_40[2];          // blk 0x3E, 2B
  uint8_t  did_46[16];         // blk 0x46, 16B
  uint8_t  did_47[32];         // blk 0x47, 32B
  uint8_t  did_48[36];         // O-Bus R / W 36B
  uint8_t  did_4a[2];          // blk 0x42, 2B (write requires data[0] != 0)

  // --- Block 0x43 (DID 0x4B, 20B LUT) & O-Bus Virtual Config (0x4D..0x52) ---
  uint8_t  did_4b_lut[20];
  uint8_t  did_4d_flag;        // 1B; write clears to 0
  uint8_t  obusCtrlFlags;      // DID 0x4F, blk 0x41, 1B + 0x55
  uint8_t  obusCtrl_magic55;
  uint8_t  obusTopology[15];   // DID 0x50, blk 0x1A, 15B + 0x55 (0xFF=empty)
  uint8_t  obusTopo_magic55;
  uint8_t  obusFaultCfg[4];    // DID 0x51, blk 0x08, 4B
  uint8_t  obusTransceiver[2]; // DID 0x52, blk 0x44, 2B

  // --- Marriage & Security State (Blocks 0x32, 0x33, 0x3C) ---
  uint8_t  secKey[4];          // blk 0x32 (0xFFFFCDD0, 4B vehicle pairing key)
  uint8_t  did_5f_status[30];  // blk 0x33 (0xFFFFCDD4, DID 0x5F 30B RO)
  uint16_t pairingWord;        // blk 0x3C +0 (0xFFFFCFD8)
  uint16_t pairingWord2;       // blk 0x3C +2 (0xFFFFCFDA)
  uint8_t  cfdc_marriageState; // blk 0x3C +4: 0=Virgin, 1=Married, 2=DivorceArmed, 3=Locked
  uint8_t  divorceCount;       // blk 0x3C +5 (0xFFFFCFDD)
  uint8_t  lockoutRetryIdx;    // blk 0x3C +6 (0xFFFFCFDE, reset to 10 on match)
  uint8_t  cfd_tail[3];

  // --- Standard Identity & Service DIDs (0x7C .. 0xBA) ---
  uint8_t  did_7c[4];          // blk 0x01, 4B
  uint8_t  did_7e[3];          // blk 0x1B, 3B + 0x55
  uint8_t  did_7e_magic55;
  char     vin[17];            // blk 0x02, DID 0x90, 17B + 0x55 (blank = 17 spaces)
  uint8_t  vin_magic55;
  uint8_t  shopCode[10];       // blk 0x03, DID 0x98, 10B + 3-slot history
  uint8_t  shopHistory[3][10];
  uint8_t  progDateBcd[4];     // blk 0x1E, DID 0x99, 4B BCD YYYYMMDD
  uint8_t  did_b2[5];          // blk 0x1F, 5B + 0x55
  uint8_t  did_b2_magic55;
  uint8_t  did_b9[2];          // blk 0x1C, 2B
  uint8_t  did_ba[5];          // blk 0x1D, 5B + 0x55
  uint8_t  did_ba_magic55;

  // --- Block 0x3F (0xFFFFD0BF, 1B VIN write counter + 0x55) ---
  uint8_t  vinWriteCount;
  uint8_t  vinCnt_magic55;
};

class Icm2Emulator {
public:
  static constexpr const char* EEPROM_PATH = "/icm2_eeprom.bin";
  Icm2VirtualEeprom eep;

  // GMLAN pairing events raised by $27 / $3B / $AE for the S3 host (marriage sync to C6_2 +
  // Tech 2 toast). Drained with takePairingEvents() right after onCanRx().
  enum PairingEvent : uint8_t {
    PAIR_EVT_ARM_LEARN = (1U << 0), // security unlocked / 5A verify -> arm C6_2 0x040 learn window
    PAIR_EVT_MARRIED   = (1U << 1), // $3B 5B stored the vehicle key (saved to SD + NVS)
    PAIR_EVT_DIVORCED  = (1U << 2), // $3B 5D divorce executed / $AE 65 virginize
    PAIR_EVT_VIN_SET   = (1U << 3)  // $3B 90 wrote a new VIN
  };
  uint8_t pendingPairEvents = 0U;
  uint8_t takePairingEvents() {
    const uint8_t e = pendingPairEvents;
    pendingPairEvents = 0U;
    return e;
  }

  // GMLAN $27 SecurityAccess & $28 DisableNormalCommunication state
  bool     responderEnabled      = false; // Diagnostic-safe PASSIVE default on boot (zero TX until explicitly enabled)
  bool     securityUnlocked      = false;
  bool     requireSecurityAccess = true; // Matches GMLAN_DISP_0293E6 (flags 0x08/0x09)
  bool     normalCommMuted       = false;
  bool     swcanHighSpeedMuted   = false;
  uint32_t lastDiagRxMs          = 0;
  uint32_t last310Ms             = 0;
  bool     tempUnitOverrideActive = true;
  bool     tempUnitFahrenheit     = true; // Persistent global °F / °C (defaults to °F)

  void setSwcanHighSpeedMute(bool muted) {
    swcanHighSpeedMuted = muted;
    normalCommMuted     = muted;
    if (!muted) {
      lastBusActMs = millis();
    }
  }

  // Live 0x310 Customize/ACC/ESP TX buffer (0xFFFFEE98..0xFFFFEE9F)
  uint8_t  tx310[8]        = {0};
  bool     espTxClearPend  = false;
  uint32_t espTxSentMs     = 0;

  // VNMF 0x100 / 0x627 state machine
  bool     vnmfAwake       = false;
  bool     vnmfNeedInit627 = false;
  uint32_t lastWakeMs      = 0;
  uint32_t last627Ms       = 0;
  uint32_t lastBusActMs    = 0;

  // ISO-TP (0x247 RX / 0x647 TX) state
  uint8_t  isoRxBuf[260];
  uint16_t isoRxExpected   = 0;
  uint16_t isoRxCount      = 0;
  uint8_t  isoRxNextSn     = 1;

  uint8_t  isoTxBuf[260];
  uint16_t isoTxLen        = 0;
  uint16_t isoTxPos        = 0;
  uint8_t  isoTxSn         = 1;
  bool     isoTxWaitFc     = false;
  bool     isoTxActive     = false;
  uint32_t isoTxNextMs     = 0;
  uint8_t  isoTxStMinMs    = 20;
  uint32_t isoRxLastMs     = 0;   // N_Cr timeout tracking (abort stalled multi-frame RX)
  uint32_t isoTxFcWaitMs   = 0;   // N_Bs timeout tracking (abort when Tech 2 never sends FC)

  // --------------------------------------------------------------------------
  // Boot, Virginize & Market/ACC Configuration
  // --------------------------------------------------------------------------
  void begin(Icm2Market defaultMarket = Icm2Market::US_2006) {
    if (!loadEeprom()) {
      resetToVirgin(defaultMarket);
      restorePairingFromNvs();   // SD image missing/corrupt: pairing survives via NVS mirror
      saveEeprom();
    }
    // OEM boot rule: incomplete divorce (state 2) reverts to Married (1)
    if (eep.cfdc_marriageState == 2) {
      eep.cfdc_marriageState = 1;
      saveEeprom();
    }
    tempUnitOverrideActive = true;
    tempUnitFahrenheit     = icmLoadGlobalTempUnitF();
    syncCcdTempUnitBits(tempUnitFahrenheit);
    pack310FromCcd(false);
  }

  void syncCcdTempUnitBits(bool useFahrenheit) {
    const uint8_t curLow = eep.ccd[0] & 0x0FU;
    uint8_t newLow = curLow;
    if (useFahrenheit) {
      if (curLow != 2U && curLow != 3U) newLow = 2U; // US_2006 (°F)
    } else {
      if (curLow == 2U || curLow == 3U) newLow = 1U; // UK_MIXED (°C + imperial speed/dist)
    }
    eep.ccd[0] = static_cast<uint8_t>((eep.ccd[0] & 0xF0U) | newLow);
    eep.ccd[1] = static_cast<uint8_t>((eep.ccd[1] & 0xCFU) | (useFahrenheit ? 0x20U : 0x10U));
  }

  // Sync global °F / °C setting into 0x310 Byte 0 bits [5:4] (openACC display unit) and
  // Byte 1 bit 5 (0x20, openICM2 CCD_UNIT_HELPER_1A51FE). Silently updates cache when PASSIVE;
  // transmits 0x310 onto I-Bus ONLY when Bus Mode is ACTIVE (responderEnabled == true).
  void setGlobalTempUnitF(bool useFahrenheit, bool txNow = true) {
    tempUnitOverrideActive = true;
    tempUnitFahrenheit     = useFahrenheit;
    syncCcdTempUnitBits(useFahrenheit);
    pack310FromCcd(txNow && responderEnabled && vnmfAwake);
  }

  void resetToVirgin(Icm2Market defaultMarket = Icm2Market::EU_METRIC) {
    memset(&eep, 0x00, sizeof(eep));
    eep.magic = 0x324D4349;

    eep.ccd[0] = static_cast<uint8_t>(defaultMarket) & 0x0F;
    eep.did_3e[0] = 0x00; eep.did_3e[1] = 0x3C; // Valid default (>= 60)
    eep.did_4a[0] = 0x01; eep.did_4a[1] = 0x00;

    initVirtualObus();

    memset(eep.secKey, 0xFF, 4);
    eep.pairingWord        = 0xFFFF;
    eep.pairingWord2       = 0xFFFF;
    eep.cfdc_marriageState = 0x00; // 0 = Virgin / Ready to Marry
    eep.divorceCount       = 0x00;
    eep.lockoutRetryIdx    = 10;
    memset(eep.cfd_tail, 0xFF, sizeof(eep.cfd_tail));

    memset(eep.vin, ' ', 17);      // OEM blank VIN = 17 ASCII spaces (0x20)
    memset(eep.shopCode, ' ', 10);
    memset(eep.shopHistory, ' ', sizeof(eep.shopHistory));
    eep.checksum = calcChecksum();
  }

  void initVirtualObus() {
    eep.did_4d_flag        = 0x00;
    eep.obusCtrlFlags      = 0x00;
    eep.obusCtrl_magic55   = 0x55;
    memset(eep.obusTopology, 0xFF, sizeof(eep.obusTopology));
    eep.obusTopology[0]    = 0x61; // Virtual EHU on MOST ring slot 0
    eep.obusTopology[1]    = 0x62; // Virtual AMP1 on MOST ring slot 1 (0xFF for 4-spkr)
    eep.obusTopo_magic55   = 0x55;
    eep.obusFaultCfg[0]    = 0x00; eep.obusFaultCfg[1] = 0x64;
    eep.obusFaultCfg[2]    = 0x05; eep.obusFaultCfg[3] = 0x0A;
    eep.obusTransceiver[0] = 0x00; eep.obusTransceiver[1] = 0x00;
  }

  bool isMarried() const {
    return (eep.cfdc_marriageState == 1 || eep.cfdc_marriageState == 3);
  }

  // Set Market (US °F/mph vs EU °C/kmh) and ACC Startup Defaults, save, and optionally TX 0x310
  void setMarketAndAcc(Icm2Market market, uint8_t accFan0to5, uint8_t accTempNibble,
                       uint8_t accMode0to3 = 0, uint8_t accAirDist0to3 = 0, bool txNow = true) {
    eep.ccd[0] = (eep.ccd[0] & 0xF0) | (static_cast<uint8_t>(market) & 0x0F);
    eep.ccd[4] = ((accMode0to3 & 0x03) << 4) | (accTempNibble & 0x0F);
    eep.ccd[5] = ((accAirDist0to3 & 0x03) << 4) | (accFan0to5 & 0x07);
    eep.ccd_magic55 = 0x55;
    saveEeprom();
    pack310FromCcd(txNow && responderEnabled && vnmfAwake);
  }

  // --------------------------------------------------------------------------
  // 2. Exact OEM 0x310 Packer (CCD_APPLY_1A50BC + CCD_UNIT_HELPER_1A51FE)
  // --------------------------------------------------------------------------
  void pack310FromCcd(bool txNow) {
    uint8_t unitNib      = eep.ccd[0] & 0x0F;
    uint8_t isFahrenheit = tempUnitOverrideActive
                               ? (tempUnitFahrenheit ? 1 : 0)
                               : ((unitNib == 0 || unitNib == 1) ? 0 : 1);
    uint8_t unitCfgNib   = tempUnitOverrideActive
                               ? (isFahrenheit ? 2U : 1U)
                               : ((eep.ccd[1] >> 4) & 3U);

    uint8_t b4 = (eep.ccd[2] >> 4) & 1;
    tx310[0] = (tx310[0] & 0xC1)
             | ((unitCfgNib & 3U) << 4)         // Bits [5:4] (0x30): 0x20 = °F/Imp, 0x10 = °C/Met on physical ACC LCD
             | ((eep.ccd[1] & 1) << 3)
             | (b4 << 1)
             | (b4 << 2);

    tx310[1] = (tx310[1] & 0xCB)
             | ((isFahrenheit & 1) << 5)        // Bit 5 (0x20): 1 = °F, 0 = °C (CCD_UNIT_HELPER_1A51FE)
             | (((eep.ccd[7] >> 4) & 1) << 4)
             | (((eep.ccd[3] >> 4) & 1) << 2);

    tx310[3] = (tx310[3] & 0x20)
             | ((eep.ccd[4] >> 4) << 6)         // ACC climate mode
             | ((eep.ccd[5] & 7) << 2)          // ACC startup fan (0=Auto, 1..5)
             | ((eep.ccd[5] >> 4) & 3);         // ACC air dist / AC

    tx310[4] = (tx310[4] & 0x83)
             | (((eep.ccd[6] >> 4) & 1) << 6)
             | ((eep.ccd[6] & 1) << 5)
             | (((eep.ccd[8] >> 4) & 7) << 2);

    tx310[6] = (tx310[6] & 0x0F)
             | ((eep.ccd[4] & 0x0F) << 4);      // ACC startup temp offset

    if (txNow && responderEnabled && !normalCommMuted && !swcanHighSpeedMuted) {
      sendIbusFrame(0x310, 8, tx310);
      last310Ms = millis();
    }
  }

  // Exact OEM 0x310 Byte 7 ESP press -> immediate TX -> post-TX clear (0x00026896)
  void pressEspButton() {
    if (normalCommMuted || swcanHighSpeedMuted) return;
    tx310[7] = 0x01;
    sendIbusFrame(0x310, 8, tx310);
    espTxClearPend = true;
    espTxSentMs = millis();
    last310Ms   = espTxSentMs;
  }

  // --------------------------------------------------------------------------
  // 3. Exact OEM 0x100 + 0x627 VNMF Wake & Periodic Loop
  // --------------------------------------------------------------------------
  void requestWake() {
    if (!responderEnabled) {
      vnmfAwake       = false;
      vnmfNeedInit627 = false;
      return;
    }
    uint32_t now = millis();
    if (!vnmfAwake || (now - lastWakeMs >= 4500)) {
      uint8_t dummy = 0;
      sendIbusFrame(0x100, 0, &dummy);  // DLC 0 GMLAN Wakeup
      lastWakeMs      = now;
      vnmfNeedInit627 = true;
    }
    vnmfAwake    = true;
    lastBusActMs = now;
  }

  void tick(bool ignOrUserActive) {
    uint32_t now = millis();

    // Clean ISO-TP timeout recovery (1 s N_Cr / N_Bs): never wedge on a lost CF or FC
    if (isoRxExpected > 0 && (now - isoRxLastMs) >= 1000) {
      isoRxExpected = 0;
      isoRxCount    = 0;
    }
    if (isoTxActive && isoTxWaitFc && (now - isoTxFcWaitMs) >= 1000) {
      isoTxActive = false;
      isoTxWaitFc = false;
    }

    // PASSIVE mode or Ignition OFF: immediately halt ALL periodic TX (0x627, 0x310) so we never
    // hold the vehicle's I-Bus awake past key-OFF or collide with diagnostic sessions.
    if (!responderEnabled || !ignOrUserActive) {
      if (espTxClearPend) {
        tx310[7]       = 0x00;
        espTxClearPend = false;
      }
      vnmfAwake       = false;
      vnmfNeedInit627 = false;
      if (!ignOrUserActive) {
        securityUnlocked = false;
        if (!swcanHighSpeedMuted) normalCommMuted = false;
      }
      return;
    }

    if (espTxClearPend && (now - espTxSentMs >= 20)) {
      tx310[7] = 0x00;
      if (!normalCommMuted && !swcanHighSpeedMuted) {
        sendIbusFrame(0x310, 8, tx310);
        last310Ms = now;
      }
      espTxClearPend = false;
    }

    if (isoTxActive && !isoTxWaitFc && (int32_t)(now - isoTxNextMs) >= 0) {
      sendNextIsoConsecutive();
    }

    if (normalCommMuted && !swcanHighSpeedMuted && (now - lastDiagRxMs >= 8000)) {
      normalCommMuted = false;
    }

    lastBusActMs = now;
    if (!vnmfAwake) {
      vnmfAwake       = true;
      vnmfNeedInit627 = true;
      lastWakeMs      = now;
    }

    if (!normalCommMuted && !swcanHighSpeedMuted) {
      if (vnmfNeedInit627 && (now - lastWakeMs >= 100)) {
        uint8_t f[8] = {0x01, 0x00, 0x08, 0, 0, 0, 0, 0}; // Init VNMF
        sendIbusFrame(0x627, 8, f);
        vnmfNeedInit627 = false;
        last627Ms = now;
        pack310FromCcd(true);
      } else if (!vnmfNeedInit627) {
        if (now - last627Ms >= 3000) {
          uint8_t f[8] = {0x00, 0x00, 0x08, 0, 0, 0, 0, 0}; // Normal periodic VNMF
          sendIbusFrame(0x627, 8, f);
          last627Ms = now;
        }
        if (now - last310Ms >= 1000) {
          sendIbusFrame(0x310, 8, tx310);
          last310Ms = now;
        }
      }
    }
  }

  // --------------------------------------------------------------------------
  // 4. Exact OEM ISO-TP (0x247 RX -> 0x647 TX) & GMLAN Marriage / O-Bus Engine
  // --------------------------------------------------------------------------
  void onCanRx(uint32_t id, uint8_t dlc, const uint8_t* d) {
    if (!responderEnabled) return;
    if ((id != 0x247 && id != 0x101) || dlc == 0) return;

    if (id == 0x101) {
      if (dlc >= 3 && (d[0] == 0xFE || d[0] == 0x47) && (d[1] & 0xF0) == 0x00) {
        uint8_t len = d[1] & 0x0F;
        if (len > 0 && len <= 6 && dlc >= (uint8_t)(2 + len)) {
          lastBusActMs = millis();
          lastDiagRxMs = lastBusActMs;
          handleGmlanService(d + 2, len, true);
        }
      }
      return;
    }

    lastBusActMs = millis();
    lastDiagRxMs = lastBusActMs;
    uint8_t pci = d[0] & 0xF0;
    if (pci == 0x00) { // Single Frame
      uint8_t len = d[0] & 0x0F;
      if (len > 0 && len <= 7 && dlc >= (uint8_t)(1 + len)) handleGmlanService(d + 1, len, false);
    } else if (pci == 0x10 && id == 0x247) { // First Frame
      isoRxExpected = ((uint16_t)(d[0] & 0x0F) << 8) | d[1];
      isoRxLastMs   = lastBusActMs;
      if (isoRxExpected <= sizeof(isoRxBuf) && isoRxExpected > 6) {
        memcpy(isoRxBuf, d + 2, 6);
        isoRxCount  = 6;
        isoRxNextSn = 1;
        // Exact OEM Flow Control (0x00023414): BS=0, STmin=0x14 (20ms), pad=0xFF
        uint8_t fc[8] = {0x30, 0x00, 0x14, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
        sendIbusFrame(0x647, 8, fc);
      } else {
        // Oversized request: FC Overflow (FS=2) and drop the transfer cleanly
        uint8_t fc[8] = {0x32, 0x00, 0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
        sendIbusFrame(0x647, 8, fc);
        isoRxExpected = 0;
      }
    } else if (pci == 0x20 && id == 0x247) { // Consecutive Frame
      if (isoRxExpected > 0 && (d[0] & 0x0F) == (isoRxNextSn & 0x0F)) {
        isoRxLastMs = lastBusActMs;
        uint16_t rem = isoRxExpected - isoRxCount;
        uint8_t take = (rem < 7) ? rem : 7;
        memcpy(isoRxBuf + isoRxCount, d + 1, take);
        isoRxCount += take;
        isoRxNextSn = (isoRxNextSn + 1) & 0x0F;
        if (isoRxCount >= isoRxExpected) {
          uint16_t total = isoRxExpected;
          isoRxExpected = 0;
          handleGmlanService(isoRxBuf, total, false);
        }
      }
    } else if (pci == 0x30 && id == 0x247) { // Flow Control from Tech 2
      if (isoTxActive && (d[0] & 0x0F) == 0) {
        isoTxStMinMs = (d[2] <= 0x7F) ? d[2] : 20;
        isoTxWaitFc  = false;
        isoTxNextMs  = millis();
      } else if (isoTxActive && (d[0] & 0x0F) == 1) {
        isoTxFcWaitMs = millis();   // FC WAIT: restart N_Bs timer, keep waiting
      } else if (isoTxActive) {
        isoTxActive = false;        // FC OVERFLOW / invalid FS: abort transfer
        isoTxWaitFc = false;
      }
    } else if (id == 0x247) {
      // Unexpected / out-of-sequence frame: abandon any partial multi-frame request
      isoRxExpected = 0;
    }
  }

private:
  // Deterministic 32-bit FNV-1a serial derived from married VIN + O-Bus DID
  uint32_t deriveObusSerial(uint8_t slaveDid) const {
    uint32_t h = 2166136261u;
    for (int i = 0; i < 17; i++) {
      h ^= (uint8_t)eep.vin[i];
      h *= 16777619u;
    }
    h ^= slaveDid;
    h *= 16777619u;
    return h;
  }

  bool isVirtualObusPresent(uint8_t slaveDid) const {
    for (int i = 0; i < 15; i++) {
      if (eep.obusTopology[i] == slaveDid) return true;
    }
    return false;
  }

  bool isWriteLockedDid(uint8_t did) const {
    // Exact DIDs with flags=0x08/0x09 in 0x00117314 (GMLAN_DISP_0293E6)
    return (did == 0x01 || did == 0x08 || did == 0x21 || did == 0x30 ||
            did == 0x5A || did == 0x5B || did == 0x5D || did == 0x90);
  }

  void handleGmlanService(const uint8_t* req, uint16_t len, bool functional) {
    uint8_t sid = req[0];
    uint8_t rsp[80]; // Holds up to 2B header + 64B DID 0x10

    if (sid == 0x3E) { // TesterPresent
      if (!functional) { rsp[0] = 0x7E; sendIsoResponse(rsp, 1); }
      return;
    }

    if (sid == 0x28) { // DisableNormalCommunication
      normalCommMuted = true;
      lastDiagRxMs    = millis();
      if (!functional) { rsp[0] = 0x68; sendIsoResponse(rsp, 1); }
      return;
    }

    if (sid == 0x20) { // ReturnToNormalMode
      securityUnlocked = false;
      if (!swcanHighSpeedMuted) normalCommMuted = false;
      if (!functional) { rsp[0] = 0x60; sendIsoResponse(rsp, 1); }
      return;
    }

    if (sid == 0x04) { // ClearDiagnosticInformation
      rsp[0] = 0x44;
      sendIsoResponse(rsp, 1);
      return;
    }

    if (sid == 0xA9 && len >= 2) { // ReadDiagnosticInformation
      if (req[1] == 0x81) {
        uint8_t uudt[8] = {0x81, 0, 0, 0, 0, 0, 0, 0};
        sendIbusFrame(0x547, 8, uudt);
        return;
      }
    }

    if (sid == 0x27 && len >= 2) { // SecurityAccess (unlocks bRam0021210c & 1)
      uint8_t sub = req[1];
      if ((sub & 1) != 0) { // RequestSeed (0x01, 0x03, ...)
        rsp[0] = 0x67;
        rsp[1] = sub;
        if (securityUnlocked) {
          rsp[2] = 0x00; rsp[3] = 0x00; // Already unlocked
        } else {
          rsp[2] = 0x12; rsp[3] = 0x34; // Non-zero seed
        }
        sendIsoResponse(rsp, 4);
      } else {              // SendKey (0x02, 0x04, ...) -> accept Tech 2 key
        securityUnlocked = true;
        pendingPairEvents |= PAIR_EVT_ARM_LEARN;
        rsp[0] = 0x67;
        rsp[1] = sub;
        sendIsoResponse(rsp, 2);
      }
      return;
    }

    if (sid == 0x1A && len >= 2) { // ReadDataByIdentifier (GMLAN_DISP_028EEC)
      uint8_t did = req[1];
      rsp[0] = 0x5A;
      rsp[1] = did;
      int n = readDid(did, rsp + 2);
      if (n >= 0)       sendIsoResponse(rsp, 2 + n);
      else if (n == -2) sendNegResponse(sid, 0x22); // Exact OEM OBUS_SLAVE_CB_02BF04 NRC
      else              sendNegResponse(sid, 0x31); // RequestOutOfRange
      return;
    }

    if (sid == 0x3B && len >= 2) { // WriteDataByIdentifier (GMLAN_DISP_0293E6)
      uint8_t did = req[1];
      if (requireSecurityAccess && isWriteLockedDid(did) && !securityUnlocked) {
        sendNegResponse(sid, 0x33); // SecurityAccessDenied
        return;
      }
      uint8_t nrc = writeDid(did, req + 2, len - 2);
      if (nrc == 0) {
        if (did == 0x5A) pendingPairEvents |= PAIR_EVT_ARM_LEARN;
        if (did == 0x5B) pendingPairEvents |= (PAIR_EVT_MARRIED | PAIR_EVT_ARM_LEARN);
        if (did == 0x5D) pendingPairEvents |= PAIR_EVT_DIVORCED;
        if (did == 0x90) pendingPairEvents |= PAIR_EVT_VIN_SET;
        if (did == 0x5A || did == 0x5B || did == 0x5D || did == 0x90) {
          savePairingToNvs();   // VIN + pairing configuration persist across power cycles
        }
        rsp[0] = 0x7B;
        rsp[1] = did;
        sendIsoResponse(rsp, 2);
      } else {
        sendNegResponse(sid, nrc);
      }
      return;
    }

    if (sid == 0xAE && len >= 2) { // DeviceControl CPIDs
      if (req[1] == 0x01) { // CPID 0x01: Refresh O-Bus Ring Topology (DID_01_02F738)
        initVirtualObus();
        saveEeprom();
        rsp[0] = 0xEE; rsp[1] = 0x01;
        sendIsoResponse(rsp, 2);
        return;
      }
      if (req[1] == 0x65) { // CPID 0x65: Virginize EEPROM (VIRGIN_EEP_INIT_00B5F8)
        resetToVirgin();
        saveEeprom();
        savePairingToNvs();
        pendingPairEvents |= PAIR_EVT_DIVORCED;
        rsp[0] = 0xEE; rsp[1] = 0x65;
        sendIsoResponse(rsp, 2);
        return;
      }
    }

    if (!functional) sendNegResponse(sid, 0x11); // ServiceNotSupported
  }

  // Returns payload byte count, -1 for NRC 0x31 (unsupported/WO), -2 for NRC 0x22 (O-Bus absent)
  int readDid(uint8_t did, uint8_t* out) {
    switch (did) {
      // --- Pre-0x4B DIDs (0x01 .. 0x4A) ---
      case 0x01: out[0] = eep.did_01; return 1;
      case 0x05: out[0] = eep.did_05; return 1;
      case 0x08: memcpy(out, eep.did_08, 6); return 6;
      case 0x0A: memcpy(out, eep.ccd, 9); return 9;          // Units / Language / ACC
      case 0x0B: out[0] = eep.did_0b; return 1;
      case 0x0C: out[0] = eep.did_0c; return 1;
      case 0x0D: out[0] = eep.did_0d; return 1;
      case 0x10: memcpy(out, eep.did_10, 64); return 64;
      case 0x11: memcpy(out, eep.did_11, 7); return 7;
      case 0x12: memcpy(out, eep.did_12, 16); return 16;
      case 0x13: memcpy(out, eep.did_13, 2); return 2;
      case 0x14: memcpy(out, eep.did_14, 16); return 16;
      case 0x15: out[0] = eep.did_15; return 1;
      case 0x16: memcpy(out, eep.did_16, 2); return 2;
      case 0x17: out[0] = eep.did_17; return 1;
      case 0x18: memcpy(out, eep.did_18, 2); return 2;
      case 0x19: out[0] = eep.did_19; return 1;
      case 0x1A: memcpy(out, eep.did_1a, 2); return 2;
      case 0x1B: out[0] = eep.did_1b; return 1;
      case 0x1C: out[0] = eep.did_1c; return 1;
      case 0x1D: out[0] = eep.did_1d; return 1;
      case 0x20: memcpy(out, eep.did_20, 7); return 7;
      case 0x21: memcpy(out, eep.did_21, 2); return 2;
      case 0x22: out[0] = eep.did_22; return 1;
      case 0x23: memcpy(out, eep.did_23, 10); return 10;
      case 0x24: memcpy(out, eep.did_24, 17); return 17;
      case 0x25: memcpy(out, eep.did_25, 14); return 14;
      case 0x26: memcpy(out, eep.did_26, 4); return 4;
      case 0x2F: memcpy(out, eep.did_2f, 7); return 7;
      case 0x30: memcpy(out, eep.did_30, 17); return 17;
      case 0x33: out[0] = eep.did_33; return 1;
      case 0x34: out[0] = eep.did_34; return 1;
      case 0x38: memcpy(out, eep.did_38, 10); return 10;
      case 0x39: memcpy(out, eep.did_39, 50); return 50;
      case 0x3A: memcpy(out, eep.did_3a, 30); return 30;
      case 0x3B: memcpy(out, eep.did_3b, 16); return 16;
      case 0x3C: memcpy(out, eep.did_3c, 9); return 9;
      case 0x3D: memcpy(out, eep.did_3d, 12); return 12;
      case 0x3E: memcpy(out, eep.did_3e, 2); return 2;
      case 0x3F: out[0] = eep.did_3f; return 1;
      case 0x40: memcpy(out, eep.did_40, 2); return 2;
      case 0x41: {
        const char* ver = "VIP405_ICM2-2.1.5.RC1"; // Verified @ 0x001172FC
        size_t n = strlen(ver);
        memcpy(out, ver, n);
        return (int)n;
      }
      case 0x46: memcpy(out, eep.did_46, 16); return 16;
      case 0x47: memcpy(out, eep.did_47, 32); return 32;
      case 0x48: memcpy(out, eep.did_48, 36); return 36;
      case 0x49: return isVirtualObusPresent(0x61) ? (memset(out, 0, 8), 8) : -2;
      case 0x4A: memcpy(out, eep.did_4a, 2); return 2;

      // --- 0x4B .. 0x5F & O-Bus Slave Gateway (0x61 .. 0x6D) ---
      case 0x4B: memcpy(out, eep.did_4b_lut, 20); return 20;
      case 0x4C: {
        const char* ver = "VIP405_ICM2-2.1.5.RC1";
        size_t n = strlen(ver);
        memcpy(out, ver, n);
        return (int)n;
      }
      case 0x4D: out[0] = eep.did_4d_flag; return 1;
      case 0x4F: out[0] = eep.obusCtrlFlags; return 1;
      case 0x50: memcpy(out, eep.obusTopology, 15); return 15;
      case 0x51: memcpy(out, eep.obusFaultCfg, 4); return 4;
      case 0x52: memcpy(out, eep.obusTransceiver, 2); return 2;
      case 0x5F: memcpy(out, eep.did_5f_status, 30); return 30;

      case 0x61: case 0x62: case 0x63: case 0x65:
      case 0x67: case 0x6A: case 0x6B: case 0x6D: {
        if (!isVirtualObusPresent(did)) return -2; // Exact OEM 7F 1A 22
        uint32_t sn = deriveObusSerial(did);
        memset(out, 0x00, 12);
        out[0] = did;
        out[1] = 0x01; out[2] = 0x00; out[3] = 0x01;
        out[4] = (sn >> 24) & 0xFF; out[5] = (sn >> 16) & 0xFF;
        out[6] = (sn >>  8) & 0xFF; out[7] = (sn      ) & 0xFF;
        return 12;
      }

      // --- Verified Aligned Factory ROM Identity & Writable DIDs (0x77 .. 0xDC) ---
      case 0x77: { const uint8_t v[2] = {0x01, 0x07}; memcpy(out, v, 2); return 2; }
      case 0x78: { const uint8_t v[3] = {0x01, 0x09, 0x03}; memcpy(out, v, 3); return 3; }
      case 0x79: out[0] = 0x00; return 1;
      case 0x7A: { const uint8_t v[3] = {0x00, 0x00, 0x01}; memcpy(out, v, 3); return 3; }
      case 0x7B: { const uint8_t v[4] = {0x00, 0x00, 0x00, 0x01}; memcpy(out, v, 4); return 4; }
      case 0x7C: memcpy(out, eep.did_7c, 4); return 4;
      case 0x7D: { const uint8_t v[2] = {0x18, 0x40}; memcpy(out, v, 2); return 2; } // Ch1 I-Bus
      case 0x7E: memcpy(out, eep.did_7e, 3); return 3;
      case 0x7F: {
        const uint8_t v[10] = {0x02,0x40,0x02,0x41,0x02,0x52,0x02,0x42,0x01,0x5C};
        memcpy(out, v, 10);
        return 10;
      }
      case 0x90: memcpy(out, eep.vin, 17); return 17;
      case 0x92: { const char v[9] = {'D','E','L','P','H','0','4','0','0'}; memcpy(out, v, 9); return 9; }
      case 0x97: { const char v[5] = {'I','C','M',' ','2'}; memcpy(out, v, 5); return 5; }
      case 0x98: memcpy(out, eep.shopCode, 10); return 10;
      case 0x99: memcpy(out, eep.progDateBcd, 4); return 4;
      case 0x9A: { const uint8_t v[2] = {0x02, 0x0A}; memcpy(out, v, 2); return 2; } // BE wire order
      case 0xB0: out[0] = 0x62; return 1;                                           // Verified @ 0x114370
      case 0xB2: memcpy(out, eep.did_b2, 5); return 5;
      case 0xB9: memcpy(out, eep.did_b9, 2); return 2;
      case 0xBA: memcpy(out, eep.did_ba, 5); return 5;
      case 0xC1: { const uint8_t v[4] = {0x00,0xC3,0x0B,0xBF}; memcpy(out, v, 4); return 4; }
      case 0xCB: { const uint8_t v[4] = {0x00,0xC3,0x0B,0xBF}; memcpy(out, v, 4); return 4; } // 12782527
      case 0xCC: { const uint8_t v[4] = {0x00,0xC3,0x65,0x88}; memcpy(out, v, 4); return 4; } // 12805512
      case 0xD1: out[0] = 'A'; out[1] = 'A'; return 2;
      case 0xDB: out[0] = 'A'; out[1] = 'A'; return 2; // Verified @ 0x114380
      case 0xDC: out[0] = 'B'; out[1] = 'A'; return 2;
      default:   return -1;
    }
  }

  uint8_t writeDid(uint8_t did, const uint8_t* data, uint16_t len) {
    switch (did) {
      // --- Pre-0x4B Writable DIDs ---
      case 0x01: if (len != 1)  return 0x13; eep.did_01 = data[0]; saveEeprom(); return 0;
      case 0x05: if (len != 1)  return 0x13; eep.did_05 = data[0]; saveEeprom(); return 0;
      case 0x08: if (len != 6)  return 0x13; memcpy(eep.did_08, data, 6);  saveEeprom(); return 0;
      case 0x0A: // Tech 2 Customize / Units / Language / ACC (DID_0A_029E5A)
        if (len != 9) return 0x13;
        if ((data[0] & 0x0F) >= 4) return 0x31; // UNIT_CHK_1A5046: units < 4
        memcpy(eep.ccd, data, 9);
        eep.ccd_magic55 = 0x55;
        saveEeprom();
        pack310FromCcd(true);                   // CCD_APPLY_1A50BC: immediate 0x310 TX
        return 0;
      case 0x0B: if (len != 1)  return 0x13; eep.did_0b = data[0]; saveEeprom(); return 0;
      case 0x0C: if (len != 1)  return 0x13; eep.did_0c = data[0]; saveEeprom(); return 0;
      case 0x0D: if (len != 1)  return 0x13; eep.did_0d = data[0]; saveEeprom(); return 0;
      case 0x10: if (len != 64) return 0x13; memcpy(eep.did_10, data, 64); saveEeprom(); return 0;
      case 0x11: if (len != 7)  return 0x13; memcpy(eep.did_11, data, 7);  saveEeprom(); return 0;
      case 0x12: if (len != 16) return 0x13; memcpy(eep.did_12, data, 16); saveEeprom(); return 0;
      case 0x13: if (len != 2)  return 0x13; memcpy(eep.did_13, data, 2);  saveEeprom(); return 0;
      case 0x14: if (len != 16) return 0x13; memcpy(eep.did_14, data, 16); saveEeprom(); return 0;
      case 0x15: if (len != 1)  return 0x13; eep.did_15 = data[0]; saveEeprom(); return 0;
      case 0x16: if (len != 2)  return 0x13; memcpy(eep.did_16, data, 2);  saveEeprom(); return 0;
      case 0x17: if (len != 1)  return 0x13; eep.did_17 = data[0]; saveEeprom(); return 0;
      case 0x18: if (len != 2)  return 0x13; memcpy(eep.did_18, data, 2);  saveEeprom(); return 0;
      case 0x19: if (len != 1)  return 0x13; eep.did_19 = data[0]; saveEeprom(); return 0;
      case 0x1A: if (len != 2)  return 0x13; memcpy(eep.did_1a, data, 2);  saveEeprom(); return 0;
      case 0x1B: if (len != 1)  return 0x13; eep.did_1b = data[0]; saveEeprom(); return 0;
      case 0x1C: if (len != 1)  return 0x13; eep.did_1c = data[0]; saveEeprom(); return 0;
      case 0x1D: if (len != 1)  return 0x13; eep.did_1d = data[0]; saveEeprom(); return 0;
      case 0x20: if (len != 7)  return 0x13; memcpy(eep.did_20, data, 7);  saveEeprom(); return 0;
      case 0x21: if (len != 2)  return 0x13; memcpy(eep.did_21, data, 2);  saveEeprom(); return 0;
      case 0x22: if (len != 1)  return 0x13; eep.did_22 = data[0]; saveEeprom(); return 0;
      case 0x23: if (len != 10) return 0x13; memcpy(eep.did_23, data, 10); saveEeprom(); return 0;
      case 0x24: if (len != 17) return 0x13; memcpy(eep.did_24, data, 17); saveEeprom(); return 0;
      case 0x25: if (len != 14) return 0x13; memcpy(eep.did_25, data, 14); saveEeprom(); return 0;
      case 0x26: if (len != 4)  return 0x13; memcpy(eep.did_26, data, 4);  saveEeprom(); return 0;
      case 0x2F: if (len != 7)  return 0x13; memcpy(eep.did_2f, data, 7);  saveEeprom(); return 0;
      case 0x30: if (len != 17) return 0x13; memcpy(eep.did_30, data, 17); saveEeprom(); return 0;
      case 0x33: if (len != 1)  return 0x13; eep.did_33 = data[0]; saveEeprom(); return 0;
      case 0x34: if (len != 1)  return 0x13; eep.did_34 = data[0]; saveEeprom(); return 0;
      case 0x38: if (len != 3)  return 0x13; memcpy(eep.did_38, data, 3);  saveEeprom(); return 0;
      case 0x3A: if (len != 30) return 0x13; memcpy(eep.did_3a, data, 30); saveEeprom(); return 0;
      case 0x3B: if (len != 16) return 0x13; memcpy(eep.did_3b, data, 16); saveEeprom(); return 0;
      case 0x3C: if (len != 9)  return 0x13; memcpy(eep.did_3c, data, 9);  saveEeprom(); return 0;
      case 0x3D: if (len != 12) return 0x13; memcpy(eep.did_3d, data, 12); saveEeprom(); return 0;
      case 0x3E:
        if (len != 2) return 0x13;
        if ((((uint16_t)data[0] << 8) | data[1]) <= 0x3B) return 0x31; // OEM > 0x3B check
        memcpy(eep.did_3e, data, 2); saveEeprom(); return 0;
      case 0x3F: if (len != 1)  return 0x13; eep.did_3f = data[0]; return 0;
      case 0x40: if (len != 2)  return 0x13; memcpy(eep.did_40, data, 2);  saveEeprom(); return 0;
      case 0x46: if (len != 16) return 0x13; memcpy(eep.did_46, data, 16); saveEeprom(); return 0;
      case 0x47: if (len != 32) return 0x13; memcpy(eep.did_47, data, 32); saveEeprom(); return 0;
      case 0x48: if (len != 36) return 0x13; memcpy(eep.did_48, data, 36); saveEeprom(); return 0;
      case 0x4A:
        if (len != 2) return 0x13;
        if (data[0] == 0) return 0x31; // OEM *param_2 != 0 check
        memcpy(eep.did_4a, data, 2); saveEeprom(); return 0;

      // --- 0x4B .. 0x5D (O-Bus + Corrected Marriage/Divorce State Machine) ---
      case 0x4B: if (len != 20) return 0x13; memcpy(eep.did_4b_lut, data, 20); saveEeprom(); return 0;
      case 0x4D: if (len != 1)  return 0x13; eep.did_4d_flag = 0x00; return 0;
      case 0x4F:
        if (len != 1) return 0x13;
        eep.obusCtrlFlags = data[0]; eep.obusCtrl_magic55 = 0x55;
        saveEeprom(); return 0;
      case 0x50:
        if (len != 15) return 0x13;
        memcpy(eep.obusTopology, data, 15); eep.obusTopo_magic55 = 0x55;
        saveEeprom(); return 0;
      case 0x51: if (len != 4)  return 0x13; memcpy(eep.obusFaultCfg, data, 4);    saveEeprom(); return 0;
      case 0x52: if (len != 2)  return 0x13; memcpy(eep.obusTransceiver, data, 2); saveEeprom(); return 0;

      case 0x5A: // VERIFY 4B Security Key / Arm Divorce (0x0002B382 -> 0x001AB666)
        if (len != 4) return 0x13;
        if (eep.cfdc_marriageState == 3) return 0x36; // Locked
        if (eep.cfdc_marriageState == 1 || eep.cfdc_marriageState == 2) {
          if (memcmp(eep.secKey, data, 4) == 0) {
            eep.cfdc_marriageState = 2;               // Divorce Armed
            eep.lockoutRetryIdx    = 10;
            saveEeprom();
            return 0;
          }
          eep.cfdc_marriageState = 3;                 // Security Lockout
          saveEeprom();
          return 0x35;                                // InvalidKey
        }
        return 0x22;

      case 0x5B: // MARRY / Store 4B Security Key (0x0002B3D2 -> 0x001AB620)
        if (len != 4) return 0x13;
        if (eep.cfdc_marriageState != 0) return 0x22; // Virgin only
        memcpy(eep.secKey, data, 4);
        eep.cfdc_marriageState = 1;                   // Married
        saveEeprom();
        return 0;

      case 0x5D: // EXECUTE DIVORCE / Wipe to Virgin (0-byte $3B 5D -> 0x001AB718)
        if (len != 0) return 0x13;                    // GMLAN_DISP_0293E6 passes 0xFF when len==0
        if (eep.cfdc_marriageState != 2) return 0x22; // Must be armed by 0x5A first
        eep.cfdc_marriageState = 0;                   // Virgin
        if (eep.divorceCount != 0xFF) eep.divorceCount++;
        memset(eep.secKey, 0xFF, 4);
        eep.pairingWord  = 0xFFFF;
        eep.pairingWord2 = 0xFFFF;
        saveEeprom();
        return 0;

      // --- 0x7C .. 0xBA ---
      case 0x7C: if (len != 4) return 0x13; memcpy(eep.did_7c, data, 4); saveEeprom(); return 0;
      case 0x7E:
        if (len != 3) return 0x13;
        memcpy(eep.did_7e, data, 3); eep.did_7e_magic55 = 0x55;
        saveEeprom(); return 0;

      case 0x90: // VIN (DID_FN_02B95C lock + write counter)
        if (len != 17) return 0x13;
        if (eep.cfdc_marriageState == 1 || eep.cfdc_marriageState == 3) return 0x22;
        memcpy(eep.vin, data, 17);
        eep.vin_magic55 = 0x55;
        if (eep.vinWriteCount != 0xFF) {
          eep.vinWriteCount++;
          eep.vinCnt_magic55 = 0x55;
        }
        saveEeprom();
        return 0;

      case 0x98: // Repair Shop Code w/ OEM 3-slot history shift (DID_FN_02BA82)
        if (len != 10) return 0x13;
        memcpy(eep.shopHistory[2], eep.shopHistory[1], 10);
        memcpy(eep.shopHistory[1], eep.shopHistory[0], 10);
        memcpy(eep.shopHistory[0], eep.shopCode, 10);
        memcpy(eep.shopCode, data, 10);
        saveEeprom();
        return 0;

      case 0x99: // Programming Date BCD YYYYMMDD (DID_FN_02BB12)
        if (len != 4) return 0x13;
        if ((data[0] & 0xF0) == 0 || (data[0] & 0xF0) >= 0xA0 || (data[0] & 0x0F) >= 10) return 0x31;
        if ((data[1] & 0xF0) >= 0xA0 || (data[1] & 0x0F) >= 10) return 0x31;
        if ((data[2] & 0xF0) >= 0x20 || (data[2] & 0x0F) >= 10) return 0x31;
        if ((data[3] & 0xF0) >= 0x40 || (data[3] & 0x0F) >= 10) return 0x31;
        memcpy(eep.progDateBcd, data, 4);
        saveEeprom();
        return 0;

      case 0xB2:
        if (len != 5) return 0x13;
        memcpy(eep.did_b2, data, 5); eep.did_b2_magic55 = 0x55;
        saveEeprom(); return 0;
      case 0xB9:
        if (len != 2) return 0x13;
        memcpy(eep.did_b9, data, 2);
        saveEeprom(); return 0;
      case 0xBA:
        if (len != 5) return 0x13;
        memcpy(eep.did_ba, data, 5); eep.did_ba_magic55 = 0x55;
        saveEeprom(); return 0;

      default:
        return 0x31;
    }
  }

  void sendNegResponse(uint8_t sid, uint8_t nrc) {
    uint8_t f[8] = {0x03, 0x7F, sid, nrc, 0xFF, 0xFF, 0xFF, 0xFF};
    sendIbusFrame(0x647, 8, f);
  }

  void sendIsoResponse(const uint8_t* payload, uint16_t len) {
    uint8_t f[8];
    memset(f, 0xFF, 8); // OEM 0xFF ISO-TP padding
    if (len <= 7) {
      f[0] = (uint8_t)len;
      memcpy(f + 1, payload, len);
      sendIbusFrame(0x647, 8, f);
      return;
    }
    memcpy(isoTxBuf, payload, len);
    isoTxLen    = len;
    isoTxPos    = 6;
    isoTxSn     = 1;
    isoTxWaitFc = true;
    isoTxActive = true;
    isoTxFcWaitMs = millis();
    f[0] = 0x10 | ((len >> 8) & 0x0F);
    f[1] = len & 0xFF;
    memcpy(f + 2, payload, 6);
    sendIbusFrame(0x647, 8, f);
  }

  void sendNextIsoConsecutive() {
    uint8_t f[8];
    memset(f, 0xFF, 8);
    f[0] = 0x20 | (isoTxSn & 0x0F);
    uint16_t rem = isoTxLen - isoTxPos;
    uint8_t take = (rem < 7) ? rem : 7;
    memcpy(f + 1, isoTxBuf + isoTxPos, take);
    sendIbusFrame(0x647, 8, f);
    isoTxPos += take;
    isoTxSn = (isoTxSn + 1) & 0x0F;
    if (isoTxPos >= isoTxLen) {
      isoTxActive = false;
    } else {
      isoTxNextMs = millis() + isoTxStMinMs;
    }
  }

  // NVS (Preferences "icm2_pair") mirror of the VIN + pairing configuration written by $3B.
  // The SD image stays primary; NVS restores pairing when the SD file is missing or corrupt.
  struct __attribute__((packed)) PairNvsRec {
    uint32_t magic;
    uint8_t  state;
    uint8_t  secKey[4];
    uint16_t pw1;
    uint16_t pw2;
    uint8_t  divorceCount;
    char     vin[17];
    uint8_t  sum;
  };
  static constexpr uint32_t kPairNvsMagic = 0x31504E49UL; // 'INP1'

  static uint8_t pairSum(const PairNvsRec& r) {
    const uint8_t* p = reinterpret_cast<const uint8_t*>(&r);
    uint8_t s = 0x5A;
    for (size_t i = 0; i + 1 < sizeof(r); i++) s = (uint8_t)((s << 1) | (s >> 7)) ^ p[i];
    return s;
  }

  void savePairingToNvs() {
    PairNvsRec r{};
    r.magic        = kPairNvsMagic;
    r.state        = eep.cfdc_marriageState;
    memcpy(r.secKey, eep.secKey, 4);
    r.pw1          = eep.pairingWord;
    r.pw2          = eep.pairingWord2;
    r.divorceCount = eep.divorceCount;
    memcpy(r.vin, eep.vin, 17);
    r.sum          = pairSum(r);
    Preferences p;
    if (p.begin("icm2_pair", false)) {
      p.putBytes("rec", &r, sizeof(r));
      p.end();
    }
  }

  bool restorePairingFromNvs() {
    PairNvsRec r{};
    Preferences p;
    if (!p.begin("icm2_pair", true)) return false;
    const size_t n = p.getBytes("rec", &r, sizeof(r));
    p.end();
    if (n != sizeof(r) || r.magic != kPairNvsMagic || r.sum != pairSum(r) || r.state > 3) return false;
    eep.cfdc_marriageState = (r.state == 2) ? 1 : r.state;   // OEM rule: incomplete divorce -> married
    memcpy(eep.secKey, r.secKey, 4);
    eep.pairingWord  = r.pw1;
    eep.pairingWord2 = r.pw2;
    eep.divorceCount = r.divorceCount;
    memcpy(eep.vin, r.vin, 17);
    eep.vin_magic55  = 0x55;
    eep.checksum     = calcChecksum();
    return true;
  }

  uint32_t calcChecksum() const {
    const uint8_t* p = reinterpret_cast<const uint8_t*>(&eep) + 8;
    uint32_t sum = 0;
    for (size_t i = 0; i < sizeof(eep) - 8; i++) sum += p[i];
    return sum;
  }

  bool loadEeprom() {
    File f = SD.open(EEPROM_PATH, FILE_READ);
    if (!f) return false;
    size_t n = f.read(reinterpret_cast<uint8_t*>(&eep), sizeof(eep));
    f.close();
    return (n == sizeof(eep) && eep.magic == 0x324D4349 && eep.checksum == calcChecksum());
  }

  void saveEeprom() {
    eep.checksum = calcChecksum();
    File f = SD.open(EEPROM_PATH, FILE_WRITE);
    if (!f) return;
    f.seek(0);
    f.write(reinterpret_cast<const uint8_t*>(&eep), sizeof(eep));
    f.close();
  }
};