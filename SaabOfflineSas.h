#pragma once
#include <Arduino.h>
#include <SD.h>
#include "dllsecurity_tables.h"

class SaabOfflineSas {
public:
  static constexpr uint32_t SSA_OFFSET  = 0x00FE0000UL;
  static constexpr size_t   SSA_LEN     = 714;
  static constexpr uint16_t DB_VERSION  = 0x12EF;
  static constexpr uint32_t FREE_SHOTS  = 0x0000FFFFUL; // 16 free shots

  struct __attribute__((packed)) ShardRecord {
    uint8_t  plant;
    uint32_t chassis;
    uint8_t  groupId;
    uint8_t  immoRaw[16];
    uint8_t  infoRaw[16];
  };
  static_assert(sizeof(ShardRecord) == 38, "ShardRecord must be 38 bytes");

  struct AuthSummary {
    uint8_t vinsFound;
    uint8_t vinsMissing;
    uint8_t seedsSolved;
    char    firstVin[18];
    char    firstImmo[5];
    char    firstInfo[5];
  };

  // --------------------------------------------------------------------------
  // 1. Exact sasbridge.dll FUN_10001fd8 ("alpha123") SecCode Decoder
  // --------------------------------------------------------------------------
  static void decodeSecCode(const uint8_t raw16[16], char out4[4]) {
    static const uint8_t KEY[8] = {'a', 'l', 'p', 'h', 'a', '1', '2', '3'};
    uint8_t prev = 7;
    char tmp[16];
    for (uint8_t i = 0; i < 16; i++) {
      uint8_t c = raw16[i];
      uint8_t shift = (uint8_t)(((uint32_t)(KEY[i & 7] + i) * (uint32_t)prev) & 0xFF);
      tmp[i] = (char)(uint8_t)(c - shift);
      prev = c;
    }
    uint8_t start = 0;
    while (start < 12 && tmp[start] == ' ') start++;
    memcpy(out4, tmp + start, 4);
  }

  // --------------------------------------------------------------------------
  // 2. Exact dllsecurity.dll CSecurity::SetSeedAndGetKey VM (11/11 verified)
  // --------------------------------------------------------------------------
  static uint16_t calcSeedKey(uint16_t seed, uint16_t algo) {
    uint16_t val = seed;
    if ((algo & 0xFF) == 0) return (uint16_t)(~val);

    uint8_t hiLo = (algo >> 8) & 0x0F;
    uint8_t hiHi = (algo >> 12) & 0x0F;
    const uint8_t* tbl = (hiLo == 3)
                           ? ((hiHi == 1) ? DLLSEC_TBL2 : DLLSEC_TBL1_SAAB)
                           : DLLSEC_TBL0;
    size_t off = (size_t)(algo & 0xFF) * 13;

    for (uint8_t step = 0; step < 4; step++) {
      uint8_t  op   = tbl[off + 1 + step * 3];
      uint8_t  a0   = tbl[off + 2 + step * 3];
      uint8_t  a1   = tbl[off + 3 + step * 3];
      uint16_t be16 = ((uint16_t)a0 << 8) | a1;
      uint16_t le16 = (uint16_t)a0 | ((uint16_t)a1 << 8);

      switch (op) {
        case 0x05: val = (uint16_t)((val << 8) | (val >> 8)); break;
        case 0x14: val = (uint16_t)(val + be16); break;
        case 0x2A: val = (uint16_t)(~val); if (a0 < a1) val++; break;
        case 0x37: val &= le16; break;
        case 0x4C: { uint8_t s = a0 & 0x0F; if (s) val = (uint16_t)((val << s) | (val >> (16 - s))); break; }
        case 0x52: val |= le16; break;
        case 0x6B: { uint8_t s = a1 & 0x0F; if (s) val = (uint16_t)((val >> s) | (val << (16 - s))); break; }
        case 0x75: val = (uint16_t)(val + le16); break;
        case 0x7E: val = (uint16_t)((val << 8) | (val >> 8)); val = (uint16_t)(val + ((a0 < a1) ? le16 : be16)); break;
        case 0x98: val = (uint16_t)(val - be16); break;
        case 0xF8: val = (uint16_t)(val - le16); break;
        default:   break;
      }
    }
    return val;
  }

  // --------------------------------------------------------------------------
  // 3. O(log N) microSD Binary Search on /SAS/<CARLINE>_<YEAR>.bin (~15 ms)
  // --------------------------------------------------------------------------
  static bool lookupVin(const char vin[17], char immoOut[4], char infoOut[4],
                        uint8_t targetGroupId = 0, const char* shardDir = "/SAS") {
    char path[48];
    snprintf(path, sizeof(path), "%s/%c_%c.bin", shardDir, vin[3], vin[9]);

    uint8_t targetPlant = (uint8_t)vin[10];
    uint32_t targetChassis = 0;
    for (int i = 11; i < 17; i++) {
      if (vin[i] < '0' || vin[i] > '9') return false;
      targetChassis = targetChassis * 10u + (uint32_t)(vin[i] - '0');
    }

    File f = SD.open(path, FILE_READ);
    if (!f) return false;
    int32_t total = (int32_t)(f.size() / sizeof(ShardRecord));
    if (total <= 0) { f.close(); return false; }

    int32_t lo = 0, hi = total - 1;
    ShardRecord rec;
    while (lo <= hi) {
      int32_t mid = lo + ((hi - lo) >> 1);
      f.seek((uint32_t)mid * sizeof(ShardRecord));
      if (f.read(reinterpret_cast<uint8_t*>(&rec), sizeof(rec)) != sizeof(rec)) break;

      if (rec.plant == targetPlant && rec.chassis == targetChassis) {
        // Rewind to first record matching (plant, chassis) in case multiple GroupIDs exist
        int32_t idx = mid;
        while (idx > 0) {
          ShardRecord prev;
          f.seek((uint32_t)(idx - 1) * sizeof(ShardRecord));
          if (f.read(reinterpret_cast<uint8_t*>(&prev), sizeof(prev)) != sizeof(prev)) break;
          if (prev.plant != targetPlant || prev.chassis != targetChassis) break;
          idx--;
        }
        while (idx < total) {
          f.seek((uint32_t)idx * sizeof(ShardRecord));
          if (f.read(reinterpret_cast<uint8_t*>(&rec), sizeof(rec)) != sizeof(rec)) break;
          if (rec.plant != targetPlant || rec.chassis != targetChassis) break;
          if (rec.groupId == targetGroupId) {
            decodeSecCode(rec.immoRaw, immoOut);
            decodeSecCode(rec.infoRaw, infoOut);
            f.close();
            return true;
          }
          idx++;
        }
        f.close();
        return false;
      }

      bool less = (rec.plant < targetPlant) ||
                  (rec.plant == targetPlant && rec.chassis < targetChassis);
      if (less) lo = mid + 1;
      else      hi = mid - 1;
    }

    f.close();
    return false;
  }

  // --------------------------------------------------------------------------
  // 4. Authorize a 714-byte SSA Buffer In-Place
  // --------------------------------------------------------------------------
  static bool authorizeSsaBuffer(uint8_t ssa[SSA_LEN], AuthSummary& out,
                                 uint8_t groupId = 0, const char* shardDir = "/SAS") {
    memset(&out, 0, sizeof(out));

    // Header: POST_AUTH + DB version 0x12EF + 16 FreeShots (0x0000FFFF)
    ssa[1]    = 0x00;
    ssa[0x0C] = (uint8_t)(DB_VERSION >> 8);
    ssa[0x0D] = (uint8_t)(DB_VERSION & 0xFF);
    ssa[0x0E] = (uint8_t)(FREE_SHOTS >> 24);
    ssa[0x0F] = (uint8_t)(FREE_SHOTS >> 16);
    ssa[0x10] = (uint8_t)(FREE_SHOTS >> 8);
    ssa[0x11] = (uint8_t)(FREE_SHOTS & 0xFF);

    // 11 VINTuples @ 0x0014 (26 bytes each)
    for (uint8_t i = 0; i < 11; i++) {
      uint8_t* slot = ssa + 0x14 + (i * 26);
      if (slot[0] == 0xFF) continue;

      char immo[4], info[4];
      if (lookupVin(reinterpret_cast<const char*>(slot), immo, info, groupId, shardDir)) {
        memcpy(slot + 18, immo, 4);
        memcpy(slot + 22, info, 4);
        if (out.vinsFound == 0) {
          memcpy(out.firstVin, slot, 17); out.firstVin[17] = '\0';
          memcpy(out.firstImmo, immo, 4); out.firstImmo[4] = '\0';
          memcpy(out.firstInfo, info, 4); out.firstInfo[4] = '\0';
        }
        out.vinsFound++;
      } else {
        memset(slot + 18, 0xFF, 8);
        out.vinsMissing++;
      }
    }

    // 51 SeedTuples @ 0x0132 (8 bytes each: [status:2B][algo:2B][seed:2B][key:2B])
    for (uint8_t i = 0; i < 51; i++) {
      uint8_t* slot = ssa + 0x132 + (i * 8);
      if (slot[2] == 0xFF && slot[3] == 0xFF && slot[4] == 0xFF && slot[5] == 0xFF) continue;

      uint16_t algo = ((uint16_t)slot[2] << 8) | slot[3];
      uint16_t seed = ((uint16_t)slot[4] << 8) | slot[5];
      uint16_t key  = calcSeedKey(seed, algo);
      slot[6] = (uint8_t)(key >> 8);
      slot[7] = (uint8_t)(key & 0xFF);
      out.seedsSolved++;
    }

    return (out.vinsFound > 0 || out.seedsSolved > 0);
  }

  // --------------------------------------------------------------------------
  // 5. Authorize /Saab 148.bin Directly on microSD (Uses "r+" — Never Truncates)
  // --------------------------------------------------------------------------
  static bool authorizeBinFile(const char* binPath, AuthSummary& out,
                               uint8_t groupId = 0, const char* shardDir = "/SAS") {
    uint8_t ssa[SSA_LEN];
    File f = SD.open(binPath, "r+");
    if (!f || f.size() < SSA_OFFSET + SSA_LEN) {
      if (f) f.close();
      return false;
    }
    f.seek(SSA_OFFSET);
    if (f.read(ssa, SSA_LEN) != SSA_LEN) { f.close(); return false; }

    if (!authorizeSsaBuffer(ssa, out, groupId, shardDir)) {
      f.close();
      return false;
    }

    f.seek(SSA_OFFSET);
    size_t written = f.write(ssa, SSA_LEN);
    f.flush();
    f.close();
    return (written == SSA_LEN);
  }
};