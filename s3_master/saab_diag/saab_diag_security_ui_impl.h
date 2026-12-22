// =============================================================================
// saab_diag_security_ui_impl.h - Headerless CIM ADJUSTMENT (with M16C SCL Delete
// Headerless CIM Adjustment UI
// -----------------------------------------------------------------------------
// #included inside saab_diag_ui.cpp (inside icm2_ui.cpp's anonymous namespace).
//   - SAAB_ROLE_MARRIAGE / SAAB_ROLE_KEYS -> Consolidated Headerless CIM Adjustment
//       * Strict y = 15..319 viewport (y = 0..14 solid black bezel, zero top banner,
//         zero bottom 78 px < / > dock, distinct matte [ EXIT ] at bottom of Home
//         and [ < BACK ] inside sub-views).
//       * 1. Module Marriage & Divorce (plain-English + "Pair Stock Column Lock (Factory SCL)")
//       * 2. Keys & Remotes (live count, PIN check, Add Key/Sync Remote, Erase Lost Keys, Sync T8)
//       * 3. CIM Firmware Mod (SCL Delete Builder -> /FLASHER/CIM_12842079AA_SCL_DEL/ + 1-tap Flasher)
//       * 4. Steering Zero & CIM Backup (0 deg SAS calibration + /CIM_EEPROM/ backup)
//       * [ EXIT ]
// Headerless CIM Adjustment UI
// =============================================================================

enum SduiCimAdjustView : uint8_t {
    SDUI_CIM_HOME        = 6U,  // 4 primary cards + bottom [ EXIT ]
    SDUI_CIM_MARRIAGE    = 7U,  // 1. Module Marriage & Divorce hub
    SDUI_CIM_VIN_SYNC    = 8U,  //    -> Sync Chassis VIN Across Modules
    SDUI_CIM_BUS_MODS    = 9U,  //    -> Configured Bus Modules (Add / Remove)
    SDUI_CIM_KEYS        = 10U, // 2. Keys & Remotes
    SDUI_CIM_PIN_EDIT    = 11U, //    -> Check / Enter Security PIN
    SDUI_CIM_SCL_BUILDER = 12U, // 3. CIM Firmware Mod (SCL Delete Builder)
    SDUI_CIM_SAS_BACKUP  = 13U, // 4. Steering Zero & CIM Backup
    SDUI_CIM_EEP_INSPECT = 14U  //    -> CIM NVM Saved Backup Inspector
};

static inline bool sduiIsCimAdjustMode(uint8_t mode) {
    return mode >= SDUI_CIM_HOME && mode <= SDUI_CIM_EEP_INSPECT;
}

static inline const lgfx::IFont* sduiRowTitleFont(StripCanvas& c, const char* txt, int maxW) {
    return (txt && c.textWidth(txt, &g_font30) <= maxW)
               ? static_cast<const lgfx::IFont*>(&g_font30)
               : static_cast<const lgfx::IFont*>(&g_font24);
}

static const char* sduiPlainBusModuleName(uint8_t didOffset, uint8_t bit) {
    static constexpr const char* kPlain4A[8] = {
        "CIM  Column Integration Module",
        "ECM  Trionic 8 Engine Control",
        "TCM  Automatic Transmission",
        "ESP  Stability / ABS Control",
        "EHPS Power Steering Pump",
        "AHL  Xenon Headlamp Leveling",
        "BCM  Body Control Module",
        "MIU  Main Instrument Cluster"
    };
    static constexpr const char* kPlain4B[8] = {
        "ICM  Infotainment Display",
        "EHU  Audio Head Unit / Radio",
        "ACC  Climate Control Panel",
        "DDM  Driver Door Module",
        "PDM  Passenger Door Module",
        "RLDM Rear Left Door Module",
        "RRDM Rear Right Door Module",
        "DSM  Driver Memory Seat"
    };
    static constexpr const char* kPlain4C[8] = {
        "REC  Rear Electrical Center",
        "UEC  Underhood Electrical Ctr",
        "ACM  Airbag / Restraint Module",
        "SPA  Rear Parking Assist",
        "SRM  Sunroof Controller",
        "STC  Convertible Soft Top",
        "UHP  Bluetooth Handsfree Phone",
        "TPM  Tire Pressure Monitor"
    };
    bit &= 7U;
    if (didOffset == 0U) return kPlain4A[bit];
    if (didOffset == 1U) return kPlain4B[bit];
    return kPlain4C[bit];
}

// =============================================================================
// PSRAM-Backed CIM 12842079 M16C SCL Delete ROM Patcher & Package Builder
// =============================================================================
// Verified M16C (0x0D0000..0x0FBDFF, 179,712 bytes = 0x02BE00) patch sites:
//   1) 0x0E0578 (file +0x10578, 11 B) — SCL Unlock immobilizer gate:
//      Stock  : EC 68 D8 02 80 00 6A 0F 97 FD 12
//      Patched: 97 FD 12 12 B7 17 0D C4 01 B3 F3
//               (AND.b #0xFD,0x1212; MOV.b #0,0x0D17; MOV.b #1,R0L; MOV.b #0,R0H; RTS)
//   2) 0x0E0A02 (file +0x10A02, 7 B)  — SCL Lock dispatcher:
//      Stock  : EC 68 D8 02 80 00 6A
//      Patched: B7 17 0D C4 01 B3 F3
//               (MOV.b #0,0x0D17; MOV.b #1,R0L; MOV.b #0,R0H; RTS)
// =============================================================================
static constexpr uint32_t kCim12842079FlashBase = 0x0D0000UL;
static constexpr size_t   kCim12842079AppSize   = FLASHER_CIM_APP_SIZE; // 179,712 (0x02BE00)
static constexpr size_t   kCim12842079OffUnlock = 0x10578U;             // 0x0E0578 - 0x0D0000
static constexpr size_t   kCim12842079OffLock   = 0x10A02U;             // 0x0E0A02 - 0x0D0000
static constexpr const char* kCimSclDelOutDir   = "/FLASHER/CIM_12842079AA_SCL_DEL";

static constexpr uint8_t kCimSclUnlockStock[11] = {
    0xEC, 0x68, 0xD8, 0x02, 0x80, 0x00, 0x6A, 0x0F, 0x97, 0xFD, 0x12
};
static constexpr uint8_t kCimSclUnlockPatch[11] = {
    0x97, 0xFD, 0x12, 0x12, 0xB7, 0x17, 0x0D, 0xC4, 0x01, 0xB3, 0xF3
};
static constexpr uint8_t kCimSclLockStock[7] = {
    0xEC, 0x68, 0xD8, 0x02, 0x80, 0x00, 0x6A
};
static constexpr uint8_t kCimSclLockPatch[7] = {
    0xB7, 0x17, 0x0D, 0xC4, 0x01, 0xB3, 0xF3
};

// Default OEM 12842079AA / 12789509AA 20-byte GM SPS GBF headers
static constexpr uint8_t kDefaultCimAppGbfHdr[20] = {
    0xC5, 0xA8, 0x00, 0x01, 0x21, 0x00, 0xC3, 0xF4, 0x5F, 0x41,
    0x41, 0x01, 0x00, 0x0D, 0x00, 0x00, 0x00, 0x02, 0xBE, 0x00
};
static constexpr uint8_t kDefaultCimLoaderGbfHdr[20] = {
    0xA6, 0x94, 0x00, 0x02, 0x21, 0x78, 0x69, 0xD6, 0x24, 0x62,
    0x62, 0x01, 0x00, 0x0C, 0x00, 0x00, 0x00, 0x00, 0x03, 0x63
};

struct CimSclSourceItem {
    bool isGbf;
    bool isPkgDir;
    char label[40];
    char appPath[96];
    char dirPath[80];
};

struct CimSclModWorkspace {
    uint32_t         uiSeq;
    uint8_t          sourceCount;
    int8_t           selectedSrc;
    CimSclSourceItem sources[10];

    bool             scanned;
    bool             loaded;
    bool             supportedSw;
    bool             hasLoader;
    bool             sclDeleteOn;
    bool             crcVerified;
    bool             outPkgExists;
    bool             savedThisSession;

    uint16_t         stockBankCrcs[3];
    uint16_t         workBankCrcs[3];
    uint32_t         loaderCrc32;
    uint32_t         workAppCrc32;
    uint16_t         workGbfCsum;

    char             partNumber[20];
    char             headline[56];
    char             detail[64];

    size_t           loaderLen;
    size_t           utilityLen;
    uint8_t          baseAppGbfHdr[20];
    uint8_t          workAppGbfHdr[20];
    uint8_t          loaderGbfHdr[20];
    uint8_t          loaderBuf[2048];
    uint8_t          utilityBuf[1024];
    uint8_t          ioChunk[FLASHER_SD_READ_CHUNK];
    char             manifestBuf[4096];
    uint8_t          stockApp[kCim12842079AppSize];
    uint8_t          workApp[kCim12842079AppSize];
};

CimSclModWorkspace* s_cimSclWs = nullptr;

CimSclModWorkspace* sduiEnsureCimSclWs() {
    if (s_cimSclWs) return s_cimSclWs;
    void* mem = heap_caps_calloc(1U, sizeof(CimSclModWorkspace), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!mem) return nullptr;
    s_cimSclWs = static_cast<CimSclModWorkspace*>(mem);
    s_cimSclWs->uiSeq = 1U;
    return s_cimSclWs;
}

void sduiFreeCimSclWs() {
    if (s_cimSclWs) {
        heap_caps_free(s_cimSclWs);
        s_cimSclWs = nullptr;
    }
}

uint32_t sduiSumBytesU32(const uint8_t* p, size_t n) {
    uint32_t s = 0UL;
    for (size_t i = 0U; i < n; ++i) s += p[i];
    return s;
}

void sduiSha256Hex(const uint8_t* data, size_t len, char outHex[65]) {
    uint8_t digest[32]{};
    mbedtls_sha256(data, len, digest, 0);
    for (size_t i = 0U; i < 32U; ++i) {
        snprintf(outHex + i * 2U, 3U, "%02x", digest[i]);
    }
    outHex[64] = '\0';
}

void sduiBytesToUpperHex(const uint8_t* data, size_t len, char* outHex, size_t cap) {
    if (!outHex || cap == 0U) return;
    size_t pos = 0U;
    for (size_t i = 0U; i < len && (pos + 2U) < cap; ++i) {
        snprintf(outHex + pos, cap - pos, "%02X", data[i]);
        pos += 2U;
    }
    outHex[pos] = '\0';
}

bool sduiHexToBytes20(const char* hex40, uint8_t out20[20]) {
    if (!hex40) return false;
    while (*hex40 == ' ' || *hex40 == '"') hex40++;
    for (size_t i = 0U; i < 20U; ++i) {
        auto nib = [](char ch, uint8_t& v) -> bool {
            if (ch >= '0' && ch <= '9') { v = static_cast<uint8_t>(ch - '0'); return true; }
            if (ch >= 'a' && ch <= 'f') { v = static_cast<uint8_t>(ch - 'a' + 10); return true; }
            if (ch >= 'A' && ch <= 'F') { v = static_cast<uint8_t>(ch - 'A' + 10); return true; }
            return false;
        };
        uint8_t hi = 0U, lo = 0U;
        if (!nib(hex40[i * 2U], hi) || !nib(hex40[i * 2U + 1U], lo)) return false;
        out20[i] = static_cast<uint8_t>((hi << 4U) | lo);
    }
    return out20[4] == 0x21U;
}

bool sduiReadSdFileChunked(const char* path, uint8_t* dst, size_t maxBytes, size_t& outLen) {
    outLen = 0U;
    if (!path || !dst || !sdEnsureMounted()) return false;
    File f;
    size_t fsz = 0U;
    {
        Spi2Guard guard(true);
        if (!SD.exists(path)) return false;
        f = SD.open(path, FILE_READ);
        if (f && !f.isDirectory()) fsz = f.size();
    }
    if (!f || fsz == 0U || fsz > maxBytes) {
        if (f) { Spi2Guard guard(true); f.close(); }
        return false;
    }
    size_t off = 0U;
    bool ok = true;
    while (off < fsz) {
        const size_t take = ((fsz - off) > FLASHER_SD_READ_CHUNK) ? FLASHER_SD_READ_CHUNK : (fsz - off);
        size_t got = 0U;
        {
            Spi2Guard guard(true);
            got = f.read(dst + off, take);
        }
        if (got != take) { ok = false; break; }
        off += got;
        yield();
    }
    {
        Spi2Guard guard(true);
        f.close();
    }
    if (!ok) return false;
    outLen = fsz;
    return true;
}

bool sduiWriteAndVerifySdFile(const char* path, const uint8_t* src, size_t len, uint8_t* verifyChunk) {
    if (!path || (!src && len > 0U) || !verifyChunk || !sdEnsureMounted()) return false;
    File f;
    {
        Spi2Guard guard(true);
        if (SD.exists(path)) SD.remove(path);
        f = SD.open(path, FILE_WRITE);
    }
    if (!f) return false;

    size_t off = 0U;
    bool ok = true;
    while (off < len) {
        const size_t take = ((len - off) > FLASHER_SD_READ_CHUNK) ? FLASHER_SD_READ_CHUNK : (len - off);
        size_t wr = 0U;
        {
            Spi2Guard guard(true);
            wr = f.write(src + off, take);
        }
        if (wr != take) { ok = false; break; }
        off += wr;
        yield();
    }
    {
        Spi2Guard guard(true);
        f.flush();
        f.close();
    }
    if (!ok) return false;

    // Full byte-for-byte readback verification
    File rf;
    size_t rsz = 0U;
    {
        Spi2Guard guard(true);
        rf = SD.open(path, FILE_READ);
        if (rf) rsz = rf.size();
    }
    if (!rf || rsz != len) {
        if (rf) { Spi2Guard guard(true); rf.close(); }
        return false;
    }
    off = 0U;
    while (off < len) {
        const size_t take = ((len - off) > FLASHER_SD_READ_CHUNK) ? FLASHER_SD_READ_CHUNK : (len - off);
        size_t got = 0U;
        {
            Spi2Guard guard(true);
            got = rf.read(verifyChunk, take);
        }
        if (got != take || memcmp(verifyChunk, src + off, take) != 0) {
            ok = false;
            break;
        }
        off += got;
        yield();
    }
    {
        Spi2Guard guard(true);
        rf.close();
    }
    return ok;
}

void sduiComputeCim3BankCrcs(const uint8_t* app, uint16_t outBanks[3]) {
    outBanks[0] = flasherCrc16Mcrf4xx(app + 0x00006U, 0x10000U - 0x00006U);
    outBanks[1] = flasherCrc16Mcrf4xx(app + 0x10000U, 0x20000U - 0x10000U);
    outBanks[2] = flasherCrc16Mcrf4xx(app + 0x20000U, kCim12842079AppSize - 0x20000U);
}

void sduiWriteCim3BankHeader(uint8_t* app, const uint16_t banks[3]) {
    for (uint8_t i = 0U; i < 3U; ++i) {
        app[i * 2U]      = static_cast<uint8_t>((banks[i] >> 8U) & 0xFFU);
        app[i * 2U + 1U] = static_cast<uint8_t>(banks[i] & 0xFFU);
    }
}

void sduiRebuildCimSclWorkImage(CimSclModWorkspace& ws) {
    ws.uiSeq++;
    if (!ws.loaded || !ws.supportedSw) {
        ws.crcVerified = false;
        return;
    }

    // 1. Copy verified clean stock 12842079AA baseline -> workApp
    memcpy(ws.workApp, ws.stockApp, kCim12842079AppSize);

    // 2. Apply verified M16C SCL unlock/lock bypass patches when enabled
    if (ws.sclDeleteOn) {
        memcpy(ws.workApp + kCim12842079OffUnlock, kCimSclUnlockPatch, sizeof(kCimSclUnlockPatch));
        memcpy(ws.workApp + kCim12842079OffLock,   kCimSclLockPatch,   sizeof(kCimSclLockPatch));
    }

    // 3. Recalculate M16C 3-bank CRC-16/MCRF4XX flash header (6-byte big-endian [crc0, crc1, crc2])
    sduiComputeCim3BankCrcs(ws.workApp, ws.workBankCrcs);
    sduiWriteCim3BankHeader(ws.workApp, ws.workBankCrcs);

    String crcErr;
    ws.crcVerified = FlashPackageManager::verifyInternalChecksum(
        FLASHER_ICRC_CIM_3BANK, ws.workApp, kCim12842079AppSize, crcErr);
    ws.workAppCrc32 = flasherCrc32(ws.workApp, kCim12842079AppSize);

    // 4. Recalculate 20-byte GM SPS GBF header checksum
    memcpy(ws.workAppGbfHdr, ws.baseAppGbfHdr, 20U);
    const uint16_t baseCs = static_cast<uint16_t>((static_cast<uint16_t>(ws.baseAppGbfHdr[0]) << 8U) | ws.baseAppGbfHdr[1]);
    const uint32_t sStock = sduiSumBytesU32(ws.stockApp, kCim12842079AppSize);
    const uint32_t sWork  = sduiSumBytesU32(ws.workApp,  kCim12842079AppSize);
    ws.workGbfCsum        = static_cast<uint16_t>((static_cast<uint32_t>(baseCs) + (sStock - sWork)) & 0xFFFFUL);
    ws.workAppGbfHdr[0]   = static_cast<uint8_t>((ws.workGbfCsum >> 8U) & 0xFFU);
    ws.workAppGbfHdr[1]   = static_cast<uint8_t>(ws.workGbfCsum & 0xFFU);

    snprintf(ws.headline, sizeof(ws.headline), "CIM %s  |  %s",
             ws.partNumber,
             ws.sclDeleteOn ? "SCL DELETE ON (PATCHED)" : "FACTORY SCL (STOCK)");
    snprintf(ws.detail, sizeof(ws.detail), "M16C Banks: %04X / %04X / %04X (%s)",
             ws.workBankCrcs[0], ws.workBankCrcs[1], ws.workBankCrcs[2],
             ws.crcVerified ? "CRC OK" : "CRC ERR");
}

bool sduiFindFallbackCimLoader(CimSclModWorkspace& ws) {
    const char* candidates[] = {
        "/FLASHER/CIM_12842079AA_SPS/loader.bin",
        "/FLASHER/CIM_12842079_STOCK/loader.bin",
        "/FLASHER/CIM_12842079_SCL_DELETE/loader.bin",
        "/FLASHER/CIM_12842079AA_SCL_DEL/loader.bin"
    };
    for (const char* p : candidates) {
        size_t got = 0U;
        if (sduiReadSdFileChunked(p, ws.loaderBuf, sizeof(ws.loaderBuf), got) && got == 867U) {
            ws.loaderLen   = got;
            ws.loaderCrc32 = flasherCrc32(ws.loaderBuf, got);
            ws.hasLoader   = true;
            return true;
        }
    }
    return false;
}

bool sduiLoadCimSclSourceIndex(CimSclModWorkspace& ws, int idx) {
    ws.uiSeq++;
    ws.loaded      = false;
    ws.supportedSw = false;
    ws.crcVerified = false;
    ws.hasLoader   = false;
    ws.loaderLen   = 0U;
    ws.utilityLen  = 0U;
    memcpy(ws.baseAppGbfHdr, kDefaultCimAppGbfHdr, 20U);
    memcpy(ws.loaderGbfHdr,  kDefaultCimLoaderGbfHdr, 20U);
    strncpy(ws.partNumber, "UNKNOWN", sizeof(ws.partNumber) - 1U);

    if (idx < 0 || idx >= static_cast<int>(ws.sourceCount)) {
        strncpy(ws.headline, "NO CIM PACKAGE FOUND ON SD", sizeof(ws.headline) - 1U);
        strncpy(ws.detail, "Place /FLASHER/CIM_12842079AA_SPS/ on MicroSD", sizeof(ws.detail) - 1U);
        return false;
    }

    ws.selectedSrc = static_cast<int8_t>(idx);
    const CimSclSourceItem& src = ws.sources[idx];

    // Read manifest metadata + loader.bin if loading from a /FLASHER/CIM_* package directory
    if (src.isPkgDir && src.dirPath[0]) {
        char mPath[112];
        snprintf(mPath, sizeof(mPath), "%s/manifest.json", src.dirPath);
        size_t mLen = 0U;
        if (sduiReadSdFileChunked(mPath, reinterpret_cast<uint8_t*>(ws.manifestBuf), sizeof(ws.manifestBuf) - 1U, mLen)) {
            ws.manifestBuf[mLen] = '\0';
            FlashManifest parsed{};
            String mErr;
            if (FlashPackageManager::parseManifest(ws.manifestBuf, mLen, parsed, mErr)) {
                if (parsed.partNumber[0]) {
                    strncpy(ws.partNumber, parsed.partNumber, sizeof(ws.partNumber) - 1U);
                    ws.partNumber[sizeof(ws.partNumber) - 1U] = '\0';
                }
                if (parsed.loader.gbfHdrLen == 20U) {
                    memcpy(ws.loaderGbfHdr, parsed.loader.gbfHdr, 20U);
                }
                if (parsed.segCount > 0U && parsed.segs[0].gbfHdrLen == 20U) {
                    memcpy(ws.baseAppGbfHdr, parsed.segs[0].gbfHdr, 20U);
                }
            }
        }
        char lPath[112];
        snprintf(lPath, sizeof(lPath), "%s/loader.bin", src.dirPath);
        size_t lGot = 0U;
        if (sduiReadSdFileChunked(lPath, ws.loaderBuf, sizeof(ws.loaderBuf), lGot) && lGot == 867U) {
            ws.loaderLen   = lGot;
            ws.loaderCrc32 = flasherCrc32(ws.loaderBuf, lGot);
            ws.hasLoader   = true;
        }
        char uPath[112];
        snprintf(uPath, sizeof(uPath), "%s/utility.bin", src.dirPath);
        size_t uGot = 0U;
        if (sduiReadSdFileChunked(uPath, ws.utilityBuf, sizeof(ws.utilityBuf), uGot) && uGot > 0U) {
            ws.utilityLen = uGot;
        }
    }
    if (!ws.hasLoader) {
        (void)sduiFindFallbackCimLoader(ws);
    }

    // Read raw .bin (179,712 B) or .gbf (20 B header + 179,712 B = 179,732 B)
    bool appOk = false;
    if (src.isGbf) {
        uint8_t hdr20[20]{};
        File gf;
        size_t gsz = 0U;
        {
            Spi2Guard guard(true);
            gf = SD.open(src.appPath, FILE_READ);
            if (gf) gsz = gf.size();
        }
        if (gf && gsz == (20U + kCim12842079AppSize)) {
            size_t hGot = 0U;
            {
                Spi2Guard guard(true);
                hGot = gf.read(hdr20, 20U);
            }
            size_t off = 0U;
            bool rdOk = (hGot == 20U && hdr20[4] == 0x21U);
            while (rdOk && off < kCim12842079AppSize) {
                const size_t take = ((kCim12842079AppSize - off) > FLASHER_SD_READ_CHUNK)
                                        ? FLASHER_SD_READ_CHUNK
                                        : (kCim12842079AppSize - off);
                size_t got = 0U;
                {
                    Spi2Guard guard(true);
                    got = gf.read(ws.stockApp + off, take);
                }
                if (got != take) { rdOk = false; break; }
                off += got;
                yield();
            }
            if (rdOk) {
                memcpy(ws.baseAppGbfHdr, hdr20, 20U);
                const uint32_t pnNum = (static_cast<uint32_t>(hdr20[5]) << 24U) |
                                       (static_cast<uint32_t>(hdr20[6]) << 16U) |
                                       (static_cast<uint32_t>(hdr20[7]) << 8U)  |
                                       static_cast<uint32_t>(hdr20[8]);
                const char a0 = (hdr20[9] >= 'A' && hdr20[9] <= 'Z') ? static_cast<char>(hdr20[9]) : '\0';
                const char a1 = (hdr20[10] >= 'A' && hdr20[10] <= 'Z') ? static_cast<char>(hdr20[10]) : '\0';
                if (pnNum > 0UL) {
                    snprintf(ws.partNumber, sizeof(ws.partNumber), "%lu%c%c",
                             static_cast<unsigned long>(pnNum),
                             a0 ? a0 : ' ', a1 ? a1 : ' ');
                    // trim trailing spaces
                    for (int k = static_cast<int>(strlen(ws.partNumber)) - 1; k >= 0 && ws.partNumber[k] == ' '; --k) {
                        ws.partNumber[k] = '\0';
                    }
                }
                appOk = true;
            }
        } else if (gf) {
            // Unrecognized .gbf size -> fail closed as Unsupported CIM SW Version
            ws.loaded      = true;
            ws.supportedSw = false;
            strncpy(ws.headline, "Unsupported CIM SW Version", sizeof(ws.headline) - 1U);
            snprintf(ws.detail, sizeof(ws.detail), "Size %lu B != 12842079AA (179,732 B)",
                     static_cast<unsigned long>(gsz));
            { Spi2Guard guard(true); gf.close(); }
            return false;
        }
        if (gf) { Spi2Guard guard(true); gf.close(); }
    } else {
        size_t got = 0U;
        File bf;
        size_t bsz = 0U;
        {
            Spi2Guard guard(true);
            bf = SD.open(src.appPath, FILE_READ);
            if (bf) bsz = bf.size();
            if (bf) bf.close();
        }
        if (bsz != kCim12842079AppSize) {
            ws.loaded      = true;
            ws.supportedSw = false;
            strncpy(ws.headline, "Unsupported CIM SW Version", sizeof(ws.headline) - 1U);
            snprintf(ws.detail, sizeof(ws.detail), "ROM %s (%lu B) not supported",
                     ws.partNumber, static_cast<unsigned long>(bsz));
            return false;
        }
        appOk = sduiReadSdFileChunked(src.appPath, ws.stockApp, kCim12842079AppSize, got) &&
                (got == kCim12842079AppSize);
    }

    if (!appOk) {
        strncpy(ws.headline, "FAILED READING CIM ROM FILE", sizeof(ws.headline) - 1U);
        strncpy(ws.detail, src.appPath, sizeof(ws.detail) - 1U);
        return false;
    }
    ws.loaded = true;

    // Fail-closed 1: input must pass M16C 3-bank CRC-16/MCRF4XX check
    String inCrcErr;
    if (!FlashPackageManager::verifyInternalChecksum(
            FLASHER_ICRC_CIM_3BANK, ws.stockApp, kCim12842079AppSize, inCrcErr)) {
        ws.supportedSw = false;
        strncpy(ws.headline, "Unsupported CIM SW Version", sizeof(ws.headline) - 1U);
        strncpy(ws.detail, "M16C 3-bank CRC check failed (not 12842079)", sizeof(ws.detail) - 1U);
        return false;
    }

    // Fail-closed 2: verify exact instruction bytes at BOTH 0x0E0578 (11B) and 0x0E0A02 (7B)
    const bool unlkIsStock = (memcmp(ws.stockApp + kCim12842079OffUnlock, kCimSclUnlockStock, sizeof(kCimSclUnlockStock)) == 0);
    const bool unlkIsPatch = (memcmp(ws.stockApp + kCim12842079OffUnlock, kCimSclUnlockPatch, sizeof(kCimSclUnlockPatch)) == 0);
    const bool lockIsStock = (memcmp(ws.stockApp + kCim12842079OffLock,   kCimSclLockStock,   sizeof(kCimSclLockStock)) == 0);
    const bool lockIsPatch = (memcmp(ws.stockApp + kCim12842079OffLock,   kCimSclLockPatch,   sizeof(kCimSclLockPatch)) == 0);

    if (!((unlkIsStock && lockIsStock) || (unlkIsPatch && lockIsPatch))) {
        ws.supportedSw = false;
        strncpy(ws.headline, "Unsupported CIM SW Version", sizeof(ws.headline) - 1U);
        strncpy(ws.detail, "0x0E0578 / 0x0E0A02 signature mismatch — refusing patch", sizeof(ws.detail) - 1U);
        return false;
    }

    if (strcmp(ws.partNumber, "UNKNOWN") == 0) {
        strncpy(ws.partNumber, "12842079AA", sizeof(ws.partNumber) - 1U);
    }

    // Normalize stockApp to unmodified 12842079AA stock baseline so toggling ON <-> OFF is 100% lossless
    if (unlkIsPatch) {
        const uint8_t origPatchedHdr[2] = { ws.baseAppGbfHdr[0], ws.baseAppGbfHdr[1] };
        const uint32_t sumPatched = sduiSumBytesU32(ws.stockApp, kCim12842079AppSize);
        memcpy(ws.stockApp + kCim12842079OffUnlock, kCimSclUnlockStock, sizeof(kCimSclUnlockStock));
        memcpy(ws.stockApp + kCim12842079OffLock,   kCimSclLockStock,   sizeof(kCimSclLockStock));
        sduiComputeCim3BankCrcs(ws.stockApp, ws.stockBankCrcs);
        sduiWriteCim3BankHeader(ws.stockApp, ws.stockBankCrcs);
        const uint32_t sumRestored = sduiSumBytesU32(ws.stockApp, kCim12842079AppSize);
        const uint16_t patCs = static_cast<uint16_t>((static_cast<uint16_t>(origPatchedHdr[0]) << 8U) | origPatchedHdr[1]);
        const uint16_t stkCs = static_cast<uint16_t>((static_cast<uint32_t>(patCs) + (sumPatched - sumRestored)) & 0xFFFFUL);
        ws.baseAppGbfHdr[0]  = static_cast<uint8_t>((stkCs >> 8U) & 0xFFU);
        ws.baseAppGbfHdr[1]  = static_cast<uint8_t>(stkCs & 0xFFU);
    } else {
        sduiComputeCim3BankCrcs(ws.stockApp, ws.stockBankCrcs);
    }

    // Final sanity check: normalized stock baseline must match verified 12842079AA 3-bank CRCs (5CE8 / F4EC / 5294)
    if (ws.stockBankCrcs[0] != 0x5CE8U || ws.stockBankCrcs[1] != 0xF4ECU || ws.stockBankCrcs[2] != 0x5294U) {
        ws.supportedSw = false;
        strncpy(ws.headline, "Unsupported CIM SW Version", sizeof(ws.headline) - 1U);
        strncpy(ws.detail, "Bank CRCs do not match 12842079AA baseline", sizeof(ws.detail) - 1U);
        return false;
    }

    ws.supportedSw = true;
    ws.sclDeleteOn = true; // Default ready to build SCL Delete
    sduiRebuildCimSclWorkImage(ws);
    return true;
}

void sduiScanCimSclSources(bool forceReload = false) {
    CimSclModWorkspace* ws = sduiEnsureCimSclWs();
    if (!ws) {
        showToast("PSRAM ALLOC FAILED");
        return;
    }
    if (ws->scanned && !forceReload) return;

    UiBusyLockScope busyLock("SCANNING CIM FIRMWARE...", "Inspecting /FLASHER/CIM_* packages on MicroSD");
    ws->scanned        = true;
    ws->sourceCount    = 0U;
    ws->selectedSrc    = -1;
    ws->loaded         = false;
    ws->supportedSw    = false;
    ws->outPkgExists   = false;
    ws->uiSeq++;

    if (!sdEnsureMounted()) {
        strncpy(ws->headline, "MICROSD CARD NOT MOUNTED", sizeof(ws->headline) - 1U);
        strncpy(ws->detail, "Insert MicroSD with /FLASHER/CIM_12842079AA_SPS", sizeof(ws->detail) - 1U);
        return;
    }

    {
        Spi2Guard guard(true);
        ws->outPkgExists = SD.exists("/FLASHER/CIM_12842079AA_SCL_DEL/manifest.json");
    }

    File root;
    {
        Spi2Guard guard(true);
        root = SD.open(FLASHER_ROOT_DIR);
    }
    if (!root) {
        strncpy(ws->headline, "MISSING /FLASHER/ DIRECTORY", sizeof(ws->headline) - 1U);
        strncpy(ws->detail, "Copy /FLASHER/CIM_12842079AA_SPS/ to MicroSD", sizeof(ws->detail) - 1U);
        return;
    }

    int bestIdx      = -1;
    int bestPriority = -1;
    for (;;) {
        bool isDir = false;
        size_t fsz = 0U;
        char baseName[64]{};
        {
            Spi2Guard guard(true);
            File e = root.openNextFile();
            if (!e) break;
            isDir = e.isDirectory();
            fsz   = isDir ? 0U : e.size();
            const char* nm = e.name();
            if (nm) {
                const char* sl = strrchr(nm, '/');
                nm = sl ? (sl + 1) : nm;
                strncpy(baseName, nm, sizeof(baseName) - 1U);
            }
            e.close();
        }
        if (baseName[0] == '\0' || baseName[0] == '.' || baseName[0] == '_') continue;
        if (ws->sourceCount >= 10U) break;

        if (isDir) {
            if (strncasecmp(baseName, "CIM_", 4) != 0) continue;
            // Never use our own output folder as the primary stock input when stock SPS exists
            if (strcasecmp(baseName, "CIM_12842079AA_SCL_DEL") == 0) continue;

            char appCand[96];
            snprintf(appCand, sizeof(appCand), "/FLASHER/%s/app.bin", baseName);
            bool hasApp = false;
            {
                Spi2Guard guard(true);
                hasApp = SD.exists(appCand);
            }
            if (!hasApp) continue;

            const uint8_t slot = ws->sourceCount++;
            CimSclSourceItem& it = ws->sources[slot];
            it.isGbf    = false;
            it.isPkgDir = true;
            strncpy(it.label, baseName, sizeof(it.label) - 1U);
            strncpy(it.appPath, appCand, sizeof(it.appPath) - 1U);
            snprintf(it.dirPath, sizeof(it.dirPath), "/FLASHER/%s", baseName);

            int prio = 10;
            if (strstr(baseName, "12842079") != nullptr && strstr(baseName, "_SPS") != nullptr) prio = 100;
            else if (strstr(baseName, "12842079") != nullptr && strstr(baseName, "STOCK") != nullptr) prio = 90;
            else if (strstr(baseName, "12842079") != nullptr) prio = 70;
            if (prio > bestPriority) {
                bestPriority = prio;
                bestIdx      = static_cast<int>(slot);
            }
        } else {
            const size_t bl = strlen(baseName);
            const bool isGbf = (bl > 4U && strcasecmp(baseName + bl - 4U, ".gbf") == 0);
            const bool isBin = (bl > 4U && strcasecmp(baseName + bl - 4U, ".bin") == 0);
            if ((!isGbf && !isBin) || (strncasecmp(baseName, "CIM", 3) != 0 && strstr(baseName, "12842079") == nullptr)) {
                continue;
            }
            if (isGbf && fsz != (20U + kCim12842079AppSize) && strstr(baseName, "12842079") == nullptr) continue;
            if (isBin && fsz != kCim12842079AppSize && strstr(baseName, "12842079") == nullptr) continue;

            const uint8_t slot = ws->sourceCount++;
            CimSclSourceItem& it = ws->sources[slot];
            it.isGbf    = isGbf;
            it.isPkgDir = false;
            strncpy(it.label, baseName, sizeof(it.label) - 1U);
            snprintf(it.appPath, sizeof(it.appPath), "/FLASHER/%s", baseName);
            it.dirPath[0] = '\0';
            const int prio = (strstr(baseName, "12842079") != nullptr) ? 80 : 5;
            if (prio > bestPriority) {
                bestPriority = prio;
                bestIdx      = static_cast<int>(slot);
            }
        }
        yield();
    }
    {
        Spi2Guard guard(true);
        root.close();
    }

    if (ws->sourceCount == 0U) {
        strncpy(ws->headline, "NO CIM_12842079 PACKAGE ON SD", sizeof(ws->headline) - 1U);
        strncpy(ws->detail, "Place /FLASHER/CIM_12842079AA_SPS/ on MicroSD", sizeof(ws->detail) - 1U);
        return;
    }

    sduiLoadCimSclSourceIndex(*ws, (bestIdx >= 0) ? bestIdx : 0);
}

bool sduiBuildAndSaveCimSclPackage() {
    CimSclModWorkspace* ws = sduiEnsureCimSclWs();
    if (!ws || !ws->loaded || !ws->supportedSw) {
        showToast("UNSUPPORTED CIM SW VERSION", 2400UL);
        return false;
    }
    if (!ws->sclDeleteOn) {
        showToast("TURN SCL DELETE ON TO BUILD", 2200UL);
        return false;
    }
    if (!ws->hasLoader || ws->loaderLen != 867U) {
        showToast("MISSING CIM RAM LOADER (867B)", 2400UL);
        return false;
    }

    UiBusyLockScope busyLock("BUILDING SCL DELETE...", "Patching M16C ROM, CRCs & /FLASHER/CIM_12842079AA_SCL_DEL");

    // Hard safety guard: NEVER write to a stock *_SPS or *_STOCK folder!
    if (strstr(kCimSclDelOutDir, "_SPS") != nullptr || strstr(kCimSclDelOutDir, "_STOCK") != nullptr) {
        return false;
    }
    if (ws->selectedSrc >= 0 && ws->selectedSrc < static_cast<int8_t>(ws->sourceCount) &&
        strcasecmp(ws->sources[ws->selectedSrc].dirPath, kCimSclDelOutDir) == 0) {
        showToast("REFUSED: SOURCE == OUTPUT DIR", 2400UL);
        return false;
    }

    sduiRebuildCimSclWorkImage(*ws);
    if (!ws->crcVerified) {
        strncpy(ws->detail, "INTERNAL 3-BANK CRC VERIFY FAILED", sizeof(ws->detail) - 1U);
        showToast("M16C 3-BANK CRC ERROR", 2400UL);
        return false;
    }

    if (!flasherEnsureDirs()) {
        showToast("MICROSD NOT MOUNTED", 2400UL);
        return false;
    }
    {
        Spi2Guard guard(true);
        if (!SD.exists(kCimSclDelOutDir) && !SD.mkdir(kCimSclDelOutDir)) {
            showToast("MKDIR FAILED ON SD", 2400UL);
            return false;
        }
    }

    // 1. Write & verify loader.bin (867 B)
    if (!sduiWriteAndVerifySdFile("/FLASHER/CIM_12842079AA_SCL_DEL/loader.bin",
                                  ws->loaderBuf, ws->loaderLen, ws->ioChunk)) {
        strncpy(ws->detail, "SD WRITE/VERIFY FAILED: loader.bin", sizeof(ws->detail) - 1U);
        showToast("SD WRITE FAILED (LOADER)", 2400UL);
        return false;
    }

    // 2. Write & verify patched app.bin (179,712 B)
    if (!sduiWriteAndVerifySdFile("/FLASHER/CIM_12842079AA_SCL_DEL/app.bin",
                                  ws->workApp, kCim12842079AppSize, ws->ioChunk)) {
        strncpy(ws->detail, "SD WRITE/VERIFY FAILED: app.bin", sizeof(ws->detail) - 1U);
        showToast("SD WRITE FAILED (APP.BIN)", 2400UL);
        return false;
    }

    // 3. Optional utility.bin (host SPS metadata companion if present in source)
    if (ws->utilityLen > 0U) {
        (void)sduiWriteAndVerifySdFile("/FLASHER/CIM_12842079AA_SCL_DEL/utility.bin",
                                       ws->utilityBuf, ws->utilityLen, ws->ioChunk);
    }

    // 4. Write standalone 12842079AA_SCL_DEL.gbf (20 B updated GBF header + 179,712 B patched app.bin)
    {
        const char* gbfOutPath = "/FLASHER/CIM_12842079AA_SCL_DEL/12842079AA_SCL_DEL.gbf";
        File gf;
        {
            Spi2Guard guard(true);
            if (SD.exists(gbfOutPath)) SD.remove(gbfOutPath);
            gf = SD.open(gbfOutPath, FILE_WRITE);
        }
        bool gOk = static_cast<bool>(gf);
        if (gOk) {
            size_t hw = 0U;
            {
                Spi2Guard guard(true);
                hw = gf.write(ws->workAppGbfHdr, 20U);
            }
            gOk = (hw == 20U);
            size_t off = 0U;
            while (gOk && off < kCim12842079AppSize) {
                const size_t take = ((kCim12842079AppSize - off) > FLASHER_SD_READ_CHUNK)
                                        ? FLASHER_SD_READ_CHUNK
                                        : (kCim12842079AppSize - off);
                size_t bw = 0U;
                {
                    Spi2Guard guard(true);
                    bw = gf.write(ws->workApp + off, take);
                }
                if (bw != take) { gOk = false; break; }
                off += bw;
                yield();
            }
            {
                Spi2Guard guard(true);
                gf.flush();
                gf.close();
            }
        }
        if (!gOk) {
            strncpy(ws->detail, "SD WRITE FAILED: 12842079AA_SCL_DEL.gbf", sizeof(ws->detail) - 1U);
            showToast("SD WRITE FAILED (.GBF)", 2400UL);
            return false;
        }
    }

    // 5. Build & pre-validate schema-1 HCS12_GBF_STREAM manifest.json (matches FlashPackageManager 100%)
    char ldrSha[65]{}, appSha[65]{};
    char ldrGbfHex[42]{}, appGbfHex[42]{};
    sduiSha256Hex(ws->loaderBuf, ws->loaderLen, ldrSha);
    sduiSha256Hex(ws->workApp, kCim12842079AppSize, appSha);
    sduiBytesToUpperHex(ws->loaderGbfHdr, 20U, ldrGbfHex, sizeof(ldrGbfHex));
    sduiBytesToUpperHex(ws->workAppGbfHdr, 20U, appGbfHex, sizeof(appGbfHex));
    uint32_t gbfCrc32 = flasherCrc32Update(0U, ws->workAppGbfHdr, 20U);
    gbfCrc32 = flasherCrc32Update(gbfCrc32, ws->workApp, kCim12842079AppSize);

    const int mLen = snprintf(
        ws->manifestBuf, sizeof(ws->manifestBuf),
        "{\n"
        "  \"schema\": 1,\n"
        "  \"id\": \"cim_12842079aa_scl_del\",\n"
        "  \"title\": \"CIM 12842079AA - SCL Delete\",\n"
        "  \"module\": \"CIM\",\n"
        "  \"part_number\": \"12842079AA\",\n"
        "  \"version\": \"1.0\",\n"
        "  \"description\": \"Permanently disables Steering Column Lock (SCL) lock/unlock checks (0x0E0578 & 0x0E0A02) with recalculated M16C 3-bank MCRF4XX CRCs. Keeps key auth, stalks & CAN gateway stock.\",\n"
        "  \"warning\": \"Remove or retract physical SCL bolt before driving. Keep battery > 12.2V during flash.\",\n"
        "  \"program_supported\": true,\n"
        "  \"preview_only\": false,\n"
        "  \"custom\": true,\n"
        "  \"compatible_hw\": [\"12761345\"],\n"
        "  \"transport\": {\n"
        "    \"bus\": \"P-BUS\",\n"
        "    \"bitrate\": 500000,\n"
        "    \"prog_bitrate\": 500000,\n"
        "    \"tx_id\": \"0x245\",\n"
        "    \"rx_id\": \"0x645\",\n"
        "    \"func_id\": \"0x101\",\n"
        "    \"disable_peers\": true,\n"
        "    \"tester_present_ms\": 2000\n"
        "  },\n"
        "  \"security\": {\n"
        "    \"algo\": \"0x0365\",\n"
        "    \"sec_algo\": \"0x0365\",\n"
        "    \"algo_id\": \"0x0365\",\n"
        "    \"level\": \"0x01\",\n"
        "    \"order\": \"POST_A5\"\n"
        "  },\n"
        "  \"protocol\": {\n"
        "    \"type\": \"HCS12_GBF_STREAM\",\n"
        "    \"enter_prog_sub\": \"0x03\",\n"
        "    \"chunk_size\": 256,\n"
        "    \"erase_timeout_ms\": 15000,\n"
        "    \"functional_a5\": true\n"
        "  },\n"
        "  \"patch_signatures\": [\n"
        "    {\n"
        "      \"name\": \"SCL_UNLOCK_0E0578\",\n"
        "      \"addr\": \"0x0E0578\",\n"
        "      \"expected\": \"EC68D80280006A0F97FD12\",\n"
        "      \"patched\": \"97FD1212B7170DC401B3F3\"\n"
        "    },\n"
        "    {\n"
        "      \"name\": \"SCL_LOCK_0E0A02\",\n"
        "      \"addr\": \"0x0E0A02\",\n"
        "      \"expected\": \"EC68D80280006A\",\n"
        "      \"patched\": \"B7170DC401B3F3\"\n"
        "    }\n"
        "  ],\n"
        "  \"segments\": [\n"
        "    {\n"
        "      \"order\": 1,\n"
        "      \"role\": \"driver\",\n"
        "      \"stage\": \"ram_driver\",\n"
        "      \"module_id\": 2,\n"
        "      \"region\": 0,\n"
        "      \"path\": \"loader.bin\",\n"
        "      \"addr\": \"0x0C0000\",\n"
        "      \"size\": %u,\n"
        "      \"crc32\": \"0x%08lX\",\n"
        "      \"sha256\": \"%s\",\n"
        "      \"pn\": \"12789509\",\n"
        "      \"gbf_header\": \"%s\",\n"
        "      \"xfer_base\": \"0x0C0000\",\n"
        "      \"rd34_size\": \"0x000363\",\n"
        "      \"rd34_size_bytes\": 4,\n"
        "      \"td36_sub\": \"0x80\"\n"
        "    },\n"
        "    {\n"
        "      \"order\": 2,\n"
        "      \"role\": \"app\",\n"
        "      \"stage\": \"flash_app\",\n"
        "      \"module_id\": 1,\n"
        "      \"region\": 0,\n"
        "      \"path\": \"app.bin\",\n"
        "      \"addr\": \"0x0D0000\",\n"
        "      \"size\": %u,\n"
        "      \"crc32\": \"0x%08lX\",\n"
        "      \"sha256\": \"%s\",\n"
        "      \"pn\": \"12842079AA\",\n"
        "      \"internal_crc\": \"CIM_3BANK_MCRF4XX\",\n"
        "      \"bank_crcs\": [\"0x%04X\", \"0x%04X\", \"0x%04X\"],\n"
        "      \"source\": {\n"
        "        \"file\": \"12842079AA_SCL_DEL.gbf\",\n"
        "        \"container\": \"GBF\",\n"
        "        \"crc32\": \"0x%08lX\",\n"
        "        \"gbf_module_id\": 1,\n"
        "        \"gbf_checksum\": \"0x%04X\"\n"
        "      },\n"
        "      \"gbf_header\": \"%s\",\n"
        "      \"xfer_base\": \"0x0D0000\",\n"
        "      \"rd34_size\": \"0x02BE00\",\n"
        "      \"rd34_size_bytes\": 4,\n"
        "      \"td36_sub\": \"0x80\"\n"
        "    }\n"
        "  ]\n"
        "}\n",
        static_cast<unsigned>(ws->loaderLen),
        static_cast<unsigned long>(ws->loaderCrc32),
        ldrSha,
        ldrGbfHex,
        static_cast<unsigned>(kCim12842079AppSize),
        static_cast<unsigned long>(ws->workAppCrc32),
        appSha,
        static_cast<unsigned>(ws->workBankCrcs[0]),
        static_cast<unsigned>(ws->workBankCrcs[1]),
        static_cast<unsigned>(ws->workBankCrcs[2]),
        static_cast<unsigned long>(gbfCrc32),
        static_cast<unsigned>(ws->workGbfCsum),
        appGbfHex);

    if (mLen <= 0 || static_cast<size_t>(mLen) >= sizeof(ws->manifestBuf)) {
        showToast("MANIFEST FORMAT OVERFLOW", 2400UL);
        return false;
    }

    FlashManifest checkManifest{};
    String checkErr;
    if (!FlashPackageManager::parseManifest(ws->manifestBuf, static_cast<size_t>(mLen), checkManifest, checkErr)) {
        snprintf(ws->detail, sizeof(ws->detail), "MANIFEST ERR: %.46s", checkErr.c_str());
        showToast("MANIFEST VERIFY FAILED", 2400UL);
        return false;
    }

    if (!sduiWriteAndVerifySdFile("/FLASHER/CIM_12842079AA_SCL_DEL/manifest.json",
                                  reinterpret_cast<const uint8_t*>(ws->manifestBuf),
                                  static_cast<size_t>(mLen), ws->ioChunk)) {
        strncpy(ws->detail, "SD WRITE/VERIFY FAILED: manifest.json", sizeof(ws->detail) - 1U);
        showToast("SD WRITE FAILED (MANIFEST)", 2400UL);
        return false;
    }

    ws->outPkgExists     = true;
    ws->savedThisSession = true;
    ws->uiSeq++;
    strncpy(ws->headline, "SAVED: /FLASHER/CIM_12842079AA_SCL_DEL", sizeof(ws->headline) - 1U);
    snprintf(ws->detail, sizeof(ws->detail), "Banks %04X/%04X/%04X · CRC32 %08lX",
             ws->workBankCrcs[0], ws->workBankCrcs[1], ws->workBankCrcs[2],
             static_cast<unsigned long>(ws->workAppCrc32));
    showToast("SCL DELETE PACKAGE READY!", 2400UL);
    return true;
}

void sduiSecOnModeExit(uint8_t prevMode, uint8_t nextMode) {
    if (prevMode == SDUI_CIM_SCL_BUILDER && nextMode != SDUI_CIM_SCL_BUILDER) {
        sduiFreeCimSclWs();
    }
}

uint32_t sduiSecExtraUiHash() {
    return s_cimSclWs ? s_cimSclWs->uiSeq : 0UL;
}

// Navigation helper inside headerless CIM Adjustment (pushes onto g_ui.stack so
// both on-screen [ < BACK ] cards and physical < button pop cleanly).
void sduiCimPushView(uint8_t nextView, ScreenId targetScr = SCR_SAAB_DIAG_CFG3B) {
    s_sdui.secArmAction = 0U;
    s_sdui.secArmUntil  = 0U;
    if (g_ui.depth < 8U) {
        s_sdui.secModeAtDepth[g_ui.depth - 1U] = s_sdui.secWizMode;
        s_sdui.secModeAtDepth[g_ui.depth]      = nextView;
    }
    s_sdui.secWizMode = nextView;
    pushScreen(targetScr);
    curFrame().selectedIdx = 0;
    curFrame().scrollPx    = 0.0f;
}

void sduiCimPopView() {
    s_sdui.secArmAction = 0U;
    s_sdui.secArmUntil  = 0U;
    if (g_ui.depth > 1U) {
        popScreen();
    } else if (s_sdui.secWizMode != SDUI_CIM_HOME) {
        const uint8_t prev = s_sdui.secWizMode;
        s_sdui.secWizMode  = SDUI_CIM_HOME;
        s_sdui.secModeAtDepth[0] = SDUI_CIM_HOME;
        sduiSecOnModeExit(prev, SDUI_CIM_HOME);
        curFrame().selectedIdx = 0;
        curFrame().scrollPx    = 0.0f;
        markDirtyAll();
    }
}

void sduiCimDirectExitToApps() {
    icmHandoffPrepareVisual(g_ux.transStyle, g_ui.manualBrt, g_ui.pal.primary);
    if (s_shellExitHandler) {
        s_shellExitHandler();   // saabDiagExitSession + Flash-Safe release + icmPrepareUart1ForAppRestart + esp_restart
    }
    icmExitStandaloneToIcm67();
}

void sduiDrawBackOrExitRow(StripCanvas& c, int ry, int rowW, int rowH, bool sel, bool isExit,
                           int clipTop, int clipBot) {
    const UiThemePalette& p = g_ui.pal;
    const uint32_t matteBg  = uiBlendRgb(0x0E1318UL, p.panel, 86U);
    const uint32_t accent   = isExit ? COL_AMBER : p.primary;
    uiDrawIcmCardRow(c, 8, ry + 2, rowW, rowH - 4, p, g_ux.borderStyle, sel,
                     isExit ? "[ EXIT ]" : "[ < BACK ]",
                     isExit ? "Return to APPS menu" : "Return to previous menu",
                     &g_font24, &fonts::Font2,
                     isExit ? "APPS" : "BACK",
                     isExit ? 0x221706UL : matteBg,
                     accent, accent,
                     false, accent, clipTop, clipBot);
}

// =============================================================================
// Title / Geometry / Row Counts
// =============================================================================
const char* sduiSecTitle(ScreenId scr) {
    if (sduiIsCimAdjustMode(s_sdui.secWizMode)) {
        return "CIM ADJUSTMENT";
    }
    (void)scr;
    return saabDiagUiShellHeaderTitle();
}

int sduiSecListTop(ScreenId scr) {
    switch (s_sdui.secWizMode) {
        case SDUI_CIM_HOME:        return UI_CONTENT_TOP + 2;  // 17 (headerless full-height home cards!)
        case SDUI_CIM_MARRIAGE:    return UI_CONTENT_TOP + 48; // 63 (under 44 px status card @ y=16..60)
        case SDUI_CIM_VIN_SYNC:    return UI_CONTENT_TOP + 40; // 55 (under 36 px VIN summary @ y=16..52)
        case SDUI_CIM_BUS_MODS:    return UI_CONTENT_TOP + 40; // 55 (under 36 px mask summary @ y=16..52)
        case SDUI_CIM_KEYS:        return UI_CONTENT_TOP + 52; // 67 (under 48 px key/prompt card @ y=16..64)
        case SDUI_CIM_PIN_EDIT:    return UI_CONTENT_TOP + 48; // 63 (under 44 px PIN card @ y=16..60)
        case SDUI_CIM_SCL_BUILDER: return UI_CONTENT_TOP + 62; // 77 (under 58 px ROM/CRC card @ y=16..74)
        case SDUI_CIM_SAS_BACKUP:  return UI_CONTENT_TOP + 52; // 67 (under 48 px SAS/Backup card @ y=16..64)
        case SDUI_CIM_EEP_INSPECT: return UI_CONTENT_TOP + 64; // 79 (under 60 px CIM NVM header @ y=16..76)
        default: break;
    }
    (void)scr;
    return UI_SUB_BODY_TOP + 4;
}

int sduiSecRowHeight(ScreenId scr) {
    (void)scr;
    if (s_sdui.secWizMode == SDUI_CIM_HOME) return 58;
    return 50;
}

int sduiSecItemCount(ScreenId scr, const SaabDiagUiCache* c) {
    if (!c) return 0;
    switch (s_sdui.secWizMode) {
        case SDUI_CIM_HOME:
            return 5; // 4 plain-English workflow cards + bottom [ EXIT ]
        case SDUI_CIM_MARRIAGE:
            return 11; // [ < BACK ] + 8 workflows/switches + Tech Hex toggle + [ < BACK ]
        case SDUI_CIM_VIN_SYNC:
            return 4 + static_cast<int>(saabDiagVinSyncTargetCount()) + 1;
        case SDUI_CIM_BUS_MODS:
            return 3 + 24 + 1; // [ < BACK ], Read, Save, 24 modules, [ < BACK ]
        case SDUI_CIM_KEYS:
            return 16; // [ < BACK ], Read, PIN, 4 wizard steps, Sync T8, Erase, 5 slots, Tech Hex, [ < BACK ]
        case SDUI_CIM_PIN_EDIT:
            return 7;  // [ < BACK ], 4 byte steppers, Verify PIN, [ < BACK ]
        case SDUI_CIM_SCL_BUILDER:
            return s_sdui.secShowTechHex ? 11 : 8;
        case SDUI_CIM_SAS_BACKUP:
            return 4 + static_cast<int>(c->sec.eepFileCount) + 1;
        case SDUI_CIM_EEP_INSPECT:
            return 24; // [ < BACK ] + 22 decoded CIM NVM items + [ < BACK ]
        default:
            break;
    }
    (void)scr;
    return 0;
}

void sduiSecArm(uint8_t actionId, const char* toastMsg) {
    s_sdui.secArmAction = actionId;
    s_sdui.secArmUntil  = millis() + 3200UL;
    showToast(toastMsg, 2600UL);
    markDirtyBody();
    if (!isHeaderlessShellScreen(curFrame().screen)) markDirtyFooter();
}

bool sduiSecIsArmed(uint8_t actionId, uint32_t nowMs) {
    return (s_sdui.secArmAction == actionId) &&
           (s_sdui.secArmUntil != 0U) &&
           (static_cast<int32_t>(nowMs - s_sdui.secArmUntil) < 0);
}

// =============================================================================
// Shared CIM NVM Inspector Renderer (supports both Headerless CIM Adjustment
// Headerless CIM Adjustment UI
// =============================================================================
void sduiDrawCimBackupInspector(StripCanvas& c, const SaabDiagUiCache& d, int topCardY,
                             int listTop, int visH, int rowH, int scrollY, int rowW,
                             uint32_t matteBg, uint32_t nowMs, bool headerlessMode) {
    const UiThemePalette& p = g_ui.pal;
    const SaabDiagSecurityView& s = d.sec;
    const int hdrH = headerlessMode ? 60 : 66;
    if (c.intersectsY(topCardY, hdrH + 2)) {
        const bool allOk = (s.eepValidCrcs24 == 24U);
        uiDrawIcmRecessedPanel(c, 8, topCardY, ICM_LCD_WIDTH - 16, hdrH, p, nullptr,
                               allOk ? p.primary : COL_AMBER, 6);
        char l1[56], l2[68], badge[18];
        snprintf(l1, sizeof(l1), "%s [%s%s]",
                 s.loadedEepName,
                 s.eepXorMasked ? "XOR-32" : "PLAIN",
                 s.eepWordSwapped ? "+SWAP" : "");
        snprintf(l2, sizeof(l2), "VIN:%s  Keys:%u/5  PIN:%02X%02X%02X%02X",
                 s.eepVin, s.eepKeyCount,
                 s.eepPin4[0], s.eepPin4[1], s.eepPin4[2], s.eepPin4[3]);
        snprintf(badge, sizeof(badge), "%u/24 CRC", s.eepValidCrcs24);
        c.setClipRect(14, topCardY + 4, 344, 22);
        c.setTextDatum(ML_DATUM);
        c.setTextColor(p.bright);
        c.drawString(l1, 14, topCardY + 14, &g_font24);
        c.clearClipRect();
        uiDrawIcmPillBadge(c, ICM_LCD_WIDTH - 96, topCardY + 5, 82, 20, badge,
                           allOk ? uiBlendRgb(0x0E141AUL, p.primary, 40U) : 0x221706UL,
                           allOk ? p.primary : COL_AMBER, allOk ? p.primary : COL_AMBER, &fonts::Font2, 4);
        c.setTextDatum(ML_DATUM);
        c.setTextColor(p.primary);
        c.drawString(l2, 14, topCardY + 34, &fonts::Font2);
        c.setClipRect(14, topCardY + 45, ICM_LCD_WIDTH - 28, 14);
        c.setTextColor(uiSubtleTextCol(p));
        c.drawString(s.lastVirginSavedPath[0] ? s.lastVirginSavedPath : d.status.statusText,
                     14, topCardY + 52, &fonts::Font0);
        c.clearClipRect();
    }

    const int totalRows = headerlessMode ? 24 : 22;
    if (c.intersectsY(listTop, visH)) {
        c.setClipRect(0, listTop, ICM_LCD_WIDTH, visH);
        for (int row = 0; row < totalRows; ++row) {
            const int ry = listTop + row * rowH - scrollY;
            if ((ry + rowH) <= listTop || ry >= (listTop + visH)) continue;
            if (!c.intersectsY(ry, rowH)) continue;
            const bool sel = (row == curFrame().selectedIdx);

            if (headerlessMode && (row == 0 || row == (totalRows - 1))) {
                sduiDrawBackOrExitRow(c, ry, rowW, rowH, sel, false, listTop, listTop + visH);
                continue;
            }
            const int i = headerlessMode ? (row - 1) : row;
            char t[44], sub[56], bdTxt[18];
            uint32_t bdC = p.primary;
            if (i == 0) {
                snprintf(t, sizeof(t), "Security PIN (4-Byte Code)");
                snprintf(sub, sizeof(sub), "ASCII: %c%c%c%c  |  Block 02",
                         (s.eepPin4[0] >= 32 && s.eepPin4[0] < 127) ? s.eepPin4[0] : '.',
                         (s.eepPin4[1] >= 32 && s.eepPin4[1] < 127) ? s.eepPin4[1] : '.',
                         (s.eepPin4[2] >= 32 && s.eepPin4[2] < 127) ? s.eepPin4[2] : '.',
                         (s.eepPin4[3] >= 32 && s.eepPin4[3] < 127) ? s.eepPin4[3] : '.');
                snprintf(bdTxt, sizeof(bdTxt), "%02X%02X%02X%02X", s.eepPin4[0], s.eepPin4[1], s.eepPin4[2], s.eepPin4[3]);
            } else if (i < 6) {
                const int kIdx = i - 1;
                const uint8_t* k = s.eepKeyIds[kIdx];
                snprintf(t, sizeof(t), "Transponder Key Slot %d", kIdx + 1);
                snprintf(sub, sizeof(sub), "Stored Hitag2 PCF7946 ID");
                snprintf(bdTxt, sizeof(bdTxt), "%02X%02X%02X%02X", k[0], k[1], k[2], k[3]);
            } else {
                const SaabDiagCimNvmBlockView& b = s.blocks[i - 6];
                const bool clr = b.clearedOnVirgin && !(b.blockId == 0x0D && s_sdui.secOptKeepScl);
                snprintf(t, sizeof(t), "Block %02X  %s", b.blockId, b.label);
                snprintf(sub, sizeof(sub), "Len %u B  |  %s",
                         b.len, b.dualCopy ? "Dual Redundant Copy" : (clr ? "Single Copy" : "Factory Cal"));
                const bool ok = b.crc1Ok && (!b.dualCopy || b.crc2Ok);
                snprintf(bdTxt, sizeof(bdTxt), ok ? "CRC OK" : (b.crc1Ok || b.crc2Ok ? "1/2 OK" : "CRC ERR"));
                bdC = ok ? p.primary : (b.crc1Ok || b.crc2Ok ? COL_AMBER : COL_RED);
            }
            uiDrawIcmCardRow(c, 8, ry + 2, rowW, rowH - 4, p, g_ux.borderStyle, sel,
                             t, sub, sduiRowTitleFont(c, t, 300), &fonts::Font2, bdTxt, matteBg, bdC, bdC,
                             false, 0U, listTop, listTop + visH);
        }
        c.clearClipRect();
        sduiDrawScrollbar(c, listTop, visH, totalRows * rowH, curFrame().scrollPx);
    }

    if (!headerlessMode) {
        const bool armed = sduiSecIsArmed(30U, nowMs);
        sduiDrawFooterButtons(c, "Back to List", UI_ACT_STYLE_NEUTRAL, false,
                              armed ? "Confirm Default" : (s.eepXorMasked ? "Save ChipDef" : "Save Virgin"),
                              armed ? UI_ACT_STYLE_DANGER : UI_ACT_STYLE_SUCCESS, armed);
    }
}

// =============================================================================
// Headerless CIM Adjustment UI
// =============================================================================
void sduiDrawTopStatusBanner(StripCanvas& c, int y, int h, const char* line1, const char* line2,
                             uint32_t borderCol, const char* optPill = nullptr, uint32_t pillCol = 0U) {
    if (!c.intersectsY(y, h + 2)) return;
    const UiThemePalette& p = g_ui.pal;
    uiDrawIcmRecessedPanel(c, 8, y, ICM_LCD_WIDTH - 16, h, p, nullptr, borderCol, 6);
    c.fillRoundRect(11, y + 5, 3, h - 10, 1, borderCol);

    int maxL1W = ICM_LCD_WIDTH - 34;
    if (optPill && optPill[0]) {
        const uint32_t pc = pillCol ? pillCol : borderCol;
        const int pw = min(118, static_cast<int>(c.textWidth(optPill, &fonts::Font2)) + 14);
        uiDrawIcmPillBadge(c, ICM_LCD_WIDTH - 14 - pw, y + 5, pw, 18, optPill,
                           uiRecessedWellCol(p), pc, pc, &fonts::Font2, 4);
        maxL1W = (ICM_LCD_WIDTH - 14 - pw) - 22;
    }

    if (line1 && line1[0]) {
        c.setClipRect(18, y + 2, maxL1W, (line2 && line2[0]) ? (h / 2) : (h - 4));
        c.setTextDatum(ML_DATUM);
        c.setTextColor(p.bright);
        c.drawString(line1, 18, (line2 && line2[0]) ? (y + 13) : (y + h / 2), &fonts::Font2);
        c.clearClipRect();
    }
    if (line2 && line2[0]) {
        c.setClipRect(18, y + h / 2 - 1, ICM_LCD_WIDTH - 32, h - (h / 2));
        c.setTextDatum(ML_DATUM);
        c.setTextColor(p.primary);
        c.drawString(line2, 18, y + h - 12, &fonts::Font2);
        c.clearClipRect();
    }
}

void sduiDrawSecSub(StripCanvas& c, ScreenId scr, const SaabDiagUiCache& d, const VehicleStateSnapshot& st, uint32_t nowMs) {
    (void)st;
    const UiThemePalette& p = g_ui.pal;
    const SaabDiagSecurityView& s = d.sec;
    const int listTop = sduiSecListTop(scr);
    const int visH    = saabDiagUiListVisH(scr);
    const int rowH    = sduiSecRowHeight(scr);
    const int scrollY = static_cast<int>(lroundf(curFrame().scrollPx));
    const int rowW    = ICM_LCD_WIDTH - SCROLLBAR_W - 14;
    const uint32_t matteBg = uiBlendRgb(0x0E1318UL, p.panel, 80U);
    const bool showHex = s_sdui.secShowTechHex;

    // ---- CIM Adjustment Home (Headerless y = 15..319, 4 Cards + Bottom [ EXIT ]) ----
    if (s_sdui.secWizMode == SDUI_CIM_HOME) {
        char keyBadge[16];
        if (s.keysValid) {
            snprintf(keyBadge, sizeof(keyBadge), "%u/5 KEYS", static_cast<unsigned>(s.keyCount));
        } else {
            strcpy(keyBadge, "OPEN >");
        }
        const char* titles[4] = {
            "1. Module Marriage & Divorce",
            "2. Keys & Remotes",
            "3. CIM Firmware Mod (SCL Delete)",
            "4. Steering Zero & CIM Backup"
        };
        const char* subs[4] = {
            "Pair ECM/CIM, sync VIN, add/remove modules & divorce",
            "Live key count, PIN check, add keys/remotes & sync T8",
            "Build flashable SCL-Delete ROM package on MicroSD",
            "0 deg Steering Angle Sensor cal & /CIM_EEPROM/ backup"
        };
        const char* badges[4] = {
            "OPEN >",
            keyBadge,
            "PATCHER >",
            "OPEN >"
        };

        if (c.intersectsY(listTop, visH)) {
            c.setClipRect(0, listTop, ICM_LCD_WIDTH, visH);
            for (int i = 0; i < 5; ++i) {
                const int ry = listTop + i * rowH - scrollY;
                if ((ry + rowH) <= listTop || ry >= (listTop + visH)) continue;
                if (!c.intersectsY(ry, rowH)) continue;
                const bool sel = (i == curFrame().selectedIdx);
                if (i == 4) {
                    sduiDrawBackOrExitRow(c, ry, rowW, rowH, sel, true, listTop, listTop + visH);
                } else {
                    const uint32_t bdC = (i == 2) ? COL_AMBER : p.primary;
                    uiDrawIcmCardRow(c, 8, ry + 2, rowW, rowH - 4, p, g_ux.borderStyle, sel,
                                     titles[i], subs[i],
                                     sduiRowTitleFont(c, titles[i], 316), &fonts::Font2,
                                     badges[i],
                                     (i == 2) ? 0x221706UL : matteBg,
                                     bdC, bdC,
                                     true, (i == 2) ? COL_AMBER : 0U,
                                     listTop, listTop + visH);
                }
            }
            c.clearClipRect();
            sduiDrawScrollbar(c, listTop, visH, 5 * rowH, curFrame().scrollPx);
        }
        return;
    }

    // ---- Card 1: 1. Module Marriage & Divorce -------------------------------
    if (s_sdui.secWizMode == SDUI_CIM_MARRIAGE) {
        char l1[76], l2[76];
        if (s.immoProbed) {
            snprintf(l1, sizeof(l1), "%s  |  CIM VIN: %s",
                     s.cimIsVirgin ? "Virgin / Released CIM" : "CIM Paired (Has Keys)",
                     s.cimVin[0] ? s.cimVin : "?");
        } else {
            snprintf(l1, sizeof(l1), "Chassis VIN: %s",
                     s.chassisVin[0] ? s.chassisVin : (d.status.detectedVin[0] ? d.status.detectedVin : "Tap Check Status"));
        }
        const char* latestLog = s.inCarReleaseStatus[0] ? s.inCarReleaseStatus
                              : (s.immoStepLog[3][0] ? s.immoStepLog[3] : d.status.statusText);
        snprintf(l2, sizeof(l2), "%s", latestLog[0] ? latestLog : "Turn ignition ON (engine OFF) before pairing");
        sduiDrawTopStatusBanner(c, UI_CONTENT_TOP + 1, 44, l1, l2,
                                d.status.busy ? COL_AMBER : p.primary,
                                d.status.busy ? "WORKING" : "MARRIAGE",
                                d.status.busy ? COL_AMBER : p.primary);

        const int cnt = sduiSecItemCount(scr, &d);
        if (c.intersectsY(listTop, visH)) {
            c.setClipRect(0, listTop, ICM_LCD_WIDTH, visH);
            for (int i = 0; i < cnt; ++i) {
                const int ry = listTop + i * rowH - scrollY;
                if ((ry + rowH) <= listTop || ry >= (listTop + visH)) continue;
                if (!c.intersectsY(ry, rowH)) continue;
                const bool sel = (i == curFrame().selectedIdx);

                if (i == 0 || i == (cnt - 1)) {
                    sduiDrawBackOrExitRow(c, ry, rowW, rowH, sel, false, listTop, listTop + visH);
                    continue;
                }
                if (i == 8) {
                    uiDrawIcmCardRow(c, 8, ry + 2, rowW, rowH - 4, p, g_ux.borderStyle, sel,
                                     "Keep Factory SCL Paired on Divorce",
                                     "Leave physical column lock married during CIM divorce",
                                     &g_font24, &fonts::Font2,
                                     s_sdui.secOptKeepScl ? "ON" : "OFF",
                                     0U, 0U, 0U, false, 0U, listTop, listTop + visH);
                    continue;
                }
                if (i == 9) {
                    uiDrawIcmCardRow(c, 8, ry + 2, rowW, rowH - 4, p, g_ux.borderStyle, sel,
                                     "Show Technical Hex Details",
                                     "Reveal GMLAN DIDs & service codes",
                                     &g_font24, &fonts::Font2,
                                     showHex ? "ON" : "OFF",
                                     0U, 0U, 0U, false, 0U, listTop, listTop + visH);
                    continue;
                }

                const char* title = "";
                const char* sub   = "";
                const char* badge = "RUN";
                uint32_t bdC      = p.primary;
                bool hasArrow     = false;

                if (i == 1) {
                    title = "Check CIM & Engine Status";
                    sub   = showHex ? "Reads CIM $1A 90/44 & T8 ECM 0x7E0 pairing state"
                                    : "Checks whether CIM & Engine ECU are paired";
                    badge = "CHECK";
                } else if (i == 2) {
                    const bool armed = sduiSecIsArmed(11U, nowMs);
                    title = "Pair Replacement Engine ECU (Add ECM)";
                    sub   = showHex ? "0x7E0 $27/$3B90/$AE60 -> CIM $3B61/$66"
                                    : "Marries a replacement Trionic 8 ECM to your CIM";
                    badge = armed ? "TAP CONFIRM" : "ADD ECM";
                    bdC   = armed ? COL_RED : COL_AMBER;
                } else if (i == 3) {
                    const bool armed = sduiSecIsArmed(12U, nowMs);
                    title = "Pair Replacement CIM (Add CIM)";
                    sub   = showHex ? "$3B90 + $3B4A..4C + $3B6C/$63/$66 key rescue"
                                    : "Marries a virgin/released CIM & rescues keys from ECM";
                    badge = armed ? "TAP CONFIRM" : "ADD CIM";
                    bdC   = armed ? COL_RED : COL_AMBER;
                } else if (i == 4) {
                    title    = "Sync Chassis VIN Across Modules";
                    sub      = showHex ? "Writes 17-byte VIN ($3B 90) to selected ECUs"
                                       : "Updates replaced body, audio or cluster modules with VIN";
                    badge    = "OPEN >";
                    hasArrow = true;
                } else if (i == 5) {
                    title    = "Configured Bus Modules (Add / Remove)";
                    sub      = showHex ? "Edit CIM DIDs $1A/$3B 4A, 4B & 4C bitmasks"
                                       : "Toggle which modules are installed in this car";
                    badge    = "OPEN >";
                    hasArrow = true;
                } else if (i == 6) {
                    const bool armed = sduiSecIsArmed(14U, nowMs);
                    title = "Pair Stock Column Lock (Factory SCL)";
                    sub   = showHex ? "$AE EC/EE 01 · Working physical SCL (Card 3 = Delete)"
                                    : "For working physical SCL only — Card 3 deletes SCL";
                    badge = armed ? "TAP CONFIRM" : "PAIR SCL";
                    bdC   = armed ? COL_RED : p.primary;
                } else if (i == 7) {
                    const bool armed = sduiSecIsArmed(31U, nowMs);
                    title = "In-Car CIM Divorce / Release";
                    sub   = showHex ? "Auto 512B $23 SD backup -> $3B 60/62/42/6D release"
                                    : "Backs up CIM to MicroSD first, then divorces CIM";
                    badge = armed ? "TAP CONFIRM" : "DIVORCE";
                    bdC   = armed ? COL_RED : COL_AMBER;
                }

                uiDrawIcmCardRow(c, 8, ry + 2, rowW, rowH - 4, p, g_ux.borderStyle, sel,
                                 title, sub, sduiRowTitleFont(c, title, 304), &fonts::Font2,
                                 badge, (bdC == COL_RED) ? 0x260A0CUL : matteBg, bdC, bdC,
                                 hasArrow, 0U, listTop, listTop + visH);
            }
            c.clearClipRect();
            sduiDrawScrollbar(c, listTop, visH, cnt * rowH, curFrame().scrollPx);
        }
        return;
    }

    // ---- Card 1A: Sync Chassis VIN Across Modules ---------------------------
    if (s_sdui.secWizMode == SDUI_CIM_VIN_SYNC) {
        const int tCnt = static_cast<int>(saabDiagVinSyncTargetCount());
        uint8_t selCnt = 0U;
        for (int k = 0; k < tCnt; ++k) {
            if ((s_sdui.secVinSelMask & (1UL << k)) != 0UL) selCnt++;
        }
        char hdr1[76];
        snprintf(hdr1, sizeof(hdr1), "Car VIN: %s  |  %s",
                 s.chassisVin[0] ? s.chassisVin : "Tap Scan Online Modules",
                 s.lastVinSyncSummary[0] ? s.lastVinSyncSummary : d.status.statusText);
        char pill[16];
        snprintf(pill, sizeof(pill), "%u SELECTED", static_cast<unsigned>(selCnt));
        sduiDrawTopStatusBanner(c, UI_CONTENT_TOP + 1, 36, hdr1, nullptr,
                                d.status.busy ? COL_AMBER : p.primary, pill, p.primary);

        const int cnt = sduiSecItemCount(scr, &d);
        if (c.intersectsY(listTop, visH)) {
            c.setClipRect(0, listTop, ICM_LCD_WIDTH, visH);
            for (int i = 0; i < cnt; ++i) {
                const int ry = listTop + i * rowH - scrollY;
                if ((ry + rowH) <= listTop || ry >= (listTop + visH)) continue;
                if (!c.intersectsY(ry, rowH)) continue;
                const bool sel = (i == curFrame().selectedIdx);

                if (i == 0 || i == (cnt - 1)) {
                    sduiDrawBackOrExitRow(c, ry, rowW, rowH, sel, false, listTop, listTop + visH);
                } else if (i == 1) {
                    uiDrawIcmCardRow(c, 8, ry + 2, rowW, rowH - 4, p, g_ux.borderStyle, sel,
                                     "Scan Online Modules",
                                     "Checks all modules on P-Bus & I-Bus for VIN mismatches",
                                     &g_font24, &fonts::Font2, "SCAN",
                                     matteBg, p.primary, p.primary, false, 0U, listTop, listTop + visH);
                } else if (i == 2) {
                    const bool armed = sduiSecIsArmed(2U, nowMs);
                    char bTxt[18];
                    if (armed) strcpy(bTxt, "TAP CONFIRM");
                    else snprintf(bTxt, sizeof(bTxt), "SYNC (%u)", static_cast<unsigned>(selCnt));
                    const uint32_t bc = armed ? COL_RED : ((selCnt > 0U) ? COL_EMERALD : COL_AMBER);
                    uiDrawIcmCardRow(c, 8, ry + 2, rowW, rowH - 4, p, g_ux.borderStyle, sel,
                                     "Write Car VIN to Checked Modules",
                                     showHex ? "Sends GMLAN $3B 90 VIN write to [X] modules"
                                             : "Syncs Chassis VIN into every [X] checked module",
                                     &g_font24, &fonts::Font2, bTxt,
                                     armed ? 0x260A0CUL : matteBg, bc, bc, false, 0U, listTop, listTop + visH);
                } else if (i == 3) {
                    uiDrawIcmCardRow(c, 8, ry + 2, rowW, rowH - 4, p, g_ux.borderStyle, sel,
                                     (selCnt > 0U) ? "Clear Module Selection" : "Select All Mismatched Modules",
                                     "Tap any module row below to toggle [X]",
                                     &g_font24, &fonts::Font2, (selCnt > 0U) ? "CLEAR" : "AUTO",
                                     matteBg, p.line, p.bright, false, 0U, listTop, listTop + visH);
                } else {
                    const int tIdx = i - 4;
                    SaabDiagVinSyncTargetInfo t{};
                    saabDiagGetVinSyncTarget(static_cast<size_t>(tIdx), t);
                    const bool checked = (s_sdui.secVinSelMask & (1UL << tIdx)) != 0UL;
                    const bool online  = (s.liveTargetOnline[tIdx] != 0U);
                    const uint8_t vst  = s.liveTargetVinState[tIdx];
                    char title[52], sub[56];
                    snprintf(title, sizeof(title), "[%c] %s  %s", checked ? 'X' : ' ', t.code, t.name);
                    if (showHex) {
                        snprintf(sub, sizeof(sub), "%s 0x%03X/0x%03X", saabDiagBusShortLabel(t.bus), t.reqId, t.respId);
                    } else {
                        snprintf(sub, sizeof(sub), "%s module",
                                 (t.bus == SaabDiag::BusType::PBUS_500K) ? "Powertrain / Chassis Bus" : "Body / Cabin Bus");
                    }
                    const char* bTxt = (vst == 1U) ? "VIN OK"
                                     : (vst == 2U) ? "MISMATCH"
                                     : (vst == 3U) ? "SYNC ERR"
                                     : (online ? "ONLINE" : "OFFLINE");
                    const uint32_t bCol = (vst == 3U) ? COL_RED
                                        : (vst == 2U || checked) ? COL_AMBER
                                        : (online ? p.primary : uiSubtleTextCol(p));
                    uiDrawIcmCardRow(c, 8, ry + 2, rowW, rowH - 4, p, g_ux.borderStyle, sel,
                                     title, sub, sduiRowTitleFont(c, title, 306), &fonts::Font2,
                                     bTxt,
                                     checked ? 0x221706UL : (online ? uiBlendRgb(0x0E141AUL, p.primary, 40U) : matteBg),
                                     checked ? COL_AMBER : (online ? p.primary : p.line),
                                     bCol, false, 0U, listTop, listTop + visH);
                }
            }
            c.clearClipRect();
            sduiDrawScrollbar(c, listTop, visH, cnt * rowH, curFrame().scrollPx);
        }
        return;
    }

    // ---- Card 1B: Configured Bus Modules (Add / Remove) ---------------------
    if (s_sdui.secWizMode == SDUI_CIM_BUS_MODS) {
        char hdr1[80];
        if (showHex) {
            snprintf(hdr1, sizeof(hdr1), "Masks 4A:%02X 4B:%02X 4C:%02X  |  %s",
                     s_sdui.secMaskDirty ? s_sdui.secEdit4A : s.edit4A,
                     s_sdui.secMaskDirty ? s_sdui.secEdit4B : s.edit4B,
                     s_sdui.secMaskDirty ? s_sdui.secEdit4C : s.edit4C,
                     d.status.statusText);
        } else {
            snprintf(hdr1, sizeof(hdr1), "%s",
                     s.masksValid ? (s_sdui.secMaskDirty ? "Unsaved module changes — tap Save Module List"
                                                         : "Tap a module to add or remove it from CIM")
                                  : "Tap Read Equipped Modules to load car config");
        }
        sduiDrawTopStatusBanner(c, UI_CONTENT_TOP + 1, 36, hdr1, nullptr,
                                s_sdui.secMaskDirty ? COL_AMBER : p.primary,
                                s_sdui.secMaskDirty ? "EDITED" : (s.masksValid ? "LOADED" : "READ"),
                                s_sdui.secMaskDirty ? COL_AMBER : p.primary);

        const int cnt = sduiSecItemCount(scr, &d);
        if (c.intersectsY(listTop, visH)) {
            c.setClipRect(0, listTop, ICM_LCD_WIDTH, visH);
            for (int i = 0; i < cnt; ++i) {
                const int ry = listTop + i * rowH - scrollY;
                if ((ry + rowH) <= listTop || ry >= (listTop + visH)) continue;
                if (!c.intersectsY(ry, rowH)) continue;
                const bool sel = (i == curFrame().selectedIdx);

                if (i == 0 || i == (cnt - 1)) {
                    sduiDrawBackOrExitRow(c, ry, rowW, rowH, sel, false, listTop, listTop + visH);
                } else if (i == 1) {
                    uiDrawIcmCardRow(c, 8, ry + 2, rowW, rowH - 4, p, g_ux.borderStyle, sel,
                                     "Read Equipped Modules from CIM",
                                     "Reads current CIM module list & checks online presence",
                                     &g_font24, &fonts::Font2, "READ",
                                     matteBg, p.primary, p.primary, false, 0U, listTop, listTop + visH);
                } else if (i == 2) {
                    const bool armed = sduiSecIsArmed(1U, nowMs);
                    const uint32_t bc = armed ? COL_RED : (s_sdui.secMaskDirty ? COL_EMERALD : p.primary);
                    uiDrawIcmCardRow(c, 8, ry + 2, rowW, rowH - 4, p, g_ux.borderStyle, sel,
                                     "Save Module List to CIM",
                                     showHex ? "Writes DIDs $3B 4A, 4B & 4C to CIM"
                                             : "Saves your added/removed module changes to the car",
                                     &g_font24, &fonts::Font2, armed ? "TAP CONFIRM" : "SAVE",
                                     armed ? 0x260A0CUL : matteBg, bc, bc, false, 0U, listTop, listTop + visH);
                } else {
                    const uint8_t idx    = static_cast<uint8_t>(i - 3);
                    const uint8_t didOff = idx / 8U;
                    const uint8_t bit    = idx & 7U;
                    const uint8_t orig   = (didOff == 0U) ? s.mask4A : ((didOff == 1U) ? s.mask4B : s.mask4C);
                    const uint8_t cur    = s_sdui.secMaskDirty
                        ? ((didOff == 0U) ? s_sdui.secEdit4A : ((didOff == 1U) ? s_sdui.secEdit4B : s_sdui.secEdit4C))
                        : ((didOff == 0U) ? s.edit4A : ((didOff == 1U) ? s.edit4B : s.edit4C));
                    const bool isSet   = ((cur >> bit) & 1U) != 0U;
                    const bool changed = (((orig ^ cur) >> bit) & 1U) != 0U;
                    const bool online  = (idx < SAAB_DIAG_MAX_VIN_SYNC) && (s.liveTargetOnline[idx] != 0U);

                    const char* plainState = isSet
                        ? (online ? "Configured & Online" : "Configured in CIM (Not responding)")
                        : (online ? "Detected on bus (Not configured)" : "Not configured in car");
                    const char* badgeTxt = changed
                        ? (isSet ? "+ADD *" : "-REM *")
                        : (isSet ? (online ? "EQUIPPED" : "MISSING") : (online ? "UNMARRIED" : "OFF"));
                    const uint32_t stCol = changed ? COL_AMBER
                        : (isSet ? (online ? p.primary : COL_RED)
                                 : (online ? COL_AMBER : uiSubtleTextCol(p)));
                    const uint32_t stBd  = changed ? COL_AMBER
                        : (isSet ? (online ? p.primary : COL_RED)
                                 : (online ? COL_AMBER : p.line));
                    const uint32_t stFill = (isSet && online) ? uiBlendRgb(0x0E141AUL, p.primary, 40U)
                        : ((isSet && !online) ? 0x260A0CUL : ((!isSet && online) ? 0x221706UL : matteBg));

                    char sub[64];
                    if (showHex) {
                        snprintf(sub, sizeof(sub), "%s  |  $%02X.%u", plainState, 0x4AU + didOff, bit);
                    } else {
                        snprintf(sub, sizeof(sub), "%s", plainState);
                    }
                    const char* lbl = sduiPlainBusModuleName(didOff, bit);
                    uiDrawIcmCardRow(c, 8, ry + 2, rowW, rowH - 4, p, g_ux.borderStyle, sel,
                                     lbl, sub, sduiRowTitleFont(c, lbl, 304), &fonts::Font2,
                                     badgeTxt, stFill, stBd, stCol, false, 0U, listTop, listTop + visH);
                }
            }
            c.clearClipRect();
            sduiDrawScrollbar(c, listTop, visH, cnt * rowH, curFrame().scrollPx);
        }
        return;
    }

    // ---- Card 2: 2. Keys & Remotes ------------------------------------------
    if (s_sdui.secWizMode == SDUI_CIM_KEYS) {
        const uint32_t bd = (s.keyStage == SD_KWIZ_ERROR) ? COL_RED
                          : (s.keyStage == SD_KWIZ_WAIT_REMOTE || s.keyStage == SD_KWIZ_WAIT_KEY_ON) ? COL_AMBER
                          : p.primary;
        char l1[72];
        if (showHex) {
            snprintf(l1, sizeof(l1), "Keys: %u/5  |  PIN: %02X %02X %02X %02X%s",
                     s.keyCount,
                     s_sdui.secPinDirty ? s_sdui.secPinBytes[0] : s.pinBytes[0],
                     s_sdui.secPinDirty ? s_sdui.secPinBytes[1] : s.pinBytes[1],
                     s_sdui.secPinDirty ? s_sdui.secPinBytes[2] : s.pinBytes[2],
                     s_sdui.secPinDirty ? s_sdui.secPinBytes[3] : s.pinBytes[3],
                     s.pinFromSas ? " (Vault)" : "");
        } else {
            snprintf(l1, sizeof(l1), "Programmed Keys: %u / 5   |   PIN: %s",
                     s.keyCount,
                     s.pinAuthed ? "Verified" : (s.pinFromSas ? "Auto-Loaded (Vault)" : "Tap PIN Row"));
        }
        const char* l2 = s.keyPrompt[0] ? s.keyPrompt : d.status.statusText;
        char kPill[16];
        snprintf(kPill, sizeof(kPill), "%u/5 KEYS", static_cast<unsigned>(s.keyCount));
        sduiDrawTopStatusBanner(c, UI_CONTENT_TOP + 1, 48, l1, l2, bd, kPill, bd);

        const int cnt = sduiSecItemCount(scr, &d);
        if (c.intersectsY(listTop, visH)) {
            c.setClipRect(0, listTop, ICM_LCD_WIDTH, visH);
            for (int i = 0; i < cnt; ++i) {
                const int ry = listTop + i * rowH - scrollY;
                if ((ry + rowH) <= listTop || ry >= (listTop + visH)) continue;
                if (!c.intersectsY(ry, rowH)) continue;
                const bool sel = (i == curFrame().selectedIdx);

                if (i == 0 || i == (cnt - 1)) {
                    sduiDrawBackOrExitRow(c, ry, rowW, rowH, sel, false, listTop, listTop + visH);
                    continue;
                }
                if (i == 14) {
                    uiDrawIcmCardRow(c, 8, ry + 2, rowW, rowH - 4, p, g_ux.borderStyle, sel,
                                     "Show Technical Hex Details",
                                     "Show transponder IDs & GMLAN command codes",
                                     &g_font24, &fonts::Font2,
                                     showHex ? "ON" : "OFF",
                                     0U, 0U, 0U, false, 0U, listTop, listTop + visH);
                    continue;
                }

                char t[48], sub[64], bdTxt[16];
                uint32_t bdC  = p.primary;
                bool hasArrow = false;

                if (i == 1) {
                    strcpy(t, "Read Live Key & Remote Count");
                    strcpy(sub, showHex ? "Reads CIM DIDs $1A 44 & $1A 45" : "Reads programmed keys & remotes from car");
                    strcpy(bdTxt, "READ");
                } else if (i == 2) {
                    strcpy(t, "Check / Enter Security PIN");
                    strcpy(sub, showHex ? "Edit & verify 4-byte PIN ($3B 60)" : "Verify 4-byte immobilizer security PIN");
                    strcpy(bdTxt, s.pinAuthed ? "VERIFIED" : "PIN >");
                    hasArrow = true;
                } else if (i == 3) {
                    strcpy(t, "Add Key / Sync Remote");
                    strcpy(sub, showHex ? "Step 1: Enter $AE 03 00/05 key-learn mode" : "Step 1: Start key-learn wizard with working key ON");
                    strcpy(bdTxt, "STEP 1");
                    bdC = (s.keyStage == SD_KWIZ_IDLE) ? COL_EMERALD : p.primary;
                } else if (i == 4) {
                    snprintf(t, sizeof(t), "Program Key #%u & Sync Remote",
                             static_cast<unsigned>(s.currentKeySlot ? s.currentKeySlot : 1U));
                    strcpy(sub, showHex ? "Step 2: $AE 03 11/12/17 + $3B 67 commit" : "Step 2: Learn inserted key, then press UNLOCK 1/sec");
                    strcpy(bdTxt, "STEP 2");
                    bdC = (s.keyStage == SD_KWIZ_WAIT_KEY_ON) ? COL_AMBER : p.primary;
                } else if (i == 5) {
                    strcpy(t, "Advance to Next Key Slot");
                    strcpy(sub, showHex ? "Step 3 (optional): $AE 03 13 next slot" : "Step 3 (optional): Prepare slot for another key");
                    strcpy(bdTxt, "NEXT");
                    bdC = (s.keyStage == SD_KWIZ_WAIT_REMOTE) ? COL_AMBER : p.primary;
                } else if (i == 6) {
                    strcpy(t, "Finish Wizard & Sync T8");
                    strcpy(sub, showHex ? "Step 4: $AE 03 14 exit + $3B 61 T8 sync" : "Step 4: Save learned keys & update Engine ECU");
                    strcpy(bdTxt, "FINISH");
                    bdC = (s.keyStage == SD_KWIZ_WAIT_REMOTE) ? COL_EMERALD : p.primary;
                } else if (i == 7) {
                    strcpy(t, "Sync Keys to T8 ECM");
                    strcpy(sub, showHex ? "Sends CIM $3B 61 transponder table sync" : "Copies current CIM key list to Trionic 8 Engine ECU");
                    strcpy(bdTxt, "SYNC T8");
                } else if (i == 8) {
                    const bool armed = sduiSecIsArmed(20U, nowMs);
                    strcpy(t, "Erase Lost Keys");
                    strcpy(sub, showHex ? "Sends $3B 42 reset — re-add remaining keys!" : "Clears all 5 slots so lost keys cannot start car");
                    strcpy(bdTxt, armed ? "TAP CONFIRM" : "ERASE");
                    bdC = COL_RED;
                } else {
                    const int slotIdx = i - 9; // 0..4
                    const uint8_t* k = s.keyIds[slotIdx];
                    const uint8_t* r = s.remoteSlots[slotIdx];
                    const bool empty = ((k[0] | k[1] | k[2] | k[3]) == 0U) ||
                                       (k[0] == 0xFF && k[1] == 0xFF && k[2] == 0xFF && k[3] == 0xFF);
                    snprintf(t, sizeof(t), "Key Slot %d", slotIdx + 1);
                    if (showHex) {
                        snprintf(sub, sizeof(sub), "ID:%02X%02X%02X%02X  REM:%02X%02X%02X%02X",
                                 k[0], k[1], k[2], k[3], r[0], r[1], r[2], r[3]);
                    } else {
                        const bool hasRem = ((r[0] | r[1] | r[2] | r[3]) != 0U) &&
                                            !(r[0] == 0xFF && r[1] == 0xFF && r[2] == 0xFF && r[3] == 0xFF);
                        snprintf(sub, sizeof(sub), empty ? "Open key slot"
                                                         : (hasRem ? "Key & remote paired" : "Transponder paired"));
                    }
                    strcpy(bdTxt, empty ? "EMPTY" : "ACTIVE");
                    if (empty) bdC = p.dim;
                }

                uiDrawIcmCardRow(c, 8, ry + 2, rowW, rowH - 4, p, g_ux.borderStyle, sel,
                                 t, sub, sduiRowTitleFont(c, t, 304), &fonts::Font2,
                                 bdTxt, (bdC == COL_RED) ? 0x260A0CUL : matteBg, bdC, bdC,
                                 hasArrow, 0U, listTop, listTop + visH);
            }
            c.clearClipRect();
            sduiDrawScrollbar(c, listTop, visH, cnt * rowH, curFrame().scrollPx);
        }
        return;
    }

    // ---- Card 2A: Check / Enter Security PIN --------------------------------
    if (s_sdui.secWizMode == SDUI_CIM_PIN_EDIT) {
        if (!s_sdui.secPinDirty) {
            memcpy(s_sdui.secPinBytes, s.pinBytes, 4U);
            s_sdui.secPinDirty = true;
        }
        char l1[64];
        snprintf(l1, sizeof(l1), "Security PIN: %02X %02X %02X %02X   (%c%c%c%c)",
                 s_sdui.secPinBytes[0], s_sdui.secPinBytes[1],
                 s_sdui.secPinBytes[2], s_sdui.secPinBytes[3],
                 (s_sdui.secPinBytes[0] >= 32 && s_sdui.secPinBytes[0] < 127) ? s_sdui.secPinBytes[0] : '.',
                 (s_sdui.secPinBytes[1] >= 32 && s_sdui.secPinBytes[1] < 127) ? s_sdui.secPinBytes[1] : '.',
                 (s_sdui.secPinBytes[2] >= 32 && s_sdui.secPinBytes[2] < 127) ? s_sdui.secPinBytes[2] : '.',
                 (s_sdui.secPinBytes[3] >= 32 && s_sdui.secPinBytes[3] < 127) ? s_sdui.secPinBytes[3] : '.');
        sduiDrawTopStatusBanner(c, UI_CONTENT_TOP + 1, 44, l1,
                                "Tap left half of a byte row for -1, right half for +1",
                                s.pinAuthed ? COL_EMERALD : p.primary,
                                s.pinAuthed ? "AUTH OK" : (s.pinFromSas ? "VAULT" : "EDIT"),
                                s.pinAuthed ? COL_EMERALD : p.primary);

        const int cnt = sduiSecItemCount(scr, &d);
        if (c.intersectsY(listTop, visH)) {
            c.setClipRect(0, listTop, ICM_LCD_WIDTH, visH);
            for (int i = 0; i < cnt; ++i) {
                const int ry = listTop + i * rowH - scrollY;
                if ((ry + rowH) <= listTop || ry >= (listTop + visH)) continue;
                if (!c.intersectsY(ry, rowH)) continue;
                const bool sel = (i == curFrame().selectedIdx);

                if (i == 0 || i == (cnt - 1)) {
                    sduiDrawBackOrExitRow(c, ry, rowW, rowH, sel, false, listTop, listTop + visH);
                } else if (i >= 1 && i <= 4) {
                    const int bIdx = i - 1;
                    char t[28], v[20];
                    snprintf(t, sizeof(t), "PIN Byte %d", bIdx + 1);
                    snprintf(v, sizeof(v), "-  0x%02X (%c)  +",
                             s_sdui.secPinBytes[bIdx],
                             (s_sdui.secPinBytes[bIdx] >= 32 && s_sdui.secPinBytes[bIdx] < 127)
                                 ? s_sdui.secPinBytes[bIdx] : '.');
                    uiDrawIcmCardRow(c, 8, ry + 2, rowW, rowH - 4, p, g_ux.borderStyle, sel,
                                     t, "Left side: -1   |   Right side: +1",
                                     &g_font24, &fonts::Font2, v,
                                     matteBg, p.primary, p.primary, false, 0U, listTop, listTop + visH);
                } else if (i == 5) {
                    uiDrawIcmCardRow(c, 8, ry + 2, rowW, rowH - 4, p, g_ux.borderStyle, sel,
                                     "Verify PIN with Vehicle CIM",
                                     showHex ? "Sends GMLAN $3B 60 PIN check" : "Checks whether CIM accepts this 4-byte PIN",
                                     &g_font24, &fonts::Font2, "VERIFY",
                                     matteBg, COL_EMERALD, COL_EMERALD, false, 0U, listTop, listTop + visH);
                }
            }
            c.clearClipRect();
            sduiDrawScrollbar(c, listTop, visH, cnt * rowH, curFrame().scrollPx);
        }
        return;
    }

    // ---- Card 3: 3. CIM Firmware Mod (SCL Delete Builder) -------------------
    if (s_sdui.secWizMode == SDUI_CIM_SCL_BUILDER) {
        const CimSclModWorkspace* ws = s_cimSclWs;
        const bool okSw = ws && ws->loaded && ws->supportedSw;
        const uint32_t banCol = !ws ? p.line
                              : (!ws->loaded ? COL_AMBER
                              : (!ws->supportedSw ? COL_RED
                              : (ws->savedThisSession ? COL_EMERALD : p.primary)));
        const char* l1 = ws ? ws->headline : "Loading CIM Firmware Patcher...";
        const char* l2 = ws ? ws->detail   : "Tap Rescan MicroSD /FLASHER/";
        const char* pill = !ws ? "WAIT"
                         : (!ws->loaded ? "NO PKG"
                         : (!ws->supportedSw ? "UNSUPPORTED"
                         : (ws->savedThisSession ? "PKG READY" : (ws->crcVerified ? "CRC OK" : "CHECK"))));

        if (c.intersectsY(UI_CONTENT_TOP + 1, 60)) {
            sduiDrawTopStatusBanner(c, UI_CONTENT_TOP + 1, 58, l1, l2, banCol, pill, banCol);
        }

        const int cnt = sduiSecItemCount(scr, &d);
        if (c.intersectsY(listTop, visH)) {
            c.setClipRect(0, listTop, ICM_LCD_WIDTH, visH);
            for (int i = 0; i < cnt; ++i) {
                const int ry = listTop + i * rowH - scrollY;
                if ((ry + rowH) <= listTop || ry >= (listTop + visH)) continue;
                if (!c.intersectsY(ry, rowH)) continue;
                const bool sel = (i == curFrame().selectedIdx);

                if (i == 0 || i == (cnt - 1)) {
                    sduiDrawBackOrExitRow(c, ry, rowW, rowH, sel, false, listTop, listTop + visH);
                    continue;
                }
                if (i == 1) {
                    uiDrawIcmCardRow(c, 8, ry + 2, rowW, rowH - 4, p, g_ux.borderStyle, sel,
                                     "Disable Steering Column Lock (SCL Delete)",
                                     okSw ? "Bypasses M16C column lock gate with zero SCL DTCs"
                                          : "Requires supported 12842079 CIM package on MicroSD",
                                     &g_font24, &fonts::Font2,
                                     (okSw && ws->sclDeleteOn) ? "ON" : "OFF",
                                     0U, 0U, 0U, false, 0U, listTop, listTop + visH);
                    continue;
                }
                if (i == 2) {
                    const bool canBuild = okSw && ws->sclDeleteOn && ws->hasLoader && ws->crcVerified;
                    const uint32_t bc = !canBuild ? p.dim : (ws->savedThisSession ? COL_EMERALD : COL_AMBER);
                    uiDrawIcmCardRow(c, 8, ry + 2, rowW, rowH - 4, p, g_ux.borderStyle, sel,
                                     "Build SCL Delete Package on MicroSD",
                                     "Writes /FLASHER/CIM_12842079AA_SCL_DEL (keeps stock intact)",
                                     &g_font24, &fonts::Font2,
                                     ws && ws->savedThisSession ? "REBUILD" : "BUILD",
                                     canBuild ? 0x221706UL : matteBg, bc, bc,
                                     false, 0U, listTop, listTop + visH);
                    continue;
                }
                if (i == 3) {
                    const bool pkgReady = ws && ws->outPkgExists;
                    const uint32_t bc   = pkgReady ? COL_EMERALD : p.primary;
                    uiDrawIcmCardRow(c, 8, ry + 2, rowW, rowH - 4, p, g_ux.borderStyle, sel,
                                     "Launch Module Flasher",
                                     pkgReady ? "Ready: /FLASHER/CIM_12842079AA_SCL_DEL -> 1-tap handoff"
                                              : "Build package above first, or open Module Flasher",
                                     &g_font24, &fonts::Font2, "FLASH >",
                                     matteBg, bc, bc, true, 0U, listTop, listTop + visH);
                    continue;
                }
                if (i == 4) {
                    char srcSub[64];
                    char srcBdg[16];
                    if (ws && ws->sourceCount > 0U && ws->selectedSrc >= 0) {
                        snprintf(srcSub, sizeof(srcSub), "Input: %s (tap to cycle)",
                                 ws->sources[ws->selectedSrc].label);
                        snprintf(srcBdg, sizeof(srcBdg), "%d/%u",
                                 static_cast<int>(ws->selectedSrc) + 1,
                                 static_cast<unsigned>(ws->sourceCount));
                    } else {
                        strcpy(srcSub, "No /FLASHER/CIM_* packages found on MicroSD");
                        strcpy(srcBdg, "0/0");
                    }
                    uiDrawIcmCardRow(c, 8, ry + 2, rowW, rowH - 4, p, g_ux.borderStyle, sel,
                                     "Source Stock CIM Package", srcSub,
                                     &g_font24, &fonts::Font2, srcBdg,
                                     matteBg, p.primary, p.primary, false, 0U, listTop, listTop + visH);
                    continue;
                }
                if (i == 5) {
                    uiDrawIcmCardRow(c, 8, ry + 2, rowW, rowH - 4, p, g_ux.borderStyle, sel,
                                     "Rescan MicroSD /FLASHER/",
                                     "Reloads stock CIM SPS packages from SD card",
                                     &g_font24, &fonts::Font2, "RESCAN",
                                     matteBg, p.line, p.bright, false, 0U, listTop, listTop + visH);
                    continue;
                }
                if (i == 6) {
                    uiDrawIcmCardRow(c, 8, ry + 2, rowW, rowH - 4, p, g_ux.borderStyle, sel,
                                     "Show Technical Patch Details",
                                     "Inspect M16C addresses, CRC32 & GBF checksum",
                                     &g_font24, &fonts::Font2,
                                     showHex ? "ON" : "OFF",
                                     0U, 0U, 0U, false, 0U, listTop, listTop + visH);
                    continue;
                }
                if (showHex && i == 7) {
                    uiDrawIcmCardRow(c, 8, ry + 2, rowW, rowH - 4, p, g_ux.borderStyle, sel,
                                     "Unlock Gate @ 0x0E0578 (11B)",
                                     (okSw && ws->sclDeleteOn) ? "Patched: 97 FD 12 12 B7 17 0D C4 01 B3 F3"
                                                               : "Stock:   EC 68 D8 02 80 00 6A 0F 97 FD 12",
                                     &g_font24, &fonts::Font2,
                                     (okSw && ws->sclDeleteOn) ? "PATCH" : "STOCK",
                                     matteBg, p.primary, p.primary, false, 0U, listTop, listTop + visH);
                    continue;
                }
                if (showHex && i == 8) {
                    uiDrawIcmCardRow(c, 8, ry + 2, rowW, rowH - 4, p, g_ux.borderStyle, sel,
                                     "Lock Gate @ 0x0E0A02 (7B)",
                                     (okSw && ws->sclDeleteOn) ? "Patched: B7 17 0D C4 01 B3 F3"
                                                               : "Stock:   EC 68 D8 02 80 00 6A",
                                     &g_font24, &fonts::Font2,
                                     (okSw && ws->sclDeleteOn) ? "PATCH" : "STOCK",
                                     matteBg, p.primary, p.primary, false, 0U, listTop, listTop + visH);
                    continue;
                }
                if (showHex && i == 9) {
                    char crcLine[64];
                    if (okSw) {
                        snprintf(crcLine, sizeof(crcLine), "CRC32: 0x%08lX  |  GBF CSUM: 0x%04X",
                                 static_cast<unsigned long>(ws->workAppCrc32),
                                 static_cast<unsigned>(ws->workGbfCsum));
                    } else {
                        strcpy(crcLine, "Load supported 12842079AA ROM to inspect CRCs");
                    }
                    uiDrawIcmCardRow(c, 8, ry + 2, rowW, rowH - 4, p, g_ux.borderStyle, sel,
                                     "Container & Flash Integrity", crcLine,
                                     &g_font24, &fonts::Font2,
                                     okSw && ws->crcVerified ? "3/3 OK" : "--",
                                     matteBg, p.primary, p.primary, false, 0U, listTop, listTop + visH);
                    continue;
                }
            }
            c.clearClipRect();
            sduiDrawScrollbar(c, listTop, visH, cnt * rowH, curFrame().scrollPx);
        }
        return;
    }

    // ---- Card 4: 4. Steering Zero & CIM Backup ------------------------------
    if (s_sdui.secWizMode == SDUI_CIM_SAS_BACKUP) {
        const char* l1 = "Park on level ground with front wheels straight ahead (0 deg)";
        const char* l2 = s.inCarReleaseStatus[0] ? s.inCarReleaseStatus : d.status.statusText;
        sduiDrawTopStatusBanner(c, UI_CONTENT_TOP + 1, 48, l1, l2,
                                d.status.busy ? COL_AMBER : (s.inCarBackupVerified ? COL_EMERALD : p.primary),
                                s.inCarBackupVerified ? "BKP OK" : "READY",
                                s.inCarBackupVerified ? COL_EMERALD : p.primary);

        const int cnt = sduiSecItemCount(scr, &d);
        if (c.intersectsY(listTop, visH)) {
            c.setClipRect(0, listTop, ICM_LCD_WIDTH, visH);
            for (int i = 0; i < cnt; ++i) {
                const int ry = listTop + i * rowH - scrollY;
                if ((ry + rowH) <= listTop || ry >= (listTop + visH)) continue;
                if (!c.intersectsY(ry, rowH)) continue;
                const bool sel = (i == curFrame().selectedIdx);

                if (i == 0 || i == (cnt - 1)) {
                    sduiDrawBackOrExitRow(c, ry, rowW, rowH, sel, false, listTop, listTop + visH);
                } else if (i == 1) {
                    const bool armed = sduiSecIsArmed(15U, nowMs);
                    const uint32_t bc = armed ? COL_RED : COL_AMBER;
                    uiDrawIcmCardRow(c, 8, ry + 2, rowW, rowH - 4, p, g_ux.borderStyle, sel,
                                     "Calibrate Steering Zero (0 deg)",
                                     showHex ? "Sends CIM $AE 04 01 & $AE 05 01 zero-point cal"
                                             : "Straighten steering wheel dead-ahead, then tap twice",
                                     &g_font24, &fonts::Font2,
                                     armed ? "TAP CONFIRM" : "0 DEG CAL",
                                     armed ? 0x260A0CUL : matteBg, bc, bc, false, 0U, listTop, listTop + visH);
                } else if (i == 2) {
                    uiDrawIcmCardRow(c, 8, ry + 2, rowW, rowH - 4, p, g_ux.borderStyle, sel,
                                     "Back Up CIM EEPROM to MicroSD",
                                     showHex ? "Reads CIM $1A VIN, part numbers & key count -> /CIM_EEPROM/"
                                             : "Saves a CIM $1A identity snapshot to /CIM_EEPROM/",
                                     &g_font24, &fonts::Font2, "BACKUP",
                                     matteBg, p.primary, p.primary, false, 0U, listTop, listTop + visH);
                } else if (i == 3) {
                    char bdg[16];
                    snprintf(bdg, sizeof(bdg), "%u FILE%s",
                             static_cast<unsigned>(s.eepFileCount), s.eepFileCount == 1U ? "" : "S");
                    uiDrawIcmCardRow(c, 8, ry + 2, rowW, rowH - 4, p, g_ux.borderStyle, sel,
                                     "Refresh /CIM_EEPROM/ Backups",
                                     "Tap a saved backup below to inspect VIN, PIN & CRCs",
                                     &g_font24, &fonts::Font2, bdg,
                                     matteBg, p.line, p.bright, false, 0U, listTop, listTop + visH);
                } else {
                    const int fIdx = i - 4;
                    uiDrawIcmCardRow(c, 8, ry + 2, rowW, rowH - 4, p, g_ux.borderStyle, sel,
                                     s.eepFiles[fIdx], "Saved CIM $1A identity snapshot (tap to inspect)",
                                     sduiRowTitleFont(c, s.eepFiles[fIdx], 306), &fonts::Font2, "INSPECT >",
                                     matteBg, p.primary, p.primary, true, 0U, listTop, listTop + visH);
                }
            }
            c.clearClipRect();
            sduiDrawScrollbar(c, listTop, visH, cnt * rowH, curFrame().scrollPx);
        }
        return;
    }

    // ---- Card 4A: Headerless CIM NVM Backup Inspector -----------------------
    if (s_sdui.secWizMode == SDUI_CIM_EEP_INSPECT) {
        sduiDrawCimBackupInspector(c, d, UI_CONTENT_TOP + 1, listTop, visH, rowH, scrollY, rowW, matteBg, nowMs, true);
        return;
    }

}

// =============================================================================
// Row Activation & Touch Routing
// =============================================================================
void sduiSecActivateRowWithTapX(ScreenId scr, const VehicleStateSnapshot& st, int16_t tapX) {
    (void)st;
    SaabDiagUiCache* c = sduiEnsureCache();
    if (!c) return;
    const uint32_t nowMs = millis();
    const int sel = curFrame().selectedIdx;
    const int cnt = sduiSecItemCount(scr, c);

    // ---- CIM Adjustment Home ------------------------------------------------
    if (s_sdui.secWizMode == SDUI_CIM_HOME) {
        if (sel == 0) {
            sduiCimPushView(SDUI_CIM_MARRIAGE);
            if (!c->sec.immoProbed && !c->status.busy) {
                saabDiagRequestImmoProbe();
            }
        } else if (sel == 1) {
            sduiCimPushView(SDUI_CIM_KEYS);
            if (!c->sec.keysValid && !c->status.busy) {
                saabDiagRequestReadKeysAndRemotes();
            }
        } else if (sel == 2) {
            sduiCimPushView(SDUI_CIM_SCL_BUILDER);
            sduiScanCimSclSources(false);
            markDirtyAll();
        } else if (sel == 3) {
            sduiCimPushView(SDUI_CIM_SAS_BACKUP);
            if (c->sec.eepFileCount == 0U && !c->status.busy) {
                saabDiagRequestScanCimEepromDir();
            }
        } else if (sel == 4) {
            sduiCimDirectExitToApps();
        }
        return;
    }

    // ---- Card 1: 1. Module Marriage & Divorce -------------------------------
    if (s_sdui.secWizMode == SDUI_CIM_MARRIAGE) {
        if (sel == 0 || sel == (cnt - 1)) {
            sduiCimPopView();
        } else if (sel == 1) {
            saabDiagRequestImmoProbe();
            showToast("CHECKING CIM & ECM...");
        } else if (sel == 2) {
            if (sduiSecIsArmed(11U, nowMs)) {
                s_sdui.secArmAction = 0U;
                saabDiagRequestMarryEcmToCim();
                showToast("PAIRING ENGINE ECU...");
            } else {
                sduiSecArm(11U, "TAP AGAIN TO PAIR ECM");
            }
        } else if (sel == 3) {
            if (sduiSecIsArmed(12U, nowMs)) {
                s_sdui.secArmAction = 0U;
                saabDiagRequestMarryVirginCimFromEcm(s_sdui.secMaskDirty,
                                                     s_sdui.secEdit4A, s_sdui.secEdit4B, s_sdui.secEdit4C);
                showToast("PAIRING CIM & RESCUING KEYS...");
            } else {
                sduiSecArm(12U, "TAP AGAIN TO PAIR CIM");
            }
        } else if (sel == 4) {
            uint32_t autoMask = 0UL;
            const size_t tCnt = saabDiagVinSyncTargetCount();
            for (size_t i = 0U; i < tCnt; ++i) {
                if (c->sec.liveTargetOnline[i] != 0U && c->sec.liveTargetVinState[i] == 2U) {
                    autoMask |= (1UL << i);
                }
            }
            s_sdui.secVinSelMask = autoMask;
            sduiCimPushView(SDUI_CIM_VIN_SYNC, SCR_SAAB_DIAG_CFG3B_EDIT);
            if (!c->sec.masksValid && !c->status.busy) {
                saabDiagRequestReadMarriageMasks();
            }
        } else if (sel == 5) {
            sduiCimPushView(SDUI_CIM_BUS_MODS, SCR_SAAB_DIAG_CFG3B_EDIT);
            if (!c->sec.masksValid && !c->status.busy) {
                saabDiagRequestReadMarriageMasks();
            }
        } else if (sel == 6) {
            if (sduiSecIsArmed(14U, nowMs)) {
                s_sdui.secArmAction = 0U;
                saabDiagRequestCimSclPair(true);
                showToast("PAIRING FACTORY COLUMN LOCK...");
            } else {
                sduiSecArm(14U, "TAP AGAIN TO PAIR FACTORY SCL");
            }
        } else if (sel == 7) {
            if (sduiSecIsArmed(31U, nowMs)) {
                s_sdui.secArmAction = 0U;
                saabDiagRequestInCarCimRelease(s_sdui.secOptKeepScl);
                showToast("BACKING UP & RELEASING CIM...");
            } else {
                sduiSecArm(31U, "TAP AGAIN TO DIVORCE CIM");
            }
        } else if (sel == 8) {
            s_sdui.secOptKeepScl = !s_sdui.secOptKeepScl;
            markDirtyBody();
        } else if (sel == 9) {
            s_sdui.secShowTechHex = !s_sdui.secShowTechHex;
            markDirtyBody();
        }
        return;
    }

    // ---- Card 1A: Sync Chassis VIN Across Modules ---------------------------
    if (s_sdui.secWizMode == SDUI_CIM_VIN_SYNC) {
        const size_t tCnt = saabDiagVinSyncTargetCount();
        if (sel == 0 || sel == (cnt - 1)) {
            sduiCimPopView();
        } else if (sel == 1) {
            saabDiagRequestReadMarriageMasks();
            showToast("SCANNING ONLINE MODULES...");
        } else if (sel == 2) {
            if (sduiSecIsArmed(2U, nowMs)) {
                s_sdui.secArmAction = 0U;
                uint32_t mask = s_sdui.secVinSelMask;
                if (mask == 0UL) {
                    for (size_t i = 0U; i < tCnt; ++i) {
                        if (c->sec.liveTargetOnline[i] != 0U && c->sec.liveTargetVinState[i] == 2U) {
                            mask |= (1UL << i);
                        }
                    }
                }
                if (mask != 0UL) {
                    saabDiagRequestSyncSelectedVins(mask);
                    showToast("WRITING VIN TO MODULES...");
                } else {
                    showToast("CHECK AT LEAST 1 MODULE FIRST");
                }
            } else {
                sduiSecArm(2U, "TAP AGAIN TO WRITE VIN");
            }
        } else if (sel == 3) {
            if (s_sdui.secVinSelMask != 0UL) {
                s_sdui.secVinSelMask = 0UL;
            } else {
                uint32_t mm = 0UL, on = 0UL;
                for (size_t i = 0U; i < tCnt; ++i) {
                    if (c->sec.liveTargetOnline[i] != 0U) {
                        on |= (1UL << i);
                        if (c->sec.liveTargetVinState[i] != 1U) mm |= (1UL << i);
                    }
                }
                s_sdui.secVinSelMask = (mm != 0UL) ? mm : on;
            }
            s_sdui.secArmAction = 0U;
            markDirtyBody();
        } else if (sel >= 4 && static_cast<size_t>(sel - 4) < tCnt) {
            s_sdui.secVinSelMask ^= (1UL << static_cast<uint32_t>(sel - 4));
            s_sdui.secArmAction = 0U;
            markDirtyBody();
        }
        return;
    }

    // ---- Card 1B: Configured Bus Modules (Add / Remove) ---------------------
    if (s_sdui.secWizMode == SDUI_CIM_BUS_MODS) {
        if (sel == 0 || sel == (cnt - 1)) {
            sduiCimPopView();
        } else if (sel == 1) {
            s_sdui.secMaskDirty = false;
            saabDiagRequestReadMarriageMasks();
            showToast("READING EQUIPPED MODULES...");
        } else if (sel == 2) {
            if (sduiSecIsArmed(1U, nowMs)) {
                s_sdui.secArmAction = 0U;
                const uint8_t a  = s_sdui.secMaskDirty ? s_sdui.secEdit4A : c->sec.edit4A;
                const uint8_t b  = s_sdui.secMaskDirty ? s_sdui.secEdit4B : c->sec.edit4B;
                const uint8_t cc = s_sdui.secMaskDirty ? s_sdui.secEdit4C : c->sec.edit4C;
                saabDiagRequestWriteMarriageMasks(a, b, cc);
                s_sdui.secMaskDirty = false;
                showToast("SAVING MODULE LIST TO CIM...");
            } else {
                sduiSecArm(1U, "TAP AGAIN TO SAVE TO CIM");
            }
        } else if (sel >= 3 && sel < 27) {
            if (!s_sdui.secMaskDirty) {
                s_sdui.secEdit4A    = c->sec.edit4A;
                s_sdui.secEdit4B    = c->sec.edit4B;
                s_sdui.secEdit4C    = c->sec.edit4C;
                s_sdui.secMaskDirty = true;
            }
            const uint8_t idx     = static_cast<uint8_t>(sel - 3);
            const uint8_t didOff  = idx / 8U;
            const uint8_t bitMask = static_cast<uint8_t>(1U << (idx & 7U));
            if (didOff == 0U) s_sdui.secEdit4A ^= bitMask;
            else if (didOff == 1U) s_sdui.secEdit4B ^= bitMask;
            else s_sdui.secEdit4C ^= bitMask;
            s_sdui.secArmAction = 0U;
            markDirtyBody();
        }
        return;
    }

    // ---- Card 2: 2. Keys & Remotes ------------------------------------------
    if (s_sdui.secWizMode == SDUI_CIM_KEYS) {
        if (sel == 0 || sel == (cnt - 1)) {
            sduiCimPopView();
        } else if (sel == 1) {
            saabDiagRequestReadKeysAndRemotes();
            showToast("READING KEYS & REMOTES...");
        } else if (sel == 2) {
            if (!s_sdui.secPinDirty) {
                memcpy(s_sdui.secPinBytes, c->sec.pinBytes, 4U);
                s_sdui.secPinDirty = true;
            }
            sduiCimPushView(SDUI_CIM_PIN_EDIT, SCR_SAAB_DIAG_CFG3B_EDIT);
        } else if (sel == 3) {
            saabDiagRequestKeyWizStart(c->sec.pinFromSas || s_sdui.secPinDirty,
                                       s_sdui.secPinDirty ? s_sdui.secPinBytes : c->sec.pinBytes);
            showToast("STARTING KEY WIZARD...");
        } else if (sel == 4) {
            saabDiagRequestKeyWizProgramCurrent();
            showToast("PROGRAMMING INSERTED KEY...");
        } else if (sel == 5) {
            saabDiagRequestKeyWizNextKey();
            showToast("ADVANCING TO NEXT SLOT...");
        } else if (sel == 6) {
            saabDiagRequestKeyWizFinish();
            showToast("FINISHING & SYNCING T8...");
        } else if (sel == 7) {
            saabDiagRequestSyncKeysToT8();
            showToast("SYNCING KEYS TO T8 ECM...");
        } else if (sel == 8) {
            if (sduiSecIsArmed(20U, nowMs)) {
                s_sdui.secArmAction = 0U;
                saabDiagRequestEraseCimKeys();
                showToast("ERASING ALL KEY SLOTS...");
            } else {
                sduiSecArm(20U, "TAP AGAIN TO ERASE KEYS!");
            }
        } else if (sel == 14) {
            s_sdui.secShowTechHex = !s_sdui.secShowTechHex;
            markDirtyBody();
        }
        return;
    }

    // ---- Card 2A: Check / Enter Security PIN --------------------------------
    if (s_sdui.secWizMode == SDUI_CIM_PIN_EDIT) {
        if (sel == 0 || sel == (cnt - 1)) {
            sduiCimPopView();
        } else if (sel >= 1 && sel <= 4) {
            const int bIdx = sel - 1;
            const int step = (tapX >= 0 && tapX < (ICM_LCD_WIDTH / 2)) ? -1 : +1;
            s_sdui.secPinBytes[bIdx] = static_cast<uint8_t>(static_cast<int>(s_sdui.secPinBytes[bIdx]) + step);
            s_sdui.secPinDirty = true;
            markDirtyBody();
        } else if (sel == 5) {
            saabDiagRequestAuthCimPin(s_sdui.secPinBytes);
            showToast("VERIFYING PIN WITH CIM...");
        }
        return;
    }

    // ---- Card 3: 3. CIM Firmware Mod (SCL Delete Builder) -------------------
    if (s_sdui.secWizMode == SDUI_CIM_SCL_BUILDER) {
        CimSclModWorkspace* ws = sduiEnsureCimSclWs();
        if (sel == 0 || sel == (cnt - 1)) {
            sduiCimPopView();
        } else if (sel == 1) {
            if (!ws || !ws->loaded || !ws->supportedSw) {
                showToast("UNSUPPORTED CIM SW VERSION", 2200UL);
            } else {
                ws->sclDeleteOn = !ws->sclDeleteOn;
                sduiRebuildCimSclWorkImage(*ws);
                markDirtyYRange(UI_CONTENT_TOP, ICM_LCD_HEIGHT);
            }
        } else if (sel == 2) {
            (void)sduiBuildAndSaveCimSclPackage();
            markDirtyYRange(UI_CONTENT_TOP, ICM_LCD_HEIGHT);
        } else if (sel == 3) {
            icmHandoffPrepareVisual(g_ux.transStyle, g_ui.manualBrt, g_ui.pal.primary);
            saabDiagStandaloneLaunchFlasher();
        } else if (sel == 4) {
            if (ws && ws->sourceCount > 1U) {
                const int nextIdx = (static_cast<int>(ws->selectedSrc) + 1) % static_cast<int>(ws->sourceCount);
                {
                    UiBusyLockScope busyLock("LOADING CIM PACKAGE...", ws->sources[nextIdx].label);
                    sduiLoadCimSclSourceIndex(*ws, nextIdx);
                }
                markDirtyYRange(UI_CONTENT_TOP, ICM_LCD_HEIGHT);
            } else {
                sduiScanCimSclSources(true);
                markDirtyYRange(UI_CONTENT_TOP, ICM_LCD_HEIGHT);
            }
        } else if (sel == 5) {
            sduiScanCimSclSources(true);
            markDirtyYRange(UI_CONTENT_TOP, ICM_LCD_HEIGHT);
        } else if (sel == 6) {
            s_sdui.secShowTechHex = !s_sdui.secShowTechHex;
            sduiEnsureRowVisible(scr);
            markDirtyYRange(UI_CONTENT_TOP, ICM_LCD_HEIGHT);
        }
        return;
    }

    // ---- Card 4: 4. Steering Zero & CIM Backup ------------------------------
    if (s_sdui.secWizMode == SDUI_CIM_SAS_BACKUP) {
        if (sel == 0 || sel == (cnt - 1)) {
            sduiCimPopView();
        } else if (sel == 1) {
            if (sduiSecIsArmed(15U, nowMs)) {
                s_sdui.secArmAction = 0U;
                saabDiagRequestCimSasZeroCal();
                showToast("CALIBRATING 0 DEG STEERING...");
            } else {
                sduiSecArm(15U, "WHEELS STRAIGHT -> TAP AGAIN");
            }
        } else if (sel == 2) {
            saabDiagRequestInCarCimBackup23();
            showToast("BACKING UP CIM TO MICROSD...");
        } else if (sel == 3) {
            saabDiagRequestScanCimEepromDir();
            showToast("SCANNING /CIM_EEPROM/...");
        } else if (sel >= 4 && (sel - 4) < static_cast<int>(c->sec.eepFileCount)) {
            saabDiagRequestLoadCimEepromFile(static_cast<uint8_t>(sel - 4));
            sduiCimPushView(SDUI_CIM_EEP_INSPECT, SCR_SAAB_DIAG_CFG3B_EDIT);
        }
        return;
    }

    // ---- Card 4A: Headerless CIM NVM Backup Inspector -----------------------
    if (s_sdui.secWizMode == SDUI_CIM_EEP_INSPECT) {
        if (sel == 0 || sel == (cnt - 1)) {
            sduiCimPopView();
        }
        return;
    }

}

void sduiSecActivateSelected(ScreenId scr, const VehicleStateSnapshot& st) {
    sduiSecActivateRowWithTapX(scr, st, -1);
}

bool sduiSecHandleTap(ScreenId scr, int16_t x, int16_t y, const VehicleStateSnapshot& st) {
    if (y < UI_CONTENT_TOP) return true; // Strict 15 px top hardware bezel guard
    SaabDiagUiCache* c = sduiEnsureCache();
    if (!c) return false;
    const bool headerless = isHeaderlessShellScreen(scr);


    const int listTop = sduiSecListTop(scr);
    const int listBot = headerless ? (ICM_LCD_HEIGHT - 2) : (UI_BODY_BOT - 2);
    if (y < listTop || y >= listBot) return true;
    const int cnt = sduiSecItemCount(scr, c);
    if (cnt <= 0) return true;
    const int rowH = sduiSecRowHeight(scr);
    const float relY = static_cast<float>(y - listTop) + curFrame().scrollPx;
    if (relY < 0.0f) return true;
    const int hit = static_cast<int>(relY / static_cast<float>(rowH));
    if (hit < 0 || hit >= cnt) return true;

    curFrame().selectedIdx = hit;
    sduiEnsureRowVisible(scr);
    sduiSecActivateRowWithTapX(scr, st, x);
    if (headerless) {
        markDirtyYRange(UI_CONTENT_TOP, ICM_LCD_HEIGHT);
    } else {
        markDirtyBody();
        markDirtyFooter();
    }
    return true;
}
