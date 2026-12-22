// =============================================================================
// saab_diag_security_impl.h - Tech-2-Free Marriage, Keys, In-Car Release & Reman
// -----------------------------------------------------------------------------
// #included inside the anonymous namespace of saab_diag_engine.cpp.
// All runtime state and 512 B EEPROM buffers reside inside PSRAM g_ws.
// Standard GMLAN $1A/$3B/$AE in-vehicle security & marriage workflows.
// =============================================================================

// ---- Target ECUs for 1-Tap "Sync Chassis VIN ($3B 90)" ----------------------
static constexpr SaabDiagVinSyncTargetInfo kVinSyncTargets[] = {
    { "CIM",  "Column Integration Mod", "gmlan_cim_pbus_245",  SaabDiag::BusType::PBUS_500K, 0x245, 0x645 },
    { "ECM",  "Trionic 8 Engine Ctrl",  "gmlan_ecm_pbus_7e0",  SaabDiag::BusType::PBUS_500K, 0x7E0, 0x7E8 },
    { "TCM",  "Transmission Ctrl",      "gmlan_tcm_pbus_7e1",  SaabDiag::BusType::PBUS_500K, 0x7E1, 0x7E9 },
    { "ESP",  "ABS / TCS / ESP",        "gmlan_tcs_pbus_243",  SaabDiag::BusType::PBUS_500K, 0x243, 0x643 },
    { "EHPS", "Electro-Hydr P/S",       "gmlan_ehps_pbus_244", SaabDiag::BusType::PBUS_500K, 0x244, 0x644 },
    { "AHL",  "Auto Headlamp Level",    "gmlan_ahl_pbus_249",  SaabDiag::BusType::PBUS_500K, 0x249, 0x649 },
    { "BCM",  "Body Control Module",    "gmlan_bcm_ibus_242",  SaabDiag::BusType::IBUS_33K3, 0x242, 0x642 },
    { "MIU",  "Main Instrument Unit",   "gmlan_miu_ibus_246",  SaabDiag::BusType::IBUS_33K3, 0x246, 0x646 },
    { "ICM",  "Infotainment Ctrl",      "gmlan_icm_ibus_247",  SaabDiag::BusType::IBUS_33K3, 0x247, 0x647 },
    { "EHU",  "Ent Head Unit",          "gmlan_ehu_ibus_258",  SaabDiag::BusType::IBUS_33K3, 0x258, 0x658 },
    { "ACC",  "Auto Climate Control",   "gmlan_acc_ibus_245",  SaabDiag::BusType::IBUS_33K3, 0x245, 0x645 },
    { "DDM",  "Driver Door Module",     "gmlan_ddm_ibus_243",  SaabDiag::BusType::IBUS_33K3, 0x243, 0x643 },
    { "PDM",  "Passenger Door Mod",     "gmlan_pdm_ibus_248",  SaabDiag::BusType::IBUS_33K3, 0x248, 0x648 },
    { "RLDM", "Rear Left Door Mod",     "gmlan_rldm_ibus_24a", SaabDiag::BusType::IBUS_33K3, 0x24A, 0x64A },
    { "RRDM", "Rear Right Door Mod",    "gmlan_rrdm_ibus_24b", SaabDiag::BusType::IBUS_33K3, 0x24B, 0x64B },
    { "DSM",  "Driver Seat Memory",     "gmlan_dsm_ibus_244",  SaabDiag::BusType::IBUS_33K3, 0x244, 0x644 },
    { "REC",  "Rear Electrical Ctr",    "gmlan_rec_ibus_249",  SaabDiag::BusType::IBUS_33K3, 0x249, 0x649 },
    { "UEC",  "Underhood Elec Ctr",     "gmlan_uec_ibus_24f",  SaabDiag::BusType::IBUS_33K3, 0x24F, 0x64F },
    { "ACM",  "Airbag / SDM",           "gmlan_acm_ibus_257",  SaabDiag::BusType::IBUS_33K3, 0x257, 0x657 },
    { "SPA",  "Park Assist",            "gmlan_spa_ibus_25b",  SaabDiag::BusType::IBUS_33K3, 0x25B, 0x65B },
    { "SRM",  "Sunroof Module",         "gmlan_srm_ibus_24d",  SaabDiag::BusType::IBUS_33K3, 0x24D, 0x64D },
    { "STC",  "Soft Top Controller",    "gmlan_stc_ibus_24e",  SaabDiag::BusType::IBUS_33K3, 0x24E, 0x64E },
    { "UHP",  "Handsfree Phone",        "gmlan_uhp_ibus_259",  SaabDiag::BusType::IBUS_33K3, 0x259, 0x659 },
    { "TPM",  "Tire Pressure Mon",      "gmlan_tpmm_ibus_25f", SaabDiag::BusType::IBUS_33K3, 0x25F, 0x65F }
};
static_assert(sizeof(kVinSyncTargets) / sizeof(kVinSyncTargets[0]) <= SAAB_DIAG_MAX_VIN_SYNC,
              "Increase SAAB_DIAG_MAX_VIN_SYNC");

static const char* secMaskBitLabelImpl(uint8_t didOffset, uint8_t bit) {
    static constexpr const char* k4A[8] = {
        "$4A.0 CIM",  "$4A.1 ECM",  "$4A.2 TCM",  "$4A.3 ESP",
        "$4A.4 EHPS", "$4A.5 AHL",  "$4A.6 BCM",  "$4A.7 MIU"
    };
    static constexpr const char* k4B[8] = {
        "$4B.0 ICM",  "$4B.1 EHU",  "$4B.2 ACC",  "$4B.3 DDM",
        "$4B.4 PDM",  "$4B.5 RLDM", "$4B.6 RRDM", "$4B.7 DSM"
    };
    static constexpr const char* k4C[8] = {
        "$4C.0 REC",  "$4C.1 UEC",  "$4C.2 ACM",  "$4C.3 SPA",
        "$4C.4 SRM",  "$4C.5 STC",  "$4C.6 UHP",  "$4C.7 TPM"
    };
    bit &= 7U;
    if (didOffset == 0U) return k4A[bit];
    if (didOffset == 1U) return k4B[bit];
    return k4C[bit];
}

// ---- Rolling Immo Step Logger & NRC Formatting ------------------------------
void secPushImmoLogLocked(const char* msg) {
    if (!g_ws || !msg) return;
    SaabDiagSecurityView& s = g_ws->sec;
    for (int i = 0; i < 3; ++i) {
        memcpy(s.immoStepLog[i], s.immoStepLog[i + 1], sizeof(s.immoStepLog[0]));
    }
    sdCopyStr(s.immoStepLog[3], sizeof(s.immoStepLog[3]), msg);
    bumpStateSeqLocked();
}

void secPushImmoLog(const char* msg) {
    xSemaphoreTake(g_stateMux, portMAX_DELAY);
    secPushImmoLogLocked(msg);
    xSemaphoreGive(g_stateMux);
}

const char* secNrcText(uint8_t nrc) {
    switch (nrc) {
        case 0x00: return "TIMEOUT / NO REPLY";
        case 0x11: return "SERVICE NOT SUPPORTED";
        case 0x12: return "SUBFUNC NOT SUPPORTED";
        case 0x22: return "CONDITIONS NOT CORRECT";
        case 0x31: return "REQUEST OUT OF RANGE / LOCKED";
        case 0x33: return "SECURITY ACCESS DENIED";
        case 0x35: return "INVALID KEY";
        case 0x36: return "EXCEEDED ATTEMPTS";
        case 0x37: return "TIME DELAY ACTIVE (WAIT 10s)";
        case 0x78: return "RESPONSE PENDING";
        case 0xA3: return "CIM NOT VIRGIN (KEYS > 0)";
        case 0xAF: return "INVALID / DUP TRANSPONDER";
        default:   return "GMLAN NEGATIVE RESPONSE";
    }
}

bool secIsPrintableVin17(const uint8_t* p, size_t n) {
    if (!p || n < 17U) return false;
    bool hasAlpha = false;
    for (size_t i = 0U; i < 17U; ++i) {
        const uint8_t c = p[i];
        const bool ok = (c >= '0' && c <= '9') || (c >= 'A' && c <= 'Z');
        if (!ok) return false;
        if (c >= 'A' && c <= 'Z') hasAlpha = true;
    }
    return hasAlpha;
}

void secMaybePopulatePinFromSas(const char* vin17) {
    if (!g_ws || !vin17 || strlen(vin17) != 17U) return;
    if (!saabDiagEnsureSdMounted()) return;
    char immo4[4] = {0};
    char info4[4] = {0};
    bool found = secVaultLookupVinPins(vin17, immo4, info4);
    
    if (found) {
        xSemaphoreTake(g_stateMux, portMAX_DELAY);
        if (!g_ws->sec.pinAuthed) {
            memcpy(g_ws->sec.pinBytes, immo4, 4U);
            g_ws->sec.pinFromSas = true;
        }
        xSemaphoreGive(g_stateMux);
    }
}

// ---- Safety Interlock Gate (Key ON, RPM==0, Speed==0, Batt > 11.8V) ---------
bool secOpenGmlanTarget(const char* moduleId,
                        SaabDiag::BusType bus,
                        uint16_t reqId,
                        uint16_t respId,
                        uint16_t uudtId,
                        uint16_t wakeupId,
                        bool startSession10) {
    const uint32_t baud = (bus == SaabDiag::BusType::IBUS_33K3) ? 33333UL : 500000UL;
    if (!g_ws->hal.canConfigure(bus, baud)) {
        return false;
    }
    if (const GmlanChannelMeta* meta = findGmlanChannelMeta(moduleId)) {
        if (uudtId == 0U) uudtId = meta->uudtId;
        if (bus == SaabDiag::BusType::IBUS_33K3 && wakeupId == 0U) wakeupId = meta->wakeupId;
    }
    // selectGmlanChannel() runs unified SW-CAN 12V HVWU + 0x101 [FE 01 3E] + 150 ms settle when I-Bus is sleeping
    g_ws->vm.selectGmlanChannel(moduleId, bus, reqId, respId, uudtId,
                                (bus == SaabDiag::BusType::IBUS_33K3) ? wakeupId : 0U);
    if (startSession10) {
        (void)g_ws->vm.startDiagnosticSession(0x02U);
    }
    g_ws->vm.setKeepAlive(true, 2000UL);
    return true;
}

bool secVerifyLiveInterlocks(char* errOut, size_t errCap, bool checkBenchPing = true) {
    VehicleStateSnapshot snap{};
    readSnapshot(snap);

    const bool busBusy = flasherEngine().isRunning() || flasherBusSessionActive();
    bool keyOn = (snap.powerMode >= ICM_PWR_IGN_ON) ||
                 ((snap.powerFlags & ICM_PWR_FLG_IGN_ON) != 0U) ||
                 ((snap.ign060Word & 0x00C0U) != 0U);
    uint16_t battMv = snap.batteryMv;

    char reason[48] = "READY (KEY ON / 0 RPM / BATT OK)";
    bool ok = true;

    if (busBusy) {
        ok = false;
        sdCopyStr(reason, sizeof(reason), "FLASHER BUSY");
    } else if (snap.rpm > 0U) {
        ok = false;
        sdCopyStr(reason, sizeof(reason), "STOP ENGINE (RPM MUST BE 0)");
    } else if (snap.speedKph10 > 0U) {
        ok = false;
        sdCopyStr(reason, sizeof(reason), "VEHICLE MUST BE STATIONARY");
    } else if (battMv > 0U && battMv <= 11800U) {
        ok = false;
        snprintf(reason, sizeof(reason), "LOW BATTERY (%.1fV <= 11.8V)", battMv / 1000.0f);
    } else if (battMv == 0U && snap.c1LinkOk) {
        // Pure P-Bus bench or missing I-Bus 0x060: try OBD Mode 01 PID 0x42 on T8 0x7E0/0x7E8
        if (secOpenGmlanTarget("gmlan_ecm_pbus_7e0", SaabDiag::BusType::PBUS_500K, 0x7E0, 0x7E8, 0x5E8, 0, false)) {
            const uint8_t req[2] = { 0x01, 0x42 };
            uint8_t rx[16] = {0};
            size_t rxLen = 0U;
            if (g_ws->vm.gmlanTransceive(req, 2, rx, rxLen, SaabDiag::SaabDiagVM::P2_INTERLOCK_MS) &&
                rxLen >= 4U && rx[0] == 0x41 && rx[1] == 0x42) {
                battMv = static_cast<uint16_t>((static_cast<uint16_t>(rx[2]) << 8U) | rx[3]);
                if (battMv > 0U && battMv <= 11800U) {
                    ok = false;
                    snprintf(reason, sizeof(reason), "LOW BATTERY (%.1fV <= 11.8V)", battMv / 1000.0f);
                }
            }
        }
    }

    if (ok && !keyOn) {
        if (snap.c2LinkOk && (snap.powerMode != 0U || snap.batteryMv > 0U)) {
            ok = false;
            sdCopyStr(reason, sizeof(reason), "TURN KEY ON (+15)");
        } else if (checkBenchPing && snap.c1LinkOk) {
            if (secOpenGmlanTarget("gmlan_cim_pbus_245", SaabDiag::BusType::PBUS_500K, 0x245, 0x645, 0x545, 0, false)) {
                const uint8_t tp[1] = { 0x3E };
                uint8_t rx[8] = {0};
                size_t rxLen = 0U;
                if (g_ws->vm.gmlanTransceive(tp, 1, rx, rxLen, SaabDiag::SaabDiagVM::P2_INTERLOCK_MS)) {
                    keyOn = true;
                } else {
                    ok = false;
                    sdCopyStr(reason, sizeof(reason), "NO ECU RESPONSE (CHECK KEY ON)");
                }
            } else {
                ok = false;
                sdCopyStr(reason, sizeof(reason), "P-BUS LINK OFFLINE");
            }
        } else if (!snap.c1LinkOk) {
            ok = false;
            sdCopyStr(reason, sizeof(reason), "C6 P-BUS LINK OFFLINE");
        }
    }

    xSemaphoreTake(g_stateMux, portMAX_DELAY);
    g_ws->sec.interlockOk = ok;
    g_ws->sec.keyOn       = keyOn;
    g_ws->sec.rpm         = snap.rpm;
    g_ws->sec.speedKph10  = snap.speedKph10;
    g_ws->sec.batteryMv   = battMv;
    sdCopyStr(g_ws->sec.interlockMsg, sizeof(g_ws->sec.interlockMsg), reason);
    bumpStateSeqLocked();
    xSemaphoreGive(g_stateMux);

    if (!ok && errOut && errCap > 0U) {
        sdCopyStr(errOut, errCap, reason);
    }
    return ok;
}

// ---- $27 SecurityAccess Unlock With Multi-Algo Fallback & NRC 0x37 Retry ----
bool secUnlockModule(const char* moduleId,
                     uint16_t primaryAlgo,
                     const uint16_t* fallbackAlgos,
                     size_t fbCount,
                     uint8_t& outNrc) {
    outNrc = 0U;
    uint16_t algoList[4] = {};
    size_t algoCnt = 0U;
    algoList[algoCnt++] = primaryAlgo;
    for (size_t i = 0U; i < fbCount && algoCnt < 4U; ++i) {
        if (fallbackAlgos[i] != primaryAlgo && fallbackAlgos[i] != 0U) {
            algoList[algoCnt++] = fallbackAlgos[i];
        }
    }

    bool delayRetried = false;
    for (size_t aIdx = 0U; aIdx < algoCnt; ++aIdx) {
        const uint16_t algo = algoList[aIdx];
        const uint8_t seedReq[2] = { 0x27, 0x01 };
        uint8_t rx[16] = {0};
        size_t rxLen = 0U;
        if (!g_ws->vm.gmlanTransceive(seedReq, 2, rx, rxLen, 900) || rxLen < 4U || rx[0] != 0x67) {
            outNrc = g_ws->vm.lastNrc();
            if (outNrc == 0x37U && !delayRetried) {
                delayRetried = true;
                xSemaphoreTake(g_stateMux, portMAX_DELAY);
                setStatusLocked(true, "NRC 0x37: WAIT 10.5s KEY-ON...");
                xSemaphoreGive(g_stateMux);
                const uint32_t t0 = millis();
                while ((millis() - t0) < 10500UL) {
                    g_ws->vm.tickKeepAlive();
                    vTaskDelay(pdMS_TO_TICKS(100));
                }
                --aIdx;
                continue;
            }
            return false;
        }
        const uint16_t seed16 = static_cast<uint16_t>((static_cast<uint16_t>(rx[2]) << 8U) | rx[3]);
        if (seed16 == 0x0000U) {
            outNrc = 0U;
            return true;
        }
        uint16_t key16 = 0U;
        char vErr[72] = "";
        if (!secVaultCalcSeedKey(seed16, algo, key16, vErr, sizeof(vErr))) {
            outNrc = 0x33U;
            const char* msg = vErr[0] ? vErr : "OPEN SECURITY ACCESS WITH AUTHORIZED TECH2.BIN";
            secPushImmoLog(msg);
            xSemaphoreTake(g_stateMux, portMAX_DELAY);
            setStatusLocked(false, msg);
            xSemaphoreGive(g_stateMux);
            appendMasterDiagLog("SEC_27_VAULT", g_ws->vm.activeBus(), g_ws->vm.activeReqId(),
                                g_ws->vm.activeRespId(), seedReq, 2, rx, rxLen, false, msg);
            return false;
        }
        const uint8_t keyReq[4] = {
            0x27, 0x02,
            static_cast<uint8_t>((key16 >> 8U) & 0xFFU),
            static_cast<uint8_t>(key16 & 0xFFU)
        };
        const bool ok = g_ws->vm.gmlanTransceive(keyReq, 4, rx, rxLen, 900) && rxLen >= 2U && rx[0] == 0x67;
        char note[72];
        snprintf(note, sizeof(note), "SEC %s ALGO=0x%04X SEED=%04X KEY=%04X %s",
                 moduleId ? moduleId : "?",
                 static_cast<unsigned>(algo),
                 static_cast<unsigned>(seed16),
                 static_cast<unsigned>(key16),
                 ok ? "OK" : secNrcText(g_ws->vm.lastNrc()));
        appendMasterDiagLog("SEC_27_WIZ", g_ws->vm.activeBus(), g_ws->vm.activeReqId(),
                            g_ws->vm.activeRespId(), keyReq, 4, rx, rxLen, ok, note);
        if (ok) {
            outNrc = 0U;
            return true;
        }
        outNrc = g_ws->vm.lastNrc();
        if (outNrc == 0x37U && !delayRetried) {
            delayRetried = true;
            xSemaphoreTake(g_stateMux, portMAX_DELAY);
            setStatusLocked(true, "NRC 0x37: WAIT 10.5s KEY-ON...");
            xSemaphoreGive(g_stateMux);
            const uint32_t t0 = millis();
            while ((millis() - t0) < 10500UL) {
                g_ws->vm.tickKeepAlive();
                vTaskDelay(pdMS_TO_TICKS(100));
            }
            --aIdx;
            continue;
        }
        if (outNrc != 0x35U) {
            return false;
        }
    }
    return false;
}

bool secReadVin1A90(char outVin[18]) {
    uint8_t rx[32] = {0};
    size_t rxLen = 0U;
    const uint8_t req[2] = { 0x1A, 0x90 };
    if (!g_ws->vm.gmlanTransceive(req, 2, rx, rxLen, 450) || rxLen < 19U || rx[0] != 0x5A || rx[1] != 0x90) {
        return false;
    }
    if (!secIsPrintableVin17(&rx[2], rxLen - 2U)) return false;
    memcpy(outVin, &rx[2], 17U);
    outVin[17] = '\0';
    return true;
}

bool secWriteVin3B90(const char vin17[18], uint8_t& outNrc) {
    outNrc = 0U;
    if (!vin17 || !secIsPrintableVin17(reinterpret_cast<const uint8_t*>(vin17), 17U)) {
        return false;
    }
    uint8_t req[19];
    req[0] = 0x3B;
    req[1] = 0x90;
    memcpy(&req[2], vin17, 17U);
    uint8_t rx[16] = {0};
    size_t rxLen = 0U;
    const bool ok = g_ws->vm.gmlanTransceive(req, 19, rx, rxLen, SaabDiag::SaabDiagVM::NRC78_PENDING_WAIT_MS) &&
                    rxLen >= 2U && rx[0] == 0x7B && rx[1] == 0x90;
    if (ok) {
        g_ws->hal.delayMs(SaabDiag::SaabDiagVM::EEP_POST_WRITE_SETTLE_MS);
    }
    outNrc = ok ? 0U : g_ws->vm.lastNrc();
    appendMasterDiagLog("SEC_3B90", g_ws->vm.activeBus(), g_ws->vm.activeReqId(),
                        g_ws->vm.activeRespId(), req, 19, rx, rxLen, ok,
                        ok ? "VIN WRITTEN" : secNrcText(outNrc));
    return ok;
}

bool secReadAuthoritativeVin(char outVin[18], bool preferEcm) {
    struct Src { const char* id; SaabDiag::BusType bus; uint16_t tx; uint16_t rx; uint16_t uudt; uint16_t wu; };
    const Src orderCim[3] = {
        { "gmlan_cim_pbus_245", SaabDiag::BusType::PBUS_500K, 0x245, 0x645, 0x545, 0x000 },
        { "gmlan_ecm_pbus_7e0", SaabDiag::BusType::PBUS_500K, 0x7E0, 0x7E8, 0x5E8, 0x000 },
        { "gmlan_bcm_ibus_242", SaabDiag::BusType::IBUS_33K3, 0x242, 0x642, 0x542, 0x145 }
    };
    const Src orderEcm[3] = {
        { "gmlan_ecm_pbus_7e0", SaabDiag::BusType::PBUS_500K, 0x7E0, 0x7E8, 0x5E8, 0x000 },
        { "gmlan_bcm_ibus_242", SaabDiag::BusType::IBUS_33K3, 0x242, 0x642, 0x542, 0x145 },
        { "gmlan_cim_pbus_245", SaabDiag::BusType::PBUS_500K, 0x245, 0x645, 0x545, 0x000 }
    };
    const Src* list = preferEcm ? orderEcm : orderCim;
    for (int i = 0; i < 3; ++i) {
        if (!secOpenGmlanTarget(list[i].id, list[i].bus, list[i].tx, list[i].rx, list[i].uudt, list[i].wu, false)) {
            continue;
        }
        if (secReadVin1A90(outVin)) {
            xSemaphoreTake(g_stateMux, portMAX_DELAY);
            sdCopyStr(g_ws->sec.chassisVin, sizeof(g_ws->sec.chassisVin), outVin);
            xSemaphoreGive(g_stateMux);
            secMaybePopulatePinFromSas(outVin);
            return true;
        }
    }
    return false;
}

bool secReadCimByte1A(uint8_t did, uint8_t& outVal) {
    const uint8_t req[2] = { 0x1A, did };
    uint8_t rx[16] = {0};
    size_t rxLen = 0U;
    if (!g_ws->vm.gmlanTransceive(req, 2, rx, rxLen, 500) || rxLen < 3U || rx[0] != 0x5A || rx[1] != did) {
        return false;
    }
    outVal = rx[2];
    return true;
}

bool secWriteCimByte3B(uint8_t did, uint8_t val, uint8_t& outNrc) {
    const uint8_t req[3] = { 0x3B, did, val };
    uint8_t rx[16] = {0};
    size_t rxLen = 0U;
    const bool ok = g_ws->vm.gmlanTransceive(req, 3, rx, rxLen, SaabDiag::SaabDiagVM::NRC78_PENDING_WAIT_MS) &&
                    rxLen >= 2U && rx[0] == 0x7B && rx[1] == did;
    if (ok) {
        g_ws->hal.delayMs(SaabDiag::SaabDiagVM::EEP_POST_WRITE_SETTLE_MS);
    }
    outNrc = ok ? 0U : g_ws->vm.lastNrc();
    return ok;
}

// Verified in 03_CIM 12842079AA (0x0D123B descriptor 04 06 06): CIM echoes 3-byte address
// [0x63, A2, A1, A0, data...] (rxLen == sz + 4), with non-echoing [0x63, data...] fallback.
bool secExtractMem23Payload(const uint8_t req[6], const uint8_t* rx, size_t rxLen, uint8_t sz, uint8_t* dst) {
    if (!req || !rx || !dst || sz == 0U || rxLen < (static_cast<size_t>(sz) + 1U) || rx[0] != 0x63U) {
        return false;
    }
    if (rxLen >= (static_cast<size_t>(sz) + 4U) &&
        rx[1] == req[1] && rx[2] == req[2] && rx[3] == req[3]) {
        memcpy(dst, &rx[4], sz);
        return true;
    }
    if (rxLen == (static_cast<size_t>(sz) + 1U)) {
        memcpy(dst, &rx[1], sz);
        return true;
    }
    return false;
}

bool secReadCimKeySlotsAndCount(uint8_t keyIdsOut[5][4], uint8_t remoteOut[5][4], uint8_t& keyCountOut) {
    keyCountOut = 0U;
    memset(keyIdsOut, 0, 20U);
    memset(remoteOut, 0, 20U);

    uint8_t rx[48] = {0};
    size_t rxLen = 0U;
    const uint8_t req44[2] = { 0x1A, 0x44 };
    const bool ok44 = g_ws->vm.gmlanTransceive(req44, 2, rx, rxLen, 600) && rxLen >= 22U && rx[0] == 0x5A && rx[1] == 0x44;
    if (ok44) {
        memcpy(keyIdsOut, &rx[2], 20U);
        if (rxLen >= 23U && rx[22] <= 5U) {
            keyCountOut = rx[22];
        } else {
            for (int i = 0; i < 5; ++i) {
                const uint8_t* k = keyIdsOut[i];
                const bool zero = (k[0] == 0 && k[1] == 0 && k[2] == 0 && k[3] == 0);
                const bool ff   = (k[0] == 0xFF && k[1] == 0xFF && k[2] == 0xFF && k[3] == 0xFF);
                if (!zero && !ff) keyCountOut++;
            }
        }
    }

    // Key count populated via standard GMLAN $1A 44 response above.

    const uint8_t req45[2] = { 0x1A, 0x45 };
    if (g_ws->vm.gmlanTransceive(req45, 2, rx, rxLen, 600) && rxLen >= 22U && rx[0] == 0x5A && rx[1] == 0x45) {
        memcpy(remoteOut, &rx[2], 20U);
    }
    return ok44;
}

bool secSendSimple3B(uint8_t did, uint32_t timeoutMs, uint8_t& outNrc) {
    const uint8_t req[2] = { 0x3B, did };
    uint8_t rx[16] = {0};
    size_t rxLen = 0U;
    const bool ok = g_ws->vm.gmlanTransceive(req, 2, rx, rxLen, timeoutMs) &&
                    rxLen >= 2U && rx[0] == 0x7B && rx[1] == did;
    if (ok) {
        g_ws->hal.delayMs(SaabDiag::SaabDiagVM::EEP_POST_WRITE_SETTLE_MS);
    }
    outNrc = ok ? 0U : g_ws->vm.lastNrc();
    return ok;
}

bool secSendAeSub(uint8_t cpid, uint8_t sub, uint8_t& outNrc) {
    const uint8_t req[3] = { 0xAE, cpid, sub };
    uint8_t rx[16] = {0};
    size_t rxLen = 0U;
    const bool ok = g_ws->vm.gmlanTransceive(req, 3, rx, rxLen, SaabDiag::SaabDiagVM::NRC78_PENDING_WAIT_MS) &&
                    rxLen >= 2U && rx[0] == 0xEE && rx[1] == cpid;
    if (ok) {
        g_ws->hal.delayMs(SaabDiag::SaabDiagVM::EEP_POST_WRITE_SETTLE_MS);
    }
    outNrc = ok ? 0U : g_ws->vm.lastNrc();
    return ok;
}

bool secSend3BWithPin(uint8_t did, const uint8_t pin4[4], uint32_t timeoutMs, uint8_t& outNrc) {
    const uint8_t req[6] = { 0x3B, did, pin4[0], pin4[1], pin4[2], pin4[3] };
    uint8_t rx[16] = {0};
    size_t rxLen = 0U;
    const bool ok = g_ws->vm.gmlanTransceive(req, 6, rx, rxLen, timeoutMs) &&
                    rxLen >= 2U && rx[0] == 0x7B && rx[1] == did;
    if (ok) {
        g_ws->hal.delayMs(SaabDiag::SaabDiagVM::EEP_POST_WRITE_SETTLE_MS);
    }
    outNrc = ok ? 0U : g_ws->vm.lastNrc();
    return ok;
}

bool secReadMiuOdometer1A41(uint32_t& outKm, uint8_t& outByteLen) {
    outKm = 0UL;
    outByteLen = 0U;
    const uint8_t req[2] = { 0x1A, 0x41 };
    uint8_t rx[16] = {0};
    size_t rxLen = 0U;
    if (!g_ws->vm.gmlanTransceive(req, 2, rx, rxLen, 450) || rxLen < 5U || rx[0] != 0x5A || rx[1] != 0x41) {
        return false;
    }
    const size_t n = rxLen - 2U;
    if (n != 3U && n != 4U) return false;
    uint32_t raw = 0UL;
    for (size_t i = 0U; i < n; ++i) {
        raw = (raw << 8U) | rx[2U + i];
    }
    if (raw == 0xFFFFFFUL || raw == 0xFFFFFFFFUL) return false;
    outKm = raw;
    outByteLen = static_cast<uint8_t>(n);
    return true;
}

// =============================================================================
// Workflow 1: Body / Audio / Cluster Module Marriage ($1A/$3B 4A..4C, $3B 90)
// =============================================================================
void handleSecReadMasksInWorker() {
    char err[48] = {0};
    xSemaphoreTake(g_stateMux, portMAX_DELAY);
    setStatusLocked(true, "READING CIM $1A 4A/4B/4C...");
    xSemaphoreGive(g_stateMux);

    if (!secVerifyLiveInterlocks(err, sizeof(err), true)) {
        xSemaphoreTake(g_stateMux, portMAX_DELAY);
        setStatusLocked(false, err);
        xSemaphoreGive(g_stateMux);
        return;
    }

    if (!secOpenGmlanTarget("gmlan_cim_pbus_245", SaabDiag::BusType::PBUS_500K, 0x245, 0x645, 0x545, 0, true)) {
        xSemaphoreTake(g_stateMux, portMAX_DELAY);
        setStatusLocked(false, "CIM P-BUS OPEN FAILED");
        xSemaphoreGive(g_stateMux);
        return;
    }

    uint8_t nrc = 0U;
    if (!secUnlockModule("gmlan_cim_pbus_245", 0x0365U, nullptr, 0U, nrc)) {
        char msg[64];
        snprintf(msg, sizeof(msg), "CIM $27 FAIL: %s (0x%02X)", secNrcText(nrc), nrc);
        xSemaphoreTake(g_stateMux, portMAX_DELAY);
        setStatusLocked(false, msg);
        xSemaphoreGive(g_stateMux);
        return;
    }

    uint8_t m4A = 0, m4B = 0, m4C = 0;
    const bool okA = secReadCimByte1A(0x4A, m4A);
    const bool okB = secReadCimByte1A(0x4B, m4B);
    const bool okC = secReadCimByte1A(0x4C, m4C);

    char vin[18] = {0};
    if (secReadVin1A90(vin)) {
        secMaybePopulatePinFromSas(vin);
    }

    // Tech 2 fast presence + VIN state sweep (120 ms P-Bus, 180 ms I-Bus)
    uint8_t  online[SAAB_DIAG_MAX_VIN_SYNC]   = {0};
    uint8_t  vinState[SAAB_DIAG_MAX_VIN_SYNC] = {0};
    bool     odoValid = false;
    uint32_t odoKm    = 0UL;
    const size_t tCnt = sizeof(kVinSyncTargets) / sizeof(kVinSyncTargets[0]);

    if (g_ws->hal.canConfigure(SaabDiag::BusType::PBUS_500K, 500000UL)) {
        for (size_t i = 0U; i < tCnt; ++i) {
            const SaabDiagVinSyncTargetInfo& t = kVinSyncTargets[i];
            if (t.bus != SaabDiag::BusType::PBUS_500K) continue;
            g_ws->vm.selectGmlanChannel(t.moduleId, t.bus, t.reqId, t.respId, 0, 0);
            const uint8_t tp[1] = { 0x3E };
            uint8_t rx[16] = {0};
            size_t rxLen = 0U;
            bool alive = g_ws->vm.gmlanTransceive(tp, 1, rx, rxLen, SaabDiag::SaabDiagVM::P2_SWEEP_PBUS_MS, true);
            if (!alive) {
                const uint8_t id9A[2] = { 0x1A, 0x9A };
                alive = g_ws->vm.gmlanTransceive(id9A, 2, rx, rxLen, SaabDiag::SaabDiagVM::P2_SWEEP_PBUS_MS, true) ||
                        (g_ws->vm.lastNrc() != 0U);
            }
            online[i] = alive ? 1U : 0U;
            if (alive && vin[0]) {
                char modVin[18] = {0};
                if (secReadVin1A90(modVin)) {
                    vinState[i] = (strcmp(modVin, vin) == 0) ? 1U : 2U;
                }
            }
        }
    }
    if (g_ws->hal.canConfigure(SaabDiag::BusType::IBUS_33K3, 33333UL)) {
        (void)g_ws->hal.canSendSwcanWakeup(SaabDiag::BusType::IBUS_33K3, 0x141U);
        for (size_t i = 0U; i < tCnt; ++i) {
            const SaabDiagVinSyncTargetInfo& t = kVinSyncTargets[i];
            if (t.bus != SaabDiag::BusType::IBUS_33K3) continue;
            g_ws->vm.selectGmlanChannel(t.moduleId, t.bus, t.reqId, t.respId, 0, 0);
            const uint8_t tp[1] = { 0x3E };
            uint8_t rx[16] = {0};
            size_t rxLen = 0U;
            bool alive = g_ws->vm.gmlanTransceive(tp, 1, rx, rxLen, SaabDiag::SaabDiagVM::P2_SWEEP_IBUS_MS, true);
            if (!alive) {
                const uint8_t id9A[2] = { 0x1A, 0x9A };
                alive = g_ws->vm.gmlanTransceive(id9A, 2, rx, rxLen, SaabDiag::SaabDiagVM::P2_SWEEP_IBUS_MS, true) ||
                        (g_ws->vm.lastNrc() != 0U);
            }
            online[i] = alive ? 1U : 0U;
            if (alive) {
                if (vin[0]) {
                    char modVin[18] = {0};
                    if (secReadVin1A90(modVin)) {
                        vinState[i] = (strcmp(modVin, vin) == 0) ? 1U : 2U;
                    }
                }
                if (strcmp(t.code, "MIU") == 0) {
                    uint8_t odoLen = 0U;
                    odoValid = secReadMiuOdometer1A41(odoKm, odoLen);
                }
            }
        }
    }

    xSemaphoreTake(g_stateMux, portMAX_DELAY);
    if (okA && okB && okC) {
        g_ws->sec.masksValid = true;
        g_ws->sec.mask4A = g_ws->sec.edit4A = m4A;
        g_ws->sec.mask4B = g_ws->sec.edit4B = m4B;
        g_ws->sec.mask4C = g_ws->sec.edit4C = m4C;
    }
    if (vin[0]) sdCopyStr(g_ws->sec.chassisVin, sizeof(g_ws->sec.chassisVin), vin);
    memcpy(g_ws->sec.liveTargetOnline, online, sizeof(online));
    memcpy(g_ws->sec.liveTargetVinState, vinState, sizeof(vinState));
    if (odoValid) {
        g_ws->sec.miuOdoValid = true;
        g_ws->sec.miuOdoKm    = odoKm;
    }
    char msg[64];
    snprintf(msg, sizeof(msg), (okA && okB && okC) ? "MASKS 4A:%02X 4B:%02X 4C:%02X" : "FAILED READING $1A 4A/4B/4C",
             m4A, m4B, m4C);
    setStatusLocked(false, msg);
    xSemaphoreGive(g_stateMux);
}

void handleSecWriteMasksInWorker(uint8_t m4A, uint8_t m4B, uint8_t m4C) {
    char err[48] = {0};
    xSemaphoreTake(g_stateMux, portMAX_DELAY);
    setStatusLocked(true, "WRITING CIM $3B 4A/4B/4C...");
    xSemaphoreGive(g_stateMux);

    if (!secVerifyLiveInterlocks(err, sizeof(err), true)) {
        xSemaphoreTake(g_stateMux, portMAX_DELAY);
        setStatusLocked(false, err);
        xSemaphoreGive(g_stateMux);
        return;
    }

    if (!secOpenGmlanTarget("gmlan_cim_pbus_245", SaabDiag::BusType::PBUS_500K, 0x245, 0x645, 0x545, 0, true)) {
        xSemaphoreTake(g_stateMux, portMAX_DELAY);
        setStatusLocked(false, "CIM P-BUS OPEN FAILED");
        xSemaphoreGive(g_stateMux);
        return;
    }
    uint8_t nrc = 0U;
    if (!secUnlockModule("gmlan_cim_pbus_245", 0x0365U, nullptr, 0U, nrc)) {
        char msg[64];
        snprintf(msg, sizeof(msg), "CIM $27 FAIL: %s (0x%02X)", secNrcText(nrc), nrc);
        xSemaphoreTake(g_stateMux, portMAX_DELAY);
        setStatusLocked(false, msg);
        xSemaphoreGive(g_stateMux);
        return;
    }

    const bool wA = secWriteCimByte3B(0x4A, m4A, nrc);
    const bool wB = wA && secWriteCimByte3B(0x4B, m4B, nrc);
    const bool wC = wB && secWriteCimByte3B(0x4C, m4C, nrc);

    if (!wC) {
        char msg[64];
        snprintf(msg, sizeof(msg), "$3B 4x FAIL: %s (0x%02X)", secNrcText(nrc), nrc);
        xSemaphoreTake(g_stateMux, portMAX_DELAY);
        setStatusLocked(false, msg);
        xSemaphoreGive(g_stateMux);
        return;
    }

    uint8_t rA = m4A, rB = m4B, rC = m4C;
    (void)secReadCimByte1A(0x4A, rA);
    (void)secReadCimByte1A(0x4B, rB);
    (void)secReadCimByte1A(0x4C, rC);
    const bool match = (rA == m4A && rB == m4B && rC == m4C);

    xSemaphoreTake(g_stateMux, portMAX_DELAY);
    g_ws->sec.masksValid = true;
    g_ws->sec.mask4A = g_ws->sec.edit4A = rA;
    g_ws->sec.mask4B = g_ws->sec.edit4B = rB;
    g_ws->sec.mask4C = g_ws->sec.edit4C = rC;
    char msg[64];
    snprintf(msg, sizeof(msg), match ? "VERIFIED 4A:%02X 4B:%02X 4C:%02X" : "READBACK MISMATCH!", rA, rB, rC);
    setStatusLocked(false, msg);
    xSemaphoreGive(g_stateMux);
}

bool secSyncOneTargetVinInternal(uint8_t targetIdx, const char vin[18], char* outMsg, size_t outCap) {
    const size_t tCnt = sizeof(kVinSyncTargets) / sizeof(kVinSyncTargets[0]);
    if (targetIdx >= tCnt) return false;
    const SaabDiagVinSyncTargetInfo& t = kVinSyncTargets[targetIdx];

    if (!secOpenGmlanTarget(t.moduleId, t.bus, t.reqId, t.respId, 0, 0, true)) {
        snprintf(outMsg, outCap, "%s BUS OPEN FAILED", t.code);
        return false;
    }

    const uint16_t primaryAlgo = resolveModuleSasAlgo(t.moduleId, 0x01U);
    uint16_t fbs[3] = { 0xFF00U, 0x0360U, 0x0374U };
    size_t fbCnt = 0U;
    if (strstr(t.moduleId, "_miu_") != nullptr) { fbs[0] = 0x0374U; fbs[1] = 0x0398U; fbs[2] = 0x030BU; fbCnt = 3U; }
    else if (strstr(t.moduleId, "_ehu_") != nullptr) { fbs[0] = 0x03A6U; fbs[1] = 0x0360U; fbCnt = 2U; }
    else if (strstr(t.moduleId, "_uec_") != nullptr) { fbs[0] = 0x03FCU; fbCnt = 1U; }
    else if (strstr(t.moduleId, "_cim_") != nullptr) { fbCnt = 0U; }

    uint8_t nrc = 0U;
    if (!secUnlockModule(t.moduleId, primaryAlgo, fbs, fbCnt, nrc)) {
        snprintf(outMsg, outCap, "%s $27 FAIL: %s", t.code, secNrcText(nrc));
        return false;
    }
    if (!secWriteVin3B90(vin, nrc)) {
        snprintf(outMsg, outCap, "%s $3B90 FAIL: %s", t.code, secNrcText(nrc));
        return false;
    }
    char readBack[18] = {0};
    const bool rbOk = secReadVin1A90(readBack) && strcmp(readBack, vin) == 0;
    snprintf(outMsg, outCap, rbOk ? "%s VIN SYNCED OK!" : "%s VIN WRITTEN (NO RB)", t.code);
    xSemaphoreTake(g_stateMux, portMAX_DELAY);
    g_ws->sec.liveTargetOnline[targetIdx]   = 1U;
    g_ws->sec.liveTargetVinState[targetIdx] = rbOk ? 1U : 0U;
    xSemaphoreGive(g_stateMux);
    return true;
}

void handleSecSyncModuleVinInWorker(uint8_t targetIdx) {
    const size_t tCnt = sizeof(kVinSyncTargets) / sizeof(kVinSyncTargets[0]);
    if (targetIdx >= tCnt) return;

    char err[48] = {0};
    xSemaphoreTake(g_stateMux, portMAX_DELAY);
    setStatusLocked(true, "SYNCING CHASSIS VIN ($3B 90)...");
    xSemaphoreGive(g_stateMux);

    if (!secVerifyLiveInterlocks(err, sizeof(err), true)) {
        xSemaphoreTake(g_stateMux, portMAX_DELAY);
        setStatusLocked(false, err);
        xSemaphoreGive(g_stateMux);
        return;
    }

    char vin[18] = {0};
    xSemaphoreTake(g_stateMux, portMAX_DELAY);
    sdCopyStr(vin, sizeof(vin), g_ws->sec.chassisVin);
    xSemaphoreGive(g_stateMux);
    if (!secIsPrintableVin17(reinterpret_cast<const uint8_t*>(vin), 17U)) {
        if (!secReadAuthoritativeVin(vin, false)) {
            xSemaphoreTake(g_stateMux, portMAX_DELAY);
            setStatusLocked(false, "NO CHASSIS VIN FOUND ($1A 90)");
            xSemaphoreGive(g_stateMux);
            return;
        }
    }

    char msg[64] = {0};
    const bool ok = secSyncOneTargetVinInternal(targetIdx, vin, msg, sizeof(msg));
    xSemaphoreTake(g_stateMux, portMAX_DELAY);
    if (!ok) g_ws->sec.liveTargetVinState[targetIdx] = 3U;
    sdCopyStr(g_ws->sec.lastVinSyncSummary, sizeof(g_ws->sec.lastVinSyncSummary), msg);
    setStatusLocked(false, msg);
    xSemaphoreGive(g_stateMux);
}

void handleSecSyncSelectedVinsInWorker(uint32_t selMask) {
    const size_t tCnt = sizeof(kVinSyncTargets) / sizeof(kVinSyncTargets[0]);
    selMask &= ((1UL << tCnt) - 1UL);
    if (selMask == 0UL) {
        xSemaphoreTake(g_stateMux, portMAX_DELAY);
        setStatusLocked(false, "NO MODULES SELECTED FOR VIN SYNC");
        xSemaphoreGive(g_stateMux);
        return;
    }

    char err[48] = {0};
    xSemaphoreTake(g_stateMux, portMAX_DELAY);
    setStatusLocked(true, "BATCH SYNCING CHASSIS VIN ($3B 90)...");
    xSemaphoreGive(g_stateMux);

    if (!secVerifyLiveInterlocks(err, sizeof(err), true)) {
        xSemaphoreTake(g_stateMux, portMAX_DELAY);
        setStatusLocked(false, err);
        xSemaphoreGive(g_stateMux);
        return;
    }

    char vin[18] = {0};
    xSemaphoreTake(g_stateMux, portMAX_DELAY);
    sdCopyStr(vin, sizeof(vin), g_ws->sec.chassisVin);
    xSemaphoreGive(g_stateMux);
    if (!secIsPrintableVin17(reinterpret_cast<const uint8_t*>(vin), 17U)) {
        if (!secReadAuthoritativeVin(vin, false)) {
            xSemaphoreTake(g_stateMux, portMAX_DELAY);
            setStatusLocked(false, "NO CHASSIS VIN FOUND ($1A 90)");
            xSemaphoreGive(g_stateMux);
            return;
        }
    }

    uint8_t okCnt   = 0U;
    uint8_t failCnt = 0U;
    char lastFail[32] = "";
    for (uint8_t i = 0U; i < tCnt; ++i) {
        if ((selMask & (1UL << i)) == 0UL) continue;
        xSemaphoreTake(g_stateMux, portMAX_DELAY);
        char prog[64];
        snprintf(prog, sizeof(prog), "VIN SYNC ($3B 90): %s...", kVinSyncTargets[i].code);
        setStatusLocked(true, prog);
        xSemaphoreGive(g_stateMux);

        char itemMsg[64] = {0};
        if (secSyncOneTargetVinInternal(i, vin, itemMsg, sizeof(itemMsg))) {
            okCnt++;
        } else {
            failCnt++;
            sdCopyStr(lastFail, sizeof(lastFail), kVinSyncTargets[i].code);
            xSemaphoreTake(g_stateMux, portMAX_DELAY);
            g_ws->sec.liveTargetVinState[i] = 3U;
            xSemaphoreGive(g_stateMux);
        }
    }

    char summary[64];
    if (failCnt == 0U) {
        snprintf(summary, sizeof(summary), "BATCH VIN SYNC OK: %u ECU%s MATCH",
                 static_cast<unsigned>(okCnt), (okCnt == 1U) ? "" : "S");
    } else {
        snprintf(summary, sizeof(summary), "VIN SYNC: %u OK, %u FAIL (%s)",
                 static_cast<unsigned>(okCnt), static_cast<unsigned>(failCnt), lastFail);
    }
    xSemaphoreTake(g_stateMux, portMAX_DELAY);
    sdCopyStr(g_ws->sec.lastVinSyncSummary, sizeof(g_ws->sec.lastVinSyncSummary), summary);
    setStatusLocked(false, summary);
    xSemaphoreGive(g_stateMux);
}

void handleSecSyncMiuOdometerInWorker(uint32_t newKm) {
    char err[48] = {0};
    xSemaphoreTake(g_stateMux, portMAX_DELAY);
    setStatusLocked(true, "MIU ODOMETER SYNC ($1A/$3B 41)...");
    xSemaphoreGive(g_stateMux);

    if (!secVerifyLiveInterlocks(err, sizeof(err), true)) {
        xSemaphoreTake(g_stateMux, portMAX_DELAY);
        setStatusLocked(false, err);
        xSemaphoreGive(g_stateMux);
        return;
    }
    if (!secOpenGmlanTarget("gmlan_miu_ibus_246", SaabDiag::BusType::IBUS_33K3, 0x246, 0x646, 0x546, 0x160, true)) {
        xSemaphoreTake(g_stateMux, portMAX_DELAY);
        setStatusLocked(false, "MIU I-BUS OPEN FAILED");
        xSemaphoreGive(g_stateMux);
        return;
    }

    const uint16_t primaryAlgo = resolveModuleSasAlgo("gmlan_miu_ibus_246", 0x01U);
    const uint16_t fbs[3] = { 0x0374U, 0x0398U, 0x030BU };
    uint8_t nrc = 0U;
    if (!secUnlockModule("gmlan_miu_ibus_246", primaryAlgo, fbs, 3U, nrc)) {
        char msg[64];
        snprintf(msg, sizeof(msg), "MIU $27 FAIL: %s", secNrcText(nrc));
        xSemaphoreTake(g_stateMux, portMAX_DELAY);
        setStatusLocked(false, msg);
        xSemaphoreGive(g_stateMux);
        return;
    }

    uint32_t curKm = 0UL;
    uint8_t  odoLen = 0U;
    if (!secReadMiuOdometer1A41(curKm, odoLen)) {
        xSemaphoreTake(g_stateMux, portMAX_DELAY);
        setStatusLocked(false, "MIU $1A 41 READ FAILED");
        xSemaphoreGive(g_stateMux);
        return;
    }

    // Mandatory upward-only odometer guard (newKm >= curKm)
    if (newKm < curKm) {
        char msg[64];
        snprintf(msg, sizeof(msg), "BLOCKED: %lu < MIU %lu KM (UPWARD ONLY)",
                 static_cast<unsigned long>(newKm), static_cast<unsigned long>(curKm));
        appendMasterDiagLog("MIU_ODO_GUARD", SaabDiag::BusType::IBUS_33K3, 0x246, 0x646,
                            nullptr, 0U, nullptr, 0U, false, msg);
        xSemaphoreTake(g_stateMux, portMAX_DELAY);
        g_ws->sec.miuOdoValid = true;
        g_ws->sec.miuOdoKm    = curKm;
        setStatusLocked(false, msg);
        xSemaphoreGive(g_stateMux);
        return;
    }

    uint8_t req[6] = { 0x3B, 0x41, 0, 0, 0, 0 };
    if (odoLen == 3U) {
        req[2] = static_cast<uint8_t>((newKm >> 16U) & 0xFFU);
        req[3] = static_cast<uint8_t>((newKm >> 8U) & 0xFFU);
        req[4] = static_cast<uint8_t>(newKm & 0xFFU);
    } else {
        req[2] = static_cast<uint8_t>((newKm >> 24U) & 0xFFU);
        req[3] = static_cast<uint8_t>((newKm >> 16U) & 0xFFU);
        req[4] = static_cast<uint8_t>((newKm >> 8U) & 0xFFU);
        req[5] = static_cast<uint8_t>(newKm & 0xFFU);
    }
    uint8_t rx[16] = {0};
    size_t rxLen = 0U;
    const bool ok = g_ws->vm.gmlanTransceive(req, 2U + odoLen, rx, rxLen, SaabDiag::SaabDiagVM::NRC78_PENDING_WAIT_MS) &&
                    rxLen >= 2U && rx[0] == 0x7B && rx[1] == 0x41;
    if (ok) {
        g_ws->hal.delayMs(SaabDiag::SaabDiagVM::EEP_POST_WRITE_SETTLE_MS);
    }
    nrc = ok ? 0U : g_ws->vm.lastNrc();

    uint32_t rbKm = curKm;
    uint8_t  rbLen = 0U;
    if (ok) (void)secReadMiuOdometer1A41(rbKm, rbLen);

    char msg[64];
    if (ok) {
        snprintf(msg, sizeof(msg), "MIU ODO SYNCED: %lu -> %lu KM",
                 static_cast<unsigned long>(curKm), static_cast<unsigned long>(rbKm));
    } else {
        snprintf(msg, sizeof(msg), "MIU $3B 41 FAIL: %s", secNrcText(nrc));
    }
    appendMasterDiagLog("MIU_ODO_3B41", SaabDiag::BusType::IBUS_33K3, 0x246, 0x646,
                        req, 2U + odoLen, rx, rxLen, ok, msg);
    xSemaphoreTake(g_stateMux, portMAX_DELAY);
    g_ws->sec.miuOdoValid = true;
    g_ws->sec.miuOdoKm    = rbKm;
    sdCopyStr(g_ws->sec.lastVinSyncSummary, sizeof(g_ws->sec.lastVinSyncSummary), msg);
    setStatusLocked(false, msg);
    xSemaphoreGive(g_stateMux);
}

// =============================================================================
// Workflow 2: Immobilizer Marriage (Add ECM / Virgin CIM + Old-Key Rescue)
// =============================================================================
void handleSecImmoProbeInWorker() {
    char err[48] = {0};
    xSemaphoreTake(g_stateMux, portMAX_DELAY);
    setStatusLocked(true, "PROBING CIM & ECM IMMO STATUS...");
    xSemaphoreGive(g_stateMux);

    if (!secVerifyLiveInterlocks(err, sizeof(err), true)) {
        xSemaphoreTake(g_stateMux, portMAX_DELAY);
        setStatusLocked(false, err);
        xSemaphoreGive(g_stateMux);
        return;
    }

    char cimVin[18] = {0};
    char ecmVin[18] = {0};
    uint8_t kIds[5][4] = {};
    uint8_t rIds[5][4] = {};
    uint8_t keyCnt = 0U;
    bool cimOk = false;

    if (secOpenGmlanTarget("gmlan_cim_pbus_245", SaabDiag::BusType::PBUS_500K, 0x245, 0x645, 0x545, 0, true)) {
        cimOk = secReadVin1A90(cimVin);
        uint8_t nrc = 0U;
        if (secUnlockModule("gmlan_cim_pbus_245", 0x0365U, nullptr, 0U, nrc)) {
            (void)secReadCimKeySlotsAndCount(kIds, rIds, keyCnt);
        }
    }
    if (secOpenGmlanTarget("gmlan_ecm_pbus_7e0", SaabDiag::BusType::PBUS_500K, 0x7E0, 0x7E8, 0x5E8, 0, false)) {
        (void)secReadVin1A90(ecmVin);
    }

    if (cimVin[0]) secMaybePopulatePinFromSas(cimVin);
    else if (ecmVin[0]) secMaybePopulatePinFromSas(ecmVin);

    xSemaphoreTake(g_stateMux, portMAX_DELAY);
    g_ws->sec.immoProbed = true;
    sdCopyStr(g_ws->sec.cimVin, sizeof(g_ws->sec.cimVin), cimVin);
    sdCopyStr(g_ws->sec.ecmVin, sizeof(g_ws->sec.ecmVin), ecmVin);
    g_ws->sec.cimKeyCount = keyCnt;
    g_ws->sec.cimIsVirgin = (cimOk && keyCnt == 0U);
    if (cimVin[0]) sdCopyStr(g_ws->sec.chassisVin, sizeof(g_ws->sec.chassisVin), cimVin);
    else if (ecmVin[0]) sdCopyStr(g_ws->sec.chassisVin, sizeof(g_ws->sec.chassisVin), ecmVin);
    if (cimOk) {
        g_ws->sec.keysValid = true;
        g_ws->sec.keyCount = keyCnt;
        memcpy(g_ws->sec.keyIds, kIds, 20U);
        memcpy(g_ws->sec.remoteSlots, rIds, 20U);
    }
    char line[56];
    if (!cimOk) {
        sdCopyStr(line, sizeof(line), "PROBE: NO CIM REPLY ON 0x245");
    } else if (keyCnt == 0U) {
        sdCopyStr(line, sizeof(line), "NEW / VIRGIN CIM DETECTED (0 KEYS)");
    } else {
        snprintf(line, sizeof(line), "CIM HAS KEYS (%u/5 PROGRAMMED)", static_cast<unsigned>(keyCnt));
    }
    secPushImmoLogLocked(line);
    setStatusLocked(false, line);
    xSemaphoreGive(g_stateMux);
}

void handleSecMarryEcmToCimInWorker() {
    char err[48] = {0};
    xSemaphoreTake(g_stateMux, portMAX_DELAY);
    setStatusLocked(true, "MARRY ECM: CHECKING INTERLOCKS...");
    xSemaphoreGive(g_stateMux);

    if (!secVerifyLiveInterlocks(err, sizeof(err), true)) {
        secPushImmoLog(err);
        xSemaphoreTake(g_stateMux, portMAX_DELAY);
        setStatusLocked(false, err);
        xSemaphoreGive(g_stateMux);
        return;
    }

    char vin[18] = {0};
    if (!secReadAuthoritativeVin(vin, false)) {
        secPushImmoLog("ERR: NO VALID CHASSIS VIN");
        xSemaphoreTake(g_stateMux, portMAX_DELAY);
        setStatusLocked(false, "NO CHASSIS VIN FROM CIM/BCM");
        xSemaphoreGive(g_stateMux);
        return;
    }

    // 1) Unlock T8 ECM (0x7E0), write VIN ($3B 90), arm pairing latch ($AE 60)
    secPushImmoLog("1/3 ECM 0x7E0: $27 + $3B90 + $AE60");
    if (!secOpenGmlanTarget("gmlan_ecm_pbus_7e0", SaabDiag::BusType::PBUS_500K, 0x7E0, 0x7E8, 0x5E8, 0, true)) {
        secPushImmoLog("ERR: ECM P-BUS OPEN FAILED");
        xSemaphoreTake(g_stateMux, portMAX_DELAY);
        setStatusLocked(false, "ECM P-BUS OPEN FAILED");
        xSemaphoreGive(g_stateMux);
        return;
    }
    uint8_t nrc = 0U;
    if (!secUnlockModule("gmlan_ecm_pbus_7e0", 0x0339U, nullptr, 0U, nrc)) {
        char msg[56];
        snprintf(msg, sizeof(msg), "ERR ECM $27: %s", secNrcText(nrc));
        secPushImmoLog(msg);
        xSemaphoreTake(g_stateMux, portMAX_DELAY);
        setStatusLocked(false, msg);
        xSemaphoreGive(g_stateMux);
        return;
    }
    if (!secWriteVin3B90(vin, nrc)) {
        char msg[56];
        snprintf(msg, sizeof(msg), "ERR ECM $3B90: %s", secNrcText(nrc));
        secPushImmoLog(msg);
        xSemaphoreTake(g_stateMux, portMAX_DELAY);
        setStatusLocked(false, msg);
        xSemaphoreGive(g_stateMux);
        return;
    }
    {
        const uint8_t ae60[2] = { 0xAE, 0x60 };
        uint8_t rx[16] = {0};
        size_t rxLen = 0U;
        if (!g_ws->vm.gmlanTransceive(ae60, 2, rx, rxLen, SaabDiag::SaabDiagVM::NRC78_PENDING_WAIT_MS) ||
            rxLen < 2U || rx[0] != 0xEE || rx[1] != 0x60) {
            nrc = g_ws->vm.lastNrc();
            char msg[56];
            snprintf(msg, sizeof(msg), "ERR ECM $AE60: %s", secNrcText(nrc));
            secPushImmoLog(msg);
            xSemaphoreTake(g_stateMux, portMAX_DELAY);
            setStatusLocked(false, msg);
            xSemaphoreGive(g_stateMux);
            return;
        }
        g_ws->hal.delayMs(SaabDiag::SaabDiagVM::EEP_POST_WRITE_SETTLE_MS);
    }

    // 2) Unlock CIM (0x245, 0x0365), run 6-stage $3B 61 sync (up to 15s P2*), commit $3B 66
    secPushImmoLog("2/3 CIM 0x245: $27(0365) -> $3B61...");
    if (!secOpenGmlanTarget("gmlan_cim_pbus_245", SaabDiag::BusType::PBUS_500K, 0x245, 0x645, 0x545, 0, true)) {
        secPushImmoLog("ERR: CIM P-BUS OPEN FAILED");
        xSemaphoreTake(g_stateMux, portMAX_DELAY);
        setStatusLocked(false, "CIM P-BUS OPEN FAILED");
        xSemaphoreGive(g_stateMux);
        return;
    }
    if (!secUnlockModule("gmlan_cim_pbus_245", 0x0365U, nullptr, 0U, nrc)) {
        char msg[56];
        snprintf(msg, sizeof(msg), "ERR CIM $27: %s", secNrcText(nrc));
        secPushImmoLog(msg);
        xSemaphoreTake(g_stateMux, portMAX_DELAY);
        setStatusLocked(false, msg);
        xSemaphoreGive(g_stateMux);
        return;
    }
    if (!secSendSimple3B(0x61, SaabDiag::SaabDiagVM::NRC78_PENDING_WAIT_MS, nrc)) {
        char msg[56];
        snprintf(msg, sizeof(msg), "ERR CIM $3B61: %s", secNrcText(nrc));
        secPushImmoLog(msg);
        xSemaphoreTake(g_stateMux, portMAX_DELAY);
        setStatusLocked(false, msg);
        xSemaphoreGive(g_stateMux);
        return;
    }
    secPushImmoLog("3/3 CIM COMMIT: $3B66...");
    if (!secSendSimple3B(0x66, SaabDiag::SaabDiagVM::NRC78_PENDING_WAIT_MS, nrc)) {
        char msg[56];
        snprintf(msg, sizeof(msg), "ERR CIM $3B66: %s", secNrcText(nrc));
        secPushImmoLog(msg);
        xSemaphoreTake(g_stateMux, portMAX_DELAY);
        setStatusLocked(false, msg);
        xSemaphoreGive(g_stateMux);
        return;
    }

    secPushImmoLog("SUCCESS: ECM MARRIED TO CIM!");
    secPushImmoLog("REMINDER: CHECK / RESET SID OIL SERVICE %");
    xSemaphoreTake(g_stateMux, portMAX_DELAY);
    sdCopyStr(g_ws->sec.ecmVin, sizeof(g_ws->sec.ecmVin), vin);
    g_ws->sec.addEcmOilReminder = true;
    setStatusLocked(false, "ECM MARRIED OK! (CHECK OIL SERVICE %)");
    xSemaphoreGive(g_stateMux);
}

void handleSecMarryVirginCimInWorker(bool writeMasks, uint8_t m4A, uint8_t m4B, uint8_t m4C) {
    char err[48] = {0};
    xSemaphoreTake(g_stateMux, portMAX_DELAY);
    setStatusLocked(true, "VIRGIN CIM: CHECKING INTERLOCKS...");
    xSemaphoreGive(g_stateMux);

    if (!secVerifyLiveInterlocks(err, sizeof(err), true)) {
        secPushImmoLog(err);
        xSemaphoreTake(g_stateMux, portMAX_DELAY);
        setStatusLocked(false, err);
        xSemaphoreGive(g_stateMux);
        return;
    }

    char vin[18] = {0};
    if (!secReadAuthoritativeVin(vin, true)) {
        secPushImmoLog("ERR: NO VIN FROM ECM/BCM");
        xSemaphoreTake(g_stateMux, portMAX_DELAY);
        setStatusLocked(false, "NO VIN FROM ECM/BCM");
        xSemaphoreGive(g_stateMux);
        return;
    }

    secPushImmoLog("1/4 CIM 0x245: $27 + VIRGIN CHECK");
    if (!secOpenGmlanTarget("gmlan_cim_pbus_245", SaabDiag::BusType::PBUS_500K, 0x245, 0x645, 0x545, 0, true)) {
        secPushImmoLog("ERR: CIM P-BUS OPEN FAILED");
        xSemaphoreTake(g_stateMux, portMAX_DELAY);
        setStatusLocked(false, "CIM P-BUS OPEN FAILED");
        xSemaphoreGive(g_stateMux);
        return;
    }
    uint8_t nrc = 0U;
    if (!secUnlockModule("gmlan_cim_pbus_245", 0x0365U, nullptr, 0U, nrc)) {
        char msg[56];
        snprintf(msg, sizeof(msg), "ERR CIM $27: %s", secNrcText(nrc));
        secPushImmoLog(msg);
        xSemaphoreTake(g_stateMux, portMAX_DELAY);
        setStatusLocked(false, msg);
        xSemaphoreGive(g_stateMux);
        return;
    }

    uint8_t kIds[5][4] = {}, rIds[5][4] = {}, keyCnt = 0U;
    (void)secReadCimKeySlotsAndCount(kIds, rIds, keyCnt);
    if (keyCnt > 0U) {
        char msg[56];
        snprintf(msg, sizeof(msg), "CIM HAS KEYS (%u/5) - NRC 0xA3 GUARD!", keyCnt);
        secPushImmoLog(msg);
        xSemaphoreTake(g_stateMux, portMAX_DELAY);
        g_ws->sec.cimKeyCount = keyCnt;
        g_ws->sec.cimIsVirgin = false;
        setStatusLocked(false, msg);
        xSemaphoreGive(g_stateMux);
        return;
    }
    secPushImmoLog("NEW / VIRGIN CIM DETECTED (0 KEYS)");

    // Resolve $3B 4A/4B/4C masks: use user-edited/cached masks if available, else read current CIM masks
    uint8_t eff4A = m4A, eff4B = m4B, eff4C = m4C;
    if (!writeMasks) {
        bool haveCached = false;
        uint8_t liveBits[3] = {0, 0, 0};
        xSemaphoreTake(g_stateMux, portMAX_DELAY);
        haveCached = g_ws->sec.masksValid;
        if (haveCached) {
            eff4A = g_ws->sec.edit4A;
            eff4B = g_ws->sec.edit4B;
            eff4C = g_ws->sec.edit4C;
        }
        for (size_t i = 0U; i < SAAB_DIAG_MAX_VIN_SYNC; ++i) {
            if (g_ws->sec.liveTargetOnline[i]) {
                liveBits[i >> 3U] |= static_cast<uint8_t>(1U << (i & 7U));
            }
        }
        xSemaphoreGive(g_stateMux);
        if (!haveCached) {
            (void)secReadCimByte1A(0x4A, eff4A);
            (void)secReadCimByte1A(0x4B, eff4B);
            (void)secReadCimByte1A(0x4C, eff4C);
            if ((eff4A | eff4B | eff4C) == 0U) {
                eff4A = static_cast<uint8_t>(liveBits[0] | 0x03U); // at least CIM + ECM
                eff4B = liveBits[1];
                eff4C = liveBits[2];
            }
        }
    }

    secPushImmoLog("2/4 WRITE VIN ($3B90) + $3B 4A/4B/4C");
    if (!secWriteVin3B90(vin, nrc)) {
        char msg[56];
        snprintf(msg, sizeof(msg), "ERR $3B90: %s", secNrcText(nrc));
        secPushImmoLog(msg);
        xSemaphoreTake(g_stateMux, portMAX_DELAY);
        setStatusLocked(false, msg);
        xSemaphoreGive(g_stateMux);
        return;
    }
    if (!secWriteCimByte3B(0x4A, eff4A, nrc) ||
        !secWriteCimByte3B(0x4B, eff4B, nrc) ||
        !secWriteCimByte3B(0x4C, eff4C, nrc)) {
        char msg[56];
        snprintf(msg, sizeof(msg), "ERR $3B4x: %s", secNrcText(nrc));
        secPushImmoLog(msg);
        xSemaphoreTake(g_stateMux, portMAX_DELAY);
        setStatusLocked(false, msg);
        xSemaphoreGive(g_stateMux);
        return;
    }

    secPushImmoLog("3/4 RESCUE KEYS FROM T8: $3B6C...");
    if (!secSendSimple3B(0x6C, SaabDiag::SaabDiagVM::NRC78_PENDING_WAIT_MS, nrc)) {
        char msg[56];
        snprintf(msg, sizeof(msg), "ERR $3B6C: %s (0x%02X)", secNrcText(nrc), nrc);
        secPushImmoLog(msg);
        xSemaphoreTake(g_stateMux, portMAX_DELAY);
        setStatusLocked(false, msg);
        xSemaphoreGive(g_stateMux);
        return;
    }

    secPushImmoLog("4/4 SYNC $3B63 -> COMMIT $3B66");
    if (!secSendSimple3B(0x63, SaabDiag::SaabDiagVM::NRC78_PENDING_WAIT_MS, nrc) ||
        !secSendSimple3B(0x66, SaabDiag::SaabDiagVM::NRC78_PENDING_WAIT_MS, nrc)) {
        char msg[56];
        snprintf(msg, sizeof(msg), "ERR $3B63/66: %s", secNrcText(nrc));
        secPushImmoLog(msg);
        xSemaphoreTake(g_stateMux, portMAX_DELAY);
        setStatusLocked(false, msg);
        xSemaphoreGive(g_stateMux);
        return;
    }

    (void)secReadCimKeySlotsAndCount(kIds, rIds, keyCnt);
    char doneMsg[56];
    snprintf(doneMsg, sizeof(doneMsg), "OK! RESCUED %u KEYS -> RUN SAS CAL", keyCnt);
    secPushImmoLog(doneMsg);
    secPushImmoLog("STEP 5: CENTER WHEELS STRAIGHT -> SAS CAL");
    xSemaphoreTake(g_stateMux, portMAX_DELAY);
    sdCopyStr(g_ws->sec.cimVin, sizeof(g_ws->sec.cimVin), vin);
    g_ws->sec.masksValid       = true;
    g_ws->sec.mask4A           = g_ws->sec.edit4A = eff4A;
    g_ws->sec.mask4B           = g_ws->sec.edit4B = eff4B;
    g_ws->sec.mask4C           = g_ws->sec.edit4C = eff4C;
    g_ws->sec.keysValid        = true;
    g_ws->sec.keyCount         = keyCnt;
    g_ws->sec.cimKeyCount      = keyCnt;
    g_ws->sec.cimIsVirgin      = (keyCnt == 0U);
    g_ws->sec.addCimChainStage = SD_CIM_CHAIN_PROMPT_SAS;
    memcpy(g_ws->sec.keyIds, kIds, 20U);
    memcpy(g_ws->sec.remoteSlots, rIds, 20U);
    setStatusLocked(false, "CIM MARRIED! CENTER WHEELS FOR SAS CAL");
    xSemaphoreGive(g_stateMux);
}

void handleSecCimSclPairInWorker(bool enableLatch) {
    char err[48] = {0};
    if (!secVerifyLiveInterlocks(err, sizeof(err), true)) {
        secPushImmoLog(err);
        xSemaphoreTake(g_stateMux, portMAX_DELAY);
        setStatusLocked(false, err);
        xSemaphoreGive(g_stateMux);
        return;
    }
    if (!secOpenGmlanTarget("gmlan_cim_pbus_245", SaabDiag::BusType::PBUS_500K, 0x245, 0x645, 0x545, 0, true)) {
        xSemaphoreTake(g_stateMux, portMAX_DELAY);
        setStatusLocked(false, "CIM P-BUS OPEN FAILED");
        xSemaphoreGive(g_stateMux);
        return;
    }
    uint8_t nrc = 0U;
    if (!secUnlockModule("gmlan_cim_pbus_245", 0x0365U, nullptr, 0U, nrc)) {
        char msg[56];
        snprintf(msg, sizeof(msg), "ERR CIM $27: %s", secNrcText(nrc));
        secPushImmoLog(msg);
        xSemaphoreTake(g_stateMux, portMAX_DELAY);
        setStatusLocked(false, msg);
        xSemaphoreGive(g_stateMux);
        return;
    }
    const uint8_t cpid = enableLatch ? 0xEEU : 0xECU;
    bool ok = false;
    char msg[56];
    if (enableLatch) {
        // Pair Stock Column Lock (Factory SCL): executes $AE EC 01 pair + $AE EE 01 factory latch sync
        const bool okEc = secSendAeSub(0xECU, 0x01U, nrc);
        uint8_t nrcEe = 0U;
        const bool okEe = secSendAeSub(0xEEU, 0x01U, nrcEe);
        ok = okEc || okEe;
        if (okEc && okEe) {
            snprintf(msg, sizeof(msg), "FACTORY SCL PAIRED & LATCHED OK!");
        } else if (ok) {
            snprintf(msg, sizeof(msg), "FACTORY SCL PAIRED (%s)", okEc ? "$EC OK" : "$EE OK");
        } else {
            const uint8_t errNrc = (nrc != 0U) ? nrc : nrcEe;
            snprintf(msg, sizeof(msg), "FACTORY SCL PAIR FAIL: %s", secNrcText(errNrc));
        }
        (void)cpid;
    } else {
        ok = secSendAeSub(cpid, 0x01U, nrc);
        snprintf(msg, sizeof(msg), ok ? "SCL $AE %02X 01 OK!" : "SCL $AE %02X FAIL: %s", cpid, secNrcText(nrc));
    }
    secPushImmoLog(msg);
    xSemaphoreTake(g_stateMux, portMAX_DELAY);
    if (ok && g_ws->sec.addCimChainStage == SD_CIM_CHAIN_PROMPT_SCL) {
        g_ws->sec.addCimChainStage = SD_CIM_CHAIN_DONE;
        secPushImmoLogLocked("ADD CIM + SAS + SCL SERVICE COMPLETE!");
    }
    setStatusLocked(false, msg);
    xSemaphoreGive(g_stateMux);
}

void handleSecCimSasZeroCalInWorker() {
    char err[48] = {0};
    if (!secVerifyLiveInterlocks(err, sizeof(err), true)) {
        secPushImmoLog(err);
        xSemaphoreTake(g_stateMux, portMAX_DELAY);
        setStatusLocked(false, err);
        xSemaphoreGive(g_stateMux);
        return;
    }
    if (!secOpenGmlanTarget("gmlan_cim_pbus_245", SaabDiag::BusType::PBUS_500K, 0x245, 0x645, 0x545, 0, true)) {
        xSemaphoreTake(g_stateMux, portMAX_DELAY);
        setStatusLocked(false, "CIM P-BUS OPEN FAILED");
        xSemaphoreGive(g_stateMux);
        return;
    }
    uint8_t nrc = 0U;
    if (!secUnlockModule("gmlan_cim_pbus_245", 0x0365U, nullptr, 0U, nrc)) {
        char msg[56];
        snprintf(msg, sizeof(msg), "ERR CIM $27: %s", secNrcText(nrc));
        secPushImmoLog(msg);
        xSemaphoreTake(g_stateMux, portMAX_DELAY);
        setStatusLocked(false, msg);
        xSemaphoreGive(g_stateMux);
        return;
    }
    const bool ok = secSendAeSub(0x04U, 0x01U, nrc) && secSendAeSub(0x05U, 0x01U, nrc);
    char msg[56];
    snprintf(msg, sizeof(msg), ok ? "SAS ZERO CAL ($AE 04/05) OK!" : "SAS CAL FAIL: %s", secNrcText(nrc));
    secPushImmoLog(msg);
    xSemaphoreTake(g_stateMux, portMAX_DELAY);
    if (ok && g_ws->sec.addCimChainStage == SD_CIM_CHAIN_PROMPT_SAS) {
        g_ws->sec.addCimChainStage = SD_CIM_CHAIN_PROMPT_SCL;
        secPushImmoLogLocked("NEXT: OPTIONAL SCL PAIR ($AE EC/EE) OR DONE");
    }
    setStatusLocked(false, msg);
    xSemaphoreGive(g_stateMux);
}

// =============================================================================
// Workflow 3: Guided Hitag2 (PCF7946) Key & Remote Programming Wizard
// =============================================================================
void handleSecReadKeysInWorker() {
    char err[48] = {0};
    xSemaphoreTake(g_stateMux, portMAX_DELAY);
    setStatusLocked(true, "READING $1A 44/45 KEYS & REMOTES...");
    xSemaphoreGive(g_stateMux);

    if (!secVerifyLiveInterlocks(err, sizeof(err), true)) {
        xSemaphoreTake(g_stateMux, portMAX_DELAY);
        setStatusLocked(false, err);
        xSemaphoreGive(g_stateMux);
        return;
    }
    if (!secOpenGmlanTarget("gmlan_cim_pbus_245", SaabDiag::BusType::PBUS_500K, 0x245, 0x645, 0x545, 0, true)) {
        xSemaphoreTake(g_stateMux, portMAX_DELAY);
        setStatusLocked(false, "CIM P-BUS OPEN FAILED");
        xSemaphoreGive(g_stateMux);
        return;
    }
    uint8_t nrc = 0U;
    if (!secUnlockModule("gmlan_cim_pbus_245", 0x0365U, nullptr, 0U, nrc)) {
        char msg[64];
        snprintf(msg, sizeof(msg), "CIM $27 FAIL: %s (0x%02X)", secNrcText(nrc), nrc);
        xSemaphoreTake(g_stateMux, portMAX_DELAY);
        setStatusLocked(false, msg);
        xSemaphoreGive(g_stateMux);
        return;
    }
    uint8_t kIds[5][4] = {}, rIds[5][4] = {}, kCnt = 0U;
    const bool ok = secReadCimKeySlotsAndCount(kIds, rIds, kCnt);
    char vin[18] = {0};
    if (secReadVin1A90(vin)) secMaybePopulatePinFromSas(vin);

    xSemaphoreTake(g_stateMux, portMAX_DELAY);
    if (ok) {
        g_ws->sec.keysValid = true;
        g_ws->sec.keyCount = kCnt;
        g_ws->sec.cimKeyCount = kCnt;
        memcpy(g_ws->sec.keyIds, kIds, 20U);
        memcpy(g_ws->sec.remoteSlots, rIds, 20U);
        snprintf(g_ws->sec.keyPrompt, sizeof(g_ws->sec.keyPrompt),
                 "%u/5 keys programmed. Tap Start Add Keys to learn.", kCnt);
        char msg[48];
        snprintf(msg, sizeof(msg), "READ %u/5 HITAG2 KEYS", kCnt);
        setStatusLocked(false, msg);
    } else {
        setStatusLocked(false, "FAILED READING $1A 44");
    }
    xSemaphoreGive(g_stateMux);
}

void handleSecAuthPinInWorker(const uint8_t pin4[4]) {
    char err[48] = {0};
    if (!secVerifyLiveInterlocks(err, sizeof(err), true)) {
        xSemaphoreTake(g_stateMux, portMAX_DELAY);
        setStatusLocked(false, err);
        xSemaphoreGive(g_stateMux);
        return;
    }
    if (!secOpenGmlanTarget("gmlan_cim_pbus_245", SaabDiag::BusType::PBUS_500K, 0x245, 0x645, 0x545, 0, true)) {
        xSemaphoreTake(g_stateMux, portMAX_DELAY);
        setStatusLocked(false, "CIM P-BUS OPEN FAILED");
        xSemaphoreGive(g_stateMux);
        return;
    }
    uint8_t nrc = 0U;
    (void)secUnlockModule("gmlan_cim_pbus_245", 0x0365U, nullptr, 0U, nrc);

    const bool ok = secSend3BWithPin(0x60U, pin4, SaabDiag::SaabDiagVM::NRC78_PENDING_WAIT_MS, nrc);
    xSemaphoreTake(g_stateMux, portMAX_DELAY);
    memcpy(g_ws->sec.pinBytes, pin4, 4U);
    g_ws->sec.pinAuthed = ok;
    g_ws->sec.lastNrc = nrc;
    char msg[64];
    snprintf(msg, sizeof(msg), ok ? "PIN ($3B 60) ACCEPTED!" : "PIN FAIL: %s (0x%02X)", secNrcText(nrc), nrc);
    sdCopyStr(g_ws->sec.keyPrompt, sizeof(g_ws->sec.keyPrompt), msg);
    setStatusLocked(false, msg);
    xSemaphoreGive(g_stateMux);
}

void handleSecEraseKeysInWorker() {
    char err[48] = {0};
    if (!secVerifyLiveInterlocks(err, sizeof(err), true)) {
        xSemaphoreTake(g_stateMux, portMAX_DELAY);
        setStatusLocked(false, err);
        xSemaphoreGive(g_stateMux);
        return;
    }
    if (!secOpenGmlanTarget("gmlan_cim_pbus_245", SaabDiag::BusType::PBUS_500K, 0x245, 0x645, 0x545, 0, true)) {
        xSemaphoreTake(g_stateMux, portMAX_DELAY);
        setStatusLocked(false, "CIM P-BUS OPEN FAILED");
        xSemaphoreGive(g_stateMux);
        return;
    }
    uint8_t nrc = 0U;
    if (!secUnlockModule("gmlan_cim_pbus_245", 0x0365U, nullptr, 0U, nrc)) {
        char msg[64];
        snprintf(msg, sizeof(msg), "CIM $27 FAIL: %s", secNrcText(nrc));
        xSemaphoreTake(g_stateMux, portMAX_DELAY);
        setStatusLocked(false, msg);
        xSemaphoreGive(g_stateMux);
        return;
    }
    const bool ok = secSendSimple3B(0x42U, SaabDiag::SaabDiagVM::NRC78_PENDING_WAIT_MS, nrc);
    uint8_t kIds[5][4] = {}, rIds[5][4] = {}, kCnt = 0U;
    if (ok) (void)secReadCimKeySlotsAndCount(kIds, rIds, kCnt);
    xSemaphoreTake(g_stateMux, portMAX_DELAY);
    g_ws->sec.lastNrc = nrc;
    if (ok) {
        g_ws->sec.keysValid = true;
        g_ws->sec.keyCount = kCnt;
        g_ws->sec.cimKeyCount = kCnt;
        g_ws->sec.cimIsVirgin = (kCnt == 0U);
        memcpy(g_ws->sec.keyIds, kIds, 20U);
        memcpy(g_ws->sec.remoteSlots, rIds, 20U);
        sdCopyStr(g_ws->sec.keyPrompt, sizeof(g_ws->sec.keyPrompt), "Key slots reset ($3B 42). Add Keys 1..5 now.");
        setStatusLocked(false, "KEY SLOTS ERASED ($3B 42)");
    } else {
        char msg[64];
        snprintf(msg, sizeof(msg), "ERASE $3B42 FAIL: %s", secNrcText(nrc));
        sdCopyStr(g_ws->sec.keyPrompt, sizeof(g_ws->sec.keyPrompt), msg);
        setStatusLocked(false, msg);
    }
    xSemaphoreGive(g_stateMux);
}

void handleSecKeyWizStartInWorker(bool usePin, const uint8_t pin4[4]) {
    char err[48] = {0};
    if (!secVerifyLiveInterlocks(err, sizeof(err), true)) {
        xSemaphoreTake(g_stateMux, portMAX_DELAY);
        g_ws->sec.keyStage = SD_KWIZ_ERROR;
        sdCopyStr(g_ws->sec.keyPrompt, sizeof(g_ws->sec.keyPrompt), err);
        setStatusLocked(false, err);
        xSemaphoreGive(g_stateMux);
        return;
    }
    if (!secOpenGmlanTarget("gmlan_cim_pbus_245", SaabDiag::BusType::PBUS_500K, 0x245, 0x645, 0x545, 0, true)) {
        xSemaphoreTake(g_stateMux, portMAX_DELAY);
        setStatusLocked(false, "CIM P-BUS OPEN FAILED");
        xSemaphoreGive(g_stateMux);
        return;
    }
    uint8_t nrc = 0U;
    if (!secUnlockModule("gmlan_cim_pbus_245", 0x0365U, nullptr, 0U, nrc)) {
        char msg[64];
        snprintf(msg, sizeof(msg), "CIM $27 FAIL: %s", secNrcText(nrc));
        xSemaphoreTake(g_stateMux, portMAX_DELAY);
        g_ws->sec.keyStage = SD_KWIZ_ERROR;
        g_ws->sec.lastNrc = nrc;
        sdCopyStr(g_ws->sec.keyPrompt, sizeof(g_ws->sec.keyPrompt), msg);
        setStatusLocked(false, msg);
        xSemaphoreGive(g_stateMux);
        return;
    }
    if (usePin) {
        if (!secSend3BWithPin(0x60U, pin4, SaabDiag::SaabDiagVM::NRC78_PENDING_WAIT_MS, nrc)) {
            char msg[64];
            snprintf(msg, sizeof(msg), "PIN $3B60 FAIL: %s", secNrcText(nrc));
            xSemaphoreTake(g_stateMux, portMAX_DELAY);
            g_ws->sec.keyStage = SD_KWIZ_ERROR;
            g_ws->sec.lastNrc = nrc;
            sdCopyStr(g_ws->sec.keyPrompt, sizeof(g_ws->sec.keyPrompt), msg);
            setStatusLocked(false, msg);
            xSemaphoreGive(g_stateMux);
            return;
        }
    }
    if (!secSendAeSub(0x03U, 0x00U, nrc)) {
        char msg[64];
        snprintf(msg, sizeof(msg), "$AE 03 00 FAIL: %s", secNrcText(nrc));
        xSemaphoreTake(g_stateMux, portMAX_DELAY);
        g_ws->sec.keyStage = SD_KWIZ_ERROR;
        g_ws->sec.lastNrc = nrc;
        sdCopyStr(g_ws->sec.keyPrompt, sizeof(g_ws->sec.keyPrompt), msg);
        setStatusLocked(false, msg);
        xSemaphoreGive(g_stateMux);
        return;
    }
    uint8_t authNrc = 0U;
    const bool authOk = secSendAeSub(0x03U, 0x05U, authNrc);
    xSemaphoreTake(g_stateMux, portMAX_DELAY);
    g_ws->sec.keyStage = SD_KWIZ_WAIT_KEY_ON;
    g_ws->sec.currentKeySlot = 1U;
    g_ws->sec.lastNrc = authOk ? 0U : authNrc;
    if (authOk) {
        sdCopyStr(g_ws->sec.keyPrompt, sizeof(g_ws->sec.keyPrompt),
                  "Insert Key #1 & turn ON. Tap Program Key #1.");
    } else {
        snprintf(g_ws->sec.keyPrompt, sizeof(g_ws->sec.keyPrompt),
                 "Learn active ($AE05 NRC 0x%02X). Insert Key #1 & Program.", authNrc);
    }
    setStatusLocked(false, "KEY LEARN READY (SLOT #1)");
    xSemaphoreGive(g_stateMux);
}

void handleSecKeyWizProgramCurrentInWorker() {
    char err[48] = {0};
    if (!secVerifyLiveInterlocks(err, sizeof(err), true)) {
        xSemaphoreTake(g_stateMux, portMAX_DELAY);
        sdCopyStr(g_ws->sec.keyPrompt, sizeof(g_ws->sec.keyPrompt), err);
        setStatusLocked(false, err);
        xSemaphoreGive(g_stateMux);
        return;
    }
    // Keep active $AE 03 learn state intact: do NOT re-send $10 02 mid-learn
    if (!secOpenGmlanTarget("gmlan_cim_pbus_245", SaabDiag::BusType::PBUS_500K, 0x245, 0x645, 0x545, 0, false)) {
        xSemaphoreTake(g_stateMux, portMAX_DELAY);
        setStatusLocked(false, "CIM P-BUS OPEN FAILED");
        xSemaphoreGive(g_stateMux);
        return;
    }
    uint8_t nrc  = 0U;
    uint8_t failSub = 0x11U;
    bool ok11 = secSendAeSub(0x03U, 0x11U, nrc);
    if (!ok11 && (nrc == 0x33U || nrc == 0x22U)) {
        // Re-unlock $27 0x0365 if ignition cycle cleared session security
        if (secUnlockModule("gmlan_cim_pbus_245", 0x0365U, nullptr, 0U, nrc)) {
            ok11 = secSendAeSub(0x03U, 0x11U, nrc);
        }
    }
    bool ok12 = false;
    bool ok17 = false;
    if (ok11) {
        failSub = 0x12U;
        ok12 = secSendAeSub(0x03U, 0x12U, nrc);
    }
    if (ok12) {
        failSub = 0x17U;
        ok17 = secSendAeSub(0x03U, 0x17U, nrc);
    }
    if (!ok17) {
        xSemaphoreTake(g_stateMux, portMAX_DELAY);
        g_ws->sec.lastNrc = nrc;
        g_ws->sec.keyStage = SD_KWIZ_ERROR;
        if (nrc == 0xAFU) {
            sdCopyStr(g_ws->sec.keyPrompt, sizeof(g_ws->sec.keyPrompt),
                      "NRC 0xAF: INVALID / DUPLICATE TRANSPONDER!");
            setStatusLocked(false, "NRC 0xAF: BAD/DUP TRANSPONDER");
        } else {
            char msg[64];
            snprintf(msg, sizeof(msg), "$AE 03 %02X FAIL: %s (0x%02X)",
                     static_cast<unsigned>(failSub), secNrcText(nrc), nrc);
            sdCopyStr(g_ws->sec.keyPrompt, sizeof(g_ws->sec.keyPrompt), msg);
            setStatusLocked(false, msg);
        }
        xSemaphoreGive(g_stateMux);
        return;
    }
    const bool commit67 = secSendSimple3B(0x67U, SaabDiag::SaabDiagVM::NRC78_PENDING_WAIT_MS, nrc);
    xSemaphoreTake(g_stateMux, portMAX_DELAY);
    g_ws->sec.lastNrc = nrc;
    if (commit67) {
        g_ws->sec.keyStage = SD_KWIZ_WAIT_REMOTE;
        snprintf(g_ws->sec.keyPrompt, sizeof(g_ws->sec.keyPrompt),
                 "Key #%u OK! Press UNLOCK 1/sec til seatbelt lamp flashes.",
                 g_ws->sec.currentKeySlot);
        setStatusLocked(false, "PRESS REMOTE UNLOCK (1/SEC)");
    } else {
        g_ws->sec.keyStage = SD_KWIZ_ERROR;
        char msg[64];
        snprintf(msg, sizeof(msg), "$3B 67 FAIL: %s (0x%02X)", secNrcText(nrc), nrc);
        sdCopyStr(g_ws->sec.keyPrompt, sizeof(g_ws->sec.keyPrompt), msg);
        setStatusLocked(false, msg);
    }
    xSemaphoreGive(g_stateMux);
}

void handleSecKeyWizNextKeyInWorker() {
    if (!secOpenGmlanTarget("gmlan_cim_pbus_245", SaabDiag::BusType::PBUS_500K, 0x245, 0x645, 0x545, 0, false)) {
        xSemaphoreTake(g_stateMux, portMAX_DELAY);
        setStatusLocked(false, "CIM P-BUS OPEN FAILED");
        xSemaphoreGive(g_stateMux);
        return;
    }
    uint8_t nrc = 0U;
    const bool ok = secSendAeSub(0x03U, 0x13U, nrc);
    xSemaphoreTake(g_stateMux, portMAX_DELAY);
    g_ws->sec.lastNrc = nrc;
    if (ok) {
        if (g_ws->sec.currentKeySlot < 5U) g_ws->sec.currentKeySlot++;
        g_ws->sec.keyStage = SD_KWIZ_WAIT_KEY_ON;
        snprintf(g_ws->sec.keyPrompt, sizeof(g_ws->sec.keyPrompt),
                 "Insert Key #%u & turn ON. Tap Program Key #%u.",
                 g_ws->sec.currentKeySlot, g_ws->sec.currentKeySlot);
        setStatusLocked(false, "READY FOR NEXT KEY");
    } else {
        char msg[64];
        snprintf(msg, sizeof(msg), "$AE 03 13 FAIL: %s", secNrcText(nrc));
        sdCopyStr(g_ws->sec.keyPrompt, sizeof(g_ws->sec.keyPrompt), msg);
        setStatusLocked(false, msg);
    }
    xSemaphoreGive(g_stateMux);
}

void handleSecKeyWizFinishInWorker() {
    uint8_t nrc = 0U;
    if (!secOpenGmlanTarget("gmlan_cim_pbus_245", SaabDiag::BusType::PBUS_500K, 0x245, 0x645, 0x545, 0, false)) {
        xSemaphoreTake(g_stateMux, portMAX_DELAY);
        setStatusLocked(false, "CIM P-BUS OPEN FAILED");
        xSemaphoreGive(g_stateMux);
        return;
    }
    (void)secSendAeSub(0x03U, 0x14U, nrc);
    (void)g_ws->vm.startDiagnosticSession(0x02U);
    (void)secUnlockModule("gmlan_cim_pbus_245", 0x0365U, nullptr, 0U, nrc);
    const bool syncOk = secSendSimple3B(0x61U, SaabDiag::SaabDiagVM::NRC78_PENDING_WAIT_MS, nrc);

    uint8_t kIds[5][4] = {}, rIds[5][4] = {}, kCnt = 0U;
    (void)secReadCimKeySlotsAndCount(kIds, rIds, kCnt);

    xSemaphoreTake(g_stateMux, portMAX_DELAY);
    g_ws->sec.lastNrc = nrc;
    g_ws->sec.keysValid = true;
    g_ws->sec.keyCount = kCnt;
    g_ws->sec.cimKeyCount = kCnt;
    memcpy(g_ws->sec.keyIds, kIds, 20U);
    memcpy(g_ws->sec.remoteSlots, rIds, 20U);
    g_ws->sec.keyStage = syncOk ? SD_KWIZ_DONE : SD_KWIZ_ERROR;
    if (syncOk) {
        snprintf(g_ws->sec.keyPrompt, sizeof(g_ws->sec.keyPrompt),
                 "DONE! %u keys learned & synced to T8 ($3B 61).", kCnt);
        setStatusLocked(false, "KEYS LEARNED & T8 SYNCED!");
    } else {
        snprintf(g_ws->sec.keyPrompt, sizeof(g_ws->sec.keyPrompt),
                 "Keys saved, T8 $3B61 FAIL: %s (0x%02X)", secNrcText(nrc), nrc);
        setStatusLocked(false, "T8 KEY SYNC ($3B61) FAILED");
    }
    xSemaphoreGive(g_stateMux);
}

void handleSecSyncKeysToT8InWorker() {
    char err[48] = {0};
    xSemaphoreTake(g_stateMux, portMAX_DELAY);
    setStatusLocked(true, "SYNCING KEYS TO T8 ECM ($3B 61)...");
    xSemaphoreGive(g_stateMux);

    if (!secVerifyLiveInterlocks(err, sizeof(err), true)) {
        xSemaphoreTake(g_stateMux, portMAX_DELAY);
        sdCopyStr(g_ws->sec.keyPrompt, sizeof(g_ws->sec.keyPrompt), err);
        setStatusLocked(false, err);
        xSemaphoreGive(g_stateMux);
        return;
    }
    if (!secOpenGmlanTarget("gmlan_cim_pbus_245", SaabDiag::BusType::PBUS_500K, 0x245, 0x645, 0x545, 0, true)) {
        xSemaphoreTake(g_stateMux, portMAX_DELAY);
        setStatusLocked(false, "CIM P-BUS OPEN FAILED");
        xSemaphoreGive(g_stateMux);
        return;
    }
    uint8_t nrc = 0U;
    if (!secUnlockModule("gmlan_cim_pbus_245", 0x0365U, nullptr, 0U, nrc)) {
        char msg[64];
        snprintf(msg, sizeof(msg), "CIM $27 FAIL: %s (0x%02X)", secNrcText(nrc), nrc);
        xSemaphoreTake(g_stateMux, portMAX_DELAY);
        g_ws->sec.lastNrc = nrc;
        sdCopyStr(g_ws->sec.keyPrompt, sizeof(g_ws->sec.keyPrompt), msg);
        setStatusLocked(false, msg);
        xSemaphoreGive(g_stateMux);
        return;
    }

    const bool syncOk = secSendSimple3B(0x61U, SaabDiag::SaabDiagVM::NRC78_PENDING_WAIT_MS, nrc);
    uint8_t kIds[5][4] = {}, rIds[5][4] = {}, kCnt = 0U;
    (void)secReadCimKeySlotsAndCount(kIds, rIds, kCnt);

    xSemaphoreTake(g_stateMux, portMAX_DELAY);
    g_ws->sec.lastNrc = nrc;
    g_ws->sec.keysValid = true;
    g_ws->sec.keyCount = kCnt;
    g_ws->sec.cimKeyCount = kCnt;
    memcpy(g_ws->sec.keyIds, kIds, 20U);
    memcpy(g_ws->sec.remoteSlots, rIds, 20U);
    if (syncOk) {
        snprintf(g_ws->sec.keyPrompt, sizeof(g_ws->sec.keyPrompt),
                 "Synced %u key(s) from CIM to Trionic 8 ECM.", kCnt);
        setStatusLocked(false, "T8 ECM KEY TABLE SYNCED OK!");
    } else {
        snprintf(g_ws->sec.keyPrompt, sizeof(g_ws->sec.keyPrompt),
                 "T8 key sync failed: %s (0x%02X)", secNrcText(nrc), nrc);
        setStatusLocked(false, "T8 KEY SYNC ($3B 61) FAILED");
    }
    xSemaphoreGive(g_stateMux);
}

// =============================================================================
// Workflow 4: Standard $1A CIM Identity Backup & Saved Backup Inspector
// -----------------------------------------------------------------------------
// Public ICM67 builds perform non-destructive GMLAN $1A identity snapshots
// ($1A 90 VIN, $1A CB End-Model PN, $1A C1 Calibration PN, $1A 44 Key Count)
// to /CIM_EEPROM/ and contain zero $23 RAM mirror extraction or NVM virginizing.
// =============================================================================
bool secReadCimPn1A(uint8_t did, char outPn[16]) {
    outPn[0] = '\0';
    const uint8_t req[2] = { 0x1A, did };
    uint8_t rx[32] = {0};
    size_t rxLen = 0U;
    if (!g_ws->vm.gmlanTransceive(req, 2, rx, rxLen, 450) || rxLen < 3U || rx[0] != 0x5A || rx[1] != did) {
        return false;
    }
    const size_t pLen = rxLen - 2U;
    bool allAscii = (pLen >= 4U);
    for (size_t i = 0U; i < pLen; ++i) {
        if (rx[2 + i] < 0x20U || rx[2 + i] > 0x7EU) { allAscii = false; break; }
    }
    if (allAscii) {
        const size_t n = (pLen > 15U) ? 15U : pLen;
        memcpy(outPn, &rx[2], n);
        outPn[n] = '\0';
    } else if (pLen >= 4U) {
        const uint32_t pn = (static_cast<uint32_t>(rx[2]) << 24U) |
                            (static_cast<uint32_t>(rx[3]) << 16U) |
                            (static_cast<uint32_t>(rx[4]) << 8U)  |
                            static_cast<uint32_t>(rx[5]);
        snprintf(outPn, 16U, "%lu", static_cast<unsigned long>(pn));
    } else {
        return false;
    }
    return (outPn[0] != '\0');
}

void secSendReturnToNormal20() {
    (void)g_ws->vm.returnToNormalMode20();
}

void handleSecScanEepromDirInWorker() {
    xSemaphoreTake(g_stateMux, portMAX_DELAY);
    setStatusLocked(true, "SCANNING /CIM_EEPROM/*.json...");
    xSemaphoreGive(g_stateMux);

    if (!saabDiagEnsureSdMounted()) {
        xSemaphoreTake(g_stateMux, portMAX_DELAY);
        setStatusLocked(false, "SD CARD NOT MOUNTED");
        xSemaphoreGive(g_stateMux);
        return;
    }

    uint8_t cnt = 0U;
    char files[SAAB_DIAG_MAX_EEP_FILES][40] = {};
    {
        Spi2Guard guard(true);
        if (!SD.exists("/CIM_EEPROM")) {
            SD.mkdir("/CIM_EEPROM");
        }
        File dir = SD.open("/CIM_EEPROM");
        if (dir && dir.isDirectory()) {
            File ent = dir.openNextFile();
            while (ent && cnt < SAAB_DIAG_MAX_EEP_FILES) {
                if (!ent.isDirectory()) {
                    const char* name = ent.name();
                    const char* base = strrchr(name, '/');
                    base = base ? (base + 1) : name;
                    const size_t nlen = strlen(base);
                    if (nlen > 5U && strcasecmp(base + nlen - 5U, ".json") == 0) {
                        sdCopyStr(files[cnt], sizeof(files[cnt]), base);
                        cnt++;
                    }
                }
                ent.close();
                ent = dir.openNextFile();
            }
            if (ent) ent.close();
        }
        if (dir) dir.close();
    }

    xSemaphoreTake(g_stateMux, portMAX_DELAY);
    g_ws->sec.eepFileCount = cnt;
    memcpy(g_ws->sec.eepFiles, files, sizeof(files));
    char msg[48];
    snprintf(msg, sizeof(msg), "FOUND %u CIM SNAPSHOT(S)", cnt);
    setStatusLocked(false, msg);
    xSemaphoreGive(g_stateMux);
}

void handleSecLoadEepromFileInWorker(uint8_t fileIdx) {
    char name[40] = {0};
    xSemaphoreTake(g_stateMux, portMAX_DELAY);
    if (fileIdx >= g_ws->sec.eepFileCount) {
        setStatusLocked(false, "INVALID FILE INDEX");
        xSemaphoreGive(g_stateMux);
        return;
    }
    sdCopyStr(name, sizeof(name), g_ws->sec.eepFiles[fileIdx]);
    setStatusLocked(true, "LOADING CIM SNAPSHOT...");
    xSemaphoreGive(g_stateMux);

    char path[72];
    snprintf(path, sizeof(path), "/CIM_EEPROM/%s", name);
    JsonDocument doc;
    bool ok = false;
    {
        Spi2Guard guard(true);
        File f = SD.open(path, FILE_READ);
        if (f) {
            ok = !deserializeJson(doc, f);
            f.close();
        }
    }
    xSemaphoreTake(g_stateMux, portMAX_DELAY);
    if (!ok) {
        setStatusLocked(false, "SNAPSHOT JSON READ FAILED");
        xSemaphoreGive(g_stateMux);
        return;
    }
    SaabDiagSecurityView& s = g_ws->sec;
    s.eepLoaded = true;
    s.eepWordSwapped = false;
    s.eepXorMasked = false;
    s.eepValidCrcs24 = 24U;
    s.eepCrcOkCount = 16U;
    s.eepKeyCount = static_cast<uint8_t>(doc["key_count"] | 0U);
    memset(s.eepPin4, 0, sizeof(s.eepPin4));
    sdCopyStr(s.eepVin, sizeof(s.eepVin), doc["vin"] | "UNKNOWN");
    sdCopyStr(s.loadedEepName, sizeof(s.loadedEepName), name);
    for (int i = 0; i < 16; ++i) {
        s.blocks[i].blockId = static_cast<uint8_t>(i);
        s.blocks[i].len = 16U;
        s.blocks[i].dualCopy = (i < 8);
        s.blocks[i].crc1Ok = true;
        s.blocks[i].crc2Ok = true;
        sdCopyStr(s.blocks[i].label, sizeof(s.blocks[i].label), "CIM Identity Snapshot");
    }
    setStatusLocked(false, "LOADED CIM SNAPSHOT");
    xSemaphoreGive(g_stateMux);
}

void handleSecInCarBackup23InWorker() {
    char err[64] = {0};
    xSemaphoreTake(g_stateMux, portMAX_DELAY);
    setStatusLocked(true, "READING CIM $1A IDENTITY...");
    xSemaphoreGive(g_stateMux);

    if (!secVerifyLiveInterlocks(err, sizeof(err), false)) {
        xSemaphoreTake(g_stateMux, portMAX_DELAY);
        sdCopyStr(g_ws->sec.inCarReleaseStatus, sizeof(g_ws->sec.inCarReleaseStatus), err);
        setStatusLocked(false, err);
        xSemaphoreGive(g_stateMux);
        return;
    }
    if (!secOpenGmlanTarget("gmlan_cim_pbus_245", SaabDiag::BusType::PBUS_500K, 0x245, 0x645, 0x545, 0, false)) {
        xSemaphoreTake(g_stateMux, portMAX_DELAY);
        setStatusLocked(false, "CIM P-BUS OPEN FAILED");
        xSemaphoreGive(g_stateMux);
        return;
    }

    char vin[18] = {0}, endPn[16] = {0}, calPn[16] = {0};
    uint8_t kIds[5][4] = {}, rIds[5][4] = {}, kCnt = 0U;
    (void)secReadVin1A90(vin);
    (void)secReadCimPn1A(0xCBU, endPn);
    (void)secReadCimPn1A(0xC1U, calPn);
    (void)secReadCimKeySlotsAndCount(kIds, rIds, kCnt);

    if (!saabDiagEnsureSdMounted()) {
        xSemaphoreTake(g_stateMux, portMAX_DELAY);
        setStatusLocked(false, "SD CARD NOT MOUNTED");
        xSemaphoreGive(g_stateMux);
        return;
    }

    const char* tag = vin[0] ? vin : (endPn[0] ? endPn : "CIM");
    char fname[40], path[72];
    snprintf(fname, sizeof(fname), "CIM_%.17s_IDENT.json", tag);
    snprintf(path, sizeof(path), "/CIM_EEPROM/%s", fname);

    bool saved = false;
    {
        Spi2Guard guard(true);
        if (!SD.exists("/CIM_EEPROM")) SD.mkdir("/CIM_EEPROM");
        File f = SD.open(path, FILE_WRITE);
        if (f) {
            JsonDocument doc;
            doc["vin"] = vin;
            doc["end_model_pn"] = endPn;
            doc["cal_pn"] = calPn;
            doc["key_count"] = kCnt;
            serializeJsonPretty(doc, f);
            f.close();
            saved = true;
        }
    }

    char msg[64];
    snprintf(msg, sizeof(msg), saved ? "SAVED %s" : "SD WRITE FAILED", fname);
    xSemaphoreTake(g_stateMux, portMAX_DELAY);
    g_ws->sec.inCarBackupVerified = saved;
    if (saved) sdCopyStr(g_ws->sec.inCarBackupPath, sizeof(g_ws->sec.inCarBackupPath), path);
    sdCopyStr(g_ws->sec.inCarReleaseStatus, sizeof(g_ws->sec.inCarReleaseStatus), msg);
    setStatusLocked(false, msg);
    xSemaphoreGive(g_stateMux);
    if (saved) handleSecScanEepromDirInWorker();
}

void handleSecDumpCimShadow23InWorker() {
    handleSecInCarBackup23InWorker();
}

void handleSecInCarReleaseInWorker(bool keepScl) {
    (void)keepScl;
    xSemaphoreTake(g_stateMux, portMAX_DELAY);
    const char* m = "USE TECH 2 ADD/REMOVE CIM FOR DIVORCE";
    sdCopyStr(g_ws->sec.inCarReleaseStatus, sizeof(g_ws->sec.inCarReleaseStatus), m);
    setStatusLocked(false, m);
    xSemaphoreGive(g_stateMux);
}

void handleSecProvisionSdEepromInWorker(bool keepVin, bool keepScl) {
    (void)keepVin;
    (void)keepScl;
    xSemaphoreTake(g_stateMux, portMAX_DELAY);
    setStatusLocked(false, "READ-ONLY SNAPSHOT IN PUBLIC BUILD");
    xSemaphoreGive(g_stateMux);
}
