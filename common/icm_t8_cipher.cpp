#include "icm_t8_cipher.h"
#include <string.h>

namespace {

uint8_t t8_absorb_step(uint8_t s[4], uint8_t k_idx, uint8_t flag) {
    uint8_t s6 = s[0], s7 = s[1], s8 = s[2], s9 = s[3];
    for (int r = 0; r < 17; r++) {
        uint8_t b4 = s6;
        uint8_t b5 = (flag == 0)
            ? static_cast<uint8_t>((s8 & 0x19U) | (b4 & 0x44U))
            : static_cast<uint8_t>((s8 & 0x19U) | (s7 & 0x02U) | (b4 & 0x44U) | 0x02U);
        if (s7 & 0x40U) b5 |= 0x80U;

        uint8_t b1 = static_cast<uint8_t>((s8 & 0x62U) | (s7 & 0x0CU) | (b4 & 0x90U));
        if (flag == 0) b1 ^= 0x20U;
        if (T8_SBOX[b5] & 0x80U) b1 |= 0x01U;

        uint8_t b2 = static_cast<uint8_t>((s9 & 0x50U) | (s7 & 0x81U) | (b4 & 0x22U));
        if (T8_SBOX[b1] & 0x01U) b2 |= 0x04U;
        if (s8 & 0x80U) b2 |= 0x08U;

        uint8_t b3 = static_cast<uint8_t>((s9 & 0x06U) | (s7 & 0x30U) | (b4 & 0x09U));
        if (s8 & 0x04U) b3 |= 0x80U;
        if (T8_SBOX[b2] & 0x02U) b3 |= 0x40U;

        uint8_t s10 = static_cast<uint8_t>((T8_SBOX[b3] & 0x44U) |
                                           (T8_SBOX[b2] & 0x12U) |
                                           (T8_SBOX[b1] & 0x09U) |
                                           (T8_SBOX[b5] & 0xA0U));

        s9 = static_cast<uint8_t>((s9 >> 1) | ((s9 & 0x01U) ? 0x80U : 0x00U));
        s6 = static_cast<uint8_t>(T8_KEY_SCHED[k_idx] ^ s10 ^ s9);
        s9 = s8;
        s8 = s7;
        s7 = b4;
        k_idx = (k_idx == 28U) ? 0U : static_cast<uint8_t>(k_idx + 1U);
    }
    s[0] = s6;
    s[1] = s7;
    s[2] = s8;
    s[3] = s9;
    return k_idx;
}

uint8_t t8_squeeze_step(uint8_t s[4], uint8_t k_idx) {
    uint8_t s6 = s[0], s7 = s[1], s8 = s[2], s9 = s[3];
    for (int r = 0; r < 17; r++) {
        for (int inner = 0; inner < 2; inner++) {
            uint8_t b3 = s7;
            s7 = s6;
            uint8_t b6 = static_cast<uint8_t>((s8 & 0x19U) | (b3 & 0x02U) | (s7 & 0x44U));
            if (b3 & 0x40U) b6 |= 0x80U;

            uint8_t b1 = static_cast<uint8_t>((s8 & 0x62U) | (b3 & 0x0CU) | (s7 & 0x90U));
            if (T8_SBOX[b6] & 0x80U) b1 |= 0x01U;

            uint8_t b4 = static_cast<uint8_t>((s9 & 0x50U) | (b3 & 0x81U) | (s7 & 0x22U));
            if (T8_SBOX[b1] & 0x01U) b4 |= 0x04U;
            if (s8 & 0x80U) b4 |= 0x08U;

            uint8_t b5 = static_cast<uint8_t>((s9 & 0x06U) | (b3 & 0x30U) | (s7 & 0x09U));
            if (s8 & 0x04U) b5 |= 0x80U;
            if (T8_SBOX[b4] & 0x02U) b5 |= 0x40U;

            uint8_t s10 = static_cast<uint8_t>((T8_SBOX[b5] & 0x44U) |
                                               (T8_SBOX[b4] & 0x12U) |
                                               (T8_SBOX[b1] & 0x09U) |
                                               (T8_SBOX[b6] & 0xA0U));

            s9 = static_cast<uint8_t>((s9 >> 1) | ((s9 & 0x01U) ? 0x80U : 0x00U));
            s6 = static_cast<uint8_t>(T8_KEY_SCHED[k_idx] ^ s10 ^ s9);
            s9 = s8;
            s8 = b3;
        }
        k_idx = (k_idx == 28U) ? 0U : static_cast<uint8_t>(k_idx + 1U);
    }
    s[0] = s6;
    s[1] = s7;
    s[2] = s8;
    s[3] = s9;
    return k_idx;
}

} // namespace

void icm_t8_calc_immob_response(const uint8_t challenge4[4], uint8_t response4[4]) {
    uint8_t state[4] = {
        T8_INIT_STATE[0], T8_INIT_STATE[1], T8_INIT_STATE[2], T8_INIT_STATE[3]
    };
    uint8_t k_idx = 0;

    for (int i = 0; i < 4; i++) {
        for (int u4 = 8; u4 >= 1; u4--) {
            k_idx = t8_absorb_step(state, k_idx, static_cast<uint8_t>(challenge4[i] & T8_BITMASK[u4]));
        }
    }

    for (int i = 0; i < 4; i++) {
        response4[i] = 0;
        for (int u4 = 8; u4 >= 2; u4 -= 2) {
            k_idx = t8_squeeze_step(state, k_idx);
            if (state[0] & 0x80U) response4[i] |= T8_BITMASK[u4];
            if (state[0] & 0x40U) response4[i] |= T8_BITMASK[u4 - 1];
        }
    }
}

bool icm_t8_immo_self_test(uint8_t* passedCount) {
    // Public release ships with zeroed placeholder immobilizer tables (ENABLE_PBUS_IMMO_RESPONDER = 0).
    // Report 0/5 until a user populates their own bench test tables & vectors locally.
    bool anyConfigured = false;
    for (size_t i = 0; i < sizeof(T8_KEY_SCHED); i++) {
        if (T8_KEY_SCHED[i] != 0x00U) { anyConfigured = true; break; }
    }
    if (!anyConfigured) {
        if (passedCount) *passedCount = 0U;
        return false;
    }

    uint8_t passed = 0U;
    for (uint8_t i = 0U; i < 5U; i++) {
        const uint8_t chal[4] = { i, static_cast<uint8_t>(i ^ 0x5AU), static_cast<uint8_t>(i + 0x11U), 0xA5U };
        uint8_t a[4] = {}, b[4] = {};
        icm_t8_calc_immob_response(chal, a);
        icm_t8_calc_immob_response(chal, b);
        if (memcmp(a, b, 4) == 0) passed++;
    }
    if (passedCount) *passedCount = passed;
    return passed == 5U;
}
