#include "icm_t8_cipher.h"
#include <string.h>

void icm_t8_calc_immob_response(const uint8_t challenge4[4], uint8_t response4[4]) {
    (void)challenge4;
    if (response4) {
        memset(response4, 0, 4);
    }
}

bool icm_t8_immo_self_test(uint8_t* passedCount) {
    if (passedCount) *passedCount = 0U;
    return (ENABLE_PBUS_IMMO_RESPONDER == 0);
}
