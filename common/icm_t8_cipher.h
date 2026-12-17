#ifndef ICM_T8_CIPHER_H
#define ICM_T8_CIPHER_H

#include <stdbool.h>
#include <stdint.h>

#include "../user_config.h"

void icm_t8_calc_immob_response(const uint8_t challenge4[4], uint8_t response4[4]);
bool icm_t8_immo_self_test(uint8_t* passedCount = nullptr);

#endif // ICM_T8_CIPHER_H
