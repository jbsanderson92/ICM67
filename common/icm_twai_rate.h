#ifndef ICM_COMMON_TWAI_RATE_H
#define ICM_COMMON_TWAI_RATE_H

// Header-only TWAI bit-timing calculator for the C6 nodes (40 MHz XTAL clock).
// Used by the SD flasher bitrate switch (ICM_MSG_CAN_BITRATE), e.g. GMLAN SWCAN
// 33.333 kbps <-> 83.333 kbps high-speed programming, or HS-CAN 500 kbps.
//
//   bitrate = 40 MHz / (brp * (1 + tseg1 + tseg2)), sample point ~80 %
//   33,333 bps -> brp 60, 20 tq (identical to the historic I-Bus timing)
//   83,333 bps -> brp 24, 20 tq      500,000 bps -> brp 4, 20 tq

#include <stdint.h>
#include "driver/twai.h"

static inline bool icm_twai_timing_for_bitrate(uint32_t bps, twai_timing_config_t& t) {
    if (bps < 10000UL || bps > 1000000UL) return false;
    static const uint8_t kTq[]    = {20U, 16U, 10U, 8U};
    static const uint8_t kTseg2[] = {4U, 3U, 2U, 2U};
    const uint32_t clk = 40000000UL;
    for (uint8_t i = 0; i < sizeof(kTq); i++) {
        const uint32_t tq  = kTq[i];
        const uint32_t brp = (clk + (bps * tq) / 2U) / (bps * tq);   // rounded
        if (brp < 2U || brp > 32768U || (brp & 1U) != 0U) continue;   // even BRP only (portable)
        const uint32_t actual = clk / (brp * tq);
        const uint32_t diff   = actual > bps ? actual - bps : bps - actual;
        if (diff * 200U > bps) continue;                               // > 0.5 % error
        t = TWAI_TIMING_CONFIG_500KBITS();
#if SOC_TWAI_CLK_SUPPORT_XTAL
        t.clk_src = TWAI_CLK_SRC_XTAL;
#else
        t.clk_src = TWAI_CLK_SRC_DEFAULT;
#endif
        t.quanta_resolution_hz = 0;
        t.brp                  = brp;
        t.prop_seg             = 0;
        t.tseg_2               = kTseg2[i];
        t.tseg_1               = static_cast<uint8_t>(tq - 1U - kTseg2[i]);
        t.sjw                  = (kTseg2[i] < 3U) ? kTseg2[i] : 3U;
        t.ssp_offset           = 0;
        t.triple_sampling      = false;
        return true;
    }
    return false;
}

#endif // ICM_COMMON_TWAI_RATE_H
