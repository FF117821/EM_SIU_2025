#include "siu_extract.h"

void siu_extract_init(extract_cfg_t *cfg, uint16_t cont_interval_clks)
{
    cfg->settle_margin = 20;   /* ~40us at 2MSPS (20 rounds × 2us) */
    cfg->avg_count     = 100;  /* ~200us averaging window */

    /* Plateau boundaries in us (from 485 trigger)
     * Waveform: narrow_low(312.5) | high1(625) | low1(625) | high2(625) | low2(625) | narrow_high(312.5)
     */
    cfg->plateau_start_us[0] = 312;    /* high1 start */
    cfg->plateau_end_us[0]   = 937;    /* high1 end */
    cfg->plateau_start_us[1] = 937;    /* low1 start */
    cfg->plateau_end_us[1]   = 1562;   /* low1 end */
    cfg->plateau_start_us[2] = 1562;   /* high2 start */
    cfg->plateau_end_us[2]   = 2187;   /* high2 end */
    cfg->plateau_start_us[3] = 2187;   /* low2 start */
    cfg->plateau_end_us[3]   = 2812;   /* low2 end */

    /* At 100MHz, each clock = 10ns = 0.01us
     * cont_interval_clks clocks = cont_interval_clks * 0.01 us
     * In 0.1us units: cont_interval_clks / 10
     * But for integer math we keep it in clock units and convert in round_to_us
     */
    cfg->round_interval_us_x10 = cont_interval_clks;  /* clks, at 100MHz = 0.1us units */
}

/* Sign-extend 24-bit to 32-bit signed */
static inline int32_t sign_extend_24(uint32_t raw)
{
    if (raw & 0x800000)
        return (int32_t)(raw | 0xFF000000);
    return (int32_t)(raw & 0x00FFFFFF);
}

void siu_extract_slot(const volatile uint32_t *data,
                      uint16_t rounds,
                      const extract_cfg_t *cfg,
                      extract_result_t *result)
{
    result->total_rounds = rounds;
    uint16_t interval = cfg->round_interval_us_x10;  /* in 0.1us units */

    for (int p = 0; p < NUM_PLATEAUS; p++) {
        /* Convert plateau boundaries (us) to round indices.
         * time_0_1us = plateau_start_us * 10  (convert us to 0.1us)
         * round_idx = time_0_1us / interval
         */
        uint32_t start_t = cfg->plateau_start_us[p] * 10;  /* to 0.1us */
        uint32_t end_t   = cfg->plateau_end_us[p] * 10;

        uint16_t first_round = (interval > 0) ? (uint16_t)(start_t / interval) : 0;
        uint16_t last_round  = (interval > 0) ? (uint16_t)(end_t / interval) : rounds;
        if (last_round > rounds) last_round = rounds;

        /* Apply settle margin */
        uint16_t avg_start = first_round + cfg->settle_margin;
        uint16_t avg_end   = avg_start + cfg->avg_count;
        if (avg_end > last_round) avg_end = last_round;
        uint16_t count = (avg_end > avg_start) ? (avg_end - avg_start) : 0;

        for (int ch = 0; ch < NUM_CHANNELS; ch++) {
            int64_t sum = 0;
            for (uint16_t r = avg_start; r < avg_end; r++) {
                uint32_t raw = data[(uint32_t)r * NUM_CHANNELS + ch];
                sum += sign_extend_24(raw);
            }
            result->plateau_val[ch][p] = (count > 0) ? (int32_t)(sum / count) : 0;
        }
    }

    /* slot_value = [(high1 - low1) + (high2 - low2)] / 4 */
    for (int ch = 0; ch < NUM_CHANNELS; ch++) {
        int32_t h1 = result->plateau_val[ch][0];
        int32_t l1 = result->plateau_val[ch][1];
        int32_t h2 = result->plateau_val[ch][2];
        int32_t l2 = result->plateau_val[ch][3];
        result->slot_value[ch] = ((h1 - l1) + (h2 - l2)) / 4;
    }
}
