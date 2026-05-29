#include "siu_extract.h"

void siu_extract_init(extract_cfg_t *cfg,
                      uint32_t round_interval_clks,
                      uint32_t sen_start_delay_clks)
{
    cfg->settle_margin = 10;
    cfg->avg_count     = 8;

    cfg->plateau_start_us[0] = 937;
    cfg->plateau_end_us[0]   = 1562;
    cfg->plateau_start_us[1] = 1562;
    cfg->plateau_end_us[1]   = 2187;
    cfg->plateau_start_us[2] = 2187;
    cfg->plateau_end_us[2]   = 2812;
    cfg->plateau_start_us[3] = 2812;
    cfg->plateau_end_us[3]   = 3437;

    cfg->round_interval_clks = round_interval_clks;
    cfg->sen_start_delay_clks = sen_start_delay_clks;
}

/* 24-bit 符号扩展到 32-bit */
static inline int32_t sign_extend_24(uint32_t raw)
{
    if (raw & 0x800000)
        return (int32_t)(raw | 0xFF000000);
    return (int32_t)(raw & 0x00FFFFFF);
}

static int32_t div_trunc_i64(int64_t value, int32_t divisor)
{
    if (value >= 0)
        return (int32_t)(value / divisor);
    return (int32_t)(-((-value) / divisor));
}

static uint64_t slot_us_to_sen_ticks(const extract_cfg_t *cfg, uint32_t slot_us)
{
    uint64_t slot_ticks = (uint64_t)slot_us * 100U;
    if (slot_ticks <= cfg->sen_start_delay_clks)
        return 0U;
    return slot_ticks - cfg->sen_start_delay_clks;
}

static uint32_t plateau_avg_start(const extract_cfg_t *cfg, int plateau)
{
    uint32_t interval = cfg->round_interval_clks;
    uint64_t start_t = slot_us_to_sen_ticks(cfg, cfg->plateau_start_us[plateau]);
    uint64_t first_round = (interval > 0U) ? (start_t / interval) : 0U;
    uint64_t avg_start = first_round + cfg->settle_margin;
    return (avg_start > UINT32_MAX) ? UINT32_MAX : (uint32_t)avg_start;
}

void siu_extract_slot(const volatile uint32_t *data,
                      uint16_t rounds,
                      const extract_cfg_t *cfg,
                      extract_result_t *result)
{
    result->total_rounds = rounds;
    uint32_t interval = cfg->round_interval_clks;

    for (int p = 0; p < NUM_PLATEAUS; p++) {
        uint64_t end_t = slot_us_to_sen_ticks(cfg, cfg->plateau_end_us[p]);
        uint64_t last_round64 = (interval > 0U) ? (end_t / interval) : rounds;
        uint32_t last_round32 = (last_round64 > UINT32_MAX) ? UINT32_MAX : (uint32_t)last_round64;
        if (last_round32 > rounds)
            last_round32 = rounds;

        uint32_t avg_start32 = plateau_avg_start(cfg, p);
        uint32_t avg_end32 = avg_start32 + cfg->avg_count;
        if (avg_end32 < avg_start32 || avg_end32 > last_round32)
            avg_end32 = last_round32;
        uint32_t count = (avg_end32 > avg_start32) ? (avg_end32 - avg_start32) : 0U;

        for (int ch = 0; ch < NUM_CHANNELS; ch++) {
            int64_t sum = 0;
            for (uint32_t r = avg_start32; r < avg_end32; r++) {
                uint32_t raw = data[r * NUM_CHANNELS + ch];
                sum += sign_extend_24(raw);
            }
            result->plateau_val[ch][p] = (count > 0U) ? div_trunc_i64(sum, (int32_t)count) : 0;
        }
    }

    /* slot_value = [(high1 - low1) + (high2 - low2)] / 4 */
    for (int ch = 0; ch < NUM_CHANNELS; ch++) {
        int32_t l1 = result->plateau_val[ch][0];
        int32_t h1 = result->plateau_val[ch][1];
        int32_t l2 = result->plateau_val[ch][2];
        int32_t h2 = result->plateau_val[ch][3];
        result->slot_value[ch] = div_trunc_i64((int64_t)(h1 - l1) + (int64_t)(h2 - l2), 4);
    }
}

int siu_extract_debug_capture(const volatile uint32_t *data,
                              uint16_t rounds,
                              const extract_cfg_t *cfg,
                              uint8_t lane,
                              extract_debug_result_t *result)
{
    if (data == 0 || cfg == 0 || result == 0)
        return 0;
    if (lane >= NUM_CHANNELS)
        return 0;
    if (cfg->avg_count == 0U || cfg->avg_count > EXTRACT_DEBUG_SAMPLES)
        return 0;
    if (cfg->round_interval_clks == 0U)
        return 0;

    result->lane = lane;
    result->total_rounds = rounds;

    for (int p = 0; p < NUM_PLATEAUS; p++) {
        uint32_t start = plateau_avg_start(cfg, p);
        int64_t sum = 0;
        int32_t min_v = 0;
        int32_t max_v = 0;

        if (start + cfg->avg_count < start || start + cfg->avg_count > rounds)
            return 0;

        result->index[p] = (uint16_t)start;
        for (uint16_t i = 0U; i < cfg->avg_count; i++) {
            int32_t value = sign_extend_24(data[(start + i) * NUM_CHANNELS + lane]);
            result->raw[p][i] = value;
            if (i == 0U || value < min_v)
                min_v = value;
            if (i == 0U || value > max_v)
                max_v = value;
            sum += value;
        }
        for (uint16_t i = cfg->avg_count; i < EXTRACT_DEBUG_SAMPLES; i++)
            result->raw[p][i] = 0;
        result->avg[p] = div_trunc_i64(sum, (int32_t)cfg->avg_count);
        result->span[p] = max_v - min_v;
        result->slope[p] = result->raw[p][cfg->avg_count - 1U] - result->raw[p][0];
    }

    result->diff[0] = result->avg[1] - result->avg[0];
    result->diff[1] = result->avg[3] - result->avg[2];
    result->d1_only = result->diff[0];
    result->d2_only = result->diff[1];
    int64_t diff_sum = (int64_t)result->diff[0] + (int64_t)result->diff[1];
    result->old_formula = div_trunc_i64(diff_sum, 4);
    result->avg_diff = div_trunc_i64(diff_sum, 2);
    return 1;
}
