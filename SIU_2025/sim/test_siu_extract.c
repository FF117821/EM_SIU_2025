#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "../vitis_ws/siu_fw/src/siu_extract.h"

#define ROUNDS 1516
#define LANES 8
#define ROUND_INTERVAL_CLKS 200U

static int expect_i32(int32_t actual, int32_t expected, const char *name)
{
    if (actual != expected) {
        printf("FAIL %s actual=%ld expected=%ld\n", name, (long)actual, (long)expected);
        return 1;
    }
    return 0;
}

static int expect_u32(uint32_t actual, uint32_t expected, const char *name)
{
    if (actual != expected) {
        printf("FAIL %s actual=%lu expected=%lu\n", name, (unsigned long)actual, (unsigned long)expected);
        return 1;
    }
    return 0;
}

static uint32_t raw24(int32_t value)
{
    return (uint32_t)value & 0x00FFFFFFU;
}

static void fill_lane(uint32_t data[ROUNDS * LANES], int lane, int start, const int32_t values[8])
{
    for (int i = 0; i < 8; i++)
        data[(start + i) * LANES + lane] = raw24(values[i]);
}

static void fill_range(uint32_t data[ROUNDS * LANES], int lane, int start, int count, int32_t value)
{
    for (int i = 0; i < count; i++)
        data[(start + i) * LANES + lane] = raw24(value);
}

static int run_exact_window_case(void)
{
    static uint32_t data[ROUNDS * LANES];
    static const int32_t l1[8] = {200,200,200,200,200,200,200,200};
    static const int32_t h1[8] = {1000,1000,1000,1000,1000,1000,1000,1000};
    static const int32_t l2[8] = {600,600,600,600,600,600,600,600};
    static const int32_t h2[8] = {1800,1800,1800,1800,1800,1800,1800,1800};
    extract_cfg_t cfg;
    extract_result_t result;
    int fails = 0;

    memset(data, 0xA5, sizeof(data));
    siu_extract_init(&cfg, ROUND_INTERVAL_CLKS, 8200U);

    fill_lane(data, 0, 437, l1);
    fill_lane(data, 0, 750, h1);
    fill_lane(data, 0, 1062, l2);
    fill_lane(data, 0, 1375, h2);

    siu_extract_slot(data, ROUNDS, &cfg, &result);

    fails += expect_u32(result.total_rounds, ROUNDS, "exact total rounds");
    fails += expect_i32(result.plateau_val[0][0], 200, "exact low1");
    fails += expect_i32(result.plateau_val[0][1], 1000, "exact high1");
    fails += expect_i32(result.plateau_val[0][2], 600, "exact low2");
    fails += expect_i32(result.plateau_val[0][3], 1800, "exact high2");
    fails += expect_i32(result.slot_value[0], 500, "exact slot value");
    return fails;
}

static int run_spike_rejection_case(void)
{
    static uint32_t data[ROUNDS * LANES];
    extract_cfg_t cfg;
    extract_result_t result;
    int fails = 0;

    memset(data, 0, sizeof(data));
    siu_extract_init(&cfg, ROUND_INTERVAL_CLKS, 8200U);

    fill_range(data, 1, 427, 10, -500000);
    fill_range(data, 1, 437, 8, -300);
    fill_range(data, 1, 740, 10, 500000);
    fill_range(data, 1, 750, 8, 1200);
    fill_range(data, 1, 1052, 10, -400000);
    fill_range(data, 1, 1062, 8, -500);
    fill_range(data, 1, 1365, 10, 400000);
    fill_range(data, 1, 1375, 8, 1400);

    siu_extract_slot(data, ROUNDS, &cfg, &result);

    fails += expect_i32(result.plateau_val[1][0], -300, "spike low1");
    fails += expect_i32(result.plateau_val[1][1], 1200, "spike high1");
    fails += expect_i32(result.plateau_val[1][2], -500, "spike low2");
    fails += expect_i32(result.plateau_val[1][3], 1400, "spike high2");
    fails += expect_i32(result.slot_value[1], 850, "spike slot value");
    return fails;
}

static int run_noise_average_case(void)
{
    static uint32_t data[ROUNDS * LANES];
    static const int32_t l1[8] = {100,102,98,104,96,101,99,100};
    static const int32_t h1[8] = {1000,1002,998,1004,996,1001,999,1000};
    static const int32_t l2[8] = {300,302,298,304,296,301,299,300};
    static const int32_t h2[8] = {1500,1502,1498,1504,1496,1501,1499,1500};
    extract_cfg_t cfg;
    extract_result_t result;
    int fails = 0;

    memset(data, 0, sizeof(data));
    siu_extract_init(&cfg, ROUND_INTERVAL_CLKS, 8200U);
    fill_lane(data, 2, 437, l1);
    fill_lane(data, 2, 750, h1);
    fill_lane(data, 2, 1062, l2);
    fill_lane(data, 2, 1375, h2);

    siu_extract_slot(data, ROUNDS, &cfg, &result);

    fails += expect_i32(result.plateau_val[2][0], 100, "noise low1");
    fails += expect_i32(result.plateau_val[2][1], 1000, "noise high1");
    fails += expect_i32(result.plateau_val[2][2], 300, "noise low2");
    fails += expect_i32(result.plateau_val[2][3], 1500, "noise high2");
    fails += expect_i32(result.slot_value[2], 525, "noise slot value");
    return fails;
}

static int run_negative_raw24_case(void)
{
    static uint32_t data[ROUNDS * LANES];
    extract_cfg_t cfg;
    extract_result_t result;
    int fails = 0;

    memset(data, 0, sizeof(data));
    siu_extract_init(&cfg, ROUND_INTERVAL_CLKS, 8200U);
    fill_range(data, 3, 437, 8, -1800);
    fill_range(data, 3, 750, 8, -1000);
    fill_range(data, 3, 1062, 8, -1500);
    fill_range(data, 3, 1375, 8, -500);

    siu_extract_slot(data, ROUNDS, &cfg, &result);

    fails += expect_i32(result.plateau_val[3][0], -1800, "negative low1");
    fails += expect_i32(result.plateau_val[3][1], -1000, "negative high1");
    fails += expect_i32(result.plateau_val[3][2], -1500, "negative low2");
    fails += expect_i32(result.plateau_val[3][3], -500, "negative high2");
    fails += expect_i32(result.slot_value[3], 450, "negative slot value");
    return fails;
}

static int run_short_rounds_case(void)
{
    static uint32_t data[ROUNDS * LANES];
    extract_cfg_t cfg;
    extract_result_t result;
    int fails = 0;

    memset(data, 0, sizeof(data));
    siu_extract_init(&cfg, ROUND_INTERVAL_CLKS, 8200U);
    siu_extract_slot(data, 100, &cfg, &result);

    fails += expect_u32(result.total_rounds, 100U, "short total rounds");
    fails += expect_i32(result.slot_value[0], 0, "short slot value");
    return fails;
}

static int run_debug_capture_case(void)
{
    static uint32_t data[ROUNDS * LANES];
    extract_cfg_t cfg;
    extract_debug_result_t debug;
    int fails = 0;
    int ok;

    memset(data, 0, sizeof(data));
    siu_extract_init(&cfg, ROUND_INTERVAL_CLKS, 8200U);
    fill_range(data, 4, 437, 8, 200);
    fill_range(data, 4, 750, 8, 1000);
    fill_range(data, 4, 1062, 8, 600);
    fill_range(data, 4, 1375, 8, 1800);

    ok = siu_extract_debug_capture(data, ROUNDS, &cfg, 4, &debug);

    fails += expect_u32((uint32_t)ok, 1U, "debug capture valid");
    fails += expect_u32(debug.index[0], 437U, "debug low1 index");
    fails += expect_u32(debug.index[1], 750U, "debug high1 index");
    fails += expect_u32(debug.index[2], 1062U, "debug low2 index");
    fails += expect_u32(debug.index[3], 1375U, "debug high2 index");
    fails += expect_i32(debug.avg[0], 200, "debug low1 avg");
    fails += expect_i32(debug.avg[1], 1000, "debug high1 avg");
    fails += expect_i32(debug.avg[2], 600, "debug low2 avg");
    fails += expect_i32(debug.avg[3], 1800, "debug high2 avg");
    fails += expect_i32(debug.diff[0], 800, "debug d1");
    fails += expect_i32(debug.diff[1], 1200, "debug d2");
    fails += expect_i32(debug.old_formula, 500, "debug old formula /4");
    fails += expect_i32(debug.avg_diff, 1000, "debug avg diff /2");
    fails += expect_i32(debug.span[0], 0, "debug span low1");
    fails += expect_i32(debug.slope[0], 0, "debug slope low1");
    return fails;
}

static int run_debug_capture_negative_case(void)
{
    static uint32_t data[ROUNDS * LANES];
    extract_cfg_t cfg;
    extract_debug_result_t debug;
    int fails = 0;

    memset(data, 0, sizeof(data));
    siu_extract_init(&cfg, ROUND_INTERVAL_CLKS, 8200U);

    fails += expect_u32((uint32_t)siu_extract_debug_capture(NULL, ROUNDS, &cfg, 0, &debug), 0U, "debug null data");
    fails += expect_u32((uint32_t)siu_extract_debug_capture(data, ROUNDS, NULL, 0, &debug), 0U, "debug null cfg");
    fails += expect_u32((uint32_t)siu_extract_debug_capture(data, ROUNDS, &cfg, 0, NULL), 0U, "debug null result");
    fails += expect_u32((uint32_t)siu_extract_debug_capture(data, ROUNDS, &cfg, NUM_CHANNELS, &debug), 0U, "debug invalid lane");

    cfg.avg_count = 0;
    fails += expect_u32((uint32_t)siu_extract_debug_capture(data, ROUNDS, &cfg, 0, &debug), 0U, "debug zero avg count");

    siu_extract_init(&cfg, ROUND_INTERVAL_CLKS, 8200U);
    cfg.avg_count = EXTRACT_DEBUG_SAMPLES + 1U;
    fails += expect_u32((uint32_t)siu_extract_debug_capture(data, ROUNDS, &cfg, 0, &debug), 0U, "debug large avg count");

    siu_extract_init(&cfg, 0U, 8200U);
    fails += expect_u32((uint32_t)siu_extract_debug_capture(data, ROUNDS, &cfg, 0, &debug), 0U, "debug zero interval");

    siu_extract_init(&cfg, ROUND_INTERVAL_CLKS, 8200U);
    fails += expect_u32((uint32_t)siu_extract_debug_capture(data, 100, &cfg, 0, &debug), 0U, "debug insufficient rounds");

    siu_extract_init(&cfg, ROUND_INTERVAL_CLKS, 8200U);
    for (int p = 0; p < NUM_PLATEAUS; p++)
        cfg.plateau_start_us[p] = 131072U;
    fails += expect_u32((uint32_t)siu_extract_debug_capture(data, ROUNDS, &cfg, 0, &debug), 0U, "debug oversized start");
    return fails;
}

int main(void)
{
    int fails = 0;

    fails += run_exact_window_case();
    fails += run_spike_rejection_case();
    fails += run_noise_average_case();
    fails += run_negative_raw24_case();
    fails += run_short_rounds_case();
    fails += run_debug_capture_case();
    fails += run_debug_capture_negative_case();

    if (fails != 0)
        return 1;

    printf("PASS siu_extract synthetic steady extraction cases\n");
    return 0;
}
