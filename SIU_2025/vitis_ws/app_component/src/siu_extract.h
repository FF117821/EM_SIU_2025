#ifndef SIU_EXTRACT_H
#define SIU_EXTRACT_H

#include <stdint.h>

#define NUM_PLATEAUS    4    /* low1, high1, low2, high2 */
#define NUM_CHANNELS    8
#define EXTRACT_DEBUG_SAMPLES 8

typedef struct {
    uint16_t settle_margin;        /* 平台起点后跳过的 round 数 */
    uint16_t avg_count;            /* 每个平台参与平均的 round 数 */
    uint32_t plateau_start_us[4];  /* low1, high1, low2, high2 起点 */
    uint32_t plateau_end_us[4];    /* low1, high1, low2, high2 终点 */
    uint32_t round_interval_clks;  /* 一个 8-lane SEN round 的 100MHz 时钟数 */
    uint32_t sen_start_delay_clks; /* SEN 数据相对 slot 起点的延迟 */
} extract_cfg_t;

/* Per-slot extraction result */
typedef struct {
    int32_t plateau_val[NUM_CHANNELS][NUM_PLATEAUS]; /* low1,high1,low2,high2 per ch */
    int32_t slot_value[NUM_CHANNELS];                /* [(H1-L1)+(H2-L2)]/4 */
    uint16_t total_rounds;                           /* actual rounds in this slot */
} extract_result_t;

typedef struct {
    uint8_t lane;
    uint16_t total_rounds;
    uint16_t index[NUM_PLATEAUS];
    int32_t raw[NUM_PLATEAUS][EXTRACT_DEBUG_SAMPLES];
    int32_t avg[NUM_PLATEAUS];
    int32_t diff[2];
    int32_t old_formula;
    int32_t avg_diff;
    int32_t d1_only;
    int32_t d2_only;
    int32_t span[NUM_PLATEAUS];
    int32_t slope[NUM_PLATEAUS];
} extract_debug_result_t;

/* 初始化默认稳态提取配置。 */
void siu_extract_init(extract_cfg_t *cfg,
                      uint32_t round_interval_clks,
                      uint32_t sen_start_delay_clks);

/* Run extraction on one slot's DDR data.
 * data: pointer to slot raw data (array of 32-bit words, 8 per round)
 * rounds: total rounds (from AD4030_CONT_COUNT)
 * cfg: extraction parameters
 * result: output
 */
void siu_extract_slot(const volatile uint32_t *data,
                      uint16_t rounds,
                      const extract_cfg_t *cfg,
                      extract_result_t *result);

int siu_extract_debug_capture(const volatile uint32_t *data,
                              uint16_t rounds,
                              const extract_cfg_t *cfg,
                              uint8_t lane,
                              extract_debug_result_t *result);

#endif /* SIU_EXTRACT_H */
