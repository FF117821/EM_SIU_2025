#ifndef SIU_EXTRACT_H
#define SIU_EXTRACT_H

#include <stdint.h>

#define NUM_PLATEAUS    4    /* high1, low1, high2, low2 */
#define NUM_CHANNELS    8

/* Configurable extraction parameters */
typedef struct {
    uint16_t settle_margin;     /* rounds to skip at plateau start (default 20) */
    uint16_t avg_count;         /* rounds to average per plateau (default 100) */
    /* Plateau boundary times in microseconds (from trigger) */
    uint32_t plateau_start_us[4];  /* high1, low1, high2, low2 start */
    uint32_t plateau_end_us[4];    /* high1, low1, high2, low2 end */
    uint16_t round_interval_us_x10;  /* round interval in 0.1us units */
} extract_cfg_t;

/* Per-slot extraction result */
typedef struct {
    int32_t plateau_val[NUM_CHANNELS][NUM_PLATEAUS]; /* high1,low1,high2,low2 per ch */
    int32_t slot_value[NUM_CHANNELS];                /* [(H1-L1)+(H2-L2)]/4 */
    uint16_t total_rounds;                           /* actual rounds in this slot */
} extract_result_t;

/* Initialize default extraction config.
 * cont_interval_clks: value of AD4030_CONT_INTERVAL register (clocks @ 100MHz)
 */
void siu_extract_init(extract_cfg_t *cfg, uint16_t cont_interval_clks);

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

#endif /* SIU_EXTRACT_H */
