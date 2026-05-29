#ifndef SIU_ACQ_CFG_H
#define SIU_ACQ_CFG_H

#include <stdint.h>

#define SIU_SLOT_TICKS_DEFAULT          312500U
#define SIU_VM_WINDOW_TICKS_DEFAULT      31250U
#define SIU_NUM_SEN_LANES                    8U
#define SIU_SEN_WORD_BYTES                   4U
#define SIU_AXI_CLK_HZ              100000000U
#define SIU_TICKS_PER_US                  100U
#define SIU_ADC_CNV_PERIOD_CLKS_DEFAULT    50U
#define SIU_ADC_EFFECTIVE_CNV_CLKS_DEFAULT 50U
#define SIU_SEN_MUX_CHANNELS                4U

typedef struct {
    uint32_t slot_ticks;
    uint32_t vm_window_ticks;
    uint32_t vm_start_delay;
    uint16_t vm_sample_interval;
    uint16_t vm_sample_count;
    uint16_t vm_mux_settle;
    uint16_t adc_cnv_period_clks;
    uint16_t adc_effective_cnv_clks;
    uint16_t sen_mux_settle_fast;
    uint8_t  vm_oversample_log2;
    uint32_t sen_start_delay;
    uint32_t sen_stop_margin;
    uint32_t sen_round_interval;
} siu_acq_cfg_t;

void siu_acq_cfg_init(siu_acq_cfg_t *cfg);
uint16_t siu_acq_expected_rounds(const siu_acq_cfg_t *cfg, uint8_t coil_id);
uint32_t siu_acq_dma_bytes(uint16_t expected_rounds);

#endif /* SIU_ACQ_CFG_H */
