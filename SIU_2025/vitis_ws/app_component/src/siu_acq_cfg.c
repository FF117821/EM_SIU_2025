#include "siu_acq_cfg.h"

#define SIU_VM_CHANNEL_COUNT 4U
#define SIU_VM_ADC_FIXED_TICKS 50U
#define SIU_VM_TO_SEN_GAP_CLKS 4000U

void siu_acq_cfg_init(siu_acq_cfg_t *cfg)
{
    uint32_t vm_samples;

    cfg->slot_ticks = SIU_SLOT_TICKS_DEFAULT;
    cfg->vm_window_ticks = SIU_VM_WINDOW_TICKS_DEFAULT;
    cfg->vm_start_delay = 4000U;
    cfg->vm_sample_interval = 0U;
    cfg->vm_sample_count = 1U;
    cfg->vm_mux_settle = SIU_VM_ADC_FIXED_TICKS - 4U;
    cfg->adc_cnv_period_clks = SIU_ADC_CNV_PERIOD_CLKS_DEFAULT;
    cfg->adc_effective_cnv_clks = SIU_ADC_EFFECTIVE_CNV_CLKS_DEFAULT;
    cfg->sen_mux_settle_fast = 10U;
    cfg->vm_oversample_log2 = 0U;
    vm_samples = (uint32_t)cfg->vm_sample_count << cfg->vm_oversample_log2;
    cfg->sen_start_delay = cfg->vm_start_delay + SIU_VM_CHANNEL_COUNT * vm_samples * SIU_VM_ADC_FIXED_TICKS + SIU_VM_TO_SEN_GAP_CLKS;
    cfg->sen_stop_margin = 1000U;
    cfg->sen_round_interval = cfg->adc_effective_cnv_clks * SIU_SEN_MUX_CHANNELS;
}

uint16_t siu_acq_expected_rounds(const siu_acq_cfg_t *cfg, uint8_t coil_id)
{
    uint32_t sen_start;
    uint32_t sen_end;
    uint32_t usable_ticks;
    uint32_t rounds;

    (void)coil_id;
    sen_start = cfg->sen_start_delay;

    sen_end = (cfg->slot_ticks > cfg->sen_stop_margin) ?
              (cfg->slot_ticks - cfg->sen_stop_margin) : 0U;

    if (sen_end <= sen_start || cfg->sen_round_interval == 0U)
        return 0U;

    usable_ticks = sen_end - sen_start;
    rounds = usable_ticks / cfg->sen_round_interval;
    if (rounds > 0xFFFFU)
        rounds = 0xFFFFU;

    return (uint16_t)rounds;
}

uint32_t siu_acq_dma_bytes(uint16_t expected_rounds)
{
    return (uint32_t)expected_rounds * SIU_NUM_SEN_LANES * SIU_SEN_WORD_BYTES;
}
