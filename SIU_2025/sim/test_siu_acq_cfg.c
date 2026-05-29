#include <stdint.h>
#include <stdio.h>
#include "../vitis_ws/siu_fw/src/siu_acq_cfg.h"

static int expect_u32(uint32_t actual, uint32_t expected, const char *name)
{
    if (actual != expected) {
        printf("FAIL %s actual=%u expected=%u\n", name, (unsigned)actual, (unsigned)expected);
        return 1;
    }
    return 0;
}

int main(void)
{
    siu_acq_cfg_t cfg;
    int fails = 0;

    siu_acq_cfg_init(&cfg);

    fails += expect_u32(cfg.slot_ticks, 312500U, "slot_ticks");
    fails += expect_u32(cfg.vm_start_delay, 4000U, "vm_start_delay");
    fails += expect_u32(cfg.vm_sample_count, 1U, "vm_sample_count");
    fails += expect_u32(cfg.vm_mux_settle, 46U, "vm_mux_settle");
    fails += expect_u32(cfg.vm_oversample_log2, 0U, "vm_oversample_log2");
    fails += expect_u32(cfg.adc_cnv_period_clks, 50U, "adc_cnv_period_clks");
    fails += expect_u32(cfg.adc_effective_cnv_clks, 50U, "adc_effective_cnv_clks");
    fails += expect_u32(cfg.sen_round_interval, 200U, "sen_round_interval");
    fails += expect_u32(cfg.sen_start_delay, 8200U, "sen_start_delay");
    fails += expect_u32(cfg.sen_stop_margin, 1000U, "sen_stop_margin");
    fails += expect_u32(siu_acq_expected_rounds(&cfg, 0), 1516U, "coil0 expected_rounds");
    fails += expect_u32(siu_acq_expected_rounds(&cfg, 7), 1516U, "slot7 expected_rounds");
    fails += expect_u32(siu_acq_dma_bytes(1516U), 0xBD80U, "dma bytes per slot");

    if (fails != 0)
        return 1;

    printf("PASS siu_acq_cfg 1516-round timing\n");
    return 0;
}
