/*============================================================================
 * SIU Phase 5 — PS Firmware with Continuous Acquisition + DMA
 *
 * Flow:
 *   1. Platform init (UART0 debug @ 3Mbps, UART1 422 @ 3Mbps)
 *   2. Enable PL modules: 485 RX, AD4030 (continuous mode), DataProcessing, DAC
 *   3. Init DMA for pingpong DDR buffering
 *   4. Main loop:
 *      - Poll coil_id change → start DMA for current slot
 *      - Process previous slot: steady-state extraction → 422 frame TX
 *      - UART0 debug stream (optional, command-triggered)
 *
 * UART0 (MIO14/15): debug stream @ 3Mbps (also accepts DBG commands)
 * UART1 (MIO8/9):   422 data output, 3 Mbps
 *============================================================================*/

#include "xparameters.h"
#include "xil_printf.h"
#include "xuartps.h"
#include "xil_cache.h"
#include "sleep.h"
#include "siu_hw.h"
#include "siu_422_tx.h"
#include "siu_dma.h"
#include "siu_extract.h"
#include "siu_dbg_stream.h"
#include "siu_acq_cfg.h"

/*--------------------------------------------------------------------------
 * Configuration
 *--------------------------------------------------------------------------*/
#define SIU_BOARD_ID       0x01
#define UART1_BAUD_3MBPS   3000000
#define DMA_MAX_ROUNDS_PER_SLOT (DMA_SLOT_SIZE / (NUM_CHANNELS * sizeof(uint32_t)))
#define STATUS_PRINT_INTERVAL 50000000U
#define DROP_PRINT_INTERVAL   1024U
#define ADC_PROBE_TIMEOUT_US  20000U
#define SIU_AD4002_EXPECTED_ROUNDS 743U
#define DAC_MIDPOINT_CODE     0x8000U
#define DAC_CAL_AUTO_ENABLE_DEFAULT 0

/*--------------------------------------------------------------------------
 * UART instances
 *--------------------------------------------------------------------------*/
static XUartPs uart1;      /* 422 发送口 */
static XUartPs dbg_uart;   /* UART0 调试口 */
static uint32_t g_adc_type = ADC_TYPE_UNKNOWN;
static int dac_cal_auto_enabled = DAC_CAL_AUTO_ENABLE_DEFAULT;

/*--------------------------------------------------------------------------
 * UART1 初始化——422 发送口，3 Mbps，8N1
 *--------------------------------------------------------------------------*/
static int uart1_init(void)
{
    XUartPs_Config *cfg;
    int status;

    cfg = XUartPs_LookupConfig(XPAR_XUARTPS_1_BASEADDR);
    if (!cfg) {
        xil_printf("[ERR] UART1 config not found\r\n");
        return -1;
    }

    status = XUartPs_CfgInitialize(&uart1, cfg, cfg->BaseAddress);
    if (status != XST_SUCCESS) {
        xil_printf("[ERR] UART1 init fail: %d\r\n", status);
        return -1;
    }

    status = XUartPs_SetBaudRate(&uart1, UART1_BAUD_3MBPS);
    if (status != XST_SUCCESS) {
        xil_printf("[WARN] UART1 SetBaudRate 3M fail, setting manually\r\n");
        Xil_Out32(cfg->BaseAddress + XUARTPS_BAUDGEN_OFFSET, 1);
        Xil_Out32(cfg->BaseAddress + XUARTPS_BAUDDIV_OFFSET, 32);
    }

    XUartPs_SetOperMode(&uart1, XUARTPS_OPER_MODE_NORMAL);
    xil_printf("[OK] UART1 @ 3Mbps ready\r\n");
    return 0;
}

/*--------------------------------------------------------------------------
 * UART0 初始化——调试口，全程固定 3 Mbps
 *--------------------------------------------------------------------------*/
static int uart0_init_3mbps(void)
{
    XUartPs_Config *cfg;
    int status;

    cfg = XUartPs_LookupConfig(XPAR_XUARTPS_0_BASEADDR);
    if (!cfg) {
        xil_printf("[ERR] UART0 配置未找到\r\n");
        return -1;
    }

    status = XUartPs_CfgInitialize(&dbg_uart, cfg, cfg->BaseAddress);
    if (status != XST_SUCCESS) {
        xil_printf("[ERR] UART0 初始化失败: %d\r\n", status);
        return -1;
    }

    status = XUartPs_SetBaudRate(&dbg_uart, 3000000);
    if (status != XST_SUCCESS) {
        xil_printf("[WARN] UART0 设置 3M 失败，改用手工寄存器配置\r\n");
        Xil_Out32(cfg->BaseAddress + XUARTPS_BAUDGEN_OFFSET, 1);
        Xil_Out32(cfg->BaseAddress + XUARTPS_BAUDDIV_OFFSET, 32);
    }

    XUartPs_SetOperMode(&dbg_uart, XUARTPS_OPER_MODE_NORMAL);
    xil_printf("[OK] UART0 全程 3Mbps 调试口已就绪\r\n");
    return 0;
}

static const char *adc_type_name(uint32_t type)
{
    switch (type) {
    case ADC_TYPE_AD4030:
        return "AD4030";
    case ADC_TYPE_AD4002:
        return "AD4002";
    case ADC_TYPE_NONE:
        return "NONE";
    default:
        return "UNKNOWN";
    }
}

static int adc_wait_mode_probe(void)
{
    uint32_t status = 0;

    for (uint32_t wait_us = 0; wait_us < ADC_PROBE_TIMEOUT_US; wait_us++) {
        status = SIU_Rd(AD4030_BASE, ADC_MODE_STATUS);
        if ((status & ADC_MODE_STATUS_DONE) != 0U)
            break;
        usleep(1);
    }

    uint32_t id0 = SIU_Rd(AD4030_BASE, ADC_MODE_ID0);
    uint32_t id1 = SIU_Rd(AD4030_BASE, ADC_MODE_ID1);
    uint32_t err = SIU_Rd(AD4030_BASE, ADC_MODE_ERR);
    uint32_t type = status & ADC_MODE_STATUS_TYPE_MASK;
    g_adc_type = type;

    xil_printf("[ADC] detected=%s status=0x%08x id0=0x%08x id1=0x%08x err=0x%08x\r\n",
               adc_type_name(type),
               (unsigned int)status,
               (unsigned int)id0,
               (unsigned int)id1,
               (unsigned int)err);

    if ((status & ADC_MODE_STATUS_DONE) == 0U) {
        xil_printf("[ERR] ADC probe timeout\r\n");
        return -1;
    }
    if (type == ADC_TYPE_AD4030 && (status & ADC_MODE_STATUS_AD4030) != 0U)
        return 0;
    if (type == ADC_TYPE_AD4002 && (status & ADC_MODE_STATUS_AD4002_CAND) != 0U) {
        if ((status & ADC_MODE_STATUS_AD4002_CFG_OK) != 0U)
            xil_printf("[ADC] AD4002 config readback OK, acquisition enabled\r\n");
        else
            xil_printf("[ADC] AD4002 candidate detected, acquisition enabled without readback gate\r\n");
        return 0;
    }
    if (type == ADC_TYPE_NONE || (status & ADC_MODE_STATUS_OPEN) != 0U)
        xil_printf("[ERR] ADC input appears open or disconnected\r\n");
    else
        xil_printf("[ERR] ADC probe returned unsupported status\r\n");
    return -1;
}

static uint16_t siu_adc_expected_rounds(const siu_acq_cfg_t *cfg, uint8_t slot)
{
    if (g_adc_type == ADC_TYPE_AD4002)
        return SIU_AD4002_EXPECTED_ROUNDS;
    return siu_acq_expected_rounds(cfg, slot);
}

static uint32_t siu_adc_round_interval_clks(const siu_acq_cfg_t *cfg, uint16_t expected_rounds)
{
    if (g_adc_type == ADC_TYPE_AD4002 && expected_rounds != 0U) {
        uint32_t sen_end = (cfg->slot_ticks > cfg->sen_stop_margin) ?
                           (cfg->slot_ticks - cfg->sen_stop_margin) : 0U;
        if (sen_end > cfg->sen_start_delay)
            return (sen_end - cfg->sen_start_delay) / expected_rounds;
    }
    return cfg->sen_round_interval;
}

/*--------------------------------------------------------------------------
 * PL module init
 *--------------------------------------------------------------------------*/
static void pl_init(const siu_acq_cfg_t *acq_cfg)
{
    /* --- 485 接收 --- */
    SIU_Wr(UART485_BASE, UART485_CTRL, 0x00);
    SIU_Wr(UART485_BASE, UART485_BAUD_DIV, 100);
    SIU_Wr(UART485_BASE, UART485_CTRL, 0x01);
    xil_printf("[OK] 485 RX enabled (1Mbps, baud_div=100)\r\n");

    /* --- AD4030: enable + continuous mode --- */
    SIU_Wr(AD4030_BASE, AD4030_CTRL, 0x02);         /* clear */
    usleep(10);
    SIU_Wr(AD4030_BASE, AD4030_CTRL, 0x00);
    SIU_Wr(AD4030_BASE, AD4030_MUX_SETTLE, 200);    /* legacy settle */
    SIU_Wr(AD4030_BASE, AD4030_CNV_WIDTH, 2);
    SIU_Wr(AD4030_BASE, AD4030_OVERSAMPLE, 2);      /* legacy 4x (VM预留) */
    SIU_Wr(AD4030_BASE, AD4030_VM_CONFIG, ((uint32_t)acq_cfg->vm_oversample_log2 << 4) | 0x01U);    /* VM过采样由采集配置决定 */
    /* Continuous mode config */
    SIU_Wr(AD4030_BASE, AD4030_CONT_INTERVAL, acq_cfg->adc_cnv_period_clks);
    SIU_Wr(AD4030_BASE, AD4030_CONT_LIMIT, 0);
    SIU_Wr(AD4030_BASE, AD4030_MUX_SETTLE_FAST, acq_cfg->sen_mux_settle_fast);
    xil_printf("[OK] ADC prepared (continuous mode, cnv=%u clk round=%u clk)\r\n",
               (unsigned int)acq_cfg->adc_cnv_period_clks,
               (unsigned int)acq_cfg->sen_round_interval);

    /* --- Data Processing --- */
    SIU_Wr(DATA_PROC_BASE, DP_CTRL, 0x00);
    SIU_Wr(DATA_PROC_BASE, DP_GAIN_THRESH_HIGH, 0x6B0000);    // 高阈值加回滞后为 0x6E0000
    SIU_Wr(DATA_PROC_BASE, DP_GAIN_THRESH_LOW,  0x090000);    // 低阈值减回滞后为 0x060000
    SIU_Wr(DATA_PROC_BASE, DP_GAIN_HYST,        0x030000);    // 增益回滞，保护阈值区间稳定
    SIU_Wr(DATA_PROC_BASE, DP_IRQ_ENABLE, 0x03);
    SIU_Wr(DATA_PROC_BASE, DP_CTRL, 0x05);
    usleep(200);
    SIU_Wr(DATA_PROC_BASE, DP_CTRL, 0x00);
    usleep(10);
    SIU_Wr(DATA_PROC_BASE, DP_CTRL, 0x05);
    xil_printf("[OK] DataProcessing enabled (auto gain)\r\n");

    /* --- DAC Cal --- */
    dac_cal_auto_enabled = DAC_CAL_AUTO_ENABLE_DEFAULT;
    SIU_Wr(DAC_CAL_BASE, DAC_CTRL, 0x00);
    SIU_Wr(DAC_CAL_BASE, DAC_A_VAL, DAC_MIDPOINT_CODE);
    SIU_Wr(DAC_CAL_BASE, DAC_B_VAL, DAC_MIDPOINT_CODE);
    SIU_Wr(DAC_CAL_BASE, DAC_CAL_TARGET, DAC_MIDPOINT_CODE);
    SIU_Wr(DAC_CAL_BASE, DAC_CAL_STEP, 0x0001);
    if (g_adc_type == ADC_TYPE_AD4030) {
        SIU_Wr(DAC_CAL_BASE, DAC_CTRL, 0x03);
        SIU_Wr(DAC_CAL_BASE, DAC_CTRL, 0x03 | (1 << 8) | (1 << 9));
        xil_printf("[OK] DAC Cal midpoint=0x%04x auto=%s\r\n",
                   (unsigned int)DAC_MIDPOINT_CODE,
                   dac_cal_auto_enabled ? "on" : "off");
    } else {
        xil_printf("[ADC] DAC Cal disabled for AD4002 mode\r\n");
    }
}

/*--------------------------------------------------------------------------
 * Debug: print current status
 *--------------------------------------------------------------------------*/
static void print_status(uint32_t frame_cnt,
                         uint32_t tx422_cnt,
                         uint32_t drop_cnt,
                         uint8_t coil,
                         uint16_t rounds,
                         int prev_slot_idx,
                         int cur_buf)
{
    (void)coil;
    uint32_t good           = SIU_Rd(UART485_BASE, UART485_GOOD_CNT);
    uint32_t bad            = SIU_Rd(UART485_BASE, UART485_BAD_CNT);
    uint32_t uart485_status = SIU_Rd(UART485_BASE, UART485_STATUS);
    uint32_t uart485_coil   = SIU_Rd(UART485_BASE, UART485_COIL_ID);
    uint32_t uart485_cycle  = SIU_Rd(UART485_BASE, UART485_CYCLE_CNT);
    uint32_t adc_status     = SIU_Rd(AD4030_BASE, AD4030_STATUS);
    uint32_t adc_dbg_ctrl   = SIU_Rd(AD4030_BASE, AD4030_DBG_CTRL);
    uint32_t adc_dbg_status = SIU_Rd(AD4030_BASE, AD4030_DBG_STATUS);
    uint32_t adc_shift_a    = SIU_Rd(AD4030_BASE, AD4030_DBG_SHIFT_A);
    uint32_t adc_shift_b    = SIU_Rd(AD4030_BASE, AD4030_DBG_SHIFT_B);
    uint32_t adc_mode_st    = SIU_Rd(AD4030_BASE, ADC_MODE_STATUS);
    uint32_t adc_mode_id0   = SIU_Rd(AD4030_BASE, ADC_MODE_ID0);
    uint32_t adc_mode_id1   = SIU_Rd(AD4030_BASE, ADC_MODE_ID1);
    uint32_t adc_mode_err   = SIU_Rd(AD4030_BASE, ADC_MODE_ERR);
    uint32_t adc_sdo_order  = (adc_dbg_status >> 28) & 0x3;
    uint32_t adc_cfg_done   = (adc_dbg_status >> 27) & 0x1;
    uint32_t adc_cfg_cmd    = (adc_dbg_status >> 25) & 0x3;
    uint32_t adc_cfg_bit    = (adc_dbg_status >> 20) & 0x1F;
    uint32_t adc_vm_phase   = (adc_dbg_status >> 17) & 0x1;
    uint32_t adc_trig       = SIU_Rd(AD4030_BASE, AD4030_TRIG_CNT);
    uint32_t adc_coil       = SIU_Rd(AD4030_BASE, AD4030_COIL_ID);
    uint32_t adc_cont_ctrl  = SIU_Rd(AD4030_BASE, AD4030_CONT_CTRL);
    uint32_t adc_cont_cnt   = SIU_Rd(AD4030_BASE, AD4030_CONT_COUNT);
    uint32_t adc_last_cnt   = SIU_Rd(AD4030_BASE, AD4030_LAST_CONT_COUNT);
    uint32_t adc_expected   = SIU_Rd(AD4030_BASE, AD4030_EXPECTED_ROUNDS);
    uint32_t adc_slot_st    = SIU_Rd(AD4030_BASE, AD4030_SLOT_STATUS);
    uint32_t adc_cont_limit = SIU_Rd(AD4030_BASE, AD4030_CONT_LIMIT);
    uint32_t adc_cnv_min    = SIU_Rd(AD4030_BASE, AD4030_ACTUAL_CNV_MIN);
    uint32_t adc_cnv_max    = SIU_Rd(AD4030_BASE, AD4030_ACTUAL_CNV_MAX);
    uint32_t adc_cnv_missed = SIU_Rd(AD4030_BASE, AD4030_CNV_MISSED_CNT);
    uint32_t slot_last0     = SIU_Rd(AD4030_BASE, AD4030_SLOT_LAST_COUNT(0));
    uint32_t slot_last1     = SIU_Rd(AD4030_BASE, AD4030_SLOT_LAST_COUNT(1));
    uint32_t slot_last2     = SIU_Rd(AD4030_BASE, AD4030_SLOT_LAST_COUNT(2));
    uint32_t slot_last3     = SIU_Rd(AD4030_BASE, AD4030_SLOT_LAST_COUNT(3));
    uint32_t slot_last4     = SIU_Rd(AD4030_BASE, AD4030_SLOT_LAST_COUNT(4));
    uint32_t slot_last5     = SIU_Rd(AD4030_BASE, AD4030_SLOT_LAST_COUNT(5));
    uint32_t slot_last6     = SIU_Rd(AD4030_BASE, AD4030_SLOT_LAST_COUNT(6));
    uint32_t slot_last7     = SIU_Rd(AD4030_BASE, AD4030_SLOT_LAST_COUNT(7));
    uint32_t vm_status      = SIU_Rd(AD4030_BASE, AD4030_VM_STATUS);
    uint32_t vm0            = SIU_Rd(AD4030_BASE, AD4030_ADC1_VM0);
    uint32_t dac_vm_latest  = SIU_Rd(DAC_CAL_BASE, DAC_VM_LATEST);
    uint32_t dp_raw6        = SIU_Rd(DATA_PROC_BASE, DP_RAW_SEN(6));
    uint32_t dp_raw7        = SIU_Rd(DATA_PROC_BASE, DP_RAW_SEN(7));
    uint32_t dp_norm6       = SIU_Rd(DATA_PROC_BASE, DP_NORM_SEN(6));
    uint32_t dp_norm7       = SIU_Rd(DATA_PROC_BASE, DP_NORM_SEN(7));
    uint32_t dp_valid       = SIU_Rd(DATA_PROC_BASE, DP_VALID_STATUS);
    uint32_t dp_th_high     = SIU_Rd(DATA_PROC_BASE, DP_GAIN_THRESH_HIGH);
    uint32_t dp_th_low      = SIU_Rd(DATA_PROC_BASE, DP_GAIN_THRESH_LOW);
    uint32_t dp_hyst        = SIU_Rd(DATA_PROC_BASE, DP_GAIN_HYST);
    uint32_t dp_gain01      = SIU_Rd(DATA_PROC_BASE, DP_GAIN_STATE_01);
    uint32_t dp_gain23      = SIU_Rd(DATA_PROC_BASE, DP_GAIN_STATE_23);
    uint32_t dp_peak01      = SIU_Rd(DATA_PROC_BASE, DP_PEAK_01);
    uint32_t dp_gain_status = SIU_Rd(DATA_PROC_BASE, DP_GAIN_STATUS);
    uint32_t dp_gain_epoch  = SIU_Rd(DATA_PROC_BASE, DP_GAIN_EPOCH);
    uint32_t dp_dbg_eval    = SIU_Rd(DATA_PROC_BASE, DP_GAIN_DBG_EVAL);
    uint32_t dp_dbg_state   = SIU_Rd(DATA_PROC_BASE, DP_GAIN_DBG_STATE);
    uint32_t dp_dbg_peak0   = SIU_Rd(DATA_PROC_BASE, DP_GAIN_DBG_PEAK0);
    uint32_t dp_dbg_peak1   = SIU_Rd(DATA_PROC_BASE, DP_GAIN_DBG_PEAK1);
    uint32_t dp_dbg_low     = SIU_Rd(DATA_PROC_BASE, DP_GAIN_DBG_LOW);
    uint32_t dp_dbg_high    = SIU_Rd(DATA_PROC_BASE, DP_GAIN_DBG_HIGH);
    uint32_t dp_dbg_dwell   = SIU_Rd(DATA_PROC_BASE, DP_GAIN_DBG_DWELL);
    uint32_t dma_sr         = SIU_Rd(AXI_DMA_BASE, DMA_S2MM_DMASR);
    uint32_t dma_len        = SIU_Rd(AXI_DMA_BASE, DMA_S2MM_LENGTH);

    xil_printf("STAT good=%u bad=%u u485=0x%08x coil=%u cyc=%u adc=0x%08x dbg=0x%08x ctrl=0x%08x cfg=%u sdo=%u cmd=%u bit=%u vm=%u trig=%u adc_coil=%u cont=0x%08x/%u limit=%u expected=%u last=%u cnv=%u,%u miss=%u slot=0x%02x slot_last=%u,%u,%u,%u,%u,%u,%u,%u vm_st=0x%08x vm0=0x%08x dac_vm=0x%08x dma=0x%08x/0x%08x shA=0x%08x shB=0x%08x raw6=0x%08x raw7=0x%08x norm6=0x%08x norm7=0x%08x dp_valid=0x%08x gain_th=0x%08x,0x%08x,0x%08x gain=0x%08x,0x%08x peak01=0x%08x gst=0x%08x ep=0x%08x gdbg=0x%08x,0x%08x,0x%08x,0x%08x,0x%08x,0x%08x,0x%08x frames=%u tx422=%u drops=%u rounds=%u prev=%d buf=%d\r\n",
               (unsigned int)good,
               (unsigned int)bad,
               (unsigned int)uart485_status,
               (unsigned int)uart485_coil,
               (unsigned int)uart485_cycle,
               (unsigned int)adc_status,
               (unsigned int)adc_dbg_status,
               (unsigned int)adc_dbg_ctrl,
               (unsigned int)adc_cfg_done,
               (unsigned int)adc_sdo_order,
               (unsigned int)adc_cfg_cmd,
               (unsigned int)adc_cfg_bit,
               (unsigned int)adc_vm_phase,
               (unsigned int)adc_trig,
               (unsigned int)adc_coil,
               (unsigned int)adc_cont_ctrl,
               (unsigned int)adc_cont_cnt,
               (unsigned int)adc_cont_limit,
               (unsigned int)adc_expected,
               (unsigned int)adc_last_cnt,
               (unsigned int)adc_cnv_min,
               (unsigned int)adc_cnv_max,
               (unsigned int)adc_cnv_missed,
               (unsigned int)adc_slot_st,
               (unsigned int)slot_last0,
               (unsigned int)slot_last1,
               (unsigned int)slot_last2,
               (unsigned int)slot_last3,
               (unsigned int)slot_last4,
               (unsigned int)slot_last5,
               (unsigned int)slot_last6,
               (unsigned int)slot_last7,
               (unsigned int)vm_status,
               (unsigned int)vm0,
               (unsigned int)dac_vm_latest,
               (unsigned int)dma_sr,
               (unsigned int)dma_len,
               (unsigned int)adc_shift_a,
               (unsigned int)adc_shift_b,
               (unsigned int)dp_raw6,
               (unsigned int)dp_raw7,
               (unsigned int)dp_norm6,
               (unsigned int)dp_norm7,
               (unsigned int)dp_valid,
               (unsigned int)dp_th_high,
               (unsigned int)dp_th_low,
               (unsigned int)dp_hyst,
               (unsigned int)dp_gain01,
               (unsigned int)dp_gain23,
               (unsigned int)dp_peak01,
               (unsigned int)dp_gain_status,
               (unsigned int)dp_gain_epoch,
               (unsigned int)dp_dbg_eval,
               (unsigned int)dp_dbg_state,
               (unsigned int)dp_dbg_peak0,
               (unsigned int)dp_dbg_peak1,
               (unsigned int)dp_dbg_low,
               (unsigned int)dp_dbg_high,
               (unsigned int)dp_dbg_dwell,
               (unsigned int)frame_cnt,
               (unsigned int)tx422_cnt,
               (unsigned int)drop_cnt,
               (unsigned int)rounds,
               prev_slot_idx,
               cur_buf);

    xil_printf("  ADC_MODE: type=%s st=0x%08x id0=0x%08x id1=0x%08x err=0x%08x\r\n",
               adc_type_name(adc_mode_st & ADC_MODE_STATUS_TYPE_MASK),
               (unsigned int)adc_mode_st,
               (unsigned int)adc_mode_id0,
               (unsigned int)adc_mode_id1,
               (unsigned int)adc_mode_err);

    xil_printf("  DAC: auto=%s ctrl=0x%08x st=0x%08x a=0x%04x b=0x%04x target=0x%04x iter=%u\r\n",
               dac_cal_auto_enabled ? "on" : "off",
               (unsigned int)SIU_Rd(DAC_CAL_BASE, DAC_CTRL),
               (unsigned int)SIU_Rd(DAC_CAL_BASE, DAC_STATUS),
               (unsigned int)(SIU_Rd(DAC_CAL_BASE, DAC_A_VAL) & 0xFFFFU),
               (unsigned int)(SIU_Rd(DAC_CAL_BASE, DAC_B_VAL) & 0xFFFFU),
               (unsigned int)(SIU_Rd(DAC_CAL_BASE, DAC_CAL_TARGET) & 0xFFFFU),
               (unsigned int)(SIU_Rd(DAC_CAL_BASE, DAC_CAL_ITER_CNT) & 0xFFFFU));

    /* Hot-plug check */
    uint32_t irq_st = SIU_Rd(DATA_PROC_BASE, DP_IRQ_STATUS);
    if (irq_st) {
        uint32_t hp_raw = SIU_Rd(DATA_PROC_BASE, DP_HOT_PLUG_RAW);
        xil_printf("  HOT_PLUG: irq=0x%02x raw=0x%x\r\n",
                   (unsigned)irq_st, (unsigned)hp_raw);
        SIU_Wr(DATA_PROC_BASE, DP_IRQ_STATUS, irq_st);
    }
}

static void print_frame_mirror(const uint8_t *frame, int len)
{
    int32_t lane6 = siu_422_frame_lane_i32(frame, 6);
    int32_t lane7 = siu_422_frame_lane_i32(frame, 7);

    xil_printf("FRAME len=%d siu=0x%02x cyc=%u coil=%u gain=0x%02x l6=0x%08x l7=0x%08x crc=0x%02x%02x domain=voltage_q8_24 bytes=",
               len,
               (unsigned int)frame[2],
               (unsigned int)frame[3],
               (unsigned int)frame[4],
               (unsigned int)frame[5],
               (unsigned int)lane6,
               (unsigned int)lane7,
               (unsigned int)frame[FRAME_SIZE - 2],
               (unsigned int)frame[FRAME_SIZE - 1]);
    for (int i = 0; i < len; i++)
        xil_printf("%02x", (unsigned int)frame[i]);
    xil_printf("\r\n");
}

static uint8_t siu_gain_state_for_lane(uint32_t gain_01, uint32_t gain_23, int lane)
{
    if (lane < 4)
        return (uint8_t)((gain_01 >> (lane * 4)) & 0x03U);
    return (uint8_t)((gain_23 >> ((lane - 4) * 4)) & 0x03U);
}

static void print_uv_voltage(int32_t value)
{
    if (value < 0) {
        xil_printf("-");
        value = -value;
    }
    xil_printf("%d.%06d", (int)(value / 1000000), (int)(value % 1000000));
}

static void print_q8_24_voltage(int32_t value)
{
    int negative = 0;
    int64_t scaled_uv = (int64_t)value * 1000000LL;

    if (scaled_uv < 0) {
        negative = 1;
        scaled_uv = -scaled_uv;
    }

    scaled_uv = (scaled_uv + (1LL << 23)) >> 24;
    if (negative)
        xil_printf("-");
    xil_printf("%d.%06d", (int)(scaled_uv / 1000000LL), (int)(scaled_uv % 1000000LL));
}

static void print_i32_list(const int32_t values[EXTRACT_DEBUG_SAMPLES])
{
    for (int i = 0; i < EXTRACT_DEBUG_SAMPLES; i++)
        xil_printf("%s%d", (i == 0) ? "" : ",", (int)values[i]);
}

static void print_extract_mirror(uint8_t cycle,
                                 uint8_t slot,
                                 const extract_result_t *result,
                                 uint32_t gain_01,
                                 uint32_t gain_23,
                                 const uint32_t norm_value[NUM_SEN_LANES],
                                 int lane_filter)
{
    int first_lane = 0;
    int last_lane = NUM_SEN_LANES - 1;

    if (lane_filter >= 0 && lane_filter < NUM_SEN_LANES) {
        first_lane = lane_filter;
        last_lane = lane_filter;
    }

    xil_printf("EXTRACT cyc=%u slot=%u rounds=%u",
               (unsigned int)cycle,
               (unsigned int)slot,
               (unsigned int)result->total_rounds);
    if (first_lane == last_lane)
        xil_printf(" lane=%d", first_lane);
    xil_printf(" gain=");
    for (int lane = first_lane; lane <= last_lane; lane++)
        xil_printf("%s%u", (lane == first_lane) ? "" : ",",
                   (unsigned int)siu_gain_state_for_lane(gain_01, gain_23, lane));
    xil_printf(" slot_value=");
    for (int lane = first_lane; lane <= last_lane; lane++)
        xil_printf("%s%d", (lane == first_lane) ? "" : ",", (int)result->slot_value[lane]);
    xil_printf(" adc_uv=");
    for (int lane = first_lane; lane <= last_lane; lane++)
        xil_printf("%s%d", (lane == first_lane) ? "" : ",", (int)siu_adc_diff_uv(result->slot_value[lane]));
    xil_printf(" input_uv=");
    for (int lane = first_lane; lane <= last_lane; lane++) {
        uint8_t gain_state = siu_gain_state_for_lane(gain_01, gain_23, lane);
        xil_printf("%s%d", (lane == first_lane) ? "" : ",", (int)siu_input_uv(result->slot_value[lane], gain_state));
    }
    xil_printf(" vq8_24=");
    for (int lane = first_lane; lane <= last_lane; lane++)
        xil_printf("%s%08x", (lane == first_lane) ? "" : ",", (unsigned int)norm_value[lane]);
    xil_printf(" vq8_24_v=");
    for (int lane = first_lane; lane <= last_lane; lane++) {
        if (lane != first_lane)
            xil_printf(",");
        print_q8_24_voltage((int32_t)norm_value[lane]);
    }
    xil_printf(" plateau=");
    for (int lane = first_lane; lane <= last_lane; lane++) {
        xil_printf("%s%d/%d/%d/%d",
                   (lane == first_lane) ? "" : ",",
                   (int)result->plateau_val[lane][0],
                   (int)result->plateau_val[lane][1],
                   (int)result->plateau_val[lane][2],
                   (int)result->plateau_val[lane][3]);
    }
    xil_printf(" plateau_v=");
    for (int lane = first_lane; lane <= last_lane; lane++) {
        if (lane != first_lane)
            xil_printf(",");
        for (int phase = 0; phase < NUM_PLATEAUS; phase++) {
            if (phase != 0)
                xil_printf("/");
            print_uv_voltage(siu_adc_opamp_uv(result->plateau_val[lane][phase]));
        }
    }
    xil_printf("\r\n");
}

static void print_extract_raw_mirror(uint8_t cycle,
                                     uint8_t slot,
                                     const extract_debug_result_t *debug,
                                     uint8_t gain_state,
                                     uint32_t q8_24)
{
    xil_printf("EXTRACTRAW cyc=%u slot=%u lane=%u rounds=%u",
               (unsigned int)cycle,
               (unsigned int)slot,
               (unsigned int)debug->lane,
               (unsigned int)debug->total_rounds);
    xil_printf(" idx=%u,%u,%u,%u",
               (unsigned int)debug->index[0],
               (unsigned int)debug->index[1],
               (unsigned int)debug->index[2],
               (unsigned int)debug->index[3]);
    xil_printf(" l1_raw=");
    print_i32_list(debug->raw[0]);
    xil_printf(" h1_raw=");
    print_i32_list(debug->raw[1]);
    xil_printf(" l2_raw=");
    print_i32_list(debug->raw[2]);
    xil_printf(" h2_raw=");
    print_i32_list(debug->raw[3]);
    xil_printf(" avg=%d,%d,%d,%d",
               (int)debug->avg[0],
               (int)debug->avg[1],
               (int)debug->avg[2],
               (int)debug->avg[3]);
    xil_printf(" diff=%d,%d", (int)debug->diff[0], (int)debug->diff[1]);
    xil_printf(" formula=%d,%d,%d,%d",
               (int)debug->old_formula,
               (int)debug->avg_diff,
               (int)debug->d1_only,
               (int)debug->d2_only);
    xil_printf(" span=%d,%d,%d,%d",
               (int)debug->span[0],
               (int)debug->span[1],
               (int)debug->span[2],
               (int)debug->span[3]);
    xil_printf(" slope=%d,%d,%d,%d",
               (int)debug->slope[0],
               (int)debug->slope[1],
               (int)debug->slope[2],
               (int)debug->slope[3]);
    xil_printf(" gain=%u q8_24=%08x\r\n",
               (unsigned int)gain_state,
               (unsigned int)q8_24);
}

static void print_cycle_mirror(uint8_t cycle,
                               uint32_t cycle_valid_mask,
                               const uint32_t cycle_value[8][NUM_SEN_LANES],
                               const uint32_t cycle_gain01[8],
                               const uint32_t cycle_gain23[8])
{
    uint32_t complete = (cycle_valid_mask == 0xFFU) ? 1U : 0U;

    xil_printf("CYCLE cyc=%u valid=0x%02x complete=%u domain=voltage_q8_24 gain01=",
               (unsigned int)cycle,
               (unsigned int)cycle_valid_mask,
               (unsigned int)complete);
    for (int slot = 0; slot < 8; slot++)
        xil_printf("%s0x%04x", (slot == 0) ? "" : ",", (unsigned int)(cycle_gain01[slot] & 0xFFFFU));
    xil_printf(" gain23=");
    for (int slot = 0; slot < 8; slot++)
        xil_printf("%s0x%04x", (slot == 0) ? "" : ",", (unsigned int)(cycle_gain23[slot] & 0xFFFFU));
    xil_printf(" values=");
    for (int slot = 0; slot < 8; slot++) {
        for (int lane = 0; lane < NUM_SEN_LANES; lane++) {
            xil_printf("%s%08x",
                       (slot == 0 && lane == 0) ? "" : ",",
                       (unsigned int)cycle_value[slot][lane]);
        }
    }
    xil_printf("\r\n");
}

static int siu_arm_slot_dma(int buf,
                            uint8_t slot,
                            const uint16_t slot_expected_rounds[8])
{
    uint16_t expected_rounds = slot_expected_rounds[slot];
    uint32_t expected_dma_bytes = siu_acq_dma_bytes(expected_rounds);

    if (expected_rounds == 0U || expected_dma_bytes == 0U)
        return 0;

    siu_dma_start_s2mm(buf, slot, expected_dma_bytes);
    return 1;
}

static int siu_arm_next_slot_dma(int completed_buf,
                                 uint8_t completed_slot,
                                 const uint16_t slot_expected_rounds[8],
                                 int *next_buf_out,
                                 uint8_t *next_slot_out)
{
    uint8_t next_slot = (uint8_t)((completed_slot + 1U) & 0x07U);
    int next_buf = completed_buf;

    if (next_slot == 0U)
        next_buf = 1 - completed_buf;

    if (!siu_arm_slot_dma(next_buf, next_slot, slot_expected_rounds))
        return 0;

    if (next_buf_out)
        *next_buf_out = next_buf;
    if (next_slot_out)
        *next_slot_out = next_slot;
    return 1;
}

/*--------------------------------------------------------------------------
 * Main
 *--------------------------------------------------------------------------*/
int main(void)
{
    /* 先把 UART0 调试口固定到 3Mbps，确保后续所有启动日志都走同一波特率。 */
    if (uart0_init_3mbps() != 0) {
        xil_printf("[FATAL] UART0 init failed, halting\r\n");
        while (1) ;
    }

    xil_printf("\r\n==============================\r\n");
    xil_printf("SIU Firmware v0.2 (Continuous)\r\n");
    xil_printf("Board ID: %d\r\n", SIU_BOARD_ID);
    xil_printf("==============================\r\n");

    /* 再初始化 UART1 的 422 发送口。 */
    if (uart1_init() != 0) {
        xil_printf("[FATAL] UART1 init failed, halting\r\n");
        while (1) ;
    }

    siu_acq_cfg_t acq_cfg;
    siu_acq_cfg_init(&acq_cfg);

    /* Init all PL modules */
    pl_init(&acq_cfg);

    /* Init DMA */
    siu_dma_init();

    SIU_Wr(AD4030_BASE, AD4030_VM_START_DELAY, acq_cfg.vm_start_delay);
    SIU_Wr(AD4030_BASE, AD4030_VM_SAMPLE_INTERVAL, acq_cfg.vm_sample_interval);
    SIU_Wr(AD4030_BASE, AD4030_VM_SAMPLE_COUNT, acq_cfg.vm_sample_count);
    SIU_Wr(AD4030_BASE, AD4030_VM_MUX_SETTLE, acq_cfg.vm_mux_settle);
    SIU_Wr(AD4030_BASE, AD4030_SEN_START_DELAY, acq_cfg.sen_start_delay);
    SIU_Wr(AD4030_BASE, AD4030_SEN_STOP_MARGIN, acq_cfg.sen_stop_margin);
    SIU_Wr(AD4030_BASE, AD4030_SLOT_TICKS, acq_cfg.slot_ticks);
    SIU_Wr(AD4030_BASE, AD4030_CONT_CTRL, 0x00);
    SIU_Wr(AD4030_BASE, AD4030_CONT_LIMIT, 0);
    SIU_Wr(AD4030_BASE, AD4030_CTRL, 0x01);
    if (adc_wait_mode_probe() != 0) {
        SIU_Wr(AD4030_BASE, AD4030_CONT_CTRL, 0x00);
        SIU_Wr(AD4030_BASE, AD4030_CTRL, 0x00);
        xil_printf("[FATAL] ADC is not ready for acquisition\r\n");
        while (1) ;
    }

    uint16_t slot_expected_rounds[8];
    for (int i = 0; i < 8; i++)
        slot_expected_rounds[i] = siu_adc_expected_rounds(&acq_cfg, (uint8_t)i);

    uint32_t selected_adc_period_clks = (g_adc_type == ADC_TYPE_AD4002) ?
                                        100U : acq_cfg.adc_cnv_period_clks;
    uint32_t selected_sen_round_interval = siu_adc_round_interval_clks(&acq_cfg, slot_expected_rounds[0]);
    extract_cfg_t ext_cfg;
    siu_extract_init(&ext_cfg, selected_sen_round_interval, acq_cfg.sen_start_delay);

    SIU_Wr(AD4030_BASE, AD4030_CONT_INTERVAL, selected_adc_period_clks);
    SIU_Wr(AD4030_BASE, AD4030_CONT_LIMIT, slot_expected_rounds[0]);
    SIU_Wr(AD4030_BASE, AD4030_CONT_CTRL, 0x01);
    xil_printf("[ADC] %s expected_rounds=%u dma_bytes=%u adc_period=%u clk round_interval=%u clk\r\n",
               adc_type_name(g_adc_type),
               (unsigned int)slot_expected_rounds[0],
               (unsigned int)siu_acq_dma_bytes(slot_expected_rounds[0]),
               (unsigned int)selected_adc_period_clks,
               (unsigned int)selected_sen_round_interval);

    /* Init debug stream */
    dbg_stream_init();

    /* State variables */
    uint8_t prev_coil_id = 0xFF;
    uint32_t frame_cnt = 0;
    uint32_t tx422_cnt = 0;
    uint32_t status_timer = 0;
    uint32_t drop_cnt = 0;
    int status_request_pending = 0;
    int frame_request_pending = 0;
    int cycle_request_pending = 0;
    int extract_request_pending = 0;
    int extract_request_lane = -1;
    int extract_raw_request_pending = 0;
    int extract_raw_request_lane = 0;
    int cur_buf = 0;              /* pingpong: 0=A, 1=B */
    int prev_slot_valid = 0;
    int prev_slot_idx = -1;
    int prev_slot_buf = 0;
    uint16_t prev_round_count = 0;
    int prev_slot_pending = 0;
    int dma_arm_pending = 0;
    uint8_t dma_arm_slot = 0;
    int dma_arm_buf = 0;
    int wait_first_slot = 1;
    uint32_t cycle_valid_mask = 0;
    uint32_t cycle_norm_value[8][NUM_SEN_LANES] = {{0}};
    uint32_t cycle_gain01[8] = {0};
    uint32_t cycle_gain23[8] = {0};
    uint32_t cycle_dp_valid = 0;
    uint8_t cycle_snapshot_id = 0;
    int cycle_snapshot_initialized = 0;
    int cycle_frame_sent = 0;

    /* Buffers */
    uint8_t frame_buf[SIU_REALTIME_FRAME_SIZE];
    extract_result_t ext_result;

    xil_printf("[RUN] Entering main loop (continuous acquisition)...\r\n");

    while (1) {
        /* --- UART0 RX: check for debug commands --- */
        if (dbg_stream_status_requested()) {
            status_request_pending = 1;
        }
        if (dbg_stream_frame_requested()) {
            frame_request_pending = 1;
        }
        if (dbg_stream_cycle_requested()) {
            cycle_request_pending = 1;
        }
        if (dbg_stream_extract_requested()) {
            extract_request_pending = 1;
            extract_request_lane = dbg_stream_extract_lane();
        }
        if (dbg_stream_extract_raw_requested()) {
            extract_raw_request_pending = 1;
            extract_raw_request_lane = dbg_stream_extract_raw_lane();
        }
        int sdo_order = dbg_stream_take_sdo_order_request();
        if (sdo_order >= 0) {
            SIU_Wr(AD4030_BASE, AD4030_DBG_CTRL, (uint32_t)sdo_order);
            const char *sdo_desc = "4lane SDO0..3";
            if (sdo_order == 1) sdo_desc = "4lane SDO3..0";
            if (sdo_order == 2) sdo_desc = "single SDO0";
            xil_printf("[DBG] SDO mode=%d %s\r\n", sdo_order, sdo_desc);
        }
        int dac_auto_req = dbg_stream_take_dac_auto_request();
        if (dac_auto_req >= 0) {
            if (dac_auto_req <= 1)
                dac_cal_auto_enabled = dac_auto_req;
            xil_printf("[DBG] DAC auto=%s ctrl=0x%08x st=0x%08x a=0x%04x b=0x%04x iter=%u\r\n",
                       dac_cal_auto_enabled ? "on" : "off",
                       (unsigned int)SIU_Rd(DAC_CAL_BASE, DAC_CTRL),
                       (unsigned int)SIU_Rd(DAC_CAL_BASE, DAC_STATUS),
                       (unsigned int)(SIU_Rd(DAC_CAL_BASE, DAC_A_VAL) & 0xFFFFU),
                       (unsigned int)(SIU_Rd(DAC_CAL_BASE, DAC_B_VAL) & 0xFFFFU),
                       (unsigned int)(SIU_Rd(DAC_CAL_BASE, DAC_CAL_ITER_CNT) & 0xFFFFU));
        }
        dbg_stream_poll_rx();

        /* --- Detect coil_id change --- */
        uint8_t cur_coil = (uint8_t)SIU_Rd(UART485_BASE, UART485_COIL_ID);

        if (prev_slot_pending && prev_slot_valid) {
            uint32_t pending_dma_sr = 0;
            if (siu_dma_s2mm_error(&pending_dma_sr)) {
                xil_printf("[DROP] slot=%d DMA error sr=0x%08x\r\n", prev_slot_idx, (unsigned int)pending_dma_sr);
                siu_dma_reset_s2mm();
                prev_slot_pending = 0;
                prev_slot_valid = 0;
                dma_arm_pending = 0;
                continue;
            }
        }

        int completed_slot_ready = 0;
        int completed_slot_idx = prev_slot_idx;
        int completed_slot_buf = prev_slot_buf;

        if (prev_slot_pending && prev_slot_valid && siu_dma_s2mm_done()) {
            completed_slot_ready = 1;
            completed_slot_idx = prev_slot_idx;
            completed_slot_buf = prev_slot_buf;
            prev_slot_pending = 0;
            prev_slot_valid = 0;

            if (siu_arm_next_slot_dma(completed_slot_buf, (uint8_t)completed_slot_idx,
                                      slot_expected_rounds, &dma_arm_buf, &dma_arm_slot)) {
                prev_slot_valid = 1;
                prev_slot_pending = 1;
                prev_slot_idx = dma_arm_slot;
                prev_slot_buf = dma_arm_buf;
                cur_buf = dma_arm_buf;
            }
        }

        if (cur_coil != prev_coil_id) {
            uint8_t current_slot = (uint8_t)(cur_coil & 0x07U);

            if (wait_first_slot) {
                wait_first_slot = 0;
                prev_slot_valid = 0;
                prev_slot_pending = 0;
            } else if (prev_slot_pending && prev_slot_valid && ((uint8_t)prev_slot_idx != current_slot) && !siu_dma_s2mm_done()) {
                uint32_t late_dma_sr = siu_dma_s2mm_status();
                uint32_t late_cont_ctrl = SIU_Rd(AD4030_BASE, AD4030_CONT_CTRL) & 0x01U;
                uint8_t late_slot = (uint8_t)prev_slot_idx;

                cycle_valid_mask &= ~(1U << (late_slot & 0x07U));
                drop_cnt++;
                if (drop_cnt <= 8U || (drop_cnt % DROP_PRINT_INTERVAL) == 0U) {
                    xil_printf("[DROP] late DMA slot=%u cur=%u sr=0x%08x cnt=%u\r\n",
                               (unsigned int)late_slot,
                               (unsigned int)current_slot,
                               (unsigned int)late_dma_sr,
                               (unsigned int)drop_cnt);
                }
                SIU_Wr(AD4030_BASE, AD4030_CONT_CTRL, 0x00);
                siu_dma_reset_s2mm();
                SIU_Wr(AD4030_BASE, AD4030_CONT_CTRL, late_cont_ctrl);
                prev_slot_valid = 0;
                prev_slot_pending = 0;
                dma_arm_pending = 0;
            }

            if (!prev_slot_pending) {
                dma_arm_pending = 1;
                dma_arm_slot = current_slot;
                dma_arm_buf = cur_buf;
            }

            prev_coil_id = cur_coil;

            /* --- DAC 校准放在 EN1；默认关闭自动步进，避免中点电压被调走。 */
            if (dac_cal_auto_enabled && cur_coil == 0 && g_adc_type == ADC_TYPE_AD4030) {
                uint32_t vm_status = SIU_Rd(AD4030_BASE, AD4030_VM_STATUS);
                if ((vm_status & AD4030_VM_STATUS_GAIN_INVALID) == 0U) {
                    uint32_t vm0 = SIU_Rd(AD4030_BASE, AD4030_ADC1_VM0);
                    SIU_Wr(DAC_CAL_BASE, DAC_VM_LATEST, vm0 & 0x00FFFFFF);
                    uint32_t dac_ctrl = SIU_Rd(DAC_CAL_BASE, DAC_CTRL);
                    SIU_Wr(DAC_CAL_BASE, DAC_CTRL, dac_ctrl | (1 << 4));
                }
            }
        }

        if (dma_arm_pending && !prev_slot_pending) {
            if (siu_arm_slot_dma(dma_arm_buf, dma_arm_slot, slot_expected_rounds)) {
                prev_slot_valid = 1;
                prev_slot_pending = 1;
                prev_slot_idx = dma_arm_slot;
                prev_slot_buf = dma_arm_buf;
            } else {
                prev_slot_valid = 0;
                prev_slot_pending = 0;
            }
            dma_arm_pending = 0;
        }

        /* --- Process PREVIOUS slot once DMA has completed and PL已锁存最终轮数 --- */
        if (completed_slot_ready) {
            uint8_t slot_idx;
            uint16_t raw_round_count;

            slot_idx = (uint8_t)completed_slot_idx;
            raw_round_count = (uint16_t)SIU_Rd(AD4030_BASE, AD4030_SLOT_LAST_COUNT(slot_idx));
            prev_round_count = raw_round_count;
            uint16_t expected_rounds = slot_expected_rounds[slot_idx];

            uint32_t slot_status = SIU_Rd(AD4030_BASE, AD4030_SLOT_DONE_STATUS(slot_idx));
            uint32_t expected_rounds_hw = SIU_Rd(AD4030_BASE, AD4030_EXPECTED_ROUNDS);

            if (slot_status & AD4030_SLOT_INVALID_MASK) {
                cycle_valid_mask &= ~(1U << slot_idx);
                drop_cnt++;
                xil_printf("[DROP] slot=%d slot_status=0x%02x expected=%u last=%u cnt=%u\r\n",
                           completed_slot_idx,
                           (unsigned int)slot_status,
                           (unsigned int)expected_rounds_hw,
                           (unsigned int)raw_round_count,
                           (unsigned int)drop_cnt);
                SIU_Wr(AD4030_BASE, AD4030_SLOT_STATUS, slot_status);
                continue;
            }

            if (raw_round_count != expected_rounds) {
                cycle_valid_mask &= ~(1U << slot_idx);
                xil_printf("[DROP] slot=%d round mismatch expected=%u hw_expected=%u last=%u\r\n",
                           completed_slot_idx,
                           (unsigned int)expected_rounds,
                           (unsigned int)expected_rounds_hw,
                           (unsigned int)raw_round_count);
                continue;
            }

            if (prev_round_count > expected_rounds) {
                prev_round_count = expected_rounds;
            }
            if (prev_round_count > DMA_MAX_ROUNDS_PER_SLOT) {
                prev_round_count = DMA_MAX_ROUNDS_PER_SLOT;
            }

            /* Invalidate cache and run extraction */
            volatile uint32_t *slot_data = siu_dma_get_slot_ptr(
                completed_slot_buf, slot_idx);
            uint32_t data_bytes = (uint32_t)prev_round_count * NUM_CHANNELS * 4;
            Xil_DCacheInvalidateRange((UINTPTR)slot_data, data_bytes);

            siu_extract_slot(slot_data, prev_round_count, &ext_cfg, &ext_result);

            /* Read gain + cycle for 422 frame */
            uint8_t cycle = (uint8_t)SIU_Rd(UART485_BASE, UART485_CYCLE_CNT);
            uint32_t gain_01 = SIU_Rd(DATA_PROC_BASE, DP_GAIN_SNAPSHOT_01);
            uint32_t gain_23 = SIU_Rd(DATA_PROC_BASE, DP_GAIN_SNAPSHOT_23);
            uint32_t dp_valid = SIU_Rd(DATA_PROC_BASE, DP_VALID_STATUS);

            if (((dp_valid >> 3) & 0x1U) == 0U) {
                cycle_valid_mask &= ~(1U << slot_idx);
                drop_cnt++;
                if (drop_cnt <= 8U || (drop_cnt % DROP_PRINT_INTERVAL) == 0U) {
                    xil_printf("[DROP] slot=%d dp_valid=0x%08x cnt=%u\r\n",
                               completed_slot_idx,
                               (unsigned int)dp_valid,
                               (unsigned int)drop_cnt);
                }
                continue;
            }

            uint32_t frame_data[NUM_SEN_LANES];
            for (int i = 0; i < NUM_SEN_LANES; i++) {
                uint8_t gain_state = siu_gain_state_for_lane(gain_01, gain_23, i);
                frame_data[i] = (uint32_t)siu_normalize_q8_24(ext_result.slot_value[i], gain_state);
            }

            int len = 0;

            if (extract_request_pending) {
                extract_request_pending = 0;
                print_extract_mirror(cycle, slot_idx, &ext_result, gain_01, gain_23, frame_data, extract_request_lane);
            }

            if (extract_raw_request_pending) {
                extract_debug_result_t debug_result;
                uint8_t raw_lane = (extract_raw_request_lane >= 0 && extract_raw_request_lane < NUM_SEN_LANES) ?
                                   (uint8_t)extract_raw_request_lane : 0U;
                uint8_t gain_state = siu_gain_state_for_lane(gain_01, gain_23, raw_lane);

                extract_raw_request_pending = 0;
                if (siu_extract_debug_capture(slot_data, prev_round_count, &ext_cfg, raw_lane, &debug_result)) {
                    print_extract_raw_mirror(cycle, slot_idx, &debug_result, gain_state, frame_data[raw_lane]);
                } else {
                    xil_printf("EXTRACTRAW invalid slot=%u lane=%u rounds=%u\r\n",
                               (unsigned int)slot_idx,
                               (unsigned int)raw_lane,
                               (unsigned int)prev_round_count);
                }
            }

            if (cycle_snapshot_initialized && cycle != cycle_snapshot_id && !cycle_frame_sent && cycle_valid_mask != 0U) {
                uint16_t block_flags = EM_SIU_BLOCK_CRC_DOMAIN_OK;
                if (tx422_cnt == 0U)
                    block_flags |= EM_SIU_BLOCK_SEQ_RESET;
                if ((SIU_Rd(AD4030_BASE, AD4030_VM_STATUS) & AD4030_VM_STATUS_GAIN_INVALID) != 0U)
                    block_flags |= EM_SIU_BLOCK_VM_GAIN_INVALID;
                len = siu_422_build_realtime_frame(frame_buf, SIU_BOARD_ID, (uint8_t)tx422_cnt,
                                                   (uint8_t)cycle_valid_mask, 0xFFU, cycle_dp_valid,
                                                   frame_cnt, block_flags, drop_cnt,
                                                   cycle_gain01, cycle_gain23, cycle_norm_value);
                siu_422_send(uart1.Config.BaseAddress, frame_buf, len);
                tx422_cnt++;
                cycle_frame_sent = 1;
            }

            if (!cycle_snapshot_initialized || cycle != cycle_snapshot_id || slot_idx == 0U) {
                cycle_snapshot_initialized = 1;
                cycle_snapshot_id = cycle;
                cycle_valid_mask = 0;
                cycle_dp_valid = 0;
                cycle_frame_sent = 0;
                for (int slot = 0; slot < 8; slot++) {
                    cycle_gain01[slot] = 0;
                    cycle_gain23[slot] = 0;
                    for (int lane = 0; lane < NUM_SEN_LANES; lane++)
                        cycle_norm_value[slot][lane] = 0;
                }
            }

            if (frame_request_pending) {
                frame_request_pending = 0;
                len = siu_422_build_frame(frame_buf, SIU_BOARD_ID, cycle,
                                          slot_idx,
                                          gain_01, gain_23, frame_data);
                print_frame_mirror(frame_buf, len);
            }

            if (slot_idx < 8) {
                for (int lane = 0; lane < NUM_SEN_LANES; lane++)
                    cycle_norm_value[slot_idx][lane] = frame_data[lane];
                cycle_gain01[slot_idx] = gain_01;
                cycle_gain23[slot_idx] = gain_23;
                cycle_dp_valid = dp_valid;
                cycle_valid_mask |= (1U << slot_idx);
            }

            if (cycle_valid_mask == 0xFFU && !cycle_frame_sent) {
                uint16_t block_flags = EM_SIU_BLOCK_CRC_DOMAIN_OK;
                if (tx422_cnt == 0U)
                    block_flags |= EM_SIU_BLOCK_SEQ_RESET;
                if ((SIU_Rd(AD4030_BASE, AD4030_VM_STATUS) & AD4030_VM_STATUS_GAIN_INVALID) != 0U)
                    block_flags |= EM_SIU_BLOCK_VM_GAIN_INVALID;
                len = siu_422_build_realtime_frame(frame_buf, SIU_BOARD_ID, (uint8_t)tx422_cnt,
                                                   (uint8_t)cycle_valid_mask, 0xFFU, cycle_dp_valid,
                                                   frame_cnt, block_flags, drop_cnt,
                                                   cycle_gain01, cycle_gain23, cycle_norm_value);
                siu_422_send(uart1.Config.BaseAddress, frame_buf, len);
                tx422_cnt++;
                cycle_frame_sent = 1;
            }

            if (cycle_request_pending && cycle_valid_mask == 0xFFU) {
                cycle_request_pending = 0;
                print_cycle_mirror(cycle_snapshot_id, cycle_valid_mask, cycle_norm_value, cycle_gain01, cycle_gain23);
            }

            /* UART0 raw诊断流输出64点单行，降低连续保存时的阻塞。 */
            if (dbg_stream_active()) {
                dbg_stream_feed_slot(cycle, slot_idx, slot_data, prev_round_count);
            }
            frame_cnt++;

            if (status_request_pending) {
                status_request_pending = 0;
                print_status(frame_cnt, tx422_cnt, drop_cnt, cur_coil,
                             prev_round_count, completed_slot_idx, cur_buf);
            }
        }

        status_timer++;
        if (status_timer >= STATUS_PRINT_INTERVAL) {
            status_timer = 0;
        }
    }

    return 0;
}
