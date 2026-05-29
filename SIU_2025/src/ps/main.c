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

/*--------------------------------------------------------------------------
 * Configuration
 *--------------------------------------------------------------------------*/
#define SIU_BOARD_ID       0x01
#define UART1_BAUD_3MBPS   3000000
#define CONT_INTERVAL_CLKS 50        /* 500ns @ 100MHz → 2MSPS ADC rate */

/*--------------------------------------------------------------------------
 * UART instances
 *--------------------------------------------------------------------------*/
static XUartPs uart1;   /* 422 TX */

/*--------------------------------------------------------------------------
 * UART1 init — 3 Mbps, 8N1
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
 * UART0 reconfigure to 3Mbps (for debug stream bandwidth)
 *--------------------------------------------------------------------------*/
static void uart0_set_3mbps(void)
{
    /* Manual baud: CD=1, BDIV=32 → 100M / (1×33) = 3.03 Mbps */
    Xil_Out32(XPAR_XUARTPS_0_BASEADDR + XUARTPS_BAUDGEN_OFFSET, 1);
    Xil_Out32(XPAR_XUARTPS_0_BASEADDR + XUARTPS_BAUDDIV_OFFSET, 32);
    xil_printf("[OK] UART0 @ 3Mbps (debug stream)\r\n");
}

/*--------------------------------------------------------------------------
 * PL module init
 *--------------------------------------------------------------------------*/
static void pl_init(void)
{
    /* --- 485 RX --- */
    SIU_Wr(UART485_BASE, UART485_CTRL, 0x00);
    SIU_Wr(UART485_BASE, UART485_BAUD_DIV, 6);
    SIU_Wr(UART485_BASE, UART485_CTRL, 0x01);
    xil_printf("[OK] 485 RX enabled\r\n");

    /* --- AD4030: enable + continuous mode --- */
    SIU_Wr(AD4030_BASE, AD4030_CTRL, 0x02);         /* clear */
    usleep(10);
    SIU_Wr(AD4030_BASE, AD4030_CTRL, 0x00);
    SIU_Wr(AD4030_BASE, AD4030_MUX_SETTLE, 200);    /* legacy settle */
    SIU_Wr(AD4030_BASE, AD4030_CNV_WIDTH, 2);
    SIU_Wr(AD4030_BASE, AD4030_OVERSAMPLE, 2);      /* legacy 4x (for VM) */
    SIU_Wr(AD4030_BASE, AD4030_VM_CONFIG, 0x41);    /* vm_enable + log2=4 */
    /* Continuous mode config */
    SIU_Wr(AD4030_BASE, AD4030_CONT_INTERVAL, CONT_INTERVAL_CLKS);
    SIU_Wr(AD4030_BASE, AD4030_CONT_LIMIT, 0);      /* unlimited */
    SIU_Wr(AD4030_BASE, AD4030_MUX_SETTLE_FAST, 20);/* 200ns fast settle */
    SIU_Wr(AD4030_BASE, AD4030_CONT_CTRL, 0x01);    /* cont_enable */
    SIU_Wr(AD4030_BASE, AD4030_CTRL, 0x01);         /* enable */
    xil_printf("[OK] AD4030 enabled (continuous mode, %d clk interval)\r\n",
               CONT_INTERVAL_CLKS);

    /* --- Data Processing --- */
    SIU_Wr(DATA_PROC_BASE, DP_CTRL, 0x00);
    SIU_Wr(DATA_PROC_BASE, DP_GAIN_THRESH_HIGH, 0x600000);
    SIU_Wr(DATA_PROC_BASE, DP_GAIN_THRESH_LOW,  0x133333);
    SIU_Wr(DATA_PROC_BASE, DP_GAIN_HYST,        0x0CCCCC);
    SIU_Wr(DATA_PROC_BASE, DP_IRQ_ENABLE, 0x03);
    SIU_Wr(DATA_PROC_BASE, DP_CTRL, 0x05);
    xil_printf("[OK] DataProcessing enabled (auto gain)\r\n");

    /* --- DAC Cal --- */
    SIU_Wr(DAC_CAL_BASE, DAC_CTRL, 0x00);
    SIU_Wr(DAC_CAL_BASE, DAC_A_VAL, 0x8000);
    SIU_Wr(DAC_CAL_BASE, DAC_B_VAL, 0x8000);
    SIU_Wr(DAC_CAL_BASE, DAC_CAL_TARGET, 0x8000);
    SIU_Wr(DAC_CAL_BASE, DAC_CAL_STEP, 0x0001);
    SIU_Wr(DAC_CAL_BASE, DAC_CTRL, 0x03);
    SIU_Wr(DAC_CAL_BASE, DAC_CTRL, 0x03 | (1 << 8) | (1 << 9));
    xil_printf("[OK] DAC Cal enabled (midpoint)\r\n");
}

/*--------------------------------------------------------------------------
 * Debug: print current status
 *--------------------------------------------------------------------------*/
static void print_status(uint32_t frame_cnt, uint8_t coil, uint16_t rounds)
{
    uint32_t good = SIU_Rd(UART485_BASE, UART485_GOOD_CNT);
    uint32_t bad  = SIU_Rd(UART485_BASE, UART485_BAD_CNT);
    uint32_t trig = SIU_Rd(AD4030_BASE,  AD4030_TRIG_CNT);
    xil_printf("485: good=%lu bad=%lu | ADC trig=%lu\r\n",
               (unsigned long)good, (unsigned long)bad, (unsigned long)trig);
    xil_printf("  frames=%lu coil=%d rounds=%d\r\n",
               (unsigned long)frame_cnt, coil, rounds);

    /* Hot-plug check */
    uint32_t irq_st = SIU_Rd(DATA_PROC_BASE, DP_IRQ_STATUS);
    if (irq_st) {
        uint32_t hp_raw = SIU_Rd(DATA_PROC_BASE, DP_HOT_PLUG_RAW);
        xil_printf("  HOT_PLUG: irq=0x%02x raw=0x%x\r\n",
                   (unsigned)irq_st, (unsigned)hp_raw);
        SIU_Wr(DATA_PROC_BASE, DP_IRQ_STATUS, irq_st);
    }
}

/*--------------------------------------------------------------------------
 * Main
 *--------------------------------------------------------------------------*/
int main(void)
{
    xil_printf("\r\n==============================\r\n");
    xil_printf("SIU Firmware v0.2 (Continuous)\r\n");
    xil_printf("Board ID: %d\r\n", SIU_BOARD_ID);
    xil_printf("==============================\r\n");

    /* Init UART1 for 422 TX */
    if (uart1_init() != 0) {
        xil_printf("[FATAL] UART1 init failed, halting\r\n");
        while (1) ;
    }

    /* Init all PL modules */
    pl_init();

    /* Init DMA */
    siu_dma_init();

    /* Init extraction config */
    extract_cfg_t ext_cfg;
    siu_extract_init(&ext_cfg, CONT_INTERVAL_CLKS);

    /* Init debug stream */
    dbg_stream_init();

    /* Reconfigure UART0 to 3Mbps for debug streaming */
    uart0_set_3mbps();

    /* State variables */
    uint8_t prev_coil_id = 0xFF;
    uint32_t frame_cnt = 0;
    uint32_t status_timer = 0;
    int cur_buf = 0;              /* pingpong: 0=A, 1=B */
    int prev_slot_valid = 0;
    int prev_slot_idx = -1;
    uint16_t prev_round_count = 0;

    /* Buffers */
    uint8_t frame_buf[FRAME_SIZE];
    extract_result_t ext_result;

    /* Expected DMA transfer size per slot: ~1500 rounds × 8 channels × 4 bytes */
    uint32_t expected_dma_bytes = 1500 * NUM_CHANNELS * 4;

    xil_printf("[RUN] Entering main loop (continuous acquisition)...\r\n");

    while (1) {
        /* --- UART0 RX: check for debug commands --- */
        uint32_t uart0_sr = Xil_In32(XPAR_XUARTPS_0_BASEADDR + 0x2C);
        if (!(uart0_sr & 0x02)) {  /* bit1=RX_EMPTY, 0 means data available */
            char c = (char)Xil_In32(XPAR_XUARTPS_0_BASEADDR + 0x30);
            dbg_stream_rx_char(c);
        }

        /* --- Detect coil_id change --- */
        uint8_t cur_coil = (uint8_t)SIU_Rd(DATA_PROC_BASE, DP_COIL_ID);

        if (cur_coil != prev_coil_id) {
            /* --- Process PREVIOUS slot (if DMA data ready) --- */
            if (prev_slot_valid && siu_dma_s2mm_done()) {
                prev_round_count = (uint16_t)SIU_Rd(AD4030_BASE, AD4030_CONT_COUNT);

                /* Invalidate cache and run extraction */
                volatile uint32_t *slot_data = siu_dma_get_slot_ptr(
                    1 - cur_buf, prev_slot_idx);
                uint32_t data_bytes = (uint32_t)prev_round_count * NUM_CHANNELS * 4;
                Xil_DCacheInvalidateRange((UINTPTR)slot_data, data_bytes);

                siu_extract_slot(slot_data, prev_round_count, &ext_cfg, &ext_result);

                /* Read gain + cycle for 422 frame */
                uint8_t cycle = (uint8_t)SIU_Rd(UART485_BASE, UART485_CYCLE_CNT);
                uint32_t gain_01 = SIU_Rd(DATA_PROC_BASE, DP_GAIN_STATE_01);
                uint32_t gain_23 = SIU_Rd(DATA_PROC_BASE, DP_GAIN_STATE_23);

                /* Use slot_value as 422 frame data */
                uint32_t frame_data[NUM_SEN_LANES];
                for (int i = 0; i < NUM_SEN_LANES; i++)
                    frame_data[i] = (uint32_t)ext_result.slot_value[i];

                int len = siu_422_build_frame(frame_buf, SIU_BOARD_ID, cycle,
                                              (uint8_t)prev_slot_idx,
                                              gain_01, gain_23, frame_data);
                siu_422_send(uart1.Config.BaseAddress, frame_buf, len);
                frame_cnt++;
            }

            /* --- Start DMA for CURRENT slot --- */
            siu_dma_start_s2mm(cur_buf, cur_coil, expected_dma_bytes);
            prev_slot_valid = 1;
            prev_slot_idx = cur_coil;

            /* --- Cycle boundary: switch pingpong buffer --- */
            if (prev_coil_id == 7 && cur_coil == 0) {
                cur_buf = 1 - cur_buf;
            }

            prev_coil_id = cur_coil;

            /* --- DAC cal on EN1 (coil 0) --- */
            if (cur_coil == 0) {
                uint32_t vm0 = SIU_Rd(AD4030_BASE, AD4030_ADC1_VM0);
                SIU_Wr(DAC_CAL_BASE, DAC_VM_LATEST, vm0 & 0x00FFFFFF);
                uint32_t dac_ctrl = SIU_Rd(DAC_CAL_BASE, DAC_CTRL);
                SIU_Wr(DAC_CAL_BASE, DAC_CTRL, dac_ctrl | (1 << 4));
            }
        }

        /* --- Periodic status (reduced when debug streaming) --- */
        status_timer++;
        if (status_timer >= 500000 && !dbg_stream_active()) {
            status_timer = 0;
            print_status(frame_cnt, prev_coil_id, prev_round_count);
        }
    }

    return 0;
}
