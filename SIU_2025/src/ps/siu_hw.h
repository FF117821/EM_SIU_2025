#ifndef SIU_HW_H
#define SIU_HW_H

#include "xil_io.h"
#include <stdint.h>

/*============================================================================
 * SIU PL Module Base Addresses (from BD address editor)
 *============================================================================*/
#define UART485_BASE        0x43C00000U
#define AD4030_BASE         0x43C10000U
#define DATA_PROC_BASE      0x43C20000U
#define DAC_CAL_BASE        0x43C30000U
#define AXI_DMA_BASE        0x43C40000U

/*============================================================================
 * axi_uart_485_siu  (ADDR_WIDTH=5, 32 bytes)
 *============================================================================*/
#define UART485_CTRL        0x00   /* [0]enable [1]clear_counters */
#define UART485_STATUS      0x04   /* [7:0]last_coil_id [15:8]last_cycle_cnt */
#define UART485_BAUD_DIV    0x08   /* default 6 for 1Mbps@100MHz */
#define UART485_GOOD_CNT    0x0C   /* RO */
#define UART485_BAD_CNT     0x10   /* RO */
#define UART485_COIL_ID     0x14   /* RO */
#define UART485_CYCLE_CNT   0x18   /* RO */

/*============================================================================
 * axi_ad4030_24  (ADDR_WIDTH=8, continuous acquisition support)
 *============================================================================*/
#define AD4030_CTRL         0x00   /* [0]enable [1]clear */
#define AD4030_STATUS       0x04   /* [0]busy [7:4]current_mux_ch */
#define AD4030_MUX_SETTLE   0x08   /* mux settling clocks (default 200) */
#define AD4030_CNV_WIDTH    0x0C   /* CNV pulse width (default 2) */
#define AD4030_VM_CONFIG    0x10   /* [0]vm_enable [7:4]vm_sample_count_log2 */
#define AD4030_OVERSAMPLE   0x14   /* [3:0]SEN oversample_log2 (default 2) */
#define AD4030_SAMPLE_CNT   0x18   /* RO */
#define AD4030_COIL_ID      0x1C   /* RO */
#define AD4030_ADC1_SEN0    0x20   /* RO */
#define AD4030_ADC1_SEN1    0x24
#define AD4030_ADC1_SEN2    0x28
#define AD4030_ADC1_SEN3    0x2C
#define AD4030_ADC2_SEN0    0x30
#define AD4030_ADC2_SEN1    0x34
#define AD4030_ADC2_SEN2    0x38
#define AD4030_ADC2_SEN3    0x3C
#define AD4030_ADC1_VM0     0x40
#define AD4030_ADC1_VM1     0x44
#define AD4030_ADC1_VM2     0x48
#define AD4030_ADC1_VM3     0x4C
#define AD4030_ADC2_VM0     0x50
#define AD4030_ADC2_VM1     0x54
#define AD4030_ADC2_VM2     0x58
#define AD4030_ADC2_VM3     0x5C
#define AD4030_TRIG_CNT     0x60   /* RO */
/* Continuous acquisition registers */
#define AD4030_CONT_CTRL       0x68   /* [0]cont_enable [1]cont_running(RO) */
#define AD4030_CONT_INTERVAL   0x6C   /* sampling interval in clocks (default 50) */
#define AD4030_CONT_COUNT      0x70   /* RO: rounds completed this slot */
#define AD4030_CONT_LIMIT      0x74   /* max rounds per slot (0=unlimited) */
#define AD4030_MUX_SETTLE_FAST 0x78   /* fast settle for continuous mode (default 20) */

/*============================================================================
 * axi_data_processing  (ADDR_WIDTH=8)
 *============================================================================*/
#define DP_CTRL             0x00   /* [0]enable [1]clear [2]gain_auto_en */
#define DP_STATUS           0x04   /* [0]spi_busy */
#define DP_IO_SPI_CMD       0x08   /* PS manual SPI */
#define DP_IO_SPI_RDATA     0x0C   /* PS manual SPI read */
#define DP_GAIN_THRESH_HIGH 0x10
#define DP_GAIN_THRESH_LOW  0x14
#define DP_GAIN_HYST        0x18
#define DP_HOT_PLUG_RAW     0x1C   /* RO */
#define DP_HOT_PLUG_MASK    0x20
#define DP_IRQ_STATUS       0x24   /* RW1C */
#define DP_IRQ_ENABLE       0x28
#define DP_GAIN_STATE_01    0x2C   /* lanes 0-3, 4-bit fields each */
#define DP_GAIN_STATE_23    0x30   /* lanes 4-7, 4-bit fields each */
#define DP_PEAK_01          0x34
#define DP_PEAK_23          0x38
#define DP_PEAK_45          0x3C
#define DP_PEAK_67          0x40
#define DP_RAW_SEN(n)       (0x44 + (n)*4)  /* n=0..7, RO */
#define DP_NORM_SEN(n)      (0x64 + (n)*4)  /* n=0..7, RO, Q8.24 */
#define DP_COIL_ID          0x84   /* RO */

/*============================================================================
 * axi_dac_cal  (ADDR_WIDTH=6)
 *============================================================================*/
#define DAC_CTRL            0x00   /* [0]enable [1]dac_rst_n [4]cal_step_trig [5]cal_ch_sel
                                      [8]dac_a_wr_trig [9]dac_b_wr_trig */
#define DAC_STATUS          0x04   /* [0]spi_busy [1]cal_done(W1C) */
#define DAC_A_VAL           0x08   /* [15:0] default 0x8000 */
#define DAC_B_VAL           0x0C   /* [15:0] default 0x8000 */
#define DAC_CAL_TARGET      0x10   /* [15:0] default 0x8000 */
#define DAC_CAL_STEP        0x14   /* [15:0] default 0x0001 */
#define DAC_CAL_ERROR       0x18   /* [31:0] signed RO */
#define DAC_VM_LATEST       0x1C   /* [23:0] RW */
#define DAC_CAL_ITER_CNT    0x20   /* [15:0] RO */

/*============================================================================
 * Xilinx AXI DMA (Simple mode, S2MM channel)
 *============================================================================*/
#define DMA_S2MM_DMACR      0x30   /* S2MM DMA Control */
#define DMA_S2MM_DMASR      0x34   /* S2MM DMA Status */
#define DMA_S2MM_DA          0x48   /* S2MM Destination Address */
#define DMA_S2MM_LENGTH      0x58   /* S2MM Transfer Length (writing starts xfer) */

/*============================================================================
 * Helper macros
 *============================================================================*/
static inline uint32_t SIU_Rd(uint32_t base, uint32_t off)
{
    return Xil_In32(base + off);
}

static inline void SIU_Wr(uint32_t base, uint32_t off, uint32_t val)
{
    Xil_Out32(base + off, val);
}

/* Gain state encoding: 2'b00=51x, 2'b01=15x, 2'b10=1x */
#define GAIN_51X  0
#define GAIN_15X  1
#define GAIN_1X   2

#endif /* SIU_HW_H */
