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
#define UART485_BAUD_DIV    0x08   /* 默认 100，对应 100MHz 下 1Mbps */
#define UART485_GOOD_CNT    0x0C   /* RO */
#define UART485_BAD_CNT     0x10   /* RO */
#define UART485_COIL_ID     0x14   /* RO */
#define UART485_CYCLE_CNT   0x18   /* RO */

/*============================================================================
 * axi_ad4030_24  (ADDR_WIDTH=9，支持连续采集)
 *============================================================================*/
#define AD4030_CTRL         0x00   /* [0]enable [1]clear */
#define AD4030_STATUS       0x04   /* [0]busy [7:4]current_mux_ch */
#define AD4030_MUX_SETTLE   0x08   /* mux settling clocks (default 200) */
#define AD4030_CNV_WIDTH    0x0C   /* CNV pulse width (default 2) */
#define AD4030_VM_CONFIG    0x10   /* [0]vm_enable [7:4]vm_sample_count_log2 */
#define AD4030_OVERSAMPLE   0x14   /* [3:0]SEN oversample_log2 (default 2) */
#define AD4030_SAMPLE_CNT   0x18   /* RO */
#define AD4030_COIL_ID      0x1C   /* RO */
/* AD4030 内部缓存寄存器（接法 B 物理走线）：
 *   ADC1_SEN0..3 = CH1_SEN1 / CH1_SEN2 / CH2_SEN1 / CH2_SEN2 (mux1 S1..S4)
 *   ADC2_SEN0..3 = CH3_SEN1 / CH3_SEN2 / CH4_SEN1 / CH4_SEN2 (mux2 S1..S4)
 * AXIS/DP_RAW_SEN(n) 输出顺序与之相同：n=0..3 来自 ADC1，n=4..7 来自 ADC2 */
#define AD4030_ADC1_SEN0    0x20   /* RO, CH1_SEN1 */
#define AD4030_ADC1_SEN1    0x24   /* RO, CH1_SEN2 */
#define AD4030_ADC1_SEN2    0x28   /* RO, CH2_SEN1 */
#define AD4030_ADC1_SEN3    0x2C   /* RO, CH2_SEN2 */
#define AD4030_ADC2_SEN0    0x30   /* RO, CH3_SEN1 */
#define AD4030_ADC2_SEN1    0x34   /* RO, CH3_SEN2 */
#define AD4030_ADC2_SEN2    0x38   /* RO, CH4_SEN1 */
#define AD4030_ADC2_SEN3    0x3C   /* RO, CH4_SEN2 */
/* VM 走 mux S5..S8，物理对应：
 *   ADC1_VM0..3 = CH1_VM1 / CH1_VM2 / CH2_VM1 / CH2_VM2
 *   ADC2_VM0..3 = CH3_VM1 / CH3_VM2 / CH4_VM1 / CH4_VM2 */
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
#define AD4030_CONT_INTERVAL   0x6C   /* CNV周期clk；寄存器复位50，写0时运行期按100处理 */
#define AD4030_CONT_COUNT      0x70   /* RO: rounds completed this slot */
#define AD4030_CONT_LIMIT      0x74   /* max rounds per slot (0=unlimited) */
#define AD4030_MUX_SETTLE_FAST 0x78   /* fast settle for continuous mode (default 20) */
#define AD4030_LAST_CONT_COUNT 0x7C   /* RO: 上一槽最终轮数锁存值 */
#define AD4030_DBG_CTRL        0x80   /* [1:0]SDO读取模式：0=4lane SDO0..3，1=4lane SDO3..0，2=单线SDO0 */
#define AD4030_DBG_STATUS      0x84   /* RO: 调试状态，见 axi_ad4030_24.v */
#define AD4030_DBG_SHIFT_A     0x88   /* RO: ADC1 最近一次24位移位值 */
#define AD4030_DBG_SHIFT_B     0x8C   /* RO: ADC2 最近一次24位移位值 */
#define AD4030_VM_START_DELAY      0x90   /* RW: EN1起点到VM开始的延迟，单位clk */
#define AD4030_VM_SAMPLE_INTERVAL  0x94   /* RW: VM连续样本间隔，单位clk */
#define AD4030_VM_SAMPLE_COUNT     0x98   /* RW: 每个VM通道采样点数，0按1处理 */
#define AD4030_VM_MUX_SETTLE       0x9C   /* RW: VM S5-S8切换settle，单位clk */
#define AD4030_SEN_START_DELAY     0xA0   /* RW: slot起点到SEN开始的延迟，单位clk */
#define AD4030_SEN_STOP_MARGIN     0xA4   /* RW: slot结束前停止保护，单位clk */
#define AD4030_SLOT_TICKS          0xA8   /* RW: slot长度，默认312500clk */
#define AD4030_SLOT_STATUS         0xAC   /* RO/W1C: slot状态 */
#define AD4030_EXPECTED_ROUNDS     0xB0   /* RO: 当前slot锁存expected_rounds */
#define AD4030_SLOT_LAST_COUNT(n)  (0xB4 + ((n) * 4)) /* RO: 指定slot最终round数 */
#define AD4030_CH4_SEN1_MIN        0xD4   /* RO: 当前slot signed raw24最小值 */
#define AD4030_CH4_SEN1_MAX        0xD8   /* RO: 当前slot signed raw24最大值 */
#define AD4030_CH4_SEN1_NEG_COUNT  0xDC   /* RO: 当前slot bit23=1样本数 */
#define AD4030_CH4_SEN2_MIN        0xE0   /* RO: 当前slot signed raw24最小值 */
#define AD4030_CH4_SEN2_MAX        0xE4   /* RO: 当前slot signed raw24最大值 */
#define AD4030_CH4_SEN2_NEG_COUNT  0xE8   /* RO: 当前slot bit23=1样本数 */
#define AD4030_ACTUAL_CNV_MIN      0xEC   /* RO: 实际CNV rising间隔最小clk */
#define AD4030_ACTUAL_CNV_MAX      0xF0   /* RO: 实际CNV rising间隔最大clk */
#define AD4030_CNV_MISSED_CNT      0xF4   /* RO: CNV到点但sequencer忙的次数 */
#define AD4030_FRAME_DROP_CNT      0xF8   /* RO: AXIS反压导致旧frame丢弃次数 */
#define AD4030_AXIS_STALL_MAX      0xFC   /* RO: AXIS最大连续反压clk */
#define AD4030_VM_STATUS           0x100  /* RO: [0]VM有效 [1]VM超时 [2]增益切换污染 */
#define AD4030_VM_DATA(n)          (0x104 + ((n) * 4)) /* RO: VM0..3=ADC1 S5..S8，VM4..7=ADC2 S5..S8 */
#define AD4030_SLOT_DONE_STATUS(n) (0x124 + ((n) * 4)) /* RO: 指定slot完成时锁存状态 */
#define ADC_MODE_CTRL               0x180  /* [0]force_en [1]force_type(0=AD4030,1=AD4002) [2]probe_restart */
#define ADC_MODE_STATUS             0x184  /* [1:0]type [8]busy [9]done [10]ad4030 [11]ad4002_candidate [12]force [13]open */
#define ADC_MODE_ID0                0x188  /* {reg06, reg05, reg04, reg03} */
#define ADC_MODE_ID1                0x18C  /* {reg0D, reg0C, reg0B, reg0A} */
#define ADC_MODE_ERR                0x190

#define ADC_TYPE_UNKNOWN            0U
#define ADC_TYPE_AD4030             1U
#define ADC_TYPE_AD4002             2U
#define ADC_TYPE_NONE               3U

#define ADC_MODE_STATUS_TYPE_MASK   0x3U
#define ADC_MODE_STATUS_BUSY        (1U << 8)
#define ADC_MODE_STATUS_DONE        (1U << 9)
#define ADC_MODE_STATUS_AD4030      (1U << 10)
#define ADC_MODE_STATUS_AD4002_CAND (1U << 11)
#define ADC_MODE_STATUS_FORCE       (1U << 12)
#define ADC_MODE_STATUS_OPEN        (1U << 13)
#define ADC_MODE_STATUS_AD4002_CFG_OK (1U << 14)

#define AD4030_SLOT_VM_VALID        (1U << 0)
#define AD4030_SLOT_VM_OVERRUN      (1U << 1)
#define AD4030_SLOT_ROUND_SHORT     (1U << 2)
#define AD4030_SLOT_OVERRUN         (1U << 3)
#define AD4030_SLOT_BACKPRESSURE    (1U << 4)
#define AD4030_SLOT_PACKET_DONE     (1U << 5)
#define AD4030_SLOT_CFG_DONE        (1U << 6)
#define AD4030_SLOT_GAIN_INVALID    (1U << 7)
#define AD4030_VM_STATUS_GAIN_INVALID (1U << 2)
#define AD4030_SLOT_INVALID_MASK    (AD4030_SLOT_ROUND_SHORT | \
                                      AD4030_SLOT_OVERRUN | \
                                      AD4030_SLOT_GAIN_INVALID)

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
#define DP_GAIN_STATUS      0x88   /* RO: [0]切换窗口 [1]settle [15:8]epoch */
#define DP_GAIN_SNAPSHOT_01 0x8C   /* RO: lanes 0-3 稳定增益快照 */
#define DP_GAIN_SNAPSHOT_23 0x90   /* RO: lanes 4-7 稳定增益快照 */
#define DP_GAIN_EPOCH       0x94   /* RO */
#define DP_VALID_STATUS     0x98   /* RO: [0]周期完整 [1]增益无效 [2]ADC完整 [3]定位有效 [15:8]epoch */
#define DP_GAIN_DBG_EVAL    0x9C   /* RO: 最近一次增益评估计数/变化 */
#define DP_GAIN_DBG_STATE   0xA0   /* RO: lane0/1 cur/next/dwell */
#define DP_GAIN_DBG_PEAK0   0xA4   /* RO: 最近一次评估 lane0 peak */
#define DP_GAIN_DBG_PEAK1   0xA8   /* RO: 最近一次评估 lane1 peak */
#define DP_GAIN_DBG_LOW     0xAC   /* RO: 最近一次评估 low_cmp */
#define DP_GAIN_DBG_HIGH    0xB0   /* RO: 最近一次评估 high_cmp */
#define DP_GAIN_DBG_DWELL   0xB4   /* RO: 当前 dwell[7:0] */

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

static inline const char *SIU_LaneName(unsigned lane)
{
    static const char *const names[8] = {
        "CH1_SEN1",
        "CH1_SEN2",
        "CH2_SEN1",
        "CH2_SEN2",
        "CH3_SEN1",
        "CH3_SEN2",
        "CH4_SEN1",
        "CH4_SEN2"
    };

    return (lane < 8U) ? names[lane] : "INVALID";
}

/* 增益编码：2'b00=51.16x，2'b01=3.51x，2'b10=0.23x */
#define GAIN_5116X  0
#define GAIN_351X   1
#define GAIN_023X   2

#endif /* SIU_HW_H */
