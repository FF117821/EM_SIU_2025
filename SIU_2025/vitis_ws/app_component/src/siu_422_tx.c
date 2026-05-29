#include "siu_422_tx.h"

#ifndef SIU_422_TX_HOST_TEST
#include "xuartps_hw.h"
#endif

#define SIU_GAIN_X100_5116   5116LL
#define SIU_GAIN_X100_351     351LL
#define SIU_GAIN_X100_023      23LL
#define SIU_NORM_SAT_MAX     2147483647LL
#define SIU_NORM_SAT_MIN    (-2147483647LL - 1LL)
#define SIU_ADC_FULL_SCALE_CODE 8388608LL
#define SIU_ADC_DIFF_UV_FULL_SCALE 5000000LL
#define SIU_ADC_OPAMP_UV_MIDPOINT 2500000LL
#define SIU_ADC_OPAMP_UV_HALF_SCALE 2500000LL
#define SIU_CYCLE_GAIN01_OFFSET   10
#define SIU_CYCLE_GAIN23_OFFSET   26
#define SIU_CYCLE_PAYLOAD_OFFSET  42

static void put_be16(uint8_t *buf, int *idx, uint16_t value)
{
    em_put_be16(buf, idx, value);
}

static void put_be32(uint8_t *buf, int *idx, uint32_t value)
{
    em_put_be32(buf, idx, value);
}

uint16_t crc16_ccitt(const uint8_t *data, int len)
{
    return em_crc16_ccitt(data, len);
}

/*--------------------------------------------------------------------------
 * Pack gain states into one byte
 *   gain_01 register: [3:2]lane3 [2]x [1:0]lane0 ... (4-bit per lane)
 *   Encoding: each lane uses bits [1:0] within its 4-bit field
 *   Packed byte: [7:6]=lane3 [5:4]=lane2 [3:2]=lane1 [1:0]=lane0 ... etc
 *   But we only have 1 byte for 8 lanes × 2 bits = 16 bits → need 2 bytes
 *   Actually the frame spec says 1B for "ch1~4 gain" — let's pack:
 *     low nibble:  lanes 0-3 (2 bits each → only bottom 2 bits used)
 *     high nibble: lanes 4-7
 *   Wait, 8 lanes × 2 bits = 16 bits.  We have 1 byte in the frame spec.
 *   Resolution: the frame format says "通道1~4增益档位(1B)" — so pack
 *   4 channels into 1 byte (2 bits each), and for 8-lane we'd need 2 bytes.
 *   Let's use 2 bytes (indices 5-6) and shift everything after by 1.
 *
 *   Actually re-reading: "通道1~4增益档位(1B)" — this is 4 channels not 8.
 *   Each SIU has 4 physical channels, but 8 SEN lanes (2 per channel).
 *   For minimum viable, pack 8 lanes into 2 bytes at indices 5-6, adjusting
 *   total to 41 bytes... NO. Let's keep 40 bytes as spec.
 *
 *   Simplification: each physical channel shares gain for its 2 lanes.
 *   CH1=lane0/1, CH2=lane2/3, CH3=lane4/5, CH4=lane6/7
 *   Use lane0/2/4/6 gain for each channel.  Pack 4×2bits = 1 byte.
 *--------------------------------------------------------------------------*/
static uint8_t pack_gain(uint32_t gain_01, uint32_t gain_23)
{
    /* gain_01 register layout: {16'b0, 2'b0,gs3, 2'b0,gs2, 2'b0,gs1, 2'b0,gs0}
     * Each gain_state is 2 bits in bits [1:0] of each 4-bit nibble.
     * gs0 = gain_01[1:0], gs1 = gain_01[5:4], gs2 = gain_01[9:8], gs3 = gain_01[13:12]
     * gs4 = gain_23[1:0], gs5 = gain_23[5:4], gs6 = gain_23[9:8], gs7 = gain_23[13:12]
     */
    uint8_t ch1 = (gain_01 >>  0) & 0x03;  /* lane 0 */
    uint8_t ch2 = (gain_01 >>  8) & 0x03;  /* lane 2 */
    uint8_t ch3 = (gain_23 >>  0) & 0x03;  /* lane 4 */
    uint8_t ch4 = (gain_23 >>  8) & 0x03;  /* lane 6 */
    return (uint8_t)((ch4 << 6) | (ch3 << 4) | (ch2 << 2) | ch1);
}

static int32_t div_round_i64(int64_t value, int64_t divisor)
{
    if (value >= 0)
        return (int32_t)((value + divisor / 2) / divisor);
    return (int32_t)((value - divisor / 2) / divisor);
}

int64_t siu_gain_x100(uint8_t gain_state)
{
    switch (gain_state & 0x03U) {
    case 1U:
        return SIU_GAIN_X100_351;
    case 2U:
        return SIU_GAIN_X100_023;
    default:
        return SIU_GAIN_X100_5116;
    }
}

int32_t siu_adc_diff_uv(int32_t signed_code)
{
    return div_round_i64((int64_t)signed_code * SIU_ADC_DIFF_UV_FULL_SCALE,
                         SIU_ADC_FULL_SCALE_CODE);
}

int32_t siu_adc_opamp_uv(int32_t signed_code)
{
    return (int32_t)(SIU_ADC_OPAMP_UV_MIDPOINT +
                     div_round_i64((int64_t)signed_code * SIU_ADC_OPAMP_UV_HALF_SCALE,
                                   SIU_ADC_FULL_SCALE_CODE));
}

int32_t siu_input_uv(int32_t signed_code, uint8_t gain_state)
{
    return div_round_i64((int64_t)siu_adc_diff_uv(signed_code) * 100LL,
                         siu_gain_x100(gain_state));
}

int32_t siu_normalize_q8_24(int32_t slot_value, uint8_t gain_state)
{
    int64_t gain_x100 = siu_gain_x100(gain_state);
    int64_t product = (int64_t)slot_value * 1000LL;

    if (product > gain_x100 * SIU_NORM_SAT_MAX)
        return (int32_t)0x7FFFFFFF;
    if (product < gain_x100 * SIU_NORM_SAT_MIN)
        return (int32_t)0x80000000U;
    return div_round_i64(product, gain_x100);
}

int siu_422_build_cycle_frame(uint8_t *buf,
                              uint8_t siu_id,
                              uint8_t cycle_cnt,
                              uint8_t valid_mask,
                              uint32_t dp_valid,
                              const uint32_t gain_01[8],
                              const uint32_t gain_23[8],
                              const uint32_t norm_value[8][NUM_SEN_LANES])
{
    int idx = 0;

    buf[idx++] = FRAME_HEADER_HI;
    buf[idx++] = FRAME_HEADER_LO;
    buf[idx++] = SIU_CYCLE_FRAME_TYPE;
    buf[idx++] = siu_id;
    buf[idx++] = cycle_cnt;
    buf[idx++] = valid_mask;
    put_be32(buf, &idx, dp_valid);

    for (int slot = 0; slot < 8; slot++)
        put_be16(buf, &idx, (uint16_t)(gain_01[slot] & 0xFFFFU));
    for (int slot = 0; slot < 8; slot++)
        put_be16(buf, &idx, (uint16_t)(gain_23[slot] & 0xFFFFU));
    for (int slot = 0; slot < 8; slot++) {
        for (int lane = 0; lane < NUM_SEN_LANES; lane++)
            put_be32(buf, &idx, norm_value[slot][lane]);
    }

    uint16_t crc = crc16_ccitt(buf, idx);
    put_be16(buf, &idx, crc);
    return idx;
}

int siu_422_build_realtime_frame(uint8_t *buf,
                                 uint8_t siu_id,
                                 uint8_t seq_40hz,
                                 uint8_t slot_valid_mask,
                                 uint8_t lane_valid_mask,
                                 uint32_t dp_valid,
                                 uint32_t siu_tick,
                                 uint16_t block_flags,
                                 uint32_t source_drop_count,
                                 const uint32_t gain_01[8],
                                 const uint32_t gain_23[8],
                                 const uint32_t norm_value[8][NUM_SEN_LANES])
{
    int idx = 0;
    uint8_t frame_flags = 0;

    if (slot_valid_mask == 0xFFU)
        frame_flags |= EM_SIU_FLAG_SNAPSHOT_COMPLETE;
    else
        frame_flags |= EM_SIU_FLAG_SLOT_PARTIAL;
    if (lane_valid_mask != 0xFFU)
        frame_flags |= EM_SIU_FLAG_SLOT_PARTIAL;
    if ((dp_valid & 0x08U) == 0U)
        frame_flags |= EM_SIU_FLAG_DP_INVALID;
    if ((block_flags & EM_SIU_BLOCK_VM_GAIN_INVALID) != 0U)
        frame_flags |= EM_SIU_FLAG_GAIN_TRANSITION;
    if (source_drop_count != 0U)
        frame_flags |= EM_SIU_FLAG_SOURCE_DROPPED;

    buf[idx++] = FRAME_HEADER_HI;
    buf[idx++] = FRAME_HEADER_LO;
    buf[idx++] = SIU_REALTIME_FRAME_TYPE;
    buf[idx++] = EM_PROTO_VERSION;
    put_be16(buf, &idx, SIU_REALTIME_FRAME_SIZE);
    buf[idx++] = EM_SIU_REALTIME_HEADER_LEN;
    buf[idx++] = frame_flags;
    buf[idx++] = siu_id;
    buf[idx++] = seq_40hz;
    buf[idx++] = slot_valid_mask;
    buf[idx++] = lane_valid_mask;
    put_be32(buf, &idx, dp_valid);
    put_be32(buf, &idx, siu_tick);
    put_be16(buf, &idx, block_flags);
    put_be16(buf, &idx, EM_DATA_FORMAT_Q8_24_SLOT_MAJOR);
    put_be16(buf, &idx, EM_SIU_REALTIME_GAIN01_OFFSET);
    put_be16(buf, &idx, EM_SIU_REALTIME_GAIN23_OFFSET);
    put_be16(buf, &idx, EM_SIU_REALTIME_VALUE_OFFSET);
    put_be16(buf, &idx, EM_RT_VALUE_COUNT);

    for (int slot = 0; slot < 8; slot++)
        put_be16(buf, &idx, (uint16_t)(gain_01[slot] & 0xFFFFU));
    for (int slot = 0; slot < 8; slot++)
        put_be16(buf, &idx, (uint16_t)(gain_23[slot] & 0xFFFFU));
    for (int slot = 0; slot < 8; slot++) {
        for (int lane = 0; lane < NUM_SEN_LANES; lane++)
            put_be32(buf, &idx, norm_value[slot][lane]);
    }

    put_be32(buf, &idx, source_drop_count);
    put_be16(buf, &idx, 0U);
    put_be16(buf, &idx, crc16_ccitt(buf, idx));
    return idx;
}

/*--------------------------------------------------------------------------
 * Build 422 frame
 *--------------------------------------------------------------------------*/
int siu_422_build_frame(uint8_t *buf,
                        uint8_t  siu_id,
                        uint8_t  cycle_cnt,
                        uint8_t  coil_id,
                        uint32_t gain_01,
                        uint32_t gain_23,
                        const uint32_t data_word[NUM_SEN_LANES])
{
    int idx = 0;

    /* Header */
    buf[idx++] = FRAME_HEADER_HI;
    buf[idx++] = FRAME_HEADER_LO;

    /* SIU number */
    buf[idx++] = siu_id;

    /* Cycle sequence */
    buf[idx++] = cycle_cnt;

    /* Coil ID */
    buf[idx++] = coil_id;

    /* Gain packed */
    buf[idx++] = pack_gain(gain_01, gain_23);

    /* 8 × 32bit payload words, big-endian */
    for (int i = 0; i < NUM_SEN_LANES; i++) {
        uint32_t v = data_word[i];
        buf[idx++] = (uint8_t)(v >> 24);
        buf[idx++] = (uint8_t)(v >> 16);
        buf[idx++] = (uint8_t)(v >>  8);
        buf[idx++] = (uint8_t)(v >>  0);
    }

    /* CRC16 over bytes 0..37 */
    uint16_t crc = crc16_ccitt(buf, idx);
    buf[idx++] = (uint8_t)(crc >> 8);
    buf[idx++] = (uint8_t)(crc & 0xFF);

    return idx;  /* should be 40 */
}

int32_t siu_422_frame_lane_i32(const uint8_t *buf, int lane)
{
    int off;
    uint32_t v;

    if (buf == 0 || lane < 0 || lane >= NUM_SEN_LANES)
        return 0;

    off = 6 + lane * 4;
    v = ((uint32_t)buf[off] << 24) |
        ((uint32_t)buf[off + 1] << 16) |
        ((uint32_t)buf[off + 2] << 8) |
        ((uint32_t)buf[off + 3]);

    return (int32_t)v;
}

/*--------------------------------------------------------------------------
 * Blocking UART TX — poll TX FIFO not-full, push bytes
 *--------------------------------------------------------------------------*/
void siu_422_send(uint32_t uart_base, const uint8_t *buf, int len)
{
#ifdef SIU_422_TX_HOST_TEST
    (void)uart_base;
    (void)buf;
    (void)len;
#else
    for (int i = 0; i < len; i++) {
        /* 等待 TX FIFO 留出空间，bit4 表示 TXFULL。 */
        while (Xil_In32(uart_base + XUARTPS_SR_OFFSET) & XUARTPS_SR_TXFULL)
            ;
        Xil_Out32(uart_base + XUARTPS_FIFO_OFFSET, buf[i]);
    }
#endif
}
