#include "siu_422_tx.h"
#include "xuartps_hw.h"

/*--------------------------------------------------------------------------
 * CRC16-CCITT  (init 0xFFFF, poly 0x1021, no final XOR)
 *--------------------------------------------------------------------------*/
uint16_t crc16_ccitt(const uint8_t *data, int len)
{
    uint16_t crc = 0xFFFF;
    for (int i = 0; i < len; i++) {
        crc ^= (uint16_t)data[i] << 8;
        for (int j = 0; j < 8; j++) {
            if (crc & 0x8000)
                crc = (crc << 1) ^ 0x1021;
            else
                crc <<= 1;
        }
    }
    return crc;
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

/*--------------------------------------------------------------------------
 * Build 422 frame
 *--------------------------------------------------------------------------*/
int siu_422_build_frame(uint8_t *buf,
                        uint8_t  siu_id,
                        uint8_t  cycle_cnt,
                        uint8_t  coil_id,
                        uint32_t gain_01,
                        uint32_t gain_23,
                        const uint32_t norm_data[NUM_SEN_LANES])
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

    /* 8 × Q8.24 normalized values, big-endian */
    for (int i = 0; i < NUM_SEN_LANES; i++) {
        uint32_t v = norm_data[i];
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

/*--------------------------------------------------------------------------
 * Blocking UART TX — poll TX FIFO not-full, push bytes
 *--------------------------------------------------------------------------*/
void siu_422_send(uint32_t uart_base, const uint8_t *buf, int len)
{
    for (int i = 0; i < len; i++) {
        /* Wait until TX FIFO has space (bit 4 = TXFULL) */
        while (Xil_In32(uart_base + XUARTPS_SR_OFFSET) & XUARTPS_SR_TXFULL)
            ;
        Xil_Out32(uart_base + XUARTPS_FIFO_OFFSET, buf[i]);
    }
}
