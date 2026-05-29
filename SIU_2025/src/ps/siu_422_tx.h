#ifndef SIU_422_TX_H
#define SIU_422_TX_H

#include <stdint.h>

/*============================================================================
 * 422 Data Frame Format (40 bytes total)
 *
 *   Offset  Size  Field
 *   0       2     Header: 0x55 0xAA
 *   2       1     SIU number (board ID)
 *   3       1     Cycle sequence (cycle_cnt)
 *   4       1     Coil number (coil_id, 0-7)
 *   5       1     Gain packed: lanes 0-3 low nibble, lanes 4-7 high nibble
 *                 Each 2-bit field: 00=51x, 01=15x, 10=1x
 *   6       32    8× Q8.24 normalized voltage (4 bytes each, big-endian)
 *   38      2     CRC16-CCITT (big-endian)
 *============================================================================*/

#define FRAME_SIZE      40
#define FRAME_HEADER_HI 0x55
#define FRAME_HEADER_LO 0xAA
#define NUM_SEN_LANES   8

/* Build a 422 frame into buf[40].
 * norm_data: array of 8 × Q8.24 values (32-bit each)
 * gain_01:   GAIN_STATE_01 register value (lanes 0-3)
 * gain_23:   GAIN_STATE_23 register value (lanes 4-7)
 * Returns: FRAME_SIZE (40)
 */
int siu_422_build_frame(uint8_t *buf,
                        uint8_t  siu_id,
                        uint8_t  cycle_cnt,
                        uint8_t  coil_id,
                        uint32_t gain_01,
                        uint32_t gain_23,
                        const uint32_t norm_data[NUM_SEN_LANES]);

/* Send a frame via UART1.  uart_base is the XUartPs base address.
 * Blocking — waits until all bytes are in the TX FIFO.
 */
void siu_422_send(uint32_t uart_base, const uint8_t *buf, int len);

/* CRC16-CCITT (init=0xFFFF, poly=0x1021) over [data, data+len) */
uint16_t crc16_ccitt(const uint8_t *data, int len);

#endif /* SIU_422_TX_H */
