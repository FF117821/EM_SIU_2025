#ifndef SIU_422_TX_H
#define SIU_422_TX_H

#include <stdint.h>
#include "em_rt_protocol.h"

/*============================================================================
 * 422 Data Frame Format (40 bytes total)
 *
 *   Offset  Size  Field
 *   0       2     Header: 0x55 0xAA
 *   2       1     SIU number (board ID)
 *   3       1     Cycle sequence (cycle_cnt)
 *   4       1     Coil number (coil_id, 0-7)
 *   5       1     Gain packed: lanes 0-3 low nibble, lanes 4-7 high nibble
 *                 Each 2-bit field: 00=51.16x, 01=3.51x, 10=0.23x
 *   6       32    8× 统一输入电压Q8.24 (4 bytes each, big-endian)
 *   38      2     CRC16-CCITT (big-endian)
 *============================================================================*/

#define FRAME_SIZE              40
#define FRAME_HEADER_HI         EM_FRAME_HEADER_HI
#define FRAME_HEADER_LO         EM_FRAME_HEADER_LO
#define NUM_SEN_LANES           ((int)EM_RT_LANES)
#define SIU_CYCLE_FRAME_TYPE    EM_SIU_LEGACY_CYCLE_TYPE
#define SIU_CYCLE_FRAME_SIZE    EM_SIU_LEGACY_CYCLE_LEN
#define SIU_REALTIME_FRAME_TYPE EM_SIU_REALTIME_TYPE
#define SIU_REALTIME_FRAME_SIZE EM_SIU_REALTIME_LEN

/* 构建 40 字节 422 帧，data_word 当前由 PS 传入统一输入电压Q8.24。 */
int siu_422_build_frame(uint8_t *buf,
                        uint8_t  siu_id,
                        uint8_t  cycle_cnt,
                        uint8_t  coil_id,
                        uint32_t gain_01,
                        uint32_t gain_23,
                        const uint32_t data_word[NUM_SEN_LANES]);

int64_t siu_gain_x100(uint8_t gain_state);
int32_t siu_adc_diff_uv(int32_t signed_code);
int32_t siu_adc_opamp_uv(int32_t signed_code);
int32_t siu_input_uv(int32_t signed_code, uint8_t gain_state);
int32_t siu_normalize_q8_24(int32_t slot_value, uint8_t gain_state);

int siu_422_build_cycle_frame(uint8_t *buf,
                              uint8_t siu_id,
                              uint8_t cycle_cnt,
                              uint8_t valid_mask,
                              uint32_t dp_valid,
                              const uint32_t gain_01[8],
                              const uint32_t gain_23[8],
                              const uint32_t norm_value[8][NUM_SEN_LANES]);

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
                                 const uint32_t norm_value[8][NUM_SEN_LANES]);

int32_t siu_422_frame_lane_i32(const uint8_t *buf, int lane);

/* Send a frame via UART1.  uart_base is the XUartPs base address.
 * Blocking — waits until all bytes are in the TX FIFO.
 */
void siu_422_send(uint32_t uart_base, const uint8_t *buf, int len);

/* CRC16-CCITT (init=0xFFFF, poly=0x1021) over [data, data+len) */
uint16_t crc16_ccitt(const uint8_t *data, int len);

#endif /* SIU_422_TX_H */
