#ifndef SIU_DBG_STREAM_H
#define SIU_DBG_STREAM_H

#include <stdint.h>

/* 初始化 UART0 raw ADC 调试流。 */
void dbg_stream_init(void);

/* 处理 UART0 收到的单个字符。
 * 支持 "DBG ON <lane> [N]"、"DBG OFF"、"DBG STATUS"、"DBG FRAME"、"DBG CYCLE"、"DBG EXTRACT [lane]"、"DBG EXTRACTRAW [lane]"、"DBG SDO <0|1|2>"、"DBG DAC <ON|OFF|STATUS>"。
 */
void dbg_stream_rx_char(char c);

/* 返回并清除一次 SDO 位序切换请求，-1 表示无请求。 */
int dbg_stream_take_sdo_order_request(void);

/* 返回并清除一次 DAC 自动校准请求：-1无请求，0关闭，1开启，2查询。 */
int dbg_stream_take_dac_auto_request(void);

/* 主循环或raw输出期间轮询UART0命令，保证DBG OFF及时生效。 */
void dbg_stream_poll_rx(void);

/* 从当前 DMA slot 输出一路64点 RAW64 + VM8 电压快照行。 */
void dbg_stream_feed_slot(uint8_t cycle, uint8_t slot, const volatile uint32_t *slot_data, uint16_t round_count);

/* 返回 raw ADC 调试流是否打开。 */
int dbg_stream_active(void);

/* 返回并清除一次状态打印请求。 */
int dbg_stream_status_requested(void);

/* 返回并清除一次 422 帧镜像请求。 */
int dbg_stream_frame_requested(void);

/* 返回并清除一次完整 8 相位周期镜像请求。 */
int dbg_stream_cycle_requested(void);

/* 返回并清除一次稳态提取镜像请求。 */
int dbg_stream_extract_requested(void);

/* 返回本次稳态提取镜像指定 lane，-1 表示输出全部 lane。 */
int dbg_stream_extract_lane(void);

/* 返回并清除一次稳态提取 raw 复算请求。 */
int dbg_stream_extract_raw_requested(void);

/* 返回本次 raw 复算指定 lane；未指定时返回 0。 */
int dbg_stream_extract_raw_lane(void);

#endif /* SIU_DBG_STREAM_H */
