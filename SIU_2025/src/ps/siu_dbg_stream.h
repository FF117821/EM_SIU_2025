#ifndef SIU_DBG_STREAM_H
#define SIU_DBG_STREAM_H

#include <stdint.h>

/* Initialize debug stream (call once) */
void dbg_stream_init(void);

/* Process one UART0 received character (call from main loop).
 * Parses "DBG ON <ch> [N]", "DBG OFF", "DBG STATUS" commands.
 */
void dbg_stream_rx_char(char c);

/* Output one decimated sample if debug is active.
 * Call after each DMA round completes.
 * data: pointer to current round's 8 x 32-bit values in DDR
 * round_idx: sequential round counter
 */
void dbg_stream_feed(const volatile uint32_t *data, uint16_t round_idx);

/* Return 1 if debug stream is active */
int dbg_stream_active(void);

#endif /* SIU_DBG_STREAM_H */
