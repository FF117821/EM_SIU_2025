#ifndef SIU_DMA_H
#define SIU_DMA_H

#include <stdint.h>

/* DDR buffer layout — pingpong double buffer */
#define DMA_BUF_BASE_A     0x10000000U
#define DMA_BUF_BASE_B     0x10060000U
#define DMA_SLOT_SIZE       (48 * 1024)    /* 48KB per slot */
#define DMA_SLOTS_PER_BUF   8
#define DMA_BUF_SIZE        (DMA_SLOT_SIZE * DMA_SLOTS_PER_BUF)  /* 384KB */

/* Initialize DMA engine (reset, enable S2MM) */
void siu_dma_init(void);

/* Start S2MM transfer for a given slot.
 * buf_sel: 0=Buffer A, 1=Buffer B
 * slot: 0-7
 * length: transfer size in bytes
 */
void siu_dma_start_s2mm(int buf_sel, int slot, uint32_t length);

/* Check if S2MM transfer is complete (non-blocking).
 * Returns 1 if idle/complete, 0 if busy.
 */
int siu_dma_s2mm_done(void);

/* Get pointer to slot data in DDR buffer.
 * buf_sel: 0=A, 1=B
 * slot: 0-7
 */
volatile uint32_t* siu_dma_get_slot_ptr(int buf_sel, int slot);

#define SIU_DMA_S2MM_HALTED       (1U << 0)
#define SIU_DMA_S2MM_IDLE         (1U << 1)
#define SIU_DMA_S2MM_INT_ERR      (1U << 4)
#define SIU_DMA_S2MM_SLV_ERR      (1U << 5)
#define SIU_DMA_S2MM_DEC_ERR      (1U << 6)
#define SIU_DMA_S2MM_IOC_IRQ      (1U << 12)
#define SIU_DMA_S2MM_ERR_IRQ      (1U << 14)
#define SIU_DMA_S2MM_ERROR_MASK   (SIU_DMA_S2MM_INT_ERR | SIU_DMA_S2MM_SLV_ERR | SIU_DMA_S2MM_DEC_ERR | SIU_DMA_S2MM_ERR_IRQ)

uint32_t siu_dma_s2mm_status(void);
int siu_dma_s2mm_error(uint32_t *status_out);
void siu_dma_reset_s2mm(void);

#endif /* SIU_DMA_H */
