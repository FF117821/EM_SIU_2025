#include "siu_dma.h"
#include "siu_hw.h"
#include "xil_io.h"
#include "xil_cache.h"
#include "xil_printf.h"

void siu_dma_init(void)
{
    /* Reset S2MM channel */
    SIU_Wr(AXI_DMA_BASE, DMA_S2MM_DMACR, 0x04);  /* bit2 = reset */
    while (SIU_Rd(AXI_DMA_BASE, DMA_S2MM_DMACR) & 0x04)
        ;  /* wait for reset complete */

    /* Enable S2MM: set run bit (bit0) */
    SIU_Wr(AXI_DMA_BASE, DMA_S2MM_DMACR, 0x01);

    xil_printf("[OK] DMA S2MM initialized\r\n");
}

void siu_dma_start_s2mm(int buf_sel, int slot, uint32_t length)
{
    uint32_t base = buf_sel ? DMA_BUF_BASE_B : DMA_BUF_BASE_A;
    uint32_t addr = base + (uint32_t)slot * DMA_SLOT_SIZE;

    /* Invalidate cache for destination region before DMA writes */
    Xil_DCacheInvalidateRange(addr, length);

    /* Ensure S2MM is running */
    uint32_t cr = SIU_Rd(AXI_DMA_BASE, DMA_S2MM_DMACR);
    if (!(cr & 0x01)) {
        SIU_Wr(AXI_DMA_BASE, DMA_S2MM_DMACR, cr | 0x01);
    }

    /* Clear any previous IOC/error bits in status (write 1 to clear) */
    uint32_t sr = SIU_Rd(AXI_DMA_BASE, DMA_S2MM_DMASR);
    if (sr & 0x1000) {  /* IOC_Irq */
        SIU_Wr(AXI_DMA_BASE, DMA_S2MM_DMASR, 0x1000);
    }

    /* Set destination address */
    SIU_Wr(AXI_DMA_BASE, DMA_S2MM_DA, addr);

    /* Writing LENGTH starts the transfer */
    SIU_Wr(AXI_DMA_BASE, DMA_S2MM_LENGTH, length);
}

int siu_dma_s2mm_done(void)
{
    uint32_t sr = SIU_Rd(AXI_DMA_BASE, DMA_S2MM_DMASR);
    /* Bit 1 = Idle (halted=0 means running, idle=1 means transfer done) */
    return (sr & 0x02) ? 1 : 0;
}

volatile uint32_t* siu_dma_get_slot_ptr(int buf_sel, int slot)
{
    uint32_t base = buf_sel ? DMA_BUF_BASE_B : DMA_BUF_BASE_A;
    return (volatile uint32_t *)(uintptr_t)(base + (uint32_t)slot * DMA_SLOT_SIZE);
}
