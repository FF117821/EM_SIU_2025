#include "siu_dma.h"
#include "siu_hw.h"
#include "xil_io.h"
#include "xil_cache.h"
#include "xil_printf.h"

#define SIU_DMA_RESET_TIMEOUT 1000000U

static int siu_dma_wait_reset_clear(void)
{
    uint32_t guard = SIU_DMA_RESET_TIMEOUT;

    while ((SIU_Rd(AXI_DMA_BASE, DMA_S2MM_DMACR) & 0x04) && guard > 0U)
        guard--;

    if (guard == 0U) {
        xil_printf("[DMA] S2MM reset timeout\r\n");
        return 0;
    }
    return 1;
}

void siu_dma_init(void)
{
    /* Reset S2MM channel */
    SIU_Wr(AXI_DMA_BASE, DMA_S2MM_DMACR, 0x04);  /* bit2 = reset */
    siu_dma_wait_reset_clear();

    /* Enable S2MM: set run bit (bit0) */
    SIU_Wr(AXI_DMA_BASE, DMA_S2MM_DMACR, 0x01);

    xil_printf("[OK] DMA S2MM initialized\r\n");
}

uint32_t siu_dma_s2mm_status(void)
{
    return SIU_Rd(AXI_DMA_BASE, DMA_S2MM_DMASR);
}

int siu_dma_s2mm_error(uint32_t *status_out)
{
    uint32_t sr = siu_dma_s2mm_status();
    if (status_out)
        *status_out = sr;
    return (sr & SIU_DMA_S2MM_ERROR_MASK) ? 1 : 0;
}

void siu_dma_reset_s2mm(void)
{
    SIU_Wr(AXI_DMA_BASE, DMA_S2MM_DMACR, 0x04);
    if (!siu_dma_wait_reset_clear())
        return;
    SIU_Wr(AXI_DMA_BASE, DMA_S2MM_DMASR,
           SIU_DMA_S2MM_ERROR_MASK | SIU_DMA_S2MM_IOC_IRQ);
    SIU_Wr(AXI_DMA_BASE, DMA_S2MM_DMACR, 0x01);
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
    if (sr & (SIU_DMA_S2MM_IOC_IRQ | SIU_DMA_S2MM_ERR_IRQ)) {
        SIU_Wr(AXI_DMA_BASE, DMA_S2MM_DMASR, sr & (SIU_DMA_S2MM_IOC_IRQ | SIU_DMA_S2MM_ERR_IRQ));
    }
    if (sr & SIU_DMA_S2MM_ERROR_MASK) {
        xil_printf("[DMA] S2MM error before start sr=0x%08x, reset\r\n", (unsigned int)sr);
        siu_dma_reset_s2mm();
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
