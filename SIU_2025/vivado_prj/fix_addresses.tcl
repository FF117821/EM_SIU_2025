# Fix address assignments for AD4030 and DMA
# Run after add_ad4030_mref.tcl in Vivado TCL console

# AD4030: 0x43C10000, 64K
set_property offset 0x43C10000 [get_bd_addr_segs {ps7_0/Data/SEG_axi_ad4030_24_0_reg0}]
set_property range 64K [get_bd_addr_segs {ps7_0/Data/SEG_axi_ad4030_24_0_reg0}]

# DMA: 0x43C40000, 64K
set_property offset 0x43C40000 [get_bd_addr_segs {ps7_0/Data/SEG_axi_dma_0_Reg}]
set_property range 64K [get_bd_addr_segs {ps7_0/Data/SEG_axi_dma_0_Reg}]

puts "Address map fixed: AD4030=0x43C10000, DMA=0x43C40000"
save_bd_design
