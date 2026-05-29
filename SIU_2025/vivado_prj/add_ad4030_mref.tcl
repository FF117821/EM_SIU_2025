# Re-add axi_ad4030_24 as module_ref after port changes (ADDR_WIDTH=8, AXI-Stream)
# Run from Vivado TCL console with project + BD open
# The old external ports (RST_ADC, CNV_ADC, etc.) are still present from before deletion

# Step 1: Create module_ref cell
create_bd_cell -type module -reference axi_ad4030_24 axi_ad4030_24_0

# Step 2: Connect AXI-Lite to interconnect M01
connect_bd_intf_net [get_bd_intf_pins axi_interconnect_0/M01_AXI] [get_bd_intf_pins axi_ad4030_24_0/S_AXI]

# Step 3: Connect clocks and resets
connect_bd_net [get_bd_pins ps7_0/FCLK_CLK0] [get_bd_pins axi_ad4030_24_0/S_AXI_ACLK]
connect_bd_net [get_bd_pins proc_sys_reset_0/peripheral_aresetn] [get_bd_pins axi_ad4030_24_0/S_AXI_ARESETN]

# Step 4: Connect trigger and coil_id from 485 module
connect_bd_net [get_bd_pins axi_uart_485_siu_0/adc_trigger] [get_bd_pins axi_ad4030_24_0/adc_trigger]
connect_bd_net [get_bd_pins axi_uart_485_siu_0/coil_id] [get_bd_pins axi_ad4030_24_0/coil_id_in]

# Step 5: Connect data_valid_pulse and coil_id to DataProcessing
connect_bd_net [get_bd_pins axi_ad4030_24_0/data_valid_pulse] [get_bd_pins axi_data_processing_0/data_valid_pulse]
connect_bd_net [get_bd_pins axi_ad4030_24_0/data_coil_id] [get_bd_pins axi_data_processing_0/coil_id_in]

# Step 6: Connect 8 SEN data lines to DataProcessing
foreach i {0 1 2 3 4 5 6 7} {
    connect_bd_net [get_bd_pins axi_ad4030_24_0/sen_data${i}] [get_bd_pins axi_data_processing_0/sen_data${i}]
}

# Step 7: Connect existing external ports to AD4030 pins
# ADC control outputs — ports already exist from before
connect_bd_net [get_bd_ports RST_ADC] [get_bd_pins axi_ad4030_24_0/RST_ADC]
connect_bd_net [get_bd_ports CNV_ADC] [get_bd_pins axi_ad4030_24_0/CNV_ADC]
connect_bd_net [get_bd_ports CS_ADC] [get_bd_pins axi_ad4030_24_0/CS_ADC]
connect_bd_net [get_bd_ports SDI_ADC] [get_bd_pins axi_ad4030_24_0/SDI_ADC]
connect_bd_net [get_bd_ports SCK_ADC] [get_bd_pins axi_ad4030_24_0/SCK_ADC]
# ADC data inputs
connect_bd_net [get_bd_ports A_BUSY_SCKOUT] [get_bd_pins axi_ad4030_24_0/A_BUSY_SCKOUT]
connect_bd_net [get_bd_ports B_BUSY_SCKOUT] [get_bd_pins axi_ad4030_24_0/B_BUSY_SCKOUT]
foreach x {A B} {
    foreach n {0 1 2 3} {
        connect_bd_net [get_bd_ports ${x}_SDO${n}] [get_bd_pins axi_ad4030_24_0/${x}_SDO${n}]
    }
}
# MUX address
connect_bd_net [get_bd_ports SW8_ADDR] [get_bd_pins axi_ad4030_24_0/SW8_ADDR]

# Step 8: AXI-Stream M_AXIS — leave unconnected for now (DMA will be added next)
# The M_AXIS_TDATA/TVALID/TLAST/TREADY pins exist on the module_ref automatically

puts "=== AD4030 module_ref re-added, all connections restored ==="

# Save
save_bd_design
