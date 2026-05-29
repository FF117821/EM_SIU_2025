# Rebuild AD4030 in BD with 4-lane SDO ports
# Source this after cache purge + project reopen

open_bd_design [get_files system.bd]

# Clean up dangling ports from old AD4030
foreach p {A_SDO1 A_SDO2 A_SDO3 B_SDO1 B_SDO2 B_SDO3} {
    catch {delete_bd_objs [get_bd_ports $p]}
}

# Create fresh module_ref (Vivado re-parses RTL after cache purge)
set ad4030 [create_bd_cell -type module -reference axi_ad4030_24 axi_ad4030_24_0]

# AXI + clock + reset
connect_bd_intf_net [get_bd_intf_pins axi_interconnect_0/M01_AXI] [get_bd_intf_pins axi_ad4030_24_0/S_AXI]
connect_bd_net [get_bd_pins ps7_0/FCLK_CLK0] [get_bd_pins axi_ad4030_24_0/S_AXI_ACLK]
connect_bd_net [get_bd_pins proc_sys_reset_0/peripheral_aresetn] [get_bd_pins axi_ad4030_24_0/S_AXI_ARESETN]

# Trigger from 485
connect_bd_net [get_bd_pins axi_uart_485_siu_0/adc_trigger] [get_bd_pins axi_ad4030_24_0/adc_trigger]
connect_bd_net [get_bd_pins axi_uart_485_siu_0/coil_id] [get_bd_pins axi_ad4030_24_0/coil_id_in]

# Control outputs
connect_bd_net [get_bd_pins axi_ad4030_24_0/RST_ADC] [get_bd_ports RST_ADC]
connect_bd_net [get_bd_pins axi_ad4030_24_0/CNV_ADC] [get_bd_ports CNV_ADC]
connect_bd_net [get_bd_pins axi_ad4030_24_0/CS_ADC] [get_bd_ports CS_ADC]
connect_bd_net [get_bd_pins axi_ad4030_24_0/SDI_ADC] [get_bd_ports SDI_ADC]
connect_bd_net [get_bd_pins axi_ad4030_24_0/SCK_ADC] [get_bd_ports SCK_ADC]
connect_bd_net [get_bd_pins axi_ad4030_24_0/SW8_ADDR] [get_bd_ports SW8_ADDR]

# Status inputs
connect_bd_net [get_bd_ports A_BUSY_SCKOUT] [get_bd_pins axi_ad4030_24_0/A_BUSY_SCKOUT]
connect_bd_net [get_bd_ports B_BUSY_SCKOUT] [get_bd_pins axi_ad4030_24_0/B_BUSY_SCKOUT]

# SDO — all 8 lines (4 per ADC)
connect_bd_net [get_bd_ports A_SDO0] [get_bd_pins axi_ad4030_24_0/A_SDO0]

# Create new ports for SDO1~3
create_bd_port -dir I A_SDO1
create_bd_port -dir I A_SDO2
create_bd_port -dir I A_SDO3
create_bd_port -dir I B_SDO1
create_bd_port -dir I B_SDO2
create_bd_port -dir I B_SDO3

connect_bd_net [get_bd_ports A_SDO1] [get_bd_pins axi_ad4030_24_0/A_SDO1]
connect_bd_net [get_bd_ports A_SDO2] [get_bd_pins axi_ad4030_24_0/A_SDO2]
connect_bd_net [get_bd_ports A_SDO3] [get_bd_pins axi_ad4030_24_0/A_SDO3]
connect_bd_net [get_bd_ports B_SDO0] [get_bd_pins axi_ad4030_24_0/B_SDO0]
connect_bd_net [get_bd_ports B_SDO1] [get_bd_pins axi_ad4030_24_0/B_SDO1]
connect_bd_net [get_bd_ports B_SDO2] [get_bd_pins axi_ad4030_24_0/B_SDO2]
connect_bd_net [get_bd_ports B_SDO3] [get_bd_pins axi_ad4030_24_0/B_SDO3]

# Address
assign_bd_address -offset 0x43C10000 -range 0x00010000 -target_address_space [get_bd_addr_spaces ps7_0/Data] [get_bd_addr_segs axi_ad4030_24_0/S_AXI/reg0] -force

save_bd_design
validate_bd_design
