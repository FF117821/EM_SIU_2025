# SIU BD setup — add module_ref cells and connect
# Run in Vivado Tcl console: source E:/MyData/XILINX/RX_EM/RX_EM_SIU/SIU_2025/scripts/setup_bd.tcl

# --- Module references ---
set uart485  [create_bd_cell -type module -reference axi_uart_485_siu axi_uart_485_siu_0]
set ad4030   [create_bd_cell -type module -reference axi_ad4030_24 axi_ad4030_24_0]
set dataproc [create_bd_cell -type module -reference axi_data_processing axi_data_processing_0]
set dac_cal  [create_bd_cell -type module -reference axi_dac_cal axi_dac_cal_0]

# --- AXI connections ---
connect_bd_intf_net [get_bd_intf_pins axi_interconnect_0/M00_AXI] [get_bd_intf_pins axi_uart_485_siu_0/S_AXI]
connect_bd_intf_net [get_bd_intf_pins axi_interconnect_0/M01_AXI] [get_bd_intf_pins axi_ad4030_24_0/S_AXI]
connect_bd_intf_net [get_bd_intf_pins axi_interconnect_0/M02_AXI] [get_bd_intf_pins axi_data_processing_0/S_AXI]
connect_bd_intf_net [get_bd_intf_pins axi_interconnect_0/M03_AXI] [get_bd_intf_pins axi_dac_cal_0/S_AXI]

# --- Clock and Reset to interconnect ---
set fclk [get_bd_pins ps7_0/FCLK_CLK0]
set prst [get_bd_pins proc_sys_reset_0/peripheral_aresetn]
set irst [get_bd_pins proc_sys_reset_0/interconnect_aresetn]

connect_bd_net $fclk [get_bd_pins axi_interconnect_0/ACLK]
connect_bd_net $fclk [get_bd_pins axi_interconnect_0/S00_ACLK]
connect_bd_net $fclk [get_bd_pins axi_interconnect_0/M00_ACLK]
connect_bd_net $fclk [get_bd_pins axi_interconnect_0/M01_ACLK]
connect_bd_net $fclk [get_bd_pins axi_interconnect_0/M02_ACLK]
connect_bd_net $fclk [get_bd_pins axi_interconnect_0/M03_ACLK]

connect_bd_net $irst [get_bd_pins axi_interconnect_0/ARESETN]
connect_bd_net $prst [get_bd_pins axi_interconnect_0/S00_ARESETN]
connect_bd_net $prst [get_bd_pins axi_interconnect_0/M00_ARESETN]
connect_bd_net $prst [get_bd_pins axi_interconnect_0/M01_ARESETN]
connect_bd_net $prst [get_bd_pins axi_interconnect_0/M02_ARESETN]
connect_bd_net $prst [get_bd_pins axi_interconnect_0/M03_ARESETN]

# --- Clock and Reset to modules ---
connect_bd_net $fclk [get_bd_pins axi_uart_485_siu_0/S_AXI_ACLK]
connect_bd_net $prst [get_bd_pins axi_uart_485_siu_0/S_AXI_ARESETN]
connect_bd_net $fclk [get_bd_pins axi_ad4030_24_0/S_AXI_ACLK]
connect_bd_net $prst [get_bd_pins axi_ad4030_24_0/S_AXI_ARESETN]
connect_bd_net $fclk [get_bd_pins axi_data_processing_0/S_AXI_ACLK]
connect_bd_net $prst [get_bd_pins axi_data_processing_0/S_AXI_ARESETN]
connect_bd_net $fclk [get_bd_pins axi_dac_cal_0/S_AXI_ACLK]
connect_bd_net $prst [get_bd_pins axi_dac_cal_0/S_AXI_ARESETN]

# --- Internal connections: 485 trigger → AD4030 ---
connect_bd_net [get_bd_pins axi_uart_485_siu_0/adc_trigger] [get_bd_pins axi_ad4030_24_0/adc_trigger]
connect_bd_net [get_bd_pins axi_uart_485_siu_0/coil_id]     [get_bd_pins axi_ad4030_24_0/coil_id_in]

# --- Internal connections: AD4030 → DataProcessing ---
connect_bd_net [get_bd_pins axi_ad4030_24_0/data_valid_pulse] [get_bd_pins axi_data_processing_0/data_valid_pulse]
connect_bd_net [get_bd_pins axi_ad4030_24_0/data_coil_id]    [get_bd_pins axi_data_processing_0/coil_id_in]

connect_bd_net [get_bd_pins axi_ad4030_24_0/sen_data0] [get_bd_pins axi_data_processing_0/sen_data0]
connect_bd_net [get_bd_pins axi_ad4030_24_0/sen_data1] [get_bd_pins axi_data_processing_0/sen_data1]
connect_bd_net [get_bd_pins axi_ad4030_24_0/sen_data2] [get_bd_pins axi_data_processing_0/sen_data2]
connect_bd_net [get_bd_pins axi_ad4030_24_0/sen_data3] [get_bd_pins axi_data_processing_0/sen_data3]
connect_bd_net [get_bd_pins axi_ad4030_24_0/sen_data4] [get_bd_pins axi_data_processing_0/sen_data4]
connect_bd_net [get_bd_pins axi_ad4030_24_0/sen_data5] [get_bd_pins axi_data_processing_0/sen_data5]
connect_bd_net [get_bd_pins axi_ad4030_24_0/sen_data6] [get_bd_pins axi_data_processing_0/sen_data6]
connect_bd_net [get_bd_pins axi_ad4030_24_0/sen_data7] [get_bd_pins axi_data_processing_0/sen_data7]

# --- IRQ: DataProcessing hot-plug → PS ---
connect_bd_net [get_bd_pins axi_data_processing_0/hot_plug_irq] [get_bd_pins ps7_0/IRQ_F2P]

# --- External ports: 485 RX ---
create_bd_port -dir I UART_485_RX
connect_bd_net [get_bd_ports UART_485_RX] [get_bd_pins axi_uart_485_siu_0/uart_rx_in]

# --- External ports: AD4030 ---
create_bd_port -dir O RST_ADC
create_bd_port -dir O CNV_ADC
create_bd_port -dir O CS_ADC
create_bd_port -dir O SDI_ADC
create_bd_port -dir O SCK_ADC
create_bd_port -dir I A_BUSY_SCKOUT
create_bd_port -dir I B_BUSY_SCKOUT
create_bd_port -dir I A_SDO0
create_bd_port -dir I B_SDO0
create_bd_port -dir O -from 2 -to 0 SW8_ADDR

connect_bd_net [get_bd_pins axi_ad4030_24_0/RST_ADC]        [get_bd_ports RST_ADC]
connect_bd_net [get_bd_pins axi_ad4030_24_0/CNV_ADC]        [get_bd_ports CNV_ADC]
connect_bd_net [get_bd_pins axi_ad4030_24_0/CS_ADC]         [get_bd_ports CS_ADC]
connect_bd_net [get_bd_pins axi_ad4030_24_0/SDI_ADC]        [get_bd_ports SDI_ADC]
connect_bd_net [get_bd_pins axi_ad4030_24_0/SCK_ADC]        [get_bd_ports SCK_ADC]
connect_bd_net [get_bd_ports A_BUSY_SCKOUT]                  [get_bd_pins axi_ad4030_24_0/A_BUSY_SCKOUT]
connect_bd_net [get_bd_ports B_BUSY_SCKOUT]                  [get_bd_pins axi_ad4030_24_0/B_BUSY_SCKOUT]
connect_bd_net [get_bd_ports A_SDO0]                         [get_bd_pins axi_ad4030_24_0/A_SDO0]
connect_bd_net [get_bd_ports B_SDO0]                         [get_bd_pins axi_ad4030_24_0/B_SDO0]
connect_bd_net [get_bd_pins axi_ad4030_24_0/SW8_ADDR]       [get_bd_ports SW8_ADDR]

# --- External ports: MCP23S17 IO Expander ---
create_bd_port -dir O IO_CS
create_bd_port -dir O IO_SCK
create_bd_port -dir O IO_SI
create_bd_port -dir I IO_SO
create_bd_port -dir I IO_INT

connect_bd_net [get_bd_pins axi_data_processing_0/IO_CS]  [get_bd_ports IO_CS]
connect_bd_net [get_bd_pins axi_data_processing_0/IO_SCK] [get_bd_ports IO_SCK]
connect_bd_net [get_bd_pins axi_data_processing_0/IO_SI]  [get_bd_ports IO_SI]
connect_bd_net [get_bd_ports IO_SO]                        [get_bd_pins axi_data_processing_0/IO_SO]
connect_bd_net [get_bd_ports IO_INT]                       [get_bd_pins axi_data_processing_0/IO_INT]

# --- External ports: AD5689 DAC ---
create_bd_port -dir O DAC_SYNC
create_bd_port -dir O DAC_SCK
create_bd_port -dir O DAC_SDI
create_bd_port -dir I DAC_SDO
create_bd_port -dir O DAC_LDAC
create_bd_port -dir O DAC_RST

connect_bd_net [get_bd_pins axi_dac_cal_0/DAC_SYNC] [get_bd_ports DAC_SYNC]
connect_bd_net [get_bd_pins axi_dac_cal_0/DAC_SCK]  [get_bd_ports DAC_SCK]
connect_bd_net [get_bd_pins axi_dac_cal_0/DAC_SDI]  [get_bd_ports DAC_SDI]
connect_bd_net [get_bd_ports DAC_SDO]                [get_bd_pins axi_dac_cal_0/DAC_SDO]
connect_bd_net [get_bd_pins axi_dac_cal_0/DAC_LDAC] [get_bd_ports DAC_LDAC]
connect_bd_net [get_bd_pins axi_dac_cal_0/DAC_RST]  [get_bd_ports DAC_RST]

# --- Address segments ---
assign_bd_address -offset 0x43C00000 -range 0x00010000 -target_address_space [get_bd_addr_spaces ps7_0/Data] [get_bd_addr_segs axi_uart_485_siu_0/S_AXI/reg0] -force
assign_bd_address -offset 0x43C10000 -range 0x00010000 -target_address_space [get_bd_addr_spaces ps7_0/Data] [get_bd_addr_segs axi_ad4030_24_0/S_AXI/reg0] -force
assign_bd_address -offset 0x43C20000 -range 0x00010000 -target_address_space [get_bd_addr_spaces ps7_0/Data] [get_bd_addr_segs axi_data_processing_0/S_AXI/reg0] -force
assign_bd_address -offset 0x43C30000 -range 0x00010000 -target_address_space [get_bd_addr_spaces ps7_0/Data] [get_bd_addr_segs axi_dac_cal_0/S_AXI/reg0] -force

save_bd_design
validate_bd_design
