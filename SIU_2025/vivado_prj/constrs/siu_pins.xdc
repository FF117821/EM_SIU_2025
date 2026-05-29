# ============================================================================
# SIU Pin Constraints — xc7z010clg400-2
# ============================================================================

# --- AD4030-24 ADC ---
set_property PACKAGE_PIN N15 [get_ports RST_ADC]
set_property PACKAGE_PIN N16 [get_ports CNV_ADC]
set_property PACKAGE_PIN M14 [get_ports CS_ADC]
set_property PACKAGE_PIN M15 [get_ports SDI_ADC]
set_property PACKAGE_PIN N18 [get_ports SCK_ADC]
set_property PACKAGE_PIN H15 [get_ports A_BUSY_SCKOUT]
set_property PACKAGE_PIN G15 [get_ports B_BUSY_SCKOUT]
set_property PACKAGE_PIN K14 [get_ports A_SDO0]
set_property PACKAGE_PIN J14 [get_ports A_SDO1]
set_property PACKAGE_PIN M17 [get_ports A_SDO2]
set_property PACKAGE_PIN M18 [get_ports A_SDO3]
set_property PACKAGE_PIN L14 [get_ports B_SDO0]
set_property PACKAGE_PIN L15 [get_ports B_SDO1]
set_property PACKAGE_PIN M19 [get_ports B_SDO2]
set_property PACKAGE_PIN M20 [get_ports B_SDO3]

set_property IOSTANDARD LVCMOS33 [get_ports RST_ADC]
set_property IOSTANDARD LVCMOS33 [get_ports CNV_ADC]
set_property IOSTANDARD LVCMOS33 [get_ports CS_ADC]
set_property IOSTANDARD LVCMOS33 [get_ports SDI_ADC]
set_property IOSTANDARD LVCMOS33 [get_ports SCK_ADC]
set_property IOSTANDARD LVCMOS33 [get_ports A_BUSY_SCKOUT]
set_property IOSTANDARD LVCMOS33 [get_ports B_BUSY_SCKOUT]
set_property IOSTANDARD LVCMOS33 [get_ports A_SDO0]
set_property IOSTANDARD LVCMOS33 [get_ports A_SDO1]
set_property IOSTANDARD LVCMOS33 [get_ports A_SDO2]
set_property IOSTANDARD LVCMOS33 [get_ports A_SDO3]
set_property IOSTANDARD LVCMOS33 [get_ports B_SDO0]
set_property IOSTANDARD LVCMOS33 [get_ports B_SDO1]
set_property IOSTANDARD LVCMOS33 [get_ports B_SDO2]
set_property IOSTANDARD LVCMOS33 [get_ports B_SDO3]

# --- TMUX1108 Mux Address ---
set_property PACKAGE_PIN L20 [get_ports {SW8_ADDR[0]}]
set_property PACKAGE_PIN L16 [get_ports {SW8_ADDR[1]}]
set_property PACKAGE_PIN L17 [get_ports {SW8_ADDR[2]}]

set_property IOSTANDARD LVCMOS33 [get_ports {SW8_ADDR[*]}]

# --- 485 UART RX ---
set_property PACKAGE_PIN N20 [get_ports UART_485_RX]
set_property IOSTANDARD LVCMOS33 [get_ports UART_485_RX]

# --- MCP23S17 IO Expander ---
set_property PACKAGE_PIN C20 [get_ports IO_CS]
set_property PACKAGE_PIN B20 [get_ports IO_SCK]
set_property PACKAGE_PIN D19 [get_ports IO_SI]
set_property PACKAGE_PIN D20 [get_ports IO_SO]
set_property PACKAGE_PIN H18 [get_ports IO_INT]

set_property IOSTANDARD LVCMOS33 [get_ports IO_CS]
set_property IOSTANDARD LVCMOS33 [get_ports IO_SCK]
set_property IOSTANDARD LVCMOS33 [get_ports IO_SI]
set_property IOSTANDARD LVCMOS33 [get_ports IO_SO]
set_property IOSTANDARD LVCMOS33 [get_ports IO_INT]

# --- AD5689 DAC ---
set_property PACKAGE_PIN E17 [get_ports DAC_SDO]
set_property PACKAGE_PIN D18 [get_ports DAC_LDAC]
set_property PACKAGE_PIN G19 [get_ports DAC_RST]
set_property PACKAGE_PIN G20 [get_ports DAC_SDI]
set_property PACKAGE_PIN G17 [get_ports DAC_SYNC]
set_property PACKAGE_PIN G18 [get_ports DAC_SCK]

set_property IOSTANDARD LVCMOS33 [get_ports DAC_SDO]
set_property IOSTANDARD LVCMOS33 [get_ports DAC_LDAC]
set_property IOSTANDARD LVCMOS33 [get_ports DAC_RST]
set_property IOSTANDARD LVCMOS33 [get_ports DAC_SDI]
set_property IOSTANDARD LVCMOS33 [get_ports DAC_SYNC]
set_property IOSTANDARD LVCMOS33 [get_ports DAC_SCK]
