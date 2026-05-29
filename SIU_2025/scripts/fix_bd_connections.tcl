# fix_bd_connections.tcl — reconnect all dangling external ports
# Run in Vivado TCL Console with BD open:
#   source E:/MyData/XILINX/RX_EM/RX_EM_SIU/SIU_2025/scripts/fix_bd_connections.tcl

# Helper: try to connect, ignore if already connected
proc try_connect_port_pin {port pin} {
    if {[catch {connect_bd_net [get_bd_ports $port] [get_bd_pins $pin]} err]} {
        puts "INFO: $port -> $pin: already connected or error: $err"
    } else {
        puts "OK: $port -> $pin"
    }
}

proc try_connect_pin_port {pin port} {
    if {[catch {connect_bd_net [get_bd_pins $pin] [get_bd_ports $port]} err]} {
        puts "INFO: $pin -> $port: already connected or error: $err"
    } else {
        puts "OK: $pin -> $port"
    }
}

# --- 485 UART ---
try_connect_port_pin UART_485_RX axi_uart_485_siu_0/uart_rx_in

# --- AD4030 inputs ---
try_connect_port_pin A_BUSY_SCKOUT axi_ad4030_24_0/A_BUSY_SCKOUT
try_connect_port_pin B_BUSY_SCKOUT axi_ad4030_24_0/B_BUSY_SCKOUT
try_connect_port_pin A_SDO0 axi_ad4030_24_0/A_SDO0
try_connect_port_pin A_SDO1 axi_ad4030_24_0/A_SDO1
try_connect_port_pin A_SDO2 axi_ad4030_24_0/A_SDO2
try_connect_port_pin A_SDO3 axi_ad4030_24_0/A_SDO3
try_connect_port_pin B_SDO0 axi_ad4030_24_0/B_SDO0
try_connect_port_pin B_SDO1 axi_ad4030_24_0/B_SDO1
try_connect_port_pin B_SDO2 axi_ad4030_24_0/B_SDO2
try_connect_port_pin B_SDO3 axi_ad4030_24_0/B_SDO3

# --- AD4030 outputs ---
try_connect_pin_port axi_ad4030_24_0/RST_ADC RST_ADC
try_connect_pin_port axi_ad4030_24_0/CNV_ADC CNV_ADC
try_connect_pin_port axi_ad4030_24_0/CS_ADC CS_ADC
try_connect_pin_port axi_ad4030_24_0/SDI_ADC SDI_ADC
try_connect_pin_port axi_ad4030_24_0/SCK_ADC SCK_ADC
try_connect_pin_port axi_ad4030_24_0/SW8_ADDR SW8_ADDR

# --- Data Processing: MCP23S17 IO ---
try_connect_pin_port axi_data_processing_0/IO_CS IO_CS
try_connect_pin_port axi_data_processing_0/IO_SCK IO_SCK
try_connect_pin_port axi_data_processing_0/IO_SI IO_SI
try_connect_port_pin IO_SO axi_data_processing_0/IO_SO
try_connect_port_pin IO_INT axi_data_processing_0/IO_INT

save_bd_design
validate_bd_design
