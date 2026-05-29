# Rebuild axi_data_processing in BD
# Source this after cache purge + project reopen, or whenever the module needs
# to be re-instantiated (e.g. after RTL edits to axi_data_processing).
#
# Run in Vivado Tcl console:
#   source E:/MyData/XILINX/RX_EM/RX_EM_SIU/SIU_2025/scripts/rebuild_data_processing.tcl

open_bd_design [get_files system.bd]

# --- Clean up: delete old instance if it exists ---
if {[llength [get_bd_cells -quiet axi_data_processing_0]] > 0} {
    delete_bd_objs [get_bd_cells axi_data_processing_0]
}

# --- Clean up: delete dangling external ports if they exist ---
foreach p {IO_CS IO_SCK IO_SI IO_SO IO_INT} {
    catch {delete_bd_objs [get_bd_ports $p]}
}

# --- Create fresh module_ref (Vivado re-parses RTL after cache purge) ---
set dataproc [create_bd_cell -type module -reference axi_data_processing axi_data_processing_0]

# --- AXI connection ---
connect_bd_intf_net [get_bd_intf_pins axi_interconnect_0/M02_AXI] \
                    [get_bd_intf_pins axi_data_processing_0/S_AXI]

# --- Clock and reset ---
connect_bd_net [get_bd_pins ps7_0/FCLK_CLK0] \
               [get_bd_pins axi_data_processing_0/S_AXI_ACLK]
connect_bd_net [get_bd_pins proc_sys_reset_0/peripheral_aresetn] \
               [get_bd_pins axi_data_processing_0/S_AXI_ARESETN]

# --- Data path: AD4030 → DataProcessing ---
connect_bd_net [get_bd_pins axi_ad4030_24_0/data_valid_pulse] \
               [get_bd_pins axi_data_processing_0/data_valid_pulse]
connect_bd_net [get_bd_pins axi_ad4030_24_0/data_coil_id] \
               [get_bd_pins axi_data_processing_0/coil_id_in]

connect_bd_net [get_bd_pins axi_ad4030_24_0/sen_data0] [get_bd_pins axi_data_processing_0/sen_data0]
connect_bd_net [get_bd_pins axi_ad4030_24_0/sen_data1] [get_bd_pins axi_data_processing_0/sen_data1]
connect_bd_net [get_bd_pins axi_ad4030_24_0/sen_data2] [get_bd_pins axi_data_processing_0/sen_data2]
connect_bd_net [get_bd_pins axi_ad4030_24_0/sen_data3] [get_bd_pins axi_data_processing_0/sen_data3]
connect_bd_net [get_bd_pins axi_ad4030_24_0/sen_data4] [get_bd_pins axi_data_processing_0/sen_data4]
connect_bd_net [get_bd_pins axi_ad4030_24_0/sen_data5] [get_bd_pins axi_data_processing_0/sen_data5]
connect_bd_net [get_bd_pins axi_ad4030_24_0/sen_data6] [get_bd_pins axi_data_processing_0/sen_data6]
connect_bd_net [get_bd_pins axi_ad4030_24_0/sen_data7] [get_bd_pins axi_data_processing_0/sen_data7]

# --- IRQ: hot-plug → PS ---
connect_bd_net [get_bd_pins axi_data_processing_0/hot_plug_irq] \
               [get_bd_pins ps7_0/IRQ_F2P]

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

# --- Address ---
assign_bd_address -offset 0x43C20000 -range 0x00010000 \
    -target_address_space [get_bd_addr_spaces ps7_0/Data] \
    [get_bd_addr_segs axi_data_processing_0/S_AXI/reg0] -force

save_bd_design
validate_bd_design
