# Rebuild axi_dac_cal in BD
# Source this after cache purge + project reopen, or whenever the module needs
# to be re-instantiated (e.g. after RTL edits to axi_dac_cal).
#
# Run in Vivado Tcl console:
#   source E:/MyData/XILINX/RX_EM/RX_EM_SIU/SIU_2025/scripts/rebuild_dac_cal.tcl

open_bd_design [get_files system.bd]

# --- Clean up: delete old instance if it exists ---
if {[llength [get_bd_cells -quiet axi_dac_cal_0]] > 0} {
    delete_bd_objs [get_bd_cells axi_dac_cal_0]
}

# --- Clean up: delete dangling external ports if they exist ---
foreach p {DAC_SYNC DAC_SCK DAC_SDI DAC_SDO DAC_LDAC DAC_RST} {
    catch {delete_bd_objs [get_bd_ports $p]}
}

# --- Create fresh module_ref (Vivado re-parses RTL after cache purge) ---
set dac_cal [create_bd_cell -type module -reference axi_dac_cal axi_dac_cal_0]

# --- AXI connection ---
connect_bd_intf_net [get_bd_intf_pins axi_interconnect_0/M03_AXI] \
                    [get_bd_intf_pins axi_dac_cal_0/S_AXI]

# --- Clock and reset ---
connect_bd_net [get_bd_pins ps7_0/FCLK_CLK0] \
               [get_bd_pins axi_dac_cal_0/S_AXI_ACLK]
connect_bd_net [get_bd_pins proc_sys_reset_0/peripheral_aresetn] \
               [get_bd_pins axi_dac_cal_0/S_AXI_ARESETN]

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

# --- Address ---
assign_bd_address -offset 0x43C30000 -range 0x00010000 \
    -target_address_space [get_bd_addr_spaces ps7_0/Data] \
    [get_bd_addr_segs axi_dac_cal_0/S_AXI/reg0] -force

save_bd_design
validate_bd_design
