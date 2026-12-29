# ==============================================================================
# File        : PL/vivado/scripts/create_project_bd.tcl
# Project     : Zynq-7000 Hardware/Software Battery Management System (BMS)
# Target      : Digilent ZedBoard (xc7z020clg484-1)
# AXI Base    : 0x43C2_0000 (4 KB) on M_AXI_GP0 @ 100 MHz (FCLK_CLK0)
# Interrupt   : bms_irq_o -> processing_system7_0/IRQ_F2P[0] (GIC ID 61)
#
# Usage (from repository root):
#   vivado -mode batch -source PL/vivado/scripts/create_project_bd.tcl
# ==============================================================================

set script_dir [file dirname [file normalize [info script]]]
set pl_root    [file normalize [file join $script_dir ".." ".."]]
set proj_dir   [file join $pl_root "vivado" "project"]
set proj_name  "bms_zedboard"
set bd_name    "bms_bd"
set part_name  "xc7z020clg484-1"

puts "INFO: PL root = $pl_root"
puts "INFO: Creating Vivado project '$proj_name' in $proj_dir"

# Clean previous generated project directory if re-running
if {[file exists $proj_dir]} {
    file delete -force $proj_dir
}

create_project $proj_name $proj_dir -part $part_name -force

# Apply Digilent ZedBoard board part automatically if installed in Vivado
set zed_boards [get_board_parts -quiet "*zed*"]
if {[llength $zed_boards] > 0} {
    set selected_board [lindex $zed_boards 0]
    puts "INFO: Found ZedBoard board part: $selected_board"
    set_property board_part $selected_board [current_project]
    set has_board_preset 1
} else {
    puts "INFO: Digilent ZedBoard board files not found; applying explicit ZedBoard PS7 DDR3/MIO Tcl preset."
    set has_board_preset 0
}

set_property target_language VHDL [current_project]
set_property simulator_language Mixed [current_project]

# ------------------------------------------------------------------------------
# 1. Add Custom Synthesizable BMS VHDL Sources (strict VHDL-93 compatible)
# ------------------------------------------------------------------------------
set rtl_files [list \
    [file join $pl_root "rtl" "pkg"  "bms_pkg.vhd"] \
    [file join $pl_root "rtl" "core" "bms_acq_filter.vhd"] \
    [file join $pl_root "rtl" "core" "bms_soa_protection.vhd"] \
    [file join $pl_root "rtl" "core" "bms_charge_fsm.vhd"] \
    [file join $pl_root "rtl" "core" "bms_soc_estimator.vhd"] \
    [file join $pl_root "rtl" "core" "bms_soh_soe_stretch.vhd"] \
    [file join $pl_root "rtl" "axi"  "bms_axi_lite_slave.vhd"] \
    [file join $pl_root "rtl" "top"  "bms_ip_top.vhd"] \
    [file join $pl_root "rtl" "top"  "bms_ip_bd_wrapper.vhd"] \
]
add_files -norecurse $rtl_files
update_compile_order -fileset sources_1

# Add ZedBoard XDC Pin & Timing Constraints (wrap in [list ...] for spaces in path)
add_files -fileset constrs_1 -norecurse [list [file join $pl_root "constraints" "zedboard_bms.xdc"]]

# Add Simulation Testbenches to sim_1
add_files -fileset sim_1 -norecurse [list \
    [file join $pl_root "tb" "models" "battery_1rc_model.vhd"] \
    [file join $pl_root "tb" "unit"   "tb_bms_charge_fsm.vhd"] \
    [file join $pl_root "tb" "unit"   "tb_bms_acq_filter.vhd"] \
    [file join $pl_root "tb" "unit"   "tb_bms_soa_protection.vhd"] \
    [file join $pl_root "tb" "unit"   "tb_bms_soc_estimator.vhd"] \
    [file join $pl_root "tb" "unit"   "tb_bms_axi_lock.vhd"] \
    [file join $pl_root "tb" "unit"   "tb_bms_soh_soe.vhd"] \
    [file join $pl_root "tb" "system" "tb_bms_1rc_system.vhd"] \
]
set_property top tb_bms_1rc_system [get_filesets sim_1]
update_compile_order -fileset sim_1

# ------------------------------------------------------------------------------
# 2. Create Zynq-7000 Hardware Block Design (Deliverable D3: Hard IPs)
# ------------------------------------------------------------------------------
create_bd_design $bd_name

# 2a. Zynq-7000 Processing System (PS7 - Dual ARM Cortex-A9)
set ps7 [create_bd_cell -type ip -vlnv xilinx.com:ip:processing_system7 processing_system7_0]

if {$has_board_preset == 1} {
    apply_bd_automation -rule xilinx.com:bd_rule:processing_system7 \
        -config {make_external "FIXED_IO, DDR" apply_board_preset "1"} $ps7
} else {
    # Explicit Digilent ZedBoard DDR3 (MT41J128M16 HA-15E) & MIO UART1/SD0 config
    set_property -dict [list \
        CONFIG.PCW_PRESET_BANK0_VOLTAGE {LVCMOS 3.3V} \
        CONFIG.PCW_PRESET_BANK1_VOLTAGE {LVCMOS 1.8V} \
        CONFIG.PCW_UIPARAM_DDR_PARTNO {MT41J128M16 HA-15E} \
        CONFIG.PCW_UIPARAM_DDR_BUS_WIDTH {32 Bit} \
        CONFIG.PCW_UART1_PERIPHERAL_ENABLE {1} \
        CONFIG.PCW_UART1_UART1_IO {MIO 48 .. 49} \
        CONFIG.PCW_SD0_PERIPHERAL_ENABLE {1} \
        CONFIG.PCW_SD0_SD0_IO {MIO 40 .. 45} \
    ] $ps7
    apply_bd_automation -rule xilinx.com:bd_rule:processing_system7 \
        -config {make_external "FIXED_IO, DDR"} $ps7
}

# Mandatory BMS PS7 Settings: 100 MHz FCLK_CLK0, M_AXI_GP0, Fabric GIC IRQ_F2P
set_property -dict [list \
    CONFIG.PCW_FPGA0_PERIPHERAL_FREQMHZ {100.000000} \
    CONFIG.PCW_EN_CLK0_PORT {1} \
    CONFIG.PCW_EN_RST0_PORT {1} \
    CONFIG.PCW_USE_M_AXI_GP0 {1} \
    CONFIG.PCW_USE_FABRIC_INTERRUPT {1} \
    CONFIG.PCW_IRQ_F2P_INTR {1} \
] $ps7

# 2b. Processor System Reset (100 MHz synchronous active-low peripheral_aresetn)
set rst_ps7 [create_bd_cell -type ip -vlnv xilinx.com:ip:proc_sys_reset proc_sys_reset_0]

# 2c. AXI Interconnect (PS7 M_AXI_GP0 -> BMS PL Slave @ 0x43C2_0000)
set axi_ic [create_bd_cell -type ip -vlnv xilinx.com:ip:axi_interconnect axi_interconnect_0]
set_property -dict [list CONFIG.NUM_MI {1} CONFIG.NUM_SI {1}] $axi_ic

# 2d. Xilinx XADC Wizard (Native DRP Interface, Channel Sequencer: VP_VN, VAUX0, VAUX8)
set xadc [create_bd_cell -type ip -vlnv xilinx.com:ip:xadc_wiz xadc_wiz_0]
set_property -dict [list \
    CONFIG.INTERFACE_SELECTION {ENABLE_DRP} \
    CONFIG.DCLK_FREQUENCY {100} \
    CONFIG.ADC_CONVERSION_RATE {1000} \
    CONFIG.SEQUENCER_MODE {Continuous} \
    CONFIG.XADC_STARUP_SELECTION {channel_sequencer} \
    CONFIG.CHANNEL_ENABLE_VP_VN {true} \
    CONFIG.CHANNEL_ENABLE_VAUXP0_VAUXN0 {true} \
    CONFIG.CHANNEL_ENABLE_VAUXP8_VAUXN8 {true} \
    CONFIG.ENABLE_VCCDDRO_ALARM {false} \
    CONFIG.ENABLE_VCCPAUX_ALARM {false} \
    CONFIG.ENABLE_VCCPINT_ALARM {false} \
    CONFIG.OT_ALARM {false} \
    CONFIG.USER_TEMP_ALARM {false} \
    CONFIG.VCCAUX_ALARM {false} \
    CONFIG.VCCINT_ALARM {false} \
] $xadc

# 2e. Custom BMS PL Soft IP (RTL Module Reference to bms_ip_bd_wrapper)
set bms_ip [create_bd_cell -type module -reference bms_ip_bd_wrapper bms_ip_0]

# ------------------------------------------------------------------------------
# 3. Connect Clocks, Resets, AXI4-Lite Bus, XADC DRP, and Dedicated GIC IRQ
# ------------------------------------------------------------------------------
# 100 MHz FCLK_CLK0 clock net
connect_bd_net [get_bd_pins processing_system7_0/FCLK_CLK0] \
    [get_bd_pins processing_system7_0/M_AXI_GP0_ACLK] \
    [get_bd_pins proc_sys_reset_0/slowest_sync_clk] \
    [get_bd_pins axi_interconnect_0/ACLK] \
    [get_bd_pins axi_interconnect_0/S00_ACLK] \
    [get_bd_pins axi_interconnect_0/M00_ACLK] \
    [get_bd_pins xadc_wiz_0/dclk_in] \
    [get_bd_pins bms_ip_0/s_axi_aclk]

# Active-low Reset nets
connect_bd_net [get_bd_pins processing_system7_0/FCLK_RESET0_N] \
    [get_bd_pins proc_sys_reset_0/ext_reset_in]

connect_bd_net [get_bd_pins proc_sys_reset_0/interconnect_aresetn] \
    [get_bd_pins axi_interconnect_0/ARESETN]

connect_bd_net [get_bd_pins proc_sys_reset_0/peripheral_aresetn] \
    [get_bd_pins axi_interconnect_0/S00_ARESETN] \
    [get_bd_pins axi_interconnect_0/M00_ARESETN] \
    [get_bd_pins bms_ip_0/s_axi_aresetn]

# XADC Wizard reset_in is active-high -> connect peripheral_reset
connect_bd_net [get_bd_pins proc_sys_reset_0/peripheral_reset] \
    [get_bd_pins xadc_wiz_0/reset_in]

# AXI4-Lite Master -> Interconnect -> BMS Slave
connect_bd_intf_net [get_bd_intf_pins processing_system7_0/M_AXI_GP0] \
    [get_bd_intf_pins axi_interconnect_0/S00_AXI]
set bms_saxi_pin [lindex [get_bd_intf_pins bms_ip_0/*] 0]
connect_bd_intf_net [get_bd_intf_pins axi_interconnect_0/M00_AXI] $bms_saxi_pin

# Native XADC DRP Bus: bms_ip_0 <-> xadc_wiz_0
puts "INFO: xadc_wiz_0 pins = [get_bd_pins xadc_wiz_0/*]"
connect_bd_net [get_bd_pins bms_ip_0/xadc_daddr_o] [get_bd_pins xadc_wiz_0/daddr_in]
connect_bd_net [get_bd_pins bms_ip_0/xadc_den_o]   [get_bd_pins xadc_wiz_0/den_in]
connect_bd_net [get_bd_pins bms_ip_0/xadc_dwe_o]   [get_bd_pins xadc_wiz_0/dwe_in]
connect_bd_net [get_bd_pins bms_ip_0/xadc_di_o]    [get_bd_pins xadc_wiz_0/di_in]
connect_bd_net [get_bd_pins xadc_wiz_0/do_out]     [get_bd_pins bms_ip_0/xadc_do_i]
connect_bd_net [get_bd_pins xadc_wiz_0/drdy_out]   [get_bd_pins bms_ip_0/xadc_drdy_i]

# Dedicated PS-PL Interrupt -> Zynq GIC IRQ_F2P[0] (ID 61)
connect_bd_net [get_bd_pins bms_ip_0/bms_irq_o] \
    [get_bd_pins processing_system7_0/IRQ_F2P]

# ------------------------------------------------------------------------------
# 4. Expose External PL Ports (Matching constraints/zedboard_bms.xdc Verbatim)
# ------------------------------------------------------------------------------
# Analog XADC Differential Interfaces (ZedBoard JXADC Header)
make_bd_intf_pins_external [get_bd_intf_pins xadc_wiz_0/Vp_Vn]
make_bd_intf_pins_external [get_bd_intf_pins xadc_wiz_0/Vaux0]
make_bd_intf_pins_external [get_bd_intf_pins xadc_wiz_0/Vaux8]
set_property name Vp_Vn [get_bd_intf_ports Vp_Vn_0]
set_property name Vaux0 [get_bd_intf_ports Vaux0_0]
set_property name Vaux8 [get_bd_intf_ports Vaux8_0]

# PL Digital Actuators, Peer Switches, and Status LEDs
set ext_pins [list \
    chg_en_o chg_fet_en_o dis_fet_en_o \
    prechg_mode_o cc_mode_o cv_mode_o \
    sec_locked_i pwr_down_ack_i \
    low_bat_warn_o crit_fault_o pwr_down_req_o \
    status_leds_o \
]
foreach p $ext_pins {
    make_bd_pins_external [get_bd_pins bms_ip_0/$p]
    set_property name $p [get_bd_ports ${p}_0]
}

# ------------------------------------------------------------------------------
# 5. Assign Exact AXI4-Lite Address Segment: 0x43C2_0000 (Range 4K)
# ------------------------------------------------------------------------------
assign_bd_address
set bms_seg [get_bd_addr_segs -of_objects [get_bd_addr_spaces processing_system7_0/Data] -filter {NAME =~ *bms_ip_0*}]
set_property offset 0x43C20000 $bms_seg
set_property range  4K         $bms_seg

puts "INFO: Assigned BMS AXI4-Lite Address Segment:"
puts "      Offset = [get_property offset $bms_seg]"
puts "      Range  = [get_property range  $bms_seg]"

# ------------------------------------------------------------------------------
# 6. Validate Block Design & Generate Top-Level VHDL Wrapper
# ------------------------------------------------------------------------------
regenerate_bd_layout
validate_bd_design
save_bd_design

set bd_file [get_files ${bd_name}.bd]
make_wrapper -files $bd_file -top -import
set_property top ${bd_name}_wrapper [current_fileset]
update_compile_order -fileset sources_1

puts "=========================================================================="
puts "SUCCESS: Vivado Project & Zynq Block Design Created!"
puts "  Project : $proj_dir/${proj_name}.xpr"
puts "  Top HDL : ${bd_name}_wrapper (VHDL)"
puts "  AXI Base: 0x43C2_0000 (4K) @ 100 MHz | GIC IRQ: IRQ_F2P[0] (ID 61)"
puts "=========================================================================="
