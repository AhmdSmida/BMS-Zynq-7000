# ==============================================================================
# File        : PL/vivado/scripts/run_xsim.tcl
# Project     : Zynq-7000 Hardware/Software Battery Management System (BMS)
#
# Usage (from repository root):
#   vivado -mode batch -nojournal -log PL/vivado/logs/xsim.log -source PL/vivado/scripts/run_xsim.tcl
# ==============================================================================

set script_dir [file dirname [file normalize [info script]]]
set pl_root    [file normalize [file join $script_dir ".." ".."]]
set proj_xpr   [file join $pl_root "vivado" "project" "bms_zedboard.xpr"]

if {![file exists $proj_xpr]} {
    error "ERROR: Project not found at $proj_xpr. Run create_project_bd.tcl first."
}

open_project $proj_xpr

# Set tb_bms_1rc_system as top simulation testbench & run until $finish / wait
set_property top tb_bms_1rc_system [get_filesets sim_1]
set_property -name {xsim.simulate.runtime} -value {500us} -objects [get_filesets sim_1]

launch_simulation
close_sim -force

puts "=========================================================================="
puts "SUCCESS: Vivado Xsim Behavioral Simulation (tb_bms_1rc_system) Completed!"
puts "=========================================================================="
