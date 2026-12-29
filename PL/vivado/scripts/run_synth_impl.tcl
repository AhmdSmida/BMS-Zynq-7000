# ==============================================================================
# File        : PL/vivado/scripts/run_synth_impl.tcl
# Project     : Zynq-7000 Hardware/Software Battery Management System (BMS)
#
# Usage (from repository root):
#   vivado -mode batch -source PL/vivado/scripts/run_synth_impl.tcl
# ==============================================================================

set script_dir [file dirname [file normalize [info script]]]
set pl_root    [file normalize [file join $script_dir ".." ".."]]
set proj_xpr   [file join $pl_root "vivado" "project" "bms_zedboard.xpr"]
set rpt_dir    [file join $pl_root "vivado" "reports"]
set out_dir    [file join $pl_root "vivado" "output"]

if {![file exists $proj_xpr]} {
    error "ERROR: Project not found at $proj_xpr. Run create_project_bd.tcl first."
}

file mkdir $rpt_dir
file mkdir $out_dir

open_project $proj_xpr

# ------------------------------------------------------------------------------
# Step 1: Run RTL Synthesis (Milestone 5 / Deliverable D4)
# ------------------------------------------------------------------------------
puts "INFO: Launching Vivado Synthesis (synth_1)..."
if {[llength [get_runs -quiet bms_bd_bms_ip_0_0_synth_1]] > 0} {
    reset_run bms_bd_bms_ip_0_0_synth_1
}
reset_run synth_1
reset_run impl_1
launch_runs synth_1 -jobs 4
wait_on_run synth_1

if {[get_property PROGRESS [get_runs synth_1]] != "100%"} {
    error "ERROR: Synthesis failed! Inspect PL/vivado/project/bms_zedboard.runs/synth_1/runme.log"
}

open_run synth_1
report_utilization    -file [file join $rpt_dir "post_synth_utilization.rpt"]
report_timing_summary -file [file join $rpt_dir "post_synth_timing.rpt"]
report_io             -file [file join $rpt_dir "post_synth_io.rpt"]

# Verify zero unconstrained PL ports
set unplaced [get_ports -filter {IS_LOC_FIXED == 0 && NAME !~ "*DDR*" && NAME !~ "*FIXED_IO*" && NAME !~ "*Vp_Vn*"}]
if {[llength $unplaced] > 0} {
    puts "WARNING: Unplaced PL ports detected: $unplaced"
} else {
    puts "PASS: Zero unconstrained PL I/O pins!"
}

# ------------------------------------------------------------------------------
# Step 2: Run Implementation (Place & Route) + Bitstream (Milestone 6 / D5)
# ------------------------------------------------------------------------------
puts "INFO: Launching Implementation (Place & Route) & Bitstream Generation..."
launch_runs impl_1 -to_step write_bitstream -jobs 4
wait_on_run impl_1

if {[get_property PROGRESS [get_runs impl_1]] != "100%"} {
    error "ERROR: Implementation / Bitstream failed!"
}

open_run impl_1

# Export Deliverable R4 Reports
report_timing_summary -delay_type min_max -report_unconstrained -check_timing_verbose \
                      -file [file join $rpt_dir "post_impl_timing.rpt"]
report_utilization    -hierarchical -file [file join $rpt_dir "post_impl_utilization.rpt"]
report_drc            -file [file join $rpt_dir "post_impl_drc.rpt"]
report_power          -file [file join $rpt_dir "post_impl_power.rpt"]

# Check Timing Closure (WNS >= 0, WHS >= 0)
set wns [get_property STATS.WNS [get_runs impl_1]]
set whs [get_property STATS.WHS [get_runs impl_1]]
puts "INFO: Post-Implementation Timing: WNS = ${wns} ns, WHS = ${whs} ns"
if {$wns < 0.0 || $whs < 0.0} {
    error "ERROR: Timing closure NOT met! WNS=${wns} ns, WHS=${whs} ns"
}

# Copy Bitstream & Export Hardware Platform (.xsa) for Vitis / SDK (Milestone 7)
set bit_src [file join $pl_root "vivado" "project" "bms_zedboard.runs" "impl_1" "bms_bd_wrapper.bit"]
set bit_dst [file join $out_dir "bms_zedboard.bit"]
set xsa_dst [file join $out_dir "bms_zedboard.xsa"]

if {[file exists $bit_src]} {
    file copy -force $bit_src $bit_dst
}
write_hw_platform -fixed -include_bit -force -file $xsa_dst

puts "=========================================================================="
puts "SUCCESS: Synthesis, Place & Route, DRC, Bitstream & XSA Export Complete!"
puts "  Timing    : WNS = ${wns} ns (>= 0), WHS = ${whs} ns (>= 0)"
puts "  Reports   : $rpt_dir"
puts "  Bitstream : $bit_dst"
puts "  Vitis XSA : $xsa_dst"
puts "=========================================================================="
