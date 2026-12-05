# Build design_ctrl from hw/bd/ultrascale_plus/cr_ctrl.tcl with EN_UWIN=1 and
# simulate it with tb_shell_ctrl_uwin. Args: number of regions (1 or 2), bypass BAR bits (default 28).
set n_reg  [lindex $argv 0]
set bar_bits [expr {[llength $argv] > 1 ? [lindex $argv 1] : 28}]
set tb_dir [file dirname [file normalize [info script]]]
set cyt    [file normalize $tb_dir/../../../../..]

create_project -force sc [pwd]/prj -part xcu280-fsvh2892-2L-e

array set cfg [list n_reg $n_reg en_avx 1 en_uwin 1 aclk_f 250 nclk_f 250 uclk_f 250 bpss_bar_bits $bar_bits]
source $cyt/hw/bd/ultrascale_plus/cr_ctrl.tcl
cr_bd_design_ctrl ""

set bd [get_files design_ctrl.bd]
generate_target simulation $bd

add_files -fileset sim_1 $tb_dir/tb_shell_ctrl_uwin.sv
set defs [list BAR_BITS=$bar_bits]
if {$n_reg == 2} { lappend defs N2 }
set_property verilog_define $defs [get_filesets sim_1]
set_property top tb_shell_ctrl_uwin [get_filesets sim_1]
set_property -name {xsim.simulate.runtime} -value {all} -objects [get_filesets sim_1]
launch_simulation
close_sim
