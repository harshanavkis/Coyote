# Registers that cross between two dies directly: the sending register sits in a LAGUNA site (TX_REG) and the receiving one in the LAGUNA
# site of the other die (RX_REG), with only the die-to-die wire between them. Sourced by pnr_shell.tcl for the U55C.
#
# Why: the image loom-u55c-w38hdr1g (2026-12-17, incremental placement) had three such registers in the PCIe block's read data, 500 -> 250 MHz.
# On the card they returned 0 for every 1, so every read of host memory could be wrong, while Vivado's timing accepted the paths.
# The same code placed without them reads right (examples/loom_switch/DESIGN.md 35).

# {sending register, its site, receiving register, its site} of each direct crossing in the open (placed) design
proc die_crossings {} {
    set out {}
    foreach rx [get_cells -quiet -hierarchical -filter {IS_PRIMITIVE && LOC =~ LAGUNA* && BEL =~ *RX_REG*}] {
        set net [get_nets -quiet -of_objects [get_pins -quiet $rx/D]]
        set tx [get_cells -quiet -of_objects [get_pins -quiet -leaf -filter {DIRECTION == OUT} -of_objects $net]]
        if {[llength $tx] == 1 && [string match "*TX_REG*" [get_property BEL $tx]]} {
            lappend out [list $tx [get_property LOC $tx] $rx [get_property LOC $rx]]
        }
    }
    return $out
}

# Error if a direct crossing receives into the PCIe block (QDMA/XDMA of the static layer: host memory's read data comes in there); crossings
# elsewhere are only listed: the U55C image of 2026-12-11 has one in the shell's control registers and works
proc check_die_crossings {when report} {
    set pcie [get_cells -quiet -hierarchical -regexp -filter {NAME =~ "inst_static/.*/(qdma|xdma)_0"}]
    if {[llength $pcie] == 0} { error "die crossings ($when): no PCIe block (qdma_0/xdma_0) found in the static layer, nothing was checked" }
    set bad 0; set all [die_crossings]
    set f [open $report w]
    foreach c $all {
        lassign $c tx txloc rx rxloc
        set p [regexp {^inst_static/.*/(qdma|xdma)_0/} $rx]; incr bad $p
        set l "[expr {$p ? "PCIE" : "other"}] $tx $txloc -> $rx $rxloc"
        puts $f $l; puts "** die crossing, direct: $l"
    }
    close $f
    puts "** Die crossings ($when): [llength $all] direct, $bad of them into the PCIe block"
    if {$bad > 0} { error "die crossings ($when): $bad registers of the PCIe block, where host read data comes in, are fed directly from another die: reads can come back wrong ($report). Place again with another directive or without SHELL_INCR_DCP" }
}
