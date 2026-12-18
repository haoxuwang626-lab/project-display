package require qsys
set_module_property NAME GBF
set_module_property VERSION 1.0
set_module_property INSTANTIATE_IN_SYSTEM_MODULE true

add_fileset synthesis QUARTUS_SYNTH {}
set_fileset_property synthesis TOP_LEVEL Avalon
add_fileset_file Avalon_right.vhd VHDL PATH GBF/Avalon_right.vhd TOP_LEVEL_FILE
foreach file {processeur_fpga.vhd interface_prog.vhd Gene_signal.vhd div.vhd} {
    add_fileset_file $file VHDL PATH GBF/$file
}

add_interface clock clock sink
add_interface_port clock Csi_clk clk Input 1

add_interface reset reset sink
set_interface_property reset associatedClock clock
set_interface_property reset synchronousEdges DEASSERT
add_interface_port reset reset_n reset_n Input 1

add_interface avalon_slave_0 avalon slave
set_interface_property avalon_slave_0 associatedClock clock
set_interface_property avalon_slave_0 associatedReset reset
set_interface_property avalon_slave_0 addressUnits WORDS
set_interface_property avalon_slave_0 bitsPerSymbol 8
add_interface_port avalon_slave_0 avs_chipselect chipselect Input 1
add_interface_port avalon_slave_0 avs_write write Input 1
add_interface_port avalon_slave_0 avs_address address Input 5
add_interface_port avalon_slave_0 avs_writedata writedata Input 8

add_interface conduit_end_0 conduit end
add_interface_port conduit_end_0 coe_Vs export Output 10


