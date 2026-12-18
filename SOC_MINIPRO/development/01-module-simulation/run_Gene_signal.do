onerror {abort}

set project_dir [file dirname [file normalize [info script]]]
if {![file isdirectory work]} {
    vlib work
}

vcom -2002 -work work [file join $project_dir div.vhd] [file join $project_dir Gene_signal.vhd] [file join $project_dir tb_Gene_signal.vhd]
vsim -t ps -voptargs=+acc work.tb_Gene_signal

add wave sim:/tb_Gene_signal/H sim:/tb_Gene_signal/HD
add wave sim:/tb_Gene_signal/dut/etat sim:/tb_Gene_signal/dut/t
add wave -format analog-step -radix decimal -height 100 -min -12 -max 12 sim:/tb_Gene_signal/Vs
add wave sim:/tb_Gene_signal/etat_bas
run 60 us

