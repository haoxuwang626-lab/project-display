create_clock -name CLK -period 20.000 [get_ports {CLK}]
# The GBF divider toggles every 25 CLK cycles.
create_generated_clock -name HD -source [get_ports {CLK}] -divide_by 50 [get_registers {GBF_NIOS:inst|Avalon:gbf_0|processeur_fpga:uut|div:u_div|divided_clk}]
