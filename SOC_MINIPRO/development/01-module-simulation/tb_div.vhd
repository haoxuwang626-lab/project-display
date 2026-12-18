library ieee;
use ieee.std_logic_1164.all;

entity tb_div is
end entity tb_div;

architecture sim of tb_div is
    signal H       : std_logic := '0';
    signal reset_n : std_logic := '0';
    signal HD      : std_logic;
begin
    dut : entity work.div(rtl)
        port map (
            H       => H,
            reset_n => reset_n,
            HD      => HD
        );

    H <= not H after 10 ns;
    reset_n <= '1' after 100 ns;
end architecture sim;
