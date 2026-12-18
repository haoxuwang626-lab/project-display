library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

entity tb_Gene_signal is
end entity tb_Gene_signal;

architecture sim of tb_Gene_signal is
    signal H        : std_logic := '0';
    signal reset_n  : std_logic := '0';
    signal HD       : std_logic;
    signal Vs       : std_logic_vector(9 downto 0);
    signal etat_bas : std_logic;

    constant step : std_logic_vector(23 downto 0) :=
        std_logic_vector(to_unsigned(5 * 2**13, 24));
begin
    H <= not H after 10 ns;
    reset_n <= '1' after 100 ns;

    divider : entity work.div(rtl)
        port map (H => H, reset_n => reset_n, HD => HD);

    dut : entity work.Gene_signal(rtl)
        port map (
            HD       => HD,
            VB       => std_logic_vector(to_signed(-10, 10)),
            VH       => std_logic_vector(to_signed(10, 10)),
            TB       => std_logic_vector(to_unsigned(4, 14)),
            TM       => std_logic_vector(to_unsigned(8, 14)),
            TH       => std_logic_vector(to_unsigned(4, 14)),
            TD       => std_logic_vector(to_unsigned(8, 14)),
            INCM     => step,
            INCD     => step,
            Vs       => Vs,
            etat_bas => etat_bas
        );
end architecture sim;
