library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

entity tb_processeur_fpga_simple is
end entity tb_processeur_fpga_simple;

architecture sim of tb_processeur_fpga_simple is
    type bank is array (0 to 15) of std_logic_vector(7 downto 0);
    -- VB = -10, VH = 10, TB/TH = 4, TM/TD = 8, INCM/INCD = 2.5.
    constant parameters : bank := (
        x"04", x"80", x"FD", x"08", x"00", x"00", x"A0", x"00",
        x"04", x"80", x"02", x"08", x"00", x"00", x"A0", x"00"
    );

    signal H       : std_logic := '0';
    signal reset_n : std_logic := '0';
    signal wr      : std_logic := '0';
    signal n0      : std_logic_vector(3 downto 0) := (others => '0');
    signal data    : std_logic_vector(7 downto 0) := (others => '0');
    signal cd      : std_logic := '0';
    signal Vs      : std_logic_vector(9 downto 0);
begin
    H <= not H after 10 ns;
    reset_n <= '1' after 100 ns;

    dut : entity work.processeur_fpga
        port map (
            H       => H,
            reset_n => reset_n,
            wr      => wr,
            n0      => n0,
            data    => data,
            cd      => cd,
            Vs      => Vs
        );

    process
    begin
        wait until reset_n = '1';
        for address in parameters'range loop
            wait until falling_edge(H);
            wr   <= '1';
            n0   <= std_logic_vector(to_unsigned(address, n0'length));
            data <= parameters(address);
        end loop;

        wait until falling_edge(H);
        wr <= '0';
        cd <= '1';

        wait until falling_edge(H);
        cd <= '0';
        wait;
    end process;
end architecture sim;
