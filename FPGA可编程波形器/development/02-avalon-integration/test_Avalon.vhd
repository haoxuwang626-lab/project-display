library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

entity test_Avalon is
end entity test_Avalon;

architecture sim of test_Avalon is
    type bank is array (0 to 15) of std_logic_vector(7 downto 0);
    -- VB = -10, VH = 10, TB/TH = 4, TM/TD = 8, INCM/INCD = 2.5.
    constant parameters : bank := (
        x"04", x"80", x"FD", x"08", x"00", x"00", x"A0", x"00",
        x"04", x"80", x"02", x"08", x"00", x"00", x"A0", x"00"
    );

    signal Csi_clk        : std_logic := '0';
    signal reset_n        : std_logic := '0';
    signal avs_chipselect : std_logic := '0';
    signal avs_write      : std_logic := '0';
    signal avs_address    : std_logic_vector(4 downto 0) := (others => '0');
    signal avs_writedata  : std_logic_vector(7 downto 0) := (others => '0');
    signal coe_Vs         : std_logic_vector(9 downto 0);
begin
    Csi_clk <= not Csi_clk after 10 ns;
    reset_n <= '1' after 100 ns;

    uut : entity work.Avalon
        port map (
            Csi_clk        => Csi_clk,
            reset_n        => reset_n,
            avs_chipselect => avs_chipselect,
            avs_write      => avs_write,
            avs_address    => avs_address,
            avs_writedata  => avs_writedata,
            coe_Vs         => coe_Vs
        );

    process
    begin
        wait until reset_n = '1';
        for address in parameters'range loop
            wait until falling_edge(Csi_clk);
            avs_chipselect <= '1';
            avs_write      <= '1';
            avs_address    <= std_logic_vector(to_unsigned(address, avs_address'length));
            avs_writedata  <= parameters(address);
        end loop;

        wait until falling_edge(Csi_clk);
        avs_chipselect <= '0';
        avs_write      <= '0';

        wait for 6 us;
        wait until falling_edge(Csi_clk);
        avs_chipselect <= '1';
        avs_write      <= '1';
        avs_address    <= "10000";
        avs_writedata  <= x"00";

        wait until falling_edge(Csi_clk);
        avs_chipselect <= '0';
        avs_write      <= '0';
        wait;
    end process;
end architecture sim;
