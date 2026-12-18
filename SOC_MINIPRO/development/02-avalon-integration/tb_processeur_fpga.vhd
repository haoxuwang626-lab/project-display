library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

entity tb_processeur_fpga is
end entity tb_processeur_fpga;

architecture sim of tb_processeur_fpga is
    type bank is array (0 to 15) of std_logic_vector(7 downto 0);

    -- VB = -10, VH = 10, TB/TH = 4, TM/TD = 8.
    -- INCM and INCD are both 2.5 in the core's fixed-point format.
    constant parameters : bank := (
        x"04", x"80", x"FD", x"08", x"00", x"00", x"A0", x"00",
        x"04", x"80", x"02", x"08", x"00", x"00", x"A0", x"00"
    );
    constant zero_level : std_logic_vector(9 downto 0) := (others => '0');
    constant low_level  : std_logic_vector(9 downto 0) := std_logic_vector(to_signed(-10, 10));
    constant high_level : std_logic_vector(9 downto 0) := std_logic_vector(to_signed(10, 10));

    signal H        : std_logic := '0';
    signal reset_n  : std_logic := '0';
    signal wr       : std_logic := '0';
    signal n0       : std_logic_vector(3 downto 0) := (others => '0');
    signal data     : std_logic_vector(7 downto 0) := (others => '0');
    signal cd       : std_logic := '0';
    signal Vs       : std_logic_vector(9 downto 0);
    signal finished : boolean := false;
begin
    H <= not H after 10 ns when not finished else '0';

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

    check_before_commit : process (Vs)
    begin
        if cd = '0' and now >= 100 ns and now < 6 us then
            assert Vs = zero_level
                report "Vs changed before parameter commit" severity failure;
        end if;
    end process;

    stimulus : process
    begin
        wait for 100 ns;
        reset_n <= '1';

        for address in parameters'range loop
            wait until falling_edge(H);
            n0   <= std_logic_vector(to_unsigned(address, n0'length));
            data <= parameters(address);
            wr   <= '1';
        end loop;

        wait until falling_edge(H);
        wr <= '0';
        wait for 6 us;
        assert Vs = zero_level
            report "Staged parameters reached Vs before cd" severity failure;

        wait until falling_edge(H);
        cd <= '1';
        wait until falling_edge(H);
        cd <= '0';

        wait until Vs = low_level for 10 us;
        assert Vs = low_level
            report "Committed waveform did not reach VB" severity failure;

        wait until Vs = high_level for 20 us;
        assert Vs = high_level
            report "Committed waveform did not reach VH" severity failure;

        wait until Vs = low_level for 20 us;
        assert Vs = low_level
            report "Committed waveform did not return to VB" severity failure;

        report "tb_processeur_fpga passed" severity note;
        finished <= true;
        wait;
    end process;
end architecture sim;
