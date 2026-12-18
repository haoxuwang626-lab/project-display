library ieee;
use ieee.std_logic_1164.all;

entity Avalon is
    port (
        Csi_clk        : in  std_logic;
        reset_n        : in  std_logic;
        avs_chipselect : in  std_logic;
        avs_write      : in  std_logic;
        avs_address    : in  std_logic_vector(4 downto 0);
        avs_writedata  : in  std_logic_vector(7 downto 0);
        coe_Vs         : out std_logic_vector(9 downto 0)
    );
end entity Avalon;

architecture structural of Avalon is
    signal wr   : std_logic;
    signal cd   : std_logic;
    signal n0   : std_logic_vector(3 downto 0);
    signal data : std_logic_vector(7 downto 0);
begin
    process (Csi_clk, reset_n)
    begin
        if reset_n = '0' then
            wr   <= '0';
            cd   <= '0';
            n0   <= (others => '0');
            data <= (others => '0');
        elsif rising_edge(Csi_clk) then
            wr <= '0';
            cd <= '0';

            if avs_chipselect = '1' and avs_write = '1' then
                if avs_address(4) = '0' then
                    wr   <= '1';
                    n0   <= avs_address(3 downto 0);
                    data <= avs_writedata;
                elsif avs_address = "10000" then
                    cd <= '1';
                end if;
            end if;
        end if;
    end process;

    uut : entity work.processeur_fpga
        port map (
            H       => Csi_clk,
            reset_n => reset_n,
            wr      => wr,
            n0      => n0,
            data    => data,
            cd      => cd,
            Vs      => coe_Vs
        );
end architecture structural;
