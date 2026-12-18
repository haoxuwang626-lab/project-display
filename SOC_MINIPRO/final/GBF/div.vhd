library ieee;
use ieee.std_logic_1164.all;

entity div is
    port (
        H       : in  std_logic;
        reset_n : in  std_logic;
        HD      : out std_logic
    );
end entity div;

architecture rtl of div is
    signal count       : natural range 0 to 24;
    signal divided_clk : std_logic;
begin
    process (H, reset_n)
    begin
        if reset_n = '0' then
            count       <= 0;
            divided_clk <= '0';
        elsif rising_edge(H) then
            if count = 24 then
                count       <= 0;
                divided_clk <= not divided_clk;
            else
                count <= count + 1;
            end if;
        end if;
    end process;

    HD <= divided_clk;
end architecture rtl;
