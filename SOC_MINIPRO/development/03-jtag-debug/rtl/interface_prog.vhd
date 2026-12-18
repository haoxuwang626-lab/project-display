library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

entity interface_prog is
    port (
        H        : in  std_logic;
        wr       : in  std_logic;
        n0       : in  std_logic_vector(3 downto 0);
        data     : in  std_logic_vector(7 downto 0);
        cd       : in  std_logic;
        etat_bas : in  std_logic;
        VB       : out std_logic_vector(9 downto 0);
        VH       : out std_logic_vector(9 downto 0);
        TB       : out std_logic_vector(13 downto 0);
        TM       : out std_logic_vector(13 downto 0);
        TH       : out std_logic_vector(13 downto 0);
        TD       : out std_logic_vector(13 downto 0);
        INCM     : out std_logic_vector(23 downto 0);
        INCD     : out std_logic_vector(23 downto 0)
    );
end entity interface_prog;

architecture rtl of interface_prog is
    type bank is array (0 to 15) of std_logic_vector(7 downto 0);

    signal reg2 : bank := (others => x"00");
    signal reg3    : bank := (others => x"00");
begin
    process (H)
        variable reg1 : bank := (others => x"00");
    begin
        if rising_edge(H) then
            if wr = '1' then
                reg1(to_integer(unsigned(n0))) := data;
            end if;

            if etat_bas = '1' then
                reg3 <= reg2;
            end if;

            if cd = '1' then
                reg2 <= reg1;
            end if;

        end if;
    end process;

    VB   <= reg3(2) & reg3(1)(7 downto 6);
    VH   <= reg3(10) & reg3(9)(7 downto 6);
    TB   <= reg3(1)(5 downto 0) & reg3(0);
    TM   <= reg3(4)(5 downto 0) & reg3(3);
    TH   <= reg3(9)(5 downto 0) & reg3(8);
    TD   <= reg3(12)(5 downto 0) & reg3(11);
    INCM <= reg3(7) & reg3(6) & reg3(5);
    INCD <= reg3(15) & reg3(14) & reg3(13);
end architecture rtl;
