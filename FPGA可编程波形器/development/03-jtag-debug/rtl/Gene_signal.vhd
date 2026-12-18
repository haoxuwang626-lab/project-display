library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

entity Gene_signal is
    port (
        HD       : in  std_logic;
        VB       : in  std_logic_vector(9 downto 0);
        VH       : in  std_logic_vector(9 downto 0);
        TB       : in  std_logic_vector(13 downto 0);
        TM       : in  std_logic_vector(13 downto 0);
        TH       : in  std_logic_vector(13 downto 0);
        TD       : in  std_logic_vector(13 downto 0);
        INCM     : in  std_logic_vector(23 downto 0);
        INCD     : in  std_logic_vector(23 downto 0);
        Vs       : out std_logic_vector(9 downto 0);
        etat_bas : out std_logic := '0'
    );
end entity Gene_signal;


architecture rtl of Gene_signal is
    type etat_type is (init, low, rise, high, fall);
    signal etat : etat_type := init;
    signal t : unsigned(13 downto 0) := (others => '0');

    -- The wider version used 39 bits. Here we use 30 bits.
    signal V : signed(29 downto 0) := (others => '0');

begin
    process (HD)
        variable next_etat : etat_type;
        variable duration : unsigned(13 downto 0);
    begin
        if rising_edge(HD) then
            next_etat := etat;
            etat_bas <= '0';

            case etat is
                when init | low => duration := unsigned(TB);
                when rise       => duration := unsigned(TM);
                when high       => duration := unsigned(TH);
                when fall       => duration := unsigned(TD);
            end case;

            if etat = init or t + 1 >= duration then
                t <= (others => '0');
                case etat is
                    when init | fall =>
                        next_etat := low;
                        if etat = fall then
                            etat_bas <= '1';
                        end if;
                    when low =>
                        next_etat := rise;
                    when rise =>
                        next_etat := high;
                    when high =>
                        next_etat := fall;
                end case;
            else
                t <= t + 1;
            end if;

            case next_etat is
                when init | low =>
                    V <= shift_left(resize(signed(VB), V'length), 14);
                when rise =>
                    V <= V + signed(resize(unsigned(INCM), V'length));
                when high =>
                    V <= shift_left(resize(signed(VH), V'length), 14);
                when fall =>
                    V <= V - signed(resize(unsigned(INCD), V'length));
            end case;

            etat <= next_etat;
        end if;
    end process;

    Vs <= std_logic_vector(V(23 downto 14));

end architecture rtl;
