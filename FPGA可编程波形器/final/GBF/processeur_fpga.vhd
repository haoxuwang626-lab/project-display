library ieee;
use ieee.std_logic_1164.all;

entity processeur_fpga is
    port (
        H       : in  std_logic;
        reset_n : in  std_logic;
        wr      : in  std_logic;
        n0      : in  std_logic_vector(3 downto 0);
        data    : in  std_logic_vector(7 downto 0);
        cd      : in  std_logic;
        Vs      : out std_logic_vector(9 downto 0)
    );
end entity processeur_fpga;

architecture structural of processeur_fpga is
    signal HD       : std_logic;
    signal etat_bas : std_logic;
    signal VB       : std_logic_vector(9 downto 0);
    signal VH       : std_logic_vector(9 downto 0);
    signal TB       : std_logic_vector(13 downto 0);
    signal TM       : std_logic_vector(13 downto 0);
    signal TH       : std_logic_vector(13 downto 0);
    signal TD       : std_logic_vector(13 downto 0);
    signal INCM     : std_logic_vector(23 downto 0);
    signal INCD     : std_logic_vector(23 downto 0);
begin
    u_div : entity work.div
        port map (
            H       => H,
            reset_n => reset_n,
            HD      => HD
        );

    u_interface_prog : entity work.interface_prog
        port map (
            H        => H,
            wr       => wr,
            n0       => n0,
            data     => data,
            cd       => cd,
            etat_bas => etat_bas,
            VB => VB,
            VH => VH,
            TB => TB,
            TM => TM,
            TH => TH,
            TD => TD,
            INCM => INCM,
            INCD => INCD
        );

    u_gene_signal : entity work.Gene_signal
        port map (
            HD => HD,
            VB => VB,
            VH => VH,
            TB => TB,
            TM => TM,
            TH => TH,
            TD => TD,
            INCM => INCM,
            INCD => INCD,
            Vs       => Vs,
            etat_bas => etat_bas
        );
end architecture structural;
