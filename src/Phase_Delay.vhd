Library IEEE;
Use IEEE.Std_logic_1164.all;
Use IEEE.Numeric_Std.all;

-- Linea de retardo para reconstruir las fases B y C a partir de la fase A.
-- Con Ts = 9921 ciclos @50 MHz (fs = 5039.8 Hz) hay 84 muestras por ciclo de
-- red a 60 Hz, por lo que 28 muestras = 120 grados y 56 muestras = 240 grados.
--
-- ENA debe pulsarse UN CICLO DESPUES de DAT_RDY (ver dat_rdy_d1 en el top level):
-- en el ciclo de DAT_RDY la salida de DC_Bias_Removal todavia es la muestra
-- anterior.

Entity Phase_Delay is
    Generic(
        DELAY_120 : integer := 28;
        DELAY_240 : integer := 56
    );
    Port(
        CLK     : in std_logic;
        RST     : in std_logic;
        ENA     : in std_logic;
        VA_IN   : in std_logic_vector(11 downto 0);
        VB_OUT  : out std_logic_vector(11 downto 0);
        VC_OUT  : out std_logic_vector(11 downto 0)
    );
End Entity Phase_Delay;

Architecture Behavioral of Phase_Delay is
    type delay_array is array (0 to DELAY_240) of std_logic_vector(11 downto 0);
    signal shift_reg : delay_array := (others => (others => '0'));
Begin
    -- Salidas combinacionales (indice constante = simple cableado). shift_reg(i)
    -- contiene la muestra n-i, asi que el retardo es EXACTAMENTE DELAY_120 /
    -- DELAY_240 muestras. Con un registro de salida serian DELAY+1.
    VB_OUT <= shift_reg(DELAY_120);
    VC_OUT <= shift_reg(DELAY_240);

    process(CLK, RST)
    begin
        if RST = '1' then
            shift_reg <= (others => (others => '0'));
        elsif rising_edge(CLK) then
            if ENA = '1' then
                shift_reg(0) <= VA_IN;

                for i in 0 to DELAY_240 - 1 loop
                    shift_reg(i + 1) <= shift_reg(i);
                end loop;
            end if;
        end if;
    end process;
End Architecture Behavioral;
