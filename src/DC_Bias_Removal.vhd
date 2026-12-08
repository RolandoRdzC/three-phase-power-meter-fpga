Library IEEE;
Use IEEE.Std_logic_1164.all;
Use IEEE.Numeric_Std.all;

-- Elimina la componente de continua de un canal del ADC.
--
-- En vez de restar la constante 2048 (que asume un divisor de bias y un Vref
-- perfectos), estima el nivel DC con un integrador con fuga:
--
--     acc(n) = acc(n-1) + x(n) - acc(n-1)/2^K      ->   acc converge a x_dc * 2^K
--     dc     = acc / 2^K
--
-- Es un pasa-altos de un polo con fc = fs / (2*pi*2^K).
-- Con fs = 5039.8 Hz y K = 12:  fc = 0.20 Hz  (tau = 0.81 s), muy por debajo de
-- 50/60 Hz, asi que no toca la fundamental pero sigue cualquier deriva lenta
-- del offset. Cualquier DC residual se elevaria al cuadrado en V_RMS2/I_RMS2,
-- de ahi que convenga cancelarlo de verdad.
--
-- La salida se satura a 12 bits en complemento a dos [-2048, 2047] para que un
-- transitorio no produzca un wraparound (que cambiaria el signo de la muestra).

Entity DC_Bias_Removal is
    Generic(
        K : integer := 12               -- log2 de la constante de tiempo, en muestras
    );
    Port(
        CLK     : in std_logic;
        RST     : in std_logic;
        ENA     : in std_logic;
        RAW_IN  : in std_logic_vector(11 downto 0);
        AC_OUT  : out std_logic_vector(11 downto 0)
    );
End Entity DC_Bias_Removal;

Architecture Behavioral of DC_Bias_Removal is
    constant ACC_W    : integer := 12 + K + 1;                       -- 25 bits
    constant ACC_INIT : unsigned(ACC_W - 1 downto 0) :=
                        to_unsigned(2048 * (2 ** K), ACC_W);         -- arranca centrado

    signal acc    : unsigned(ACC_W - 1 downto 0) := ACC_INIT;
    signal dc_est : unsigned(11 downto 0);
Begin
    dc_est <= resize(shift_right(acc, K), 12);

    process(CLK, RST)
        variable diff : signed(12 downto 0);
    begin
        if RST = '1' then
            acc <= ACC_INIT;
            AC_OUT <= (others => '0');
        elsif rising_edge(CLK) then
            if ENA = '1' then
                diff := signed('0' & RAW_IN) - signed('0' & std_logic_vector(dc_est));

                if diff > 2047 then
                    AC_OUT <= "011111111111";
                elsif diff < -2048 then
                    AC_OUT <= "100000000000";
                else
                    AC_OUT <= std_logic_vector(resize(diff, 12));
                end if;

                acc <= acc + resize(unsigned(RAW_IN), ACC_W) - shift_right(acc, K);
            end if;
        end if;
    end process;
End Architecture Behavioral;
