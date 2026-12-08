Library IEEE;
Use IEEE.Std_logic_1164.all;
Use IEEE.Numeric_Std.all;

-- ============================================================================
--  Pasa las salidas del MAC (cuentas del ADC) a unidades fisicas
-- ============================================================================
--  V_DV  = sqrt(V_RMS2)  * KV / 2^12      decimas de volt     (1273 = 127.3 V)
--  I1_CA = sqrt(I1_RMS2) * KI / 2^12      centesimas de amper (1185 = 11.85 A)
--  I2_CA = sqrt(I2_RMS2) * KI / 2^12
--  P_W   = P_ACT         * KP / 2^20      watts, con signo
--
--  Los factores salen del diseno de la PowerMeter v3 (ADC de 12 bits con
--  VREF = 3V3A = 3.3 V -> 1241.2 cuentas/V):
--
--    Voltaje: el ZMPT ajustado a 1 V pico en V_RAW con 127 V, divisor 2/3
--             -> 0.4714 V rms en el ADC = 585.1 cuentas. La raiz de la suma de
--             cuadrados >> 12 sale x sqrt(4032/4096) = 0.99216 -> 580.5.
--             kV = 127 / 580.5 = 0.21877 V/cuenta = 2.1877 dV -> KV = 8961.
--    Corriente: SCT-013-000 (2000:1) sobre 68 ohm -> 0.034 V/A = 42.20
--             cuentas/A, x 0.99216 = 41.87. kI = 0.023883 A = 2.3883 cA
--             -> KI = 9782.
--    Potencia: con los dos vatimetros, P_ACT = 3*Vd*Id*cos(phi) en las mismas
--             cuentas que la raiz (el 4032/4096 se cancela), asi que
--             kP = kV * kI = 0.0052249 W/cuenta -> KP = 5479 (/ 2^20).
--
--  Si se cambia la carga de los SCT, el divisor del ZMPT o su ajuste, hay que
--  recalcular KV/KI/KP. La interfaz de la PC permite un ajuste fino encima.
--
--  Tarda ~55 ciclos despues de ENA; RDY marca que las salidas son nuevas.
-- ============================================================================

Entity Measurement_Scaler is
    Generic(
        KV : integer := 8961;       -- decimas de volt por cuenta, x 2^12
        KI : integer := 9782;       -- centesimas de amper por cuenta, x 2^12
        KP : integer := 5479        -- watts por cuenta, x 2^20
    );
    Port(
        CLK     : in std_logic;
        RST     : in std_logic;                         -- activo en ALTO
        ENA     : in std_logic;
        V_RMS2  : in std_logic_vector(31 downto 0);
        I1_RMS2 : in std_logic_vector(31 downto 0);
        I2_RMS2 : in std_logic_vector(31 downto 0);
        P_ACT   : in std_logic_vector(31 downto 0);     -- con signo
        V_DV    : out std_logic_vector(15 downto 0);
        I1_CA   : out std_logic_vector(15 downto 0);
        I2_CA   : out std_logic_vector(15 downto 0);
        P_W     : out std_logic_vector(31 downto 0);    -- con signo
        RDY     : out std_logic
    );
End Entity Measurement_Scaler;

Architecture Behavioral of Measurement_Scaler is
    type state_t is (IDLE, SQ_LOAD, SQ_STEP, SQ_STORE, MUL_P, DONE);
    signal state : state_t := IDLE;

    -- copia de las entradas: el MAC puede cambiarlas mientras se calcula
    signal v2, i1_2, i2_2 : unsigned(31 downto 0) := (others => '0');
    signal p_in : signed(31 downto 0) := (others => '0');

    -- raiz cuadrada entera (16 iteraciones, restas restauradoras)
    signal sq_val  : unsigned(31 downto 0) := (others => '0');
    signal sq_rem  : unsigned(33 downto 0) := (others => '0');
    signal sq_root : unsigned(15 downto 0) := (others => '0');
    signal sq_cnt  : integer range 0 to 15 := 0;
    signal sq_sel  : integer range 0 to 2  := 0;

    -- raiz * K + redondeo, >> 12. 16 x 14 bits = 30 bits.
    function scale12(root : unsigned(15 downto 0); k : integer) return std_logic_vector is
        variable prod : unsigned(31 downto 0);
    begin
        prod := resize(root * to_unsigned(k, 16), 32) + 2048;
        return std_logic_vector(prod(27 downto 12));
    end function;
Begin
    process(CLK, RST)
        variable r    : unsigned(33 downto 0);
        variable x    : unsigned(31 downto 0);
        variable q    : unsigned(15 downto 0);
        variable t    : unsigned(33 downto 0);
        variable prod : signed(47 downto 0);
    begin
        if RST = '1' then
            state <= IDLE;
            V_DV <= (others => '0');
            I1_CA <= (others => '0');
            I2_CA <= (others => '0');
            P_W <= (others => '0');
            RDY <= '0';
            sq_cnt <= 0;
            sq_sel <= 0;
        elsif rising_edge(CLK) then
            RDY <= '0';
            case state is
                when IDLE =>
                    if ENA = '1' then
                        v2   <= unsigned(V_RMS2);
                        i1_2 <= unsigned(I1_RMS2);
                        i2_2 <= unsigned(I2_RMS2);
                        p_in <= signed(P_ACT);
                        sq_sel <= 0;
                        state <= SQ_LOAD;
                    end if;

                when SQ_LOAD =>
                    if sq_sel = 0 then
                        sq_val <= v2;
                    elsif sq_sel = 1 then
                        sq_val <= i1_2;
                    else
                        sq_val <= i2_2;
                    end if;
                    sq_rem  <= (others => '0');
                    sq_root <= (others => '0');
                    sq_cnt  <= 0;
                    state <= SQ_STEP;

                -- Una iteracion: baja dos bits, compara contra 4*root+1.
                when SQ_STEP =>
                    r := sq_rem;
                    x := sq_val;
                    q := sq_root;
                    r := r(31 downto 0) & x(31 downto 30);
                    x := x(29 downto 0) & "00";
                    t := resize(q & "01", 34);
                    q := q(14 downto 0) & '0';
                    if r >= t then
                        r := r - t;
                        q(0) := '1';
                    end if;
                    sq_rem  <= r;
                    sq_val  <= x;
                    sq_root <= q;
                    if sq_cnt = 15 then
                        state <= SQ_STORE;
                    else
                        sq_cnt <= sq_cnt + 1;
                    end if;

                when SQ_STORE =>
                    if sq_sel = 0 then
                        V_DV <= scale12(sq_root, KV);
                        sq_sel <= 1;
                        state <= SQ_LOAD;
                    elsif sq_sel = 1 then
                        I1_CA <= scale12(sq_root, KI);
                        sq_sel <= 2;
                        state <= SQ_LOAD;
                    else
                        I2_CA <= scale12(sq_root, KI);
                        state <= MUL_P;
                    end if;

                -- P * KP + 2^19, >> 20 (desplazamiento aritmetico: conserva el signo)
                when MUL_P =>
                    prod := resize(p_in * to_signed(KP, 16), 48) + to_signed(524288, 48);
                    P_W <= std_logic_vector(resize(shift_right(prod, 20), 32));
                    state <= DONE;

                when DONE =>
                    RDY <= '1';
                    state <= IDLE;
            end case;
        end if;
    end process;
End Architecture Behavioral;
