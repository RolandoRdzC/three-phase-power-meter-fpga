Library IEEE;
Use IEEE.Std_logic_1164.all;
Use IEEE.Numeric_Std.all;

-- Motor DSP: acumula sobre una ventana los cuadrados de tension y de las DOS
-- corrientes, y la potencia activa por el metodo de los dos vatimetros.
--
--   V_RMS2  = suma de VA^2
--   I1_RMS2 = suma de I1^2          <- corriente del canal CH0
--   I2_RMS2 = suma de I2^2          <- corriente del canal CH1
--   P_ACT   = suma de (VA-VB)*I1 + (VC-VB)*I2      CON SIGNO
--
-- Cuidado con los nombres: en los estados, "SQ" es "al cuadrado". I1SQ es
-- I1 al cuadrado, no la corriente 1 del canal 2.
--
-- Dos formas de conectar el ZMPT (generic V_LINEA):
--
--   V_LINEA = false: ZMPT entre fase A y neutro. VA es V_AN y Phase_Delay
--     reconstruye VB y VC: P = (VA-VB)*I1 + (VC-VB)*I2.
--   V_LINEA = true:  ZMPT entre fase A y fase B. VA ya ES V_AB y en VB llega
--     V_AB retrasada 120 grados, que en secuencia ABC es V_BC. Como
--     V_CB = -V_BC:  P = V_AB*I1 - V_AB(-120)*I2. VC no se usa.
--     I1 va en la fase A (una de las dos del ZMPT) e I2 en la C (la que NO
--     esta en el ZMPT). Con la secuencia invertida (ACB) P sale ~0: se
--     corrige pasando el segundo cable del ZMPT y el SCT2 de fase entre si.

Entity Power_MAC_Engine is
    Generic(
        V_LINEA : boolean := false   -- true: ZMPT fase-fase (V_AB)
    );
    Port(
        CLK      : in std_logic;
        RST      : in std_logic;
        ENA      : in std_logic;
        VA       : in std_logic_vector(11 downto 0);
        VB       : in std_logic_vector(11 downto 0);
        VC       : in std_logic_vector(11 downto 0);
        I1       : in std_logic_vector(11 downto 0);
        I2       : in std_logic_vector(11 downto 0);
        P_ACT    : out std_logic_vector(31 downto 0);
        V_RMS2   : out std_logic_vector(31 downto 0);
        I1_RMS2  : out std_logic_vector(31 downto 0);
        I2_RMS2  : out std_logic_vector(31 downto 0);
        CALC_RDY : out std_logic
    );
End Entity Power_MAC_Engine;

Architecture Behavioral of Power_MAC_Engine is
    -- Ventana de integracion. Con fs = 5039.8 Hz hay 84 muestras por ciclo de
    -- red a 60 Hz, asi que 4032 = 84 * 48 son EXACTAMENTE 48 ciclos completos
    -- (0.8 s). Una ventana que no sea un numero entero de ciclos deja rizado en
    -- las lecturas RMS.
    constant WINDOW_SAMPLES : integer := 4032;

    -- Escalado de salida: division barata por 2^12.
    constant OUT_SHIFT : integer := 12;

    type state_type is (IDLE,
                        S_V2,   S_V2_ACC,
                        S_I1SQ, S_I1SQ_ACC,
                        S_I2SQ, S_I2SQ_ACC,
                        S_P1,   S_P1_ACC,
                        S_P2,   S_P2_ACC,
                        S_CHECK, S_LATCH, S_DONE);
    signal state : state_type := IDLE;

    signal va_s  : signed(11 downto 0);
    signal vb_s  : signed(11 downto 0);
    signal vc_s  : signed(11 downto 0);
    signal i1_s  : signed(11 downto 0);
    signal i2_s  : signed(11 downto 0);

    signal vab_s : signed(12 downto 0);
    signal vcb_s : signed(12 downto 0);

    signal opA : signed(12 downto 0) := (others => '0');
    signal opB : signed(12 downto 0) := (others => '0');

    signal accu_v  : signed(47 downto 0) := (others => '0');
    signal accu_i1 : signed(47 downto 0) := (others => '0');
    signal accu_i2 : signed(47 downto 0) := (others => '0');
    signal accu_p  : signed(47 downto 0) := (others => '0');

    signal sample_cnt : integer range 0 to WINDOW_SAMPLES - 1 := 0;
Begin

    va_s <= signed(VA);
    vb_s <= signed(VB);
    vc_s <= signed(VC);
    i1_s <= signed(I1);
    i2_s <= signed(I2);

    G_FN : if not V_LINEA generate
        vab_s <= resize(va_s, 13) - resize(vb_s, 13);
        vcb_s <= resize(vc_s, 13) - resize(vb_s, 13);
    end generate;
    -- resize antes de negar: -(-2048) necesita 13 bits.
    G_FF : if V_LINEA generate
        vab_s <= resize(va_s, 13);
        vcb_s <= 0 - resize(vb_s, 13);
    end generate;

    process(CLK, RST)
    begin
        if RST = '1' then
            state <= IDLE;
            accu_v <= (others => '0');
            accu_i1 <= (others => '0');
            accu_i2 <= (others => '0');
            accu_p <= (others => '0');
            opA <= (others => '0');
            opB <= (others => '0');
            sample_cnt <= 0;
            P_ACT <= (others => '0');
            V_RMS2 <= (others => '0');
            I1_RMS2 <= (others => '0');
            I2_RMS2 <= (others => '0');
            CALC_RDY <= '0';
        elsif rising_edge(CLK) then
            case state is
                when IDLE =>
                    CALC_RDY <= '0';
                    if ENA = '1' then
                        state <= S_V2;
                    end if;

                when S_V2 =>
                    opA <= resize(va_s, 13);
                    opB <= resize(va_s, 13);
                    state <= S_V2_ACC;

                when S_V2_ACC =>
                    accu_v <= accu_v + (opA * opB);
                    state <= S_I1SQ;

                -- I1 al cuadrado (canal CH0 del ADC)
                when S_I1SQ =>
                    opA <= resize(i1_s, 13);
                    opB <= resize(i1_s, 13);
                    state <= S_I1SQ_ACC;

                when S_I1SQ_ACC =>
                    accu_i1 <= accu_i1 + (opA * opB);
                    state <= S_I2SQ;

                -- I2 al cuadrado (canal CH1 del ADC)
                when S_I2SQ =>
                    opA <= resize(i2_s, 13);
                    opB <= resize(i2_s, 13);
                    state <= S_I2SQ_ACC;

                when S_I2SQ_ACC =>
                    accu_i2 <= accu_i2 + (opA * opB);
                    state <= S_P1;

                when S_P1 =>
                    opA <= vab_s;
                    opB <= resize(i1_s, 13);
                    state <= S_P1_ACC;

                when S_P1_ACC =>
                    accu_p <= accu_p + (opA * opB);
                    state <= S_P2;

                when S_P2 =>
                    opA <= vcb_s;
                    opB <= resize(i2_s, 13);
                    state <= S_P2_ACC;

                when S_P2_ACC =>
                    accu_p <= accu_p + (opA * opB);
                    state <= S_CHECK;

                when S_CHECK =>
                    if sample_cnt = WINDOW_SAMPLES - 1 then
                        state <= S_LATCH;
                    else
                        sample_cnt <= sample_cnt + 1;
                        state <= IDLE;
                    end if;

                when S_LATCH =>
                    -- shift_right sobre signed es aritmetico: conserva el signo
                    -- de accu_p (la potencia activa puede ser negativa).
                    V_RMS2  <= std_logic_vector(resize(shift_right(accu_v,  OUT_SHIFT), 32));
                    I1_RMS2 <= std_logic_vector(resize(shift_right(accu_i1, OUT_SHIFT), 32));
                    I2_RMS2 <= std_logic_vector(resize(shift_right(accu_i2, OUT_SHIFT), 32));
                    P_ACT   <= std_logic_vector(resize(shift_right(accu_p,  OUT_SHIFT), 32));

                    accu_v <= (others => '0');
                    accu_i1 <= (others => '0');
                    accu_i2 <= (others => '0');
                    accu_p <= (others => '0');
                    sample_cnt <= 0;

                    CALC_RDY <= '1';
                    state <= S_DONE;

                when S_DONE =>
                    CALC_RDY <= '0';
                    state <= IDLE;
            end case;
        end if;
    end process;

End Architecture Behavioral;
