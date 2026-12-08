Library IEEE;
Use IEEE.Std_logic_1164.all;
Use IEEE.Numeric_Std.all;

-- Secuenciador de adquisicion: dispara las tres conversiones (V, I1, I2) a un
-- ritmo FIJO y publica las tres muestras juntas con un pulso en DAT_RDY.
--
-- IMPORTANTE: el contador de muestreo es LIBRE (corre siempre, no solo en IDLE).
-- Si contara solo en IDLE, el periodo real seria SAMPLE_CYCLES + tiempo_de_SPI,
-- y Phase_Delay (calibrado en numero de muestras) quedaria desfasado decenas de
-- grados.

Entity Acquisition_Sequencer is
    Generic(
        -- Periodo de muestreo en ciclos de CLK.
        -- 50 MHz / 9921 = 5039.8 Hz  ->  84.00 muestras por ciclo de red @60 Hz,
        -- lo que hace exactos DELAY_120=28 (120 grados) y DELAY_240=56 (240 grados).
        SAMPLE_CYCLES  : integer := 9921;
        -- Watchdog: ciclos maximos esperando SPI_EOC antes de abortar la trama.
        -- Una conversion completa son ~1000 ciclos, asi que 5000 da margen de sobra.
        TIMEOUT_CYCLES : integer := 5000
    );
    Port(
        CLK     : in std_logic;
        RST     : in std_logic;
        SPI_EOC : in std_logic;
        SPI_DAT : in std_logic_vector(11 downto 0);
        SPI_STR : out std_logic;
        SPI_CH  : out std_logic_vector(1 downto 0);
        V_OUT   : out std_logic_vector(11 downto 0);
        I1_OUT  : out std_logic_vector(11 downto 0);
        I2_OUT  : out std_logic_vector(11 downto 0);
        DAT_RDY : out std_logic
    );
End Entity Acquisition_Sequencer;

Architecture Behavioral of Acquisition_Sequencer is
    type state_type is (IDLE, REQ_V, WAIT_V, REQ_I1, WAIT_I1, REQ_I2, WAIT_I2, SYNC_OUT);
    signal state : state_type := IDLE;

    signal timer   : integer range 0 to SAMPLE_CYCLES - 1 := 0;
    signal tick    : std_logic := '0';
    signal wdt     : integer range 0 to TIMEOUT_CYCLES := 0;

    signal v_temp  : std_logic_vector(11 downto 0) := (others => '0');
    signal i1_temp : std_logic_vector(11 downto 0) := (others => '0');
    signal i2_temp : std_logic_vector(11 downto 0) := (others => '0');
Begin
    process(CLK, RST)
    begin
        if RST = '1' then
            state <= IDLE;
            timer <= 0;
            tick <= '0';
            wdt <= 0;
            SPI_STR <= '0';
            SPI_CH <= "00";
            V_OUT <= (others => '0');
            I1_OUT <= (others => '0');
            I2_OUT <= (others => '0');
            DAT_RDY <= '0';
            v_temp <= (others => '0');
            i1_temp <= (others => '0');
            i2_temp <= (others => '0');
        elsif rising_edge(CLK) then
            -- Base de tiempo libre: garantiza Ts = SAMPLE_CYCLES exactos.
            if timer = SAMPLE_CYCLES - 1 then
                timer <= 0;
                tick  <= '1';
            else
                timer <= timer + 1;
                tick  <= '0';
            end if;

            case state is
                when IDLE =>
                    DAT_RDY <= '0';
                    SPI_STR <= '0';
                    wdt <= 0;
                    if tick = '1' then
                        state <= REQ_V;
                    end if;

                when REQ_V =>
                    SPI_CH <= "10";
                    SPI_STR <= '1';
                    wdt <= 0;
                    state <= WAIT_V;

                when WAIT_V =>
                    SPI_STR <= '0';
                    if SPI_EOC = '1' then
                        v_temp <= SPI_DAT;
                        state <= REQ_I1;
                    elsif wdt = TIMEOUT_CYCLES then
                        state <= IDLE;          -- ADC sin responder: descarta la trama
                    else
                        wdt <= wdt + 1;
                    end if;

                when REQ_I1 =>
                    SPI_CH <= "00";
                    SPI_STR <= '1';
                    wdt <= 0;
                    state <= WAIT_I1;

                when WAIT_I1 =>
                    SPI_STR <= '0';
                    if SPI_EOC = '1' then
                        i1_temp <= SPI_DAT;
                        state <= REQ_I2;
                    elsif wdt = TIMEOUT_CYCLES then
                        state <= IDLE;
                    else
                        wdt <= wdt + 1;
                    end if;

                when REQ_I2 =>
                    SPI_CH <= "01";
                    SPI_STR <= '1';
                    wdt <= 0;
                    state <= WAIT_I2;

                when WAIT_I2 =>
                    SPI_STR <= '0';
                    if SPI_EOC = '1' then
                        i2_temp <= SPI_DAT;
                        state <= SYNC_OUT;
                    elsif wdt = TIMEOUT_CYCLES then
                        state <= IDLE;
                    else
                        wdt <= wdt + 1;
                    end if;

                when SYNC_OUT =>
                    V_OUT <= v_temp;
                    I1_OUT <= i1_temp;
                    I2_OUT <= i2_temp;
                    DAT_RDY <= '1';
                    state <= IDLE;
            end case;
        end if;
    end process;
End Architecture Behavioral;
