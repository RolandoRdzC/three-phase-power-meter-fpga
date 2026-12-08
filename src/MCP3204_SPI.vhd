Library IEEE;
Use IEEE.Std_logic_1164.all;
Use IEEE.Numeric_Std.all;

-- Controlador SPI (modo 0,0) para el ADC MCP3204 de 12 bits.
--
-- Trama del MCP3204 contada desde el primer flanco de subida de SCLK con CS bajo:
--   Flanco  1      : Start bit
--   Flancos 2..5   : SGL/DIFF, D2, D1, D0
--   Flanco  6      : cierre del periodo de sample & hold
--   Flanco  7      : Null bit
--   Flancos 8..19  : B11..B0  <-- los 12 bits del resultado
-- Por eso la transaccion dura 19 ciclos de SCLK y la ventana de captura es
-- bit_cnt = 7..18 (bit_cnt vale N-1 en el flanco de subida numero N).

Entity MCP3204_SPI is
    Generic(
        -- Semiperiodo de SCLK = CLK_DIV+1 ciclos de CLK.
        -- Con CLK=50 MHz: CLK_DIV=24 -> SCLK = 1.00 MHz (seguro para VDD >= 2.7 V).
        -- Si el ADC se alimenta a 5 V se puede usar CLK_DIV=12 -> SCLK = 1.92 MHz,
        -- lo que reduce a la mitad el skew entre canales.
        CLK_DIV  : integer := 24;
        -- Ciclos de CLK que CS permanece en alto entre conversiones.
        -- El datasheet exige t_CSH >= 500 ns; 40 ciclos @50 MHz = 800 ns.
        CS_GUARD : integer := 40
    );
    Port(
        CLK  : in std_logic;
        RST  : in std_logic;
        STR  : in std_logic;
        CH   : in std_logic_vector(1 downto 0);
        MISO : in std_logic;
        MOSI : out std_logic;
        CS   : out std_logic;
        SCLK : out std_logic;
        DOUT : out std_logic_vector(11 downto 0);
        EOC  : out std_logic
    );
End Entity MCP3204_SPI;

Architecture Behavioral of MCP3204_SPI is
    type state_type is (IDLE, TRANSACT, FINISH, CS_HIGH);
    signal state : state_type := IDLE;

    -- Ultimo valor de bit_cnt: flanco de bajada numero 19 cierra la trama.
    constant LAST_BIT : integer := 18;

    signal div_cnt   : integer range 0 to CLK_DIV := 0;
    signal sclk_reg  : std_logic := '0';
    signal bit_cnt   : integer range 0 to 31 := 0;
    signal guard_cnt : integer range 0 to CS_GUARD := 0;

    signal shift_rx : std_logic_vector(11 downto 0) := (others => '0');
    signal cmd_tx   : std_logic_vector(4 downto 0) := (others => '0');

    -- Sincronizador de dos etapas para la entrada asincrona MISO.
    signal miso_meta : std_logic := '0';
    signal miso_sync : std_logic := '0';
Begin

    process(CLK, RST)
    begin
        if RST = '1' then
            state <= IDLE;
            div_cnt <= 0;
            sclk_reg <= '0';
            bit_cnt <= 0;
            guard_cnt <= 0;
            CS <= '1';
            MOSI <= '0';
            SCLK <= '0';
            EOC <= '0';
            DOUT <= (others => '0');
            shift_rx <= (others => '0');
            cmd_tx <= (others => '0');
            miso_meta <= '0';
            miso_sync <= '0';
        elsif rising_edge(CLK) then
            -- El retardo de 2 ciclos (40 ns) es despreciable frente al
            -- semiperiodo de SCLK (>= 500 ns), asi que el dato sigue estable.
            miso_meta <= MISO;
            miso_sync <= miso_meta;

            case state is
                when IDLE =>
                    CS <= '1';
                    SCLK <= '0';
                    MOSI <= '0';
                    EOC <= '0';
                    sclk_reg <= '0';
                    div_cnt <= 0;
                    bit_cnt <= 0;

                    if STR = '1' then
                        cmd_tx <= "110" & CH;   -- Start, SGL/DIFF=1, D2=0, D1, D0
                        MOSI <= '1';            -- Start bit ya presente en DIN
                        CS <= '0';
                        state <= TRANSACT;
                    end if;

                when TRANSACT =>
                    if div_cnt = CLK_DIV then
                        div_cnt <= 0;
                        sclk_reg <= not sclk_reg;
                        SCLK <= not sclk_reg;

                        if sclk_reg = '0' then          -- flanco de SUBIDA de SCLK
                            if bit_cnt >= 7 and bit_cnt <= LAST_BIT then
                                shift_rx <= shift_rx(10 downto 0) & miso_sync;
                            end if;
                        else                            -- flanco de BAJADA de SCLK
                            bit_cnt <= bit_cnt + 1;

                            if bit_cnt = 0 then MOSI <= cmd_tx(3);
                            elsif bit_cnt = 1 then MOSI <= cmd_tx(2);
                            elsif bit_cnt = 2 then MOSI <= cmd_tx(1);
                            elsif bit_cnt = 3 then MOSI <= cmd_tx(0);
                            else MOSI <= '0';
                            end if;

                            if bit_cnt = LAST_BIT then
                                state <= FINISH;
                            end if;
                        end if;
                    else
                        div_cnt <= div_cnt + 1;
                    end if;

                when FINISH =>
                    CS <= '1';
                    SCLK <= '0';
                    MOSI <= '0';
                    DOUT <= shift_rx;
                    guard_cnt <= 0;
                    state <= CS_HIGH;

                -- Mantiene CS en alto el tiempo t_CSH exigido por el ADC ANTES
                -- de avisar con EOC, para que el secuenciador no pueda relanzar
                -- una conversion demasiado pronto.
                when CS_HIGH =>
                    CS <= '1';
                    if guard_cnt = CS_GUARD then
                        EOC <= '1';
                        state <= IDLE;
                    else
                        guard_cnt <= guard_cnt + 1;
                    end if;
            end case;
        end if;
    end process;
End Architecture Behavioral;
