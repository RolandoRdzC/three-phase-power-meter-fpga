Library IEEE;
Use IEEE.Std_logic_1164.all;
Use IEEE.Numeric_Std.all;

-- ============================================================================
--  Trama de telemetria hacia la PC (una por cada ventana del MAC, ~0.8 s)
-- ============================================================================
--  24 bytes, todos los numeros en big-endian:
--
--    0      0xAA            cabecera
--    1      0x56            cabecera (version 2: unidades fisicas)
--    2..5   P_W             watts, con signo
--    6..9   V_DV            decimas de volt
--    10..13 I1_CA           centesimas de amper
--    14..17 I2_CA
--    18..21 P_LIMIT         watts, sin signo
--    22     STATUS          bit0 falla, bit1 rele, bit2 LED_G, bit3 LED_Y, bit4 LED_R
--    23     CHECKSUM        suma de los bytes 2..22, modulo 256
--
--  Los valores se congelan en el ciclo de START, asi que la trama siempre es
--  coherente aunque el MAC o el supervisor cambien mientras se envia.
-- ============================================================================

Entity Telemetry_TX is
    Port(
        CLK      : in std_logic;
        RST      : in std_logic;                        -- activo en ALTO
        START    : in std_logic;
        P_W      : in std_logic_vector(31 downto 0);
        V_DV     : in std_logic_vector(15 downto 0);
        I1_CA    : in std_logic_vector(15 downto 0);
        I2_CA    : in std_logic_vector(15 downto 0);
        P_LIMIT  : in std_logic_vector(31 downto 0);
        STATUS   : in std_logic_vector(7 downto 0);
        TX_BUSY  : in std_logic;
        TX_DATA  : out std_logic_vector(7 downto 0);
        TX_START : out std_logic
    );
End Entity Telemetry_TX;

Architecture Behavioral of Telemetry_TX is
    constant LAST : integer := 23;                       -- indice del checksum

    type frame_t is array (0 to LAST - 1) of std_logic_vector(7 downto 0);
    signal frame : frame_t := (others => (others => '0'));

    type state_t is (IDLE, SEND, WAIT_ACK, WAIT_DONE);
    signal state : state_t := IDLE;
    signal idx   : integer range 0 to LAST := 0;
    signal sum   : unsigned(7 downto 0) := (others => '0');
Begin
    process(CLK, RST)
    begin
        if RST = '1' then
            state <= IDLE;
            idx <= 0;
            sum <= (others => '0');
            TX_DATA <= (others => '0');
            TX_START <= '0';
        elsif rising_edge(CLK) then
            case state is
                when IDLE =>
                    TX_START <= '0';
                    if START = '1' then
                        frame(0) <= x"AA";
                        frame(1) <= x"56";
                        for k in 0 to 3 loop
                            frame(2 + k)  <= P_W(31 - 8*k downto 24 - 8*k);
                            frame(18 + k) <= P_LIMIT(31 - 8*k downto 24 - 8*k);
                        end loop;
                        for k in 0 to 1 loop
                            frame(6 + k)  <= x"00";
                            frame(8 + k)  <= V_DV(15 - 8*k downto 8 - 8*k);
                            frame(10 + k) <= x"00";
                            frame(12 + k) <= I1_CA(15 - 8*k downto 8 - 8*k);
                            frame(14 + k) <= x"00";
                            frame(16 + k) <= I2_CA(15 - 8*k downto 8 - 8*k);
                        end loop;
                        frame(22) <= STATUS;
                        idx <= 0;
                        sum <= (others => '0');
                        state <= SEND;
                    end if;

                when SEND =>
                    if idx = LAST then
                        TX_DATA <= std_logic_vector(sum);
                    else
                        TX_DATA <= frame(idx);
                        if idx >= 2 then
                            sum <= sum + unsigned(frame(idx));
                        end if;
                    end if;
                    TX_START <= '1';
                    state <= WAIT_ACK;

                -- La UART ve TX_START en este flanco y sube TX_BUSY.
                when WAIT_ACK =>
                    TX_START <= '0';
                    state <= WAIT_DONE;

                when WAIT_DONE =>
                    if TX_BUSY = '0' then
                        if idx = LAST then
                            state <= IDLE;
                        else
                            idx <= idx + 1;
                            state <= SEND;
                        end if;
                    end if;
            end case;
        end if;
    end process;
End Architecture Behavioral;
