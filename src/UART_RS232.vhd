Library IEEE;
Use IEEE.Std_logic_1164.all;
Use IEEE.Numeric_Std.all;

Entity UART_RS232 is
    Generic(
        CLKS_PER_BIT : integer := 434 -- Para 115200 baudios a 50MHz
    );
    Port(
        CLK      : in std_logic;
        RST      : in std_logic;
        
        -- Interfaz con Visual Studio
        RX_PIN   : in std_logic;
        TX_PIN   : out std_logic;
        
        -- Datos a Enviar (Tu potencia actual)
        TX_DATA  : in std_logic_vector(7 downto 0);
        TX_START : in std_logic;
        TX_BUSY  : out std_logic;
        
        -- Datos Recibidos (El nuevo limite)
        RX_DATA  : out std_logic_vector(7 downto 0);
        RX_DONE  : out std_logic
    );
End Entity UART_RS232;

Architecture Behavioral of UART_RS232 is
    -- Señales de Transmisión (TX)
    type tx_state_t is (IDLE, START_BIT, DATA_BITS, STOP_BIT);
    signal tx_state : tx_state_t := IDLE;
    signal tx_clk_cnt : integer range 0 to CLKS_PER_BIT-1 := 0;
    signal tx_bit_cnt : integer range 0 to 7 := 0;
    signal tx_buffer  : std_logic_vector(7 downto 0) := (others => '0');

    -- Señales de Recepción (RX)
    type rx_state_t is (IDLE, START_BIT, DATA_BITS, STOP_BIT);
    signal rx_state : rx_state_t := IDLE;
    signal rx_clk_cnt : integer range 0 to CLKS_PER_BIT-1 := 0;
    signal rx_bit_cnt : integer range 0 to 7 := 0;
    signal rx_buffer  : std_logic_vector(7 downto 0) := (others => '0');
Begin

    -- MÁQUINA DE ESTADOS DE TRANSMISIÓN (FPGA -> PC)
    process(CLK, RST)
    begin
        if RST = '1' then
            tx_state <= IDLE;
            TX_PIN <= '1';
            TX_BUSY <= '0';
        elsif rising_edge(CLK) then
            case tx_state is
                when IDLE =>
                    TX_PIN <= '1';
                    tx_clk_cnt <= 0;
                    tx_bit_cnt <= 0;
                    if TX_START = '1' then
                        tx_buffer <= TX_DATA;
                        TX_BUSY <= '1';
                        tx_state <= START_BIT;
                    else
                        TX_BUSY <= '0';
                    end if;
                    
                when START_BIT =>
                    TX_PIN <= '0';
                    if tx_clk_cnt = CLKS_PER_BIT-1 then
                        tx_clk_cnt <= 0;
                        tx_state <= DATA_BITS;
                    else
                        tx_clk_cnt <= tx_clk_cnt + 1;
                    end if;
                    
                when DATA_BITS =>
                    TX_PIN <= tx_buffer(tx_bit_cnt);
                    if tx_clk_cnt = CLKS_PER_BIT-1 then
                        tx_clk_cnt <= 0;
                        if tx_bit_cnt = 7 then
                            tx_state <= STOP_BIT;
                        else
                            tx_bit_cnt <= tx_bit_cnt + 1;
                        end if;
                    else
                        tx_clk_cnt <= tx_clk_cnt + 1;
                    end if;
                    
                when STOP_BIT =>
                    TX_PIN <= '1';
                    if tx_clk_cnt = CLKS_PER_BIT-1 then
                        tx_state <= IDLE;
                    else
                        tx_clk_cnt <= tx_clk_cnt + 1;
                    end if;
            end case;
        end if;
    end process;

    -- MÁQUINA DE ESTADOS DE RECEPCIÓN (PC -> FPGA)
    process(CLK, RST)
    begin
        if RST = '1' then
            rx_state <= IDLE;
            RX_DONE <= '0';
            RX_DATA <= (others => '0');
        elsif rising_edge(CLK) then
            case rx_state is
                when IDLE =>
                    RX_DONE <= '0';
                    rx_clk_cnt <= 0;
                    rx_bit_cnt <= 0;
                    if RX_PIN = '0' then -- Detecta el bit de Start
                        rx_state <= START_BIT;
                    end if;
                    
                when START_BIT =>
                    if rx_clk_cnt = (CLKS_PER_BIT/2)-1 then -- Muestrear al centro del bit
                        if RX_PIN = '0' then
                            rx_clk_cnt <= 0;
                            rx_state <= DATA_BITS;
                        else
                            rx_state <= IDLE; -- Falso inicio (ruido)
                        end if;
                    else
                        rx_clk_cnt <= rx_clk_cnt + 1;
                    end if;
                    
                when DATA_BITS =>
                    if rx_clk_cnt = CLKS_PER_BIT-1 then
                        rx_clk_cnt <= 0;
                        rx_buffer(rx_bit_cnt) <= RX_PIN;
                        if rx_bit_cnt = 7 then
                            rx_state <= STOP_BIT;
                        else
                            rx_bit_cnt <= rx_bit_cnt + 1;
                        end if;
                    else
                        rx_clk_cnt <= rx_clk_cnt + 1;
                    end if;
                    
                when STOP_BIT =>
                    if rx_clk_cnt = CLKS_PER_BIT-1 then
                        RX_DATA <= rx_buffer;
                        RX_DONE <= '1';
                        rx_state <= IDLE;
                    else
                        rx_clk_cnt <= rx_clk_cnt + 1;
                    end if;
            end case;
        end if;
    end process;

End Architecture Behavioral;
