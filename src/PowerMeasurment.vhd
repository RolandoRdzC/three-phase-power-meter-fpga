Library IEEE;
Use IEEE.Std_logic_1164.all;
Use IEEE.Numeric_Std.all;

entity powermeasurment is
  port (
    CLK         : in std_logic;
        RST         : in std_logic;
        FAULT_RESET : in std_logic;
        
        MISO        : in std_logic;
        MOSI        : out std_logic;
        CS          : out std_logic;
        SCLK        : out std_logic;
        
        LCD_RS      : out std_logic;
        LCD_RW      : out std_logic;
        LCD_EN      : out std_logic;
        LCD_DATA    : out std_logic_vector(7 downto 0);
        
        RX_PIN      : in std_logic;
        TX_PIN      : out std_logic;
        
        RELAY       : out std_logic;
        LED_G       : out std_logic;
        LED_Y       : out std_logic;
        LED_R       : out std_logic
  );
end entity powermeasurment;

architecture behavioral of powermeasurment is

component MCP3204_SPI is
        Generic( CLK_DIV : integer := 24; CS_GUARD : integer := 40 );
        Port(
            CLK : in std_logic; RST : in std_logic; STR : in std_logic;
            CH : in std_logic_vector(1 downto 0); MISO : in std_logic;
            MOSI : out std_logic; CS : out std_logic; SCLK : out std_logic;
            DOUT : out std_logic_vector(11 downto 0); EOC : out std_logic
        );
    end component;

    component Acquisition_Sequencer is
        Generic( SAMPLE_CYCLES : integer := 9921; TIMEOUT_CYCLES : integer := 5000 );
        Port(
            CLK : in std_logic; RST : in std_logic; SPI_EOC : in std_logic;
            SPI_DAT : in std_logic_vector(11 downto 0); SPI_STR : out std_logic;
            SPI_CH : out std_logic_vector(1 downto 0); V_OUT : out std_logic_vector(11 downto 0);
            I1_OUT : out std_logic_vector(11 downto 0); I2_OUT : out std_logic_vector(11 downto 0);
            DAT_RDY : out std_logic
        );
    end component;

    component DC_Bias_Removal is
        Generic( K : integer := 12 );
        Port( CLK : in std_logic; RST : in std_logic; ENA : in std_logic; RAW_IN : in std_logic_vector(11 downto 0); AC_OUT : out std_logic_vector(11 downto 0) );
    end component;

    component Phase_Delay is
        Generic( DELAY_120 : integer := 28; DELAY_240 : integer := 56 );
        Port( CLK : in std_logic; RST : in std_logic; ENA : in std_logic; VA_IN : in std_logic_vector(11 downto 0); VB_OUT : out std_logic_vector(11 downto 0); VC_OUT : out std_logic_vector(11 downto 0) );
    end component;

    component Power_MAC_Engine is
        Generic( V_LINEA : boolean := false );
        Port(
            CLK : in std_logic; RST : in std_logic; ENA : in std_logic;
            VA : in std_logic_vector(11 downto 0); VB : in std_logic_vector(11 downto 0); VC : in std_logic_vector(11 downto 0);
            I1 : in std_logic_vector(11 downto 0); I2 : in std_logic_vector(11 downto 0);
            P_ACT : out std_logic_vector(31 downto 0); V_RMS2 : out std_logic_vector(31 downto 0);
            I1_RMS2 : out std_logic_vector(31 downto 0); I2_RMS2 : out std_logic_vector(31 downto 0);
            CALC_RDY : out std_logic
        );
    end component;

    component LCD_Controller is
        Generic( TICK_MAX : integer := 100000;
                 SCREEN_A_TICKS : integer := 5000;   -- 10 s
                 SCREEN_B_TICKS : integer := 2500 ); -- 5 s
        Port(
            CLK : in std_logic; RST : in std_logic; ENA : in std_logic;
            P_W : in std_logic_vector(31 downto 0); P_LIMIT : in std_logic_vector(31 downto 0);
            V_DV : in std_logic_vector(15 downto 0);
            I1_CA : in std_logic_vector(15 downto 0); I2_CA : in std_logic_vector(15 downto 0);
            FAULT : in std_logic;
            LCD_RS : out std_logic; LCD_RW : out std_logic; LCD_EN : out std_logic; LCD_DATA : out std_logic_vector(7 downto 0)
        );
    end component;

    component Power_Supervisor is
        Port(
            CLK : in std_logic; RST : in std_logic; ENA : in std_logic; FAULT_RESET : in std_logic;
            P_ACT : in std_logic_vector(31 downto 0); P_LIMIT : in std_logic_vector(31 downto 0);
            RELAY_OUT : out std_logic; LED_G : out std_logic; LED_Y : out std_logic; LED_R : out std_logic;
            FAULT_OUT : out std_logic
        );
    end component;

    component UART_RS232 is
        Generic( CLKS_PER_BIT : integer := 434 );
        Port(
            CLK : in std_logic; RST : in std_logic; RX_PIN : in std_logic; TX_PIN : out std_logic;
            TX_DATA : in std_logic_vector(7 downto 0); TX_START : in std_logic; TX_BUSY : out std_logic;
            RX_DATA : out std_logic_vector(7 downto 0); RX_DONE : out std_logic
        );
    end component;

    component Telemetry_TX is
        Port(
            CLK : in std_logic; RST : in std_logic; START : in std_logic;
            P_W : in std_logic_vector(31 downto 0); V_DV : in std_logic_vector(15 downto 0);
            I1_CA : in std_logic_vector(15 downto 0); I2_CA : in std_logic_vector(15 downto 0);
            P_LIMIT : in std_logic_vector(31 downto 0); STATUS : in std_logic_vector(7 downto 0);
            TX_BUSY : in std_logic; TX_DATA : out std_logic_vector(7 downto 0); TX_START : out std_logic
        );
    end component;

    component Measurement_Scaler is
        Generic( KV : integer := 8961; KI : integer := 9782; KP : integer := 5479 );
        Port(
            CLK : in std_logic; RST : in std_logic; ENA : in std_logic;
            V_RMS2 : in std_logic_vector(31 downto 0); I1_RMS2 : in std_logic_vector(31 downto 0);
            I2_RMS2 : in std_logic_vector(31 downto 0); P_ACT : in std_logic_vector(31 downto 0);
            V_DV : out std_logic_vector(15 downto 0); I1_CA : out std_logic_vector(15 downto 0);
            I2_CA : out std_logic_vector(15 downto 0); P_W : out std_logic_vector(31 downto 0);
            RDY : out std_logic
        );
    end component;

    component Limit_RX is
        Generic( GAP_CYCLES : integer := 2500000 );
        Port(
            CLK : in std_logic; RST : in std_logic;
            RX_DATA : in std_logic_vector(7 downto 0); RX_DONE : in std_logic;
            LIMIT : out std_logic_vector(31 downto 0)
        );
    end component;

    signal spi_str_sig, spi_eoc_sig, dat_rdy, calc_rdy_sig : std_logic;
    signal fault_sig : std_logic;
    -- dat_rdy retrasado un ciclo: en el ciclo de dat_rdy las salidas de
    -- DC_Bias_Removal todavia son la muestra anterior.
    signal dat_rdy_d1 : std_logic := '0';
    signal spi_ch_sig  : std_logic_vector(1 downto 0);
    signal spi_dout, v_raw, i1_raw, i2_raw, va_ac, i1_ac, i2_ac, vb_ac, vc_ac : std_logic_vector(11 downto 0);
    signal p_act_sig, v_rms2_sig, i1_rms2_sig, i2_rms2_sig : std_logic_vector(31 downto 0);

    signal rx_data_sig : std_logic_vector(7 downto 0);
    signal rx_done_sig : std_logic;
    signal tx_data_sig : std_logic_vector(7 downto 0);
    signal tx_start_sig: std_logic;
    signal tx_busy_sig : std_logic;
    
    signal p_limit_reg : std_logic_vector(31 downto 0);

    -- Medicion en unidades fisicas (Measurement_Scaler). De aqui en adelante
    -- todo trabaja en watts, decimas de volt y centesimas de amper, y
    -- scaled_rdy hace el papel que antes tenia calc_rdy.
    signal p_w_sig : std_logic_vector(31 downto 0);
    signal v_dv_sig, i1_ca_sig, i2_ca_sig : std_logic_vector(15 downto 0);
    signal scaled_rdy : std_logic;

    -- Salidas del supervisor, leidas tambien por la telemetria.
    signal relay_sig, led_g_sig, led_y_sig, led_r_sig : std_logic;
    signal status_sig : std_logic_vector(7 downto 0);
    -- scaled_rdy retrasado dos ciclos: el supervisor actualiza falla y LEDs en
    -- el flanco de scaled_rdy, y la trama los toma ya actualizados.
    signal scaled_rdy_d1, scaled_rdy_d2 : std_logic := '0';

    signal rst_intern : std_logic;

    -- Conexion del ZMPT. true: entre dos fases del motor; false: fase-neutro.
    -- Ver Power_MAC_Engine y Measurement_Scaler.
    constant V_LINEA : boolean := true;

    -- kV = V_nominal / cuentas rms; kP = kV * kI (kI = 0.023883 A/cuenta).
    --   Fase-neutro 132 V (medidos), V_RAW a 0.85 V pico: 493.4 cuentas
    --     kV = 0.26752 V/cuenta -> KV = 10958, KP = 6699
    --     (el diseno original era 127 V a 1 V pico: KV = 8961, KP = 5479)
    --   Fase-fase 229 V (132 V fase-neutro medidos), V_RAW a 0.85 V pico:
    --     493.4 cuentas, kV = 0.46410 V/cuenta -> KV = 19010, KP = 11623
    --     Se baja a 0.85 V porque el LM358 del modulo (5 V, carga del divisor
    --     de 3 k) satura cerca de 3.5 V = 2.5 + 1.0 V pico. Asi a 250 V
    --     queda en 0.93 V pico. El trimpot se ajusta hasta que la LCD marque
    --     lo mismo que el multimetro; eso deja V_RAW en ese punto.
    function elige(c : boolean; si, no : integer) return integer is
    begin
        if c then return si; else return no; end if;
    end function;
    constant SCL_KV : integer := elige(V_LINEA, 19010, 10958);
    constant SCL_KP : integer := elige(V_LINEA, 11623, 6699);

Begin
    rst_intern <= not RST;
    -- CLK_DIV=24 -> SCLK 1 MHz (seguro a cualquier VDD >= 2.7 V).
    -- Con el ADC a 5 V se puede bajar a 12 (1.92 MHz) y reducir a la mitad el skew entre canales.
    U_SPI : MCP3204_SPI Generic Map(24, 40) Port Map(CLK, rst_intern, spi_str_sig, spi_ch_sig, MISO, MOSI, CS, SCLK, spi_dout, spi_eoc_sig);
    -- Ts = 9921 ciclos = 198.42 us -> fs = 5039.8 Hz = 84 muestras/ciclo @60 Hz.
    U_SEQ : Acquisition_Sequencer Generic Map(9921, 5000) Port Map(CLK, rst_intern, spi_eoc_sig, spi_dout, spi_str_sig, spi_ch_sig, v_raw, i1_raw, i2_raw, dat_rdy);
    U_DC_V  : DC_Bias_Removal Port Map(CLK, rst_intern, dat_rdy, v_raw, va_ac);
    U_DC_I1 : DC_Bias_Removal Port Map(CLK, rst_intern, dat_rdy, i1_raw, i1_ac);
    U_DC_I2 : DC_Bias_Removal Port Map(CLK, rst_intern, dat_rdy, i2_raw, i2_ac);
    U_PHASE : Phase_Delay Port Map(CLK, rst_intern, dat_rdy_d1, va_ac, vb_ac, vc_ac);
    U_MAC : Power_MAC_Engine Generic Map(V_LINEA) Port Map(CLK, rst_intern, dat_rdy, va_ac, vb_ac, vc_ac, i1_ac, i2_ac, p_act_sig, v_rms2_sig, i1_rms2_sig, i2_rms2_sig, calc_rdy_sig);
    U_SCL : Measurement_Scaler Generic Map(SCL_KV, 9782, SCL_KP) Port Map(CLK, rst_intern, calc_rdy_sig, v_rms2_sig, i1_rms2_sig, i2_rms2_sig, p_act_sig,
                                        v_dv_sig, i1_ca_sig, i2_ca_sig, p_w_sig, scaled_rdy);
    U_LCD : LCD_Controller Port Map(CLK, RST, scaled_rdy, p_w_sig, p_limit_reg, v_dv_sig, i1_ca_sig, i2_ca_sig, fault_sig, LCD_RS, LCD_RW, LCD_EN, LCD_DATA);
    
    U_SUP : Power_Supervisor Port Map(CLK, rst_intern, scaled_rdy, FAULT_RESET, p_w_sig, p_limit_reg, relay_sig, led_g_sig, led_y_sig, led_r_sig, fault_sig);
    RELAY <= relay_sig;
    LED_G <= led_g_sig;
    LED_Y <= led_y_sig;
    LED_R <= led_r_sig;

    U_UART : UART_RS232 Generic Map(434) Port Map(CLK, rst_intern, RX_PIN, TX_PIN, tx_data_sig, tx_start_sig, tx_busy_sig, rx_data_sig, rx_done_sig);

    U_LIM : Limit_RX Port Map(CLK, rst_intern, rx_data_sig, rx_done_sig, p_limit_reg);

    status_sig <= "000" & led_r_sig & led_y_sig & led_g_sig & relay_sig & fault_sig;
    U_TEL : Telemetry_TX Port Map(CLK, rst_intern, scaled_rdy_d2, p_w_sig, v_dv_sig, i1_ca_sig, i2_ca_sig,
                                  p_limit_reg, status_sig, tx_busy_sig, tx_data_sig, tx_start_sig);

    process(CLK, rst_intern)
    begin
        if rst_intern = '1' then
            dat_rdy_d1 <= '0';
            scaled_rdy_d1 <= '0';
            scaled_rdy_d2 <= '0';
        elsif rising_edge(CLK) then
            dat_rdy_d1 <= dat_rdy;
            scaled_rdy_d1 <= scaled_rdy;
            scaled_rdy_d2 <= scaled_rdy_d1;
        end if;
    end process;

end architecture behavioral;
