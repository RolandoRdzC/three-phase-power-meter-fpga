Library IEEE;
Use IEEE.Std_logic_1164.all;
Use IEEE.Numeric_Std.all;

-- Testbench de la cadena de adquisicion: MCP3204_SPI + Acquisition_Sequencer
-- contra un modelo de comportamiento del MCP3204.
--
-- Comprueba:
--   1. Que el dato leido coincide con el que entrega el ADC, por canal.
--   2. Que el canal pedido es el correcto (V=CH2, I1=CH0, I2=CH1).
--   3. Que CS permanece en alto >= 500 ns entre conversiones (t_CSH).
--   4. Que el periodo entre pulsos de DAT_RDY es exactamente SAMPLE_CYCLES.
--
-- Ejecutar:  ghdl -a --std=93c src/*.vhd tb/tb_ADC_Chain.vhd
--            ghdl -e --std=93c tb_adc_chain
--            ghdl -r --std=93c tb_adc_chain --stop-time=1ms

Entity tb_ADC_Chain is
End Entity tb_ADC_Chain;

Architecture sim of tb_ADC_Chain is
    constant CLK_PERIOD    : time    := 20 ns;      -- 50 MHz
    constant SAMPLE_CYCLES : integer := 9921;
    constant T_CSH_MIN     : time    := 500 ns;

    -- Codigos que devuelve el ADC simulado, uno por canal.
    type code_array is array (0 to 3) of std_logic_vector(11 downto 0);
    constant ADC_CODES : code_array := (x"123", x"456", x"789", x"ABC");

    signal clk  : std_logic := '0';
    signal rst  : std_logic := '1';

    signal spi_str, spi_eoc : std_logic;
    signal spi_ch           : std_logic_vector(1 downto 0);
    signal spi_dat          : std_logic_vector(11 downto 0);

    signal miso, mosi, cs, sclk : std_logic;

    signal v_out, i1_out, i2_out : std_logic_vector(11 downto 0);
    signal dat_rdy : std_logic;

    signal errors     : integer := 0;
    signal frames     : integer := 0;
    signal cs_high_at : time := 0 ns;
    signal last_rdy   : time := 0 ns;

    component MCP3204_SPI is
        Generic( CLK_DIV : integer := 24; CS_GUARD : integer := 40 );
        Port( CLK : in std_logic; RST : in std_logic; STR : in std_logic;
              CH : in std_logic_vector(1 downto 0); MISO : in std_logic;
              MOSI : out std_logic; CS : out std_logic; SCLK : out std_logic;
              DOUT : out std_logic_vector(11 downto 0); EOC : out std_logic );
    end component;

    component Acquisition_Sequencer is
        Generic( SAMPLE_CYCLES : integer := 9921; TIMEOUT_CYCLES : integer := 5000 );
        Port( CLK : in std_logic; RST : in std_logic; SPI_EOC : in std_logic;
              SPI_DAT : in std_logic_vector(11 downto 0); SPI_STR : out std_logic;
              SPI_CH : out std_logic_vector(1 downto 0); V_OUT : out std_logic_vector(11 downto 0);
              I1_OUT : out std_logic_vector(11 downto 0); I2_OUT : out std_logic_vector(11 downto 0);
              DAT_RDY : out std_logic );
    end component;
Begin

    clk <= not clk after CLK_PERIOD / 2;
    rst <= '1', '0' after 200 ns;

    DUT_SPI : MCP3204_SPI
        Generic Map(24, 40)
        Port Map(clk, rst, spi_str, spi_ch, miso, mosi, cs, sclk, spi_dat, spi_eoc);

    DUT_SEQ : Acquisition_Sequencer
        Generic Map(SAMPLE_CYCLES, 5000)
        Port Map(clk, rst, spi_eoc, spi_dat, spi_str, spi_ch, v_out, i1_out, i2_out, dat_rdy);

    ------------------------------------------------------------------
    -- Modelo de comportamiento del MCP3204 (segun figura 6-1 del datasheet)
    ------------------------------------------------------------------
    adc_model : process
        variable cmd : std_logic_vector(4 downto 0);
        variable val : std_logic_vector(11 downto 0);
        variable ch  : integer;
    begin
        miso <= '0';
        wait until falling_edge(cs);

        -- Flancos de subida 1..5: start, SGL/DIFF, D2, D1, D0
        for i in 4 downto 0 loop
            wait until rising_edge(sclk);
            cmd(i) := mosi;
        end loop;

        assert cmd(4) = '1'
            report "ADC model: falta el start bit" severity error;
        assert cmd(3) = '1'
            report "ADC model: SGL/DIFF deberia ser 1 (single-ended)" severity error;

        ch  := to_integer(unsigned(cmd(1 downto 0)));
        val := ADC_CODES(ch);

        wait until falling_edge(sclk);   -- flanco de bajada 5
        wait until falling_edge(sclk);   -- flanco de bajada 6 -> null bit
        miso <= '0';

        -- Flancos de bajada 7..18 -> B11..B0 (se leen en las subidas 8..19)
        for i in 11 downto 0 loop
            wait until falling_edge(sclk);
            miso <= val(i);
        end loop;

        wait until rising_edge(cs);
        miso <= '0';
    end process;

    ------------------------------------------------------------------
    -- Vigilancia de t_CSH
    ------------------------------------------------------------------
    csh_check : process(cs)
    begin
        if rising_edge(cs) then
            cs_high_at <= now;
        elsif falling_edge(cs) and cs_high_at > 0 ns then
            assert (now - cs_high_at) >= T_CSH_MIN
                report "VIOLACION t_CSH: CS solo estuvo alto "
                       & time'image(now - cs_high_at) severity error;
        end if;
    end process;

    ------------------------------------------------------------------
    -- Comprobacion de datos y de periodo de muestreo
    ------------------------------------------------------------------
    checker : process(clk)
        variable expected_period : time;
    begin
        if rising_edge(clk) then
            if dat_rdy = '1' then
                frames <= frames + 1;

                if v_out /= ADC_CODES(2) then
                    report "ERROR V_OUT: leido " & integer'image(to_integer(unsigned(v_out)))
                         & ", esperado " & integer'image(to_integer(unsigned(ADC_CODES(2))))
                         severity error;
                    errors <= errors + 1;
                end if;
                if i1_out /= ADC_CODES(0) then
                    report "ERROR I1_OUT: leido " & integer'image(to_integer(unsigned(i1_out)))
                         & ", esperado " & integer'image(to_integer(unsigned(ADC_CODES(0))))
                         severity error;
                    errors <= errors + 1;
                end if;
                if i2_out /= ADC_CODES(1) then
                    report "ERROR I2_OUT: leido " & integer'image(to_integer(unsigned(i2_out)))
                         & ", esperado " & integer'image(to_integer(unsigned(ADC_CODES(1))))
                         severity error;
                    errors <= errors + 1;
                end if;

                expected_period := SAMPLE_CYCLES * CLK_PERIOD;
                if last_rdy > 0 ns then
                    assert (now - last_rdy) = expected_period
                        report "ERROR periodo de muestreo: " & time'image(now - last_rdy)
                             & " (esperado " & time'image(expected_period) & ")"
                        severity error;
                end if;
                last_rdy <= now;
            end if;
        end if;
    end process;

    ------------------------------------------------------------------
    resumen : process
    begin
        wait for 1 ms;
        report "=== RESUMEN ===" severity note;
        report "Tramas completadas : " & integer'image(frames) severity note;
        report "Errores            : " & integer'image(errors) severity note;
        assert errors = 0 report "TEST FALLIDO" severity failure;
        assert frames >= 4 report "Muy pocas tramas: revisar el secuenciador" severity failure;
        report "TEST OK" severity note;
        wait;
    end process;

End Architecture sim;
