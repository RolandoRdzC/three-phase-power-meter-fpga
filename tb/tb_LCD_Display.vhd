Library IEEE;
Use IEEE.Std_logic_1164.all;
Use IEEE.Numeric_Std.all;

-- Regresion del contenido de la LCD: modela la DDRAM del HD44780 y comprueba
-- el texto literal que pinta LCD_Controller.
--
-- Cubre lo que ya fallo alguna vez:
--   * P_W es CON SIGNO. Un negativo pequeno salia como 4294967295.
--   * La corriente del canal CH1 (I2) tiene que aparecer en pantalla.
--   * V e I con punto decimal y unidades.
--   * Ceros a la izquierda en blanco y signo pegado al primer digito.

Entity tb_LCD_Display is
End Entity tb_LCD_Display;

Architecture sim of tb_LCD_Display is
    constant CLK_PERIOD : time := 20 ns;

    signal clk : std_logic := '0';
    signal rst : std_logic := '0';          -- reset ACTIVO EN BAJO
    signal ena : std_logic := '0';
    signal fault : std_logic := '0';

    signal p_limit : std_logic_vector(31 downto 0) := std_logic_vector(to_unsigned(1500, 32));
    signal p_w : std_logic_vector(31 downto 0) := (others => '0');
    signal v_dv, i1_ca, i2_ca : std_logic_vector(15 downto 0) := (others => '0');
    signal lcd_rs, lcd_rw, lcd_en : std_logic;
    signal lcd_data : std_logic_vector(7 downto 0);

    signal line1 : string(1 to 16) := (others => ' ');
    signal line2 : string(1 to 16) := (others => ' ');
    signal frames : integer := 0;
    signal errors : integer := 0;

    component LCD_Controller is
        Generic( TICK_MAX : integer := 100000;
                 SCREEN_A_TICKS : integer := 5000; SCREEN_B_TICKS : integer := 2500;
                 BLINK_ON_TICKS : integer := 600; BLINK_OFF_TICKS : integer := 500 );
        Port(
            CLK, RST, ENA : in std_logic;
            P_W, P_LIMIT : in std_logic_vector(31 downto 0);
            V_DV, I1_CA, I2_CA : in std_logic_vector(15 downto 0);
            FAULT : in std_logic;
            LCD_RS, LCD_RW, LCD_EN : out std_logic;
            LCD_DATA : out std_logic_vector(7 downto 0)
        );
    end component;
Begin
    clk <= not clk after CLK_PERIOD / 2;

    DUT : LCD_Controller
        -- Un refresco completo son ~134 ticks. Las duraciones de pantalla se
        -- eligen bastante mayores que eso para que el redondeo a refrescos
        -- enteros no domine la medida (en el diseno real la relacion es
        -- 2500 ticks de pantalla frente a 134 de refresco).
        Generic Map(TICK_MAX => 20, SCREEN_A_TICKS => 4000, SCREEN_B_TICKS => 2000,
                    BLINK_ON_TICKS => 600, BLINK_OFF_TICKS => 300)
        Port Map(clk, rst, ena, p_w, p_limit, v_dv, i1_ca, i2_ca, fault,
                 lcd_rs, lcd_rw, lcd_en, lcd_data);

    lcd_model : process(lcd_en)
        variable addr : integer := 0;
        variable c    : integer;
    begin
        if falling_edge(lcd_en) then
            c := to_integer(unsigned(lcd_data));
            if lcd_rs = '0' then
                if c >= 128 and c < 192 then
                    addr := c - 128;
                elsif c >= 192 then
                    addr := 16 + (c - 192);
                elsif c = 1 then
                    addr := 0;
                    line1 <= (others => ' ');
                    line2 <= (others => ' ');
                end if;
            else
                if addr >= 0 and addr < 16 then
                    line1(addr + 1) <= character'val(c);
                elsif addr >= 16 and addr < 32 then
                    line2(addr - 16 + 1) <= character'val(c);
                end if;
                if addr = 31 then
                    frames <= frames + 1;
                end if;
                addr := addr + 1;
            end if;
        end if;
    end process;

    stim : process
        variable t0, tA, tB : time;

        -- Espera a que se pinte entera la pantalla cuya linea 1 empieza por c.
        procedure wait_screen(c : character) is
        begin
            loop
                wait until frames'event;
                wait for 1 us;
                exit when line1(1) = c;
            end loop;
        end procedure;

        -- Espera a estar en la pantalla 'desde' y luego al salto a 'hacia'.
        procedure wait_change(desde : character; hacia : character) is
        begin
            wait_screen(desde);
            wait_screen(hacia);
        end procedure;

        -- Espera a que se pinte entera una pantalla cuya linea 1 sea s.
        procedure wait_line1(s : string) is
        begin
            loop
                wait until frames'event;
                wait for 1 us;
                exit when line1 = s;
            end loop;
        end procedure;

        procedure check(got : string; want : string; que : string) is
        begin
            report que & ": [" & got & "]" severity note;
            if got /= want then
                report "  ERROR: se esperaba [" & want & "]" severity error;
                errors <= errors + 1;
            end if;
        end procedure;
    begin
        rst <= '0'; wait for 500 ns; rst <= '1';
        ena <= '1';                                   -- refresco continuo

        -- 127.3 V, 11.85 A, 0.05 A, -123 W sobre 1500 W
        v_dv  <= std_logic_vector(to_unsigned(1273, 16));
        i1_ca <= std_logic_vector(to_unsigned(1185, 16));
        i2_ca <= std_logic_vector(to_unsigned(5, 16));
        p_w   <= std_logic_vector(to_signed(-123, 32));

        wait_screen('V');
        check(line1, "V RMS    127.3 V", "Pantalla A linea 1");
        check(line2, "POT  -123/1500 W", "Pantalla A linea 2 (P/limite)");

        wait_screen('I');
        check(line1, "I1 RMS   11.85 A", "Pantalla B linea 1");
        check(line2, "I2 RMS    0.05 A", "Pantalla B linea 2 (cero antes del punto)");

        -- Valores grandes
        v_dv <= std_logic_vector(to_unsigned(8959, 16));
        p_w  <= std_logic_vector(to_signed(8765432, 32));
        wait_screen('V');
        wait_screen('I');
        wait_screen('V');
        check(line1, "V RMS    895.9 V", "Voltaje de 4 digitos");
        check(line2, "  8765432/1500 W", "P/limite sin etiqueta (14 car.)");

        -- Limite de 10 digitos: no cabe, sale solo la potencia.
        p_limit <= x"EE6B2800";                       -- 4000000000
        wait_screen('I');
        wait_screen('V');
        check(line2, "POT    8765432 W", "No cabe: solo la potencia");

        -- Todo a cero: debe quedar un unico 0, no cinco ceros
        v_dv <= (others => '0');
        p_w  <= (others => '0');
        p_limit <= std_logic_vector(to_unsigned(1200, 32));
        wait_screen('I');
        wait_screen('V');
        check(line1, "V RMS      0.0 V", "Cero sin ceros a la izquierda");
        check(line2, "POT     0/1200 W", "Potencia cero sobre limite 1200");

        -- La pantalla A tiene que durar el doble que la B.
        -- La resolucion de la medida es un refresco completo, de ahi la holgura.
        wait_change('I', 'V');  t0 := now;
        wait_change('V', 'I');  tA := now - t0;  t0 := now;
        wait_change('I', 'V');  tB := now - t0;

        report "Duracion pantalla A = " & time'image(tA)
             & "   pantalla B = " & time'image(tB) severity note;
        if tA < 2 * tB - 120 us or tA > 2 * tB + 120 us then
            report "  ERROR: la pantalla A deberia durar el doble que la B" severity error;
            errors <= errors + 1;
        end if;

        -- Falla: aviso que parpadea y no cambia hasta que FAULT vuelve a '0'.
        fault <= '1';
        wait_line1(" SOBREPOTENCIA! ");
        check(line1, " SOBREPOTENCIA! ", "Aviso de falla linea 1");
        check(line2, " PRESIONE RESET ", "Aviso de falla linea 2");
        wait_line1("                ");
        check(line2, "                ", "Aviso apagado (parpadeo)");
        -- Encendido mas largo que apagado (600 contra 300 ticks de 420 ns).
        wait_line1(" SOBREPOTENCIA! ");  t0 := now;
        wait_line1("                ");  tA := now - t0;  t0 := now;
        wait_line1(" SOBREPOTENCIA! ");  tB := now - t0;
        report "Aviso encendido = " & time'image(tA)
             & "   apagado = " & time'image(tB) severity note;
        if tA < 252 us - 60 us or tA > 252 us + 60 us or
           tB < 126 us - 60 us or tB > 126 us + 60 us then
            report "  ERROR: tiempos de parpadeo fuera de lo esperado" severity error;
            errors <= errors + 1;
        end if;
        -- Mas que una pantalla A completa: la alternancia no debe asomarse.
        for k in 1 to 30 loop
            wait until frames'event;
            wait for 1 us;
            if line1 /= " SOBREPOTENCIA! " and line1 /= "                " then
                check(line1, " SOBREPOTENCIA! ", "Pantalla durante la falla");
                exit;
            end if;
        end loop;

        fault <= '0';
        wait until frames'event;
        wait for 1 us;
        wait until frames'event;
        wait for 1 us;
        if line1(1) /= 'V' and line1(1) /= 'I' then
            check(line1, "V o I ...", "Regreso a la medicion tras el reset");
        end if;

        wait for 10 us;
        report "=== errores: " & integer'image(errors) & " ===" severity note;
        assert errors = 0 report "TEST FALLIDO" severity failure;
        report "TEST OK" severity note;
        wait;
    end process;
End Architecture sim;
