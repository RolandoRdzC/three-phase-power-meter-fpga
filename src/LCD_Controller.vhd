Library IEEE;
Use IEEE.Std_logic_1164.all;
Use IEEE.Numeric_Std.all;

-- ============================================================================
--  Pantalla LCD 16x2 (HD44780) del medidor de potencia
-- ============================================================================
--  Alterna dos pantallas con tiempos distintos: 10 s la A y 5 s la B.
--
--      pantalla A  (10 s)    pantalla B  (5 s)
--    +----------------+    +----------------+
--    |V RMS    127.3 V|    |I1 RMS   11.85 A|
--    |POT   250/1500 W|    |I2 RMS    0.00 A|
--    +----------------+    +----------------+
--
--  Todo llega ya en unidades fisicas desde Measurement_Scaler: V en decimas
--  de volt, I en centesimas de amper, P y P_LIMIT en watts.
--
--  En la pantalla A la potencia sale como P/P_LIMIT W, alineada a la derecha.
--  Si no cabe con la etiqueta, se quita "POT"; si no cabe ni asi (mas de 16
--  caracteres), sale solo la potencia.
--
--  Con FAULT = '1' (sobrepotencia, enclavada hasta FAULT_RESET) las dos
--  pantallas se cambian por un aviso que parpadea:
--
--    +----------------+
--    | SOBREPOTENCIA! |     encendido BLINK_ON_TICKS, apagado BLINK_OFF_TICKS
--    | PRESIONE RESET |
--    +----------------+
--
--  P_W llega CON SIGNO. Se pinta su valor absoluto con el signo pegado al
--  primer digito significativo. Los ceros a la izquierda se blanquean.
-- ============================================================================

Entity LCD_Controller is
    Generic(
        -- Ciclos de CLK por tick del HD44780. 100000 @50 MHz = ~2 ms.
        TICK_MAX     : integer := 100000;
        -- Duracion de cada pantalla, en ticks de ~2 ms.
        SCREEN_A_TICKS : integer := 5000;   -- 10 s
        SCREEN_B_TICKS : integer := 2500;
        -- Parpadeo del aviso de falla: 600 ticks = 1.2 s encendido,
        -- 500 ticks = 1 s apagado.
        BLINK_ON_TICKS  : integer := 600;
        BLINK_OFF_TICKS : integer := 500
    );
    Port(
        CLK      : in std_logic;
        RST      : in std_logic;                        -- activo en BAJO
        ENA      : in std_logic;
        P_W      : in std_logic_vector(31 downto 0);    -- watts, con signo
        P_LIMIT  : in std_logic_vector(31 downto 0);    -- watts, sin signo
        V_DV     : in std_logic_vector(15 downto 0);    -- decimas de volt
        I1_CA    : in std_logic_vector(15 downto 0);    -- centesimas de amper
        I2_CA    : in std_logic_vector(15 downto 0);
        FAULT    : in std_logic;                        -- sobrepotencia enclavada
        LCD_RS   : out std_logic;
        LCD_RW   : out std_logic;
        LCD_EN   : out std_logic;
        LCD_DATA : out std_logic_vector(7 downto 0)
    );
End Entity LCD_Controller;

Architecture Behavioral of LCD_Controller is
    function imax(a, b : integer) return integer is
    begin
        if a > b then return a; else return b; end if;
    end function;

    type state_type is (POWER_UP, INIT, IDLE,
                        BCD_LOAD, BCD_ADD, BCD_SHIFT, BCD_DONE,
                        UPDATE_BUFFER, POT_FMT, POT_DONE, SEND_CHAR);
    signal state : state_type := POWER_UP;

    signal clk_div   : integer range 0 to TICK_MAX := 0;
    signal en_tick   : std_logic := '0';
    signal init_step : integer range 0 to 30 := 0;
    signal char_idx  : integer range 0 to 32 := 0;

    type lcd_buffer_type is array (0 to 31) of std_logic_vector(7 downto 0);
    signal lcd_buf : lcd_buffer_type := (others => x"20");

    -- ---- alternancia de pantalla ----
    signal scr_cnt : integer range 0 to imax(SCREEN_A_TICKS, SCREEN_B_TICKS) := 0;
    signal screen  : std_logic := '0';
    signal redraw  : std_logic := '0';

    -- ---- aviso de falla ----
    signal blink_cnt : integer range 0 to imax(BLINK_ON_TICKS, BLINK_OFF_TICKS) := 0;
    signal blink_on  : std_logic := '1';
    signal fault_d   : std_logic := '0';

    -- ---- binario a BCD (doble-dabble) ----
    signal bcd_reg : unsigned(71 downto 0) := (others => '0');
    signal bcd_cnt : integer range 0 to 32 := 0;
    signal bcd_sel : integer range 0 to 4 := 0;

    signal p_neg : std_logic := '0';

    signal v_bcd  : unsigned(39 downto 0) := (others => '0');
    signal i1_bcd : unsigned(39 downto 0) := (others => '0');
    signal i2_bcd : unsigned(39 downto 0) := (others => '0');
    signal p_bcd  : unsigned(39 downto 0) := (others => '0');
    signal l_bcd  : unsigned(39 downto 0) := (others => '0');

    -- ---- armado de "P/P_LIMIT": un caracter por ciclo, entrando por la
    -- derecha de la linea 2 (asi queda alineado a la derecha solo) ----
    signal fmt_i   : integer range 0 to 23 := 0;
    signal fmt_cnt : integer range 0 to 24 := 0;    -- caracteres metidos
    signal fmt_on  : std_logic := '0';              -- ya salio un digito /= 0
    signal fmt_sr  : unsigned(39 downto 0) := (others => '0');
Begin
    LCD_RW <= '0';

    process(CLK, RST)
    begin
        if RST = '0' then
            clk_div <= 0;
            en_tick <= '0';
        elsif rising_edge(CLK) then
            if clk_div = TICK_MAX then
                clk_div <= 0;
                en_tick <= '1';
            else
                clk_div <= clk_div + 1;
                en_tick <= '0';
            end if;
        end if;
    end process;

    process(CLK, RST)
        variable temp : unsigned(71 downto 0);
        variable r    : unsigned(33 downto 0);
        variable x    : unsigned(31 downto 0);
        variable q    : unsigned(15 downto 0);
        variable t    : unsigned(33 downto 0);

        -- Texto fijo a partir de base.
        procedure put_str(base : integer; s : string) is
        begin
            for k in 0 to s'length - 1 loop
                lcd_buf(base + k) <= std_logic_vector(
                    to_unsigned(character'pos(s(s'low + k)), 8));
            end loop;
        end procedure;

        -- Mete un caracter por la derecha de la linea 2.
        procedure shift_in(c : std_logic_vector(7 downto 0)) is
        begin
            for k in 16 to 30 loop
                lcd_buf(k) <= lcd_buf(k + 1);
            end loop;
            lcd_buf(31) <= c;
            if fmt_cnt < 24 then
                fmt_cnt <= fmt_cnt + 1;
            end if;
        end procedure;

        -- Siguiente digito BCD de fmt_sr, sin ceros a la izquierda.
        procedure fmt_digit(last : boolean) is
            variable d : unsigned(3 downto 0);
        begin
            d := fmt_sr(39 downto 36);
            if d /= 0 or fmt_on = '1' or last then
                shift_in("0011" & std_logic_vector(d));
                fmt_on <= '1';
            end if;
            fmt_sr <= fmt_sr(35 downto 0) & "0000";
        end procedure;

        -- Numero de 5 digitos con punto decimal: 6 caracteres en base..base+5,
        -- "dec" digitos despues del punto, ceros a la izquierda en blanco
        -- (el digito antes del punto siempre se pinta).
        procedure put_fix(base : integer; b : unsigned(39 downto 0); dec : integer) is
            variable pos  : integer;
            variable lead : boolean;
            variable d    : unsigned(3 downto 0);
        begin
            pos := base;
            lead := true;
            for k in 4 downto 0 loop
                d := b(k*4 + 3 downto k*4);
                if k = dec - 1 then
                    lcd_buf(pos) <= x"2E";
                    pos := pos + 1;
                end if;
                if lead and d = 0 and k > dec then
                    lcd_buf(pos) <= x"20";
                else
                    lead := false;
                    lcd_buf(pos) <= "0011" & std_logic_vector(d);
                end if;
                pos := pos + 1;
            end loop;
        end procedure;

        procedure put_pot(base : integer; b : unsigned(39 downto 0); neg : std_logic) is
            variable f : integer;
        begin
            f := 7;
            for k in 7 downto 0 loop
                if b((7-k)*4 + 3 downto (7-k)*4) /= "0000" then
                    f := k;
                end if;
            end loop;

            if neg = '1' and f = 0 then
                lcd_buf(base - 1) <= x"2D";
            else
                lcd_buf(base - 1) <= x"20";
            end if;

            for k in 0 to 7 loop
                if k < f then
                    if neg = '1' and k = f - 1 then
                        lcd_buf(base + k) <= x"2D";
                    else
                        lcd_buf(base + k) <= x"20";
                    end if;
                else
                    lcd_buf(base + k) <= "0011" &
                        std_logic_vector(b((7-k)*4 + 3 downto (7-k)*4));
                end if;
            end loop;
        end procedure;
    begin
        if RST = '0' then
            state <= POWER_UP;
            init_step <= 0;
            char_idx <= 0;
            LCD_RS <= '0';
            LCD_EN <= '0';
            LCD_DATA <= (others => '0');
            bcd_cnt <= 0;
            bcd_sel <= 0;
            p_neg <= '0';
            scr_cnt <= 0;
            screen <= '0';
            redraw <= '0';
            blink_cnt <= 0;
            blink_on <= '1';
            fault_d <= '0';
            v_bcd <= (others => '0');
            i1_bcd <= (others => '0');
            i2_bcd <= (others => '0');
            p_bcd <= (others => '0');
            l_bcd <= (others => '0');
            fmt_i <= 0;
            fmt_cnt <= 0;
            fmt_on <= '0';
            fmt_sr <= (others => '0');

        elsif rising_edge(CLK) then
            case state is
                when POWER_UP =>
                    if en_tick = '1' then
                        if init_step = 30 then
                            init_step <= 0;
                            state <= INIT;
                        else
                            init_step <= init_step + 1;
                        end if;
                    end if;

                when INIT =>
                    if en_tick = '1' then
                        case init_step is
                            when 0 => LCD_RS <= '0'; LCD_DATA <= x"38"; LCD_EN <= '0'; init_step <= 1;
                            when 1 => LCD_EN <= '1'; init_step <= 2;
                            when 2 => LCD_EN <= '0'; init_step <= 3;

                            when 3 => LCD_RS <= '0'; LCD_DATA <= x"0C"; LCD_EN <= '0'; init_step <= 4;
                            when 4 => LCD_EN <= '1'; init_step <= 5;
                            when 5 => LCD_EN <= '0'; init_step <= 6;

                            when 6 => LCD_RS <= '0'; LCD_DATA <= x"01"; LCD_EN <= '0'; init_step <= 7;
                            when 7 => LCD_EN <= '1'; init_step <= 8;
                            when 8 => LCD_EN <= '0'; init_step <= 9;

                            when 9 => LCD_RS <= '0'; LCD_DATA <= x"06"; LCD_EN <= '0'; init_step <= 10;
                            when 10=> LCD_EN <= '1'; init_step <= 11;
                            when 11=> LCD_EN <= '0'; init_step <= 0; state <= IDLE;

                            when others => init_step <= 0;
                        end case;
                    end if;

                -- Refresca cuando llega un dato nuevo o cuando toca cambiar de
                -- pantalla, para que la alternancia no dependa del ritmo del MAC.
                when IDLE =>
                    if ENA = '1' or redraw = '1' then
                        redraw <= '0';
                        bcd_sel <= 0;
                        state <= BCD_LOAD;
                    end if;

                when BCD_LOAD =>
                    if bcd_sel = 0 then
                        bcd_reg <= resize(unsigned(V_DV), 72);
                    elsif bcd_sel = 1 then
                        bcd_reg <= resize(unsigned(I1_CA), 72);
                    elsif bcd_sel = 2 then
                        bcd_reg <= resize(unsigned(I2_CA), 72);
                    elsif bcd_sel = 3 then
                        if signed(P_W) < 0 then
                            p_neg <= '1';
                        else
                            p_neg <= '0';
                        end if;
                        bcd_reg <= resize(unsigned(abs(signed(P_W))), 72);
                    else
                        bcd_reg <= resize(unsigned(P_LIMIT), 72);
                    end if;
                    bcd_cnt <= 0;
                    state <= BCD_ADD;

                when BCD_ADD =>
                    temp := bcd_reg;
                    for i in 0 to 9 loop
                        if temp(32 + i*4 + 3 downto 32 + i*4) > 4 then
                            temp(32 + i*4 + 3 downto 32 + i*4) := temp(32 + i*4 + 3 downto 32 + i*4) + 3;
                        end if;
                    end loop;
                    bcd_reg <= temp;
                    state <= BCD_SHIFT;

                when BCD_SHIFT =>
                    bcd_reg <= bcd_reg(70 downto 0) & '0';
                    if bcd_cnt = 31 then
                        state <= BCD_DONE;
                    else
                        bcd_cnt <= bcd_cnt + 1;
                        state <= BCD_ADD;
                    end if;

                when BCD_DONE =>
                    if bcd_sel = 0 then
                        v_bcd <= bcd_reg(71 downto 32);
                        bcd_sel <= 1;
                        state <= BCD_LOAD;
                    elsif bcd_sel = 1 then
                        i1_bcd <= bcd_reg(71 downto 32);
                        bcd_sel <= 2;
                        state <= BCD_LOAD;
                    elsif bcd_sel = 2 then
                        i2_bcd <= bcd_reg(71 downto 32);
                        bcd_sel <= 3;
                        state <= BCD_LOAD;
                    elsif bcd_sel = 3 then
                        p_bcd <= bcd_reg(71 downto 32);
                        bcd_sel <= 4;
                        state <= BCD_LOAD;
                    else
                        l_bcd <= bcd_reg(71 downto 32);
                        state <= UPDATE_BUFFER;
                    end if;

                when UPDATE_BUFFER =>
                    for k in 0 to 31 loop
                        lcd_buf(k) <= x"20";
                    end loop;

                    if FAULT = '1' then
                        if blink_on = '1' then
                            put_str(0,  " SOBREPOTENCIA! ");
                            put_str(16, " PRESIONE RESET ");
                        end if;
                    elsif screen = '0' then
                        -- "V RMS    127.3 V"
                        put_str(0, "V RMS");
                        put_fix(8, v_bcd, 1);
                        put_str(15, "V");
                        -- linea 2 ("POT  P/P_LIMIT W") la arma POT_FMT
                    else
                        -- "I1 RMS   11.85 A"
                        put_str(0, "I1 RMS");
                        put_fix(8, i1_bcd, 2);
                        put_str(15, "A");
                        put_str(16, "I2 RMS");
                        put_fix(24, i2_bcd, 2);
                        put_str(31, "A");
                    end if;

                    char_idx <= 0;
                    init_step <= 0;
                    if FAULT = '0' and screen = '0' then
                        fmt_i   <= 0;
                        fmt_cnt <= 0;
                        fmt_on  <= '0';
                        fmt_sr  <= p_bcd;
                        state <= POT_FMT;
                    else
                        state <= SEND_CHAR;
                    end if;

                -- 0: signo, 1..10: digitos de P, 11: '/', 12..21: digitos del limite,
                -- 22..23: " W"
                when POT_FMT =>
                    if fmt_i = 0 then
                        if p_neg = '1' then
                            shift_in(x"2D");
                        end if;
                    elsif fmt_i <= 10 then
                        fmt_digit(fmt_i = 10);
                        if fmt_i = 10 then
                            fmt_on <= '0';
                            fmt_sr <= l_bcd;
                        end if;
                    elsif fmt_i = 11 then
                        shift_in(x"2F");
                    elsif fmt_i <= 21 then
                        fmt_digit(fmt_i = 21);
                    elsif fmt_i = 22 then
                        shift_in(x"20");
                    else
                        shift_in(x"57");
                    end if;

                    if fmt_i = 23 then
                        state <= POT_DONE;
                    else
                        fmt_i <= fmt_i + 1;
                    end if;

                when POT_DONE =>
                    if fmt_cnt <= 12 then
                        put_str(16, "POT");
                    elsif fmt_cnt > 16 then
                        -- No cabe: solo la potencia, como antes.
                        for k in 16 to 31 loop
                            lcd_buf(k) <= x"20";
                        end loop;
                        put_str(16, "POT");
                        put_pot(22, p_bcd, p_neg);
                        put_str(31, "W");
                    end if;
                    state <= SEND_CHAR;

                when SEND_CHAR =>
                    if en_tick = '1' then
                        if char_idx = 32 then
                            state <= IDLE;
                        else
                            case init_step is
                                when 0 =>
                                    if char_idx = 0 then
                                        LCD_RS <= '0'; LCD_DATA <= x"80"; LCD_EN <= '0'; init_step <= 1;
                                    elsif char_idx = 16 then
                                        LCD_RS <= '0'; LCD_DATA <= x"C0"; LCD_EN <= '0'; init_step <= 1;
                                    else
                                        init_step <= 4;
                                    end if;

                                when 1 => LCD_EN <= '1'; init_step <= 2;
                                when 2 => LCD_EN <= '0'; init_step <= 4;

                                when 4 => LCD_RS <= '1'; LCD_DATA <= lcd_buf(char_idx); LCD_EN <= '0'; init_step <= 5;
                                when 5 => LCD_EN <= '1'; init_step <= 6;
                                when 6 => LCD_EN <= '0'; init_step <= 7;
                                when 7 => char_idx <= char_idx + 1; init_step <= 0;

                                when others => init_step <= 0;
                            end case;
                        end if;
                    end if;
            end case;

            -- Va DESPUES del case a proposito: si el temporizador y el estado
            -- IDLE tocan redraw en el mismo ciclo, gana el temporizador y no se
            -- pierde el cambio de pantalla.
            if en_tick = '1' then
                if (screen = '0' and scr_cnt = SCREEN_A_TICKS) or
                   (screen = '1' and scr_cnt = SCREEN_B_TICKS) then
                    scr_cnt <= 0;
                    screen  <= not screen;
                    redraw  <= '1';
                else
                    scr_cnt <= scr_cnt + 1;
                end if;
            end if;

            -- Parpadeo del aviso. Al entrar o salir de la falla se repinta de
            -- inmediato, con el aviso encendido.
            fault_d <= FAULT;
            if FAULT /= fault_d then
                blink_cnt <= 0;
                blink_on  <= '1';
                redraw    <= '1';
            elsif FAULT = '1' and en_tick = '1' then
                if (blink_on = '1' and blink_cnt = BLINK_ON_TICKS) or
                   (blink_on = '0' and blink_cnt = BLINK_OFF_TICKS) then
                    blink_cnt <= 0;
                    blink_on  <= not blink_on;
                    redraw    <= '1';
                else
                    blink_cnt <= blink_cnt + 1;
                end if;
            end if;
        end if;
    end process;
End Architecture Behavioral;
