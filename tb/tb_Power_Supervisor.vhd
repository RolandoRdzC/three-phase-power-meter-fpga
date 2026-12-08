Library IEEE;
Use IEEE.Std_logic_1164.all;
Use IEEE.Numeric_Std.all;

-- Power_Supervisor: proteccion por sobrepotencia.
--
-- Comprueba:
--   1. Que el ruido en reposo (P = -1 W, lo que deja el redondeo hacia abajo
--      del escalador) NO enclava la falla. Antes se leia como 4294967295 W.
--   2. Que un SCT al reves (P negativa grande) dispara si |P| >= limite y no
--      dispara si |P| < limite.
--   3. Los umbrales de LEDs: < 50 % verde, >= 50 % amarillo, >= 87.5 % rojo
--      (con shifts: 750 + 375 + 187 = 1312 W para un limite de 1500 W).
--   4. Disparo normal, enclavamiento con P de vuelta a 0 y liberacion con
--      FAULT_RESET.

Entity tb_Power_Supervisor is
End Entity tb_Power_Supervisor;

Architecture sim of tb_Power_Supervisor is
    constant CLK_PERIOD : time := 20 ns;

    signal clk     : std_logic := '0';
    signal rst     : std_logic := '1';
    signal ena     : std_logic := '0';
    signal f_reset : std_logic := '1';
    signal p_act   : std_logic_vector(31 downto 0) := (others => '0');
    signal p_lim   : std_logic_vector(31 downto 0) := std_logic_vector(to_unsigned(1500, 32));
    signal relay, led_g, led_y, led_r, fault : std_logic;
    signal errors  : integer := 0;
Begin
    clk <= not clk after CLK_PERIOD / 2;

    DUT : entity work.Power_Supervisor
        Port Map(clk, rst, ena, f_reset, p_act, p_lim, relay, led_g, led_y, led_r, fault);

    stim : process
        -- Presenta una lectura nueva (un pulso de ENA, como scaled_rdy).
        procedure lectura(w : integer) is
        begin
            p_act <= std_logic_vector(to_signed(w, 32));
            wait until rising_edge(clk);
            ena <= '1';
            wait until rising_edge(clk);
            ena <= '0';
            wait until rising_edge(clk);
            wait until rising_edge(clk);
        end procedure;

        procedure espera(nombre : string; r, g, y, rd : std_logic) is
        begin
            if relay /= r or led_g /= g or led_y /= y or led_r /= rd then
                report "FALLA " & nombre & ": relay=" & std_logic'image(relay)
                     & " G=" & std_logic'image(led_g) & " Y=" & std_logic'image(led_y)
                     & " R=" & std_logic'image(led_r) severity error;
                errors <= errors + 1;
            else
                report "ok    " & nombre;
            end if;
        end procedure;

        procedure reset_falla is
        begin
            f_reset <= '0';
            wait until rising_edge(clk);
            wait until rising_edge(clk);
            f_reset <= '1';
            wait until rising_edge(clk);
        end procedure;
    begin
        wait for 5 * CLK_PERIOD;
        rst <= '0';
        wait until rising_edge(clk);

        -- 1. Reposo con ruido
        lectura(0);      espera("reposo 0 W", '0', '1', '0', '0');
        lectura(-1);     espera("ruido -1 W", '0', '1', '0', '0');
        for k in 1 to 20 loop
            if k mod 2 = 0 then lectura(-1); else lectura(1); end if;
        end loop;
        espera("20 lecturas +-1 W", '0', '1', '0', '0');
        lectura(-3);     espera("ruido -3 W", '0', '1', '0', '0');

        -- 2. Umbrales con potencia positiva (limite 1500 W)
        lectura(749);    espera("749 W (< 50 %)",  '0', '1', '0', '0');
        lectura(750);    espera("750 W (50 %)",    '0', '0', '1', '0');
        lectura(1311);   espera("1311 W (< 87.5)", '0', '0', '1', '0');
        lectura(1312);   espera("1312 W (87.5 %)", '0', '0', '0', '1');
        lectura(1499);   espera("1499 W",          '0', '0', '0', '1');

        -- 3. Disparo, enclavamiento y reset
        lectura(1500);   espera("1500 W dispara",       '1', '0', '0', '1');
        lectura(0);      espera("enclavado con 0 W",    '1', '0', '0', '1');
        lectura(-1);     espera("enclavado con -1 W",   '1', '0', '0', '1');
        reset_falla;
        lectura(-1);     espera("tras reset, -1 W",     '0', '1', '0', '0');

        -- 4. SCT al reves: potencia negativa grande
        lectura(-800);   espera("-800 W amarillo",  '0', '0', '1', '0');
        lectura(-1499);  espera("-1499 W rojo",     '0', '0', '0', '1');
        lectura(-1500);  espera("-1500 W dispara",  '1', '0', '0', '1');
        reset_falla;
        lectura(-20000); espera("-20000 W dispara", '1', '0', '0', '1');
        reset_falla;

        -- 5. Extremo: -2^31 no debe volverse 0 por desborde
        p_act <= x"80000000";
        wait until rising_edge(clk); ena <= '1';
        wait until rising_edge(clk); ena <= '0';
        wait until rising_edge(clk); wait until rising_edge(clk);
        espera("-2^31 dispara", '1', '0', '0', '1');
        reset_falla;

        -- 6. Limite cambiado desde la PC
        p_lim <= std_logic_vector(to_unsigned(100, 32));
        lectura(-1);     espera("limite 100, -1 W", '0', '1', '0', '0');
        lectura(99);     espera("limite 100, 99 W", '0', '0', '0', '1');
        lectura(100);    espera("limite 100, 100 W dispara", '1', '0', '0', '1');

        wait until rising_edge(clk);
        if errors = 0 then
            report "tb_Power_Supervisor: TODO OK" severity note;
        else
            report "tb_Power_Supervisor: " & integer'image(errors) & " FALLAS" severity failure;
        end if;
        wait;
    end process;
End Architecture sim;
