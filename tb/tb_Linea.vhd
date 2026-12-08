Library IEEE;
Use IEEE.Std_logic_1164.all;
Use IEEE.Numeric_Std.all;
Use IEEE.Math_Real.all;

-- Modo fase-fase (V_LINEA = true): Phase_Delay -> Power_MAC_Engine -> Scaler.
--
-- Senales sinteticas ya sin DC (lo que sale de DC_Bias_Removal), 84 muestras
-- por ciclo. El ZMPT mide V_AB = 229 V rms (493.4 cuentas, V_RAW a 0.85 V pico), I1 = I_A e
-- I2 = I_C, 5 A rms (41.87 cuentas/A), con la carga atrasada phi grados.
--
-- Comprueba:
--   1. Secuencia ABC: V = 229.0 V, I = 5.00 A y P = sqrt(3)*229*5*cos(phi)
--      para phi = 75 (motor en vacio), 30 y 0 grados.
--   2. Secuencia ACB: P ~ 0 (la senal de que hay que cambiar ZMPT/SCT2).
--   3. ZMPT con los cables al reves: P = -P.

Entity tb_Linea is
End Entity tb_Linea;

Architecture sim of tb_Linea is
    constant CLK_PERIOD : time := 20 ns;
    constant SPS        : integer := 40;      -- ciclos de reloj por muestra
    constant WINDOW     : integer := 4032;

    signal clk : std_logic := '0';
    signal rst : std_logic := '1';
    signal dat_rdy, dat_rdy_d1 : std_logic := '0';
    signal va, i1, i2, vb, vc : std_logic_vector(11 downto 0) := (others => '0');
    signal p_act, v2, i1_2, i2_2 : std_logic_vector(31 downto 0);
    signal calc_rdy, scl_rdy : std_logic;
    signal v_dv, i1_ca, i2_ca : std_logic_vector(15 downto 0);
    signal p_w : std_logic_vector(31 downto 0);
    signal errors : integer := 0;
Begin
    clk <= not clk after CLK_PERIOD / 2;

    process(clk) begin
        if rising_edge(clk) then dat_rdy_d1 <= dat_rdy; end if;
    end process;

    U_PH  : entity work.Phase_Delay Generic Map(28, 56)
            Port Map(clk, rst, dat_rdy_d1, va, vb, vc);
    U_MAC : entity work.Power_MAC_Engine Generic Map(V_LINEA => true)
            Port Map(clk, rst, dat_rdy, va, vb, vc, i1, i2, p_act, v2, i1_2, i2_2, calc_rdy);
    U_SCL : entity work.Measurement_Scaler Generic Map(19010, 9782, 11623)
            Port Map(clk, rst, calc_rdy, v2, i1_2, i2_2, p_act, v_dv, i1_ca, i2_ca, p_w, scl_rdy);

    stim : process
        constant W  : real := MATH_2_PI / 84.0;
        constant VP : real := 493.425 * sqrt(2.0) / sqrt(4032.0 / 4096.0);  -- cuentas pico
        constant IP : real := 5.0 * 41.87 * sqrt(2.0) / sqrt(4032.0 / 4096.0);
        variable n  : integer := 0;

        function q(x : real) return std_logic_vector is
        begin
            return std_logic_vector(to_signed(integer(round(x)), 12));
        end function;

        -- Corre dos ventanas (la primera llena la linea de retardo) y revisa
        -- la segunda. seq = +1 ABC, -1 ACB. zpol = -1: ZMPT al reves.
        procedure caso(nombre : string; phi_deg : real; seq : real; zpol : real) is
            variable phi, t, a, b, c, p_esp, p_got : real;
        begin
            phi := phi_deg * MATH_PI / 180.0;
            for k in 1 to 2 * WINDOW loop
                t := W * real(n);
                a := 0.0;
                b := -seq * MATH_2_PI / 3.0;
                c :=  seq * MATH_2_PI / 3.0;
                -- V_AB = V_A - V_B con V fase = VP/sqrt(3) -> amplitud VP, adelantada 30
                va <= q(zpol * VP / sqrt(3.0) * (cos(t + a) - cos(t + b)));
                i1 <= q(IP * cos(t + a - phi));
                i2 <= q(IP * cos(t + c - phi));
                n := n + 1;
                wait until rising_edge(clk);
                dat_rdy <= '1';
                wait until rising_edge(clk);
                dat_rdy <= '0';
                for j in 1 to SPS - 2 loop wait until rising_edge(clk); end loop;
            end loop;
            p_esp := zpol * sqrt(3.0) * 229.0 * 5.0 * cos(phi);
            if seq < 0.0 then p_esp := 0.0; end if;
            p_got := real(to_integer(signed(p_w)));
            report nombre & ": V=" & integer'image(to_integer(unsigned(v_dv)))
                 & " dV  I1=" & integer'image(to_integer(unsigned(i1_ca)))
                 & " cA  I2=" & integer'image(to_integer(unsigned(i2_ca)))
                 & " cA  P=" & integer'image(integer(p_got))
                 & " W (esperado " & integer'image(integer(round(p_esp))) & ")";
            -- tolerancia: 0.5 % de V e I, 1 % de S = sqrt(3)*V*I en P
            if abs(real(to_integer(unsigned(v_dv))) - 2290.0) > 11.5
               or abs(real(to_integer(unsigned(i1_ca))) - 500.0) > 3.0
               or abs(real(to_integer(unsigned(i2_ca))) - 500.0) > 3.0
               or abs(p_got - p_esp) > 0.01 * sqrt(3.0) * 229.0 * 5.0 then
                report "FALLA " & nombre severity error;
                errors <= errors + 1;
            end if;
        end procedure;
    begin
        wait for 5 * CLK_PERIOD;
        rst <= '0';
        wait until rising_edge(clk);

        caso("ABC phi=75", 75.0,  1.0,  1.0);
        caso("ABC phi=30", 30.0,  1.0,  1.0);
        caso("ABC phi=0 ",  0.0,  1.0,  1.0);
        caso("ACB phi=30", 30.0, -1.0,  1.0);
        caso("ZMPT inv  ", 30.0,  1.0, -1.0);

        if errors = 0 then
            report "tb_Linea: TODO OK" severity note;
        else
            report "tb_Linea: " & integer'image(errors) & " FALLAS" severity failure;
        end if;
        wait;
    end process;
End Architecture sim;
