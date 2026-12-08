Library IEEE;
Use IEEE.Std_logic_1164.all;
Use IEEE.Numeric_Std.all;

-- Measurement_Scaler: de cuentas del MAC a decimas de volt, centesimas de
-- amper y watts.
--
-- Comprueba:
--   1. Los puntos de diseno: 580.5 cuentas de V -> 127 V, 41.87 cuentas de I
--      -> 1 A, y P = kV*kI*P_ACT.
--   2. Que la potencia negativa conserva el signo.
--   3. Contra un modelo en el testbench (raiz entera + redondeo) en un barrido.

Entity tb_Measurement_Scaler is
End Entity tb_Measurement_Scaler;

Architecture sim of tb_Measurement_Scaler is
    constant CLK_PERIOD : time := 20 ns;
    constant KV : integer := 8961;
    constant KI : integer := 9782;
    constant KP : integer := 5479;

    signal clk : std_logic := '0';
    signal rst : std_logic := '1';
    signal ena : std_logic := '0';
    signal v2, i1_2, i2_2, p_act : std_logic_vector(31 downto 0) := (others => '0');
    signal v_dv, i1_ca, i2_ca : std_logic_vector(15 downto 0);
    signal p_w : std_logic_vector(31 downto 0);
    signal rdy : std_logic;
    signal errors : integer := 0;
Begin
    clk <= not clk after CLK_PERIOD / 2;

    DUT : entity work.Measurement_Scaler
        Generic Map(KV, KI, KP)
        Port Map(clk, rst, ena, v2, i1_2, i2_2, p_act, v_dv, i1_ca, i2_ca, p_w, rdy);

    stim : process
        function isqrt(x : integer) return integer is
            variable r : integer := 0;
        begin
            while (r + 1) * (r + 1) <= x loop r := r + 1; end loop;
            return r;
        end function;

        procedure run(v, i1, i2, p : integer) is
        begin
            v2 <= std_logic_vector(to_unsigned(v, 32));
            i1_2 <= std_logic_vector(to_unsigned(i1, 32));
            i2_2 <= std_logic_vector(to_unsigned(i2, 32));
            p_act <= std_logic_vector(to_signed(p, 32));
            wait until rising_edge(clk); ena <= '1';
            wait until rising_edge(clk); ena <= '0';
            wait until rdy = '1';
            wait until rising_edge(clk);
        end procedure;

        procedure expect(got : std_logic_vector; want : integer; que : string) is
            variable g : integer;
        begin
            if got'length = 32 then g := to_integer(signed(got)); else g := to_integer(unsigned(got)); end if;
            report que & " = " & integer'image(g) severity note;
            if g /= want then
                report "  ERROR: se esperaba " & integer'image(want) severity error;
                errors <= errors + 1;
            end if;
        end procedure;

        -- Redondeo igual que el hardware: (x*K + 2^(s-1)) >> s, piso hacia -inf.
        function sc(x, k, s : integer) return integer is
            variable prod : signed(63 downto 0);
        begin
            prod := to_signed(x, 32) * to_signed(k, 32) + shift_left(to_signed(1, 64), s - 1);
            return to_integer(shift_right(prod, s));
        end function;

        variable v, i : integer;
    begin
        wait for 100 ns; rst <= '0'; wait for 100 ns;

        -- 1. Puntos de diseno. 580^2 = 336400, 581^2 = 337561 (580.5 esta entre
        -- los dos); 42^2 = 1764 cuentas de I ~ 1.003 A.
        run(337561, 1764, 0, 100000);
        expect(v_dv, 1271, "V con 581 cuentas (dV)");        -- 127.1 V
        expect(i1_ca, 100, "I1 con 42 cuentas (cA)");         -- 1.00 A
        expect(i2_ca, 0, "I2 en cero");
        expect(p_w, 523, "P con 100000 cuentas (W)");         -- 100000*0.0052249

        -- 2. Signo
        run(0, 0, 0, -100000);
        expect(p_w, -523, "P negativa (W)");          -- -522.52 redondea a -523

        -- 3. Barrido contra el modelo
        for k in 0 to 20 loop
            v := k * 97;
            i := k * 53 + 1;
            run(v * v + k, i * i, (2048 - v) * (2048 - v), k * 81234 - 700000);
            expect(v_dv, sc(isqrt(v * v + k), KV, 12), "barrido V k=" & integer'image(k));
            expect(i1_ca, sc(isqrt(i * i), KI, 12), "barrido I1");
            expect(i2_ca, sc(isqrt((2048 - v) * (2048 - v)), KI, 12), "barrido I2");
            expect(p_w, sc(k * 81234 - 700000, KP, 20), "barrido P");
        end loop;

        report "=== errores: " & integer'image(errors) & " ===" severity note;
        assert errors = 0 report "TEST FALLIDO" severity failure;
        report "TEST OK" severity note;
        wait;
    end process;
End Architecture sim;
