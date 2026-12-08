Library IEEE;
Use IEEE.Std_logic_1164.all;
Use IEEE.Numeric_Std.all;

-- Enlace serie con la PC: UART_RS232 + Telemetry_TX + Limit_RX.
--
-- Comprueba:
--   1. Que la trama de telemetria sale con cabecera, datos big-endian,
--      STATUS y checksum correctos, leida bit a bit en TX_PIN.
--   2. Que el limite se aplica solo al llegar el cuarto byte.
--   3. Que un envio incompleto se descarta tras GAP_CYCLES y no desfasa el
--      siguiente.

Entity tb_UART_Link is
End Entity tb_UART_Link;

Architecture sim of tb_UART_Link is
    constant CLK_PERIOD : time := 20 ns;
    constant CPB        : integer := 16;                -- ciclos por bit
    constant BIT_T      : time := CPB * CLK_PERIOD;

    signal clk : std_logic := '0';
    signal rst : std_logic := '1';

    signal rx_pin, tx_pin : std_logic := '1';
    signal tx_data, rx_data : std_logic_vector(7 downto 0);
    signal tx_start, tx_busy, rx_done : std_logic;
    signal start : std_logic := '0';
    signal limit : std_logic_vector(31 downto 0);

    signal p_act   : std_logic_vector(31 downto 0) := x"FFFFFB2E";  -- -1234
    signal v_dv    : std_logic_vector(15 downto 0) := x"04F9";      -- 127.3 V
    signal i1_ca   : std_logic_vector(15 downto 0) := x"04A1";      -- 11.85 A
    signal i2_ca   : std_logic_vector(15 downto 0) := x"8001";
    signal status  : std_logic_vector(7 downto 0)  := x"13";

    type bytes_t is array (0 to 23) of integer;
    signal errors : integer := 0;
Begin
    clk <= not clk after CLK_PERIOD / 2;

    U_UART : entity work.UART_RS232 Generic Map(CPB)
        Port Map(clk, rst, rx_pin, tx_pin, tx_data, tx_start, tx_busy, rx_data, rx_done);
    U_TEL : entity work.Telemetry_TX
        Port Map(clk, rst, start, p_act, v_dv, i1_ca, i2_ca, limit, status,
                 tx_busy, tx_data, tx_start);
    U_LIM : entity work.Limit_RX Generic Map(GAP_CYCLES => 200)
        Port Map(clk, rst, rx_data, rx_done, limit);

    stim : process
        variable got  : bytes_t;
        variable b    : std_logic_vector(7 downto 0);
        variable want : bytes_t;
        variable sum  : integer;

        procedure err(msg : string) is
        begin
            report "  ERROR: " & msg severity error;
            errors <= errors + 1;
        end procedure;

        procedure put32(base : integer; v : std_logic_vector(31 downto 0)) is
        begin
            for k in 0 to 3 loop
                want(base + k) := to_integer(unsigned(v(31 - 8*k downto 24 - 8*k)));
            end loop;
        end procedure;

        procedure read_byte(variable d : out std_logic_vector(7 downto 0)) is
        begin
            wait until tx_pin = '0';
            wait for BIT_T / 2;                          -- centro del start
            for k in 0 to 7 loop
                wait for BIT_T;
                d(k) := tx_pin;
            end loop;
            wait for BIT_T;
            if tx_pin /= '1' then
                err("falta el bit de stop");
            end if;
        end procedure;

        procedure send_byte(d : std_logic_vector(7 downto 0)) is
        begin
            rx_pin <= '0'; wait for BIT_T;
            for k in 0 to 7 loop
                rx_pin <= d(k); wait for BIT_T;
            end loop;
            rx_pin <= '1'; wait for BIT_T;
        end procedure;

        procedure check_limit(v : std_logic_vector(31 downto 0); que : string) is
        begin
            if limit /= v then
                err(que & ": limite = " & integer'image(to_integer(unsigned(limit))));
            else
                report que & ": OK" severity note;
            end if;
        end procedure;
    begin
        wait for 100 ns; rst <= '0'; wait for 100 ns;

        -- ---- 1. telemetria ----
        want(0) := 16#AA#; want(1) := 16#56#;
        put32(2, p_act); put32(6, x"0000" & v_dv); put32(10, x"0000" & i1_ca);
        put32(14, x"0000" & i2_ca); put32(18, x"000005DC");
        want(22) := to_integer(unsigned(status));
        sum := 0;
        for k in 2 to 22 loop sum := sum + want(k); end loop;
        want(23) := sum mod 256;

        wait until rising_edge(clk); start <= '1';
        wait until rising_edge(clk); start <= '0';
        -- cambiar las entradas a mitad de envio no debe afectar a la trama
        p_act <= (others => '0');
        for k in 0 to 23 loop
            read_byte(b);
            got(k) := to_integer(unsigned(b));
            if got(k) /= want(k) then
                err("byte " & integer'image(k) & " = " & integer'image(got(k))
                    & ", se esperaba " & integer'image(want(k)));
            end if;
        end loop;
        report "Trama de telemetria: 24 bytes leidos" severity note;

        -- ---- 2. limite completo ----
        check_limit(x"000005DC", "Limite inicial 1500 W");
        send_byte(x"00"); send_byte(x"00"); send_byte(x"04");
        wait for 2 * BIT_T;
        check_limit(x"000005DC", "Tres bytes: aun no se aplica");
        send_byte(x"B0");
        wait for 2 * BIT_T;
        check_limit(x"000004B0", "Cuarto byte: limite 1200");

        -- ---- 3. envio incompleto + pausa ----
        send_byte(x"12"); send_byte(x"34");
        wait for 300 * CLK_PERIOD;                       -- > GAP_CYCLES
        send_byte(x"00"); send_byte(x"01"); send_byte(x"86"); send_byte(x"A0");
        wait for 2 * BIT_T;
        check_limit(x"000186A0", "Tras un envio cortado: limite 100000");

        report "=== errores: " & integer'image(errors) & " ===" severity note;
        assert errors = 0 report "TEST FALLIDO" severity failure;
        report "TEST OK" severity note;
        wait;
    end process;
End Architecture sim;
