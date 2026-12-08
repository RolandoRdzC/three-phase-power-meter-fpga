Library IEEE;
Use IEEE.Std_logic_1164.all;
Use IEEE.Numeric_Std.all;

Entity Power_Supervisor is
    Port(
        CLK         : in std_logic;
        RST         : in std_logic;
        ENA         : in std_logic;
        FAULT_RESET : in std_logic;
        P_ACT       : in std_logic_vector(31 downto 0);
        P_LIMIT     : in std_logic_vector(31 downto 0);
        
        RELAY_OUT   : out std_logic;
        LED_G       : out std_logic;
        LED_Y       : out std_logic;
        LED_R       : out std_logic;
        FAULT_OUT   : out std_logic         -- '1' desde la falla hasta FAULT_RESET
    );
End Entity Power_Supervisor;

Architecture Behavioral of Power_Supervisor is
    signal limit_50 : unsigned(31 downto 0);
    signal limit_87 : unsigned(31 downto 0);
    signal p_actual : unsigned(31 downto 0);
    signal p_max    : unsigned(31 downto 0);
    
    signal fault_latch : std_logic := '0';
Begin

    FAULT_OUT <= fault_latch;

    -- P_ACT viene CON SIGNO (watts). Se compara su magnitud: si se leyera como
    -- unsigned, el ruido en reposo (-1 W tras el redondeo hacia abajo del
    -- escalador) valdria 4294967295 W y enclavaria la falla con el motor parado.
    -- Con |P| un SCT al reves sigue disparando si la potencia real pasa el limite.
    -- 0 - P en 32 bits leido como unsigned da |P| incluso para -2^31.
    p_actual <= unsigned(P_ACT) when P_ACT(31) = '0'
                else unsigned(std_logic_vector(0 - signed(P_ACT)));
    p_max    <= unsigned(P_LIMIT);

    limit_50 <= shift_right(p_max, 1); 
    limit_87 <= shift_right(p_max, 1) + shift_right(p_max, 2) + shift_right(p_max, 3);

    process(CLK, RST)
    begin
        if RST = '1' then
            fault_latch <= '0';
            RELAY_OUT <= '0';
            LED_G <= '0';
            LED_Y <= '0';
            LED_R <= '0';
        elsif rising_edge(CLK) then
            if FAULT_RESET = '0' then
                fault_latch <= '0';
            elsif ENA = '1' and p_actual >= p_max then
                fault_latch <= '1';
            end if;

            if fault_latch = '1' then
                RELAY_OUT <= '1';
                LED_R <= '1';
                LED_Y <= '0';
                LED_G <= '0';
            elsif ENA = '1' then
                if p_actual >= limit_87 then
                    RELAY_OUT <= '0';
                    LED_R <= '1';
                    LED_Y <= '0';
                    LED_G <= '0';
                elsif p_actual >= limit_50 then
                    RELAY_OUT <= '0';
                    LED_R <= '0';
                    LED_Y <= '1';
                    LED_G <= '0';
                else
                    RELAY_OUT <= '0';
                    LED_R <= '0';
                    LED_Y <= '0';
                    LED_G <= '1';
                end if;
            end if;
        end if;
    end process;

End Architecture Behavioral;
