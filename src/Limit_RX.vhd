Library IEEE;
Use IEEE.Std_logic_1164.all;
Use IEEE.Numeric_Std.all;

-- Limite de potencia desde la PC: 4 bytes big-endian, sin signo, en watts.
-- Al arrancar vale 1500 W.
--
-- El limite nuevo se aplica de golpe al llegar el cuarto byte. Antes se
-- corria byte por byte sobre el registro y el supervisor llegaba a ver
-- valores intermedios (que podian disparar una falla falsa). Si entre dos
-- bytes pasa mas de GAP_CYCLES, lo recibido se descarta: asi un byte perdido
-- no deja desfasadas las tramas siguientes.

Entity Limit_RX is
    Generic(
        GAP_CYCLES : integer := 2500000                 -- 50 ms a 50 MHz
    );
    Port(
        CLK     : in std_logic;
        RST     : in std_logic;                         -- activo en ALTO
        RX_DATA : in std_logic_vector(7 downto 0);
        RX_DONE : in std_logic;
        LIMIT   : out std_logic_vector(31 downto 0)
    );
End Entity Limit_RX;

Architecture Behavioral of Limit_RX is
    constant LIMIT_INIT : std_logic_vector(31 downto 0) := std_logic_vector(to_unsigned(1500, 32));

    signal shift : std_logic_vector(23 downto 0) := (others => '0');
    signal cnt   : integer range 0 to 3 := 0;
    signal gap   : integer range 0 to GAP_CYCLES := 0;
Begin
    process(CLK, RST)
    begin
        if RST = '1' then
            LIMIT <= LIMIT_INIT;
            shift <= (others => '0');
            cnt <= 0;
            gap <= 0;
        elsif rising_edge(CLK) then
            if RX_DONE = '1' then
                gap <= 0;
                if cnt = 3 then
                    LIMIT <= shift & RX_DATA;
                    cnt <= 0;
                else
                    shift <= shift(15 downto 0) & RX_DATA;
                    cnt <= cnt + 1;
                end if;
            elsif cnt /= 0 then
                if gap = GAP_CYCLES then
                    gap <= 0;
                    cnt <= 0;
                else
                    gap <= gap + 1;
                end if;
            end if;
        end if;
    end process;
End Architecture Behavioral;
