library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

entity rxdv_link_detector is
    generic (
        TIMEOUT: positive := 3
    );
    port (
        sys_clk_i : in std_logic; -- sys clk
        rst_n_i : in std_logic; -- async

        rx_dv_i : in std_logic; -- mac clk domain
        second_pulse_i : in std_logic; -- sys clk domain

        linkup_o : out std_logic

    );
end entity;

architecture rtl of rxdv_link_detector is
    signal second_pulse_lat : std_logic;
    signal rxdv_sync : STD_LOGIC_VECTOR(3 downto 0);
    signal idle_seconds : integer range 0 to TIMEOUT;
begin



process (sys_clk_i, rst_n_i)
begin
    if (rst_n_i = '0') then
        second_pulse_lat <= '0';
        rxdv_sync <= (others => '0');
        linkup_o <= '0';
    elsif rising_edge(sys_clk_i) then
        second_pulse_lat <= second_pulse_i;
        rxdv_sync <= rxdv_sync(2 downto 0) & rx_dv_i;
        if (second_pulse_i = '1' and second_pulse_lat = '0') then
            if (idle_seconds = TIMEOUT) then
                linkup_o <= '0';
            else
                idle_seconds <= idle_seconds + 1;
            end if;            
        end if;
        if (rxdv_sync(3) = '0' and rxdv_sync (2) = '1') then
            linkup_o <= '1';
            idle_seconds <= 0;
        end if;
    end if;
end process;

end architecture;