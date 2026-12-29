--------------------------------------------------------------------------------
-- File        : tb/unit/tb_bms_soc_estimator.vhd
-- Project     : Zynq-7000 Hardware/Software Battery Management System (BMS)
-- Deliverable : D2 & D6 - Self-Checking Unit TB for Block D (bms_soc_estimator)
--------------------------------------------------------------------------------
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

use work.bms_pkg.all;

entity tb_bms_soc_estimator is
end entity tb_bms_soc_estimator;

architecture sim of tb_bms_soc_estimator is

    constant C_CLK_PERIOD : time := 10 ns;

    signal clk            : std_logic := '0';
    signal rst_n          : std_logic := '0';
    signal bms_en_i       : std_logic := '0';
    signal ocv_cal_en_i   : std_logic := '0';
    signal q_nom_mas_i    : unsigned(23 downto 0) := C_QNOM_DEFAULT_MAS; -- 9,360,000 mAs
    signal init_soc_pct_i : unsigned(7 downto 0)  := C_INIT_SOC_PCT;     -- 50%
    signal q_nom_load_i   : std_logic := '0';
    signal sample_valid_i : std_logic := '0';
    signal v_cell_i       : unsigned(15 downto 0) := to_unsigned(3690, 16);
    signal i_cell_i       : signed(15 downto 0)   := to_signed(0, 16);

    signal soc_0p01_o     : unsigned(15 downto 0);
    signal low_bat_warn_o : std_logic;
    signal ocv_cal_done_o : std_logic;

    signal sim_done       : boolean := false;

begin

    p_clk : process
    begin
        while not sim_done loop
            clk <= '0'; wait for C_CLK_PERIOD / 2;
            clk <= '1'; wait for C_CLK_PERIOD / 2;
        end loop;
        wait;
    end process p_clk;

    -- Use G_DT_MS = 1000 (1 second per sample tick) for fast exact arithmetic test:
    -- At 1C (+2600 mA), 36 seconds = exactly +1.00% (+100 in 0.01% units)!
    dut : entity work.bms_soc_estimator
        generic map (
            G_DT_MS               => 1000,
            G_REST_WINDOW_SAMPLES => 8
        )
        port map (
            clk            => clk,
            rst_n          => rst_n,
            bms_en_i       => bms_en_i,
            ocv_cal_en_i   => ocv_cal_en_i,
            q_nom_mas_i    => q_nom_mas_i,
            init_soc_pct_i => init_soc_pct_i,
            q_nom_load_i   => q_nom_load_i,
            sample_valid_i => sample_valid_i,
            v_cell_i       => v_cell_i,
            i_cell_i       => i_cell_i,
            soc_0p01_o     => soc_0p01_o,
            low_bat_warn_o => low_bat_warn_o,
            ocv_cal_done_o => ocv_cal_done_o
        );

    p_stim : process
        procedure send_sample(v_mv : integer; i_ma : integer) is
        begin
            v_cell_i       <= to_unsigned(v_mv, 16);
            i_cell_i       <= to_signed(i_ma, 16);
            sample_valid_i <= '1';
            wait until rising_edge(clk);
            sample_valid_i <= '0';
            -- Allow 10 clocks for divider-free fractional drain
            for c in 1 to 10 loop
                wait until rising_edge(clk);
            end loop;
            wait for 1 ns;
        end procedure;
    begin
        report "Starting Self-Checking TB: tb_bms_soc_estimator (Block D)";

        -- TEST 1: Reset default = 50.00% (5000 = 0x1388)
        rst_n <= '0';
        wait for 3 * C_CLK_PERIOD;
        rst_n <= '1';
        wait until rising_edge(clk); wait for 1 ns;
        assert to_integer(soc_0p01_o) = 5000 and low_bat_warn_o = '0'
            report "FAIL [Test 1]: Reset SoC not 5000" severity failure;
        report "PASS [Test 1]: Reset SoC = 50.00% (0x1388) verified.";

        -- TEST 2: Exact Coulomb Counting Charge: +2600 mA (1C) for 36 s = EXACTLY +1.00% (+100)
        bms_en_i     <= '1';
        ocv_cal_en_i <= '0';
        for s in 1 to 36 loop
            send_sample(3750, 2600);
        end loop;
        assert to_integer(soc_0p01_o) = 5100
            report "FAIL [Test 2]: Expected 5100 (+1.00%), got " & integer'image(to_integer(soc_0p01_o))
            severity failure;
        report "PASS [Test 2]: Exact 1C Coulomb Counting charge (+1.00% in 36 s) verified.";

        -- TEST 3: Exact Coulomb Counting Discharge: -2600 mA for 72 s = EXACTLY -2.00% (-200 -> 4900)
        for s in 1 to 72 loop
            send_sample(3650, -2600);
        end loop;
        assert to_integer(soc_0p01_o) = 4900
            report "FAIL [Test 3]: Expected 4900, got " & integer'image(to_integer(soc_0p01_o))
            severity failure;
        report "PASS [Test 3]: Exact 1C Coulomb Counting discharge (-2.00% in 72 s) verified.";

        -- TEST 4: Q_NOM_REG Seed Reload (14%) -> triggers low_bat_warn_o (<= 15.00%)
        init_soc_pct_i <= to_unsigned(14, 8);
        q_nom_load_i   <= '1';
        wait until rising_edge(clk);
        q_nom_load_i   <= '0';
        wait until rising_edge(clk); wait for 1 ns;
        assert to_integer(soc_0p01_o) = 1400 and low_bat_warn_o = '1'
            report "FAIL [Test 4]: Seed to 14% / low_bat_warn failed" severity failure;
        report "PASS [Test 4]: Q_NOM_REG initial seed & low_bat_warn_o verified.";

        -- TEST 5: Rest OCV ROM LUT Calibration corrects drifted SoC
        -- Currently SoC=14.00%, but rested cell voltage is 3935 mV (75.00% OCV in ICR18650-26F LUT!)
        ocv_cal_en_i <= '1';
        for s in 1 to 8 loop
            send_sample(3935, 10); -- |I| = 10 mA <= 50 mA rest threshold
        end loop;
        assert to_integer(soc_0p01_o) = 7500 and low_bat_warn_o = '0'
            report "FAIL [Test 5]: Rest OCV LUT correction expected 7500, got " & integer'image(to_integer(soc_0p01_o))
            severity failure;
        report "PASS [Test 5]: Rest OCV ROM LUT drift correction (3935 mV -> 75.00%) verified.";

        report "ALL TESTS PASSED - tb_bms_soc_estimator COMPLETE!";
        sim_done <= true;
        wait;
    end process p_stim;

end architecture sim;
