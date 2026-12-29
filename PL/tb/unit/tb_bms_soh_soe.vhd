--------------------------------------------------------------------------------
-- File        : tb/unit/tb_bms_soh_soe.vhd
-- Project     : Zynq-7000 Hardware/Software Battery Management System (BMS)
-- Deliverable : M8 (Stretch) - Self-Checking Unit TB for Block E (SoH & SOE)
--------------------------------------------------------------------------------
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

use work.bms_pkg.all;

entity tb_bms_soh_soe is
end entity tb_bms_soh_soe;

architecture sim of tb_bms_soh_soe is

    constant C_CLK_PERIOD : time := 10 ns;

    signal clk             : std_logic := '0';
    signal rst_n           : std_logic := '0';
    signal bms_en_i        : std_logic := '0';
    signal soa_fault_any_i : std_logic := '0';
    signal sample_valid_i  : std_logic := '0';
    signal v_cell_i        : unsigned(15 downto 0) := to_unsigned(3700, 16);
    signal i_cell_i        : signed(15 downto 0)   := to_signed(0, 16);
    signal t_cell_i        : signed(15 downto 0)   := to_signed(250, 16);
    signal soc_0p01_i      : unsigned(15 downto 0) := to_unsigned(5000, 16);

    signal soh_reg_o       : std_logic_vector(31 downto 0);
    signal soe_limit_reg_o : std_logic_vector(31 downto 0);

    signal sim_done        : boolean := false;

begin

    p_clk : process
    begin
        while not sim_done loop
            clk <= '0'; wait for C_CLK_PERIOD / 2;
            clk <= '1'; wait for C_CLK_PERIOD / 2;
        end loop;
        wait;
    end process p_clk;

    dut : entity work.bms_soh_soe_stretch
        port map (
            clk             => clk,
            rst_n           => rst_n,
            bms_en_i        => bms_en_i,
            soa_fault_any_i => soa_fault_any_i,
            sample_valid_i  => sample_valid_i,
            v_cell_i        => v_cell_i,
            i_cell_i        => i_cell_i,
            t_cell_i        => t_cell_i,
            soc_0p01_i      => soc_0p01_i,
            oc_chg_thresh_i => C_OC_CHG_DEFAULT_MA,
            oc_dis_thresh_i => C_OC_DIS_DEFAULT_MA,
            ot_thresh_i     => C_OT_DEFAULT_0P1C,
            ut_thresh_i     => C_UT_DEFAULT_0P1C,
            soh_reg_o       => soh_reg_o,
            soe_limit_reg_o => soe_limit_reg_o
        );

    p_stim : process
        variable r0_val   : integer;
        variable soh_val  : integer;
        variable chg_lim  : integer;
        variable dis_lim  : integer;

        procedure send_sample(v_mv : integer; i_ma : integer; t_0p1c : integer; soc : integer) is
        begin
            v_cell_i       <= to_unsigned(v_mv, 16);
            i_cell_i       <= to_signed(i_ma, 16);
            t_cell_i       <= to_signed(t_0p1c, 16);
            soc_0p01_i     <= to_unsigned(soc, 16);
            sample_valid_i <= '1';
            wait until rising_edge(clk);
            sample_valid_i <= '0';
            -- Allow 28 cycles for PREP + 22-bit divider + EMA + SoH stages
            for c in 1 to 28 loop
                wait until rising_edge(clk);
            end loop;
            wait for 1 ns;
        end procedure;
    begin
        report "Starting Self-Checking TB: tb_bms_soh_soe (Milestone 8 Stretch Block E)";

        rst_n <= '0';
        wait for 3 * C_CLK_PERIOD;
        rst_n <= '1';
        wait until rising_edge(clk); wait for 1 ns;

        -- TEST 1: BOL Reset Defaults (SoH = 100.00%, R0 = 70 mOhm, SOE = 0 while disabled)
        soh_val := to_integer(unsigned(soh_reg_o(15 downto 0)));
        r0_val  := to_integer(unsigned(soh_reg_o(31 downto 16)));
        assert soh_val = 10000 and r0_val = 70
            report "FAIL [Test 1]: Reset SoH/R0 mismatch" severity failure;
        report "PASS [Test 1]: BOL defaults (SoH=100.00%, R0=70 mOhm) verified.";

        -- TEST 2: Nominal SOE Limits at 25C, 50% SoC, 100% SoH -> Full 2600 mA chg / 5200 mA dis
        bms_en_i <= '1';
        send_sample(3700, 0, 250, 5000);
        chg_lim := to_integer(unsigned(soe_limit_reg_o(15 downto 0)));
        dis_lim := to_integer(unsigned(soe_limit_reg_o(31 downto 16)));
        assert chg_lim = 2600 and dis_lim = 5200
            report "FAIL [Test 2]: Nominal SOE expected 2600/5200, got " &
                   integer'image(chg_lim) & "/" & integer'image(dis_lim) severity failure;
        report "PASS [Test 2]: Nominal SOE limits (2600 mA chg / 5200 mA dis) verified.";

        -- TEST 3: Cold Guardband (5.0 C) + High SoC (90%) -> Charge 25% (650 mA), Discharge 50% (2600 mA)
        send_sample(4050, 0, 50, 9000);
        chg_lim := to_integer(unsigned(soe_limit_reg_o(15 downto 0)));
        dis_lim := to_integer(unsigned(soe_limit_reg_o(31 downto 16)));
        assert chg_lim = 650 and dis_lim = 2600
            report "FAIL [Test 3]: Cold+High-SoC SOE expected 650/2600, got " &
                   integer'image(chg_lim) & "/" & integer'image(dis_lim) severity failure;
        report "PASS [Test 3]: Dynamic Cold + High-SoC SOE derating (650 / 2600 mA) verified.";

        -- TEST 4: Online R0 Step-Response Estimation for an Aged Cell (R0 = 150 mOhm)
        -- Step current by -2000 mA with -300 mV drop -> exact dV/dI = 300/2 = 150 mOhm!
        for k in 1 to 12 loop
            send_sample(3700, 0,     250, 5000);
            send_sample(3400, -2000, 250, 5000);
        end loop;
        r0_val  := to_integer(unsigned(soh_reg_o(31 downto 16)));
        soh_val := to_integer(unsigned(soh_reg_o(15 downto 0)));
        assert (r0_val >= 145) and (r0_val <= 155)
            report "FAIL [Test 4]: Aged R0 estimator expected ~150 mOhm, got " & integer'image(r0_val)
            severity failure;
        assert (soh_val >= 7400) and (soh_val <= 7800)
            report "FAIL [Test 4]: Impedance-fade SoH expected ~76.00%, got " & integer'image(soh_val)
            severity failure;
        -- Because SoH < 85.00%, SOE should also apply 25% lifetime-extension derating (1950 / 3900 mA)!
        chg_lim := to_integer(unsigned(soe_limit_reg_o(15 downto 0)));
        dis_lim := to_integer(unsigned(soe_limit_reg_o(31 downto 16)));
        assert chg_lim = 1950 and dis_lim = 3900
            report "FAIL [Test 4]: Aged-cell SoH derating expected 1950/3900, got " &
                   integer'image(chg_lim) & "/" & integer'image(dis_lim) severity failure;
        report "PASS [Test 4]: Aged R0=" & integer'image(r0_val) & " mOhm, SoH=" &
               integer'image(soh_val) & " (0.01%), & SoH SOE derating verified.";

        -- TEST 5: Active SOA Fault forces SOE limits to 0 / 0 mA immediately
        soa_fault_any_i <= '1';
        wait until rising_edge(clk); wait for 1 ns;
        assert unsigned(soe_limit_reg_o) = 0
            report "FAIL [Test 5]: SOE limits not zeroed during SOA fault!" severity failure;
        report "PASS [Test 5]: Fail-safe zero SOE limits during SOA fault verified.";

        report "ALL TESTS PASSED - tb_bms_soh_soe COMPLETE!";
        sim_done <= true;
        wait;
    end process p_stim;

end architecture sim;
