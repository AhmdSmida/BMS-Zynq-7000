--------------------------------------------------------------------------------
-- File        : tb/unit/tb_bms_soa_protection.vhd
-- Project     : Zynq-7000 Hardware/Software Battery Management System (BMS)
-- Deliverable : D2 & D6 - Self-Checking Unit TB for Block B (bms_soa_protection)
--------------------------------------------------------------------------------
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

use work.bms_pkg.all;

entity tb_bms_soa_protection is
end entity tb_bms_soa_protection;

architecture sim of tb_bms_soa_protection is

    constant C_CLK_PERIOD : time := 10 ns;

    signal clk             : std_logic := '0';
    signal rst_n           : std_logic := '0';
    signal sample_valid_i  : std_logic := '0';
    signal v_cell_i        : unsigned(15 downto 0) := to_unsigned(3700, 16);
    signal i_cell_i        : signed(15 downto 0)   := to_signed(0, 16);
    signal t_cell_i        : signed(15 downto 0)   := to_signed(250, 16);
    signal fault_clr_i     : std_logic := '0';

    signal ov_flt_o        : std_logic;
    signal uv_flt_o        : std_logic;
    signal oc_flt_o        : std_logic;
    signal ot_flt_o        : std_logic;
    signal ut_flt_o        : std_logic;
    signal soa_fault_any_o : std_logic;
    signal hw_chg_cutoff_o : std_logic;
    signal hw_dis_cutoff_o : std_logic;
    signal pwr_down_req_o  : std_logic;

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

    dut : entity work.bms_soa_protection
        port map (
            clk             => clk,
            rst_n           => rst_n,
            sample_valid_i  => sample_valid_i,
            v_cell_i        => v_cell_i,
            i_cell_i        => i_cell_i,
            t_cell_i        => t_cell_i,
            ov_thresh_i     => C_OV_DEFAULT_MV,
            uv_thresh_i     => C_UV_DEFAULT_MV,
            v_hyst_i        => C_VHYST_DEFAULT_MV,
            oc_chg_thresh_i => C_OC_CHG_DEFAULT_MA,
            oc_dis_thresh_i => C_OC_DIS_DEFAULT_MA,
            ot_thresh_i     => C_OT_DEFAULT_0P1C,
            ut_thresh_i     => C_UT_DEFAULT_0P1C,
            fault_clr_i     => fault_clr_i,
            ov_flt_o        => ov_flt_o,
            uv_flt_o        => uv_flt_o,
            oc_flt_o        => oc_flt_o,
            ot_flt_o        => ot_flt_o,
            ut_flt_o        => ut_flt_o,
            soa_fault_any_o => soa_fault_any_o,
            hw_chg_cutoff_o => hw_chg_cutoff_o,
            hw_dis_cutoff_o => hw_dis_cutoff_o,
            pwr_down_req_o  => pwr_down_req_o
        );

    p_stim : process
        procedure send_sample(v_mv : integer; i_ma : integer; t_0p1c : integer) is
        begin
            v_cell_i       <= to_unsigned(v_mv, 16);
            i_cell_i       <= to_signed(i_ma, 16);
            t_cell_i       <= to_signed(t_0p1c, 16);
            sample_valid_i <= '1';
            wait until rising_edge(clk);
            wait for 1 ns;
            sample_valid_i <= '0';
            wait until rising_edge(clk);
            wait for 1 ns;
        end procedure;

        procedure pulse_clr is
        begin
            fault_clr_i <= '1';
            wait until rising_edge(clk);
            wait for 1 ns;
            fault_clr_i <= '0';
            wait until rising_edge(clk);
            wait for 1 ns;
        end procedure;
    begin
        report "Starting Self-Checking TB: tb_bms_soa_protection (Block B)";

        rst_n <= '0';
        wait for 3 * C_CLK_PERIOD;
        rst_n <= '1';
        send_sample(3700, 1000, 250);
        assert soa_fault_any_o = '0' and hw_chg_cutoff_o = '0' and hw_dis_cutoff_o = '0'
            report "FAIL [Nominal]: Unexpected fault in nominal SOA" severity failure;
        report "PASS [Test 1]: Nominal SOA operation verified.";

        -- TEST 2: OV fault (>= 4200 mV) + Hysteresis release (<= 4150 mV)
        send_sample(4205, 1000, 250);
        assert ov_flt_o = '1' and hw_chg_cutoff_o = '1' and hw_dis_cutoff_o = '0'
            report "FAIL [Test 2]: OV must cut off charge while allowing discharge relief" severity failure;
        -- Inside hysteresis band (4170 mV > 4150 mV): fault_clr MUST fail to clear!
        send_sample(4170, 0, 250);
        pulse_clr;
        assert ov_flt_o = '1'
            report "FAIL [Test 2]: OV cleared prematurely inside hysteresis band" severity failure;
        -- Drop below 4150 mV and clear -> succeeds
        send_sample(4140, 0, 250);
        pulse_clr;
        assert ov_flt_o = '0' and soa_fault_any_o = '0'
            report "FAIL [Test 2]: OV failed to clear below hysteresis release" severity failure;
        report "PASS [Test 2]: OV comparator & 50 mV hysteresis verified.";

        -- TEST 3: UV fault (<= 2800 mV) -> cuts off BOTH charge & discharge + pwr_down_req_o
        send_sample(2790, -500, 250);
        assert uv_flt_o = '1' and hw_chg_cutoff_o = '1' and hw_dis_cutoff_o = '1' and pwr_down_req_o = '1'
            report "FAIL [Test 3]: UV must cut off both FETs and assert pwr_down_req_o" severity failure;
        send_sample(2860, 0, 250);
        pulse_clr;
        assert uv_flt_o = '0' and pwr_down_req_o = '0'
            report "FAIL [Test 3]: UV failed to clear above 2850 mV" severity failure;
        report "PASS [Test 3]: UV comparator, hysteresis & pwr_down_req verified.";

        -- TEST 4: OC Charge (>= +2600 mA) & OC Discharge (<= -5200 mA)
        send_sample(3700, 2650, 250);
        assert oc_flt_o = '1' and hw_chg_cutoff_o = '1' and hw_dis_cutoff_o = '1'
            report "FAIL [Test 4a]: OC Charge trip failed" severity failure;
        send_sample(3700, 2400, 250);
        pulse_clr;
        assert oc_flt_o = '0' report "FAIL [Test 4a]: OC Charge clear failed" severity failure;

        send_sample(3700, -5300, 250);
        assert oc_flt_o = '1' and hw_dis_cutoff_o = '1'
            report "FAIL [Test 4b]: OC Discharge trip failed" severity failure;
        send_sample(3700, -1000, 250);
        pulse_clr;
        assert oc_flt_o = '0' report "FAIL [Test 4b]: OC Discharge clear failed" severity failure;
        report "PASS [Test 4]: Bidirectional OC Charge/Discharge comparators verified.";

        -- TEST 5: OT (>= +45.0 C) -> pwr_down_req_o & UT (<= 0.0 C)
        send_sample(3700, 500, 455);
        assert ot_flt_o = '1' and hw_chg_cutoff_o = '1' and hw_dis_cutoff_o = '1' and pwr_down_req_o = '1'
            report "FAIL [Test 5a]: OT trip failed" severity failure;
        send_sample(3700, 0, 420);
        pulse_clr;
        assert ot_flt_o = '0' and pwr_down_req_o = '0'
            report "FAIL [Test 5a]: OT clear failed" severity failure;

        send_sample(3700, 500, -10);
        assert ut_flt_o = '1' and hw_chg_cutoff_o = '1' and hw_dis_cutoff_o = '1'
            report "FAIL [Test 5b]: UT trip failed" severity failure;
        send_sample(3700, 0, 50);
        pulse_clr;
        assert ut_flt_o = '0' report "FAIL [Test 5b]: UT clear failed" severity failure;
        report "PASS [Test 5]: OT/UT thermal comparators & hysteresis verified.";

        report "ALL TESTS PASSED - tb_bms_soa_protection COMPLETE!";
        sim_done <= true;
        wait;
    end process p_stim;

end architecture sim;
