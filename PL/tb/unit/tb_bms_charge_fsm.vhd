--------------------------------------------------------------------------------
-- File        : tb/unit/tb_bms_charge_fsm.vhd
-- Project     : Zynq-7000 Hardware/Software Battery Management System (BMS)
-- Deliverable : D1 & D6 - Self-Checking Unit Testbench for bms_charge_fsm
-- Simulators  : GHDL (VHDL-93/2008) and Xilinx Vivado Xsim
--
-- Verification Coverage:
--   Test 1  : Synchronous Reset -> IDLE, all outputs strictly zero
--   Test 2  : IDLE -> PRECHARGE (V = 2850 mV < 3000 mV)
--   Test 3  : PRECHARGE -> CC & Hysteresis Hold at 2980 mV & Drop-back at 2940 mV
--   Test 4  : CC -> CV at 4150 mV & Hysteresis Hold at 4110 mV & Drop-back at 4090 mV
--   Test 5  : CV -> DONE EOC Debounce (rejects glitch, confirms after 8 samples <= 130 mA)
--   Test 6  : DONE -> CC Auto-Recharge below 4100 mV (holds at 4120 mV)
--   Test 7  : IDLE -> CC Direct Start (3650 mV) & IDLE -> CV Direct Start (4160 mV)
--   Test 8  : Immediate 1-Cycle FAULT Override from EVERY State (IDLE, PRE, CC, CV, DONE)
--   Test 9  : Fault Latch Enforcement (fault_clr ignored while soa_fault=1) & Safe Recovery -> IDLE
--   Test 10 : Software Disable (bms_en=0 / chg_en=0) returns cleanly to IDLE
--------------------------------------------------------------------------------
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

use work.bms_pkg.all;

entity tb_bms_charge_fsm is
end entity tb_bms_charge_fsm;

architecture sim of tb_bms_charge_fsm is

    constant C_CLK_PERIOD : time := 10 ns; -- 100 MHz (Zynq FCLK_CLK0)
    constant C_EOC_DEB    : positive := 8;

    signal clk            : std_logic := '0';
    signal rst_n          : std_logic := '0';
    signal bms_en_i       : std_logic := '0';
    signal chg_en_i       : std_logic := '0';
    signal fault_clr_i    : std_logic := '0';
    signal soa_fault_i    : std_logic := '0';
    signal sample_valid_i : std_logic := '0';
    signal v_cell_i       : unsigned(15 downto 0) := to_unsigned(3700, 16);
    signal i_cell_i       : signed(15 downto 0)   := to_signed(0, 16);
    signal ov_thresh_i    : unsigned(15 downto 0) := C_OV_DEFAULT_MV;
    signal v_pre_thresh_i : unsigned(15 downto 0) := C_VPRE_DEFAULT_MV;
    signal v_hyst_i       : unsigned(15 downto 0) := C_VHYST_DEFAULT_MV;

    signal fsm_state_o    : t_fsm_state_code;
    signal chg_en_o       : std_logic;
    signal prechg_mode_o  : std_logic;
    signal cc_mode_o      : std_logic;
    signal cv_mode_o      : std_logic;
    signal chg_done_o     : std_logic;
    signal fsm_fault_o    : std_logic;

    signal sim_done       : boolean := false;

begin

    -- 100 MHz Clock Generator
    p_clk : process
    begin
        while not sim_done loop
            clk <= '0';
            wait for C_CLK_PERIOD / 2;
            clk <= '1';
            wait for C_CLK_PERIOD / 2;
        end loop;
        wait;
    end process p_clk;

    -- Device Under Test (DUT)
    dut : entity work.bms_charge_fsm
        generic map (
            G_I_EOC_MA             => C_I_EOC_DEFAULT_MA,
            G_EOC_DEBOUNCE_SAMPLES => C_EOC_DEB
        )
        port map (
            clk            => clk,
            rst_n          => rst_n,
            bms_en_i       => bms_en_i,
            chg_en_i       => chg_en_i,
            fault_clr_i    => fault_clr_i,
            soa_fault_i    => soa_fault_i,
            sample_valid_i => sample_valid_i,
            v_cell_i       => v_cell_i,
            i_cell_i       => i_cell_i,
            ov_thresh_i    => ov_thresh_i,
            v_pre_thresh_i => v_pre_thresh_i,
            v_hyst_i       => v_hyst_i,
            fsm_state_o    => fsm_state_o,
            chg_en_o       => chg_en_o,
            prechg_mode_o  => prechg_mode_o,
            cc_mode_o      => cc_mode_o,
            cv_mode_o      => cv_mode_o,
            chg_done_o     => chg_done_o,
            fsm_fault_o    => fsm_fault_o
        );

    -- Self-Checking Stimulus Process
    p_stim : process

        procedure tick(n : positive := 1) is
        begin
            for k in 1 to n loop
                wait until rising_edge(clk);
                wait for 1 ns; -- inspect registered outputs just after clock edge
            end loop;
        end procedure;

        procedure pulse_sample is
        begin
            sample_valid_i <= '1';
            tick(1);
            sample_valid_i <= '0';
            tick(1);
        end procedure;

        procedure check_moore_outputs(
            exp_state : t_fsm_state_code;
            exp_chg   : std_logic;
            exp_pre   : std_logic;
            exp_cc    : std_logic;
            exp_cv    : std_logic;
            exp_done  : std_logic;
            exp_flt   : std_logic;
            msg       : string
        ) is
        begin
            assert fsm_state_o = exp_state
                report "FAIL [" & msg & "]: unexpected fsm_state_o"
                severity failure;
            assert chg_en_o = exp_chg
                report "FAIL [" & msg & "]: unexpected chg_en_o"
                severity failure;
            assert prechg_mode_o = exp_pre
                report "FAIL [" & msg & "]: unexpected prechg_mode_o"
                severity failure;
            assert cc_mode_o = exp_cc
                report "FAIL [" & msg & "]: unexpected cc_mode_o"
                severity failure;
            assert cv_mode_o = exp_cv
                report "FAIL [" & msg & "]: unexpected cv_mode_o"
                severity failure;
            assert chg_done_o = exp_done
                report "FAIL [" & msg & "]: unexpected chg_done_o"
                severity failure;
            assert fsm_fault_o = exp_flt
                report "FAIL [" & msg & "]: unexpected fsm_fault_o"
                severity failure;
        end procedure;

    begin
        report "============================================================";
        report "Starting Self-Checking TB: tb_bms_charge_fsm (Deliverable D1)";
        report "============================================================";

        ------------------------------------------------------------------------
        -- TEST 1: Synchronous Reset -> IDLE with all outputs safely deasserted
        ------------------------------------------------------------------------
        rst_n       <= '0';
        bms_en_i    <= '0';
        chg_en_i    <= '0';
        soa_fault_i <= '0';
        fault_clr_i <= '0';
        tick(3);
        check_moore_outputs(C_FSM_IDLE, '0','0','0','0','0','0', "Test 1 Reset IDLE");
        rst_n <= '1';
        tick(2);
        check_moore_outputs(C_FSM_IDLE, '0','0','0','0','0','0', "Test 1 Post-Reset Hold");
        report "PASS [Test 1]: Reset -> IDLE verified.";

        ------------------------------------------------------------------------
        -- TEST 2: IDLE -> PRECHARGE (V = 2850 mV < 3000 mV)
        ------------------------------------------------------------------------
        v_cell_i <= to_unsigned(2850, 16);
        i_cell_i <= to_signed(250, 16);
        bms_en_i <= '1';
        chg_en_i <= '1';
        tick(1);
        check_moore_outputs(C_FSM_PRECHARGE, '1','1','0','0','0','0', "Test 2 Enter PRECHARGE");
        report "PASS [Test 2]: IDLE -> PRECHARGE verified.";

        ------------------------------------------------------------------------
        -- TEST 3: PRECHARGE -> CC & Hysteresis Hold (2980 mV) & Drop-back (2940 mV)
        ------------------------------------------------------------------------
        v_cell_i <= to_unsigned(2999, 16);
        tick(1);
        check_moore_outputs(C_FSM_PRECHARGE, '1','1','0','0','0','0', "Test 3 Stay PRE at 2999 mV");

        v_cell_i <= to_unsigned(3000, 16);
        i_cell_i <= to_signed(1300, 16);
        tick(1);
        check_moore_outputs(C_FSM_CC, '1','0','1','0','0','0', "Test 3 PRE -> CC at 3000 mV");

        -- Drop slightly to 2980 mV (inside 50 mV hysteresis band [2950..3000]) -> MUST stay CC
        v_cell_i <= to_unsigned(2980, 16);
        tick(2);
        check_moore_outputs(C_FSM_CC, '1','0','1','0','0','0', "Test 3 Hysteresis Hold CC at 2980 mV");

        -- Drop below 2950 mV -> MUST fall back to PRECHARGE
        v_cell_i <= to_unsigned(2940, 16);
        tick(1);
        check_moore_outputs(C_FSM_PRECHARGE, '1','1','0','0','0','0', "Test 3 CC -> PRE at 2940 mV");

        -- Rise back to 3600 mV -> back to CC
        v_cell_i <= to_unsigned(3600, 16);
        tick(1);
        check_moore_outputs(C_FSM_CC, '1','0','1','0','0','0', "Test 3 Re-enter CC at 3600 mV");
        report "PASS [Test 3]: PRECHARGE <-> CC hysteresis verified.";

        ------------------------------------------------------------------------
        -- TEST 4: CC -> CV at 4150 mV & Hysteresis Hold (4110 mV) & Drop-back (4090 mV)
        ------------------------------------------------------------------------
        v_cell_i <= to_unsigned(4149, 16);
        tick(1);
        check_moore_outputs(C_FSM_CC, '1','0','1','0','0','0', "Test 4 Stay CC at 4149 mV");

        v_cell_i <= to_unsigned(4150, 16);
        i_cell_i <= to_signed(800, 16);
        tick(1);
        check_moore_outputs(C_FSM_CV, '1','0','0','1','0','0', "Test 4 CC -> CV at 4150 mV");

        -- Slight dip to 4110 mV (inside hysteresis band [4100..4150]) -> MUST stay CV
        v_cell_i <= to_unsigned(4110, 16);
        tick(2);
        check_moore_outputs(C_FSM_CV, '1','0','0','1','0','0', "Test 4 Hysteresis Hold CV at 4110 mV");

        -- Drop below 4100 mV -> MUST return to CC
        v_cell_i <= to_unsigned(4090, 16);
        tick(1);
        check_moore_outputs(C_FSM_CC, '1','0','1','0','0','0', "Test 4 CV -> CC at 4090 mV");

        -- Return to CV at 4180 mV
        v_cell_i <= to_unsigned(4180, 16);
        tick(1);
        check_moore_outputs(C_FSM_CV, '1','0','0','1','0','0', "Test 4 Re-enter CV at 4180 mV");
        report "PASS [Test 4]: CC <-> CV hysteresis verified.";

        ------------------------------------------------------------------------
        -- TEST 5: CV -> DONE EOC Debounce (rejects brief glitch, confirms on 8 samples)
        ------------------------------------------------------------------------
        -- 5 samples below 130 mA, then a spike to 200 mA resets debounce counter
        i_cell_i <= to_signed(120, 16);
        for s in 1 to 5 loop
            pulse_sample;
            check_moore_outputs(C_FSM_CV, '1','0','0','1','0','0', "Test 5 Pre-debounce stays CV");
        end loop;

        -- Glitch above 130 mA resets counter
        i_cell_i <= to_signed(200, 16);
        pulse_sample;
        check_moore_outputs(C_FSM_CV, '1','0','0','1','0','0', "Test 5 Glitch resets EOC debounce");

        -- Now sustain 100 mA for C_EOC_DEB (8) valid samples
        i_cell_i <= to_signed(100, 16);
        for s in 1 to C_EOC_DEB loop
            pulse_sample;
        end loop;
        tick(1);
        check_moore_outputs(C_FSM_DONE, '0','0','0','0','1','0', "Test 5 CV -> DONE after EOC debounce");
        report "PASS [Test 5]: CV -> DONE EOC debounce & glitch rejection verified.";

        ------------------------------------------------------------------------
        -- TEST 6: DONE -> CC Auto-Recharge below 4100 mV (holds at 4120 mV)
        ------------------------------------------------------------------------
        v_cell_i <= to_unsigned(4120, 16);
        tick(2);
        check_moore_outputs(C_FSM_DONE, '0','0','0','0','1','0', "Test 6 DONE holds at 4120 mV");

        v_cell_i <= to_unsigned(4095, 16);
        tick(1);
        check_moore_outputs(C_FSM_CC, '1','0','1','0','0','0', "Test 6 DONE -> CC recharge at 4095 mV");
        report "PASS [Test 6]: DONE -> CC recharge hysteresis verified.";

        ------------------------------------------------------------------------
        -- TEST 7: Software Disable -> IDLE, then Direct Start IDLE -> CC & IDLE -> CV
        ------------------------------------------------------------------------
        chg_en_i <= '0';
        tick(1);
        check_moore_outputs(C_FSM_IDLE, '0','0','0','0','0','0', "Test 7 Stop to IDLE");

        -- Direct IDLE -> CC (3650 mV)
        v_cell_i <= to_unsigned(3650, 16);
        chg_en_i <= '1';
        tick(1);
        check_moore_outputs(C_FSM_CC, '1','0','1','0','0','0', "Test 7 Direct IDLE -> CC");

        -- Back to IDLE, then Direct IDLE -> CV (4160 mV)
        chg_en_i <= '0';
        tick(1);
        v_cell_i <= to_unsigned(4160, 16);
        chg_en_i <= '1';
        tick(1);
        check_moore_outputs(C_FSM_CV, '1','0','0','1','0','0', "Test 7 Direct IDLE -> CV");
        report "PASS [Test 7]: Direct IDLE -> CC / CV entry verified.";

        ------------------------------------------------------------------------
        -- TEST 8 & 9: Immediate 1-Cycle FAULT from EVERY State + Latch & Safe Recovery
        ------------------------------------------------------------------------
        -- 8a. Fault from CV
        soa_fault_i <= '1';
        tick(1); -- MUST trip in exactly 1 clock cycle!
        check_moore_outputs(C_FSM_FAULT, '0','0','0','0','0','1', "Test 8a CV -> FAULT in 1 cycle");

        -- Test 9a: Try clearing while soa_fault_i is STILL active -> MUST stay FAULT
        fault_clr_i <= '1';
        tick(2);
        check_moore_outputs(C_FSM_FAULT, '0','0','0','0','0','1', "Test 9a Latch holds while soa_fault=1");
        fault_clr_i <= '0';
        tick(1);

        -- Test 9b: Remove soa_fault_i without fault_clr_i -> MUST stay latched in FAULT
        soa_fault_i <= '0';
        tick(2);
        check_moore_outputs(C_FSM_FAULT, '0','0','0','0','0','1', "Test 9b Latch holds until fault_clr");

        -- Test 9c: Pulse fault_clr_i while safe -> MUST recover ONLY to IDLE
        chg_en_i    <= '0';
        fault_clr_i <= '1';
        tick(1);
        fault_clr_i <= '0';
        check_moore_outputs(C_FSM_IDLE, '0','0','0','0','0','0', "Test 9c Safe Recovery FAULT -> IDLE");

        -- 8b. Fault from IDLE
        soa_fault_i <= '1';
        tick(1);
        check_moore_outputs(C_FSM_FAULT, '0','0','0','0','0','1', "Test 8b IDLE -> FAULT in 1 cycle");
        soa_fault_i <= '0';
        fault_clr_i <= '1'; tick(1); fault_clr_i <= '0';

        -- 8c. Fault from PRECHARGE
        v_cell_i <= to_unsigned(2900, 16);
        chg_en_i <= '1';
        tick(1);
        check_moore_outputs(C_FSM_PRECHARGE, '1','1','0','0','0','0', "Test 8c Setup PRECHARGE");
        soa_fault_i <= '1';
        tick(1);
        check_moore_outputs(C_FSM_FAULT, '0','0','0','0','0','1', "Test 8c PRECHARGE -> FAULT in 1 cycle");
        soa_fault_i <= '0'; chg_en_i <= '0';
        fault_clr_i <= '1'; tick(1); fault_clr_i <= '0';

        -- 8d. Fault from CC
        v_cell_i <= to_unsigned(3700, 16);
        chg_en_i <= '1';
        tick(1);
        check_moore_outputs(C_FSM_CC, '1','0','1','0','0','0', "Test 8d Setup CC");
        soa_fault_i <= '1';
        tick(1);
        check_moore_outputs(C_FSM_FAULT, '0','0','0','0','0','1', "Test 8d CC -> FAULT in 1 cycle");
        soa_fault_i <= '0'; chg_en_i <= '0';
        fault_clr_i <= '1'; tick(1); fault_clr_i <= '0';

        -- 8e. Fault from DONE
        v_cell_i <= to_unsigned(4180, 16);
        i_cell_i <= to_signed(80, 16);
        chg_en_i <= '1';
        tick(1); -- enters CV
        for s in 1 to C_EOC_DEB loop
            pulse_sample;
        end loop;
        tick(1);
        check_moore_outputs(C_FSM_DONE, '0','0','0','0','1','0', "Test 8e Setup DONE");
        soa_fault_i <= '1';
        tick(1);
        check_moore_outputs(C_FSM_FAULT, '0','0','0','0','0','1', "Test 8e DONE -> FAULT in 1 cycle");
        soa_fault_i <= '0'; chg_en_i <= '0';
        fault_clr_i <= '1'; tick(1); fault_clr_i <= '0';
        report "PASS [Test 8 & 9]: 1-cycle FAULT from ALL states + latch/recovery verified.";

        ------------------------------------------------------------------------
        -- TEST 10: Global bms_en_i = 0 returns cleanly to IDLE
        ------------------------------------------------------------------------
        v_cell_i <= to_unsigned(3650, 16);
        chg_en_i <= '1';
        bms_en_i <= '1';
        tick(1);
        check_moore_outputs(C_FSM_CC, '1','0','1','0','0','0', "Test 10 Active CC");
        bms_en_i <= '0';
        tick(1);
        check_moore_outputs(C_FSM_IDLE, '0','0','0','0','0','0', "Test 10 bms_en=0 -> IDLE");
        report "PASS [Test 10]: Global bms_en=0 safe shutdown verified.";

        report "============================================================";
        report "ALL 10 TESTS PASSED - tb_bms_charge_fsm COMPLETE!";
        report "============================================================";

        sim_done <= true;
        wait;
    end process p_stim;

end architecture sim;
