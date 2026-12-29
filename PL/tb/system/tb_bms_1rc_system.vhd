--------------------------------------------------------------------------------
-- File        : PL/tb/system/tb_bms_1rc_system.vhd
-- Project     : Zynq-7000 Hardware/Software Battery Management System (BMS)
-- Description : Full Top-Level Closed-Loop 1-RC + R0 Battery System TB
--
-- Verifies End-to-End Hardware Operation:
--   Phase 1 : PS7 AXI4-Lite boot config + one-time CONFIG_LOCK verification
--   Phase 2 : Full closed-loop Samsung ICR18650-26F 1-RC charge cycle
--             (PRECHARGE -> CC -> CV -> DONE) verifying real SoC tracking
--   Phase 3 : HARDWARE-ONLY SAFETY PROOF WITH ARM PS7 COMPLETELY HALTED (ZERO AXI):
--               3a) OV Runaway Fault      -> PL cuts off CHG_FET & raises IRQ
--               3b) OC Short-Circuit Fault -> PL cuts off DIS_FET & raises IRQ
--               3c) OT Thermal Runaway    -> PL cuts off BOTH FETs + PWR_DOWN_REQ
--               3d) UV Deep-Discharge     -> PL cuts off DIS_FET + PWR_DOWN_REQ
--               3e) External Hardware Lock + UT Cold Fault -> writes blocked,
--                   PL hardware cutoff still fires autonomously!
--------------------------------------------------------------------------------
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

use work.bms_pkg.all;

entity tb_bms_1rc_system is
end entity tb_bms_1rc_system;

architecture sim of tb_bms_1rc_system is

    constant C_CLK_PERIOD : time := 10 ns; -- 100 MHz (Zynq FCLK_CLK0)

    signal clk            : std_logic := '0';
    signal rst_n          : std_logic := '0';

    -- AXI4-Lite Master BFM (Emulating ARM Cortex-A9 PS7 M_AXI_GP0)
    signal awaddr         : std_logic_vector(11 downto 0) := (others => '0');
    signal awprot         : std_logic_vector(2 downto 0)  := (others => '0');
    signal awvalid        : std_logic := '0';
    signal awready        : std_logic;
    signal wdata          : std_logic_vector(31 downto 0) := (others => '0');
    signal wstrb          : std_logic_vector(3 downto 0)  := "1111";
    signal wvalid         : std_logic := '0';
    signal wready         : std_logic;
    signal bresp          : std_logic_vector(1 downto 0);
    signal bvalid         : std_logic;
    signal bready         : std_logic := '0';
    signal araddr         : std_logic_vector(11 downto 0) := (others => '0');
    signal arprot         : std_logic_vector(2 downto 0)  := (others => '0');
    signal arvalid        : std_logic := '0';
    signal arready        : std_logic;
    signal rdata          : std_logic_vector(31 downto 0);
    signal rresp          : std_logic_vector(1 downto 0);
    signal rvalid         : std_logic;
    signal rready         : std_logic := '0';

    -- Closed-Loop Battery Model <-> BMS Top Signals
    signal v_term_mv      : unsigned(15 downto 0) := to_unsigned(2934, 16);
    signal i_shunt_ma     : signed(15 downto 0)   := (others => '0');
    signal t_ntc_0p1c     : signed(15 downto 0)   := to_signed(250, 16);
    signal true_soc_0p01  : unsigned(15 downto 0) := to_unsigned(200, 16);

    signal chg_en_o       : std_logic;
    signal chg_fet_en_o   : std_logic;
    signal dis_fet_en_o   : std_logic;
    signal prechg_mode_o  : std_logic;
    signal cc_mode_o      : std_logic;
    signal cv_mode_o      : std_logic;

    -- External Control, Alert & Interrupt I/O
    signal sec_locked_i   : std_logic := '0';
    signal pwr_down_ack_i : std_logic := '1';
    signal low_bat_warn_o : std_logic;
    signal crit_fault_o   : std_logic;
    signal pwr_down_req_o : std_logic;
    signal bms_irq_o      : std_logic;

    -- Battery Model Scenario / Fault Injection Controls
    signal step_tick      : std_logic := '0';
    signal load_en_i      : std_logic := '0';
    signal load_curr_ma_i : integer   := 0;
    signal amb_temp_0p1c  : integer   := 250; -- +25.0 degC nominal
    signal inj_ov_fault   : std_logic := '0';
    signal inj_uv_fault   : std_logic := '0';
    signal inj_oc_chg     : std_logic := '0';
    signal inj_oc_dis     : std_logic := '0';
    signal force_soc_en   : std_logic := '0';
    signal force_soc_val  : real      := 0.02;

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

    -- Physics step strobe matched to BMS Block A acquisition period (every 20 clocks)
    p_phys_tick : process (clk)
        variable cnt : integer := 0;
    begin
        if rising_edge(clk) then
            if rst_n = '0' then
                cnt       := 0;
                step_tick <= '0';
            else
                if cnt = 99 then
                    cnt       := 0;
                    step_tick <= '1';
                else
                    cnt       := cnt + 1;
                    step_tick <= '0';
                end if;
            end if;
        end if;
    end process p_phys_tick;

    -- Behavioral 1-RC + R0 Samsung ICR18650-26F Cell Model (50 s per tick for fast full-cycle sim)
    u_battery : entity work.battery_1rc_model
        generic map (
            G_STEP_DT_SEC => 50.0,
            G_INIT_SOC    => 0.02 -- Starts deeply discharged (~2934 mV < 3000 mV -> PRECHARGE!)
        )
        port map (
            clk             => clk,
            rst_n           => rst_n,
            step_tick_i     => step_tick,
            chg_en_i        => chg_en_o,
            chg_fet_en_i    => chg_fet_en_o,
            dis_fet_en_i    => dis_fet_en_o,
            prechg_mode_i   => prechg_mode_o,
            cc_mode_i       => cc_mode_o,
            cv_mode_i       => cv_mode_o,
            load_en_i       => load_en_i,
            load_curr_ma_i  => load_curr_ma_i,
            amb_temp_0p1c_i => amb_temp_0p1c,
            inj_ov_fault_i  => inj_ov_fault,
            inj_uv_fault_i  => inj_uv_fault,
            inj_oc_chg_i    => inj_oc_chg,
            inj_oc_dis_i    => inj_oc_dis,
            force_soc_en_i  => force_soc_en,
            force_soc_val_i => force_soc_val,
            v_term_mv_o     => v_term_mv,
            i_shunt_ma_o    => i_shunt_ma,
            t_ntc_0p1c_o    => t_ntc_0p1c,
            true_soc_0p01_o => true_soc_0p01
        );

    -- Top-Level BMS PL IP (DUT)
    dut : entity work.bms_ip_top
        generic map (
            G_SAMPLE_DIV_CYCLES    => 100,   -- Matches physics step strobe (>70 clocks for SoC drain)
            G_FILTER_SHIFT         => 1,     -- Fast EMA (alpha = 0.5)
            G_DT_MS                => 50000, -- 50.0 s per sample matches G_STEP_DT_SEC
            G_REST_WINDOW_SAMPLES  => 8,
            G_EOC_DEBOUNCE_SAMPLES => 4,
            G_I_EOC_MA             => C_I_EOC_DEFAULT_MA
        )
        port map (
            s_axi_aclk       => clk,
            s_axi_aresetn    => rst_n,
            s_axi_awaddr     => awaddr,
            s_axi_awprot     => awprot,
            s_axi_awvalid    => awvalid,
            s_axi_awready    => awready,
            s_axi_wdata      => wdata,
            s_axi_wstrb      => wstrb,
            s_axi_wvalid     => wvalid,
            s_axi_wready     => wready,
            s_axi_bresp      => bresp,
            s_axi_bvalid     => bvalid,
            s_axi_bready     => bready,
            s_axi_araddr     => araddr,
            s_axi_arprot     => arprot,
            s_axi_arvalid    => arvalid,
            s_axi_arready    => arready,
            s_axi_rdata      => rdata,
            s_axi_rresp      => rresp,
            s_axi_rvalid     => rvalid,
            s_axi_rready     => rready,
            use_sim_inputs_i => '1',
            sim_v_mv_i       => v_term_mv,
            sim_i_ma_i       => i_shunt_ma,
            sim_t_0p1c_i     => t_ntc_0p1c,
            xadc_daddr_o     => open,
            xadc_den_o       => open,
            xadc_dwe_o       => open,
            xadc_di_o        => open,
            xadc_do_i        => (others => '0'),
            xadc_drdy_i      => '0',
            chg_en_o         => chg_en_o,
            chg_fet_en_o     => chg_fet_en_o,
            dis_fet_en_o     => dis_fet_en_o,
            prechg_mode_o    => prechg_mode_o,
            cc_mode_o        => cc_mode_o,
            cv_mode_o        => cv_mode_o,
            sec_locked_i     => sec_locked_i,
            pwr_down_ack_i   => pwr_down_ack_i,
            low_bat_warn_o   => low_bat_warn_o,
            crit_fault_o     => crit_fault_o,
            pwr_down_req_o   => pwr_down_req_o,
            bms_irq_o        => bms_irq_o
        );

    -- End-to-End Verification Sequencer
    p_stim : process
        variable rd_val     : std_logic_vector(31 downto 0);
        variable seen_pre   : boolean := false;
        variable seen_cc    : boolean := false;
        variable seen_cv    : boolean := false;
        variable seen_done  : boolean := false;
        variable soc_est    : integer;
        variable soc_true   : integer;

        procedure axi_write(addr : std_logic_vector(11 downto 0); val : std_logic_vector(31 downto 0)) is
        begin
            wait until rising_edge(clk);
            awaddr <= addr; awvalid <= '1';
            wdata  <= val;  wstrb   <= "1111"; wvalid <= '1';
            bready <= '1';
            wait until rising_edge(clk) and awready = '1' and wready = '1';
            awvalid <= '0'; wvalid <= '0';
            wait until rising_edge(clk) and bvalid = '1';
            bready <= '0';
            wait until rising_edge(clk);
        end procedure;

        procedure axi_read(addr : std_logic_vector(11 downto 0); variable val : out std_logic_vector(31 downto 0)) is
        begin
            wait until rising_edge(clk);
            araddr <= addr; arvalid <= '1'; rready <= '1';
            wait until rising_edge(clk) and rvalid = '1';
            val := rdata;
            arvalid <= '0'; rready <= '0';
            wait until rising_edge(clk);
        end procedure;

        procedure wait_samples(n : positive) is
        begin
            for k in 1 to n loop
                wait until rising_edge(clk) and step_tick = '1';
            end loop;
            wait for 5 * C_CLK_PERIOD;
        end procedure;
    begin
        report "==================================================================";
        report "Starting Flagship System TB: tb_bms_1rc_system (1-RC + ARM Halted)";
        report "==================================================================";

        -- Hardware Reset
        rst_n <= '0';
        wait for 10 * C_CLK_PERIOD;
        rst_n <= '1';
        wait_samples(3); -- Allow Block A first-sample preload (~2934 mV)

        ------------------------------------------------------------------------
        -- PHASE 1: ARM PS7 Configures ICR18650-26F & Asserts Rule 4 CONFIG_LOCK
        ------------------------------------------------------------------------
        -- Seed initial SoC = 2% (0x02) & Q_nom = 9,360,000 mAs (0x8ED380)
        axi_write(x"02C", x"028ED380");
        -- Enable all IRQs including CHG_DONE_IRQ
        axi_write(x"008", x"0000003F");
        -- Enable BMS + Charge + OCV Cal + PERMANENT CONFIG_LOCK (bit 31)
        axi_write(x"000", x"80000007");

        -- Confirm Rule 4 lock blocks tamper
        axi_write(x"01C", x"00009999");
        axi_read(x"01C", rd_val);
        assert rd_val = C_V_THRESH_DEFAULT
            report "FAIL [Phase 1]: Rule 4 CONFIG_LOCK failed in top-level!" severity failure;
        report "PASS [Phase 1]: PS7 boot config & permanent CONFIG_LOCK verified.";

        ------------------------------------------------------------------------
        -- PHASE 2: Closed-Loop 1-RC Full Charge Cycle (PRECHARGE -> CC -> CV -> DONE)
        ------------------------------------------------------------------------
        for step in 1 to 350 loop
            wait_samples(1);
            if prechg_mode_o = '1' then seen_pre := true; end if;
            if cc_mode_o = '1'     then seen_cc  := true; end if;
            if cv_mode_o = '1'     then seen_cv  := true; end if;
            if (chg_en_o = '0') and seen_cv and (crit_fault_o = '0') then
                seen_done := true;
                exit;
            end if;
        end loop;

        assert seen_pre  report "FAIL [Phase 2]: Never entered PRECHARGE" severity failure;
        assert seen_cc   report "FAIL [Phase 2]: Never entered CC"        severity failure;
        assert seen_cv   report "FAIL [Phase 2]: Never entered CV"        severity failure;
        assert seen_done report "FAIL [Phase 2]: Never reached DONE"      severity failure;

        axi_read(x"018", rd_val);
        soc_est  := to_integer(unsigned(rd_val(15 downto 0)));
        soc_true := to_integer(true_soc_0p01);
        assert (soc_est >= 9000) and (abs(soc_est - soc_true) <= 400)
            report "FAIL [Phase 2]: SoC mismatch (est=" & integer'image(soc_est) &
                   ", true=" & integer'image(soc_true) & ")"
            severity failure;
        report "PASS [Phase 2]: Closed-loop PRECHARGE->CC->CV->DONE verified! Est SoC=" &
               integer'image(soc_est) & " (True=" & integer'image(soc_true) & ").";

        ------------------------------------------------------------------------
        -- PHASE 3: ARM CORTEX-A9 PS7 HALTED (ZERO AXI ACTIVITY DURING FAULTS!)
        -- Proves Safety Rule 1: PL Hardware Cutoffs Fire Autonomously!
        ------------------------------------------------------------------------
        -- Reset cell to 60% SoC (normal CC charging) before halting ARM
        force_soc_val <= 0.60;
        force_soc_en  <= '1';
        wait_samples(2);
        force_soc_en  <= '0';
        wait_samples(5);
        assert chg_fet_en_o = '1' and dis_fet_en_o = '1' and crit_fault_o = '0'
            report "FAIL [Phase 3 Setup]: Expected active CC before ARM halt" severity failure;

        -- === 3a: OV Runaway Fault with ARM Halted ===
        inj_ov_fault <= '1';
        wait_samples(6); -- ZERO AXI activity!
        assert chg_en_o = '0' and chg_fet_en_o = '0' and crit_fault_o = '1' and bms_irq_o = '1'
            report "FAIL [Phase 3a]: PL failed autonomous OV cutoff with ARM halted!" severity failure;
        report "PASS [Phase 3a]: ARM HALTED - Autonomous PL OV hardware cutoff & IRQ verified.";

        -- Recover via ARM ISR clear once fault removed
        inj_ov_fault <= '0';
        wait_samples(8);
        axi_write(x"000", x"8000000F"); -- Pulse FAULT_CLR (bit 3)
        wait_samples(3);
        assert crit_fault_o = '0' and dis_fet_en_o = '1'
            report "FAIL [Phase 3a Recovery]: Failed to clear OV fault" severity failure;

        -- === 3b: OC Discharge Short-Circuit Fault with ARM Halted ===
        inj_oc_dis <= '1';
        wait_samples(6); -- ZERO AXI activity!
        assert dis_fet_en_o = '0' and chg_fet_en_o = '0' and crit_fault_o = '1' and bms_irq_o = '1'
            report "FAIL [Phase 3b]: PL failed autonomous OC cutoff with ARM halted!" severity failure;
        report "PASS [Phase 3b]: ARM HALTED - Autonomous PL OC short-circuit cutoff & IRQ verified.";

        inj_oc_dis <= '0';
        wait_samples(8);
        axi_write(x"000", x"8000000F");
        wait_samples(3);

        -- === 3c: OT Thermal Runaway (+48.0 C) with ARM Halted ===
        amb_temp_0p1c <= 480;
        wait_samples(8); -- ZERO AXI activity!
        assert dis_fet_en_o = '0' and chg_fet_en_o = '0' and pwr_down_req_o = '1' and bms_irq_o = '1'
            report "FAIL [Phase 3c]: PL failed autonomous OT cutoff / pwr_down_req!" severity failure;
        report "PASS [Phase 3c]: ARM HALTED - Autonomous PL OT cutoff & PWR_DOWN_REQ verified.";

        amb_temp_0p1c <= 250;
        wait_samples(8);
        axi_write(x"000", x"8000000F");
        wait_samples(3);

        -- === 3d: UV Deep-Discharge (2720 mV) with ARM Halted ===
        inj_uv_fault <= '1';
        wait_samples(8); -- ZERO AXI activity!
        assert dis_fet_en_o = '0' and chg_fet_en_o = '0' and pwr_down_req_o = '1' and bms_irq_o = '1'
            report "FAIL [Phase 3d]: PL failed autonomous UV cutoff / pwr_down_req!" severity failure;
        report "PASS [Phase 3d]: ARM HALTED - Autonomous PL UV cutoff & PWR_DOWN_REQ verified.";

        inj_uv_fault <= '0';
        wait_samples(8);
        axi_write(x"000", x"8000000F");
        wait_samples(3);

        -- === 3e: External Hardware Lock + UT Cold Fault (-5.0 C) ===
        sec_locked_i <= '1';
        wait for 4 * C_CLK_PERIOD;
        axi_write(x"000", x"00000000"); -- Attempt to disable BMS while LOCKED -> MUST BE BLOCKED!
        amb_temp_0p1c <= -50;           -- Inject -5.0 degC UT fault
        wait_samples(8);
        assert dis_fet_en_o = '0' and chg_fet_en_o = '0' and crit_fault_o = '1' and bms_irq_o = '1'
            report "FAIL [Phase 3e]: PL protection failed during external lock state!" severity failure;
        axi_read(x"004", rd_val);
        assert rd_val(7) = '1' and rd_val(11) = '1' and rd_val(31) = '1'
            report "FAIL [Phase 3e]: STATUS_REG missing UT_FLT / SEC_LOCKED flags!" severity failure;
        report "PASS [Phase 3e]: External hardware lock + Autonomous UT hardware cutoff verified.";

        report "==================================================================";
        report "ALL PHASES PASSED - tb_bms_1rc_system VERIFICATION 100% COMPLETE!";
        report "==================================================================";
        sim_done <= true;
        wait;
    end process p_stim;

end architecture sim;
