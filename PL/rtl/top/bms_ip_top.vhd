--------------------------------------------------------------------------------
-- File        : rtl/top/bms_ip_top.vhd
-- Project     : Zynq-7000 Hardware/Software Battery Management System (BMS)
-- Deliverable : D2 & D3 - Top-Level Packaged BMS PL IP Core
-- Target      : Digilent ZedBoard (xc7z020clg484-1) @ 100 MHz (0x43C2_0000)
--
-- Integrates:
--   - Block A : bms_acq_filter     (XADC DRP Sequencer + DSP48E1 IIR LPF)
--   - Block B : bms_soa_protection (Hardware-only OV/UV/OC/OT/UT Cutoffs)
--   - Block C : bms_charge_fsm     (Registered Moore Charge & Fault FSM)
--   - Block D : bms_soc_estimator  (Exact Coulomb Counter + Rest OCV ROM LUT)
--   - Block F : bms_axi_lite_slave (Lockable AXI4-Lite Slave + GIC IRQ)
--   - Sync    : 2-FF input synchronizers on external peer endpoints
--               (sec_locked_i, pwr_down_ack_i) for clean CDC
--------------------------------------------------------------------------------
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

use work.bms_pkg.all;

entity bms_ip_top is
    generic (
        G_SAMPLE_DIV_CYCLES    : positive := 100000;            -- 1 kHz @ 100 MHz
        G_FILTER_SHIFT         : natural  := 2;                 -- EMA alpha = 1/4
        G_DT_MS                : positive := 1;                 -- 1 ms per sample
        G_REST_WINDOW_SAMPLES  : positive := 16;                -- Rest OCV window
        G_EOC_DEBOUNCE_SAMPLES : positive := 8;                 -- EOC taper debounce
        G_I_EOC_MA             : integer  := C_I_EOC_DEFAULT_MA -- 130 mA (0.05C)
    );
    port (
        -- AXI4-Lite Clock & Reset (from PS7 FCLK_CLK0 @ 100 MHz + proc_sys_reset)
        s_axi_aclk      : in  std_logic;
        s_axi_aresetn   : in  std_logic;

        -- AXI4-Lite Slave Interface (M_AXI_GP0 @ 0x43C2_0000)
        s_axi_awaddr    : in  std_logic_vector(11 downto 0);
        s_axi_awprot    : in  std_logic_vector(2 downto 0);
        s_axi_awvalid   : in  std_logic;
        s_axi_awready   : out std_logic;
        s_axi_wdata     : in  std_logic_vector(31 downto 0);
        s_axi_wstrb     : in  std_logic_vector(3 downto 0);
        s_axi_wvalid    : in  std_logic;
        s_axi_wready    : out std_logic;
        s_axi_bresp     : out std_logic_vector(1 downto 0);
        s_axi_bvalid    : out std_logic;
        s_axi_bready    : in  std_logic;
        s_axi_araddr    : in  std_logic_vector(11 downto 0);
        s_axi_arprot    : in  std_logic_vector(2 downto 0);
        s_axi_arvalid   : in  std_logic;
        s_axi_arready   : out std_logic;
        s_axi_rdata     : out std_logic_vector(31 downto 0);
        s_axi_rresp     : out std_logic_vector(1 downto 0);
        s_axi_rvalid    : out std_logic;
        s_axi_rready    : in  std_logic;

        -- Analog Front-End / XADC DRP Interface (Hardware Mode: use_sim_inputs_i='0')
        use_sim_inputs_i : in  std_logic := '0';
        sim_v_mv_i       : in  unsigned(15 downto 0) := (others => '0');
        sim_i_ma_i       : in  signed(15 downto 0)   := (others => '0');
        sim_t_0p1c_i     : in  signed(15 downto 0)   := (others => '0');

        xadc_daddr_o     : out std_logic_vector(6 downto 0);
        xadc_den_o       : out std_logic;
        xadc_dwe_o       : out std_logic;
        xadc_di_o        : out std_logic_vector(15 downto 0);
        xadc_do_i        : in  std_logic_vector(15 downto 0) := (others => '0');
        xadc_drdy_i      : in  std_logic := '0';

        -- Direct Hardware Actuators (PL-Only Fail-Safe, Registered Outputs)
        chg_en_o         : out std_logic; -- Charger IC enable
        chg_fet_en_o     : out std_logic; -- Charge path MOSFET gate enable
        dis_fet_en_o     : out std_logic; -- Discharge path MOSFET gate enable
        prechg_mode_o    : out std_logic; -- Charger precharge current select
        cc_mode_o        : out std_logic; -- Charger CC mode select
        cv_mode_o        : out std_logic; -- Charger CV mode select

        -- External Control, Alert & Interrupt I/O
        sec_locked_i     : in  std_logic := '0'; -- External write-lock input
        pwr_down_ack_i   : in  std_logic := '1'; -- Shutdown acknowledge input
        low_bat_warn_o   : out std_logic;        -- SoC <= 15% warning
        crit_fault_o     : out std_logic;        -- Any latched SOA fault
        pwr_down_req_o   : out std_logic;        -- Critical UV/OT shutdown req
        bms_irq_o        : out std_logic         -- Dedicated IRQ -> Zynq GIC
    );
end entity bms_ip_top;

architecture structural of bms_ip_top is

    -- 2-FF Input Synchronizers (async input safety)
    signal sec_locked_sync_r   : std_logic_vector(1 downto 0) := (others => '0');
    signal pwr_ack_sync_r      : std_logic_vector(1 downto 0) := (others => '1');
    signal sec_locked_s        : std_logic;

    -- Block A -> Blocks B, C, D, F
    signal sample_valid_s      : std_logic;
    signal v_filt_mv_s         : unsigned(15 downto 0);
    signal i_filt_ma_s         : signed(15 downto 0);
    signal t_filt_0p1c_s       : signed(15 downto 0);

    -- Block B -> Blocks C, F & Direct HW Actuators
    signal ov_flt_s            : std_logic;
    signal uv_flt_s            : std_logic;
    signal oc_flt_s            : std_logic;
    signal ot_flt_s            : std_logic;
    signal ut_flt_s            : std_logic;
    signal soa_fault_any_s     : std_logic;
    signal hw_chg_cutoff_s     : std_logic;
    signal hw_dis_cutoff_s     : std_logic;
    signal pwr_down_req_s      : std_logic;

    -- Block C -> Block F & Actuators
    signal fsm_state_s         : t_fsm_state_code;
    signal fsm_chg_en_s        : std_logic;
    signal fsm_pre_s           : std_logic;
    signal fsm_cc_s            : std_logic;
    signal fsm_cv_s            : std_logic;
    signal fsm_done_s          : std_logic;
    signal fsm_fault_s         : std_logic;

    -- Block D -> Block F & Status Outputs
    signal soc_0p01_s          : unsigned(15 downto 0);
    signal low_bat_warn_s      : std_logic;
    signal ocv_cal_done_s      : std_logic;

    -- Block E (Milestone 8 Stretch: SoH & Dynamic SOE) -> Block F
    signal soh_reg_s           : std_logic_vector(31 downto 0) := C_SOH_DEFAULT;
    signal soe_limit_reg_s     : std_logic_vector(31 downto 0) := (others => '0');

    -- Block F -> Blocks B, C, D
    signal ctrl_bms_en_s       : std_logic;
    signal ctrl_chg_en_s       : std_logic;
    signal ctrl_ocv_cal_en_s   : std_logic;
    signal ctrl_fault_clr_s    : std_logic;
    signal config_locked_s     : std_logic;

    signal ov_thresh_s         : unsigned(15 downto 0) := C_OV_DEFAULT_MV;
    signal uv_thresh_s         : unsigned(15 downto 0) := C_UV_DEFAULT_MV;
    signal v_pre_thresh_s      : unsigned(15 downto 0) := C_VPRE_DEFAULT_MV;
    signal v_hyst_s            : unsigned(15 downto 0) := C_VHYST_DEFAULT_MV;
    signal oc_chg_thresh_s     : unsigned(15 downto 0) := C_OC_CHG_DEFAULT_MA;
    signal oc_dis_thresh_s     : unsigned(15 downto 0) := C_OC_DIS_DEFAULT_MA;
    signal ot_thresh_s         : signed(15 downto 0)   := C_OT_DEFAULT_0P1C;
    signal ut_thresh_s         : signed(15 downto 0)   := C_UT_DEFAULT_0P1C;
    signal q_nom_mas_s         : unsigned(23 downto 0) := C_QNOM_DEFAULT_MAS;
    signal init_soc_pct_s      : unsigned(7 downto 0)  := C_INIT_SOC_PCT;
    signal q_nom_load_s        : std_logic := '0';

    -- Registered Fail-Safe Physical Actuator Outputs
    signal chg_en_r            : std_logic := '0';
    signal chg_fet_en_r        : std_logic := '0';
    signal dis_fet_en_r        : std_logic := '0';

begin

    ----------------------------------------------------------------------------
    -- 2-FF Synchronizers on External Peer Inputs
    ----------------------------------------------------------------------------
    p_sync_inputs : process (s_axi_aclk)
    begin
        if rising_edge(s_axi_aclk) then
            if s_axi_aresetn = '0' then
                sec_locked_sync_r <= (others => '0');
                pwr_ack_sync_r    <= (others => '1');
            else
                sec_locked_sync_r <= sec_locked_sync_r(0) & sec_locked_i;
                pwr_ack_sync_r    <= pwr_ack_sync_r(0)    & pwr_down_ack_i;
            end if;
        end if;
    end process p_sync_inputs;

    sec_locked_s <= sec_locked_sync_r(1);

    ----------------------------------------------------------------------------
    -- Block A: XADC DRP Sequencer & Digital Low-Pass Filters
    ----------------------------------------------------------------------------
    u_block_a_acq : entity work.bms_acq_filter
        generic map (
            G_SAMPLE_DIV_CYCLES => G_SAMPLE_DIV_CYCLES,
            G_FILTER_SHIFT      => G_FILTER_SHIFT
        )
        port map (
            clk              => s_axi_aclk,
            rst_n            => s_axi_aresetn,
            use_sim_inputs_i => use_sim_inputs_i,
            sim_v_mv_i       => sim_v_mv_i,
            sim_i_ma_i       => sim_i_ma_i,
            sim_t_0p1c_i     => sim_t_0p1c_i,
            drp_daddr_o      => xadc_daddr_o,
            drp_den_o        => xadc_den_o,
            drp_dwe_o        => xadc_dwe_o,
            drp_di_o         => xadc_di_o,
            drp_do_i         => xadc_do_i,
            drp_drdy_i       => xadc_drdy_i,
            sample_valid_o   => sample_valid_s,
            v_filt_mv_o      => v_filt_mv_s,
            i_filt_ma_o      => i_filt_ma_s,
            t_filt_0p1c_o    => t_filt_0p1c_s
        );

    ----------------------------------------------------------------------------
    -- Block B: Hardware Safety Envelope (SOA) Window Comparators
    ----------------------------------------------------------------------------
    u_block_b_soa : entity work.bms_soa_protection
        port map (
            clk             => s_axi_aclk,
            rst_n           => s_axi_aresetn,
            sample_valid_i  => sample_valid_s,
            v_cell_i        => v_filt_mv_s,
            i_cell_i        => i_filt_ma_s,
            t_cell_i        => t_filt_0p1c_s,
            ov_thresh_i     => ov_thresh_s,
            uv_thresh_i     => uv_thresh_s,
            v_hyst_i        => v_hyst_s,
            oc_chg_thresh_i => oc_chg_thresh_s,
            oc_dis_thresh_i => oc_dis_thresh_s,
            ot_thresh_i     => ot_thresh_s,
            ut_thresh_i     => ut_thresh_s,
            fault_clr_i     => ctrl_fault_clr_s,
            ov_flt_o        => ov_flt_s,
            uv_flt_o        => uv_flt_s,
            oc_flt_o        => oc_flt_s,
            ot_flt_o        => ot_flt_s,
            ut_flt_o        => ut_flt_s,
            soa_fault_any_o => soa_fault_any_s,
            hw_chg_cutoff_o => hw_chg_cutoff_s,
            hw_dis_cutoff_o => hw_dis_cutoff_s,
            pwr_down_req_o  => pwr_down_req_s
        );

    ----------------------------------------------------------------------------
    -- Block C: Charge Control & Fault Protection Moore FSM (Deliverable D1)
    ----------------------------------------------------------------------------
    u_block_c_fsm : entity work.bms_charge_fsm
        generic map (
            G_I_EOC_MA             => G_I_EOC_MA,
            G_EOC_DEBOUNCE_SAMPLES => G_EOC_DEBOUNCE_SAMPLES
        )
        port map (
            clk            => s_axi_aclk,
            rst_n          => s_axi_aresetn,
            bms_en_i       => ctrl_bms_en_s,
            chg_en_i       => ctrl_chg_en_s,
            fault_clr_i    => ctrl_fault_clr_s,
            soa_fault_i    => soa_fault_any_s,
            sample_valid_i => sample_valid_s,
            v_cell_i       => v_filt_mv_s,
            i_cell_i       => i_filt_ma_s,
            ov_thresh_i    => ov_thresh_s,
            v_pre_thresh_i => v_pre_thresh_s,
            v_hyst_i       => v_hyst_s,
            fsm_state_o    => fsm_state_s,
            chg_en_o       => fsm_chg_en_s,
            prechg_mode_o  => fsm_pre_s,
            cc_mode_o      => fsm_cc_s,
            cv_mode_o      => fsm_cv_s,
            chg_done_o     => fsm_done_s,
            fsm_fault_o    => fsm_fault_s
        );

    ----------------------------------------------------------------------------
    -- Block D: SoC Estimation Engine (Coulomb Counting + Rest OCV ROM LUT)
    ----------------------------------------------------------------------------
    u_block_d_soc : entity work.bms_soc_estimator
        generic map (
            G_DT_MS               => G_DT_MS,
            G_REST_WINDOW_SAMPLES => G_REST_WINDOW_SAMPLES
        )
        port map (
            clk            => s_axi_aclk,
            rst_n          => s_axi_aresetn,
            bms_en_i       => ctrl_bms_en_s,
            ocv_cal_en_i   => ctrl_ocv_cal_en_s,
            q_nom_mas_i    => q_nom_mas_s,
            init_soc_pct_i => init_soc_pct_s,
            q_nom_load_i   => q_nom_load_s,
            sample_valid_i => sample_valid_s,
            v_cell_i       => v_filt_mv_s,
            i_cell_i       => i_filt_ma_s,
            soc_0p01_o     => soc_0p01_s,
            low_bat_warn_o => low_bat_warn_s,
            ocv_cal_done_o => ocv_cal_done_s
        );

    ----------------------------------------------------------------------------
    -- Block E: SoH Capacity/R0 Estimator & Dynamic SOE Current Limiter (M8)
    ----------------------------------------------------------------------------
    u_block_e_soh_soe : entity work.bms_soh_soe_stretch
        port map (
            clk             => s_axi_aclk,
            rst_n           => s_axi_aresetn,
            bms_en_i        => ctrl_bms_en_s,
            soa_fault_any_i => soa_fault_any_s,
            sample_valid_i  => sample_valid_s,
            v_cell_i        => v_filt_mv_s,
            i_cell_i        => i_filt_ma_s,
            t_cell_i        => t_filt_0p1c_s,
            soc_0p01_i      => soc_0p01_s,
            oc_chg_thresh_i => oc_chg_thresh_s,
            oc_dis_thresh_i => oc_dis_thresh_s,
            ot_thresh_i     => ot_thresh_s,
            ut_thresh_i     => ut_thresh_s,
            soh_reg_o       => soh_reg_s,
            soe_limit_reg_o => soe_limit_reg_s
        );

    ----------------------------------------------------------------------------
    -- Block F: Lockable AXI4-Lite Slave & GIC Interrupt Controller
    ----------------------------------------------------------------------------
    u_block_f_axi : entity work.bms_axi_lite_slave
        port map (
            s_axi_aclk      => s_axi_aclk,
            s_axi_aresetn   => s_axi_aresetn,
            s_axi_awaddr    => s_axi_awaddr,
            s_axi_awprot    => s_axi_awprot,
            s_axi_awvalid   => s_axi_awvalid,
            s_axi_awready   => s_axi_awready,
            s_axi_wdata     => s_axi_wdata,
            s_axi_wstrb     => s_axi_wstrb,
            s_axi_wvalid    => s_axi_wvalid,
            s_axi_wready    => s_axi_wready,
            s_axi_bresp     => s_axi_bresp,
            s_axi_bvalid    => s_axi_bvalid,
            s_axi_bready    => s_axi_bready,
            s_axi_araddr    => s_axi_araddr,
            s_axi_arprot    => s_axi_arprot,
            s_axi_arvalid   => s_axi_arvalid,
            s_axi_arready   => s_axi_arready,
            s_axi_rdata     => s_axi_rdata,
            s_axi_rresp     => s_axi_rresp,
            s_axi_rvalid    => s_axi_rvalid,
            s_axi_rready    => s_axi_rready,
            sec_locked_i    => sec_locked_s,
            fsm_state_i     => fsm_state_s,
            ov_flt_i        => ov_flt_s,
            uv_flt_i        => uv_flt_s,
            oc_flt_i        => oc_flt_s,
            ot_flt_i        => ot_flt_s,
            ut_flt_i        => ut_flt_s,
            low_bat_warn_i  => low_bat_warn_s,
            chg_done_i      => fsm_done_s,
            pwr_down_req_i  => pwr_down_req_s,
            vcell_meas_i    => v_filt_mv_s,
            icell_meas_i    => i_filt_ma_s,
            temp_meas_i     => t_filt_0p1c_s,
            soc_meas_i      => soc_0p01_s,
            soh_reg_i       => soh_reg_s,
            soe_limit_reg_i => soe_limit_reg_s,
            bms_en_o        => ctrl_bms_en_s,
            chg_en_o        => ctrl_chg_en_s,
            ocv_cal_en_o    => ctrl_ocv_cal_en_s,
            fault_clr_o     => ctrl_fault_clr_s,
            config_locked_o => config_locked_s,
            ov_thresh_o     => ov_thresh_s,
            uv_thresh_o     => uv_thresh_s,
            v_pre_thresh_o  => v_pre_thresh_s,
            v_hyst_o        => v_hyst_s,
            oc_chg_thresh_o => oc_chg_thresh_s,
            oc_dis_thresh_o => oc_dis_thresh_s,
            ot_thresh_o     => ot_thresh_s,
            ut_thresh_o     => ut_thresh_s,
            q_nom_mas_o     => q_nom_mas_s,
            init_soc_pct_o  => init_soc_pct_s,
            q_nom_load_o    => q_nom_load_s,
            bms_irq_o       => bms_irq_o
        );

    ----------------------------------------------------------------------------
    -- Fail-Safe Registered Hardware Actuator Output Stage (Zero Glitches)
    -- Hardware SOA cutoffs override FSM & PS7 unconditionally (Rule 1).
    ----------------------------------------------------------------------------
    p_actuators : process (s_axi_aclk)
    begin
        if rising_edge(s_axi_aclk) then
            if s_axi_aresetn = '0' then
                chg_en_r     <= '0';
                chg_fet_en_r <= '0';
                dis_fet_en_r <= '0';
            else
                chg_en_r     <= fsm_chg_en_s and (not hw_chg_cutoff_s);
                chg_fet_en_r <= fsm_chg_en_s and (not hw_chg_cutoff_s);
                dis_fet_en_r <= ctrl_bms_en_s and (not hw_dis_cutoff_s);
            end if;
        end if;
    end process p_actuators;

    chg_en_o       <= chg_en_r;
    chg_fet_en_o   <= chg_fet_en_r;
    dis_fet_en_o   <= dis_fet_en_r;
    prechg_mode_o  <= fsm_pre_s;
    cc_mode_o      <= fsm_cc_s;
    cv_mode_o      <= fsm_cv_s;

    low_bat_warn_o <= low_bat_warn_s;
    crit_fault_o   <= soa_fault_any_s;
    pwr_down_req_o <= pwr_down_req_s;

end architecture structural;
