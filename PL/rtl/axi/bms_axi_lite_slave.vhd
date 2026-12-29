--------------------------------------------------------------------------------
-- File        : rtl/axi/bms_axi_lite_slave.vhd
-- Project     : Zynq-7000 Hardware/Software Battery Management System (BMS)
-- Deliverable : D2 - Block F: Lockable AXI4-Lite Slave & GIC IRQ Controller
-- Target      : Digilent ZedBoard (xc7z020clg484-1) @ 100 MHz (M_AXI_GP0)
-- Base Addr   : 0x43C2_0000 (Offsets 0x00 .. 0x34, 32-bit word aligned)
--
-- Safety & Access Policy Enforcement:
--   - One-Time Lock: Writing '1' to CTRL_REG[31] (CONFIG_LOCK) locks
--     thresholds (0x1C - 0x2C) permanently until hardware reset (s_axi_aresetn).
--   - External Hardware Lock: While sec_locked_i = '1', writes to 0x00,
--     0x08, and 0x1C-0x2C are blocked unconditionally; telemetry reads remain
--     active and STATUS_REG[11] & STATUS_REG[31] report locked state.
--   - GIC IRQ: Masked level-high bms_irq_o driven from registered
--     fault/warning/EOC sources.
--------------------------------------------------------------------------------
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

use work.bms_pkg.all;

entity bms_axi_lite_slave is
    port (
        -- AXI4-Lite Clock & Active-Low Synchronous Reset
        s_axi_aclk      : in  std_logic;
        s_axi_aresetn   : in  std_logic;

        -- AXI4-Lite Write Address Channel
        s_axi_awaddr    : in  std_logic_vector(11 downto 0);
        s_axi_awprot    : in  std_logic_vector(2 downto 0);
        s_axi_awvalid   : in  std_logic;
        s_axi_awready   : out std_logic;

        -- AXI4-Lite Write Data Channel
        s_axi_wdata     : in  std_logic_vector(31 downto 0);
        s_axi_wstrb     : in  std_logic_vector(3 downto 0);
        s_axi_wvalid    : in  std_logic;
        s_axi_wready    : out std_logic;

        -- AXI4-Lite Write Response Channel
        s_axi_bresp     : out std_logic_vector(1 downto 0);
        s_axi_bvalid    : out std_logic;
        s_axi_bready    : in  std_logic;

        -- AXI4-Lite Read Address Channel
        s_axi_araddr    : in  std_logic_vector(11 downto 0);
        s_axi_arprot    : in  std_logic_vector(2 downto 0);
        s_axi_arvalid   : in  std_logic;
        s_axi_arready   : out std_logic;

        -- AXI4-Lite Read Data Channel
        s_axi_rdata     : out std_logic_vector(31 downto 0);
        s_axi_rresp     : out std_logic_vector(1 downto 0);
        s_axi_rvalid    : out std_logic;
        s_axi_rready    : in  std_logic;

        -- Synchronized External Write-Lock Input
        sec_locked_i    : in  std_logic;

        -- Live Telemetry & Status Inputs (from Blocks A, B, C, D, E)
        fsm_state_i     : in  t_fsm_state_code;
        ov_flt_i        : in  std_logic;
        uv_flt_i        : in  std_logic;
        oc_flt_i        : in  std_logic;
        ot_flt_i        : in  std_logic;
        ut_flt_i        : in  std_logic;
        low_bat_warn_i  : in  std_logic;
        chg_done_i      : in  std_logic;
        pwr_down_req_i  : in  std_logic;

        vcell_meas_i    : in  unsigned(15 downto 0);
        icell_meas_i    : in  signed(15 downto 0);
        temp_meas_i     : in  signed(15 downto 0);
        soc_meas_i      : in  unsigned(15 downto 0);
        soh_reg_i       : in  std_logic_vector(31 downto 0);
        soe_limit_reg_i : in  std_logic_vector(31 downto 0);

        -- Control & Locked Configuration Outputs (to Blocks B, C, D)
        bms_en_o        : out std_logic;
        chg_en_o        : out std_logic;
        ocv_cal_en_o    : out std_logic;
        fault_clr_o     : out std_logic; -- Self-clearing 1-cycle W1P pulse
        config_locked_o : out std_logic;

        ov_thresh_o     : out unsigned(15 downto 0);
        uv_thresh_o     : out unsigned(15 downto 0);
        v_pre_thresh_o  : out unsigned(15 downto 0);
        v_hyst_o        : out unsigned(15 downto 0);
        oc_chg_thresh_o : out unsigned(15 downto 0);
        oc_dis_thresh_o : out unsigned(15 downto 0);
        ot_thresh_o     : out signed(15 downto 0);
        ut_thresh_o     : out signed(15 downto 0);
        q_nom_mas_o     : out unsigned(23 downto 0);
        init_soc_pct_o  : out unsigned(7 downto 0);
        q_nom_load_o    : out std_logic; -- 1-cycle pulse on accepted Q_NOM_REG write

        -- Dedicated PS-PL Interrupt Output to Zynq GIC
        bms_irq_o       : out std_logic
    );
end entity bms_axi_lite_slave;

architecture rtl of bms_axi_lite_slave is

    -- AXI4-Lite Handshake Registers (Independent AW / W capture, zero deadlock)
    signal aw_valid_r   : std_logic := '0';
    signal aw_addr_r    : std_logic_vector(11 downto 0) := (others => '0');
    signal w_valid_r    : std_logic := '0';
    signal w_data_r     : std_logic_vector(31 downto 0) := (others => '0');
    signal w_strb_r     : std_logic_vector(3 downto 0)  := (others => '0');
    signal b_valid_r    : std_logic := '0';

    signal ar_ready_r   : std_logic := '0';
    signal r_valid_r    : std_logic := '0';
    signal r_data_r     : std_logic_vector(31 downto 0) := (others => '0');

    -- Internal Writable Registers
    signal bms_en_r       : std_logic := '0';
    signal chg_en_r       : std_logic := '0';
    signal ocv_cal_en_r   : std_logic := '0';
    signal config_lock_r  : std_logic := '0'; -- Permanent sticky lock until reset
    signal fault_clr_r    : std_logic := '0'; -- 1-cycle W1P pulse
    signal q_nom_load_r   : std_logic := '0'; -- 1-cycle pulse on Q_NOM_REG write

    signal irq_en_r       : std_logic_vector(31 downto 0) := C_IRQ_EN_DEFAULT;
    signal v_thresh_r     : std_logic_vector(31 downto 0) := C_V_THRESH_DEFAULT;
    signal v_chg_r        : std_logic_vector(31 downto 0) := C_V_CHG_DEFAULT;
    signal i_thresh_r     : std_logic_vector(31 downto 0) := C_I_THRESH_DEFAULT;
    signal t_thresh_r     : std_logic_vector(31 downto 0) := C_T_THRESH_DEFAULT;
    signal q_nom_r        : std_logic_vector(31 downto 0) := C_Q_NOM_DEFAULT;

    signal irq_r          : std_logic := '0';

    -- Helper function: apply AXI byte-enable strobes (WSTRB) cleanly
    function apply_wstrb(
        old_val : std_logic_vector(31 downto 0);
        new_val : std_logic_vector(31 downto 0);
        strb    : std_logic_vector(3 downto 0)
    ) return std_logic_vector is
        variable res : std_logic_vector(31 downto 0);
    begin
        res := old_val;
        for b in 0 to 3 loop
            if strb(b) = '1' then
                res(b*8 + 7 downto b*8) := new_val(b*8 + 7 downto b*8);
            end if;
        end loop;
        return res;
    end function apply_wstrb;

begin

    -- Write Address / Write Data ready whenever slot is free & no pending BRESP
    s_axi_awready <= '1' when (aw_valid_r = '0' and b_valid_r = '0') else '0';
    s_axi_wready  <= '1' when (w_valid_r  = '0' and b_valid_r = '0') else '0';
    s_axi_bresp   <= "00"; -- OKAY
    s_axi_bvalid  <= b_valid_r;

    -- Read Channel outputs
    s_axi_arready <= ar_ready_r;
    s_axi_rresp   <= "00"; -- OKAY
    s_axi_rvalid  <= r_valid_r;
    s_axi_rdata   <= r_data_r;

    ----------------------------------------------------------------------------
    -- 1. AXI4-Lite Write Engine & Safety Lock Enforcement
    ----------------------------------------------------------------------------
    p_axi_write : process (s_axi_aclk)
        variable do_aw      : boolean;
        variable do_w       : boolean;
        variable wr_addr    : std_logic_vector(11 downto 0);
        variable wr_data    : std_logic_vector(31 downto 0);
        variable wr_strb    : std_logic_vector(3 downto 0);
        variable reg_idx    : std_logic_vector(3 downto 0);
        variable thresh_lck : std_logic;
        variable ctrl_next  : std_logic_vector(31 downto 0);
    begin
        if rising_edge(s_axi_aclk) then
            if s_axi_aresetn = '0' then
                aw_valid_r    <= '0';
                aw_addr_r     <= (others => '0');
                w_valid_r     <= '0';
                w_data_r      <= (others => '0');
                w_strb_r      <= (others => '0');
                b_valid_r     <= '0';

                bms_en_r      <= '0';
                chg_en_r      <= '0';
                ocv_cal_en_r  <= '0';
                config_lock_r <= '0';
                fault_clr_r   <= '0';
                q_nom_load_r  <= '0';

                irq_en_r      <= C_IRQ_EN_DEFAULT;
                v_thresh_r    <= C_V_THRESH_DEFAULT;
                v_chg_r       <= C_V_CHG_DEFAULT;
                i_thresh_r    <= C_I_THRESH_DEFAULT;
                t_thresh_r    <= C_T_THRESH_DEFAULT;
                q_nom_r       <= C_Q_NOM_DEFAULT;
            else
                -- Clear 1-cycle W1P pulses by default
                fault_clr_r  <= '0';
                q_nom_load_r <= '0';

                -- Complete write response handshake
                if (b_valid_r = '1') and (s_axi_bready = '1') then
                    b_valid_r <= '0';
                end if;

                -- Detect incoming AW and W transfers
                do_aw := (aw_valid_r = '0') and (b_valid_r = '0') and (s_axi_awvalid = '1');
                do_w  := (w_valid_r  = '0') and (b_valid_r = '0') and (s_axi_wvalid  = '1');

                if do_aw then
                    aw_addr_r  <= s_axi_awaddr;
                    aw_valid_r <= '1';
                end if;

                if do_w then
                    w_data_r  <= s_axi_wdata;
                    w_strb_r  <= s_axi_wstrb;
                    w_valid_r <= '1';
                end if;

                -- Execute write once BOTH address and data have been received
                if ((aw_valid_r = '1') or do_aw) and ((w_valid_r = '1') or do_w) and (b_valid_r = '0') then
                    if do_aw then
                        wr_addr := s_axi_awaddr;
                    else
                        wr_addr := aw_addr_r;
                    end if;

                    if do_w then
                        wr_data := s_axi_wdata;
                        wr_strb := s_axi_wstrb;
                    else
                        wr_data := w_data_r;
                        wr_strb := w_strb_r;
                    end if;

                    reg_idx    := wr_addr(5 downto 2);
                    thresh_lck := config_lock_r or sec_locked_i;

                    -- External hardware lock blocks all register writes
                    if sec_locked_i = '0' then
                        case reg_idx is
                            when "0000" => -- 0x00: CTRL_REG
                                ctrl_next := (others => '0');
                                ctrl_next(0)  := bms_en_r;
                                ctrl_next(1)  := chg_en_r;
                                ctrl_next(2)  := ocv_cal_en_r;
                                ctrl_next(31) := config_lock_r;
                                ctrl_next     := apply_wstrb(ctrl_next, wr_data, wr_strb);

                                bms_en_r     <= ctrl_next(0);
                                chg_en_r     <= ctrl_next(1);
                                ocv_cal_en_r <= ctrl_next(2);

                                -- Bit [3] FAULT_CLR: 1-cycle self-clearing pulse
                                if (wr_strb(0) = '1') and (wr_data(3) = '1') then
                                    fault_clr_r <= '1';
                                end if;

                                -- Bit [31] CONFIG_LOCK: Write-1-to-Lock (sticky until reset)
                                if (wr_strb(3) = '1') and (wr_data(31) = '1') then
                                    config_lock_r <= '1';
                                end if;

                            when "0010" => -- 0x08: IRQ_EN_REG
                                irq_en_r <= apply_wstrb(irq_en_r, wr_data, wr_strb) and x"0000003F";

                            when "0111" => -- 0x1C: V_THRESH_REG (Lockable)
                                if thresh_lck = '0' then
                                    v_thresh_r <= apply_wstrb(v_thresh_r, wr_data, wr_strb);
                                end if;

                            when "1000" => -- 0x20: V_CHG_REG (Lockable)
                                if thresh_lck = '0' then
                                    v_chg_r <= apply_wstrb(v_chg_r, wr_data, wr_strb);
                                end if;

                            when "1001" => -- 0x24: I_THRESH_REG (Lockable)
                                if thresh_lck = '0' then
                                    i_thresh_r <= apply_wstrb(i_thresh_r, wr_data, wr_strb);
                                end if;

                            when "1010" => -- 0x28: T_THRESH_REG (Lockable)
                                if thresh_lck = '0' then
                                    t_thresh_r <= apply_wstrb(t_thresh_r, wr_data, wr_strb);
                                end if;

                            when "1011" => -- 0x2C: Q_NOM_REG (Lockable + initial SoC seed)
                                if thresh_lck = '0' then
                                    q_nom_r      <= apply_wstrb(q_nom_r, wr_data, wr_strb);
                                    q_nom_load_r <= '1';
                                end if;

                            when others =>
                                -- RO or unmapped offsets safely ignored
                                null;
                        end case;
                    end if;

                    -- Consume buffered AW/W and issue BVALID
                    aw_valid_r <= '0';
                    w_valid_r  <= '0';
                    b_valid_r  <= '1';
                end if;
            end if;
        end if;
    end process p_axi_write;

    ----------------------------------------------------------------------------
    -- 2. AXI4-Lite Read Engine (Telemetry always readable even when locked)
    ----------------------------------------------------------------------------
    p_axi_read : process (s_axi_aclk)
        variable status_word : std_logic_vector(31 downto 0);
        variable ctrl_word   : std_logic_vector(31 downto 0);
    begin
        if rising_edge(s_axi_aclk) then
            if s_axi_aresetn = '0' then
                ar_ready_r <= '0';
                r_valid_r  <= '0';
                r_data_r   <= (others => '0');
            else
                ar_ready_r <= '0';

                if (r_valid_r = '1') and (s_axi_rready = '1') then
                    r_valid_r <= '0';
                elsif (s_axi_arvalid = '1') and (r_valid_r = '0') and (ar_ready_r = '0') then
                    ar_ready_r <= '1';
                    r_valid_r  <= '1';

                    -- Build live CTRL_REG & STATUS_REG readback words
                    ctrl_word     := (others => '0');
                    ctrl_word(0)  := bms_en_r;
                    ctrl_word(1)  := chg_en_r;
                    ctrl_word(2)  := ocv_cal_en_r;
                    ctrl_word(31) := config_lock_r;

                    status_word        := (others => '0');
                    status_word(2 downto 0) := fsm_state_i;
                    status_word(3)     := ov_flt_i;
                    status_word(4)     := uv_flt_i;
                    status_word(5)     := oc_flt_i;
                    status_word(6)     := ot_flt_i;
                    status_word(7)     := ut_flt_i;
                    status_word(8)     := low_bat_warn_i;
                    status_word(9)     := chg_done_i;
                    status_word(10)    := pwr_down_req_i;
                    status_word(11)    := sec_locked_i;
                    status_word(31)    := config_lock_r or sec_locked_i;

                    case s_axi_araddr(5 downto 2) is
                        when "0000" => r_data_r <= ctrl_word;
                        when "0001" => r_data_r <= status_word;
                        when "0010" => r_data_r <= irq_en_r;
                        when "0011" => r_data_r <= x"0000" & std_logic_vector(vcell_meas_i);
                        when "0100" => r_data_r <= x"0000" & std_logic_vector(icell_meas_i);
                        when "0101" => r_data_r <= x"0000" & std_logic_vector(temp_meas_i);
                        when "0110" => r_data_r <= x"0000" & std_logic_vector(soc_meas_i);
                        when "0111" => r_data_r <= v_thresh_r;
                        when "1000" => r_data_r <= v_chg_r;
                        when "1001" => r_data_r <= i_thresh_r;
                        when "1010" => r_data_r <= t_thresh_r;
                        when "1011" => r_data_r <= q_nom_r;
                        when "1100" => r_data_r <= soh_reg_i;
                        when "1101" => r_data_r <= soe_limit_reg_i;
                        when others => r_data_r <= (others => '0');
                    end case;
                end if;
            end if;
        end if;
    end process p_axi_read;

    ----------------------------------------------------------------------------
    -- 3. Registered Masked GIC Interrupt Controller
    ----------------------------------------------------------------------------
    p_irq : process (s_axi_aclk)
    begin
        if rising_edge(s_axi_aclk) then
            if s_axi_aresetn = '0' then
                irq_r <= '0';
            else
                irq_r <= (ov_flt_i and irq_en_r(0)) or
                         (uv_flt_i and irq_en_r(1)) or
                         (oc_flt_i and irq_en_r(2)) or
                         ((ot_flt_i or ut_flt_i) and irq_en_r(3)) or
                         (low_bat_warn_i and irq_en_r(4)) or
                         (chg_done_i and irq_en_r(5));
            end if;
        end if;
    end process p_irq;

    -- Control & Configuration Port Mapping
    bms_en_o        <= bms_en_r;
    chg_en_o        <= chg_en_r;
    ocv_cal_en_o    <= ocv_cal_en_r;
    fault_clr_o     <= fault_clr_r;
    config_locked_o <= config_lock_r or sec_locked_i;

    ov_thresh_o     <= unsigned(v_thresh_r(15 downto 0));
    uv_thresh_o     <= unsigned(v_thresh_r(31 downto 16));
    v_pre_thresh_o  <= unsigned(v_chg_r(15 downto 0));
    v_hyst_o        <= unsigned(v_chg_r(31 downto 16));
    oc_chg_thresh_o <= unsigned(i_thresh_r(15 downto 0));
    oc_dis_thresh_o <= unsigned(i_thresh_r(31 downto 16));
    ot_thresh_o     <= signed(t_thresh_r(15 downto 0));
    ut_thresh_o     <= signed(t_thresh_r(31 downto 16));
    q_nom_mas_o     <= unsigned(q_nom_r(23 downto 0));
    init_soc_pct_o  <= unsigned(q_nom_r(31 downto 24));
    q_nom_load_o    <= q_nom_load_r;

    bms_irq_o       <= irq_r;

end architecture rtl;
