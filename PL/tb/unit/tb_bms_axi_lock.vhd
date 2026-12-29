--------------------------------------------------------------------------------
-- File        : PL/tb/unit/tb_bms_axi_lock.vhd
-- Project     : Zynq-7000 Hardware/Software Battery Management System (BMS)
-- Description : Self-Checking AXI4-Lite Slave & Register Lock Testbench
--------------------------------------------------------------------------------
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

use work.bms_pkg.all;

entity tb_bms_axi_lock is
end entity tb_bms_axi_lock;

architecture sim of tb_bms_axi_lock is

    constant C_CLK_PERIOD : time := 10 ns;

    signal clk            : std_logic := '0';
    signal rst_n          : std_logic := '0';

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

    signal sec_locked_i   : std_logic := '0';
    signal ov_flt_i       : std_logic := '0';
    signal bms_en_o       : std_logic;
    signal chg_en_o       : std_logic;
    signal ocv_cal_en_o   : std_logic;
    signal fault_clr_o    : std_logic;
    signal config_locked_o: std_logic;
    signal ov_thresh_o    : unsigned(15 downto 0);
    signal uv_thresh_o    : unsigned(15 downto 0);
    signal v_pre_thresh_o : unsigned(15 downto 0);
    signal v_hyst_o       : unsigned(15 downto 0);
    signal oc_chg_thresh_o: unsigned(15 downto 0);
    signal oc_dis_thresh_o: unsigned(15 downto 0);
    signal ot_thresh_o    : signed(15 downto 0);
    signal ut_thresh_o    : signed(15 downto 0);
    signal q_nom_mas_o    : unsigned(23 downto 0);
    signal init_soc_pct_o : unsigned(7 downto 0);
    signal q_nom_load_o   : std_logic;
    signal bms_irq_o      : std_logic;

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

    dut : entity work.bms_axi_lite_slave
        port map (
            s_axi_aclk      => clk,
            s_axi_aresetn   => rst_n,
            s_axi_awaddr    => awaddr,
            s_axi_awprot    => awprot,
            s_axi_awvalid   => awvalid,
            s_axi_awready   => awready,
            s_axi_wdata     => wdata,
            s_axi_wstrb     => wstrb,
            s_axi_wvalid    => wvalid,
            s_axi_wready    => wready,
            s_axi_bresp     => bresp,
            s_axi_bvalid    => bvalid,
            s_axi_bready    => bready,
            s_axi_araddr    => araddr,
            s_axi_arprot    => arprot,
            s_axi_arvalid   => arvalid,
            s_axi_arready   => arready,
            s_axi_rdata     => rdata,
            s_axi_rresp     => rresp,
            s_axi_rvalid    => rvalid,
            s_axi_rready    => rready,
            sec_locked_i    => sec_locked_i,
            fsm_state_i     => C_FSM_CC,
            ov_flt_i        => ov_flt_i,
            uv_flt_i        => '0',
            oc_flt_i        => '0',
            ot_flt_i        => '0',
            ut_flt_i        => '0',
            low_bat_warn_i  => '0',
            chg_done_i      => '0',
            pwr_down_req_i  => '0',
            vcell_meas_i    => to_unsigned(3720, 16),
            icell_meas_i    => to_signed(1300, 16),
            temp_meas_i     => to_signed(265, 16),
            soc_meas_i      => to_unsigned(5425, 16),
            soh_reg_i       => C_SOH_DEFAULT,
            soe_limit_reg_i => (others => '0'),
            bms_en_o        => bms_en_o,
            chg_en_o        => chg_en_o,
            ocv_cal_en_o    => ocv_cal_en_o,
            fault_clr_o     => fault_clr_o,
            config_locked_o => config_locked_o,
            ov_thresh_o     => ov_thresh_o,
            uv_thresh_o     => uv_thresh_o,
            v_pre_thresh_o  => v_pre_thresh_o,
            v_hyst_o        => v_hyst_o,
            oc_chg_thresh_o => oc_chg_thresh_o,
            oc_dis_thresh_o => oc_dis_thresh_o,
            ot_thresh_o     => ot_thresh_o,
            ut_thresh_o     => ut_thresh_o,
            q_nom_mas_o     => q_nom_mas_o,
            init_soc_pct_o  => init_soc_pct_o,
            q_nom_load_o    => q_nom_load_o,
            bms_irq_o       => bms_irq_o
        );

    p_stim : process
        variable rd_val : std_logic_vector(31 downto 0);

        procedure axi_write(addr : std_logic_vector(11 downto 0); val : std_logic_vector(31 downto 0)) is
        begin
            wait until rising_edge(clk);
            awaddr  <= addr;
            awvalid <= '1';
            wdata   <= val;
            wstrb   <= "1111";
            wvalid  <= '1';
            bready  <= '1';
            wait until rising_edge(clk) and awready = '1' and wready = '1';
            awvalid <= '0';
            wvalid  <= '0';
            wait until rising_edge(clk) and bvalid = '1';
            assert bresp = "00" report "FAIL: AXI BRESP not OKAY" severity failure;
            bready  <= '0';
            wait until rising_edge(clk);
        end procedure;

        procedure axi_read(addr : std_logic_vector(11 downto 0); variable val : out std_logic_vector(31 downto 0)) is
        begin
            wait until rising_edge(clk);
            araddr  <= addr;
            arvalid <= '1';
            rready  <= '1';
            wait until rising_edge(clk) and rvalid = '1';
            val     := rdata;
            assert rresp = "00" report "FAIL: AXI RRESP not OKAY" severity failure;
            arvalid <= '0';
            rready  <= '0';
            wait until rising_edge(clk);
        end procedure;
    begin
        report "Starting Self-Checking TB: tb_bms_axi_lock (Block F AXI4-Lite & Locks)";

        rst_n <= '0';
        wait for 4 * C_CLK_PERIOD;
        rst_n <= '1';
        wait for 2 * C_CLK_PERIOD;

        -- TEST 1: Verify ICR18650-26F Reset Defaults
        axi_read(x"01C", rd_val);
        assert rd_val = C_V_THRESH_DEFAULT report "FAIL [Test 1]: V_THRESH default mismatch" severity failure;
        axi_read(x"024", rd_val);
        assert rd_val = C_I_THRESH_DEFAULT report "FAIL [Test 1]: I_THRESH default mismatch" severity failure;
        axi_read(x"02C", rd_val);
        assert rd_val = C_Q_NOM_DEFAULT    report "FAIL [Test 1]: Q_NOM default mismatch" severity failure;
        report "PASS [Test 1]: All ICR18650-26F reset register defaults verified.";

        -- TEST 2: Unlocked writes to threshold registers succeed
        axi_write(x"01C", x"0B22105E"); -- UV=2850 mV, OV=4190 mV
        axi_read(x"01C", rd_val);
        assert rd_val = x"0B22105E" report "FAIL [Test 2]: Unlocked write failed" severity failure;
        report "PASS [Test 2]: Unlocked threshold write verified.";

        -- TEST 3: External hardware lock (sec_locked_i = '1') blocks writes to 0x00, 0x08, 0x1C-0x2C
        sec_locked_i <= '1';
        wait for 2 * C_CLK_PERIOD;
        axi_write(x"01C", x"0000FFFF"); -- Attempt illegal OV tamper while LOCKED
        axi_write(x"000", x"00000003"); -- Attempt illegal CTRL write while LOCKED
        axi_write(x"008", x"00000000"); -- Attempt masking IRQs while LOCKED

        axi_read(x"01C", rd_val);
        assert rd_val = x"0B22105E" report "FAIL [Test 3]: V_THRESH tampered during Security LOCKED!" severity failure;
        axi_read(x"000", rd_val);
        assert rd_val = x"00000000" report "FAIL [Test 3]: CTRL_REG tampered during Security LOCKED!" severity failure;
        axi_read(x"008", rd_val);
        assert rd_val = C_IRQ_EN_DEFAULT report "FAIL [Test 3]: IRQ_EN tampered during Security LOCKED!" severity failure;
        -- Telemetry reads must STILL succeed while LOCKED
        axi_read(x"004", rd_val);
        assert rd_val(11) = '1' and rd_val(31) = '1' report "FAIL [Test 3]: STATUS lock flags not set" severity failure;
        axi_read(x"00C", rd_val);
        assert rd_val = x"00000E88" report "FAIL [Test 3]: VCELL telemetry read failed while LOCKED" severity failure;
        sec_locked_i <= '0';
        wait for 2 * C_CLK_PERIOD;
        report "PASS [Test 3]: External hardware lock write-blocking + RO telemetry verified.";

        -- TEST 4: One-Time CONFIG_LOCK via CTRL_REG[31] = 1
        axi_write(x"000", x"80000007"); -- BMS_EN=1, CHG_EN=1, OCV_CAL=1, CONFIG_LOCK=1
        axi_read(x"004", rd_val);
        assert rd_val(31) = '1' report "FAIL [Test 4]: STATUS_REG[31] LOCKED_FLAG not set" severity failure;

        -- Attempt to clear CONFIG_LOCK and overwrite thresholds -> MUST BE BLOCKED!
        axi_write(x"000", x"00000007"); -- Try clearing bit 31
        axi_write(x"01C", x"00009999"); -- Try overwriting V_THRESH
        axi_write(x"028", x"0000FFFF"); -- Try overwriting T_THRESH
        axi_write(x"02C", x"00000001"); -- Try overwriting Q_NOM

        axi_read(x"000", rd_val);
        assert rd_val(31) = '1' report "FAIL [Test 4]: CONFIG_LOCK was cleared without reset!" severity failure;
        axi_read(x"01C", rd_val);
        assert rd_val = x"0B22105E" report "FAIL [Test 4]: V_THRESH overwritten after CONFIG_LOCK!" severity failure;
        axi_read(x"028", rd_val);
        assert rd_val = C_T_THRESH_DEFAULT report "FAIL [Test 4]: T_THRESH overwritten after CONFIG_LOCK!" severity failure;
        report "PASS [Test 4]: Rule 4 (Permanent CONFIG_LOCK until reset) verified.";

        -- TEST 5: GIC IRQ Masking Verification
        ov_flt_i <= '1';
        wait for 2 * C_CLK_PERIOD;
        assert bms_irq_o = '1' report "FAIL [Test 5]: bms_irq_o failed to assert on OV_FLT" severity failure;
        axi_write(x"008", x"00000000"); -- Mask all IRQs
        wait for 2 * C_CLK_PERIOD;
        assert bms_irq_o = '0' report "FAIL [Test 5]: bms_irq_o failed to mask" severity failure;
        report "PASS [Test 5]: GIC IRQ generation & masking verified.";

        report "ALL TESTS PASSED - tb_bms_axi_lock COMPLETE!";
        sim_done <= true;
        wait;
    end process p_stim;

end architecture sim;
