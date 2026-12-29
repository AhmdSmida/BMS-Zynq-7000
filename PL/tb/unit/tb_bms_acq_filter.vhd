--------------------------------------------------------------------------------
-- File        : tb/unit/tb_bms_acq_filter.vhd
-- Project     : Zynq-7000 Hardware/Software Battery Management System (BMS)
-- Deliverable : D2 & D6 - Self-Checking Unit TB for Block A (bms_acq_filter)
--------------------------------------------------------------------------------
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

entity tb_bms_acq_filter is
end entity tb_bms_acq_filter;

architecture sim of tb_bms_acq_filter is

    constant C_CLK_PERIOD : time := 10 ns;

    signal clk              : std_logic := '0';
    signal rst_n            : std_logic := '0';
    signal use_sim_inputs_i : std_logic := '0';
    signal sim_v_mv_i       : unsigned(15 downto 0) := to_unsigned(3700, 16);
    signal sim_i_ma_i       : signed(15 downto 0)   := to_signed(1300, 16);
    signal sim_t_0p1c_i     : signed(15 downto 0)   := to_signed(250, 16);

    signal drp_daddr_o      : std_logic_vector(6 downto 0);
    signal drp_den_o        : std_logic;
    signal drp_dwe_o        : std_logic;
    signal drp_di_o         : std_logic_vector(15 downto 0);
    signal drp_do_i         : std_logic_vector(15 downto 0) := (others => '0');
    signal drp_drdy_i       : std_logic := '0';

    signal sample_valid_o   : std_logic;
    signal v_filt_mv_o      : unsigned(15 downto 0);
    signal i_filt_ma_o      : signed(15 downto 0);
    signal t_filt_0p1c_o    : signed(15 downto 0);

    -- Mock XADC 12-bit channel values (ZedBoard JXADC header: VP_VN, VAUX0, VAUX8)
    signal mock_vpvn_12     : unsigned(11 downto 0) := to_unsigned(3031, 12); -- ~3700 mV
    signal mock_vaux0_12    : unsigned(11 downto 0) := to_unsigned(2492, 12); -- ~+1300 mA
    signal mock_vaux8_12    : unsigned(11 downto 0) := to_unsigned(1843, 12); -- ~+25.0 degC

    signal sim_done         : boolean := false;

begin

    p_clk : process
    begin
        while not sim_done loop
            clk <= '0'; wait for C_CLK_PERIOD / 2;
            clk <= '1'; wait for C_CLK_PERIOD / 2;
        end loop;
        wait;
    end process p_clk;

    -- Mock Xilinx XADC Wizard DRP Responder (1-cycle latency)
    p_xadc_mock : process (clk)
    begin
        if rising_edge(clk) then
            drp_drdy_i <= '0';
            if drp_den_o = '1' then
                drp_drdy_i <= '1';
                case drp_daddr_o is
                    when "0000011" => drp_do_i <= std_logic_vector(mock_vpvn_12)  & "0000"; -- VP_VN (0x03)
                    when "0010000" => drp_do_i <= std_logic_vector(mock_vaux0_12) & "0000"; -- VAUX0 (0x10)
                    when "0011000" => drp_do_i <= std_logic_vector(mock_vaux8_12) & "0000"; -- VAUX8 (0x18)
                    when others    => drp_do_i <= (others => '0');
                end case;
            end if;
        end if;
    end process p_xadc_mock;

    dut : entity work.bms_acq_filter
        generic map (
            G_SAMPLE_DIV_CYCLES => 10, -- Fast sim cadence
            G_FILTER_SHIFT      => 2   -- EMA alpha = 1/4
        )
        port map (
            clk              => clk,
            rst_n            => rst_n,
            use_sim_inputs_i => use_sim_inputs_i,
            sim_v_mv_i       => sim_v_mv_i,
            sim_i_ma_i       => sim_i_ma_i,
            sim_t_0p1c_i     => sim_t_0p1c_i,
            drp_daddr_o      => drp_daddr_o,
            drp_den_o        => drp_den_o,
            drp_dwe_o        => drp_dwe_o,
            drp_di_o         => drp_di_o,
            drp_do_i         => drp_do_i,
            drp_drdy_i       => drp_drdy_i,
            sample_valid_o   => sample_valid_o,
            v_filt_mv_o      => v_filt_mv_o,
            i_filt_ma_o      => i_filt_ma_o,
            t_filt_0p1c_o    => t_filt_0p1c_o
        );

    p_stim : process
        procedure wait_sample is
        begin
            wait until rising_edge(clk) and sample_valid_o = '1';
            wait for 1 ns;
        end procedure;
    begin
        report "Starting Self-Checking TB: tb_bms_acq_filter (Block A)";

        -- Reset in XADC DRP mode
        rst_n            <= '0';
        use_sim_inputs_i <= '0';
        wait for 3 * C_CLK_PERIOD;
        rst_n            <= '1';

        -- TEST 1: First XADC DRP sample pre-loads filter immediately (no false UV!)
        wait_sample;
        assert (to_integer(v_filt_mv_o) >= 3695) and (to_integer(v_filt_mv_o) <= 3705)
            report "FAIL [Test 1]: XADC V scaling mismatch: " & integer'image(to_integer(v_filt_mv_o))
            severity failure;
        assert (to_integer(i_filt_ma_o) >= 1295) and (to_integer(i_filt_ma_o) <= 1305)
            report "FAIL [Test 1]: XADC +I scaling mismatch: " & integer'image(to_integer(i_filt_ma_o))
            severity failure;
        assert (to_integer(t_filt_0p1c_o) >= 248) and (to_integer(t_filt_0p1c_o) <= 252)
            report "FAIL [Test 1]: XADC T scaling mismatch: " & integer'image(to_integer(t_filt_0p1c_o))
            severity failure;
        report "PASS [Test 1]: XADC DRP 3-channel sequence & first-sample preload verified.";

        -- TEST 2: Negative discharge current & negative temperature in XADC mode
        -- I = -2000 mA -> raw12 = 2048 - 683 = 1365; T = -10.0 C (-100) -> raw12 = 410
        mock_vaux0_12 <= to_unsigned(1365, 12);
        mock_vaux8_12 <= to_unsigned(410, 12);
        for k in 1 to 24 loop
            wait_sample;
        end loop;
        assert (to_integer(i_filt_ma_o) <= -1980) and (to_integer(i_filt_ma_o) >= -2020)
            report "FAIL [Test 2]: XADC -I convergence mismatch: " & integer'image(to_integer(i_filt_ma_o))
            severity failure;
        assert (to_integer(t_filt_0p1c_o) <= -95) and (to_integer(t_filt_0p1c_o) >= -105)
            report "FAIL [Test 2]: XADC -T convergence mismatch: " & integer'image(to_integer(t_filt_0p1c_o))
            severity failure;
        report "PASS [Test 2]: Bidirectional XADC negative current & sub-zero temperature verified.";

        -- TEST 3: Direct calibrated mode + LPF noise spike attenuation
        use_sim_inputs_i <= '1';
        sim_v_mv_i       <= to_unsigned(3800, 16);
        sim_i_ma_i       <= to_signed(1000, 16);
        sim_t_0p1c_i     <= to_signed(250, 16);
        for k in 1 to 24 loop
            wait_sample;
        end loop;
        assert (to_integer(v_filt_mv_o) >= 3795) and (to_integer(v_filt_mv_o) <= 3805)
            report "FAIL [Test 3]: Baseline settle mismatch" severity failure;

        -- Inject a single-sample +400 mV noise glitch (4200 mV) -> LPF (alpha=0.25) limits rise to ~+100 mV!
        sim_v_mv_i <= to_unsigned(4200, 16);
        wait_sample;
        assert to_integer(v_filt_mv_o) < 3950
            report "FAIL [Test 3]: LPF failed to attenuate single-sample spike: " & integer'image(to_integer(v_filt_mv_o))
            severity failure;
        sim_v_mv_i <= to_unsigned(3800, 16);
        wait_sample;
        report "PASS [Test 3]: Digital LPF noise-spike attenuation verified.";

        report "ALL TESTS PASSED - tb_bms_acq_filter COMPLETE!";
        sim_done <= true;
        wait;
    end process p_stim;

end architecture sim;
