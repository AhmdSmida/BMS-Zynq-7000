--------------------------------------------------------------------------------
-- File        : rtl/core/bms_acq_filter.vhd
-- Project     : Zynq-7000 Hardware/Software Battery Management System (BMS)
-- Deliverable : D2 - Block A: XADC DRP Sequencer & Digital Low-Pass Filters
-- Target      : Digilent ZedBoard (xc7z020clg484-1) @ 100 MHz (FCLK_CLK0)
--
-- Architecture:
--   1. Sample Tick Generator: Generates periodic conversion trigger every
--      G_SAMPLE_DIV_CYCLES clocks (default 100,000 -> 1 kHz @ 100 MHz;
--      reduced via generic in simulation for fast verification).
--   2. XADC DRP Sequencer (when use_sim_inputs_i = '0'):
--      Reads three 12-bit channels sequentially from Xilinx XADC Wizard DRP
--      matching the physical Digilent ZedBoard XADC Header (JXADC / J2):
--        - VP_VN (DRP 0x03): Cell Voltage (0..1.0 V AFE divider -> 0..5000 mV)
--        - VAUX0 (DRP 0x10): Bidirectional Shunt Current (0.5 V mid -> +/-6000 mA)
--        - VAUX8 (DRP 0x18): NTC Thermistor Linearized (-20.0 .. +80.0 degC)
--      Scaling uses fixed-point DSP48E1 multiply-shift (zero hardware dividers).
--   3. Direct Calibrated Input Mode (when use_sim_inputs_i = '1'):
--      Accepts calibrated physical V (mV), I (mA), T (0.1 degC) directly from
--      the 1-RC + R0 simulation model or digital bench emulator, feeding the
--      EXACT same digital low-pass filter pipeline.
--   4. Digital Low-Pass Filters (1st-order Exponential Moving Average / IIR):
--      y[n] = y[n-1] + (x[n] - y[n-1]) / 2^G_FILTER_SHIFT
--      First valid sample pre-loads y[0] = x[0] to prevent startup false-UV!
--------------------------------------------------------------------------------
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

entity bms_acq_filter is
    generic (
        -- Clock cycles between acquisition sweeps (100,000 = 1 kHz @ 100 MHz)
        G_SAMPLE_DIV_CYCLES : positive := 100000;
        -- IIR LPF shift k (alpha = 1 / 2^k; k=2 => alpha=0.25, fast & smooth)
        G_FILTER_SHIFT      : natural  := 2
    );
    port (
        clk               : in  std_logic;
        rst_n             : in  std_logic;

        -- Mode Select: '0' = XADC DRP Hardware, '1' = Direct Calibrated Sim/Bench Inputs
        use_sim_inputs_i  : in  std_logic;

        -- Direct Calibrated Inputs (used when use_sim_inputs_i = '1')
        sim_v_mv_i        : in  unsigned(15 downto 0);
        sim_i_ma_i        : in  signed(15 downto 0);
        sim_t_0p1c_i      : in  signed(15 downto 0);

        -- Xilinx XADC Wizard DRP Interface (used when use_sim_inputs_i = '0')
        drp_daddr_o       : out std_logic_vector(6 downto 0);
        drp_den_o         : out std_logic;
        drp_dwe_o         : out std_logic;
        drp_di_o          : out std_logic_vector(15 downto 0);
        drp_do_i          : in  std_logic_vector(15 downto 0);
        drp_drdy_i        : in  std_logic;

        -- Filtered Fixed-Point Telemetry Outputs (Block A -> Blocks B, C, D, F)
        sample_valid_o    : out std_logic;             -- 1-cycle strobe per updated triplet
        v_filt_mv_o       : out unsigned(15 downto 0); -- Unsigned Q16.0 mV
        i_filt_ma_o       : out signed(15 downto 0);   -- Signed Q15.0 mA (+chg / -dis)
        t_filt_0p1c_o     : out signed(15 downto 0)    -- Signed 16-bit in 0.1 degC
    );
end entity bms_acq_filter;

architecture rtl of bms_acq_filter is

    -- XADC DRP Channel Register Addresses (UG480 Table 3-6, ZedBoard JXADC Header)
    constant C_DRP_VP_VN : std_logic_vector(6 downto 0) := "0000011"; -- 0x03: V_cell (VP/VN)
    constant C_DRP_VAUX0 : std_logic_vector(6 downto 0) := "0010000"; -- 0x10: I_shunt (AD0P/N)
    constant C_DRP_VAUX8 : std_logic_vector(6 downto 0) := "0011000"; -- 0x18: T_ntc (AD8P/N)

    -- DSP48E1 Scaling Constants (12-bit XADC code 0..4095 in bits [15:4]):
    --   V_mv   = (raw12 * 5000) / 4096  -> 0..4999 mV
    --   I_ma   = ((raw12 - 2048) * 6000) / 2048 -> -6000..+5997 mA
    --   T_0p1c = ((raw12 * 1000) / 4096) - 200  -> -20.0..+80.0 degC
    constant C_SCALE_V_MAX_MV : unsigned(15 downto 0) := to_unsigned(5000, 16);
    constant C_SCALE_I_MAX_MA : signed(15 downto 0)   := to_signed(6000, 16);
    constant C_SCALE_T_SPAN   : signed(15 downto 0)   := to_signed(1000, 16);
    constant C_SCALE_T_OFF    : signed(15 downto 0)   := to_signed(-200, 16);

    -- Request DSP48E1 inference on scaling multiplies
    attribute use_dsp : string;

    type t_seq_state is (
        SEQ_IDLE,
        SEQ_RD_V,
        SEQ_WAIT_V,
        SEQ_RD_I,
        SEQ_WAIT_I,
        SEQ_RD_T,
        SEQ_WAIT_T,
        SEQ_FILTER
    );

    signal seq_state_r   : t_seq_state := SEQ_IDLE;
    signal tick_cnt_r    : integer range 0 to G_SAMPLE_DIV_CYCLES - 1 := 0;
    signal sample_trig   : std_logic := '0';

    -- Latched raw calibrated inputs before filtering
    signal raw_v_mv_r    : unsigned(15 downto 0) := (others => '0');
    signal raw_i_ma_r    : signed(15 downto 0)   := (others => '0');
    signal raw_t_0p1c_r  : signed(15 downto 0)   := (others => '0');

    -- Fixed-point IIR LPF accumulators with G_FILTER_SHIFT fractional bits
    -- Value stored = y * 2^G_FILTER_SHIFT for zero steady-state truncation bias
    constant C_ACC_W     : positive := 16 + G_FILTER_SHIFT + 2;
    signal v_acc_r       : signed(C_ACC_W - 1 downto 0) := (others => '0');
    signal i_acc_r       : signed(C_ACC_W - 1 downto 0) := (others => '0');
    signal t_acc_r       : signed(C_ACC_W - 1 downto 0) := (others => '0');
    signal first_samp_r  : std_logic := '1';

    -- Registered outputs
    signal sample_val_r  : std_logic := '0';
    signal v_filt_r      : unsigned(15 downto 0) := (others => '0');
    signal i_filt_r      : signed(15 downto 0)   := (others => '0');
    signal t_filt_r      : signed(15 downto 0)   := (others => '0');

    -- Helper DSP-scaled wires
    signal xadc_v_prod   : unsigned(27 downto 0);
    signal xadc_i_prod   : signed(28 downto 0);
    signal xadc_t_prod   : signed(28 downto 0);
    attribute use_dsp of xadc_v_prod : signal is "yes";
    attribute use_dsp of xadc_i_prod : signal is "yes";
    attribute use_dsp of xadc_t_prod : signal is "yes";

    signal drp_raw12_u   : unsigned(11 downto 0);
    signal drp_raw12_s   : signed(12 downto 0);

begin

    -- XADC 12-bit result resides in drp_do_i(15 downto 4)
    drp_raw12_u <= unsigned(drp_do_i(15 downto 4));
    drp_raw12_s <= signed('0' & drp_do_i(15 downto 4));

    xadc_v_prod <= drp_raw12_u * C_SCALE_V_MAX_MV;
    xadc_i_prod <= (drp_raw12_s - to_signed(2048, 13)) * C_SCALE_I_MAX_MA;
    xadc_t_prod <= drp_raw12_s * C_SCALE_T_SPAN;

    -- Read-only DRP transactions
    drp_dwe_o <= '0';
    drp_di_o  <= (others => '0');

    ----------------------------------------------------------------------------
    -- 1. Periodic Acquisition Trigger Counter
    ----------------------------------------------------------------------------
    p_tick : process (clk)
    begin
        if rising_edge(clk) then
            if rst_n = '0' then
                tick_cnt_r  <= 0;
                sample_trig <= '0';
            else
                if tick_cnt_r >= G_SAMPLE_DIV_CYCLES - 1 then
                    tick_cnt_r  <= 0;
                    sample_trig <= '1';
                else
                    tick_cnt_r  <= tick_cnt_r + 1;
                    sample_trig <= '0';
                end if;
            end if;
        end if;
    end process p_tick;

    ----------------------------------------------------------------------------
    -- 2. XADC DRP Sequencer & IIR Low-Pass Filter Pipeline
    ----------------------------------------------------------------------------
    p_seq_and_filter : process (clk)
        variable v_in_ext   : signed(C_ACC_W - 1 downto 0);
        variable i_in_ext   : signed(C_ACC_W - 1 downto 0);
        variable t_in_ext   : signed(C_ACC_W - 1 downto 0);
        variable v_acc_next : signed(C_ACC_W - 1 downto 0);
        variable i_acc_next : signed(C_ACC_W - 1 downto 0);
        variable t_acc_next : signed(C_ACC_W - 1 downto 0);
        variable v_out_s    : signed(C_ACC_W - 1 downto 0);
        variable i_out_s    : signed(C_ACC_W - 1 downto 0);
        variable t_out_s    : signed(C_ACC_W - 1 downto 0);
        variable t_scaled_s : signed(15 downto 0);
    begin
        if rising_edge(clk) then
            if rst_n = '0' then
                seq_state_r  <= SEQ_IDLE;
                drp_daddr_o  <= C_DRP_VP_VN;
                drp_den_o    <= '0';
                raw_v_mv_r   <= (others => '0');
                raw_i_ma_r   <= (others => '0');
                raw_t_0p1c_r <= (others => '0');
                v_acc_r      <= (others => '0');
                i_acc_r      <= (others => '0');
                t_acc_r      <= (others => '0');
                first_samp_r <= '1';
                sample_val_r <= '0';
                v_filt_r     <= (others => '0');
                i_filt_r     <= (others => '0');
                t_filt_r     <= (others => '0');
            else
                -- Default single-cycle pulses low
                drp_den_o    <= '0';
                sample_val_r <= '0';

                case seq_state_r is

                    when SEQ_IDLE =>
                        if sample_trig = '1' then
                            if use_sim_inputs_i = '1' then
                                -- Direct calibrated input capture
                                raw_v_mv_r   <= sim_v_mv_i;
                                raw_i_ma_r   <= sim_i_ma_i;
                                raw_t_0p1c_r <= sim_t_0p1c_i;
                                seq_state_r  <= SEQ_FILTER;
                            else
                                -- Start 3-channel XADC DRP sequence
                                seq_state_r  <= SEQ_RD_V;
                            end if;
                        end if;

                    when SEQ_RD_V =>
                        drp_daddr_o <= C_DRP_VP_VN;
                        drp_den_o   <= '1';
                        seq_state_r <= SEQ_WAIT_V;

                    when SEQ_WAIT_V =>
                        if drp_drdy_i = '1' then
                            -- Divide by 4096 via slice (27 downto 12)
                            raw_v_mv_r  <= xadc_v_prod(27 downto 12);
                            seq_state_r <= SEQ_RD_I;
                        end if;

                    when SEQ_RD_I =>
                        drp_daddr_o <= C_DRP_VAUX0;
                        drp_den_o   <= '1';
                        seq_state_r <= SEQ_WAIT_I;

                    when SEQ_WAIT_I =>
                        if drp_drdy_i = '1' then
                            -- Divide by 2048 via slice (26 downto 11)
                            raw_i_ma_r  <= xadc_i_prod(26 downto 11);
                            seq_state_r <= SEQ_RD_T;
                        end if;

                    when SEQ_RD_T =>
                        drp_daddr_o <= C_DRP_VAUX8;
                        drp_den_o   <= '1';
                        seq_state_r <= SEQ_WAIT_T;

                    when SEQ_WAIT_T =>
                        if drp_drdy_i = '1' then
                            t_scaled_s   := xadc_t_prod(27 downto 12) + C_SCALE_T_OFF;
                            raw_t_0p1c_r <= t_scaled_s;
                            seq_state_r  <= SEQ_FILTER;
                        end if;

                    when SEQ_FILTER =>
                        v_in_ext := signed(resize(raw_v_mv_r, C_ACC_W));
                        i_in_ext := resize(raw_i_ma_r, C_ACC_W);
                        t_in_ext := resize(raw_t_0p1c_r, C_ACC_W);

                        if first_samp_r = '1' then
                            -- Pre-load LPF on first sample so no false UV occurs at boot
                            v_acc_next   := shift_left(v_in_ext, G_FILTER_SHIFT);
                            i_acc_next   := shift_left(i_in_ext, G_FILTER_SHIFT);
                            t_acc_next   := shift_left(t_in_ext, G_FILTER_SHIFT);
                            first_samp_r <= '0';
                        else
                            -- Exact fixed-point EMA: acc_next = acc - (acc >> k) + x_in
                            v_acc_next := v_acc_r - shift_right(v_acc_r, G_FILTER_SHIFT) + v_in_ext;
                            i_acc_next := i_acc_r - shift_right(i_acc_r, G_FILTER_SHIFT) + i_in_ext;
                            t_acc_next := t_acc_r - shift_right(t_acc_r, G_FILTER_SHIFT) + t_in_ext;
                        end if;

                        v_acc_r <= v_acc_next;
                        i_acc_r <= i_acc_next;
                        t_acc_r <= t_acc_next;

                        v_out_s := shift_right(v_acc_next, G_FILTER_SHIFT);
                        i_out_s := shift_right(i_acc_next, G_FILTER_SHIFT);
                        t_out_s := shift_right(t_acc_next, G_FILTER_SHIFT);

                        if v_out_s < 0 then
                            v_filt_r <= (others => '0');
                        else
                            v_filt_r <= unsigned(v_out_s(15 downto 0));
                        end if;
                        i_filt_r     <= i_out_s(15 downto 0);
                        t_filt_r     <= t_out_s(15 downto 0);
                        sample_val_r <= '1';
                        seq_state_r  <= SEQ_IDLE;

                    when others =>
                        seq_state_r <= SEQ_IDLE;

                end case;
            end if;
        end if;
    end process p_seq_and_filter;

    sample_valid_o <= sample_val_r;
    v_filt_mv_o    <= v_filt_r;
    i_filt_ma_o    <= i_filt_r;
    t_filt_0p1c_o  <= t_filt_r;

end architecture rtl;
