--------------------------------------------------------------------------------
-- File        : rtl/core/bms_soc_estimator.vhd
-- Project     : Zynq-7000 Hardware/Software Battery Management System (BMS)
-- Deliverable : D2 - Block D: State-of-Charge (SoC) Estimation Engine
-- Target      : Digilent ZedBoard (xc7z020clg484-1) @ 100 MHz (FCLK_CLK0)
--
-- Algorithm (Divider-Free Exact Fixed-Point Coulomb Counting + Pipelined OCV LUT):
--   1. Exact Coulomb Counting:
--      1 LSB of SOC_REG = 0.01% = Q_nom / 10000.
--      With Q_nom in mAs (Q_NOM_MAS), 1 LSB = Q_NOM_MAS (in 0.1 uAs units).
--      Each filtered sample adds delta_q = I_cell (mA) * G_DT_MS * 10 (0.1 uAs)
--      to a signed fractional remainder accumulator frac_acc_r (pipelined DSP).
--      Between samples (at 100 MHz), a single comparator + add/sub drains
--      frac_acc_r in exact +/-Q_NOM_MAS steps into soc_0p01_r (0..10000).
--   2. 3-Stage Pipelined Rest OCV ROM LUT Calibration (1 DSP48E1, >140 MHz):
--      When ocv_cal_en_i = '1' and |I_cell| <= 50 mA for G_REST_WINDOW_SAMPLES:
--        - Stage 1: Segment index lookup & delta_mv / slope / base registration
--        - Stage 2: Single registered DSP48E1 multiply (delta_mv * slope_q12)
--        - Stage 3: Shift-right 12 + base addition, clamped to [0..10000]
--   3. Initial SoC Seeding:
--      Reset loads 50.00% (0x1388). Writing Q_NOM_REG reloads init_soc_pct*100.
--------------------------------------------------------------------------------
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

use work.bms_pkg.all;

entity bms_soc_estimator is
    generic (
        -- Effective physical time represented by each sample_valid_i tick (ms)
        G_DT_MS               : positive := 1;
        -- Consecutive rest samples (|I| <= 50 mA) required before OCV correction
        G_REST_WINDOW_SAMPLES : positive := 16
    );
    port (
        clk             : in  std_logic;
        rst_n           : in  std_logic;

        -- Control & Seeding Inputs (Block F)
        bms_en_i        : in  std_logic;              -- CTRL_REG[0]: Enable integration
        ocv_cal_en_i    : in  std_logic;              -- CTRL_REG[2]: Enable Rest OCV correction
        q_nom_mas_i     : in  unsigned(23 downto 0);  -- Q_NOM_REG[23:0]: mAs (default 9,360,000)
        init_soc_pct_i  : in  unsigned(7 downto 0);   -- Q_NOM_REG[31:24]: 0..100 %
        q_nom_load_i    : in  std_logic;              -- 1-cycle strobe on unlocked Q_NOM_REG write

        -- Filtered Telemetry (Block A)
        sample_valid_i  : in  std_logic;
        v_cell_i        : in  unsigned(15 downto 0);  -- Filtered Cell Voltage (mV)
        i_cell_i        : in  signed(15 downto 0);    -- Filtered Current (mA, +chg / -dis)

        -- Outputs (to Block F & Status Pins)
        soc_0p01_o      : out unsigned(15 downto 0);  -- 0..10000 (0.00% .. 100.00%)
        low_bat_warn_o  : out std_logic;              -- '1' when SoC <= 15.00%
        ocv_cal_done_o  : out std_logic               -- 1-cycle pulse when Rest OCV calibration applied
    );
end entity bms_soc_estimator;

architecture rtl of bms_soc_estimator is

    -- Coulomb Counter Accumulators
    signal frac_acc_r     : signed(39 downto 0)   := (others => '0');
    signal soc_0p01_r     : unsigned(15 downto 0) := C_SOC_DEFAULT_0P01; -- 5000 (50.00%)
    signal rest_cnt_r     : integer range 0 to G_REST_WINDOW_SAMPLES := 0;
    signal ocv_cal_r      : std_logic := '0';

    -- Registered Coulomb delta_q stage (clean DSP48E1 pipeline for 100 MHz timing)
    constant C_DT_SCALE   : signed(23 downto 0) := to_signed(G_DT_MS * 10, 24);
    signal delta_q_reg    : signed(39 downto 0) := (others => '0');
    signal delta_q_val_r  : std_logic := '0';
    signal q_step_s       : signed(39 downto 0);

    -- 3-Stage Pipelined Rest OCV ROM LUT Registers (1 DSP48E1 total!)
    type t_ocv_pipe is (OCV_IDLE, OCV_MUL, OCV_APPLY);
    signal ocv_state_r    : t_ocv_pipe := OCV_IDLE;
    signal ocv_clamp_r    : std_logic := '0';
    signal ocv_clamp_val  : unsigned(15 downto 0) := (others => '0');
    signal ocv_delta_r    : unsigned(15 downto 0) := (others => '0');
    signal ocv_slope_r    : unsigned(16 downto 0) := (others => '0');
    signal ocv_base_r     : unsigned(15 downto 0) := (others => '0');
    signal ocv_prod_r     : unsigned(32 downto 0) := (others => '0');

    attribute use_dsp : string;
    attribute use_dsp of delta_q_reg : signal is "yes";
    attribute use_dsp of ocv_prod_r  : signal is "yes";

begin

    -- Safe non-zero Q_nom guard in signed 40-bit form
    q_step_s <= signed(resize(q_nom_mas_i, 40)) when (q_nom_mas_i >= to_unsigned(1000, 24))
                else to_signed(1000, 40);

    p_soc_engine : process (clk)
        variable seed_soc_int : integer;
        variable i_abs_int    : integer;
        variable v_int        : integer;
        variable seg_base     : integer;
        variable seg_delta    : integer;
        variable seg_slope    : integer;
        variable soc_interp   : unsigned(15 downto 0);
        variable soc_sum      : unsigned(16 downto 0);
    begin
        if rising_edge(clk) then
            if rst_n = '0' then
                soc_0p01_r    <= C_SOC_DEFAULT_0P01; -- 50.00% (0x1388)
                frac_acc_r    <= (others => '0');
                rest_cnt_r    <= 0;
                ocv_cal_r     <= '0';
                delta_q_reg   <= (others => '0');
                delta_q_val_r <= '0';
                ocv_state_r   <= OCV_IDLE;
                ocv_clamp_r   <= '0';
                ocv_clamp_val <= (others => '0');
                ocv_delta_r   <= (others => '0');
                ocv_slope_r   <= (others => '0');
                ocv_base_r    <= (others => '0');
                ocv_prod_r    <= (others => '0');
            else
                ocv_cal_r     <= '0';
                delta_q_val_r <= '0';

                -- Stage 0 (Parallel): Pre-register DSP multiply I * (G_DT_MS * 10)
                if (sample_valid_i = '1') and (bms_en_i = '1') then
                    delta_q_reg   <= i_cell_i * C_DT_SCALE;
                    delta_q_val_r <= '1';
                end if;

                -- -------------------------------------------------------------
                -- 3-Stage Pipelined Rest OCV LUT State Machine (Stages 2 & 3)
                -- -------------------------------------------------------------
                case ocv_state_r is
                    when OCV_IDLE =>
                        null;

                    when OCV_MUL =>
                        -- Stage 2: Single registered DSP48E1 multiply
                        ocv_prod_r  <= ocv_delta_r * ocv_slope_r;
                        ocv_state_r <= OCV_APPLY;

                    when OCV_APPLY =>
                        -- Stage 3: Shift-right 12 + base add, clamp to 10000
                        if ocv_clamp_r = '1' then
                            soc_0p01_r <= ocv_clamp_val;
                        else
                            soc_interp := resize(ocv_prod_r(32 downto 12), 16);
                            soc_sum    := resize(ocv_base_r, 17) + resize(soc_interp, 17);
                            if soc_sum > to_unsigned(10000, 17) then
                                soc_0p01_r <= C_SOC_MAX_0P01;
                            else
                                soc_0p01_r <= soc_sum(15 downto 0);
                            end if;
                        end if;
                        frac_acc_r  <= (others => '0');
                        ocv_cal_r   <= '1';
                        ocv_state_r <= OCV_IDLE;
                end case;

                -- -------------------------------------------------------------
                -- Priority 1: Software Q_NOM_REG initial seed write (unlocked)
                -- -------------------------------------------------------------
                if q_nom_load_i = '1' then
                    seed_soc_int := to_integer(init_soc_pct_i) * 100;
                    if seed_soc_int > 10000 then
                        soc_0p01_r <= C_SOC_MAX_0P01;
                    else
                        soc_0p01_r <= to_unsigned(seed_soc_int, 16);
                    end if;
                    frac_acc_r  <= (others => '0');
                    rest_cnt_r  <= 0;
                    ocv_state_r <= OCV_IDLE;

                -- -------------------------------------------------------------
                -- Priority 2: Rest Relaxation Detection -> Trigger OCV Stage 1
                -- -------------------------------------------------------------
                elsif (sample_valid_i = '1') and (bms_en_i = '1') then
                    i_abs_int := abs(to_integer(i_cell_i));
                    if (ocv_cal_en_i = '1') and (i_abs_int <= C_I_REST_THRESH_MA) then
                        if rest_cnt_r >= G_REST_WINDOW_SAMPLES - 1 then
                            rest_cnt_r <= 0;
                            v_int      := to_integer(v_cell_i);

                            -- Stage 1: Segment lookup (lightweight comparators only, 0 multipliers)
                            if v_int <= C_OCV_LUT_MV(0) then
                                ocv_clamp_r   <= '1';
                                ocv_clamp_val <= (others => '0');
                                ocv_state_r   <= OCV_APPLY;
                            elsif v_int >= C_OCV_LUT_MV(16) then
                                ocv_clamp_r   <= '1';
                                ocv_clamp_val <= C_SOC_MAX_0P01;
                                ocv_state_r   <= OCV_APPLY;
                            else
                                ocv_clamp_r <= '0';
                                seg_base    := 0;
                                seg_delta   := 0;
                                seg_slope   := C_OCV_SLOPE_Q12(0);
                                for idx in 0 to 15 loop
                                    if (v_int >= C_OCV_LUT_MV(idx)) and (v_int < C_OCV_LUT_MV(idx + 1)) then
                                        seg_base  := idx * 625;
                                        seg_delta := v_int - C_OCV_LUT_MV(idx);
                                        seg_slope := C_OCV_SLOPE_Q12(idx);
                                    end if;
                                end loop;
                                ocv_base_r  <= to_unsigned(seg_base, 16);
                                ocv_delta_r <= to_unsigned(seg_delta, 16);
                                ocv_slope_r <= to_unsigned(seg_slope, 17);
                                ocv_state_r <= OCV_MUL;
                            end if;
                        else
                            rest_cnt_r <= rest_cnt_r + 1;
                        end if;
                    else
                        rest_cnt_r <= 0;
                    end if;

                -- -------------------------------------------------------------
                -- Priority 3: Accumulate registered delta_q into frac_acc_r
                -- -------------------------------------------------------------
                elsif delta_q_val_r = '1' then
                    frac_acc_r <= frac_acc_r + delta_q_reg;

                -- -------------------------------------------------------------
                -- Priority 4: Drain fractional remainder into 0.01% SoC ticks
                -- -------------------------------------------------------------
                elsif ocv_state_r = OCV_IDLE then
                    if frac_acc_r >= q_step_s then
                        if soc_0p01_r < C_SOC_MAX_0P01 then
                            soc_0p01_r <= soc_0p01_r + 1;
                            frac_acc_r <= frac_acc_r - q_step_s;
                        else
                            frac_acc_r <= (others => '0');
                        end if;
                    elsif frac_acc_r <= (-q_step_s) then
                        if soc_0p01_r > 0 then
                            soc_0p01_r <= soc_0p01_r - 1;
                            frac_acc_r <= frac_acc_r + q_step_s;
                        else
                            frac_acc_r <= (others => '0');
                        end if;
                    end if;
                end if;
            end if;
        end if;
    end process p_soc_engine;

    soc_0p01_o     <= soc_0p01_r;
    low_bat_warn_o <= '1' when (soc_0p01_r <= C_LOW_BAT_SOC_0P01) else '0';
    ocv_cal_done_o <= ocv_cal_r;

end architecture rtl;
