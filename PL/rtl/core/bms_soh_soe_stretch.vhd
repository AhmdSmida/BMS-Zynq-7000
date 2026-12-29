--------------------------------------------------------------------------------
-- File        : rtl/core/bms_soh_soe_stretch.vhd
-- Project     : Zynq-7000 Hardware/Software Battery Management System (BMS)
-- Deliverable : M8 (Optional Stretch) - Block E: SoH Estimator & Dynamic SOE
-- Target      : Digilent ZedBoard (xc7z020clg484-1) @ 100 MHz (FCLK_CLK0)
--
-- Functionality (Grounded in Samsung ICR18650-26F & Personal Research Sec 4-6):
--   1. State of Health (SOH_REG @ 0x30):
--      - [31:16] R0_MOHM: Online step-response internal resistance estimator.
--        On any sharp current step |dI| >= 500 mA, computes |dV|*1000 / |dI|
--        using a 16-cycle sequential shift-subtract divider (ZERO combinational
--        divider, 100 MHz timing safe!) followed by 1st-order EMA smoothing.
--        BOL default = 70 mOhm (Datasheet Sec 7.3 <= 100 mOhm).
--      - [15:0] SOH_0P01PCT: Impedance-health indicator (10000 = 100.00% BOL
--        at R0 <= 70 mOhm; linearly degrades to 70.00% at R0 = 170 mOhm per
--        Datasheet Sec 7.8 300-cycle retention).
--   2. Dynamic Safe Operating Envelope (SOE_LIMIT_REG @ 0x34):
--      - Computes dynamic {I_chg_max [15:0], I_dis_max [31:16]} limits (mA)
--        derated over Temperature, SoC, SoH, and active SOA fault flags using
--        pure power-of-2 bit-shifts (fault avoidance & lifetime extension).
--------------------------------------------------------------------------------
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

use work.bms_pkg.all;

entity bms_soh_soe_stretch is
    generic (
        G_R0_BOL_MOHM      : integer := 70;  -- Fresh ICR18650-26F DC R0 (mOhm)
        G_STEP_DI_MIN_MA   : integer := 500  -- Minimum |dI| step to trigger R0 update
    );
    port (
        clk              : in  std_logic;
        rst_n            : in  std_logic;

        -- Filtered Telemetry & State Inputs (Blocks A, B, D, F)
        bms_en_i         : in  std_logic;
        soa_fault_any_i  : in  std_logic;
        sample_valid_i   : in  std_logic;
        v_cell_i         : in  unsigned(15 downto 0); -- mV
        i_cell_i         : in  signed(15 downto 0);   -- mA (+chg / -dis)
        t_cell_i         : in  signed(15 downto 0);   -- 0.1 degC
        soc_0p01_i       : in  unsigned(15 downto 0); -- 0..10000 (0.01%)

        -- Locked Envelope Thresholds (Block F)
        oc_chg_thresh_i  : in  unsigned(15 downto 0); -- mA (default 2600)
        oc_dis_thresh_i  : in  unsigned(15 downto 0); -- mA (default 5200)
        ot_thresh_i      : in  signed(15 downto 0);   -- 0.1 degC (default +450)
        ut_thresh_i      : in  signed(15 downto 0);   -- 0.1 degC (default 0)

        -- Stretch Register Outputs (to Block F: 0x30 & 0x34)
        soh_reg_o        : out std_logic_vector(31 downto 0); -- [31:16] R0_mOhm, [15:0] SoH_0p01%
        soe_limit_reg_o  : out std_logic_vector(31 downto 0)  -- [31:16] I_dis_max, [15:0] I_chg_max
    );
end entity bms_soh_soe_stretch;

architecture rtl of bms_soh_soe_stretch is

    -- Previous sample memory for delta-V / delta-I step detection
    signal prev_valid_r  : std_logic := '0';
    signal v_prev_r      : unsigned(15 downto 0) := (others => '0');
    signal i_prev_r      : signed(15 downto 0)   := (others => '0');

    -- Sequential 22-cycle restoring divider for R0 = (|dV| * 1000) / |dI|
    -- Max numerator = 4000 mV * 1000 = 4,000,000 < 2^22 (4,194,304)
    type t_div_state is (DIV_IDLE, DIV_PREP, DIV_RUN, DIV_EMA, DIV_SOH);
    signal div_state_r   : t_div_state := DIV_IDLE;
    signal div_cnt_r     : integer range 0 to 22 := 0;
    signal dv_step_r     : unsigned(11 downto 0) := (others => '0');
    signal div_num_r     : unsigned(21 downto 0) := (others => '0');
    signal div_den_r     : unsigned(15 downto 0) := (others => '1');
    signal div_rem_r     : unsigned(21 downto 0) := (others => '0');
    signal div_quo_r     : unsigned(21 downto 0) := (others => '0');

    -- Filtered R0 (mOhm) & Derived SoH (0.01%)
    signal r0_mohm_r     : unsigned(15 downto 0) := to_unsigned(G_R0_BOL_MOHM, 16);
    signal soh_0p01_r    : unsigned(15 downto 0) := C_SOC_MAX_0P01; -- 10000 (100.00%)

    -- Registered Dynamic SOE Limits (mA)
    signal i_chg_max_r   : unsigned(15 downto 0) := (others => '0');
    signal i_dis_max_r   : unsigned(15 downto 0) := (others => '0');

begin

    ----------------------------------------------------------------------------
    -- 1. Online R0 Step-Response Estimator & SoH Tracker (0x30)
    ----------------------------------------------------------------------------
    p_soh_r0 : process (clk)
        variable dv_int     : integer;
        variable di_int     : integer;
        variable rem_shift  : unsigned(21 downto 0);
        variable den_ext    : unsigned(21 downto 0);
        variable r0_clamped : unsigned(9 downto 0);
        variable r0_diff    : signed(11 downto 0);
        variable r0_ema_s   : signed(11 downto 0);
        variable r0_over    : unsigned(9 downto 0);
        variable soh_drop   : unsigned(15 downto 0);
    begin
        if rising_edge(clk) then
            if rst_n = '0' then
                prev_valid_r <= '0';
                v_prev_r     <= (others => '0');
                i_prev_r     <= (others => '0');
                div_state_r  <= DIV_IDLE;
                div_cnt_r    <= 0;
                dv_step_r    <= (others => '0');
                div_num_r    <= (others => '0');
                div_den_r    <= (others => '1');
                div_rem_r    <= (others => '0');
                div_quo_r    <= (others => '0');
                r0_mohm_r    <= to_unsigned(G_R0_BOL_MOHM, 16);
                soh_0p01_r   <= C_SOC_MAX_0P01;
            else
                -- Sequential divider FSM
                case div_state_r is
                    when DIV_IDLE =>
                        if (sample_valid_i = '1') and (bms_en_i = '1') then
                            if prev_valid_r = '1' then
                                dv_int := abs(to_integer(v_cell_i) - to_integer(v_prev_r));
                                di_int := abs(to_integer(i_cell_i) - to_integer(i_prev_r));
                                if (di_int >= G_STEP_DI_MIN_MA) and (dv_int > 0) then
                                    -- Register |dV| and |dI| first (breaks timing path cleanly)
                                    if dv_int > 4000 then
                                        dv_int := 4000;
                                    end if;
                                    dv_step_r   <= to_unsigned(dv_int, 12);
                                    div_den_r   <= to_unsigned(di_int, 16);
                                    div_state_r <= DIV_PREP;
                                end if;
                            end if;
                            v_prev_r     <= v_cell_i;
                            i_prev_r     <= i_cell_i;
                            prev_valid_r <= '1';
                        end if;

                    when DIV_PREP =>
                        -- Pure shift-sub *1000: (x<<10) - (x<<4) - (x<<3) = 1024 - 16 - 8 = 1000
                        div_num_r   <= shift_left(resize(dv_step_r, 22), 10)
                                     - shift_left(resize(dv_step_r, 22), 4)
                                     - shift_left(resize(dv_step_r, 22), 3);
                        div_rem_r   <= (others => '0');
                        div_quo_r   <= (others => '0');
                        div_cnt_r   <= 22;
                        div_state_r <= DIV_RUN;

                    when DIV_RUN =>
                        -- Exact 22-bit restoring binary division (MSB bit 21 -> LSB bit 0)
                        rem_shift := div_rem_r(20 downto 0) & div_num_r(21);
                        den_ext   := resize(div_den_r, 22);
                        div_num_r <= div_num_r(20 downto 0) & '0';
                        if rem_shift >= den_ext then
                            div_rem_r <= rem_shift - den_ext;
                            div_quo_r <= div_quo_r(20 downto 0) & '1';
                        else
                            div_rem_r <= rem_shift;
                            div_quo_r <= div_quo_r(20 downto 0) & '0';
                        end if;

                        if div_cnt_r = 1 then
                            div_state_r <= DIV_EMA;
                        else
                            div_cnt_r <= div_cnt_r - 1;
                        end if;

                    when DIV_EMA =>
                        -- Stage 1 (1 cycle): Clamp R0 to [20..500 mOhm] & apply pure-shift EMA (alpha=1/4)
                        if div_quo_r < to_unsigned(20, 22) then
                            r0_clamped := to_unsigned(20, 10);
                        elsif div_quo_r > to_unsigned(500, 22) then
                            r0_clamped := to_unsigned(500, 10);
                        else
                            r0_clamped := div_quo_r(9 downto 0);
                        end if;

                        r0_diff  := signed(resize(r0_clamped, 12)) - signed(resize(r0_mohm_r(9 downto 0), 12));
                        r0_ema_s := signed(resize(r0_mohm_r(9 downto 0), 12)) + shift_right(r0_diff, 2);
                        if r0_ema_s < to_signed(20, 12) then
                            r0_mohm_r <= to_unsigned(20, 16);
                        elsif r0_ema_s > to_signed(500, 12) then
                            r0_mohm_r <= to_unsigned(500, 16);
                        else
                            r0_mohm_r <= resize(unsigned(r0_ema_s(9 downto 0)), 16);
                        end if;
                        div_state_r <= DIV_SOH;

                    when DIV_SOH =>
                        -- Stage 2 (1 cycle): Impedance-fade SoH = 10000 - (R0 - 70)*30
                        -- Multiply by 30 via pure shift-sub: (x << 5) - (x << 1) = 32x - 2x = 30x
                        if r0_mohm_r <= to_unsigned(G_R0_BOL_MOHM, 16) then
                            soh_0p01_r <= C_SOC_MAX_0P01;
                        else
                            r0_over  := r0_mohm_r(9 downto 0) - to_unsigned(G_R0_BOL_MOHM, 10);
                            soh_drop := shift_left(resize(r0_over, 16), 5) - shift_left(resize(r0_over, 16), 1);
                            if soh_drop >= to_unsigned(5000, 16) then
                                soh_0p01_r <= to_unsigned(5000, 16);
                            else
                                soh_0p01_r <= C_SOC_MAX_0P01 - soh_drop;
                            end if;
                        end if;
                        div_state_r <= DIV_IDLE;
                end case;
            end if;
        end if;
    end process p_soh_r0;

    ----------------------------------------------------------------------------
    -- 2. Dynamic Safe Operating Envelope (SOE) Current Limiter (0x34)
    --    Pure power-of-2 derating over Temperature, SoC, SoH & SOA Faults
    ----------------------------------------------------------------------------
    p_soe_limiter : process (clk)
        variable chg_lim : unsigned(15 downto 0);
        variable dis_lim : unsigned(15 downto 0);
        variable t_int   : integer;
        variable soc_int : integer;
        variable soh_int : integer;
    begin
        if rising_edge(clk) then
            if rst_n = '0' then
                i_chg_max_r <= (others => '0');
                i_dis_max_r <= (others => '0');
            else
                if (bms_en_i = '0') or (soa_fault_any_i = '1') then
                    -- Fail-safe zero limits when disabled or faulted
                    i_chg_max_r <= (others => '0');
                    i_dis_max_r <= (others => '0');
                else
                    t_int   := to_integer(t_cell_i);
                    soc_int := to_integer(soc_0p01_i);
                    soh_int := to_integer(soh_0p01_r);

                    -- Start from locked hardware max ratings
                    chg_lim := oc_chg_thresh_i;
                    dis_lim := oc_dis_thresh_i;

                    -- A. Temperature Derating (Prevent Lithium Plating & Thermal Runaway)
                    if (t_int <= to_integer(ut_thresh_i)) or (t_int >= to_integer(ot_thresh_i)) then
                        chg_lim := (others => '0');
                        dis_lim := (others => '0');
                    elsif (t_int < 100) or (t_int > 400) then
                        -- Guardband (< 10.0 degC or > 40.0 degC): 50% derating
                        chg_lim := shift_right(chg_lim, 1);
                        dis_lim := shift_right(dis_lim, 1);
                    end if;

                    -- B. State-of-Charge (SoC) Derating
                    if soc_int < 500 then
                        -- Deeply discharged (< 5%): trickle charge only (12.5%)
                        chg_lim := shift_right(chg_lim, 3);
                    elsif soc_int >= 9500 then
                        -- Near full (>= 95%): 25% taper envelope
                        chg_lim := shift_right(chg_lim, 2);
                    elsif soc_int >= 8500 then
                        -- High SoC (>= 85%): 50% derating
                        chg_lim := shift_right(chg_lim, 1);
                    end if;

                    if soc_int <= 200 then
                        -- Critical empty (<= 2%): block discharge
                        dis_lim := (others => '0');
                    elsif soc_int <= 1500 then
                        -- Low battery warning band (<= 15%): 50% discharge power foldback
                        dis_lim := shift_right(dis_lim, 1);
                    end if;

                    -- C. State-of-Health (SoH) Lifetime Extension Derating
                    if soh_int < 8500 then
                        -- Aged cell (< 85% SoH): derate by 25% (limit = 3/4)
                        chg_lim := chg_lim - shift_right(chg_lim, 2);
                        dis_lim := dis_lim - shift_right(dis_lim, 2);
                    end if;

                    i_chg_max_r <= chg_lim;
                    i_dis_max_r <= dis_lim;
                end if;
            end if;
        end if;
    end process p_soe_limiter;

    soh_reg_o       <= std_logic_vector(r0_mohm_r)   & std_logic_vector(soh_0p01_r);
    soe_limit_reg_o <= std_logic_vector(i_dis_max_r) & std_logic_vector(i_chg_max_r);

end architecture rtl;
