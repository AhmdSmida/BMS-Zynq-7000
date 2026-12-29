--------------------------------------------------------------------------------
-- File        : rtl/pkg/bms_pkg.vhd
-- Project     : Zynq-7000 Hardware/Software Battery Management System (BMS)
-- Target      : Digilent ZedBoard (xc7z020clg484-1)
-- Cell Ref    : Samsung SDI ICR18650-26F (1S Li-Ion, 2600 mAh, 2.75-4.20 V)
-- Description : Shared fixed-point constants, FSM state encodings, AXI4-Lite
--               register defaults, and 17-point Rest OCV-SoC lookup table.
--               Strictly VHDL-93/2008 & Vivado synthesis compatible.
--------------------------------------------------------------------------------
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

package bms_pkg is

    ----------------------------------------------------------------------------
    -- 1. Charge & Fault Protection FSM State Encodings (Matches STATUS_REG[2:0])
    ----------------------------------------------------------------------------
    subtype t_fsm_state_code is std_logic_vector(2 downto 0);

    constant C_FSM_IDLE      : t_fsm_state_code := "000"; -- 0: Safe standby
    constant C_FSM_PRECHARGE : t_fsm_state_code := "001"; -- 1: Trickle precharge (V < 3.0 V)
    constant C_FSM_CC        : t_fsm_state_code := "010"; -- 2: Constant Current (0.5C / 1.0C)
    constant C_FSM_CV        : t_fsm_state_code := "011"; -- 3: Constant Voltage (4.20 V)
    constant C_FSM_DONE      : t_fsm_state_code := "100"; -- 4: End-of-Charge reached
    constant C_FSM_FAULT     : t_fsm_state_code := "101"; -- 5: Latched SOA hardware fault

    ----------------------------------------------------------------------------
    -- 2. Samsung SDI ICR18650-26F Verified Datasheet Reset Defaults
    ----------------------------------------------------------------------------
    -- Voltage thresholds (unsigned Q16.0, mV)
    constant C_OV_DEFAULT_MV     : unsigned(15 downto 0) := to_unsigned(4200, 16); -- 0x1068 (4.20 V CV/OV)
    constant C_UV_DEFAULT_MV     : unsigned(15 downto 0) := to_unsigned(2800, 16); -- 0x0AF0 (2.80 V UV; +50 mV above 2.75 V cutoff)
    constant C_VPRE_DEFAULT_MV   : unsigned(15 downto 0) := to_unsigned(3000, 16); -- 0x0BB8 (3.00 V Precharge->CC)
    constant C_VHYST_DEFAULT_MV  : unsigned(15 downto 0) := to_unsigned(50,   16); -- 0x0032 (50 mV comparator hysteresis)

    -- Current thresholds (unsigned Q16.0 magnitude, mA)
    constant C_OC_CHG_DEFAULT_MA : unsigned(15 downto 0) := to_unsigned(2600, 16); -- 0x0A28 (1.0C max charge, Datasheet Sec 3.8)
    constant C_OC_DIS_DEFAULT_MA : unsigned(15 downto 0) := to_unsigned(5200, 16); -- 0x1450 (2.0C max discharge, Datasheet Sec 3.9)
    constant C_I_EOC_DEFAULT_MA  : integer := 130;                                 -- 0.05C taper cutoff (Datasheet Sec 7.6)
    constant C_I_REST_THRESH_MA  : integer := 50;                                  -- |I| <= 50 mA relaxation threshold
    constant C_I_HYST_MA         : integer := 100;                                 -- 100 mA OC comparator hysteresis

    -- Temperature thresholds (signed 16-bit, 0.1 degC units; Datasheet Sec 3.13 Charge SOA)
    constant C_OT_DEFAULT_0P1C   : signed(15 downto 0)   := to_signed(450, 16);    -- 0x01C2 (+45.0 degC)
    constant C_UT_DEFAULT_0P1C   : signed(15 downto 0)   := to_signed(0,   16);    -- 0x0000 (0.0 degC)
    constant C_T_HYST_0P1C       : integer := 20;                                  -- 2.0 degC hysteresis

    -- Capacity & State of Charge defaults (Datasheet Sec 3.1 & Sec 7.10)
    constant C_QNOM_DEFAULT_MAS  : unsigned(23 downto 0) := to_unsigned(9360000, 24); -- 0x8ED380 (2600 mAh * 3600 s)
    constant C_INIT_SOC_PCT      : unsigned(7 downto 0)  := to_unsigned(50, 8);       -- 0x32 (50% ex-factory SoC)
    constant C_SOC_DEFAULT_0P01  : unsigned(15 downto 0) := to_unsigned(5000, 16);    -- 0x1388 (50.00%)
    constant C_SOC_MAX_0P01      : unsigned(15 downto 0) := to_unsigned(10000, 16);   -- 0x2710 (100.00%)
    constant C_LOW_BAT_SOC_0P01  : unsigned(15 downto 0) := to_unsigned(1500, 16);    -- 15.00% Low-battery warning

    -- Default AXI4-Lite Register Reset Values (0x43C2_0000 - 0x43C2_0034)
    constant C_IRQ_EN_DEFAULT    : std_logic_vector(31 downto 0) := x"0000001F";
    constant C_V_THRESH_DEFAULT  : std_logic_vector(31 downto 0) := x"0AF01068";
    constant C_V_CHG_DEFAULT     : std_logic_vector(31 downto 0) := x"00320BB8";
    constant C_I_THRESH_DEFAULT  : std_logic_vector(31 downto 0) := x"14500A28";
    constant C_T_THRESH_DEFAULT  : std_logic_vector(31 downto 0) := x"000001C2";
    constant C_Q_NOM_DEFAULT     : std_logic_vector(31 downto 0) := x"328ED380";
    constant C_SOH_DEFAULT       : std_logic_vector(31 downto 0) := x"00002710"; -- 100.00% BOL SoH

    ----------------------------------------------------------------------------
    -- 3. 17-Point Rest OCV -> SoC ROM Lookup Table (Samsung ICR18650-26F @ 25C)
    --    Breakpoints spaced by 6.25% SoC (625 units of 0.01%):
    --    idx 0 = 0.00% (2800 mV) ... idx 8 = 50.00% (3690 mV) ... idx 16 = 100.00% (4195 mV)
    ----------------------------------------------------------------------------
    type t_ocv_lut is array (0 to 16) of integer;

    constant C_OCV_LUT_MV : t_ocv_lut := (
        0  => 2800, --  0.00% SoC (UV guardband)
        1  => 3220, --  6.25% SoC
        2  => 3380, -- 12.50% SoC
        3  => 3470, -- 18.75% SoC
        4  => 3520, -- 25.00% SoC
        5  => 3560, -- 31.25% SoC
        6  => 3600, -- 37.50% SoC
        7  => 3640, -- 43.75% SoC
        8  => 3690, -- 50.00% SoC
        9  => 3745, -- 56.25% SoC
        10 => 3805, -- 62.50% SoC
        11 => 3870, -- 68.75% SoC
        12 => 3935, -- 75.00% SoC
        13 => 4000, -- 81.25% SoC
        14 => 4065, -- 87.50% SoC
        15 => 4130, -- 93.75% SoC
        16 => 4195  -- 100.00% SoC
    );

    -- Precomputed Q12 piecewise-linear slopes: round(625 * 4096 / (V[i+1] - V[i]))
    -- Eliminates hardware division in Vivado synthesis (1 DSP48E1 + bit shift)
    type t_ocv_slope_lut is array (0 to 15) of integer;
    constant C_OCV_SLOPE_Q12 : t_ocv_slope_lut := (
        0  => 6095,  -- span 420 mV (2800 -> 3220)
        1  => 16000, -- span 160 mV (3220 -> 3380)
        2  => 28444, -- span  90 mV (3380 -> 3470)
        3  => 51200, -- span  50 mV (3470 -> 3520)
        4  => 64000, -- span  40 mV (3520 -> 3560)
        5  => 64000, -- span  40 mV (3560 -> 3600)
        6  => 64000, -- span  40 mV (3600 -> 3640)
        7  => 51200, -- span  50 mV (3640 -> 3690)
        8  => 46545, -- span  55 mV (3690 -> 3745)
        9  => 42667, -- span  60 mV (3745 -> 3805)
        10 => 39385, -- span  65 mV (3805 -> 3870)
        11 => 39385, -- span  65 mV (3870 -> 3935)
        12 => 39385, -- span  65 mV (3935 -> 4000)
        13 => 39385, -- span  65 mV (4000 -> 4065)
        14 => 39385, -- span  65 mV (4065 -> 4130)
        15 => 39385  -- span  65 mV (4130 -> 4195)
    );

    -- Helper function: divider-free piecewise-linear Rest OCV (mV) -> SoC (0..10000)
    function ocv_mv_to_soc_0p01(v_mv : unsigned(15 downto 0)) return unsigned;

end package bms_pkg;

package body bms_pkg is

    function ocv_mv_to_soc_0p01(v_mv : unsigned(15 downto 0)) return unsigned is
        variable v_int    : integer;
        variable v_lo     : integer;
        variable v_hi     : integer;
        variable delta_mv : integer;
        variable interp   : integer;
        variable soc_val  : integer;
    begin
        v_int := to_integer(v_mv);

        if v_int <= C_OCV_LUT_MV(0) then
            return to_unsigned(0, 16);
        elsif v_int >= C_OCV_LUT_MV(16) then
            return to_unsigned(10000, 16);
        else
            soc_val := 0;
            for i in 0 to 15 loop
                v_lo := C_OCV_LUT_MV(i);
                v_hi := C_OCV_LUT_MV(i + 1);
                if (v_int >= v_lo) and (v_int < v_hi) then
                    delta_mv := v_int - v_lo;
                    -- Shift-right by 12 (divide by 4096) = pure shift, zero HW divider
                    interp   := (delta_mv * C_OCV_SLOPE_Q12(i)) / 4096;
                    soc_val  := (i * 625) + interp;
                end if;
            end loop;
            if soc_val > 10000 then
                soc_val := 10000;
            elsif soc_val < 0 then
                soc_val := 0;
            end if;
            return to_unsigned(soc_val, 16);
        end if;
    end function ocv_mv_to_soc_0p01;

end package body bms_pkg;
