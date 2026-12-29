--------------------------------------------------------------------------------
-- File        : tb/models/battery_1rc_model.vhd
-- Project     : Zynq-7000 Hardware/Software Battery Management System (BMS)
-- Deliverable : D2 & D6 - Behavioral 1-RC + R0 Samsung ICR18650-26F Cell Model
--
-- Physical Model (for Simulation Only, Non-Synthesizable):
--   V_term(t) = OCV(SoC(t)) + I(t)*R0 + V1(t)
--   dV1/dt    = -V1(t)/(R1*C1) + I(t)/C1
--   dSoC/dt   = I(t) / Q_nom
--   Parameters grounded in Samsung SDI ICR18650-26F Datasheet:
--     Q_nom = 2600 mAh (9,360,000 mAs), R0 = 70 mOhm, R1 = 30 mOhm, C1 = 1000 F
--
-- Features:
--   - Closed-loop reaction to BMS hardware actuators (chg_en_i, chg_fet_en_i,
--     dis_fet_en_i, prechg_mode_i, cc_mode_i, cv_mode_i).
--   - Fault injection ports for OV runaway, UV deep discharge, OC charge/dis
--     short, OT thermal spike, and UT cold chamber testing.
--------------------------------------------------------------------------------
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use ieee.math_real.all;

use work.bms_pkg.all;

entity battery_1rc_model is
    generic (
        G_STEP_DT_SEC  : real := 1.0;    -- Effective physical seconds per step_tick_i
        G_INIT_SOC     : real := 0.50;   -- Initial true SoC (0.0 .. 1.0)
        G_R0_OHM       : real := 0.070;  -- Ohmic internal resistance (70 mOhm)
        G_R1_OHM       : real := 0.030;  -- Polarization resistance (30 mOhm)
        G_C1_FARAD     : real := 1000.0; -- Polarization capacitance (tau = 30 s)
        G_Q_NOM_AS     : real := 9360.0  -- 2600 mAh = 9360 As
    );
    port (
        clk            : in  std_logic;
        rst_n          : in  std_logic;
        step_tick_i    : in  std_logic;  -- Advances battery physics by G_STEP_DT_SEC

        -- BMS Hardware Actuator Controls
        chg_en_i       : in  std_logic;
        chg_fet_en_i   : in  std_logic;
        dis_fet_en_i   : in  std_logic;
        prechg_mode_i  : in  std_logic;
        cc_mode_i      : in  std_logic;
        cv_mode_i      : in  std_logic;

        -- External Scenario & Fault Injection Controls
        load_en_i      : in  std_logic; -- '1' applies external discharge load
        load_curr_ma_i : in  integer;   -- Requested discharge current magnitude (mA)
        amb_temp_0p1c_i: in  integer;   -- Ambient / injected temperature (0.1 degC)
        inj_ov_fault_i : in  std_logic; -- Forces faulty charger runaway (> 4.25 V)
        inj_uv_fault_i : in  std_logic; -- Forces deep-discharge cell collapse (< 2.75 V)
        inj_oc_chg_i   : in  std_logic; -- Forces charger over-current (> 3000 mA)
        inj_oc_dis_i   : in  std_logic; -- Forces external short-circuit (< -5500 mA)
        force_soc_en_i : in  std_logic; -- Test hook to jump true SoC instantaneously
        force_soc_val_i: in  real;

        -- Analog Sensor Telemetry Outputs (to BMS Block A)
        v_term_mv_o    : out unsigned(15 downto 0);
        i_shunt_ma_o   : out signed(15 downto 0);
        t_ntc_0p1c_o   : out signed(15 downto 0);
        true_soc_0p01_o: out unsigned(15 downto 0)
    );
end entity battery_1rc_model;

architecture behavioral of battery_1rc_model is

    -- Continuous OCV(SoC) interpolation matching Samsung ICR18650-26F 17-pt LUT
    function soc_to_ocv_v(soc : real) return real is
        variable s_clamped : real;
        variable pos       : real;
        variable idx       : integer;
        variable frac      : real;
        variable v0, v1    : real;
    begin
        if soc <= 0.0 then
            return real(C_OCV_LUT_MV(0)) / 1000.0;
        elsif soc >= 1.0 then
            return real(C_OCV_LUT_MV(16)) / 1000.0;
        else
            s_clamped := soc;
            pos       := s_clamped * 16.0;
            idx       := integer(pos - 0.5);
            if idx < 0 then
                idx := 0;
            elsif idx > 15 then
                idx := 15;
            end if;
            if real(idx) > pos then
                idx := idx - 1;
            end if;
            frac := pos - real(idx);
            v0   := real(C_OCV_LUT_MV(idx)) / 1000.0;
            v1   := real(C_OCV_LUT_MV(idx + 1)) / 1000.0;
            return v0 + frac * (v1 - v0);
        end if;
    end function soc_to_ocv_v;

begin

    p_battery_physics : process (clk)
        variable soc_v       : real := G_INIT_SOC;
        variable v1_v        : real := 0.0;
        variable ocv_v       : real := 3.690;
        variable i_amp       : real := 0.0;
        variable v_term_v    : real := 3.690;
        variable dv1_dt      : real := 0.0;
        variable tau_rc      : real := G_R1_OHM * G_C1_FARAD;
        variable exp_decay   : real := 0.0;
        variable v_mv_int    : integer;
        variable i_ma_int    : integer;
        variable t_0p1c_int  : integer;
        variable soc_int     : integer;
    begin
        if rising_edge(clk) then
            if rst_n = '0' then
                soc_v           := G_INIT_SOC;
                v1_v            := 0.0;
                ocv_v           := soc_to_ocv_v(soc_v);
                v_term_mv_o     <= to_unsigned(integer(ocv_v * 1000.0), 16);
                i_shunt_ma_o    <= to_signed(0, 16);
                t_ntc_0p1c_o    <= to_signed(amb_temp_0p1c_i, 16);
                true_soc_0p01_o <= to_unsigned(integer(soc_v * 10000.0), 16);
            else
                if force_soc_en_i = '1' then
                    soc_v := force_soc_val_i;
                    v1_v  := 0.0;
                end if;

                if step_tick_i = '1' then
                    ocv_v := soc_to_ocv_v(soc_v);

                    -- Determine net cell current I (A) based on hardware FET states & faults
                    i_amp := 0.0;

                    -- 1. Charging current (flows ONLY when BOTH chg_en and chg_fet_en are '1')
                    if (chg_en_i = '1') and (chg_fet_en_i = '1') then
                        if inj_oc_chg_i = '1' then
                            i_amp := 3.200; -- Faulty charger over-current (3200 mA > 2600 mA)
                        elsif prechg_mode_i = '1' then
                            i_amp := 0.260; -- 0.1C trickle precharge (260 mA)
                        elsif cc_mode_i = '1' then
                            i_amp := 1.300; -- 0.5C standard CC charge (1300 mA)
                        elsif cv_mode_i = '1' then
                            -- Constant-voltage regulation at 4.180 V (safely below 4.20 V OV):
                            -- I tapers smoothly as OCV + V1 rises toward 4.180 V
                            i_amp := (4.180 - ocv_v - v1_v) / G_R0_OHM;
                            if i_amp > 1.300 then
                                i_amp := 1.300;
                            elsif i_amp < 0.050 then
                                i_amp := 0.050; -- Taper below 130 mA triggers EOC
                            end if;
                        end if;
                    end if;

                    -- 2. Discharging current (flows ONLY when dis_fet_en_i = '1')
                    if dis_fet_en_i = '1' then
                        if inj_oc_dis_i = '1' then
                            i_amp := i_amp - 5.800; -- Short-circuit discharge (-5800 mA < -5200 mA)
                        elsif load_en_i = '1' then
                            i_amp := i_amp - (real(load_curr_ma_i) / 1000.0);
                        end if;
                    end if;

                    -- Exact unconditionally stable discrete-time 1-RC branch update:
                    -- V1[k+1] = exp(-dt/tau)*V1[k] + R1*(1 - exp(-dt/tau))*I[k]
                    if tau_rc > 0.0 then
                        exp_decay := exp(-G_STEP_DT_SEC / tau_rc);
                        v1_v      := (exp_decay * v1_v) + (G_R1_OHM * (1.0 - exp_decay) * i_amp);
                    end if;

                    soc_v := soc_v + (i_amp * G_STEP_DT_SEC) / G_Q_NOM_AS;
                    if soc_v > 1.0 then
                        soc_v := 1.0;
                    elsif soc_v < 0.0 then
                        soc_v := 0.0;
                    end if;

                    ocv_v    := soc_to_ocv_v(soc_v);
                    v_term_v := ocv_v + (i_amp * G_R0_OHM) + v1_v;
                    -- Real CV charger IC clamps terminal voltage at 4.180 V during CV regulation
                    if (cv_mode_i = '1') and (chg_en_i = '1') and (chg_fet_en_i = '1') and (v_term_v > 4.180) then
                        v_term_v := 4.180;
                    end if;

                    -- Optional direct voltage fault injections (e.g. runaway charger / dead cell)
                    if (inj_ov_fault_i = '1') and (chg_fet_en_i = '1') then
                        v_term_v := 4.280; -- Runaway over-voltage above 4.20 V
                    elsif inj_uv_fault_i = '1' then
                        v_term_v := 2.720; -- Cell under-voltage below 2.80 V
                    end if;

                    -- Convert to integer sensor outputs (with clamping)
                    v_mv_int := integer(v_term_v * 1000.0);
                    if v_mv_int < 0 then
                        v_mv_int := 0;
                    elsif v_mv_int > 65535 then
                        v_mv_int := 65535;
                    end if;

                    i_ma_int := integer(i_amp * 1000.0);
                    if i_ma_int > 32767 then
                        i_ma_int := 32767;
                    elsif i_ma_int < -32768 then
                        i_ma_int := -32768;
                    end if;

                    -- Simple self-heating rise proportional to I^2 * R0
                    t_0p1c_int := amb_temp_0p1c_i + integer((i_amp * i_amp * G_R0_OHM) * 10.0);

                    soc_int := integer(soc_v * 10000.0);
                    if soc_int < 0 then
                        soc_int := 0;
                    elsif soc_int > 10000 then
                        soc_int := 10000;
                    end if;

                    v_term_mv_o     <= to_unsigned(v_mv_int, 16);
                    i_shunt_ma_o    <= to_signed(i_ma_int, 16);
                    t_ntc_0p1c_o    <= to_signed(t_0p1c_int, 16);
                    true_soc_0p01_o <= to_unsigned(soc_int, 16);
                end if;
            end if;
        end if;
    end process p_battery_physics;

end architecture behavioral;
