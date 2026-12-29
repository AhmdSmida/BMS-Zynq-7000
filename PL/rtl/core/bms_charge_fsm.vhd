--------------------------------------------------------------------------------
-- File        : rtl/core/bms_charge_fsm.vhd
-- Project     : Zynq-7000 Hardware/Software Battery Management System (BMS)
-- Deliverable : D1 - Charge & Fault Protection Finite State Machine (M2)
-- Target      : Digilent ZedBoard (xc7z020clg484-1) @ 100 MHz (FCLK_CLK0)
--
-- Architecture: Pure Moore FSM with Strictly Registered Outputs
--   - States  : IDLE (000), PRECHARGE (001), CC (010), CV (011),
--               DONE (100), FAULT (101)
--   - Safety  : Priority-1 transition to FAULT in 1 clock cycle from ANY state
--               whenever soa_fault_i = '1' (PS7-independent, Safety Rule 1).
--   - Safe-FSM: Unused/corrupted state encodings recover deterministically to
--               ST_FAULT (safe cutoff state).
--   - Anti-Chatter: Built-in voltage hysteresis (v_hyst_i) on PRECHARGE<->CC,
--               CC<->CV, and DONE->CC recharge thresholds, plus configurable
--               End-of-Charge (EOC) sample debounce counter for CV->DONE.
--   - CDC-Safe: All outputs are driven directly from synchronous flip-flops
--               (zero combinational glitches on charger IC / MOSFET pins).
--------------------------------------------------------------------------------
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

use work.bms_pkg.all;

entity bms_charge_fsm is
    generic (
        -- End-of-Charge taper current threshold (mA); Samsung ICR18650-26F 0.05C = 130 mA
        G_I_EOC_MA             : integer := C_I_EOC_DEFAULT_MA;
        -- Consecutive sample_valid_i ticks below I_EOC required to confirm CV -> DONE
        G_EOC_DEBOUNCE_SAMPLES : positive := 8
    );
    port (
        clk             : in  std_logic;
        rst_n           : in  std_logic;

        -- Control & Safety Inputs
        bms_en_i        : in  std_logic; -- CTRL_REG[0]: Global BMS enable
        chg_en_i        : in  std_logic; -- CTRL_REG[1]: Charging request enable
        fault_clr_i     : in  std_logic; -- CTRL_REG[3]: 1-cycle fault clear pulse
        soa_fault_i     : in  std_logic; -- Block B: Active OR of any latched/live SOA fault

        -- Filtered Analog Telemetry (Block A)
        sample_valid_i  : in  std_logic; -- 1-cycle pulse per filtered ADC sample
        v_cell_i        : in  unsigned(15 downto 0); -- Filtered Cell Voltage (mV, Q16.0)
        i_cell_i        : in  signed(15 downto 0);   -- Filtered Shunt Current (mA, Q15.0, +charge)

        -- Locked Voltage Thresholds (Block F: V_THRESH_REG & V_CHG_REG)
        ov_thresh_i     : in  unsigned(15 downto 0); -- Default 4200 mV
        v_pre_thresh_i  : in  unsigned(15 downto 0); -- Default 3000 mV
        v_hyst_i        : in  unsigned(15 downto 0); -- Default 50 mV

        -- Strictly Registered Moore Outputs (CDC & Actuator Glitch-Free)
        fsm_state_o     : out t_fsm_state_code;      -- Maps to STATUS_REG[2:0]
        chg_en_o        : out std_logic;             -- Charger IC enable (1 in PRE/CC/CV)
        prechg_mode_o   : out std_logic;             -- 1 in PRECHARGE (trickle current command)
        cc_mode_o       : out std_logic;             -- 1 in CC (constant current command)
        cv_mode_o       : out std_logic;             -- 1 in CV (constant voltage command)
        chg_done_o      : out std_logic;             -- 1 in DONE (EOC indicator / IRQ source)
        fsm_fault_o     : out std_logic              -- 1 in FAULT (latched hardware fault)
    );
end entity bms_charge_fsm;

architecture rtl of bms_charge_fsm is

    type t_state is (
        ST_IDLE,
        ST_PRECHARGE,
        ST_CC,
        ST_CV,
        ST_DONE,
        ST_FAULT
    );

    -- Enforce Xilinx Vivado safe-state synthesis recovery
    attribute fsm_safe_state : string;
    signal state_r       : t_state := ST_IDLE;
    signal state_next    : t_state;
    attribute fsm_safe_state of state_r : signal is "default_state";

    -- Hysteresis-derived voltage thresholds (computed cleanly with underflow protection)
    signal v_pre_low     : unsigned(15 downto 0); -- V_PRE - V_HYST (e.g. 2950 mV)
    signal v_cv_enter    : unsigned(15 downto 0); -- OV - V_HYST    (e.g. 4150 mV)
    signal v_cv_exit     : unsigned(15 downto 0); -- OV - 2*V_HYST  (e.g. 4100 mV)

    -- End-of-Charge (EOC) debounce counter
    signal eoc_cnt_r     : integer range 0 to G_EOC_DEBOUNCE_SAMPLES := 0;
    signal eoc_confirmed : std_logic;

begin

    ----------------------------------------------------------------------------
    -- 1. Hysteresis Threshold Computation (Underflow-Protected Unsigned Math)
    ----------------------------------------------------------------------------
    p_thresh_calc : process (ov_thresh_i, v_pre_thresh_i, v_hyst_i)
        variable two_hyst : unsigned(16 downto 0);
    begin
        -- V_PRE_LOW = max(0, V_PRE - V_HYST)
        if v_pre_thresh_i > v_hyst_i then
            v_pre_low <= v_pre_thresh_i - v_hyst_i;
        else
            v_pre_low <= (others => '0');
        end if;

        -- V_CV_ENTER = max(0, OV_THRESH - V_HYST)
        if ov_thresh_i > v_hyst_i then
            v_cv_enter <= ov_thresh_i - v_hyst_i;
        else
            v_cv_enter <= (others => '0');
        end if;

        -- V_CV_EXIT / V_RECHG = max(0, OV_THRESH - 2 * V_HYST)
        two_hyst := resize(v_hyst_i, 17) sll 1;
        if resize(ov_thresh_i, 17) > two_hyst then
            v_cv_exit <= ov_thresh_i - resize(two_hyst, 16);
        else
            v_cv_exit <= (others => '0');
        end if;
    end process p_thresh_calc;

    ----------------------------------------------------------------------------
    -- 2. EOC Taper Current Debounce Counter (Active only inside ST_CV)
    ----------------------------------------------------------------------------
    p_eoc_debounce : process (clk)
    begin
        if rising_edge(clk) then
            if rst_n = '0' then
                eoc_cnt_r <= 0;
            elsif state_r /= ST_CV then
                eoc_cnt_r <= 0;
            elsif sample_valid_i = '1' then
                -- Taper condition: charging current settled into [0 .. G_I_EOC_MA]
                if (to_integer(i_cell_i) >= 0) and (to_integer(i_cell_i) <= G_I_EOC_MA) then
                    if eoc_cnt_r < G_EOC_DEBOUNCE_SAMPLES then
                        eoc_cnt_r <= eoc_cnt_r + 1;
                    end if;
                else
                    eoc_cnt_r <= 0;
                end if;
            end if;
        end if;
    end process p_eoc_debounce;

    eoc_confirmed <= '1' when (eoc_cnt_r >= G_EOC_DEBOUNCE_SAMPLES) else '0';

    ----------------------------------------------------------------------------
    -- 3. Combinational Next-State Logic
    --    Strictly Mutually Exclusive & Collectively Exhaustive (Sum Rule = 1)
    ----------------------------------------------------------------------------
    p_next_state : process (
        state_r, soa_fault_i, bms_en_i, chg_en_i, fault_clr_i,
        v_cell_i, v_pre_thresh_i, v_pre_low, v_cv_enter, v_cv_exit,
        eoc_confirmed
    )
    begin
        -- Default self-loop guarantees completeness (no inferred latches)
        state_next <= state_r;

        case state_r is

            --------------------------------------------------------------------
            when ST_IDLE =>
                if soa_fault_i = '1' then
                    -- Priority 1: Immediate hardware safety fault override
                    state_next <= ST_FAULT;
                elsif (bms_en_i = '1') and (chg_en_i = '1') then
                    -- Priority 2: Start charging into appropriate voltage region
                    if v_cell_i < v_pre_thresh_i then
                        state_next <= ST_PRECHARGE;
                    elsif v_cell_i < v_cv_enter then
                        state_next <= ST_CC;
                    else
                        state_next <= ST_CV;
                    end if;
                else
                    state_next <= ST_IDLE;
                end if;

            --------------------------------------------------------------------
            when ST_PRECHARGE =>
                if soa_fault_i = '1' then
                    state_next <= ST_FAULT;
                elsif (bms_en_i = '0') or (chg_en_i = '0') then
                    state_next <= ST_IDLE;
                elsif v_cell_i >= v_pre_thresh_i then
                    state_next <= ST_CC;
                else
                    state_next <= ST_PRECHARGE;
                end if;

            --------------------------------------------------------------------
            when ST_CC =>
                if soa_fault_i = '1' then
                    state_next <= ST_FAULT;
                elsif (bms_en_i = '0') or (chg_en_i = '0') then
                    state_next <= ST_IDLE;
                elsif v_cell_i < v_pre_low then
                    -- Hysteresis drop-back prevents chatter at V_PRE
                    state_next <= ST_PRECHARGE;
                elsif v_cell_i >= v_cv_enter then
                    state_next <= ST_CV;
                else
                    state_next <= ST_CC;
                end if;

            --------------------------------------------------------------------
            when ST_CV =>
                if soa_fault_i = '1' then
                    state_next <= ST_FAULT;
                elsif (bms_en_i = '0') or (chg_en_i = '0') then
                    state_next <= ST_IDLE;
                elsif eoc_confirmed = '1' then
                    state_next <= ST_DONE;
                elsif v_cell_i < v_cv_exit then
                    -- Hysteresis drop-back prevents chatter at V_CV_ENTER
                    state_next <= ST_CC;
                else
                    state_next <= ST_CV;
                end if;

            --------------------------------------------------------------------
            when ST_DONE =>
                if soa_fault_i = '1' then
                    state_next <= ST_FAULT;
                elsif (bms_en_i = '0') or (chg_en_i = '0') then
                    state_next <= ST_IDLE;
                elsif v_cell_i < v_cv_exit then
                    -- Auto-recharge once cell relaxes below OV - 2*V_HYST
                    state_next <= ST_CC;
                else
                    state_next <= ST_DONE;
                end if;

            --------------------------------------------------------------------
            when ST_FAULT =>
                -- Latched fault: exits ONLY to safe IDLE when fault cleared & safe
                if (soa_fault_i = '0') and (fault_clr_i = '1') then
                    state_next <= ST_IDLE;
                else
                    state_next <= ST_FAULT;
                end if;

            --------------------------------------------------------------------
            when others =>
                -- Safe-FSM rule: illegal state recovers immediately to FAULT
                state_next <= ST_FAULT;

        end case;
    end process p_next_state;

    ----------------------------------------------------------------------------
    -- 4. Synchronous State Register & Registered Moore Output Decoding
    --    Using state_next inside the clocked process keeps outputs 100%
    --    registered (glitch-free DFFs) with ZERO extra latency cycle!
    ----------------------------------------------------------------------------
    p_state_and_outputs : process (clk)
    begin
        if rising_edge(clk) then
            if rst_n = '0' then
                state_r       <= ST_IDLE;
                fsm_state_o   <= C_FSM_IDLE;
                chg_en_o      <= '0';
                prechg_mode_o <= '0';
                cc_mode_o     <= '0';
                cv_mode_o     <= '0';
                chg_done_o    <= '0';
                fsm_fault_o   <= '0';
            else
                state_r <= state_next;

                -- Default all registered Moore outputs low before decode
                chg_en_o      <= '0';
                prechg_mode_o <= '0';
                cc_mode_o     <= '0';
                cv_mode_o     <= '0';
                chg_done_o    <= '0';
                fsm_fault_o   <= '0';

                case state_next is
                    when ST_IDLE =>
                        fsm_state_o   <= C_FSM_IDLE;

                    when ST_PRECHARGE =>
                        fsm_state_o   <= C_FSM_PRECHARGE;
                        chg_en_o      <= '1';
                        prechg_mode_o <= '1';

                    when ST_CC =>
                        fsm_state_o   <= C_FSM_CC;
                        chg_en_o      <= '1';
                        cc_mode_o     <= '1';

                    when ST_CV =>
                        fsm_state_o   <= C_FSM_CV;
                        chg_en_o      <= '1';
                        cv_mode_o     <= '1';

                    when ST_DONE =>
                        fsm_state_o   <= C_FSM_DONE;
                        chg_done_o    <= '1';

                    when ST_FAULT =>
                        fsm_state_o   <= C_FSM_FAULT;
                        fsm_fault_o   <= '1';

                    when others =>
                        fsm_state_o   <= C_FSM_FAULT;
                        fsm_fault_o   <= '1';
                end case;
            end if;
        end if;
    end process p_state_and_outputs;

end architecture rtl;
