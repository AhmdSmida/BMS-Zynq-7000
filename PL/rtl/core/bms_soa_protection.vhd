--------------------------------------------------------------------------------
-- File        : rtl/core/bms_soa_protection.vhd
-- Project     : Zynq-7000 Hardware/Software Battery Management System (BMS)
-- Deliverable : D2 - Block B: Hardware Safety Envelope (SOA) Window Comparators
-- Target      : Digilent ZedBoard (xc7z020clg484-1) @ 100 MHz (FCLK_CLK0)
--
-- Safety Rule 1 Enforcement:
--   - All OV, UV, OC (Charge & Discharge), OT, and UT decisions execute strictly
--     in Artix-7 PL hardware with hysteresis and latched fault flags.
--   - Operates continuously even if ARM Cortex-A9 PS7 is halted or hung.
--   - Drives fail-safe registered hardware cutoff outputs (hw_chg_cutoff_o,
--     hw_dis_cutoff_o) and system power-down request (pwr_down_req_o) within
--     1 clock cycle (10 ns @ 100 MHz) of any filtered SOA threshold violation.
--------------------------------------------------------------------------------
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

use work.bms_pkg.all;

entity bms_soa_protection is
    generic (
        G_I_HYST_MA   : integer := C_I_HYST_MA;   -- 100 mA over-current hysteresis
        G_T_HYST_0P1C : integer := C_T_HYST_0P1C  -- 2.0 degC temperature hysteresis
    );
    port (
        clk             : in  std_logic;
        rst_n           : in  std_logic;

        -- Filtered Analog Measurements (Block A)
        sample_valid_i  : in  std_logic;
        v_cell_i        : in  unsigned(15 downto 0); -- mV (unsigned Q16.0)
        i_cell_i        : in  signed(15 downto 0);   -- mA (signed Q15.0; +chg / -dis)
        t_cell_i        : in  signed(15 downto 0);   -- 0.1 degC (signed 16-bit)

        -- Locked Threshold Registers (Block F: 0x1C - 0x28)
        ov_thresh_i     : in  unsigned(15 downto 0); -- Default 4200 mV
        uv_thresh_i     : in  unsigned(15 downto 0); -- Default 2800 mV
        v_hyst_i        : in  unsigned(15 downto 0); -- Default 50 mV
        oc_chg_thresh_i : in  unsigned(15 downto 0); -- Default 2600 mA
        oc_dis_thresh_i : in  unsigned(15 downto 0); -- Default 5200 mA
        ot_thresh_i     : in  signed(15 downto 0);   -- Default +450 (+45.0 degC)
        ut_thresh_i     : in  signed(15 downto 0);   -- Default 0 (0.0 degC)

        -- Fault Clear Pulse from PS7 (CTRL_REG[3] W1P; ignored while fault live)
        fault_clr_i     : in  std_logic;

        -- Latched Fault Flags (to STATUS_REG[7:3] & IRQ Controller)
        ov_flt_o        : out std_logic;
        uv_flt_o        : out std_logic;
        oc_flt_o        : out std_logic;
        ot_flt_o        : out std_logic;
        ut_flt_o        : out std_logic;

        -- Direct Hardware Safety & Cutoff Outputs (Strictly Registered)
        soa_fault_any_o : out std_logic; -- OR of all 5 latched SOA faults
        hw_chg_cutoff_o : out std_logic; -- '1' = Force Charge FET / Charger OFF
        hw_dis_cutoff_o : out std_logic; -- '1' = Force Discharge FET OFF
        pwr_down_req_o  : out std_logic  -- Critical UV or OT shutdown request
    );
end entity bms_soa_protection;

architecture rtl of bms_soa_protection is

    -- Live comparator outputs with hysteresis (clears only inside safe deadband)
    signal ov_live_r     : std_logic := '0';
    signal uv_live_r     : std_logic := '0';
    signal oc_chg_live_r : std_logic := '0';
    signal oc_dis_live_r : std_logic := '0';
    signal ot_live_r     : std_logic := '0';
    signal ut_live_r     : std_logic := '0';

    -- Latched fault flags (persist until live=0 AND fault_clr_i=1)
    signal ov_latch_r    : std_logic := '0';
    signal uv_latch_r    : std_logic := '0';
    signal oc_latch_r    : std_logic := '0';
    signal ot_latch_r    : std_logic := '0';
    signal ut_latch_r    : std_logic := '0';

begin

    ----------------------------------------------------------------------------
    -- Hardware Window Comparators with Hysteresis & Fault Latching
    -- Updates on every valid filtered sample (sample_valid_i = '1') and
    -- processes fault_clr_i synchronously on any clock edge.
    ----------------------------------------------------------------------------
    p_soa_compare : process (clk)
        variable v_int        : integer;
        variable i_int        : integer;
        variable t_int        : integer;
        variable ov_int       : integer;
        variable uv_int       : integer;
        variable vh_int       : integer;
        variable oc_chg_int   : integer;
        variable oc_dis_int   : integer;
        variable ot_int       : integer;
        variable ut_int       : integer;

        variable next_ov_live : std_logic;
        variable next_uv_live : std_logic;
        variable next_occ_live: std_logic;
        variable next_ocd_live: std_logic;
        variable next_ot_live : std_logic;
        variable next_ut_live : std_logic;
    begin
        if rising_edge(clk) then
            if rst_n = '0' then
                ov_live_r     <= '0';
                uv_live_r     <= '0';
                oc_chg_live_r <= '0';
                oc_dis_live_r <= '0';
                ot_live_r     <= '0';
                ut_live_r     <= '0';

                ov_latch_r    <= '0';
                uv_latch_r    <= '0';
                oc_latch_r    <= '0';
                ot_latch_r    <= '0';
                ut_latch_r    <= '0';
            else
                -- Preserve current live states unless a fresh sample arrives
                next_ov_live  := ov_live_r;
                next_uv_live  := uv_live_r;
                next_occ_live := oc_chg_live_r;
                next_ocd_live := oc_dis_live_r;
                next_ot_live  := ot_live_r;
                next_ut_live  := ut_live_r;

                if sample_valid_i = '1' then
                    v_int      := to_integer(v_cell_i);
                    i_int      := to_integer(i_cell_i);
                    t_int      := to_integer(t_cell_i);

                    ov_int     := to_integer(ov_thresh_i);
                    uv_int     := to_integer(uv_thresh_i);
                    vh_int     := to_integer(v_hyst_i);
                    oc_chg_int := to_integer(oc_chg_thresh_i);
                    oc_dis_int := to_integer(oc_dis_thresh_i);
                    ot_int     := to_integer(ot_thresh_i);
                    ut_int     := to_integer(ut_thresh_i);

                    -- 1. Over-Voltage (OV) with hysteresis
                    if v_int >= ov_int then
                        next_ov_live := '1';
                    elsif v_int <= (ov_int - vh_int) then
                        next_ov_live := '0';
                    end if;

                    -- 2. Under-Voltage (UV) with hysteresis
                    if v_int <= uv_int then
                        next_uv_live := '1';
                    elsif v_int >= (uv_int + vh_int) then
                        next_uv_live := '0';
                    end if;

                    -- 3. Over-Current Charge (+I) with hysteresis
                    if i_int >= oc_chg_int then
                        next_occ_live := '1';
                    elsif i_int <= (oc_chg_int - G_I_HYST_MA) then
                        next_occ_live := '0';
                    end if;

                    -- 4. Over-Current Discharge (-I) with hysteresis
                    if i_int <= (-oc_dis_int) then
                        next_ocd_live := '1';
                    elsif i_int >= (-(oc_dis_int - G_I_HYST_MA)) then
                        next_ocd_live := '0';
                    end if;

                    -- 5. Over-Temperature (OT) with hysteresis
                    if t_int >= ot_int then
                        next_ot_live := '1';
                    elsif t_int <= (ot_int - G_T_HYST_0P1C) then
                        next_ot_live := '0';
                    end if;

                    -- 6. Under-Temperature (UT) with hysteresis
                    if t_int <= ut_int then
                        next_ut_live := '1';
                    elsif t_int >= (ut_int + G_T_HYST_0P1C) then
                        next_ut_live := '0';
                    end if;
                end if;

                ov_live_r     <= next_ov_live;
                uv_live_r     <= next_uv_live;
                oc_chg_live_r <= next_occ_live;
                oc_dis_live_r <= next_ocd_live;
                ot_live_r     <= next_ot_live;
                ut_live_r     <= next_ut_live;

                -- Fault Latching: set immediately on live violation; clear ONLY
                -- when live violation is gone AND fault_clr_i is asserted.
                if next_ov_live = '1' then
                    ov_latch_r <= '1';
                elsif fault_clr_i = '1' then
                    ov_latch_r <= '0';
                end if;

                if next_uv_live = '1' then
                    uv_latch_r <= '1';
                elsif fault_clr_i = '1' then
                    uv_latch_r <= '0';
                end if;

                if (next_occ_live = '1') or (next_ocd_live = '1') then
                    oc_latch_r <= '1';
                elsif fault_clr_i = '1' then
                    oc_latch_r <= '0';
                end if;

                if next_ot_live = '1' then
                    ot_latch_r <= '1';
                elsif fault_clr_i = '1' then
                    ot_latch_r <= '0';
                end if;

                if next_ut_live = '1' then
                    ut_latch_r <= '1';
                elsif fault_clr_i = '1' then
                    ut_latch_r <= '0';
                end if;
            end if;
        end if;
    end process p_soa_compare;

    -- Latched Fault Status Outputs
    ov_flt_o <= ov_latch_r;
    uv_flt_o <= uv_latch_r;
    oc_flt_o <= oc_latch_r;
    ot_flt_o <= ot_latch_r;
    ut_flt_o <= ut_latch_r;

    -- Direct Hardware Cutoff Logic (driven strictly by registered fault latches)
    soa_fault_any_o <= ov_latch_r or uv_latch_r or oc_latch_r or ot_latch_r or ut_latch_r;

    -- Charge path cuts off on ANY SOA fault (OV, UV, OC, OT, UT)
    hw_chg_cutoff_o <= ov_latch_r or uv_latch_r or oc_latch_r or ot_latch_r or ut_latch_r;

    -- Discharge path cuts off immediately on UV, OC, OT, or UT (OV alone allows discharge relief)
    hw_dis_cutoff_o <= uv_latch_r or oc_latch_r or ot_latch_r or ut_latch_r;

    -- Critical UV or OT requests graceful system power-down
    pwr_down_req_o  <= uv_latch_r or ot_latch_r;

end architecture rtl;
