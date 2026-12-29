# ==============================================================================
# File        : constraints/zedboard_bms.xdc
# Project     : Zynq-7000 Hardware/Software Battery Management System (BMS)
# Deliverable : D4 - Digilent ZedBoard (xc7z020clg484-1) Pin & Timing XDC
#
# Safety Rule 3 Compliance:
#   - Zero unconstrained PL I/O pins (every top-level BD PL port is placed)
#   - Zero waived DRCs, zero eFUSE programming properties
#   - Strict MIO/EMIO discipline (PS UART1/SD0/DDR3 stay on PS MIO;
#     XADC analog, Pmod actuators, Switches, and LEDs are placed on PL banks)
#
# Bank Voltage Discipline (Digilent ZedBoard Rev C/D Factory Jumper J18):
#   - Bank 13 (Pmod JA, JB) : Fixed 3.3V -> LVCMOS33
#   - Bank 33 (User LEDs)   : Fixed 3.3V -> LVCMOS33
#   - Bank 35 (XADC, SW0-1) : VADJ (1.8V default on J18) -> LVCMOS18
#     *Note: If your lab ZedBoard J18 jumper is moved to 2.5V, update Bank 35
#      LVCMOS18 lines below to LVCMOS25.*
# ==============================================================================

# ------------------------------------------------------------------------------
# 1. XADC Analog Front-End Header (JXADC / AMS Header - Bank 35)
#    - VP_VN (Dedicated XADC pins L11/M12) : Cell Voltage V_cell (0..1.0 V -> 0..5000 mV)
#    - VAUX0 (F16/E16)                     : Shunt Current I_shunt (0.5V mid -> +/-6000 mA)
#    - VAUX8 (D16/D17)                     : NTC Temperature T_ntc (-20..+80 degC)
# ------------------------------------------------------------------------------
# Dedicated VP_0 / VN_0 are fixed silicon pins (L11/M12) auto-placed by Vivado.
set_property PACKAGE_PIN F16 [get_ports {Vaux0_v_p}]
set_property PACKAGE_PIN E16 [get_ports {Vaux0_v_n}]
set_property IOSTANDARD LVCMOS18 [get_ports {Vaux0_v_p Vaux0_v_n}]

set_property PACKAGE_PIN D16 [get_ports {Vaux8_v_p}]
set_property PACKAGE_PIN D17 [get_ports {Vaux8_v_n}]
set_property IOSTANDARD LVCMOS18 [get_ports {Vaux8_v_p Vaux8_v_n}]

# ------------------------------------------------------------------------------
# 2. Direct Hardware Safety Actuators & Status Outputs
#    Pmod JA (Bank 13, 3.3V LVCMOS33) + Pmod JB1 (Bank 13, 3.3V LVCMOS33)
# ------------------------------------------------------------------------------
set_property PACKAGE_PIN Y11  [get_ports {chg_en_o}]       ;# JA1: Charger IC Enable
set_property PACKAGE_PIN AA11 [get_ports {chg_fet_en_o}]   ;# JA2: Charge MOSFET Gate Enable
set_property PACKAGE_PIN Y10  [get_ports {dis_fet_en_o}]   ;# JA3: Discharge MOSFET Gate Enable
set_property PACKAGE_PIN AA9  [get_ports {prechg_mode_o}]  ;# JA4: Precharge Mode Select
set_property PACKAGE_PIN AB11 [get_ports {cc_mode_o}]      ;# JA7: Constant Current Mode Select
set_property PACKAGE_PIN AB10 [get_ports {cv_mode_o}]      ;# JA8: Constant Voltage Mode Select
set_property PACKAGE_PIN AB9  [get_ports {low_bat_warn_o}] ;# JA9: Low-Bat Warn (<=15%)
set_property PACKAGE_PIN AA8  [get_ports {crit_fault_o}]   ;# JA10: Critical SOA Fault
set_property PACKAGE_PIN W12  [get_ports {pwr_down_req_o}] ;# JB1: Graceful Power-Down Req

set_property IOSTANDARD LVCMOS33 [get_ports {
    chg_en_o chg_fet_en_o dis_fet_en_o
    prechg_mode_o cc_mode_o cv_mode_o
    low_bat_warn_o crit_fault_o pwr_down_req_o
}]
set_property DRIVE 8 [get_ports {chg_en_o chg_fet_en_o dis_fet_en_o}]
set_property SLEW SLOW [get_ports {
    chg_en_o chg_fet_en_o dis_fet_en_o
    prechg_mode_o cc_mode_o cv_mode_o
    low_bat_warn_o crit_fault_o pwr_down_req_o
}]

# ------------------------------------------------------------------------------
# 3. External Control Inputs - ZedBoard Slide Switches
#    Bank 35 (VADJ = 1.8V default on J18)
# ------------------------------------------------------------------------------
set_property PACKAGE_PIN F22 [get_ports {sec_locked_i}]    ;# SW0: External Write-Lock Input
set_property PACKAGE_PIN G22 [get_ports {pwr_down_ack_i}]  ;# SW1: Shutdown Acknowledge Input
set_property IOSTANDARD LVCMOS18 [get_ports {sec_locked_i pwr_down_ack_i}]

# ------------------------------------------------------------------------------
# 4. Onboard Visual Diagnostic LEDs (LD0..LD7) - Bank 33 (Fixed 3.3V)
# ------------------------------------------------------------------------------
set_property PACKAGE_PIN T22 [get_ports {status_leds_o[0]}] ;# LD0: chg_en_o
set_property PACKAGE_PIN T21 [get_ports {status_leds_o[1]}] ;# LD1: chg_fet_en_o
set_property PACKAGE_PIN U22 [get_ports {status_leds_o[2]}] ;# LD2: dis_fet_en_o
set_property PACKAGE_PIN U21 [get_ports {status_leds_o[3]}] ;# LD3: prechg_mode_o
set_property PACKAGE_PIN V22 [get_ports {status_leds_o[4]}] ;# LD4: cc_mode_o
set_property PACKAGE_PIN W22 [get_ports {status_leds_o[5]}] ;# LD5: cv_mode_o
set_property PACKAGE_PIN U19 [get_ports {status_leds_o[6]}] ;# LD6: low_bat_warn_o
set_property PACKAGE_PIN U14 [get_ports {status_leds_o[7]}] ;# LD7: crit_fault_o
set_property IOSTANDARD LVCMOS33 [get_ports {status_leds_o[*]}]

# ------------------------------------------------------------------------------
# 5. Timing & CDC Constraints (100 MHz FCLK_CLK0 auto-created by PS7 IP)
# ------------------------------------------------------------------------------
# Asynchronous peer switch inputs are protected by internal 2-FF synchronizers
set_false_path -from [get_ports {sec_locked_i pwr_down_ack_i}]
# Mark 2-FF synchronizer flip-flops with ASYNC_REG for optimal metastability MTBF
set_property ASYNC_REG TRUE [get_cells -hier -filter {NAME =~ *sec_locked_sync_r_reg* || NAME =~ *pwr_ack_sync_r_reg*}]

# Slow human-visible LED & off-chip MOSFET driver pins (registered DFF outputs)
set_false_path -to [get_ports {status_leds_o[*]}]
set_false_path -to [get_ports {
    chg_en_o chg_fet_en_o dis_fet_en_o
    prechg_mode_o cc_mode_o cv_mode_o
    low_bat_warn_o crit_fault_o pwr_down_req_o
}]

# ------------------------------------------------------------------------------
# 6. Bitstream Configuration Hygiene (Rule 3: Zero eFUSEs, Zero Waived DRCs)
# ------------------------------------------------------------------------------
set_property CFGBVS VCCO [current_design]
set_property CONFIG_VOLTAGE 3.3 [current_design]
set_property BITSTREAM.GENERAL.COMPRESS TRUE [current_design]
