--------------------------------------------------------------------------------
-- File        : rtl/top/bms_ip_bd_wrapper.vhd
-- Project     : Zynq-7000 Hardware/Software Battery Management System (BMS)
-- Deliverable : D3 & D4 - Vivado IP Integrator (Block Design) Wrapper
-- Target      : Digilent ZedBoard (xc7z020clg484-1) @ 100 MHz (0x43C2_0000)
--
-- Purpose:
--   Exposes 100% pure std_logic / std_logic_vector ports with Xilinx Vivado
--   X_INTERFACE_INFO attributes so Vivado IP Packager & Block Design
--   automatically recognize:
--     - S_AXI (AXI4-Lite slave, 32-bit, @ 0x43C2_0000)
--     - s_axi_aclk / s_axi_aresetn (100 MHz FCLK_CLK0 domain)
--     - bms_irq_o (LEVEL_HIGH interrupt -> processing_system7_0/IRQ_F2P[0])
--     - Native XADC DRP ports -> xadc_wiz_0
--     - Direct PL actuators (Pmod JA), peer endpoints (SW0/SW1), & LEDs (LD0-LD7)
--------------------------------------------------------------------------------
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

use work.bms_pkg.all;

entity bms_ip_bd_wrapper is
    generic (
        G_SAMPLE_DIV_CYCLES    : positive := 100000; -- 1 kHz @ 100 MHz
        G_FILTER_SHIFT         : natural  := 2;      -- EMA alpha = 1/4
        G_DT_MS                : positive := 1;      -- 1 ms per sample
        G_REST_WINDOW_SAMPLES  : positive := 16;     -- Rest OCV window
        G_EOC_DEBOUNCE_SAMPLES : positive := 8       -- EOC taper debounce
    );
    port (
        -- Clock & Reset
        s_axi_aclk      : in  std_logic;
        s_axi_aresetn   : in  std_logic;

        -- AXI4-Lite Slave Interface (M_AXI_GP0)
        s_axi_awaddr    : in  std_logic_vector(11 downto 0);
        s_axi_awprot    : in  std_logic_vector(2 downto 0);
        s_axi_awvalid   : in  std_logic;
        s_axi_awready   : out std_logic;
        s_axi_wdata     : in  std_logic_vector(31 downto 0);
        s_axi_wstrb     : in  std_logic_vector(3 downto 0);
        s_axi_wvalid    : in  std_logic;
        s_axi_wready    : out std_logic;
        s_axi_bresp     : out std_logic_vector(1 downto 0);
        s_axi_bvalid    : out std_logic;
        s_axi_bready    : in  std_logic;
        s_axi_araddr    : in  std_logic_vector(11 downto 0);
        s_axi_arprot    : in  std_logic_vector(2 downto 0);
        s_axi_arvalid   : in  std_logic;
        s_axi_arready   : out std_logic;
        s_axi_rdata     : out std_logic_vector(31 downto 0);
        s_axi_rresp     : out std_logic_vector(1 downto 0);
        s_axi_rvalid    : out std_logic;
        s_axi_rready    : in  std_logic;

        -- Native Xilinx XADC Wizard DRP Interface (Hardware Mode)
        xadc_daddr_o    : out std_logic_vector(6 downto 0);
        xadc_den_o      : out std_logic;
        xadc_dwe_o      : out std_logic;
        xadc_di_o       : out std_logic_vector(15 downto 0);
        xadc_do_i       : in  std_logic_vector(15 downto 0);
        xadc_drdy_i     : in  std_logic;

        -- Direct Hardware Actuators (Wired to ZedBoard Pmod JA)
        chg_en_o        : out std_logic;
        chg_fet_en_o    : out std_logic;
        dis_fet_en_o    : out std_logic;
        prechg_mode_o   : out std_logic;
        cc_mode_o       : out std_logic;
        cv_mode_o       : out std_logic;

        -- External Control, Alert & Interrupt I/O
        sec_locked_i    : in  std_logic; -- External write-lock (ZedBoard SW0)
        pwr_down_ack_i  : in  std_logic; -- Shutdown acknowledge (ZedBoard SW1)
        low_bat_warn_o  : out std_logic; -- SoC <= 15% warning (Pmod JA9)
        crit_fault_o    : out std_logic; -- Latched critical SOA fault (Pmod JA10)
        pwr_down_req_o  : out std_logic; -- Critical UV/OT shutdown req (Pmod JB1)
        bms_irq_o       : out std_logic; -- Dedicated IRQ (PS7 IRQ_F2P[0])

        -- ZedBoard Onboard Status LEDs (LD0..LD7) for Live Bench Demo
        status_leds_o   : out std_logic_vector(7 downto 0)
    );

    -- Xilinx Vivado IP Integrator Interface Attributes (Must be in entity scope)
    attribute X_INTERFACE_INFO      : string;
    attribute X_INTERFACE_PARAMETER : string;

    attribute X_INTERFACE_INFO of s_axi_aclk    : signal is "xilinx.com:signal:clock:1.0 s_axi_aclk CLK";
    attribute X_INTERFACE_PARAMETER of s_axi_aclk : signal is "ASSOCIATED_BUSIF S_AXI, ASSOCIATED_RESET s_axi_aresetn, FREQ_HZ 100000000";

    attribute X_INTERFACE_INFO of s_axi_aresetn : signal is "xilinx.com:signal:reset:1.0 s_axi_aresetn RST";
    attribute X_INTERFACE_PARAMETER of s_axi_aresetn : signal is "POLARITY ACTIVE_LOW";

    attribute X_INTERFACE_INFO of bms_irq_o     : signal is "xilinx.com:signal:interrupt:1.0 bms_irq_o INTERRUPT";
    attribute X_INTERFACE_PARAMETER of bms_irq_o : signal is "SENSITIVITY LEVEL_HIGH";

    attribute X_INTERFACE_INFO of s_axi_awaddr  : signal is "xilinx.com:interface:aximm:1.0 S_AXI AWADDR";
    attribute X_INTERFACE_INFO of s_axi_awprot  : signal is "xilinx.com:interface:aximm:1.0 S_AXI AWPROT";
    attribute X_INTERFACE_INFO of s_axi_awvalid : signal is "xilinx.com:interface:aximm:1.0 S_AXI AWVALID";
    attribute X_INTERFACE_INFO of s_axi_awready : signal is "xilinx.com:interface:aximm:1.0 S_AXI AWREADY";
    attribute X_INTERFACE_INFO of s_axi_wdata   : signal is "xilinx.com:interface:aximm:1.0 S_AXI WDATA";
    attribute X_INTERFACE_INFO of s_axi_wstrb   : signal is "xilinx.com:interface:aximm:1.0 S_AXI WSTRB";
    attribute X_INTERFACE_INFO of s_axi_wvalid  : signal is "xilinx.com:interface:aximm:1.0 S_AXI WVALID";
    attribute X_INTERFACE_INFO of s_axi_wready  : signal is "xilinx.com:interface:aximm:1.0 S_AXI WREADY";
    attribute X_INTERFACE_INFO of s_axi_bresp   : signal is "xilinx.com:interface:aximm:1.0 S_AXI BRESP";
    attribute X_INTERFACE_INFO of s_axi_bvalid  : signal is "xilinx.com:interface:aximm:1.0 S_AXI BVALID";
    attribute X_INTERFACE_INFO of s_axi_bready  : signal is "xilinx.com:interface:aximm:1.0 S_AXI BREADY";
    attribute X_INTERFACE_INFO of s_axi_araddr  : signal is "xilinx.com:interface:aximm:1.0 S_AXI ARADDR";
    attribute X_INTERFACE_INFO of s_axi_arprot  : signal is "xilinx.com:interface:aximm:1.0 S_AXI ARPROT";
    attribute X_INTERFACE_INFO of s_axi_arvalid : signal is "xilinx.com:interface:aximm:1.0 S_AXI ARVALID";
    attribute X_INTERFACE_INFO of s_axi_arready : signal is "xilinx.com:interface:aximm:1.0 S_AXI ARREADY";
    attribute X_INTERFACE_INFO of s_axi_rdata   : signal is "xilinx.com:interface:aximm:1.0 S_AXI RDATA";
    attribute X_INTERFACE_INFO of s_axi_rresp   : signal is "xilinx.com:interface:aximm:1.0 S_AXI RRESP";
    attribute X_INTERFACE_INFO of s_axi_rvalid  : signal is "xilinx.com:interface:aximm:1.0 S_AXI RVALID";
    attribute X_INTERFACE_INFO of s_axi_rready  : signal is "xilinx.com:interface:aximm:1.0 S_AXI RREADY";
    attribute X_INTERFACE_PARAMETER of s_axi_awaddr : signal is "PROTOCOL AXI4LITE, DATA_WIDTH 32, ADDR_WIDTH 12";
end entity bms_ip_bd_wrapper;

architecture rtl of bms_ip_bd_wrapper is

    signal chg_en_s       : std_logic;
    signal chg_fet_en_s   : std_logic;
    signal dis_fet_en_s   : std_logic;
    signal prechg_mode_s  : std_logic;
    signal cc_mode_s      : std_logic;
    signal cv_mode_s      : std_logic;
    signal low_bat_warn_s : std_logic;
    signal crit_fault_s   : std_logic;

begin

    u_bms_core : entity work.bms_ip_top
        generic map (
            G_SAMPLE_DIV_CYCLES    => G_SAMPLE_DIV_CYCLES,
            G_FILTER_SHIFT         => G_FILTER_SHIFT,
            G_DT_MS                => G_DT_MS,
            G_REST_WINDOW_SAMPLES  => G_REST_WINDOW_SAMPLES,
            G_EOC_DEBOUNCE_SAMPLES => G_EOC_DEBOUNCE_SAMPLES,
            G_I_EOC_MA             => C_I_EOC_DEFAULT_MA
        )
        port map (
            s_axi_aclk       => s_axi_aclk,
            s_axi_aresetn    => s_axi_aresetn,
            s_axi_awaddr     => s_axi_awaddr,
            s_axi_awprot     => s_axi_awprot,
            s_axi_awvalid    => s_axi_awvalid,
            s_axi_awready    => s_axi_awready,
            s_axi_wdata      => s_axi_wdata,
            s_axi_wstrb      => s_axi_wstrb,
            s_axi_wvalid     => s_axi_wvalid,
            s_axi_wready     => s_axi_wready,
            s_axi_bresp      => s_axi_bresp,
            s_axi_bvalid     => s_axi_bvalid,
            s_axi_bready     => s_axi_bready,
            s_axi_araddr     => s_axi_araddr,
            s_axi_arprot     => s_axi_arprot,
            s_axi_arvalid    => s_axi_arvalid,
            s_axi_arready    => s_axi_arready,
            s_axi_rdata      => s_axi_rdata,
            s_axi_rresp      => s_axi_rresp,
            s_axi_rvalid     => s_axi_rvalid,
            s_axi_rready     => s_axi_rready,
            use_sim_inputs_i => '0', -- Hardware XADC DRP mode active on ZedBoard
            sim_v_mv_i       => (others => '0'),
            sim_i_ma_i       => (others => '0'),
            sim_t_0p1c_i     => (others => '0'),
            xadc_daddr_o     => xadc_daddr_o,
            xadc_den_o       => xadc_den_o,
            xadc_dwe_o       => xadc_dwe_o,
            xadc_di_o        => xadc_di_o,
            xadc_do_i        => xadc_do_i,
            xadc_drdy_i      => xadc_drdy_i,
            chg_en_o         => chg_en_s,
            chg_fet_en_o     => chg_fet_en_s,
            dis_fet_en_o     => dis_fet_en_s,
            prechg_mode_o    => prechg_mode_s,
            cc_mode_o        => cc_mode_s,
            cv_mode_o        => cv_mode_s,
            sec_locked_i     => sec_locked_i,
            pwr_down_ack_i   => pwr_down_ack_i,
            low_bat_warn_o   => low_bat_warn_s,
            crit_fault_o     => crit_fault_s,
            pwr_down_req_o   => pwr_down_req_o,
            bms_irq_o        => bms_irq_o
        );

    chg_en_o       <= chg_en_s;
    chg_fet_en_o   <= chg_fet_en_s;
    dis_fet_en_o   <= dis_fet_en_s;
    prechg_mode_o  <= prechg_mode_s;
    cc_mode_o      <= cc_mode_s;
    cv_mode_o      <= cv_mode_s;
    low_bat_warn_o <= low_bat_warn_s;
    crit_fault_o   <= crit_fault_s;

    -- Live ZedBoard Visual Diagnostic LEDs (LD0..LD7)
    status_leds_o(0) <= chg_en_s;       -- LD0: Charger IC Enable
    status_leds_o(1) <= chg_fet_en_s;   -- LD1: Charge MOSFET ON
    status_leds_o(2) <= dis_fet_en_s;   -- LD2: Discharge MOSFET ON
    status_leds_o(3) <= prechg_mode_s;  -- LD3: PRECHARGE Mode
    status_leds_o(4) <= cc_mode_s;      -- LD4: CC Mode
    status_leds_o(5) <= cv_mode_s;      -- LD5: CV Mode
    status_leds_o(6) <= low_bat_warn_s; -- LD6: Low Battery Warning (<= 15%)
    status_leds_o(7) <= crit_fault_s;   -- LD7: Hardware SOA FAULT Tripped!

end architecture rtl;
