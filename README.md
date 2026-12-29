# Zynq-7000 Battery Management System

[![Platform](https://img.shields.io/badge/Target-Zynq--7000-blue)](#system-architecture)
[![Cell](https://img.shields.io/badge/Cell-1S%20Samsung%20ICR18650--26F-green)](docs/datasheets/Samsung_ICR18650-26F_Datasheet.pdf)
[![License](https://img.shields.io/badge/License-MIT-lightgrey)](LICENSE)

An open-source academic Battery Management System SoPC designed for the Digilent ZedBoard (Zynq-7020) using Hardware/Software Co-Design. All safety-critical protection decisions, charging control, and real-time State-of-Charge (SoC) / State-of-Health (SoH) / State-of-Energy (SOE) estimation execute deterministically in Artix-7 Programmable Logic (PL) VHDL, while the Dual ARM Cortex-A9 Processing System (PS7) handles boot-time threshold locking, interrupt logging, and USB-UART telemetry via bare-metal C.

> **Note:** This README is still under development.

---

## System Architecture

![System Architecture](docs/diagrams/System_Architecture.png)

---

## Repository Structure

```text
├── PL/                         # Programmable Logic (Artix-7 FPGA Hardware)
│   ├── rtl/
│   │   ├── pkg/                # Shared VHDL package (fixed-point types, ICR18650-26F constants, OCV LUT)
│   │   ├── core/               # Block A (Acq/LPF), Block B (SOA), Block C (Charge FSM), Block D (SoC), Block E (SoH/SOE)
│   │   ├── axi/                # Block F (Lockable AXI4-Lite slave & IRQ controller)
│   │   └── top/                # bms_ip_top.vhd & bms_ip_bd_wrapper.vhd (Custom Soft IP Subsystem)
│   ├── tb/
│   │   ├── models/             # 1-RC + R0 Samsung ICR18650-26F VHDL battery model
│   │   ├── unit/               # Self-checking unit testbenches for every RTL block
│   │   └── system/             # Full closed-loop & ARM-halted fault-injection system testbench
│   ├── constraints/            # Digilent ZedBoard XDC pin & timing constraints
│   └── vivado/
│       ├── scripts/            # Reproducible Vivado Tcl scripts (Block Design, Synth, P&R, Xsim)
│       └── reports/            # Post-synthesis & post-implementation timing, utilization, DRC & power reports
├── PS/                         # Processing System (Dual ARM Cortex-A9 Bare-Metal Software)
│   ├── driver/                 # Bare-metal C driver (bms_open, bms_start, bms_stop, bms_status)
│   └── app/                    # ZedBoard bare-metal application (init, lock, GIC ISR, xil_printf UART)
└── docs/
    ├── datasheets/             # Samsung ICR18650-26F datasheet PDF
    └── diagrams/               # Architecture, FSM diagram & captured simulation waveforms
```

---

## Charge & Fault Protection FSM

![Charge & Fault Protection FSM](docs/diagrams/Charge_FSM.png)
