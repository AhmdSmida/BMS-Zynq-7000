/*******************************************************************************
 * File        : PS/app/main.c
 * Project     : Zynq-7000 Hardware/Software Battery Management System (BMS)
 * Description : Bare-Metal ZedBoard Supervision, GIC ISR & UART Telemetry
 * Target      : Digilent ZedBoard PS7 (ARM Cortex-A9) | UART1 115200 8N1
 *
 * Boot & Runtime Sequence:
 *   1. Loads Samsung SDI ICR18650-26F verified thresholds via bms_open().
 *   2. Permanently asserts CTRL_REG[31] CONFIG_LOCK and verifies lock engagement.
 *   3. Configures Zynq GIC (XScuGic) for PS-PL IRQ_F2P[0] (ID 61).
 *   4. Starts active BMS monitoring, charging, and Rest OCV LUT calibration.
 *   5. Streams periodic fixed-point telemetry over USB-UART via xil_printf()
 *      and logs asynchronous hardware fault IRQs & shutdown requests.
 ******************************************************************************/
#include "xparameters.h"
#include "xil_printf.h"
#include "xil_exception.h"
#include "xscugic.h"
#include "sleep.h"

#include "../driver/bms_driver.h"

/* Portable Base Address & IRQ resolution across Vitis Unified (SDT) & Classic SDK */
#if defined(XPAR_BMS_IP_0_BASEADDR)
    #define BMS_HW_BASEADDR   XPAR_BMS_IP_0_BASEADDR
#elif defined(XPAR_BMS_IP_0_S_AXI_BASEADDR)
    #define BMS_HW_BASEADDR   XPAR_BMS_IP_0_S_AXI_BASEADDR
#else
    #define BMS_HW_BASEADDR   BMS_DEFAULT_BASEADDR
#endif

#if defined(XPAR_FABRIC_BMS_IP_0_BMS_IRQ_O_INTR)
    #define BMS_HW_IRQ_ID     XPAR_FABRIC_BMS_IP_0_BMS_IRQ_O_INTR
#else
    #define BMS_HW_IRQ_ID     BMS_DEFAULT_IRQ_ID
#endif

#if defined(XPAR_XSCUGIC_0_BASEADDR)
    #define GIC_LOOKUP_ARG    XPAR_XSCUGIC_0_BASEADDR
#else
    #define GIC_LOOKUP_ARG    XPAR_SCUGIC_SINGLE_DEVICE_ID
#endif

static XScuGic g_gic;
static bms_handle_t g_bms;
static volatile uint32_t g_irq_count = 0U;
static volatile uint32_t g_last_irq_status = 0U;

/* ============================================================================
 * Dedicated PS-PL Fault / Warning / EOC Interrupt Service Routine (GIC ID 61)
 * Note: Hardware MOSFET & Charger cutoffs ALREADY executed in PL within 10 ns!
 *       This ISR performs non-critical logging & shutdown coordination.
 * ============================================================================ */
static void bms_gic_isr(void *callback_ref) {
    bms_handle_t *dev = (bms_handle_t *)callback_ref;
    bms_status_t st;

    g_irq_count++;
    if (bms_status(dev, &st) == BMS_OK) {
        g_last_irq_status = st.raw_status;
    }

    /* Mask further interrupts temporarily if a latched fault holds the level line high */
    XScuGic_Disable(&g_gic, dev->irq_id);
}

static int setup_gic_interrupt(bms_handle_t *dev) {
    XScuGic_Config *gic_cfg;
    int rc;

    gic_cfg = XScuGic_LookupConfig(GIC_LOOKUP_ARG);
    if (!gic_cfg) {
        return XST_FAILURE;
    }

    rc = XScuGic_CfgInitialize(&g_gic, gic_cfg, gic_cfg->CpuBaseAddress);
    if (rc != XST_SUCCESS) {
        return rc;
    }

    /* Level-high sensitive interrupt (matches bms_irq_o) */
    XScuGic_SetPriorityTriggerType(&g_gic, dev->irq_id, 0xA0, 0x01);

    rc = XScuGic_Connect(&g_gic, dev->irq_id,
                         (Xil_InterruptHandler)bms_gic_isr, (void *)dev);
    if (rc != XST_SUCCESS) {
        return rc;
    }

    XScuGic_Enable(&g_gic, dev->irq_id);

    Xil_ExceptionInit();
    Xil_ExceptionRegisterHandler(XIL_EXCEPTION_ID_INT,
                                 (Xil_ExceptionHandler)XScuGic_InterruptHandler,
                                 &g_gic);
    Xil_ExceptionEnable();

    return XST_SUCCESS;
}

int main(void) {
    bms_config_t cfg;
    bms_status_t st;
    uint32_t last_seen_irq = 0U;
    int rc;

    xil_printf("\r\n============================================================\r\n");
    xil_printf(" Zynq-7000 Module 3 BMS - Bare-Metal Supervisor (ZedBoard)\r\n");
    xil_printf(" Cell: Samsung SDI ICR18650-26F | AXI Base: 0x%08lX\r\n",
               (unsigned long)BMS_HW_BASEADDR);
    xil_printf("============================================================\r\n");

    /* 1. Populate verified Samsung ICR18650-26F datasheet thresholds */
    bms_get_default_icr18650_26f_config(&cfg);

    /* 2. Open BMS driver & write thresholds prior to locking */
    rc = bms_open(&g_bms, (uintptr_t)BMS_HW_BASEADDR, BMS_HW_IRQ_ID, &cfg);
    if (rc == BMS_ERR_LOCKED) {
        xil_printf("[WARN] BMS registers already locked from prior boot.\r\n");
    } else if (rc != BMS_OK) {
        xil_printf("[ERR ] bms_open() failed (rc=%d)\r\n", rc);
        return -1;
    } else {
        xil_printf("[INFO] Thresholds programmed (OV=%u mV, UV=%u mV, OT=%d.%d C).\r\n",
                   (unsigned int)cfg.ov_mv, (unsigned int)cfg.uv_mv,
                   cfg.ot_0p1c / 10, cfg.ot_0p1c % 10);
    }

    /* 3. Assert Safety Rule 4 Permanent Hardware CONFIG_LOCK */
    rc = bms_lock_config(&g_bms);
    if (rc != BMS_OK) {
        xil_printf("[ERR ] Failed to engage hardware CONFIG_LOCK!\r\n");
        return -1;
    }
    xil_printf("[SAFE] Hardware CONFIG_LOCK asserted (0x1C-0x2C permanently locked).\r\n");

    /* 4. Connect Zynq GIC IRQ_F2P[0] */
    if (setup_gic_interrupt(&g_bms) != XST_SUCCESS) {
        xil_printf("[ERR ] GIC interrupt initialization failed.\r\n");
        return -1;
    }
    xil_printf("[INFO] GIC IRQ_F2P connected on ID %u.\r\n", (unsigned int)g_bms.irq_id);

    /* 5. Start active BMS supervision, charging, and Rest OCV LUT calibration */
    rc = bms_start(&g_bms, 1U, 1U);
    if (rc != BMS_OK) {
        xil_printf("[WARN] bms_start() returned %d (check SW0 Security LOCK).\r\n", rc);
    } else {
        xil_printf("[INFO] BMS Active (BMS_EN=1, CHG_EN=1, OCV_CAL_EN=1).\r\n");
    }

    /* 6. Periodic USB-UART Telemetry & Fault Supervision Loop (1 Hz) */
    while (1) {
        if (g_irq_count != last_seen_irq) {
            last_seen_irq = g_irq_count;
            xil_printf("[ISR ] Hardware IRQ #%lu fired! Raw STATUS=0x%08lX\r\n",
                       (unsigned long)last_seen_irq,
                       (unsigned long)g_last_irq_status);
        }

        if (bms_status(&g_bms, &st) == BMS_OK) {
            bms_print_telemetry_uart(&st);

            /* Graceful power-down coordination log */
            if (st.pwr_down_req) {
                xil_printf("[SAFE] PWR_DOWN_REQ active -> "
                           "requesting graceful system shutdown.\r\n");
            }

            /* Re-enable GIC IRQ automatically once fault condition has cleared */
            if (!st.ov_flt && !st.uv_flt && !st.oc_flt && !st.ot_flt && !st.ut_flt &&
                !st.low_bat_warn && !st.chg_done) {
                XScuGic_Enable(&g_gic, g_bms.irq_id);
            }
        }

        usleep(1000000); /* 1 second cadence */
    }

    return 0;
}
