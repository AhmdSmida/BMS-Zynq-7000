/*******************************************************************************
 * File        : PS/driver/bms_driver.h
 * Project     : Zynq-7000 Hardware/Software Battery Management System (BMS)
 * Description : Bare-Metal C Driver Header (PS7 ARM Cortex-A9)
 * Target      : Digilent ZedBoard (xc7z020clg484-1) | Base: 0x43C2_0000
 *
 * Implements Core Lifecycle API:
 *   - bms_open()
 *   - bms_start()
 *   - bms_stop()
 *   - bms_status()
 * Plus one-time threshold locking, fault recovery, and lightweight xil_printf()
 * fixed-point UART telemetry (no float/printf overhead).
 ******************************************************************************/
#ifndef BMS_DRIVER_H
#define BMS_DRIVER_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================================
 * Default Hardware Base Address & GIC Interrupt ID
 * ============================================================================ */
#define BMS_DEFAULT_BASEADDR        0x43C20000UL
#define BMS_DEFAULT_IRQ_ID          61U /* Zynq GIC SPI IRQ_F2P[0] */

/* ============================================================================
 * AXI4-Lite Register Offsets (Base: 0x43C2_0000, 32-bit Word-Aligned)
 * ============================================================================ */
#define BMS_REG_CTRL                0x00U /* R/W  : Control & Bit[31] CONFIG_LOCK */
#define BMS_REG_STATUS              0x04U /* RO   : FSM State, Faults & Lock Flags */
#define BMS_REG_IRQ_EN              0x08U /* R/W  : GIC Interrupt Mask */
#define BMS_REG_VCELL_MEAS          0x0CU /* RO   : Filtered Cell Voltage (mV, u16) */
#define BMS_REG_ICELL_MEAS          0x10U /* RO   : Filtered Shunt Current (mA, s16) */
#define BMS_REG_TEMP_MEAS           0x14U /* RO   : Filtered NTC Temp (0.1 degC, s16) */
#define BMS_REG_SOC                 0x18U /* RO   : State of Charge (0.01%, 0..10000) */
#define BMS_REG_V_THRESH            0x1CU /* R/W* : [15:0] OV_mV, [31:16] UV_mV */
#define BMS_REG_V_CHG               0x20U /* R/W* : [15:0] V_PRE_mV, [31:16] V_HYST_mV */
#define BMS_REG_I_THRESH            0x24U /* R/W* : [15:0] OC_CHG_mA, [31:16] OC_DIS_mA */
#define BMS_REG_T_THRESH            0x28U /* R/W* : [15:0] OT_0p1C, [31:16] UT_0p1C */
#define BMS_REG_Q_NOM               0x2CU /* R/W* : [23:0] Q_NOM_mAs, [31:24] INIT_SOC_% */
#define BMS_REG_SOH                 0x30U /* RO   : [15:0] SoH (0.01%), [31:16] R0 (mOhm) */
#define BMS_REG_SOE_LIMIT           0x34U /* RO   : [15:0] I_chg_max, [31:16] I_dis_max */

/* CTRL_REG (0x00) Bit Masks */
#define BMS_CTRL_BMS_EN             (1UL << 0)
#define BMS_CTRL_CHG_EN             (1UL << 1)
#define BMS_CTRL_OCV_CAL_EN         (1UL << 2)
#define BMS_CTRL_FAULT_CLR          (1UL << 3)
#define BMS_CTRL_CONFIG_LOCK        (1UL << 31)

/* STATUS_REG (0x04) Bit Masks */
#define BMS_STATUS_FSM_MASK         0x07UL
#define BMS_STATUS_OV_FLT           (1UL << 3)
#define BMS_STATUS_UV_FLT           (1UL << 4)
#define BMS_STATUS_OC_FLT           (1UL << 5)
#define BMS_STATUS_OT_FLT           (1UL << 6)
#define BMS_STATUS_UT_FLT           (1UL << 7)
#define BMS_STATUS_LOW_BAT_WARN     (1UL << 8)
#define BMS_STATUS_CHG_DONE         (1UL << 9)
#define BMS_STATUS_PWR_DOWN_REQ     (1UL << 10)
#define BMS_STATUS_SEC_LOCKED       (1UL << 11)
#define BMS_STATUS_LOCKED_FLAG      (1UL << 31)

/* IRQ_EN_REG (0x08) Bit Masks */
#define BMS_IRQ_OV_EN               (1UL << 0)
#define BMS_IRQ_UV_EN               (1UL << 1)
#define BMS_IRQ_OC_EN               (1UL << 2)
#define BMS_IRQ_OT_EN               (1UL << 3)
#define BMS_IRQ_LOW_BAT_EN          (1UL << 4)
#define BMS_IRQ_CHG_DONE_EN         (1UL << 5)
#define BMS_IRQ_ALL_FAULTS_EN       0x0000001FUL
#define BMS_IRQ_ALL_EN              0x0000003FUL

/* Driver Return Codes */
#define BMS_OK                      0
#define BMS_ERR_INVALID_ARG        -1
#define BMS_ERR_NOT_OPEN           -2
#define BMS_ERR_LOCKED             -3
#define BMS_ERR_FAULT_PERSISTS     -4

typedef enum {
    BMS_FSM_IDLE      = 0,
    BMS_FSM_PRECHARGE = 1,
    BMS_FSM_CC        = 2,
    BMS_FSM_CV        = 3,
    BMS_FSM_DONE      = 4,
    BMS_FSM_FAULT     = 5
} bms_fsm_state_t;

typedef struct {
    uint16_t ov_mv;          /* Over-voltage cutoff (mV), ICR18650-26F: 4200 */
    uint16_t uv_mv;          /* Under-voltage cutoff (mV), ICR18650-26F: 2800 */
    uint16_t v_pre_mv;       /* Precharge->CC threshold (mV): 3000 */
    uint16_t v_hyst_mv;      /* Voltage hysteresis (mV): 50 */
    uint16_t oc_chg_ma;      /* Charge over-current (mA), ICR18650-26F: 2600 */
    uint16_t oc_dis_ma;      /* Discharge over-current (mA), ICR18650-26F: 5200 */
    int16_t  ot_0p1c;        /* Over-temperature (0.1 degC), ICR18650-26F: +450 */
    int16_t  ut_0p1c;        /* Under-temperature (0.1 degC), ICR18650-26F: 0 */
    uint32_t q_nom_mas;      /* Nominal capacity (mAs), 2600 mAh = 9360000 */
    uint8_t  init_soc_pct;   /* Initial SoC seed (0..100%), default 50 */
    uint32_t irq_mask;       /* IRQ_EN_REG mask, default 0x3F */
} bms_config_t;

typedef struct {
    bms_fsm_state_t fsm_state;
    uint16_t vcell_mv;       /* Filtered cell voltage (mV) */
    int16_t  icell_ma;       /* Filtered current (mA; +chg / -dis) */
    int16_t  temp_0p1c;      /* Filtered temperature (0.1 degC) */
    uint16_t soc_0p01pct;    /* State of Charge (0..10000 -> 0.00%..100.00%) */
    uint16_t soh_0p01pct;    /* M8 Stretch: State of Health (0.01%) */
    uint16_t r0_mohm;        /* M8 Stretch: Internal resistance R0 (mOhm) */
    uint16_t soe_ichg_max_ma;/* M8 Stretch: Dynamic max charge current (mA) */
    uint16_t soe_idis_max_ma;/* M8 Stretch: Dynamic max discharge current (mA) */
    uint32_t raw_status;
    uint8_t  ov_flt;
    uint8_t  uv_flt;
    uint8_t  oc_flt;
    uint8_t  ot_flt;
    uint8_t  ut_flt;
    uint8_t  low_bat_warn;
    uint8_t  chg_done;
    uint8_t  pwr_down_req;
    uint8_t  sec_locked;
    uint8_t  locked_flag;
} bms_status_t;

typedef struct {
    uintptr_t base_addr;
    uint32_t  irq_id;
    uint8_t   is_open;
} bms_handle_t;

/* Core Lifecycle API */
int bms_open(bms_handle_t *dev, uintptr_t base_addr, uint32_t irq_id, const bms_config_t *cfg);
int bms_start(bms_handle_t *dev, uint8_t enable_charge, uint8_t enable_ocv_cal);
int bms_stop(bms_handle_t *dev);
int bms_status(const bms_handle_t *dev, bms_status_t *out);

/* Safety Lock, Recovery & Telemetry Helpers */
int bms_lock_config(bms_handle_t *dev);
int bms_clear_fault(bms_handle_t *dev);
void bms_get_default_icr18650_26f_config(bms_config_t *cfg);
const char *bms_fsm_state_str(bms_fsm_state_t state);
void bms_print_telemetry_uart(const bms_status_t *st);

#ifdef __cplusplus
}
#endif

#endif /* BMS_DRIVER_H */
