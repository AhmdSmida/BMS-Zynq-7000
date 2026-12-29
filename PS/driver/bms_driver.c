/*******************************************************************************
 * File        : PS/driver/bms_driver.c
 * Project     : Zynq-7000 Hardware/Software Battery Management System (BMS)
 * Description : Bare-Metal C Driver Implementation
 * Target      : Digilent ZedBoard PS7 (ARM Cortex-A9) via M_AXI_GP0 @ 0x43C2_0000
 ******************************************************************************/
#include "bms_driver.h"

#ifdef BMS_HOST_TEST
/* Host unit-test mock MMIO hooks */
extern uint32_t bms_mmio_read32(uintptr_t addr);
extern void     bms_mmio_write32(uintptr_t addr, uint32_t val);
#include <stdio.h>
#define BMS_PRINTF printf
#else
/* Xilinx Vitis / SDK Bare-Metal BSP headers */
#include "xil_io.h"
#include "xil_printf.h"
static inline uint32_t bms_mmio_read32(uintptr_t addr) {
    return Xil_In32((UINTPTR)addr);
}
static inline void bms_mmio_write32(uintptr_t addr, uint32_t val) {
    Xil_Out32((UINTPTR)addr, (u32)val);
}
#define BMS_PRINTF xil_printf
#endif

static inline uint32_t bms_rd(const bms_handle_t *dev, uint32_t offset) {
    return bms_mmio_read32(dev->base_addr + (uintptr_t)offset);
}

static inline void bms_wr(const bms_handle_t *dev, uint32_t offset, uint32_t val) {
    bms_mmio_write32(dev->base_addr + (uintptr_t)offset, val);
}

void bms_get_default_icr18650_26f_config(bms_config_t *cfg) {
    if (!cfg) {
        return;
    }
    /* Verified Samsung SDI ICR18650-26F datasheet parameters */
    cfg->ov_mv        = 4200U;      /* Sec 3.3: 4.20 V CV/OV */
    cfg->uv_mv        = 2800U;      /* Sec 3.10: 2.75 V cutoff + 50 mV guardband */
    cfg->v_pre_mv     = 3000U;      /* Precharge-to-CC threshold */
    cfg->v_hyst_mv    = 50U;        /* Comparator hysteresis */
    cfg->oc_chg_ma    = 2600U;      /* Sec 3.8: 1.0C max charge current */
    cfg->oc_dis_ma    = 5200U;      /* Sec 3.9: 2.0C max discharge current */
    cfg->ot_0p1c      = 450;        /* Sec 3.13: +45.0 degC charge OT */
    cfg->ut_0p1c      = 0;          /* Sec 3.13:  0.0 degC charge UT */
    cfg->q_nom_mas    = 9360000UL;  /* Sec 3.1: 2600 mAh * 3600 s */
    cfg->init_soc_pct = 50U;        /* Sec 7.10: 50% ex-factory SoC */
    cfg->irq_mask     = BMS_IRQ_ALL_EN;
}

int bms_open(bms_handle_t *dev, uintptr_t base_addr, uint32_t irq_id, const bms_config_t *cfg) {
    uint32_t status_raw;
    uint32_t v_thresh_word;
    uint32_t v_chg_word;
    uint32_t i_thresh_word;
    uint32_t t_thresh_word;
    uint32_t q_nom_word;

    if (!dev || base_addr == 0U) {
        return BMS_ERR_INVALID_ARG;
    }

    dev->base_addr = base_addr;
    dev->irq_id    = irq_id;
    dev->is_open   = 1U;

    /* If configuration provided, program thresholds before CONFIG_LOCK (Rule 4) */
    if (cfg != 0) {
        status_raw = bms_rd(dev, BMS_REG_STATUS);
        if ((status_raw & BMS_STATUS_LOCKED_FLAG) != 0U) {
            /* Hardware already locked (CONFIG_LOCK or Security LOCKED) */
            return BMS_ERR_LOCKED;
        }

        v_thresh_word = ((uint32_t)cfg->uv_mv << 16)     | (uint32_t)cfg->ov_mv;
        v_chg_word    = ((uint32_t)cfg->v_hyst_mv << 16) | (uint32_t)cfg->v_pre_mv;
        i_thresh_word = ((uint32_t)cfg->oc_dis_ma << 16) | (uint32_t)cfg->oc_chg_ma;
        t_thresh_word = (((uint32_t)(uint16_t)cfg->ut_0p1c) << 16) |
                         ((uint32_t)(uint16_t)cfg->ot_0p1c);
        q_nom_word    = (((uint32_t)cfg->init_soc_pct & 0xFFUL) << 24) |
                         (cfg->q_nom_mas & 0x00FFFFFFUL);

        bms_wr(dev, BMS_REG_V_THRESH, v_thresh_word);
        bms_wr(dev, BMS_REG_V_CHG,    v_chg_word);
        bms_wr(dev, BMS_REG_I_THRESH, i_thresh_word);
        bms_wr(dev, BMS_REG_T_THRESH, t_thresh_word);
        bms_wr(dev, BMS_REG_Q_NOM,    q_nom_word);
        bms_wr(dev, BMS_REG_IRQ_EN,   cfg->irq_mask & BMS_IRQ_ALL_EN);
    }

    return BMS_OK;
}

int bms_lock_config(bms_handle_t *dev) {
    uint32_t ctrl;
    uint32_t status_raw;

    if (!dev || !dev->is_open) {
        return BMS_ERR_NOT_OPEN;
    }

    ctrl = bms_rd(dev, BMS_REG_CTRL);
    bms_wr(dev, BMS_REG_CTRL, ctrl | BMS_CTRL_CONFIG_LOCK);

    /* Verify hardware sticky lock engaged (Rule 4) */
    status_raw = bms_rd(dev, BMS_REG_STATUS);
    if ((status_raw & BMS_STATUS_LOCKED_FLAG) == 0U) {
        return BMS_ERR_LOCKED;
    }
    return BMS_OK;
}

int bms_start(bms_handle_t *dev, uint8_t enable_charge, uint8_t enable_ocv_cal) {
    uint32_t ctrl;

    if (!dev || !dev->is_open) {
        return BMS_ERR_NOT_OPEN;
    }

    if ((bms_rd(dev, BMS_REG_STATUS) & BMS_STATUS_SEC_LOCKED) != 0U) {
        return BMS_ERR_LOCKED;
    }

    ctrl = bms_rd(dev, BMS_REG_CTRL) & BMS_CTRL_CONFIG_LOCK; /* Preserve lock bit */
    ctrl |= BMS_CTRL_BMS_EN;
    if (enable_charge) {
        ctrl |= BMS_CTRL_CHG_EN;
    }
    if (enable_ocv_cal) {
        ctrl |= BMS_CTRL_OCV_CAL_EN;
    }

    bms_wr(dev, BMS_REG_CTRL, ctrl);
    return BMS_OK;
}

int bms_stop(bms_handle_t *dev) {
    uint32_t ctrl;

    if (!dev || !dev->is_open) {
        return BMS_ERR_NOT_OPEN;
    }

    if ((bms_rd(dev, BMS_REG_STATUS) & BMS_STATUS_SEC_LOCKED) != 0U) {
        return BMS_ERR_LOCKED;
    }

    /* Clear BMS_EN and CHG_EN while preserving CONFIG_LOCK */
    ctrl = bms_rd(dev, BMS_REG_CTRL) & BMS_CTRL_CONFIG_LOCK;
    bms_wr(dev, BMS_REG_CTRL, ctrl);
    return BMS_OK;
}

int bms_clear_fault(bms_handle_t *dev) {
    uint32_t ctrl;
    uint32_t st;

    if (!dev || !dev->is_open) {
        return BMS_ERR_NOT_OPEN;
    }

    if ((bms_rd(dev, BMS_REG_STATUS) & BMS_STATUS_SEC_LOCKED) != 0U) {
        return BMS_ERR_LOCKED;
    }

    ctrl = bms_rd(dev, BMS_REG_CTRL);
    bms_wr(dev, BMS_REG_CTRL, ctrl | BMS_CTRL_FAULT_CLR);

    st = bms_rd(dev, BMS_REG_STATUS);
    if ((st & (BMS_STATUS_OV_FLT | BMS_STATUS_UV_FLT | BMS_STATUS_OC_FLT |
               BMS_STATUS_OT_FLT | BMS_STATUS_UT_FLT)) != 0U) {
        /* Physical measurement still outside hysteresis-safe window */
        return BMS_ERR_FAULT_PERSISTS;
    }
    return BMS_OK;
}

int bms_status(const bms_handle_t *dev, bms_status_t *out) {
    uint32_t st;
    uint32_t soh;
    uint32_t soe;

    if (!dev || !dev->is_open || !out) {
        return BMS_ERR_INVALID_ARG;
    }

    st  = bms_rd(dev, BMS_REG_STATUS);
    soh = bms_rd(dev, BMS_REG_SOH);
    soe = bms_rd(dev, BMS_REG_SOE_LIMIT);

    out->raw_status   = st;
    out->fsm_state    = (bms_fsm_state_t)(st & BMS_STATUS_FSM_MASK);
    out->ov_flt       = (uint8_t)((st & BMS_STATUS_OV_FLT)       != 0U);
    out->uv_flt       = (uint8_t)((st & BMS_STATUS_UV_FLT)       != 0U);
    out->oc_flt       = (uint8_t)((st & BMS_STATUS_OC_FLT)       != 0U);
    out->ot_flt       = (uint8_t)((st & BMS_STATUS_OT_FLT)       != 0U);
    out->ut_flt       = (uint8_t)((st & BMS_STATUS_UT_FLT)       != 0U);
    out->low_bat_warn = (uint8_t)((st & BMS_STATUS_LOW_BAT_WARN) != 0U);
    out->chg_done     = (uint8_t)((st & BMS_STATUS_CHG_DONE)     != 0U);
    out->pwr_down_req = (uint8_t)((st & BMS_STATUS_PWR_DOWN_REQ) != 0U);
    out->sec_locked   = (uint8_t)((st & BMS_STATUS_SEC_LOCKED)   != 0U);
    out->locked_flag  = (uint8_t)((st & BMS_STATUS_LOCKED_FLAG)  != 0U);

    out->vcell_mv     = (uint16_t)(bms_rd(dev, BMS_REG_VCELL_MEAS) & 0xFFFFUL);
    out->icell_ma     = (int16_t)(bms_rd(dev, BMS_REG_ICELL_MEAS)  & 0xFFFFUL);
    out->temp_0p1c    = (int16_t)(bms_rd(dev, BMS_REG_TEMP_MEAS)   & 0xFFFFUL);
    out->soc_0p01pct  = (uint16_t)(bms_rd(dev, BMS_REG_SOC)        & 0xFFFFUL);
    out->soh_0p01pct     = (uint16_t)(soh & 0xFFFFUL);
    out->r0_mohm         = (uint16_t)((soh >> 16) & 0xFFFFUL);
    out->soe_ichg_max_ma = (uint16_t)(soe & 0xFFFFUL);
    out->soe_idis_max_ma = (uint16_t)((soe >> 16) & 0xFFFFUL);

    return BMS_OK;
}

const char *bms_fsm_state_str(bms_fsm_state_t state) {
    switch (state) {
        case BMS_FSM_IDLE:      return "IDLE";
        case BMS_FSM_PRECHARGE: return "PRECHARGE";
        case BMS_FSM_CC:        return "CC";
        case BMS_FSM_CV:        return "CV";
        case BMS_FSM_DONE:      return "DONE";
        case BMS_FSM_FAULT:     return "FAULT";
        default:                return "UNKNOWN";
    }
}

void bms_print_telemetry_uart(const bms_status_t *st) {
    int t_whole;
    int t_frac;
    const char *t_sign;
    unsigned int soc_whole;
    unsigned int soc_frac;

    if (!st) {
        return;
    }

    /* Fixed-point formatting compatible with lightweight xil_printf() (no float!) */
    if (st->temp_0p1c < 0) {
        t_sign  = "-";
        t_whole = (-st->temp_0p1c) / 10;
        t_frac  = (-st->temp_0p1c) % 10;
    } else {
        t_sign  = "+";
        t_whole = st->temp_0p1c / 10;
        t_frac  = st->temp_0p1c % 10;
    }

    soc_whole = (unsigned int)(st->soc_0p01pct / 100U);
    soc_frac  = (unsigned int)(st->soc_0p01pct % 100U);

    BMS_PRINTF("[BMS] V=%4u mV | I=%+5d mA | T=%s%2d.%1d C | SoC=%3u.%02u%% | SoH=%3u.%02u%% (R0=%umO) | SOE=%u/%u mA | FSM=%-9s | LCK=%u",
               (unsigned int)st->vcell_mv,
               (int)st->icell_ma,
               t_sign, t_whole, t_frac,
               soc_whole, soc_frac,
               (unsigned int)(st->soh_0p01pct / 100U), (unsigned int)(st->soh_0p01pct % 100U),
               (unsigned int)st->r0_mohm,
               (unsigned int)st->soe_ichg_max_ma, (unsigned int)st->soe_idis_max_ma,
               bms_fsm_state_str(st->fsm_state),
               (unsigned int)st->locked_flag);

    if (st->ov_flt || st->uv_flt || st->oc_flt || st->ot_flt || st->ut_flt) {
        BMS_PRINTF(" | FAULTS:[%s%s%s%s%s]",
                   st->ov_flt ? "OV " : "",
                   st->uv_flt ? "UV " : "",
                   st->oc_flt ? "OC " : "",
                   st->ot_flt ? "OT " : "",
                   st->ut_flt ? "UT " : "");
    }
    if (st->pwr_down_req) {
        BMS_PRINTF(" | PWR_DOWN_REQ!");
    } else if (st->low_bat_warn) {
        BMS_PRINTF(" | LOW_BAT!");
    }
    BMS_PRINTF("\r\n");
}
